from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math
import time

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.traffic_control import TRAFFIC_SIGNAL_CONTROL_PARAM
from openpilot.sunnypilot.selfdrive.traffic_control.controller import (
  STOP_EVIDENCE_LOSS_GRACE_S,
  TrafficControlMode,
  TrafficControlPhase,
)
from openpilot.sunnypilot.selfdrive.traffic_control.stop_profile import StopProfileGenerator


# CP's low-speed cruise acceleration envelope. This applies only to a
# same-event CAN-authoritative green start and remains time/speed bounded.
START_MAX_ACCEL = 1.6
START_MAX_SPEED = 2.5
START_MAX_DURATION_NS = 3_000_000_000
START_JERK_LIMIT = 1.0
START_NEAR_LEAD_DISTANCE = 8.0
START_LEAD_CONFIRM_NS = 500_000_000
START_LEAD_CLEAR_NS = 400_000_000
START_LEAD_MAX_GAP_NS = 150_000_000
QUEUE_STOP_LINE_GUARD = 5.0
MOVING_GREEN_SPEED = 0.3
# A moving GREEN completes its session only once the base plan itself has resumed (aTarget >= 0 and no shouldStop) for
# this long. 0000003b--ee18795a08/9 12:02:52.497: GREEN at 1.95 m/s while e2e still braked -0.83 -> -0.49 with
# shouldStop 0 -> 1; completing on speed alone latched alreadyStarted and held the car at the green light.
BASE_RESUME_CONFIRM_NS = 500_000_000
TERMINAL_MAX_SPEED = 1.5
TERMINAL_LOOKAHEAD_S = 0.05
PLANNER_TRAFFIC_STALE_NS = 350_000_000
MAX_TRAFFIC_STOP_BRAKE = 3.0
# Final traffic-STOP output jerk bounds. 3b+3c baseline (0000003b--ee18795a08 + 0000003c--c7671c043b, 13 STOP events,
# n=5,911): 20 Hz aTarget jerk p95 0.629, peak 3.580 m/s^3; 0.5 s mean aEgo jerk p95 0.631, peak 2.222 m/s^3. Tightening
# faster than 2.5 m/s^3 is allowed only when a 2.5 m/s^3 stop no longer fits the remaining distance.
STOP_TIGHTEN_JERK = 2.5
STOP_RELEASE_JERK = 1.0
OUTPUT_DT_MIN_S = 0.02
OUTPUT_DT_MAX_S = 0.2
# Terminal style (3.0 m/s^2 ceiling, >= 1.0 m/s^3, >= 1.10 margin) blends in over this time instead of one 20 Hz frame.
TERMINAL_BLEND_NS = 500_000_000
# Lift throttle (cap aTarget at 0, released at STOP_RELEASE_JERK) for a confirmed RED within this much travel time of the
# activation horizon. shortcut: synthetic-only value, no rlog statistic yet; derive it from approach rlogs before tuning.
PRE_ARM_COAST_S = 2.0
FIRM_STOP_JERK = 1.0  # a red reassessed after a rejected yellow is admitted and executed with at least this jerk and a 3 m/s^2 ceiling
YELLOW_MARGIN_BASE = 1.0
YELLOW_MARGIN_TIME = 0.15
YELLOW_MARGIN_MIN = 2.0
YELLOW_MARGIN_MAX = 4.0
STOP_CONTROL_PHASES = (
  int(TrafficControlPhase.approachRed),
  int(TrafficControlPhase.braking),
  int(TrafficControlPhase.hold),
  int(TrafficControlPhase.flashingGreenStop),
  int(TrafficControlPhase.yellowStop),
)


@dataclass(frozen=True)
class _TrafficStopStyle:
  comfort_brake: float
  jerk_limit: float
  decel_margin: float


class TrafficPlanAction(IntEnum):
  none = 0
  stop = 1
  hold = 2
  start = 3
  release = 4
  rollingRelease = 5


class TrafficStartBlockReason(IntEnum):
  none = 0
  noPreviousHold = 1
  eventMismatch = 2
  unsafeBasePlan = 3
  modelStop = 4
  driverOverride = 5
  physicalLead = 6
  invalidCruise = 7
  alreadyStarted = 8


@dataclass
class TrafficPlanDiagnostics:
  mode: int = 0
  action: TrafficPlanAction = TrafficPlanAction.none
  applied: bool = False
  start_requested: bool = False
  start_applied: bool = False
  start_block_reason: TrafficStartBlockReason = TrafficStartBlockReason.none
  event_id: int = 0
  stop_session_id: int = 0
  direction_unknown: bool = False
  driver_override_active: bool = False
  can_remaining: float = 0.0
  station_innovation: float = 0.0
  stop_control_allowed: bool = False
  stop_safety_allowed: bool = False
  raw_observation_fresh: bool = False
  raw_observation_age_ms: float = 0.0
  stop_direction_unknown: bool = False
  phase: int = int(TrafficControlPhase.off)
  light_state: int = 0
  remaining_distance: float = 0.0
  raw_distance: float = 255.0
  stop_reference: float = 0.0
  source_bus: int = 0
  quality: int = 0
  base_a_target: float = 0.0
  traffic_a_target: float = 0.0
  final_a_target: float = 0.0
  should_stop: bool = False
  terminal_catch_active: bool = False


class _TrafficPlanPublishSink:
  def __init__(self, pm, arbitrator: FinalPlanArbitrator, sm, now_ns: int) -> None:
    self._pm = pm
    self._arbitrator = arbitrator
    self._sm = sm
    self._now_ns = now_ns

  def __getattr__(self, name):
    return getattr(self._pm, name)

  def send(self, service: str, message) -> None:
    if service == "longitudinalPlan":
      self._arbitrator.apply(message.longitudinalPlan, self._sm, self._now_ns)
    elif service == "longitudinalPlanSP":
      self._arbitrator.annotate_plan_sp(message.longitudinalPlanSP)
    self._pm.send(service, message)


class FinalPlanArbitrator:
  """Explicit post-planner Traffic constraint; never wraps or mutates a planner backend."""

  def __init__(self, CP) -> None:
    self.start_veto = None  # () -> bool: another planner layer holds a stop for a physical target radar does not see
    self._actuator_delay = float(CP.longitudinalActuatorDelay)
    self._profile = StopProfileGenerator(
      actuator_delay=self._actuator_delay,
      release_jerk_limit=START_JERK_LIMIT,
    )
    self._held_event_id = 0
    self._held_session_id = 0
    self._seen_stop_session_id = 0
    self._owned_stop_session_id = 0
    self._active_start_session_id = 0
    self._completed_start_session_id = 0
    self._rolling_start_session_id = 0
    self._start_started_ns = 0
    self._base_resumed_session_id = 0
    self._base_resumed_since_ns = 0
    self._base_resumed_last_ns = 0
    self._reset_lead_gate()
    self._was_stopping = False
    self._hold_latched = False
    self._hold_latched_should_stop = False
    self._armed_stop_session_id = 0
    self._rejected_stop_session_id = 0
    self._rejected_yellow = False
    self._red_reassess_session_id = 0
    self._traffic_service_gap = False
    self._last_published_a_target: float | None = None
    self._last_published_ns = 0
    self._traffic_bound_ns = 0
    self._terminal_since_ns = 0
    self._terminal_last_ns = 0
    self.diagnostics = TrafficPlanDiagnostics()

  def _reset_lead_gate(self) -> None:
    self._lead_delegated_session_id = 0
    self._lead_candidate_session_id = 0
    self._lead_candidate_since_ns = 0
    self._lead_candidate_last_ns = 0
    self._near_lead_blocked_session_id = 0
    self._lead_clear_since_ns = 0
    self._lead_clear_last_ns = 0

  def _reset_control_state(self) -> None:
    self._held_event_id = 0
    self._held_session_id = 0
    self._seen_stop_session_id = 0
    self._owned_stop_session_id = 0
    self._active_start_session_id = 0
    self._completed_start_session_id = 0
    self._rolling_start_session_id = 0
    self._start_started_ns = 0
    self._base_resumed_session_id = 0
    self._base_resumed_since_ns = 0
    self._base_resumed_last_ns = 0
    self._reset_lead_gate()
    self._was_stopping = False
    self._hold_latched = False
    self._hold_latched_should_stop = False
    self._armed_stop_session_id = 0
    self._rejected_stop_session_id = 0
    self._rejected_yellow = False
    self._red_reassess_session_id = 0
    self._last_published_a_target = None
    self._profile.reset()

  @staticmethod
  def _plan_snapshot(plan):
    return (
      tuple(float(value) for value in plan.speeds),
      tuple(float(value) for value in plan.accels),
      tuple(float(value) for value in plan.jerks),
      float(plan.aTarget), bool(plan.shouldStop), bool(plan.allowThrottle),
    )

  @staticmethod
  def _plan_changed(before, plan) -> bool:
    after = FinalPlanArbitrator._plan_snapshot(plan)
    for previous, current in zip(before[:3], after[:3], strict=True):
      if len(previous) != len(current) or any(abs(a - b) > 1e-6 for a, b in zip(previous, current, strict=True)):
        return True
    return bool(
      abs(before[3] - after[3]) > 1e-6
      or before[4] != after[4]
      or before[5] != after[5]
    )

  @staticmethod
  def _actuation_changed(before, plan) -> bool:
    # controlsd feeds only aTarget and shouldStop into LongControl. Future
    # trajectory arrays express a planned constraint, not current actuator
    # ownership, and allowThrottle is only consumed by onroad rendering.
    return bool(
      abs(before[3] - float(plan.aTarget)) > 1e-3
      or before[4] != bool(plan.shouldStop)
    )

  def _finalize_diagnostics(self, before, plan, now_ns: int) -> None:
    published = float(plan.aTarget)
    self._last_published_a_target = published if math.isfinite(published) else None
    self._last_published_ns = now_ns
    self.diagnostics.final_a_target = float(plan.aTarget)
    self.diagnostics.should_stop = bool(plan.shouldStop)
    if self.diagnostics.action == TrafficPlanAction.none:
      return
    planned = self._plan_changed(before, plan)
    if not planned:
      self.diagnostics.action = TrafficPlanAction.none
    self.diagnostics.applied = bool(planned and self._actuation_changed(before, plan))
    if not self.diagnostics.applied:
      self.diagnostics.start_applied = False

  def publisher(self, pm, sm, now_ns: int | None = None):
    return _TrafficPlanPublishSink(pm, self, sm, time.monotonic_ns() if now_ns is None else now_ns)

  @staticmethod
  def _healthy(sm, service: str) -> bool:
    return bool(sm.seen[service] and sm.alive[service] and sm.valid[service])

  def _traffic(self, sm, now_ns: int):
    if not self._healthy(sm, "trafficRadarState"):
      return None
    traffic = sm["trafficRadarState"]
    age_ns = now_ns - int(traffic.publishMonoTime)
    return traffic if 0 <= age_ns <= PLANNER_TRAFFIC_STALE_NS else None

  @staticmethod
  def _driver_allows_stop(sm) -> bool:
    car_state = sm["carState"]
    car_control = sm["carControl"]
    return bool(
      car_control.enabled and car_control.longActive
      and not car_state.gasPressed and not car_state.brakePressed
    )

  @classmethod
  def _driver_allows_start(cls, sm) -> bool:
    return cls._driver_allows_stop(sm)

  @staticmethod
  def _times(length: int) -> np.ndarray:
    return np.asarray(ModelConstants.T_IDXS[:length], dtype=float)

  @staticmethod
  def _padded_jerks(accels: np.ndarray, times: np.ndarray, output_length: int) -> np.ndarray:
    if len(accels) < 2:
      return np.zeros(output_length, dtype=float)
    jerks = np.diff(accels) / np.maximum(np.diff(times), 1e-3)
    return np.pad(jerks, (0, max(0, output_length - len(jerks))), mode="edge")[:output_length]

  def _set_diagnostics_from_traffic(self, traffic) -> None:
    if traffic is None:
      return
    self.diagnostics.event_id = int(traffic.eventId)
    self.diagnostics.stop_session_id = int(traffic.stopSessionId)
    self.diagnostics.direction_unknown = bool(traffic.directionUnknown)
    self.diagnostics.driver_override_active = bool(traffic.driverOverrideActive)
    self.diagnostics.can_remaining = float(traffic.canRemaining)
    self.diagnostics.station_innovation = float(traffic.stationInnovation)
    self.diagnostics.stop_control_allowed = bool(traffic.stopControlAllowed)
    self.diagnostics.stop_safety_allowed = bool(traffic.stopSafetyAllowed)
    self.diagnostics.raw_observation_fresh = bool(traffic.rawObservationFresh)
    self.diagnostics.raw_observation_age_ms = float(traffic.observationAgeMs)
    self.diagnostics.stop_direction_unknown = bool(traffic.stopDirectionUnknown)
    self.diagnostics.mode = int(traffic.mode)
    self.diagnostics.phase = int(traffic.phase)
    self.diagnostics.light_state = int(traffic.lightState)
    self.diagnostics.remaining_distance = max(0.0, float(traffic.distanceToStopPoint))
    self.diagnostics.raw_distance = float(traffic.rawDistance)
    self.diagnostics.stop_reference = max(
      0.0, float(traffic.oemTargetDistance) - float(traffic.distanceToStopPoint),
    )
    self.diagnostics.source_bus = int(traffic.sourceBus)
    self.diagnostics.quality = int(traffic.quality)

  def _stop_target_accel(self, stop_accels: np.ndarray, times: np.ndarray, *, terminal: bool) -> float:
    actuator_time = self._actuator_delay + TERMINAL_LOOKAHEAD_S
    target = float(np.interp(actuator_time, times, stop_accels))
    if terminal:
      actuator_window = stop_accels[times <= actuator_time]
      if len(actuator_window):
        target = min(target, float(np.min(actuator_window)))
    return target

  @staticmethod
  def _base_stop_style(sm, *, yellow_admission: bool = False) -> _TrafficStopStyle:
    personality = sm["selfdriveState"].personality
    if personality == log.LongitudinalPersonality.relaxed:
      base_brake, base_jerk, decel_margin = 2.2, 0.55, 1.15
    elif personality == log.LongitudinalPersonality.aggressive and not yellow_admission:
      base_brake, base_jerk, decel_margin = 2.8, 1.10, 1.02
    else:
      base_brake, base_jerk, decel_margin = 2.5, 0.80, 1.08
    return _TrafficStopStyle(base_brake, base_jerk, decel_margin)

  @staticmethod
  def _speed_jerk_scale(v_ego: float) -> float:
    return float(np.interp(v_ego * 3.6, [0.0, 30.0, 60.0, 90.0], [0.70, 0.85, 1.10, 1.25]))

  def _traffic_stop_style(self, sm, *, remaining_distance: float, terminal: bool, firm: bool = False,
                          terminal_blend: float = 1.0) -> _TrafficStopStyle:
    base = self._base_stop_style(sm)

    v_ego = max(0.0, float(sm["carState"].vEgo))
    effective_distance = max(
      remaining_distance - v_ego * (self._actuator_delay + TERMINAL_LOOKAHEAD_S),
      0.5,
    )
    required_brake = v_ego ** 2 / (2.0 * effective_distance)
    comfort_brake = float(np.clip(
      max(base.comfort_brake, required_brake * base.decel_margin),
      base.comfort_brake,
      MAX_TRAFFIC_STOP_BRAKE,
    ))
    # At higher approach speeds, begin changing acceleration more decisively.
    # Personality still shapes the ramp: relaxed is gentler, aggressive reacts
    # faster. Terminal catch keeps a safety floor independent of preference.
    jerk_limit = base.jerk_limit * self._speed_jerk_scale(v_ego)
    decel_margin = base.decel_margin
    if firm:
      # Execute on the envelope admission assumed: build_stop still targets only the decel it needs, up to this ceiling.
      comfort_brake = MAX_TRAFFIC_STOP_BRAKE
      jerk_limit = max(jerk_limit, FIRM_STOP_JERK)
    if terminal:
      comfort_brake += terminal_blend * (MAX_TRAFFIC_STOP_BRAKE - comfort_brake)
      jerk_limit += terminal_blend * max(0.0, 1.0 - jerk_limit)
      decel_margin += terminal_blend * max(0.0, 1.10 - decel_margin)
    return _TrafficStopStyle(comfort_brake, jerk_limit, decel_margin)

  def _traffic_activation_distance(self, sm, *, yellow_admission: bool = False) -> float:
    """Gate ownership with the stop executor's delay, jerk, and brake limits."""
    style = self._base_stop_style(sm, yellow_admission=yellow_admission)
    raw_v_ego = float(sm["carState"].vEgo)
    raw_a_ego = float(sm["carState"].aEgo)
    if not math.isfinite(raw_v_ego) or not math.isfinite(raw_a_ego):
      return 200.0
    v_ego = max(0.0, raw_v_ego)
    braking_distance = StopProfileGenerator.required_stop_distance(
      v_ego=v_ego, a_ego=raw_a_ego,
      actuator_delay=self._actuator_delay + 0.2,
      max_brake=style.comfort_brake,
      jerk_limit=style.jerk_limit * self._speed_jerk_scale(v_ego),
    )
    # Reserve enough distance for 2 Hz signal cadence, one confirmation frame,
    # and style-preserving control convergence before the physical stop model
    # reaches its nominal boundary.
    return float(np.clip(braking_distance + 26.0, 20.0, 200.0))

  def _traffic_stop_feasible(self, sm, remaining_distance: float, phase: TrafficControlPhase,
                             *, red_reassess: bool = False) -> bool:
    raw_v_ego = float(sm["carState"].vEgo)
    a_ego = float(sm["carState"].aEgo)
    if not all(math.isfinite(value) for value in (raw_v_ego, a_ego, remaining_distance)):
      return False
    v_ego = max(0.0, raw_v_ego)
    yellow_admission = phase in (TrafficControlPhase.yellowStop, TrafficControlPhase.flashingGreenStop)
    if yellow_admission:
      # Yellow and flashing GREEN are advance warnings: STOP must fit the
      # comfortable envelope. Aggressive admission is capped at Standard so
      # a late warning cannot introduce a harsh stop.
      style = self._base_stop_style(sm, yellow_admission=True)
      max_brake = style.comfort_brake
      jerk_limit = style.jerk_limit * self._speed_jerk_scale(v_ego)
    else:
      max_brake = MAX_TRAFFIC_STOP_BRAKE
      jerk_limit = 1.1
      if red_reassess:
        # Admit on the envelope _apply_stop executes it with (FIRM_STOP_JERK floor), not the hard 1.1 jerk: Relaxed's own
        # 0.55 jerk stopped 4.8 m past the line. Rejecting on the style envelope instead ran confirmed reds a 3 m/s^2 stop fits.
        jerk_limit = FIRM_STOP_JERK
    # Keep the yellow distance margin when reassessing a rejected yellow as red.
    uncertainty_margin = float(np.clip(
      YELLOW_MARGIN_BASE + YELLOW_MARGIN_TIME * v_ego,
      YELLOW_MARGIN_MIN,
      YELLOW_MARGIN_MAX,
    )) if yellow_admission or red_reassess else 0.0
    required_distance = StopProfileGenerator.required_stop_distance(
      v_ego=v_ego, a_ego=a_ego,
      actuator_delay=self._actuator_delay + TERMINAL_LOOKAHEAD_S,
      max_brake=max_brake, jerk_limit=jerk_limit,
    )
    return remaining_distance >= required_distance + uncertainty_margin

  def _output_dt(self, now_ns: int) -> float | None:
    """Seconds since the last published aTarget, or None when there is no continuous previous output."""
    if self._last_published_a_target is None:
      return None
    gap_ns = now_ns - self._last_published_ns
    if not 0 <= gap_ns <= PLANNER_TRAFFIC_STALE_NS:
      return None
    return float(np.clip(gap_ns / 1e9, OUTPUT_DT_MIN_S, OUTPUT_DT_MAX_S))

  def _terminal_blend(self, terminal: bool, now_ns: int) -> float:
    if not terminal:
      self._terminal_since_ns = 0
      return 0.0
    if self._terminal_since_ns == 0 or not 0 <= now_ns - self._terminal_last_ns <= PLANNER_TRAFFIC_STALE_NS:
      self._terminal_since_ns = now_ns
    self._terminal_last_ns = now_ns
    return float(np.clip((now_ns - self._terminal_since_ns) / TERMINAL_BLEND_NS, 0.0, 1.0))

  def _limit_stop_jerk(self, traffic_a_target: float, sm, remaining_distance: float, now_ns: int) -> float:
    dt = self._output_dt(now_ns)
    v_ego = float(sm["carState"].vEgo)
    if dt is None or v_ego <= 0.01:
      return traffic_a_target
    last = self._last_published_a_target
    tighten_floor = last - STOP_TIGHTEN_JERK * dt
    if traffic_a_target < tighten_floor:
      # Use the less-braking of measured and commanded accel so the fit check can only bypass the limit more often.
      needed = StopProfileGenerator.required_stop_distance(
        v_ego=v_ego, a_ego=max(float(sm["carState"].aEgo), last),
        actuator_delay=self._actuator_delay + TERMINAL_LOOKAHEAD_S,
        max_brake=MAX_TRAFFIC_STOP_BRAKE, jerk_limit=STOP_TIGHTEN_JERK,
      )
      if needed <= remaining_distance:
        traffic_a_target = tighten_floor
    if self._traffic_bound_ns == self._last_published_ns:
      # Traffic owned the last published output: release it no faster than a GO ramps.
      traffic_a_target = min(traffic_a_target, last + STOP_RELEASE_JERK * dt)
    return traffic_a_target

  def _apply_stop_constraint(self, plan, sm, now_ns: int, *, remaining_distance: float,
                             hold: bool, terminal: bool, firm: bool = False) -> float:
    base_speeds = np.asarray(plan.speeds, dtype=float)
    base_accels = np.asarray(plan.accels, dtype=float)
    times = self._times(len(base_speeds))
    v_ego = float(sm["carState"].vEgo)
    style = self._traffic_stop_style(sm, remaining_distance=remaining_distance, terminal=terminal, firm=firm,
                                     terminal_blend=self._terminal_blend(terminal, now_ns))
    if self._profile.previous_accel is None and self._output_dt(now_ns) is not None:
      # Continue from what was published instead of restarting from the noisy measured aEgo.
      self._profile.previous_accel = min(float(plan.aTarget), self._last_published_a_target)
    stop_speeds, stop_accels, _ = self._profile.build_stop(
      v_ego=v_ego,
      a_ego=float(sm["carState"].aEgo),
      remaining_distance=remaining_distance,
      times=times,
      hold=hold,
      comfort_brake=style.comfort_brake,
      jerk_limit=style.jerk_limit,
      decel_margin=style.decel_margin,
    )
    final_speeds = np.minimum(base_speeds, stop_speeds)
    final_accels = np.minimum(base_accels, stop_accels)
    traffic_a_target = self._stop_target_accel(stop_accels, times, terminal=terminal)
    traffic_a_target = self._limit_stop_jerk(traffic_a_target, sm, remaining_distance, now_ns)
    if traffic_a_target < float(plan.aTarget) - 1e-3:
      self._traffic_bound_ns = now_ns
    final_a_target = min(float(plan.aTarget), traffic_a_target)

    plan.speeds = final_speeds.tolist()
    plan.accels = final_accels.tolist()
    plan.jerks = self._padded_jerks(final_accels, times, len(plan.jerks)).tolist()
    plan.aTarget = final_a_target
    plan.shouldStop = bool(plan.shouldStop or hold)
    plan.allowThrottle = bool(plan.allowThrottle and not (hold or terminal))
    return traffic_a_target

  def _apply_stop(self, plan, sm, traffic, now_ns: int) -> None:
    phase = TrafficControlPhase(int(traffic.phase))
    hold = bool(phase == TrafficControlPhase.hold or traffic.shouldStop)
    v_ego = float(sm["carState"].vEgo)
    remaining_distance = max(0.0, float(traffic.distanceToStopPoint))
    terminal_distance = (
      v_ego * (self._actuator_delay + TERMINAL_LOOKAHEAD_S)
      + v_ego ** 2 / (2.0 * self._profile.comfort_brake)
    )
    terminal_stop = bool(
      v_ego > 0.01
      and (
        remaining_distance <= 0.01
        or (v_ego <= TERMINAL_MAX_SPEED and remaining_distance <= terminal_distance)
      )
    )
    traffic_a_target = self._apply_stop_constraint(
      plan, sm, now_ns,
      remaining_distance=remaining_distance,
      hold=hold,
      terminal=hold or terminal_stop,
      firm=0 != int(traffic.stopSessionId) == self._red_reassess_session_id,
    )

    if hold or terminal_stop:
      self._held_event_id = int(traffic.eventId)
      self._held_session_id = int(traffic.stopSessionId)
      self._active_start_session_id = 0
      self._completed_start_session_id = 0
      self._start_started_ns = 0
      self._hold_latched = True
      self._hold_latched_should_stop = self._hold_latched_should_stop or hold
    self._was_stopping = True
    self._owned_stop_session_id = int(traffic.stopSessionId)
    self.diagnostics.action = TrafficPlanAction.hold if hold else TrafficPlanAction.stop
    self.diagnostics.applied = True
    self.diagnostics.traffic_a_target = traffic_a_target
    self.diagnostics.terminal_catch_active = bool(terminal_stop or (hold and v_ego > 0.01))

  @staticmethod
  def _base_plan_lead_source(plan) -> int | None:
    source = getattr(
      plan, "longitudinalPlanSource", log.LongitudinalPlan.LongitudinalPlanSource.cruise,
    )
    source = int(getattr(source, "raw", source))
    return source if source in (
      int(log.LongitudinalPlan.LongitudinalPlanSource.lead0),
      int(log.LongitudinalPlan.LongitudinalPlanSource.lead1),
      int(log.LongitudinalPlan.LongitudinalPlanSource.lead2),
    ) else None

  @classmethod
  def _lead_gate_state(cls, plan, sm) -> tuple[bool, bool, bool]:
    lead_source = cls._base_plan_lead_source(plan)
    if "radarState" not in sm.seen or not cls._healthy(sm, "radarState"):
      return False, False, False
    radar_state = sm["radarState"]
    blocking_near = []
    confirmable_near = []
    for lead in (radar_state.leadOne, radar_state.leadTwo):
      if not bool(getattr(lead, "present", False)):
        blocking_near.append(False)
        confirmable_near.append(False)
        continue
      d_rel = float(getattr(lead, "dRel", float("nan")))
      # A malformed current lead is uncertain and therefore blocks this GO
      # cycle, but it can never permanently own a stop session.
      valid_distance = bool(np.isfinite(d_rel) and d_rel > 0.0)
      blocking_near.append(not valid_distance or d_rel <= START_NEAR_LEAD_DISTANCE)
      confirmable_near.append(valid_distance and d_rel <= START_NEAR_LEAD_DISTANCE)
    any_near = any(blocking_near)
    selected_near = bool(
      (lead_source == int(log.LongitudinalPlan.LongitudinalPlanSource.lead0) and confirmable_near[0])
      or (lead_source == int(log.LongitudinalPlan.LongitudinalPlanSource.lead1) and confirmable_near[1])
      or (lead_source == int(log.LongitudinalPlan.LongitudinalPlanSource.lead2) and any(confirmable_near))
    )
    return True, any_near, selected_near

  def _update_go_lead_gate(self, plan, sm, session_id: int, now_ns: int) -> bool:
    tracked_ids = (
      self._lead_delegated_session_id, self._lead_candidate_session_id,
      self._near_lead_blocked_session_id,
    )
    if any(tracked not in (0, session_id) for tracked in tracked_ids):
      self._reset_lead_gate()

    healthy, any_near, selected_near = self._lead_gate_state(plan, sm)
    if not healthy:
      self._lead_clear_since_ns = 0
      self._lead_clear_last_ns = 0
      self._lead_candidate_since_ns = 0
      self._lead_candidate_last_ns = 0
      return False

    if any_near:
      self._near_lead_blocked_session_id = session_id
      self._lead_clear_since_ns = 0
      self._lead_clear_last_ns = 0
    elif self._near_lead_blocked_session_id == session_id:
      if (self._lead_clear_since_ns == 0 or self._lead_clear_last_ns == 0
          or now_ns - self._lead_clear_last_ns > START_LEAD_MAX_GAP_NS):
        self._lead_clear_since_ns = now_ns
      self._lead_clear_last_ns = now_ns
      if now_ns - self._lead_clear_since_ns >= START_LEAD_CLEAR_NS:
        self._near_lead_blocked_session_id = 0
        self._lead_clear_since_ns = 0
        self._lead_clear_last_ns = 0

    if selected_near:
      if (self._lead_candidate_session_id != session_id or self._lead_candidate_since_ns == 0
          or self._lead_candidate_last_ns == 0
          or now_ns - self._lead_candidate_last_ns > START_LEAD_MAX_GAP_NS):
        self._lead_candidate_session_id = session_id
        self._lead_candidate_since_ns = now_ns
      self._lead_candidate_last_ns = now_ns
      if now_ns - self._lead_candidate_since_ns >= START_LEAD_CONFIRM_NS:
        self._lead_delegated_session_id = session_id
    else:
      self._lead_candidate_session_id = 0
      self._lead_candidate_since_ns = 0
      self._lead_candidate_last_ns = 0
    return True

  def _go_lead_blocked(self, plan, sm, session_id: int, now_ns: int) -> bool:
    healthy = self._update_go_lead_gate(plan, sm, session_id, now_ns)
    return bool(
      not healthy
      or self._lead_delegated_session_id == session_id
      or self._near_lead_blocked_session_id == session_id
      or (self.start_veto is not None and self.start_veto())
    )

  def _queue_stop_guard_distance(self, sm) -> float:
    raw_v_ego = float(sm["carState"].vEgo)
    a_ego = float(sm["carState"].aEgo)
    if not math.isfinite(raw_v_ego) or not math.isfinite(a_ego):
      return 200.0
    v_ego = max(0.0, raw_v_ego)
    style = self._base_stop_style(sm)
    braking_distance = StopProfileGenerator.required_stop_distance(
      v_ego=v_ego, a_ego=a_ego,
      actuator_delay=self._actuator_delay + 0.2,
      max_brake=style.comfort_brake,
      jerk_limit=style.jerk_limit * self._speed_jerk_scale(v_ego),
    )
    return float(np.clip(max(QUEUE_STOP_LINE_GUARD, braking_distance),
                         QUEUE_STOP_LINE_GUARD, 200.0))

  def _queue_follow_owns_motion(self, plan, sm, traffic, now_ns: int) -> bool:
    session_id = int(traffic.stopSessionId)
    return bool(
      session_id > 0
      and self._lead_delegated_session_id == session_id
      # STOP queue ownership requires a currently healthy, fully reconfirmed
      # selected near lead. The permanent session bit remains only a GO veto;
      # it cannot by itself release a red-light STOP for a stale/far lead slot.
      and self._lead_candidate_session_id == session_id
      and self._lead_candidate_since_ns > 0
      and now_ns - self._lead_candidate_since_ns >= START_LEAD_CONFIRM_NS
      and float(traffic.distanceToStopPoint) > self._queue_stop_guard_distance(sm)
      and bool(getattr(plan, "hasLead", False))
      and self._base_plan_lead_source(plan) is not None
      and "radarState" in sm.seen and self._healthy(sm, "radarState")
    )

  def _start_block_reason(self, plan, sm, traffic, now_ns: int) -> TrafficStartBlockReason:
    session_id = int(traffic.stopSessionId)
    if session_id == 0:
      return TrafficStartBlockReason.noPreviousHold
    if session_id not in (self._held_session_id, self._owned_stop_session_id, self._seen_stop_session_id):
      return TrafficStartBlockReason.eventMismatch
    if self._completed_start_session_id == session_id:
      return TrafficStartBlockReason.alreadyStarted
    # OEM green may clear a model-only traffic STOP, but never a driver
    # no-response/soft-disable deceleration or an unknown safety state.
    if ("controlsState" not in sm.seen or not self._healthy(sm, "controlsState")
        or sm["controlsState"].forceDecel):
      return TrafficStartBlockReason.unsafeBasePlan
    if not self._driver_allows_start(sm):
      return TrafficStartBlockReason.driverOverride
    if self._go_lead_blocked(plan, sm, session_id, now_ns):
      return TrafficStartBlockReason.physicalLead
    # A same-event OEM CAN green is authoritative over a model/base-plan
    # traffic-stop residue, matching CP's e2eStopped -> e2eCruise transition.
    # Session, driver, direction, cruise, speed, and duration gates remain.
    v_cruise = float(sm["carState"].vCruise)
    if not 0.0 < v_cruise < V_CRUISE_UNSET:
      return TrafficStartBlockReason.invalidCruise
    return TrafficStartBlockReason.none

  def _finish_start(self, session_id: int) -> None:
    self._completed_start_session_id = session_id
    self._active_start_session_id = 0
    self._rolling_start_session_id = 0
    self._start_started_ns = 0

  def _base_resumed(self, plan, base_a_target: float, session_id: int, now_ns: int) -> bool:
    if base_a_target < 0.0 or bool(plan.shouldStop):
      self._base_resumed_since_ns = 0
      return False
    if (self._base_resumed_since_ns == 0 or self._base_resumed_session_id != session_id
        or now_ns - self._base_resumed_last_ns > START_LEAD_MAX_GAP_NS):
      self._base_resumed_session_id = session_id
      self._base_resumed_since_ns = now_ns
    self._base_resumed_last_ns = now_ns
    return now_ns - self._base_resumed_since_ns >= BASE_RESUME_CONFIRM_NS

  def _apply_moving_green(self, plan, sm, traffic, now_ns: int, base_a_target: float, rolling_start: bool) -> None:
    """GREEN observed while moving and not continuing a standstill GO.

    A base plan that still brakes or holds a stop (e2e lag after the light changed) gets a bounded rolling start,
    never over a base plan following a lead. The session completes only when that start finishes or the base plan
    itself has resumed, so the car can never be left held at a green light by alreadyStarted.
    """
    session_id = int(traffic.stopSessionId)
    self.diagnostics.start_requested = True
    self._hold_latched = False
    self._hold_latched_should_stop = False
    self._was_stopping = False
    self._armed_stop_session_id = 0
    base_lead = self._base_plan_lead_source(plan) is not None
    base_braking = base_a_target < 0.0 or bool(plan.shouldStop)
    v_ego = float(sm["carState"].vEgo)
    if not base_lead and (rolling_start or (base_braking and v_ego < START_MAX_SPEED)):
      if not rolling_start or self._profile.previous_accel is None:
        # Ramp from what was last published, not from 0 m/s^2: the car is still braking.
        seed = self._last_published_a_target
        self._profile.previous_accel = float(np.clip(min(base_a_target, 0.0) if seed is None else seed,
                                                     -MAX_TRAFFIC_STOP_BRAKE, START_MAX_ACCEL))
      if self._apply_start(plan, sm, traffic, now_ns, rolling=True):
        return
    else:
      if base_lead or self._go_lead_blocked(plan, sm, session_id, now_ns):
        self.diagnostics.start_block_reason = TrafficStartBlockReason.physicalLead
      if not rolling_start and self._base_resumed(plan, base_a_target, session_id, now_ns):
        self._finish_start(session_id)
    self._profile.reset()

  def _apply_start(self, plan, sm, traffic, now_ns: int, *, rolling: bool = False) -> bool:
    self.diagnostics.start_requested = True
    session_id = int(traffic.stopSessionId)
    block_reason = self._start_block_reason(plan, sm, traffic, now_ns)
    self.diagnostics.start_block_reason = block_reason
    if block_reason != TrafficStartBlockReason.none:
      if (block_reason != TrafficStartBlockReason.physicalLead
          and self._active_start_session_id == session_id):
        self._finish_start(session_id)
      return False

    self._hold_latched = False
    self._hold_latched_should_stop = False

    v_ego = float(sm["carState"].vEgo)
    if v_ego >= START_MAX_SPEED:
      self._finish_start(session_id)
      return False
    if self._active_start_session_id == 0:
      self._active_start_session_id = session_id
      self._rolling_start_session_id = session_id if rolling else 0
      self._start_started_ns = now_ns
    elif self._active_start_session_id != session_id:
      return False
    if now_ns - self._start_started_ns >= START_MAX_DURATION_NS:
      self._finish_start(session_id)
      return False
    base_a_target = float(plan.aTarget)
    requested_accel = float(np.clip(float(sm["carState"].vCruise) / 3.6 - v_ego, 0.0, START_MAX_ACCEL))
    if requested_accel <= 0.0:
      return False

    times = self._times(len(plan.speeds))
    start_speeds, start_accels, _ = self._profile.build_release(
      v_ego=v_ego, base_accel=requested_accel, times=times,
      preserve_positive_accel=True,
    )
    start_a_target = float(np.interp(self._actuator_delay + 0.05, times, start_accels))
    # A rolling start ramps up out of the current braking at START_JERK_LIMIT instead of stepping to >= 0.
    floor = min(0.0, start_a_target) if self._rolling_start_session_id == session_id else 0.0
    final_a_target = float(np.clip(max(base_a_target, start_a_target), floor, START_MAX_ACCEL))

    plan.speeds = start_speeds.tolist()
    plan.accels = start_accels.tolist()
    plan.jerks = self._padded_jerks(start_accels, times, len(plan.jerks)).tolist()
    plan.aTarget = final_a_target
    plan.shouldStop = False
    plan.allowThrottle = bool(plan.allowThrottle)

    self._was_stopping = False
    self.diagnostics.action = TrafficPlanAction.start
    self.diagnostics.applied = True
    self.diagnostics.start_applied = True
    self.diagnostics.traffic_a_target = start_a_target
    return True

  def _apply_latched_hold(self, plan, sm, now_ns: int) -> None:
    v_ego = float(sm["carState"].vEgo)
    should_stop = self._hold_latched_should_stop or v_ego <= 0.3
    traffic_a_target = self._apply_stop_constraint(
      plan, sm, now_ns,
      remaining_distance=0.0,
      hold=should_stop,
      terminal=True,
    )
    self._hold_latched_should_stop = should_stop
    self.diagnostics.action = TrafficPlanAction.hold
    self.diagnostics.applied = True
    self.diagnostics.event_id = self._held_event_id
    self.diagnostics.traffic_a_target = traffic_a_target
    self.diagnostics.terminal_catch_active = v_ego > 0.01

  def _apply_invalid_motion_fallback(self, plan) -> None:
    holding = self._hold_latched
    owned_stop = bool(holding or self._armed_stop_session_id != 0 or self._was_stopping)
    self._profile.reset()
    if not owned_stop:
      return
    # Motion geometry is unusable, so do not synthesize a trajectory. Preserve
    # the last owned STOP's minimum current-control contract instead: never add
    # throttle, never turn a known standstill HOLD into a resume, and never let
    # Traffic itself introduce a positive acceleration.
    plan.aTarget = min(float(plan.aTarget), 0.0)
    if holding and self._hold_latched_should_stop:
      plan.shouldStop = True
    plan.allowThrottle = False
    self.diagnostics.action = TrafficPlanAction.hold if holding else TrafficPlanAction.stop
    self.diagnostics.traffic_a_target = 0.0

  def _apply_pre_arm_coast(self, plan, base_a_target: float, now_ns: int) -> None:
    """Tighten-only: do not accelerate toward a confirmed RED that will own a STOP within PRE_ARM_COAST_S."""
    dt = self._output_dt(now_ns)
    reference = base_a_target if dt is None else self._last_published_a_target
    # Lift throttle gently (STOP_RELEASE_JERK) and never brake: the cap stops at 0 m/s^2.
    cap = max(0.0, reference - STOP_RELEASE_JERK * (dt or self._profile.planner_dt))
    if float(plan.aTarget) <= cap:
      return
    plan.aTarget = cap
    self.diagnostics.action = TrafficPlanAction.stop
    self.diagnostics.applied = True
    self.diagnostics.traffic_a_target = cap

  def _apply_release(self, plan, sm, now_ns: int) -> None:
    if not self._was_stopping:
      self._profile.reset()
      return
    if self._profile.previous_accel is None and self._output_dt(now_ns) is not None:
      self._profile.previous_accel = self._last_published_a_target
    base_speeds = np.asarray(plan.speeds, dtype=float)
    base_accels = np.asarray(plan.accels, dtype=float)
    times = self._times(len(base_speeds))
    release_speeds, release_accels, _ = self._profile.build_release(
      v_ego=float(sm["carState"].vEgo), base_accel=float(plan.aTarget), times=times,
    )
    final_speeds = np.minimum(base_speeds, release_speeds)
    final_accels = np.minimum(base_accels, release_accels)
    release_a_target = float(np.interp(self._actuator_delay + 0.05, times, release_accels))
    final_a_target = min(float(plan.aTarget), release_a_target)
    constrained = bool(
      final_a_target < float(plan.aTarget) - 1e-3
      or np.any(final_speeds < base_speeds - 1e-3)
      or np.any(final_accels < base_accels - 1e-3)
    )
    if not constrained:
      self._was_stopping = False
      self._profile.reset()
      return
    plan.speeds = final_speeds.tolist()
    plan.accels = final_accels.tolist()
    plan.jerks = self._padded_jerks(final_accels, times, len(plan.jerks)).tolist()
    plan.aTarget = final_a_target
    self.diagnostics.action = TrafficPlanAction.release
    self.diagnostics.applied = True
    self.diagnostics.traffic_a_target = release_a_target

  def apply(self, plan, sm, now_ns: int | None = None) -> None:
    now_ns = time.monotonic_ns() if now_ns is None else now_ns
    base_snapshot = self._plan_snapshot(plan)
    base_a_target = float(plan.aTarget)
    self.diagnostics = TrafficPlanDiagnostics(base_a_target=base_a_target, final_a_target=base_a_target)
    traffic = self._traffic(sm, now_ns)
    self._set_diagnostics_from_traffic(traffic)

    if traffic is None:
      self._traffic_service_gap = True
    elif self._traffic_service_gap:
      # Preserve a latched terminal STOP while the publisher is absent, but
      # never let its executor/session identity leak through recovery. The
      # producer may have restarted and reused numeric event/session IDs.
      recovery_v_ego = float(sm["carState"].vEgo)
      preserve_terminal_latch = bool(
        self._hold_latched
        and math.isfinite(recovery_v_ego)
        and recovery_v_ego <= TERMINAL_MAX_SPEED
        and int(traffic.phase) in STOP_CONTROL_PHASES
      )
      preserve_should_stop = self._hold_latched_should_stop
      self._reset_control_state()
      if preserve_terminal_latch:
        # This is deliberately identity-free. It preserves only the minimum
        # low-speed braking contract until a valid STOP can be re-established;
        # it cannot make a restarted producer's reused session look owned.
        self._hold_latched = True
        self._hold_latched_should_stop = preserve_should_stop
      self._traffic_service_gap = False

    if traffic is not None and int(traffic.mode) not in (
      int(TrafficControlMode.stopOnly), int(TrafficControlMode.stopGo),
    ):
      self._reset_control_state()
      self.diagnostics.final_a_target = float(plan.aTarget)
      self.diagnostics.should_stop = bool(plan.shouldStop)
      return

    event_passed = bool(
      traffic is not None and int(traffic.phase) in (TrafficControlPhase.passed, TrafficControlPhase.driverPass)
    )
    if event_passed:
      self._reset_control_state()
      self.diagnostics.final_a_target = float(plan.aTarget)
      self.diagnostics.should_stop = bool(plan.shouldStop)
      return

    driver_allows_stop = self._driver_allows_stop(sm)
    signal_release = bool(
      traffic is not None and int(traffic.stopSessionId) > 0
      and int(traffic.phase) == int(TrafficControlPhase.release) and int(traffic.lightState) == 2
    )
    confirmed_release = bool(signal_release and int(traffic.stopSessionId) == self._held_session_id)
    if confirmed_release:
      self._hold_latched = False
      self._hold_latched_should_stop = False
    elif not driver_allows_stop:
      self._hold_latched = False
      self._hold_latched_should_stop = False
      if self._active_start_session_id != 0:
        self._finish_start(self._active_start_session_id)
      self._was_stopping = False
      self._armed_stop_session_id = 0
      self._last_published_a_target = None
      self._profile.reset()
      self.diagnostics.final_a_target = float(plan.aTarget)
      self.diagnostics.should_stop = bool(plan.shouldStop)
      return

    motion_values = [float(sm["carState"].vEgo), float(sm["carState"].aEgo)]
    if traffic is not None:
      motion_values.append(float(traffic.distanceToStopPoint))
    if not all(math.isfinite(value) for value in motion_values):
      if signal_release:
        self._was_stopping = False
        self._armed_stop_session_id = 0
        self._profile.reset()
      else:
        self._apply_invalid_motion_fallback(plan)
      self._finalize_diagnostics(base_snapshot, plan, now_ns)
      return
    trackable_stop = bool(
      traffic is not None and traffic.targetPresent and float(traffic.confidence) >= 0.9
      and int(traffic.phase) in STOP_CONTROL_PHASES
    )
    pre_arm_coast = False
    if trackable_stop:
      session_id = int(traffic.stopSessionId)
      self._seen_stop_session_id = int(traffic.stopSessionId)
      if self._armed_stop_session_id not in (0, session_id):
        self._armed_stop_session_id = 0
      if self._rejected_stop_session_id not in (0, session_id):
        self._rejected_stop_session_id = 0
      if (self._rejected_stop_session_id == session_id and self._rejected_yellow
          and int(traffic.lightState) == 1 and traffic.stopControlAllowed
          and int(traffic.phase) in (TrafficControlPhase.approachRed, TrafficControlPhase.braking)):
        self._rejected_stop_session_id = 0
        self._rejected_yellow = False
        self._red_reassess_session_id = session_id
      decision_pending = session_id not in (self._armed_stop_session_id, self._rejected_stop_session_id)
      if decision_pending:
        phase = TrafficControlPhase(int(traffic.phase))
        remaining_distance = float(traffic.distanceToStopPoint)
        activation_distance = None if phase == TrafficControlPhase.hold else self._traffic_activation_distance(
          sm, yellow_admission=phase in (TrafficControlPhase.yellowStop, TrafficControlPhase.flashingGreenStop),
        )
        inside_horizon = bool(activation_distance is None or remaining_distance <= activation_distance)
        pre_arm_coast = bool(
          not inside_horizon and int(traffic.lightState) == 1 and traffic.stopControlAllowed
          and phase in (TrafficControlPhase.approachRed, TrafficControlPhase.braking)
          and remaining_distance <= activation_distance + PRE_ARM_COAST_S * max(0.0, float(sm["carState"].vEgo))
        )
        if inside_horizon:
          feasible = self._traffic_stop_feasible(sm, remaining_distance, phase,
                                                 red_reassess=self._red_reassess_session_id == session_id)
          if feasible and traffic.stopControlAllowed:
            self._armed_stop_session_id = session_id
          elif not feasible:
            # A confirmed red has a different braking envelope than yellow.
            self._rejected_stop_session_id = session_id
            self._rejected_yellow = phase == TrafficControlPhase.yellowStop
    elif traffic is None or int(traffic.stopSessionId) != self._armed_stop_session_id:
      # Preserve an ownership decision across a transient target/phase/
      # confidence gap only while the publisher still proves the same stop
      # session. Service loss, a new session, or a cleared session cannot
      # inherit the old decision (session counters may restart after a crash).
      self._armed_stop_session_id = 0
    stale_armed_grace = bool(
      trackable_stop and int(traffic.stopSessionId) == self._armed_stop_session_id
      and traffic.stopSafetyAllowed and not traffic.rawObservationFresh
      and 0.0 <= float(traffic.observationAgeMs) <= STOP_EVIDENCE_LOSS_GRACE_S * 1000.0
      and float(traffic.rawDistance) < 255.0
    )
    active_stop = bool(
      trackable_stop and int(traffic.stopSessionId) == self._armed_stop_session_id
      and (traffic.stopControlAllowed or stale_armed_grace) and driver_allows_stop
    )
    if trackable_stop:
      self._update_go_lead_gate(plan, sm, int(traffic.stopSessionId), now_ns)
    queue_follow = bool(active_stop and self._queue_follow_owns_motion(plan, sm, traffic, now_ns))
    if active_stop and not queue_follow:
      self._apply_stop(plan, sm, traffic, now_ns)
    elif queue_follow:
      # A currently confirmed close queue lead owns motion while the vehicle
      # remains outside the personality-aware stop-line braking guard. Keep the
      # Traffic session armed so its normal STOP resumes before the guard is
      # consumed, without a hard ownership switch at 0.3 m/s.
      self._was_stopping = False
      self._profile.reset()
    elif traffic is not None and bool(traffic.plannerStartRequested) and int(traffic.lightState) == 2:
      start_session_id = int(traffic.stopSessionId)
      continuing_start = bool(
        start_session_id > 0 and self._active_start_session_id == start_session_id
      )
      rolling_start = bool(continuing_start and self._rolling_start_session_id == start_session_id)
      # The moving threshold separates a newly observed rolling green from a
      # standstill GO; an active same-session GO retains its 2.5 m/s / 3 s bounds.
      if float(sm["carState"].vEgo) > MOVING_GREEN_SPEED and (rolling_start or not continuing_start):
        self._apply_moving_green(plan, sm, traffic, now_ns, base_a_target, rolling_start)
      elif not self._apply_start(plan, sm, traffic, now_ns):
        self._profile.reset()
        self._was_stopping = False
    elif signal_release:
      self._hold_latched = False
      self._hold_latched_should_stop = False
      self._was_stopping = False
      self._armed_stop_session_id = 0
      self._profile.reset()
    elif (self._hold_latched and float(sm["carState"].vEgo) <= TERMINAL_MAX_SPEED
          and driver_allows_stop):
      self._apply_latched_hold(plan, sm, now_ns)
    else:
      if self._active_start_session_id != 0:
        self._finish_start(self._active_start_session_id)
      self._apply_release(plan, sm, now_ns)
      if pre_arm_coast and driver_allows_stop and base_a_target > 0.0:
        self._apply_pre_arm_coast(plan, base_a_target, now_ns)

    self._finalize_diagnostics(base_snapshot, plan, now_ns)

  def annotate_plan_sp(self, plan_sp) -> None:
    diagnostics = self.diagnostics
    plan_sp.aTarget = diagnostics.final_a_target
    target = plan_sp.teslaTrafficControl
    target.mode = diagnostics.mode
    target.phase = diagnostics.phase
    target.active = diagnostics.action != TrafficPlanAction.none
    target.shadow = False
    target.applied = diagnostics.applied
    target.shouldStop = diagnostics.should_stop
    target.remainingDistance = diagnostics.remaining_distance
    target.rawDistance = diagnostics.raw_distance
    target.stopReference = diagnostics.stop_reference
    target.lightState = diagnostics.light_state
    target.sourceBus = diagnostics.source_bus
    target.quality = diagnostics.quality
    target.constraintAccel = diagnostics.traffic_a_target
    target.action = int(diagnostics.action)
    target.baseATarget = diagnostics.base_a_target
    target.finalATarget = diagnostics.final_a_target
    target.startRequested = diagnostics.start_requested
    target.startApplied = diagnostics.start_applied
    target.startBlockReason = int(diagnostics.start_block_reason)
    target.eventId = diagnostics.event_id
    target.terminalCatchActive = diagnostics.terminal_catch_active
    target.stopSessionId = diagnostics.stop_session_id
    target.directionUnknown = diagnostics.direction_unknown
    target.driverOverrideActive = diagnostics.driver_override_active
    target.canRemaining = diagnostics.can_remaining
    target.stationInnovation = diagnostics.station_innovation
    target.stopControlAllowed = diagnostics.stop_control_allowed
    target.stopSafetyAllowed = diagnostics.stop_safety_allowed
    target.rawObservationFresh = diagnostics.raw_observation_fresh
    target.rawObservationAgeMs = diagnostics.raw_observation_age_ms
    target.stopDirectionUnknown = diagnostics.stop_direction_unknown


def create_final_plan_arbitrator(CP, params) -> FinalPlanArbitrator | None:
  if CP.brand != "tesla" or not params.get_bool(TRAFFIC_SIGNAL_CONTROL_PARAM):
    return None
  return FinalPlanArbitrator(CP)
