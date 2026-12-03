"""Tesla auto-overtake (TeslaAutoOvertake, opt-in; needs TeslaChCan and CH turn signals).

A slow 0x5D9 mux 4 lead plus a clear 0x239 passing lane, confirmed over a closing-speed-scaled dwell (0.6-1.5 s), requests
one turn-stalk pulse, then a 10 s cooldown. TurnSignalArbiter owns the 0x249 pulse; this class only decides when and which
way. Comparable target clearances rank eligible sides, with left as the tie-break. Driver input, a blinker, a lane change in
progress, a navigation request or a fresh 0x24A intent stops it immediately.

It never starts below the configurable TeslaAutoOvertakeMinSpeedKph (default 20 km/h), near a stop-type traffic control
(Tesla 0x2B9 traffic-control distance, latched and dead-reckoned through brief dropouts), while the model or radar shows the
lead stopping, or close to a navigation junction (RouteLanePolicy: both sides near it, the side away from the turn on the
approach, where a lead slower than ~11 km/h or braking hard also blocks both sides).

Unlike the permissive 0x24A path (only an explicit fresh CH block stops it), a self-initiated overtake needs affirmative fresh
evidence: finite inputs, a fresh valid modelV2, a fresh native bus 2 0x39B blind-spot clear for the passing side, 0x239
actively using that side's line, and fresh 0x247 or 0x399 status.

A side stays latched after a near 0x5D9 mux 4 side target (<= 12 m) was seen or vanished / jumped away, since that is a car
sliding into the blind-spot transition zone before 0x39B reports it, and for 1.5 s after any blind-spot warning clears.
"""
import math
from enum import IntEnum

from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.sunnypilot.selfdrive.car.tesla.ch_frames import GEOMETRY_FORK_SELECTED, GEOMETRY_LINE_USABLE
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import overtake_side_blocks, sm_fresh
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT
from openpilot.sunnypilot.selfdrive.controls.lib.route_lane_policy import DistanceLatch


class OvertakeState(IntEnum):  # carStateSP.teslaLaneGate.autoOvertakeState
  OFF = 0
  EVALUATING = 1
  OVERTAKING_LEFT = 2
  OVERTAKING_RIGHT = 3
  BLOCKED = 4
  COOLDOWN = 5


class OvertakeReason(IntEnum):  # carStateSP.teslaLaneGate.autoOvertakeReason
  NONE = 0
  DISABLED = 1
  LOW_SPEED = 2
  NO_SLOW_LEAD = 3
  NO_PASSING_LANE = 4
  LANE_BLOCKED = 5
  TARGET_LANE_OCCUPIED = 6
  HIGH_CURVATURE = 7
  NAV_CONFLICT = 8
  COOLDOWN = 9
  READY = 10
  TRAFFIC_CONTROL = 11
  LEAD_STOPPING = 12
  NAV_ROUTE = 13


OVERTAKE_CONFIRM_MIN_NS = 600_000_000  # 0.6 s when closing quickly or large speed gain (proactive before braking)
OVERTAKE_CONFIRM_MAX_NS = 1_500_000_000  # 1.5 s when cruising steadily behind a moderately slow lead
OVERTAKE_CONFIRM_NS = OVERTAKE_CONFIRM_MIN_NS
OVERTAKE_COOLDOWN_NS = 10_000_000_000
OVERTAKE_SHOW_NS = 5_000_000_000  # the HUD keeps "Overtaking" this long, then shows the cooldown
EVAL_GAP_NS = 250_000_000  # a longer gap between evaluations restarts the dwell
INVALIDATE_GRACE_NS = 400_000_000  # soft view-range dropout tolerance; safety vetoes still abort immediately
MIN_SPEED_KPH_DEFAULT, MIN_SPEED_KPH_MIN, MIN_SPEED_KPH_MAX = 20, 20, 100  # TeslaAutoOvertakeMinSpeedKph
MIN_SPEED = MIN_SPEED_KPH_DEFAULT * CV.KPH_TO_MS  # avoid triggering overtakes in low-speed traffic crawls
MIN_SPEED_HYSTERESIS_MS = 3.0 * CV.KPH_TO_MS  # lower hold floor once already evaluating
MAX_LEAD_DX_MIN, MAX_LEAD_DX_MAX = 65.0, 120.0  # proactive lookahead scales with speed & closing rate
MAX_LEAD_DX, MAX_LEAD_VX_REL = MAX_LEAD_DX_MIN, 1.5
EARLY_LEAD_TTC_MAX_S = 14.0  # beyond 65 m, require closing within 14 s TTC or within ~3.5 s headway
EARLY_LEAD_HEADWAY_S = 3.5
MIN_VIEW_ENTER_LO, MIN_VIEW_ENTER_HI = 15, 22  # m, speed-scaled 0x239 DAS_virtualLaneViewRange
VIEW_HYSTERESIS_M = 4  # m lower hold floor once already evaluating
MAX_CURVATURE = 0.0035  # 1/m (~285 m radius)
OBJ_LENGTH_M, D_SAFETY_M = 5.0, 7.0  # d_lb_car = d_rel + obj_length + d_safety
CLEAR_MARGIN_M, CLEAR_MIN_M = OBJ_LENGTH_M + D_SAFETY_M, 30.0
OPEN_LANE_DX_M = 200.0  # effective free distance when NO_TARGET is reported in a clear side lane
SIDE_HARD_MIN_M = 20.0  # a side target this close is occupied whatever its speed
SIDE_PENDING_MAX_NS = 1_500_000_000  # a lone blocking side estimate holds the pulse this long for the next 1 Hz estimate
SIDE_TRACK_DT_MIN_S, SIDE_TRACK_DT_MAX_S = 0.25, 2.5
SIDE_TRACK_JUMP_M, SIDE_TRACK_MAX_VREL = 25.0, 40.0
FORK_SELECTED, LINE_USABLE = GEOMETRY_FORK_SELECTED, GEOMETRY_LINE_USABLE
MODEL_FRESH_NS = 200_000_000
DIRECTION_CODES = {0: 0, LEFT: 1, RIGHT: 2}
# Traffic control (Layer A): STOP_SIGN, TRAFFIC_LIGHT, YIELD, CROSSWALK, PEDESTRIAN_CROSSING, ALL_WAY_STOP_SIGN.
# 0 INVALID, 1 UNKNOWN, 17 NO_STOP and the implicit-geometry types 20 / 22 never veto.
TC_VETO_TYPES = frozenset((2, 3, 4, 5, 9, 14))
TC_VETO_DIST_M = 100.0  # any stop-type control (red / yellow lights included) vetoes this close ...
TC_VETO_TIME_S = 5.0  # ... or within this much travel at highway speed (100 m is only 3.6 s at 100 km/h)
TC_MAX_VALID_DIST_M = 200.0  # real rlogs carry 254 / 255 distance sentinels
TC_LATCH_MAX_AGE_NS = 30_000_000_000
TC_LATCH_CLEAR_PAST_M = -30.0
LEAD_MATCH_DX_M = 5.0  # radar leadOne matches the 0x5D9 lead by distance only
LEAD_PROJECT_S = 3.0  # the lead must still be slow this far ahead (its own acceleration only, never ego's)
LEAD_STOPPED_MS = 1.0  # 1 Hz 0x5D9 lags: never overtake a lead the radar already sees stopped
TURN_SLOW_LEAD_MS = 3.0  # ~11 km/h: near a navigation turn, a lead this slow is queueing for the junction
TURN_LEAD_BRAKE_MS2 = -1.0
# Field 0000002a seg 7: mux 4 right 0.625 m, 0.53 s later 0 (then a far 52.75 m car); 0x39B warned only 1.74 s after the 0.
NEAR_SIDE_VANISH_DX_M = 12.0
NEAR_SIDE_VANISH_JUMP_M = 15.0
NEAR_SIDE_VANISH_HOLD_NS = 3_500_000_000
BLINDSPOT_CLEAR_HOLD_NS = 1_500_000_000


def lead_speed_margin(v_lead: float, active: bool = False) -> float:
  """Speed advantage over lead (m/s) required to activate/keep evaluating, negatively correlated with lead speed."""
  activate = max(1.2, min(2.0, 2.27 - 0.0533 * max(v_lead, 0.0)))
  return max(0.7, activate - 0.4) if active else activate


def max_lead_dx(v_ego: float, vx_rel: float) -> float:
  """Proactive lookahead distance (m): starts planning before longitudinal braking at highway speeds."""
  closing = max(0.0, -vx_rel)
  return max(MAX_LEAD_DX_MIN, min(MAX_LEAD_DX_MAX, max(v_ego, 0.0) * 3.6 + closing * 3.5))


def confirm_duration_ns(v_cruise: float, v_lead: float, vx_rel: float) -> int:
  """Dynamic confirmation dwell: faster when closing quickly or when passing yields a large speed gain."""
  closing = max(0.0, -vx_rel)
  gain = max(0.0, v_cruise - v_lead)
  urgency = max(closing * 1.15, 0.45 * gain)
  seconds = max(OVERTAKE_CONFIRM_MIN_NS / 1e9, min(OVERTAKE_CONFIRM_MAX_NS / 1e9, 1.5 - 0.22 * urgency))
  return int(round(seconds * 1e9))


def min_view_range(v_ego: float, active: bool = False) -> int:
  """Speed-scaled 0x239 view-range floor with Schmitt-trigger hysteresis while evaluating."""
  enter = max(MIN_VIEW_ENTER_LO, min(MIN_VIEW_ENTER_HI, int(max(v_ego, 0.0) * 1.1)))
  return max(10, enter - VIEW_HYSTERESIS_M) if active else enter


class _SideTargetTracker:
  """Estimate relative velocity of an adjacent-lane target from consecutive fresh 0x5D9 mux 4 distance readings."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.last_dx = 0.0
    self.last_ns = 0
    self.v_rel = 0.0
    self.valid = False
    self.raw = (None, None)  # (latest, previous) raw estimates; occupancy needs both to agree

  def update(self, dx: float, sample_ns: int, explicit_frame_ts: bool) -> float | None:
    if not (math.isfinite(dx) and dx > 0.0):
      self.reset()
      return None
    if self.last_ns <= 0 or sample_ns < self.last_ns:
      self.last_dx, self.last_ns, self.valid, self.raw = dx, sample_ns, False, (None, None)
      return None
    dt = (sample_ns - self.last_ns) / 1e9
    if dt > SIDE_TRACK_DT_MAX_S:
      self.last_dx, self.last_ns, self.valid, self.raw = dx, sample_ns, False, (None, None)
      return None
    min_dt = SIDE_TRACK_DT_MIN_S if explicit_frame_ts else 0.8
    if dt >= min_dt and (explicit_frame_ts or abs(dx - self.last_dx) >= 0.05 or dt >= 1.0):
      delta = dx - self.last_dx
      raw_v_rel = delta / dt
      if abs(delta) > SIDE_TRACK_JUMP_M or abs(raw_v_rel) > SIDE_TRACK_MAX_VREL:
        self.valid, self.raw = False, (None, None)
      else:
        self.v_rel = raw_v_rel if not self.valid else (0.55 * raw_v_rel + 0.45 * self.v_rel)
        self.valid = True
        self.raw = (raw_v_rel, self.raw[0])
      self.last_dx, self.last_ns = dx, sample_ns
    return self.v_rel if self.valid else None


class TeslaAutoOvertake:
  def __init__(self):
    self.enabled = False
    self.last_overtake_ns: int | None = None
    self.last_direction = 0
    self.candidate = 0
    self.confirm_elapsed_ns = 0
    self.last_eval_ns = 0
    self.invalid_since_ns: int | None = None
    self.pending_since_ns: int | None = None
    self.state, self.reason, self.direction = OvertakeState.OFF, OvertakeReason.DISABLED, 0
    self._side_trackers = {LEFT: _SideTargetTracker(), RIGHT: _SideTargetTracker()}
    self.min_speed_ms = MIN_SPEED
    self._tc_latch = DistanceLatch()
    self._reset_side_holds()

  def _reset_side_holds(self) -> None:
    self._near_side_dx = {LEFT: 0.0, RIGHT: 0.0}  # last fresh mux 4 near (0, 12 m] side target, 0: none
    self._near_side_frame_ns = 0
    self._near_side_hold_until = {LEFT: 0, RIGHT: 0}
    self._blindspot_hold_until = {LEFT: 0, RIGHT: 0}

  def _update_side_holds(self, cs, gate, now_ns: int) -> None:
    """Every enabled cycle: latch a side NEAR_SIDE_VANISH_HOLD_NS on a near mux 4 side target or its vanish / jump away,
    and BLINDSPOT_CLEAR_HOLD_NS past any blind-spot warning on it."""
    for direction, side in ((LEFT, "Left"), (RIGHT, "Right")):
      if getattr(cs, f"{side.lower()}Blindspot", False) or getattr(gate, f"blindSpotWarn{side}", False):
        self._blindspot_hold_until[direction] = now_ns + BLINDSPOT_CLEAR_HOLD_NS
    frame_ns = int(getattr(gate, "carLogMux4Ns", 0) or 0)
    if not gate.carLogMux4Fresh or (frame_ns > 0 and frame_ns == self._near_side_frame_ns):
      return  # each mux 4 frame is judged once; stale data neither latches nor forgets a near target
    self._near_side_frame_ns = frame_ns
    for direction, dx in ((LEFT, gate.leftLaneTargetDx), (RIGHT, gate.rightLaneTargetDx)):
      dx = float(dx) if math.isfinite(dx) else 0.0
      near, previous = 0.0 < dx <= NEAR_SIDE_VANISH_DX_M, self._near_side_dx[direction]
      if near or (previous > 0.0 and (dx <= 0.0 or dx - previous > NEAR_SIDE_VANISH_JUMP_M)):
        self._near_side_hold_until[direction] = now_ns + NEAR_SIDE_VANISH_HOLD_NS
      self._near_side_dx[direction] = dx if near else 0.0

  def set_min_speed_kph(self, kph: int) -> None:
    self.min_speed_ms = max(MIN_SPEED_KPH_MIN, min(MIN_SPEED_KPH_MAX, int(kph))) * CV.KPH_TO_MS

  def _set(self, state: OvertakeState, reason: OvertakeReason, direction: int = 0) -> int:
    self.state, self.reason, self.direction = state, reason, direction
    self.candidate = 0  # any hard failure restarts the confirmation dwell
    self.confirm_elapsed_ns = 0
    self.invalid_since_ns = None
    self.pending_since_ns = None
    return 0

  def set_enabled(self, enabled: bool) -> None:
    if not enabled:
      self._set(OvertakeState.OFF, OvertakeReason.DISABLED)
      for tracker in self._side_trackers.values():
        tracker.reset()
      self._tc_latch.reset()
      self._reset_side_holds()
    self.enabled = enabled

  def preempt(self) -> None:
    """0x24A or navigation owns the stalk this cycle."""
    if self.enabled:
      self._set(OvertakeState.BLOCKED, OvertakeReason.NAV_CONFLICT)

  def abort(self, reason: OvertakeReason = OvertakeReason.LANE_BLOCKED) -> None:
    """The pulse was cut short: never show "Overtaking" for it; the cooldown still applies."""
    self.last_direction = 0
    self._set(OvertakeState.BLOCKED if self.enabled else OvertakeState.OFF,
              reason if self.enabled else OvertakeReason.DISABLED)

  def _update_side_speeds(self, gate, now_ns: int) -> dict[int, tuple | None]:
    """Adjacent-lane relative speeds from 0x5D9 mux 4 (or explicit gate velocity overrides if provided):
    (smoothed, latest raw, previous raw or None), or None before the first estimate."""
    if not gate.carLogMux4Fresh:
      for tracker in self._side_trackers.values():
        tracker.reset()
      return {LEFT: None, RIGHT: None}
    frame_ns = int(getattr(gate, "carLogMux4Ns", 0) or 0)
    explicit_ts = frame_ns > 0
    sample_ns = frame_ns if explicit_ts else now_ns
    out: dict[int, tuple | None] = {}
    for direction, dx_attr, vrel_attr in (
        (LEFT, "leftLaneTargetDx", "leftLaneTargetVxRel"),
        (RIGHT, "rightLaneTargetDx", "rightLaneTargetVxRel")):
      explicit_vrel = getattr(gate, vrel_attr, None)
      if explicit_vrel is not None and math.isfinite(explicit_vrel):
        out[direction] = (float(explicit_vrel),) * 3
      else:
        tracker = self._side_trackers[direction]
        smoothed = tracker.update(float(getattr(gate, dx_attr, 0.0)), sample_ns, explicit_ts)
        out[direction] = None if smoothed is None else (smoothed, *tracker.raw)
    return out

  def _traffic_control_blocked(self, traffic_control, v_ego: float, now_ns: int) -> bool:
    """A fresh stop-type control within max(TC_VETO_DIST_M, TC_VETO_TIME_S of travel) vetoes and latches its distance; an
    unavailable or invalid reading (occluded, passing the intersection) holds the latch."""
    if (traffic_control is not None and traffic_control.available and traffic_control.control_type in TC_VETO_TYPES and
        0.0 <= traffic_control.distance <= TC_MAX_VALID_DIST_M):
      limit_m = max(TC_VETO_DIST_M, TC_VETO_TIME_S * v_ego)
      frame_ns = int(getattr(traffic_control, "frame_mono_time", 0) or 0)
      sample_id = frame_ns if frame_ns > 0 else None
      # A latched stop line stays latched when the speed-scaled range shrinks under a repeated observation of it.
      if traffic_control.distance <= limit_m or self._tc_latch.active:
        # A fresh signal farther than the latch must not erase a closer latched stop line ego has not cleared yet.
        if self._tc_latch.active and traffic_control.distance > self._tc_latch.remaining_m + 30.0:
          return self._tc_latch.step(v_ego, now_ns, max_age_ns=TC_LATCH_MAX_AGE_NS, clear_past_m=TC_LATCH_CLEAR_PAST_M)
        return self._tc_latch.observe(traffic_control.distance, now_ns, sample_id=sample_id, v_ego=v_ego,
                                      max_age_ns=TC_LATCH_MAX_AGE_NS, clear_past_m=TC_LATCH_CLEAR_PAST_M)
      self._tc_latch.reset()
      return False
    return self._tc_latch.step(v_ego, now_ns, max_age_ns=TC_LATCH_MAX_AGE_NS, clear_past_m=TC_LATCH_CLEAR_PAST_M)

  def _radar_lead_veto(self, cs, gate, sm, sm_now_ns: int, prefer_log_time: bool, in_turn_approach: bool,
                       v_lead: float | None = None, v_cruise: float | None = None,
                       margin: float = 0.0) -> tuple[OvertakeState, OvertakeReason] | None:
    """Distance-only radar lead checks shared by evaluation (v_cruise given) and active-pulse recheck."""
    if sm.valid.get('radarState') and sm_fresh(sm, 'radarState', sm_now_ns, MODEL_FRESH_NS, prefer_log_time):
      lead = sm['radarState'].leadOne
      matched = (lead.present and (abs(lead.dRel - gate.leadTargetDx) <= LEAD_MATCH_DX_M
                                   if (gate.carLogMux4Fresh and gate.leadTargetDx > 0.0) else lead.dRel <= MAX_LEAD_DX_MIN))
      if matched:
        radar_v_lead = getattr(lead, 'vLeadK', None)
        if radar_v_lead is None or not math.isfinite(radar_v_lead):
          radar_v_lead = getattr(lead, 'vLead', None)
        if radar_v_lead is None or not math.isfinite(radar_v_lead):
          radar_v_lead = cs.vEgo + lead.vRel
        if v_cruise is not None:
          # Wait in lane when the lead will no longer be slow; ego's own braking says nothing about the lead.
          v_lead_future = radar_v_lead + lead.aLeadK * LEAD_PROJECT_S
          if not math.isfinite(v_lead_future) or v_cruise - v_lead_future < margin:
            return OvertakeState.OFF, OvertakeReason.NO_SLOW_LEAD
        if math.isfinite(radar_v_lead) and radar_v_lead < LEAD_STOPPED_MS:
          return OvertakeState.OFF, OvertakeReason.LEAD_STOPPING
        if in_turn_approach:
          min_v_lead = min(v_lead, radar_v_lead) if (v_lead is not None and math.isfinite(radar_v_lead)) else (
            radar_v_lead if math.isfinite(radar_v_lead) else v_lead)
          if ((min_v_lead is not None and min_v_lead < TURN_SLOW_LEAD_MS) or
              (math.isfinite(lead.aLeadK) and lead.aLeadK < TURN_LEAD_BRAKE_MS2)):
            return OvertakeState.BLOCKED, OvertakeReason.LEAD_STOPPING
    if in_turn_approach and v_lead is not None and v_lead < TURN_SLOW_LEAD_MS:
      return OvertakeState.BLOCKED, OvertakeReason.LEAD_STOPPING
    return None

  def mid_pulse_veto_reason(self, cs, gate, sm, now_ns: int, sm_now_ns: int, prefer_log_time: bool,
                            direction: int, traffic_control=None, route_decision=None) -> OvertakeReason:
    """Recheck hard CH, traffic-control, shouldStop, route-lane and stopped/turn-slow lead vetoes mid-pulse."""
    if gate is not None and overtake_side_blocks(gate, "Left" if direction == LEFT else "Right"):
      return OvertakeReason.LANE_BLOCKED
    v_ego = cs.vEgo if math.isfinite(cs.vEgo) else 0.0
    if self._traffic_control_blocked(traffic_control, v_ego, now_ns):
      return OvertakeReason.TRAFFIC_CONTROL
    if sm_fresh(sm, 'modelV2', sm_now_ns, MODEL_FRESH_NS, prefer_log_time):
      if getattr(getattr(sm['modelV2'], 'action', None), 'shouldStop', False):
        return OvertakeReason.TRAFFIC_CONTROL
    if route_decision is not None and (route_decision.block_both or route_decision.forbidden_dir == direction):
      return OvertakeReason.NAV_ROUTE
    in_turn_approach = bool(route_decision is not None and route_decision.in_turn_approach)
    v_lead = (v_ego + gate.leadTargetVxRel) if (gate is not None and gate.carLogMux4Fresh and gate.leadTargetVxRelValid) else None
    if gate is not None:
      radar_veto = self._radar_lead_veto(cs, gate, sm, sm_now_ns, prefer_log_time, in_turn_approach, v_lead)
      if radar_veto is not None and radar_veto[1] == OvertakeReason.LEAD_STOPPING:
        return OvertakeReason.LEAD_STOPPING
    return OvertakeReason.NONE

  def _pick_side(self, cs, gate, now_ns: int, ch_available, route_lane_allowed,
                 v_cruise: float, v_lead: float, side_vrels: dict[int, tuple | None],
                 route_forbidden_dir: int = 0) -> tuple[int, OvertakeReason, bool, bool]:
    """Returns (direction, reason, soft_view_drop, pending). pending: the chosen side has a lone blocking estimate.
    Ranks eligible lanes by passable speed, catch horizon, and clearance."""
    if not gate.ordinaryRoad or not gate.lanesFresh:
      return 0, OvertakeReason.NO_PASSING_LANE, False, False
    if gate.virtualLaneViewRange < min_view_range(cs.vEgo, active=bool(self.candidate)):
      return 0, OvertakeReason.NO_PASSING_LANE, True, False
    if not (gate.laneStatusFresh or gate.autoLaneStatusFresh):
      return 0, OvertakeReason.LANE_BLOCKED, False, False  # 0x247 and 0x399 both stale: solid lines and CH blocks are unknown
    clear_dx = max(gate.leadTargetDx + CLEAR_MARGIN_M, CLEAR_MIN_M)
    t_surpass = max(2.5, min(8.0, (gate.leadTargetDx + CLEAR_MARGIN_M) / max(v_cruise - v_lead, 2.0)))
    reasons = []
    candidates = []
    route_blocked = False
    for direction, side, exists, usage, fork, blindspot, side_dx in (
        (LEFT, "Left", gate.leftLaneExists, gate.leftLineUsage, gate.leftFork, cs.leftBlindspot, gate.leftLaneTargetDx),
        (RIGHT, "Right", gate.rightLaneExists, gate.rightLineUsage, gate.rightFork, cs.rightBlindspot, gate.rightLaneTargetDx)):
      if route_lane_allowed is not None and not route_lane_allowed(direction):
        continue
      if not exists or usage not in LINE_USABLE or fork == FORK_SELECTED:
        continue
      if direction == route_forbidden_dir:
        route_blocked = True  # an existing passing lane the navigation route needs us to stay away from
        continue
      if (overtake_side_blocks(gate, side, blindspot=blindspot) or not ch_available(direction, now_ns) or
          now_ns < self._blindspot_hold_until[direction]):
        reasons.append(OvertakeReason.LANE_BLOCKED)
        continue
      if now_ns < self._near_side_hold_until[direction]:
        reasons.append(OvertakeReason.TARGET_LANE_OCCUPIED)
        continue
      speeds = side_vrels.get(direction) if side_dx > 0.0 else None
      if 0.0 < side_dx < (SIDE_HARD_MIN_M if speeds is not None else clear_dx):  # 0 = NO_TARGET
        reasons.append(OvertakeReason.TARGET_LANE_OCCUPIED)
        continue
      side_vrel, pending = None, False
      if speeds is not None:
        # Occupied when the target is still inside clear_dx after t_surpass. Two consecutive blocking raw estimates
        # veto; a lone one (1 Hz noise) keeps the dwell running but holds the pulse until the next estimate decides.
        side_vrel, latest, previous = speeds
        if side_dx + latest * t_surpass < clear_dx:
          if side_dx < clear_dx or (previous is not None and side_dx + previous * t_surpass < clear_dx):
            reasons.append(OvertakeReason.TARGET_LANE_OCCUPIED)
            continue
          pending = True
      if side_dx <= 0.0:
        # Empty target lane: full cruise speed and open lookahead beat an occupied slower lane.
        passable_speed = v_cruise
        free_horizon_s = 25.0
        effective_dx = OPEN_LANE_DX_M
      elif side_vrel is not None:
        v_side = max(0.0, cs.vEgo + side_vrel)
        passable_speed = min(v_cruise, v_side)
        if v_side >= v_cruise - 0.5:
          free_horizon_s = min(20.0, side_dx / max(cs.vEgo, 5.0) + 12.0)
        else:
          free_horizon_s = min(20.0, side_dx / max(v_cruise - v_side, 0.5))
        effective_dx = min(side_dx, 180.0)
      else:
        # Side target detected but velocity not yet converged: rank below an open lane and order by clearance.
        passable_speed = min(v_cruise, max(v_lead, cs.vEgo))
        free_horizon_s = min(15.0, side_dx / max(v_cruise - v_lead, 2.0))
        effective_dx = min(side_dx, 180.0)
      score = ((passable_speed - v_lead) * 4.0 + free_horizon_s * 1.5 + effective_dx * 0.08 +
               (0.25 if direction == LEFT else 0.0))
      candidates.append((score, direction, pending))
    if candidates:
      _, direction, pending = max(candidates, key=lambda item: item[0])
      return direction, OvertakeReason.READY, False, pending
    if reasons:
      return 0, reasons[0], False, False
    return 0, OvertakeReason.NAV_ROUTE if route_blocked else OvertakeReason.NO_PASSING_LANE, False, False

  def update(self, cs, car_control, gate, sm, now_ns: int, ch_available, ch_conflict: int, nav_active_request: bool,
             sm_now_ns: int | None = None, prefer_log_time: bool = False, route_lane_allowed=None,
             traffic_control=None, route_decision=None) -> int:
    """LEFT (-1) or RIGHT (1) once per overtake, else 0. gate: a teslaLaneGate-like snapshot; ch_available(direction, now_ns).
    now_ns: can clock; sm_now_ns: SubMaster clock for modelV2 freshness (defaults to now_ns).
    traffic_control: TeslaTrafficControlObservation-like snapshot; route_decision: RouteLaneDecision (both optional)."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    if not self.enabled or gate is None or not gate.chEnabled:
      return self._set(OvertakeState.OFF, OvertakeReason.DISABLED)
    side_vrels = self._update_side_speeds(gate, now_ns)
    self._update_side_holds(cs, gate, now_ns)
    # Stepped every enabled cycle so the latched distance dead-reckons even while other vetoes hold.
    tc_blocked = self._traffic_control_blocked(traffic_control, cs.vEgo if math.isfinite(cs.vEgo) else 0.0, now_ns)
    if self.last_overtake_ns is not None and 0 <= now_ns - self.last_overtake_ns < OVERTAKE_COOLDOWN_NS:
      if now_ns - self.last_overtake_ns < OVERTAKE_SHOW_NS and self.last_direction:
        state = OvertakeState.OVERTAKING_LEFT if self.last_direction == LEFT else OvertakeState.OVERTAKING_RIGHT
        return self._set(state, OvertakeReason.READY, self.last_direction)
      return self._set(OvertakeState.COOLDOWN, OvertakeReason.COOLDOWN)

    model = sm['modelV2']
    if (not (car_control.enabled and car_control.latActive and cs.canValid) or
        not sm_fresh(sm, 'modelV2', sm_now_ns, MODEL_FRESH_NS, prefer_log_time) or
        cs.steeringPressed or cs.gasPressed or cs.brakePressed or cs.leftBlinker or cs.rightBlinker or
        str(model.meta.laneChangeState) != 'off'):
      return self._set(OvertakeState.OFF, OvertakeReason.NONE)
    v_cruise = cs.vCruise * CV.KPH_TO_MS
    min_speed = max(0.0, self.min_speed_ms - MIN_SPEED_HYSTERESIS_MS) if self.candidate else self.min_speed_ms
    if not (math.isfinite(cs.vEgo) and math.isfinite(v_cruise)) or cs.vEgo < min_speed or not 0 < cs.vCruise <= V_CRUISE_MAX:
      return self._set(OvertakeState.OFF, OvertakeReason.LOW_SPEED)
    in_turn_approach = bool(route_decision is not None and route_decision.in_turn_approach)
    # Only a valid closing-or-matching vxRel counts: never overtake a lead that is pulling away or of unknown speed.
    v_lead = cs.vEgo + gate.leadTargetVxRel
    margin = lead_speed_margin(v_lead, active=bool(self.candidate))
    lead_dx_limit = max_lead_dx(cs.vEgo, gate.leadTargetVxRel)
    closing = max(0.0, -gate.leadTargetVxRel)
    in_proactive_range = (gate.leadTargetDx <= MAX_LEAD_DX_MIN or
                          gate.leadTargetDx <= cs.vEgo * EARLY_LEAD_HEADWAY_S or
                          (closing >= 0.5 and gate.leadTargetDx / closing <= EARLY_LEAD_TTC_MAX_S))
    if not (gate.carLogMux4Fresh and 0.0 < gate.leadTargetDx <= lead_dx_limit and in_proactive_range and
            gate.leadTargetVxRelValid and gate.leadTargetVxRel <= MAX_LEAD_VX_REL and v_lead > 0 and
            v_cruise - v_lead >= margin):
      return self._set(OvertakeState.OFF, OvertakeReason.NO_SLOW_LEAD)

    if tc_blocked or getattr(getattr(model, 'action', None), 'shouldStop', False):
      return self._set(OvertakeState.BLOCKED, OvertakeReason.TRAFFIC_CONTROL)
    if route_decision is not None and route_decision.block_both:
      return self._set(OvertakeState.BLOCKED, OvertakeReason.NAV_ROUTE)

    radar_veto = self._radar_lead_veto(cs, gate, sm, sm_now_ns, prefer_log_time, in_turn_approach, v_lead, v_cruise, margin)
    if radar_veto is not None:
      return self._set(*radar_veto)

    curvature = getattr(getattr(model, 'action', None), 'desiredCurvature', math.nan)
    if not (math.isfinite(curvature) and abs(curvature) < MAX_CURVATURE):
      return self._set(OvertakeState.BLOCKED, OvertakeReason.HIGH_CURVATURE)
    if nav_active_request or ch_conflict:
      return self._set(OvertakeState.BLOCKED, OvertakeReason.NAV_CONFLICT)
    direction, reason, soft_view_drop, pending = self._pick_side(
      cs, gate, now_ns, ch_available, route_lane_allowed, v_cruise, v_lead, side_vrels,
      route_decision.forbidden_dir if route_decision is not None else 0)
    if not direction:
      if soft_view_drop and self.candidate and 0 <= now_ns - self.last_eval_ns <= EVAL_GAP_NS:
        if self.invalid_since_ns is None:
          self.invalid_since_ns = now_ns
        if now_ns - self.invalid_since_ns < INVALIDATE_GRACE_NS:
          self.last_eval_ns = now_ns
          self.state, self.reason, self.direction = OvertakeState.EVALUATING, OvertakeReason.NONE, self.candidate
          return 0
      return self._set(OvertakeState.BLOCKED, reason)

    if direction != self.candidate or now_ns - self.last_eval_ns > EVAL_GAP_NS or now_ns < self.last_eval_ns:
      self.candidate = direction
      self.confirm_elapsed_ns = 0
      self.pending_since_ns = None
    elif self.invalid_since_ns is None:
      self.confirm_elapsed_ns += now_ns - self.last_eval_ns
    self.invalid_since_ns = None
    self.last_eval_ns = now_ns
    self.state, self.reason, self.direction = OvertakeState.EVALUATING, OvertakeReason.NONE, direction
    if not pending:
      self.pending_since_ns = None
    elif self.pending_since_ns is None:
      self.pending_since_ns = now_ns
    elif now_ns - self.pending_since_ns > SIDE_PENDING_MAX_NS:
      return self._set(OvertakeState.BLOCKED, OvertakeReason.TARGET_LANE_OCCUPIED)
    if pending or self.confirm_elapsed_ns < confirm_duration_ns(v_cruise, v_lead, gate.leadTargetVxRel):
      return 0
    self.last_overtake_ns, self.last_direction = now_ns, direction
    state = OvertakeState.OVERTAKING_LEFT if direction == LEFT else OvertakeState.OVERTAKING_RIGHT
    self._set(state, OvertakeReason.READY, direction)
    return direction
