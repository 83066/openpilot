"""Tesla auto-overtake (TeslaAutoOvertake, opt-in; needs TeslaChCan and CH turn signals).

A slow 0x5D9 mux 4 lead plus a clear 0x239 passing lane, held for 3 s, requests one turn-stalk pulse. TurnSignalArbiter owns
the 0x249 pulse; this class only decides when and which way. Comparable target clearances rank eligible sides, with left as the tie-break. Driver input, a blinker,
a lane change in progress, a navigation request or a fresh 0x24A intent stops it.

Unlike the permissive 0x24A path (only an explicit fresh CH block stops it), a self-initiated overtake needs affirmative fresh
evidence: finite inputs, a fresh valid modelV2, a fresh raw 0x399 blind-spot clear for the passing side, 0x239 actively
using that side's line, and fresh 0x247 or 0x399 status.
"""
import math
from enum import IntEnum

from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import sm_fresh
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT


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


OVERTAKE_CONFIRM_NS = 3_000_000_000
OVERTAKE_COOLDOWN_NS = 15_000_000_000
OVERTAKE_SHOW_NS = 5_000_000_000  # the HUD keeps "Overtaking" this long, then shows the cooldown
EVAL_GAP_NS = 250_000_000  # a longer gap between evaluations restarts the dwell
MIN_SPEED = 30.0 * CV.KPH_TO_MS  # avoid triggering overtakes in low-speed traffic crawls
MIN_CRUISE_GAP, MIN_LEAD_GAP = 2.5, 3.0  # m/s below set speed: ego, and the lead
MAX_LEAD_DX, MAX_LEAD_VX_REL = 55.0, 1.0
MIN_VIEW_RANGE = 25  # m, 0x239 DAS_virtualLaneViewRange
MAX_CURVATURE = 0.0025  # 1/m
CLEAR_MARGIN_M, CLEAR_MIN_M = 15.0, 40.0
FORK_SELECTED = 2
LINE_USABLE = (1, 2)  # 0x239 DAS_{left,right}LineUsage AVAILABLE / FUSED; 0 REJECTED_UNAVAILABLE, 3 BLACKLISTED
MODEL_FRESH_NS = 200_000_000
DIRECTION_CODES = {0: 0, LEFT: 1, RIGHT: 2}


def solid_line(gate, left: bool) -> bool:
  """Fresh 0x247 / 0x399 lane-marking-type states: a self-initiated change never crosses them."""
  return ((gate.laneStatusFresh and (gate.laneStatus == 16 or gate.requestStatus == (11 if left else 16))) or
          (gate.autoLaneStatusFresh and gate.autoLaneStatus in (21, 26 if left else 27)))


class TeslaAutoOvertake:
  def __init__(self):
    self.enabled = False
    self.last_overtake_ns: int | None = None
    self.last_direction = 0
    self.candidate = 0
    self.candidate_ns = 0
    self.last_eval_ns = 0
    self.state, self.reason, self.direction = OvertakeState.OFF, OvertakeReason.DISABLED, 0

  def _set(self, state: OvertakeState, reason: OvertakeReason, direction: int = 0) -> int:
    self.state, self.reason, self.direction = state, reason, direction
    self.candidate = 0  # any failed condition restarts the 3 s dwell
    return 0

  def set_enabled(self, enabled: bool) -> None:
    if not enabled:
      self._set(OvertakeState.OFF, OvertakeReason.DISABLED)
    self.enabled = enabled

  def preempt(self) -> None:
    """0x24A or navigation owns the stalk this cycle."""
    if self.enabled:
      self._set(OvertakeState.BLOCKED, OvertakeReason.NAV_CONFLICT)

  def abort(self) -> None:
    """The pulse was cut short: never show "Overtaking" for it; the cooldown still applies."""
    self.last_direction = 0
    self._set(OvertakeState.BLOCKED if self.enabled else OvertakeState.OFF,
              OvertakeReason.LANE_BLOCKED if self.enabled else OvertakeReason.DISABLED)

  def _pick_side(self, cs, gate, now_ns: int, ch_available, route_lane_allowed) -> tuple[int, OvertakeReason]:
    if not gate.ordinaryRoad or not gate.lanesFresh or gate.virtualLaneViewRange < MIN_VIEW_RANGE:
      return 0, OvertakeReason.NO_PASSING_LANE
    if not (gate.laneStatusFresh or gate.autoLaneStatusFresh):
      return 0, OvertakeReason.LANE_BLOCKED  # 0x247 and 0x399 both stale: solid lines and CH blocks are unknown
    clear_dx = max(gate.leadTargetDx + CLEAR_MARGIN_M, CLEAR_MIN_M)
    reasons = []
    candidates = []
    for direction, exists, usage, fork, blindspot, clear, side_dx in (
        (LEFT, gate.leftLaneExists, gate.leftLineUsage, gate.leftFork, cs.leftBlindspot, gate.blindSpotClearLeft,
         gate.leftLaneTargetDx),
        (RIGHT, gate.rightLaneExists, gate.rightLineUsage, gate.rightFork, cs.rightBlindspot, gate.blindSpotClearRight,
         gate.rightLaneTargetDx)):
      if route_lane_allowed is not None and not route_lane_allowed(direction):
        continue
      if not exists or usage not in LINE_USABLE or fork == FORK_SELECTED:
        continue
      if blindspot or not clear or solid_line(gate, direction == LEFT) or not ch_available(direction, now_ns):
        reasons.append(OvertakeReason.LANE_BLOCKED)
      elif 0.0 < side_dx < clear_dx:  # 0 = NO_TARGET
        reasons.append(OvertakeReason.TARGET_LANE_OCCUPIED)
      else:
        candidates.append((direction, side_dx))
    if candidates:
      # Compare measured clearances only. NO_TARGET supplies no distance for ranking.
      if all(dx > 0 for _, dx in candidates):
        candidates.sort(key=lambda item: item[1], reverse=True)
      return candidates[0][0], OvertakeReason.READY
    return 0, reasons[0] if reasons else OvertakeReason.NO_PASSING_LANE

  def update(self, cs, car_control, gate, sm, now_ns: int, ch_available, ch_conflict: int, nav_active_request: bool,
             sm_now_ns: int | None = None, prefer_log_time: bool = False, route_lane_allowed=None) -> int:
    """LEFT (-1) or RIGHT (1) once per overtake, else 0. gate: a teslaLaneGate-like snapshot; ch_available(direction, now_ns).
    now_ns: can clock; sm_now_ns: SubMaster clock for modelV2 freshness (defaults to now_ns)."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    if not self.enabled or gate is None or not gate.chEnabled:
      return self._set(OvertakeState.OFF, OvertakeReason.DISABLED)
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
    if (not (math.isfinite(cs.vEgo) and math.isfinite(v_cruise)) or cs.vEgo < MIN_SPEED or not 0 < cs.vCruise <= V_CRUISE_MAX or
        v_cruise - cs.vEgo < MIN_CRUISE_GAP):
      return self._set(OvertakeState.OFF, OvertakeReason.LOW_SPEED)
    # Only a valid closing-or-matching vxRel counts: never overtake a lead that is pulling away or of unknown speed.
    if not (gate.carLogMux4Fresh and 0.0 < gate.leadTargetDx <= MAX_LEAD_DX and gate.leadTargetVxRelValid and
            gate.leadTargetVxRel <= MAX_LEAD_VX_REL and v_cruise - (cs.vEgo + gate.leadTargetVxRel) >= MIN_LEAD_GAP):
      return self._set(OvertakeState.OFF, OvertakeReason.NO_SLOW_LEAD)

    if cs.vEgo + gate.leadTargetVxRel <= 0:
      return self._set(OvertakeState.OFF, OvertakeReason.NO_SLOW_LEAD)

    if sm.valid.get('radarState') and sm_fresh(sm, 'radarState', sm_now_ns, MODEL_FRESH_NS, prefer_log_time):
      lead = sm['radarState'].leadOne
      if lead.present and abs(lead.dRel - gate.leadTargetDx) <= 3.0 and abs(lead.vRel - gate.leadTargetVxRel) <= 1.0:
        # If the same lead is pulling clear over the confirmation window, wait in lane.
        projected_rel = lead.vRel + (lead.aLeadK - cs.aEgo) * 3.0
        if not math.isfinite(projected_rel) or projected_rel > MAX_LEAD_VX_REL:
          return self._set(OvertakeState.OFF, OvertakeReason.NO_SLOW_LEAD)

    curvature = getattr(getattr(model, 'action', None), 'desiredCurvature', math.nan)
    if not (math.isfinite(curvature) and abs(curvature) < MAX_CURVATURE):
      return self._set(OvertakeState.BLOCKED, OvertakeReason.HIGH_CURVATURE)
    if nav_active_request or ch_conflict:
      return self._set(OvertakeState.BLOCKED, OvertakeReason.NAV_CONFLICT)
    direction, reason = self._pick_side(cs, gate, now_ns, ch_available, route_lane_allowed)
    if not direction:
      return self._set(OvertakeState.BLOCKED, reason)

    if direction != self.candidate or now_ns - self.last_eval_ns > EVAL_GAP_NS:
      self.candidate, self.candidate_ns = direction, now_ns
    self.last_eval_ns = now_ns
    self.state, self.reason, self.direction = OvertakeState.EVALUATING, OvertakeReason.NONE, direction
    if now_ns - self.candidate_ns < OVERTAKE_CONFIRM_NS:
      return 0
    self.last_overtake_ns, self.last_direction = now_ns, direction
    state = OvertakeState.OVERTAKING_LEFT if direction == LEFT else OvertakeState.OVERTAKING_RIGHT
    self._set(state, OvertakeReason.READY, direction)
    return direction
