"""Tesla CH 0x5D9 longitudinal safety speed cap (TeslaChLongSafety, opt-in; needs TeslaChCan).

A conservative backup for when the vision model misses, or clearly overestimates the distance to, a slower or stopped
in-lane vehicle that the 1 Hz 0x5D9 mux 4 report still sees. It never replaces model/radar lead detection and never brakes
by itself: it only returns a smooth kinematic speed envelope that LongitudinalPlannerSP.update_targets folds into the
cruise target (v_target <= v_cruise), so the planner's own cruise-accel smoothing handles both braking and release. While the
envelope binds it also lowers the planner's cruise decel limit (decel_limit) to the accel the envelope assumes.

Entry and hold are different. Entry needs speed >= MIN_EGO_SPEED, a closing speed >= MIN_CLOSING, a hazard and a confirmation.
Once active the envelope is held through low speed, a matched lead speed and a full stop behind a stopped lead, so the car never
releases back to v_cruise and accelerates at the target it just braked for. Hold ends only on: driver override / disengage,
blinker, lane change, auto-overtake, tight curve, stale frame (ACTIVE_MAX_AGE_NS), vision or radar seeing the same or a closer
car, target gone, target pulling away, or the target far away with no cap needed. A zero cap below MIN_EGO_SPEED (stopping or
stopped behind the target) is the exception: re-entry is impossible there and a release would launch the car at it, so only the
driver (gas, override, disengage) or the target itself (vision sees it, gone, pulling away) ends it; 0x5D9 loss, blinker, curve,
lane change and overtake do not.
"""
import math
import time

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.common.clock import boottime_ns

LaneChangeState = log.LaneChangeState

PARAM_REFRESH_S = 1.0  # avoid 20 Hz Params disk reads
MAX_AGE_NS = 1_200_000_000  # entry: 1 Hz 0x5D9 + ~185 ms BLE p95, no ghost tail after the target is gone
ACTIVE_MAX_AGE_NS = 2_200_000_000  # hold: one missed 1 Hz frame must not drop the protection
MIN_EGO_SPEED = 3.0  # m/s, entry only
MAX_LEAD_DX = 80.0  # m, entry only
MIN_CLOSING = 0.5  # m/s, entry only
RECEDING_VX_REL = 0.5  # m/s: hold ends when the target pulls away faster than this
FAR_DX_FACTOR = 1.2  # hold ends when dx > max(MAX_LEAD_DX, entry dx * this) and the envelope no longer binds
STOP_LEAD_SPEED = 0.5  # m/s: a lead this slow is stopped
VISION_COVER_M = 12.0  # radar leadOne at or before 0x5D9 dx + this: vision already sees the car
HAZARD_TTC_S = 6.0
HAZARD_DX_MIN, HAZARD_HEADWAY_S = 18.0, 1.8
URGENT_DX, URGENT_TTC_S = 30.0, 3.0  # single-frame fast path
URGENT_MAX_AGE_NS = 600_000_000  # an older frame never brakes on a single report
BYPASS_CLEARANCE_M = 2.0  # model plan lateral offset from lane center at lead_dx: full vehicle width clears a centered lead
BYPASS_LANE_FRAC = 0.55   # also clear past the lane boundary on wider lanes
BYPASS_X_MIN, BYPASS_X_MAX = 5.0, 30.0  # m
CONFIRM_MAX_GAP_NS = 2_000_000_000  # two distinct hazard frames must be this close
FALLBACK_MIN_GAP_NS = 800_000_000  # gate without carLogMux4MonoTime: a changed reading at least this late counts as a new frame
MAX_CURVATURE = 0.005  # 1/m
CRUISE_MARGIN_MS = 1.0  # ignore leads within this of the set speed
D_MARGIN_MIN, D_MARGIN_HEADWAY_S = 8.0, 1.5
A_COMFORT = 2.0  # m/s^2: nominal envelope decel; decel_limit scales up to A_DECEL_MAX when required
A_DECEL_MAX = 3.0  # m/s^2: conservative cap below emergency AEB to bound 1 Hz false-positive risk while covering lag
JERK_RAMP = 0.6  # m/s^3: min of J_CRUISE_VALS (0.6..1.6); conservative decel-ramp distance closing * A_COMFORT / JERK_RAMP / 2
JERK_LAG_MAX_M = 45.0
AUTO_OVERTAKE_ACTIVE = (2, 3)  # OvertakeState.OVERTAKING_LEFT / RIGHT
RATCHET_DX_JUMP_M = 5.0  # a stopped-lead dx this far beyond the last dead-reckoned dx is a different target: re-evaluate the cap
OVERRULED_COOLDOWN_NS = 10_000_000_000  # driver gas out of a full-stop hold: no new entry for this long
AGE_SKEW_NS = 50_000_000  # card sends carStateSP first: SubMaster may pair this cycle's gate with the previous carState


class TeslaChLongSafety:
  def __init__(self, params=None, now_ns=boottime_ns):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self._now_ns = now_ns  # only used when carState carries no logMonoTime (test stubs)
    self.enabled = False
    self._params_checked = float('-inf')
    self.active = False
    self._stopped_hold = False
    self.reason = "off"
    self.v_cap = math.inf
    self._binding = False
    self._a_limit = -A_COMFORT
    self._enter_dx = 0.0
    self._lead_id = None
    self._lead_v = 0.0
    self._closing0 = 0.0
    self._last_stamp_ns = 0
    self._last_dx = math.inf
    self._overruled_until_ns = 0
    self._reset_confirm()
    self._fb_key = None
    self._fb_seq = 0
    self._fb_ns = 0

  def refresh_params(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and now - self._params_checked < PARAM_REFRESH_S:
      return
    self._params_checked = now
    self.enabled = self.params.get_bool("TeslaChLongSafety") and self.params.get_bool("TeslaChCan")

  def decel_limit(self, a_min: float) -> float:
    """Cruise decel limit: while the envelope binds, at least the decel required (clamped to [A_COMFORT, A_DECEL_MAX])."""
    return min(a_min, self._a_limit) if self._binding else a_min

  def _reset_confirm(self) -> None:
    self._hazard_id = None
    self._hazard_ns = 0
    self._confirmed = False

  def _release(self, reason: str, v_cruise: float, *, reset_confirm: bool = True) -> float:
    self.active, self.reason, self.v_cap, self._binding, self._a_limit = False, reason, v_cruise, False, -A_COMFORT
    self._stopped_hold = False
    self._lead_id = None
    if reset_confirm:
      self._reset_confirm()
    return v_cruise

  @staticmethod
  def _yield_reason(sm, cs, gate, long_enabled: bool, long_override: bool) -> str | None:
    """Hold-ending conditions that never depend on the 0x5D9 frame itself."""
    if not long_enabled or long_override or cs.gasPressed:
      return "driver"
    if cs.leftBlinker or cs.rightBlinker:
      return "blinker"
    if gate.autoOvertakeState in AUTO_OVERTAKE_ACTIVE:
      return "overtake"
    if sm.seen['modelV2'] and sm.valid['modelV2']:
      model = sm['modelV2']
      curvature = float(model.action.desiredCurvature)
      if model.meta.laneChangeState != LaneChangeState.off:
        return "lane_change"
      if not math.isfinite(curvature) or abs(curvature) > MAX_CURVATURE:
        return "curve"
    return None

  @staticmethod
  def _bypassing_obstacle(sm, lead_dx: float) -> bool:
    """The model is not braking and its plan clears an in-lane target laterally at the actual target distance."""
    if not (BYPASS_X_MIN <= lead_dx <= BYPASS_X_MAX) or not (sm.seen['modelV2'] and sm.valid['modelV2']):
      return False
    model = sm['modelV2']
    raw_accel = getattr(getattr(model, 'action', None), 'desiredAcceleration', None)
    if raw_accel is None or not math.isfinite(float(raw_accel)) or float(raw_accel) < 0.0:
      return False
    try:
      plan_x, plan_y = np.asarray(model.position.x, dtype=float), np.asarray(model.position.y, dtype=float)
      lines, probs = model.laneLines, model.laneLineProbs
      if len(lines) != 4 or len(probs) != 4 or len(plan_x) < 2 or len(plan_x) != len(plan_y):
        return False
      left_y, right_y = np.asarray(lines[1].y, dtype=float), np.asarray(lines[2].y, dtype=float)
      left_x, right_x = np.asarray(lines[1].x, dtype=float), np.asarray(lines[2].x, dtype=float)
      p_left, p_right = float(probs[1]), float(probs[2])
    except (AttributeError, TypeError, ValueError):
      return False
    if len(left_y) < 2 or len(right_y) < 2:
      return False
    if len(left_x) != len(left_y):
      left_x = np.asarray(ModelConstants.X_IDXS, dtype=float)
    if len(right_x) != len(right_y):
      right_x = np.asarray(ModelConstants.X_IDXS, dtype=float)
    if len(left_x) != len(left_y) or len(right_x) != len(right_y):
      return False
    if not (np.all(np.isfinite(plan_x)) and np.all(np.isfinite(plan_y)) and
            np.all(np.isfinite(left_x)) and np.all(np.isfinite(left_y)) and
            np.all(np.isfinite(right_x)) and np.all(np.isfinite(right_y)) and
            math.isfinite(p_left) and math.isfinite(p_right)):
      return False
    if not (np.all(np.diff(plan_x) > 0) and np.all(np.diff(left_x) > 0) and np.all(np.diff(right_x) > 0)):
      return False
    if not (plan_x[0] <= lead_dx <= plan_x[-1] and left_x[0] <= lead_dx <= left_x[-1] and right_x[0] <= lead_dx <= right_x[-1]):
      return False
    if p_left < 0.4 or p_right < 0.4 or not 2.5 <= right_y[0] - left_y[0] <= 4.5:
      return False
    left_at = float(np.interp(lead_dx, left_x, left_y))
    right_at = float(np.interp(lead_dx, right_x, right_y))
    lane_width = right_at - left_at
    if not 2.5 <= lane_width <= 4.5:
      return False
    offset = float(np.interp(lead_dx, plan_x, plan_y)) - 0.5 * (left_at + right_at)
    return math.isfinite(offset) and abs(offset) >= max(BYPASS_CLEARANCE_M, BYPASS_LANE_FRAC * lane_width)

  def _clock_ns(self, sm) -> int:
    """carState logMonoTime shares CLOCK_BOOTTIME with the gate stamp and is replayed with the log, so process_replay stays exact."""
    try:
      ns = int(sm.logMonoTime['carState'])
    except (AttributeError, KeyError, TypeError):
      ns = 0
    return ns if ns > 0 else self._now_ns()

  def stop_held(self) -> bool:
    """The envelope holds a full stop (v_cap 0) for a target only 0x5D9 sees: a traffic-light GO must not override it."""
    return self.active and self.v_cap == 0.0

  def _full_stop(self, cs) -> bool:
    """Zero cap where re-entry is impossible: decided from this cycle's carState, not last cycle's _stopped_hold."""
    return self.active and self.v_cap == 0.0 and (bool(cs.standstill) or float(cs.vEgo) < MIN_EGO_SPEED)

  def _stopped_hold_kept(self, cs, long_enabled: bool, long_override: bool, v_cruise: float) -> bool:
    """Keep a full-stop hold through 0x5D9 loss; only the driver (gas, override, disengage) ends it then."""
    if not (self._full_stop(cs) and long_enabled and not long_override and not cs.gasPressed):
      return False
    self.reason, self._binding = "hold_no_frame", 0.0 < v_cruise
    return True

  def _sample(self, gate, now_ns: int) -> tuple[int, int]:
    """(frame id, frame age ns). carLogMux4MonoTime is the can stamp; without it (older card) a changed reading is a new frame."""
    frame_ns = int(getattr(gate, "carLogMux4MonoTime", 0) or 0)
    if frame_ns > 0:
      age_ns = now_ns - frame_ns
      return frame_ns, 0 if -AGE_SKEW_NS <= age_ns < 0 else age_ns
    key = (float(gate.leadTargetDx), float(gate.leadTargetVxRel))
    if key != self._fb_key and (self._fb_key is None or now_ns - self._fb_ns >= FALLBACK_MIN_GAP_NS):
      self._fb_key, self._fb_seq, self._fb_ns = key, self._fb_seq + 1, now_ns
    # A stopped scene repeats identical readings, which look old here; the 2.5 s carLogMux4Fresh gate bounds a held cap instead.
    return self._fb_seq, 0 if self.active else now_ns - self._fb_ns

  def update(self, sm, long_enabled: bool, long_override: bool, v_cruise: float) -> float:
    """Returns the speed cap in m/s: v_cruise when not intervening, else a value in [v_lead, v_cruise)."""
    if not self.enabled:
      self._last_stamp_ns = 0
      return self._release("off", v_cruise)

    cs = sm['carState']
    v_ego = float(cs.vEgo)
    if not (math.isfinite(v_ego) and math.isfinite(v_cruise)):
      self._last_stamp_ns = 0
      return self._release("invalid", v_cruise)

    now_ns = self._clock_ns(sm)
    if not 0 < self._overruled_until_ns - now_ns <= OVERRULED_COOLDOWN_NS:
      self._overruled_until_ns = 0
    if cs.gasPressed and self.active and self.v_cap == 0.0 and (self._stopped_hold or cs.standstill):
      # Remember gas out of the hold even if the CAN frame is stale or out of order.
      self._overruled_until_ns = now_ns + OVERRULED_COOLDOWN_NS

    if not (sm.seen['carStateSP'] and sm.valid['carStateSP']):
      self._fb_key, self._last_stamp_ns = None, 0
      return 0.0 if self._stopped_hold_kept(cs, long_enabled, long_override, v_cruise) else self._release("no_gate", v_cruise)
    gate = sm['carStateSP'].teslaLaneGate
    if not (gate.chEnabled and gate.carLogMux4Fresh):
      self._fb_key, self._last_stamp_ns = None, 0
      return 0.0 if self._stopped_hold_kept(cs, long_enabled, long_override, v_cruise) else self._release("stale", v_cruise)
    # Sample before any early return, so a frame that arrived during a blinker or curve is never aged as new afterwards.
    if now_ns + AGE_SKEW_NS < self._last_stamp_ns:
      self._last_stamp_ns = 0
    frame_ns = int(getattr(gate, "carLogMux4MonoTime", 0) or 0)
    yield_reason = self._yield_reason(sm, cs, gate, long_enabled, long_override)
    if yield_reason not in (None, "driver") and self._full_stop(cs):
      yield_reason = None  # a blinker, curve, lane change or overtake state would launch the car at the target
    if 0 < frame_ns < self._last_stamp_ns:
      # Out-of-order older timestamp: never accept stale dx/vx_rel to loosen an active cap, but still yield to the driver.
      if yield_reason is None and self.active and -AGE_SKEW_NS <= now_ns - self._last_stamp_ns <= ACTIVE_MAX_AGE_NS:
        self._binding = self.v_cap < v_cruise
        return min(self.v_cap, v_cruise)
      if yield_reason is None and self._stopped_hold_kept(cs, long_enabled, long_override, v_cruise):
        return 0.0
      return self._release(yield_reason or "stale", v_cruise)
    if frame_ns > self._last_stamp_ns:
      self._last_stamp_ns = frame_ns
    frame_id, age_ns = self._sample(gate, now_ns)

    if yield_reason is not None:
      return self._release(yield_reason, v_cruise)
    if cs.standstill and not self.active:
      return self._release("standstill", v_cruise)

    if not 0 <= age_ns <= (ACTIVE_MAX_AGE_NS if self.active else MAX_AGE_NS):
      # Keep pending 2-frame confirmation across a brief 1 Hz BLE jitter (> 1.2 s); CONFIRM_MAX_GAP_NS expires truly old hazards.
      return 0.0 if self._stopped_hold_kept(cs, long_enabled, long_override, v_cruise) else self._release(
        "stale", v_cruise, reset_confirm=self.active or age_ns < 0)

    lead_dx, vx_rel = float(gate.leadTargetDx), float(gate.leadTargetVxRel)
    if not (gate.leadTargetVxRelValid and math.isfinite(lead_dx) and math.isfinite(vx_rel)) or lead_dx <= 0.0:
      return self._release("no_lead", v_cruise)
    if not self._full_stop(cs) and self._bypassing_obstacle(sm, lead_dx):
      return self._release("bypass", v_cruise)
    if frame_id != self._lead_id:
      # The lead's own speed is fixed when its frame is first seen: v_ego + a stale vx_rel would read a braking ego as a slowing lead.
      # Note: if the lead brakes hard between 1 Hz frames, dead-reckoned dx can be optimistic by up to ~0.5 * a_lead * 1^2 m.
      self._lead_id, self._lead_v, self._closing0 = frame_id, max(0.0, v_ego + vx_rel), max(0.0, -vx_rel)
    v_lead = self._lead_v
    if not self.active:
      if self._overruled_until_ns:
        return self._release("overruled", v_cruise)
      if v_ego < MIN_EGO_SPEED:
        return self._release("slow", v_cruise)
      if lead_dx > MAX_LEAD_DX or vx_rel > -MIN_CLOSING or v_lead >= v_cruise - CRUISE_MARGIN_MS:
        return self._release("no_lead", v_cruise)

    # Without a valid radarState the vision state is unknown: never start on a guess, but keep holding what already started.
    if sm.seen['radarState'] and sm.valid['radarState']:
      lead = sm['radarState'].leadOne
      if lead.present and lead.dRel <= lead_dx + VISION_COVER_M:
        return self._release("vision_sees", v_cruise)
    elif not self.active:
      return self._release("no_radar", v_cruise)

    closing = max(0.0, v_ego - v_lead)
    if not self.active:
      ttc = lead_dx / max(closing, MIN_CLOSING)
      if not (ttc <= HAZARD_TTC_S or lead_dx <= max(HAZARD_DX_MIN, v_ego * HAZARD_HEADWAY_S)):
        return self._release("no_hazard", v_cruise)
      sample_ns = now_ns - age_ns
      if frame_id != self._hazard_id:
        self._confirmed = self._hazard_id is not None and 0 < sample_ns - self._hazard_ns <= CONFIRM_MAX_GAP_NS
        self._hazard_id, self._hazard_ns = frame_id, sample_ns
      urgent = lead_dx <= URGENT_DX and ttc <= URGENT_TTC_S and 0 <= age_ns <= URGENT_MAX_AGE_NS
      if not self._confirmed and not urgent:
        self.active, self.reason, self.v_cap, self._binding = False, "confirming", v_cruise, False
        return v_cruise

    # The 1 Hz frame is dead-reckoned to now with the mean closing speed; the margin also pays for the jerk-limited decel ramp.
    dx = max(0.0, lead_dx - 0.5 * (self._closing0 + closing) * max(0, age_ns) * 1e-9)
    d_margin = max(D_MARGIN_MIN, v_lead * D_MARGIN_HEADWAY_S) + min(0.5 * closing * A_COMFORT / JERK_RAMP, JERK_LAG_MAX_M)
    d_avail = max(0.0, dx - d_margin)
    v_safe = min(max(math.sqrt(v_lead * v_lead + 2.0 * A_COMFORT * d_avail), v_lead), v_cruise)
    stopped_lead = v_lead < STOP_LEAD_SPEED
    if stopped_lead and dx <= d_margin:
      v_safe = 0.0  # held at the stop line: a stopped lead is 0, never the noisy 0.1 m/s reading
    if stopped_lead and self.active and dx <= self._last_dx + RATCHET_DX_JUMP_M:
      # Never bounce v_safe upward as closing->0 shrinks the jerk-lag margin (prevents double-stop creep toward a stopped car).
      # A dx jump beyond dead reckoning is a different, farther target and gets a fresh cap.
      v_safe = min(v_safe, self.v_cap)

    if not self.active:
      if v_safe >= v_cruise:
        self.reason, self.v_cap, self._binding, self._a_limit = "clear", v_cruise, False, -A_COMFORT
        return v_cruise
      self.active, self._enter_dx, self._confirmed = True, lead_dx, True
    elif v_safe >= v_cruise and (vx_rel > RECEDING_VX_REL or lead_dx > max(MAX_LEAD_DX, self._enter_dx * FAR_DX_FACTOR)):
      return self._release("receding" if vx_rel > RECEDING_VX_REL else "clear", v_cruise)
    a_req = max(0.0, v_ego * v_ego - v_lead * v_lead) / (2.0 * max(dx - D_MARGIN_MIN, 1.0))
    self._a_limit = -min(max(a_req, A_COMFORT), A_DECEL_MAX)
    self._stopped_hold = cs.standstill and v_safe == 0.0
    self.reason, self.v_cap, self._binding, self._last_dx = "active", v_safe, v_safe < v_cruise, dx
    return v_safe
