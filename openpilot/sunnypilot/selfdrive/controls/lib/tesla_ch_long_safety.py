"""Tesla CH 0x5D9 longitudinal safety speed cap (TeslaChLongSafety, opt-in; needs TeslaChCan).

A conservative backup for when the vision model misses, or clearly overestimates the distance to, a slower or stopped
in-lane vehicle that the 1 Hz 0x5D9 mux 4 report still sees. It never replaces model/radar lead detection and never brakes
by itself: it only returns a smooth kinematic speed envelope that LongitudinalPlannerSP.update_targets folds into the
cruise target (v_target <= v_cruise), so the planner's own cruise-accel smoothing handles both braking and release.

Any doubt yields immediately and clears the confirmation state: driver override, standstill / low speed, blinker, lane
change, auto-overtake, tight curve, no valid closing speed, or a vision/radar lead that already sees the same or a closer car.
"""
import math
import time

from openpilot.cereal import log
from openpilot.sunnypilot.common.clock import boottime_ns

LaneChangeState = log.LaneChangeState

PARAM_REFRESH_S = 1.0  # avoid 20 Hz Params disk reads
MAX_AGE_NS = 1_800_000_000  # tighter than the 2.5 s carLogMux4Fresh window: no 1 Hz tail after the target is gone
MIN_EGO_SPEED = 3.0  # m/s
MAX_LEAD_DX = 80.0  # m
MIN_CLOSING = 0.5  # m/s
CLOSING_MARGIN = -0.5  # vx_rel must be below this to count as approaching
VISION_COVER_M = 12.0  # radar leadOne at or before 0x5D9 dx + this: vision already sees the car
HAZARD_TTC_S = 6.0
HAZARD_DX_MIN, HAZARD_HEADWAY_S = 18.0, 1.8
URGENT_DX, URGENT_TTC_S = 30.0, 3.0  # single-frame fast path
CONFIRM_MAX_GAP_NS = 2_000_000_000  # two distinct hazard frames must be this close
FALLBACK_MIN_GAP_NS = 800_000_000  # gate without carLogMux4Ns: a changed reading at least this late counts as a new frame
MAX_CURVATURE = 0.005  # 1/m
CRUISE_MARGIN_MS = 1.0  # ignore leads within this of the set speed
D_MARGIN_MIN, D_MARGIN_HEADWAY_S = 8.0, 1.5
A_COMFORT = 2.0  # m/s^2
AUTO_OVERTAKE_ACTIVE = (2, 3)  # OvertakeState.OVERTAKING_LEFT / RIGHT


class TeslaChLongSafety:
  def __init__(self, params=None, now_ns=boottime_ns):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self._now_ns = now_ns
    self.enabled = False
    self._params_checked = float('-inf')
    self.active = False
    self.reason = "off"
    self.v_cap = math.inf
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

  def _reset_confirm(self) -> None:
    self._hazard_id = None
    self._hazard_ns = 0
    self._confirmed = False

  def _release(self, reason: str, v_cruise: float) -> float:
    self.active, self.reason, self.v_cap = False, reason, v_cruise
    self._reset_confirm()
    return v_cruise

  def _sample(self, gate, now_ns: int) -> tuple[int, int]:
    """(frame id, frame age ns). carLogMux4Ns is the can stamp when the gate carries it; otherwise a changed reading is a new frame."""
    frame_ns = int(getattr(gate, "carLogMux4Ns", 0) or 0)
    if frame_ns > 0:
      return frame_ns, now_ns - frame_ns
    key = (float(gate.leadTargetDx), float(gate.leadTargetVxRel))
    if key != self._fb_key and (self._fb_key is None or now_ns - self._fb_ns >= FALLBACK_MIN_GAP_NS):
      self._fb_key, self._fb_seq, self._fb_ns = key, self._fb_seq + 1, now_ns
    return self._fb_seq, now_ns - self._fb_ns

  def update(self, sm, long_enabled: bool, long_override: bool, v_cruise: float) -> float:
    """Returns the speed cap in m/s: v_cruise when not intervening, else a value in [v_lead, v_cruise)."""
    if not self.enabled:
      return self._release("off", v_cruise)

    cs = sm['carState']
    v_ego = float(cs.vEgo)
    if not (math.isfinite(v_ego) and math.isfinite(v_cruise)):
      return self._release("invalid", v_cruise)
    if not long_enabled or long_override or cs.standstill or v_ego < MIN_EGO_SPEED:
      return self._release("driver_or_slow", v_cruise)
    if cs.leftBlinker or cs.rightBlinker:
      return self._release("blinker", v_cruise)

    if not (sm.seen['carStateSP'] and sm.valid['carStateSP']):
      return self._release("no_gate", v_cruise)
    gate = sm['carStateSP'].teslaLaneGate
    if not (gate.chEnabled and gate.carLogMux4Fresh):
      return self._release("stale", v_cruise)
    if gate.autoOvertakeState in AUTO_OVERTAKE_ACTIVE:
      return self._release("overtake", v_cruise)

    if sm.seen['modelV2'] and sm.valid['modelV2']:
      model = sm['modelV2']
      curvature = float(model.action.desiredCurvature)
      if model.meta.laneChangeState != LaneChangeState.off:
        return self._release("lane_change", v_cruise)
      if not math.isfinite(curvature) or abs(curvature) > MAX_CURVATURE:
        return self._release("curve", v_cruise)

    now_ns = self._now_ns()
    frame_id, age_ns = self._sample(gate, now_ns)
    if not 0 <= age_ns <= MAX_AGE_NS:
      return self._release("stale", v_cruise)

    lead_dx, vx_rel = float(gate.leadTargetDx), float(gate.leadTargetVxRel)
    if not (gate.leadTargetVxRelValid and math.isfinite(lead_dx) and math.isfinite(vx_rel)):
      return self._release("no_lead", v_cruise)
    v_lead = max(0.0, v_ego + vx_rel)
    if lead_dx <= 0.0 or lead_dx > MAX_LEAD_DX or vx_rel > CLOSING_MARGIN or v_lead >= v_cruise - CRUISE_MARGIN_MS:
      return self._release("no_lead", v_cruise)

    # Without a valid radarState the vision state is unknown, so yield rather than guess that the model missed the car.
    if not (sm.seen['radarState'] and sm.valid['radarState']):
      return self._release("no_radar", v_cruise)
    lead = sm['radarState'].leadOne
    if lead.present and lead.dRel <= lead_dx + VISION_COVER_M:
      return self._release("vision_sees", v_cruise)

    closing = -vx_rel
    ttc = lead_dx / closing
    if not (ttc <= HAZARD_TTC_S or lead_dx <= max(HAZARD_DX_MIN, v_ego * HAZARD_HEADWAY_S)):
      return self._release("no_hazard", v_cruise)

    sample_ns = now_ns - age_ns
    if frame_id != self._hazard_id:
      self._confirmed = self._hazard_id is not None and 0 < sample_ns - self._hazard_ns <= CONFIRM_MAX_GAP_NS
      self._hazard_id, self._hazard_ns = frame_id, sample_ns
    if not self._confirmed and not (lead_dx <= URGENT_DX and ttc <= URGENT_TTC_S):
      self.active, self.reason, self.v_cap = False, "confirming", v_cruise
      return v_cruise

    d_avail = max(0.0, lead_dx - max(D_MARGIN_MIN, v_lead * D_MARGIN_HEADWAY_S))
    v_safe = min(max(math.sqrt(v_lead * v_lead + 2.0 * A_COMFORT * d_avail), v_lead), v_cruise)
    self._confirmed = True
    if v_safe >= v_cruise:
      self.active, self.reason, self.v_cap = False, "clear", v_cruise
      return v_cruise
    self.active, self.reason, self.v_cap = True, "active", v_safe
    return v_safe
