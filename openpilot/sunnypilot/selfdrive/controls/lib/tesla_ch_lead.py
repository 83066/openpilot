"""Tesla CH 0x5D9 lead for the MPC (TeslaChLongSafety param, opt-in; needs TeslaChCan).

A comfort/safety assist for when the vision model / radar reacts late to, or misses, a farther slower or stopped in-lane vehicle that
the 1 Hz 0x5D9 mux 4 report already sees. Close-range in-lane cars are handled by the vision model (and emergencies by stock AEB), so
new CH-only entries are restricted to distant targets confirmed across two kinematically consistent 0x5D9 frames; single-frame or
close-range pop-ins (such as an adjacent-lane vehicle slightly encroaching on the lane line) never trigger CH braking. This module only
DECIDES whether a CH lead is active and what its dRel / vLead are; it never brakes. effective_radar_state() (LongitudinalPlannerSP) hands
that lead to every MPC as radarState.leadOne (modelProb 0: radar-only path, never fused with modelV2.leadsV3, no FCW), and the MPC does
the following, stopping, jerk and release.

Entry needs speed >= MIN_EGO_SPEED, a closing speed >= MIN_CLOSING, a distant hazard (within the speed-scaled entry window
_entry_max_dx(), outside the close-range entry floor, TTC >= MIN_ENTRY_TTC_S; distance and TTC age-compensated to now) and two distinct
kinematically consistent frames. Once active the lead is held through low speed, a matched lead speed and a full stop behind a stopped
lead. The lead's speed is fixed when its frame is first seen; its distance is dead-reckoned from the frame toward now with the ego
speed. A new frame not kinematically consistent with the held one (a one-frame pop-in, or another target) counts as a missed frame:
the held lead is dead-reckoned until ACTIVE_MAX_AGE_NS after its own frame, then released, and a real new target re-enters through the
entry rules. Radar / vision seeing the car blocks entry; once held, effective_radar_state() hands the MPC any closer radar lead
each cycle, and that sighting confirms the lead (D2). Hold ends on: driver override / disengage, blinker, lane change,
auto-overtake, tight curve, stale frame (ACTIVE_MAX_AGE_NS), an inconsistent target, target gone, target pulling away, or the
target far away (beyond the entry window and 1.2x the entry distance). A vision-confirmed stopped lead while stopped or below
MIN_EGO_SPEED is the exception: only the driver (gas, override, disengage) or the target itself (gone, pulling away) ends it;
0x5D9 loss, an inconsistent frame (adopted in place), blinker, curve, lane change and overtake do not.

A CH-only lead nothing else has seen stays bounded (Dec 4 real rlogs: a phantom 0x5D9 target braked -3.66 m/s^2 in
0000003b--ee18795a08 seg 8; 0000003c--c7671c043b segs 2 and 3 had phantoms at 29 m and 18 m):
  D1 until vision confirms it, the MPC gets it no closer than authority_distance(), where a constant -A_CH(v) stop is the
     MPC's own gap target on average, so it brakes ~A_CH(v) at most; dRel stays the true dead-reckoned distance for decisions
  D2 radarState leadOne within max(12 m, 20 %) of it for 2 cycles in a row confirms it (vision confirmed) until release
  D3 a radarState leadOne beyond that tolerance shows the lane is clear at the CH distance: no entry, and an unconfirmed lead is
     released
  D4 no entry below D_VS and an unconfirmed lead is released below it (close range is vision's); only a vision-confirmed lead
     holds a full stop or vetoes a traffic-light start
  D5 a frame whose target moves toward us (v_ego at the frame time + vx_rel < -V_ONC) never enters or updates the lead
  D6 an unconfirmed lead below D_VS is not held through an inconsistent frame, and two new frames in a row that jump farther
     release it
"""
import math
import time
from collections import deque
from dataclasses import replace

import numpy as np

from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  T_IDXS, LongitudinalMpc as OfficialMpc, adjusted_obstacle, follow_distance_for_personality, get_safe_obstacle_distance,
  get_stopped_equivalence_factor,
)
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.common.clock import boottime_ns
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.tuning import LongitudinalTuning

LaneChangeState = log.LaneChangeState
LongitudinalPersonality = log.LongitudinalPersonality

PARAM_REFRESH_S = 1.0  # avoid 20 Hz Params disk reads
MAX_AGE_NS = 1_200_000_000  # entry: 1 Hz 0x5D9 + ~185 ms BLE p95, no ghost tail after the target is gone
ACTIVE_MAX_AGE_NS = 2_200_000_000  # hold: one missed 1 Hz frame must not drop the lead
MIN_EGO_SPEED = 3.0  # m/s, entry only
MAX_LEAD_DX = 100.0  # m, entry only: entry window floor at low speed
MAX_LEAD_DX_HIGHWAY = 200.0  # m, entry only: entry window cap, inside 0x5D9's 255 m range
ENTRY_MAX_HEADWAY_S = 7.0  # s, entry only: speed-scaled entry window, so a stopped car confirms early at 90-120 km/h in any 1 Hz phase
MIN_ENTRY_HEADWAY_S = 1.2  # s, entry only: speed-scaled minimum entry distance (~27 m @ 80 km/h)
MIN_ENTRY_TTC_S = 3.0  # s, entry only: CH assists early smooth decel, not last-second slams (80 km/h @ 40 m = 1.8 s never enters)
MIN_CLOSING = 0.5  # m/s, entry only
RECEDING_VX_REL = 0.5  # m/s: hold ends when the target pulls away faster than this
FAR_DX_FACTOR = 1.2  # hold ends when dx > max(_entry_max_dx(), entry dx * this)
STOP_LEAD_SPEED = 0.5  # m/s: a lead this slow is stopped (exactly 0)
VISION_COVER_M = 12.0  # radar leadOne at or before 0x5D9 dx + this: vision already sees the car
HAZARD_TTC_S = ENTRY_MAX_HEADWAY_S  # >= the entry window, so a stopped car inside the window is always a hazard
HAZARD_DX_MIN, HAZARD_HEADWAY_S = 18.0, 1.8
BYPASS_CLEARANCE_M = 2.0  # model plan lateral offset from lane center at lead_dx: full vehicle width clears a centered lead
BYPASS_LANE_FRAC = 0.55   # also clear past the lane boundary on wider lanes
BYPASS_X_MIN, BYPASS_X_MAX = 5.0, 30.0  # m
CONFIRM_MIN_GAP_NS = 200_000_000  # burst/duplicate frames closer than this do not confirm
CONFIRM_MAX_GAP_NS = 2_000_000_000  # two distinct hazard frames must be this close
# Rate check: 56 real rlog.zst segments (29 archived + Dec 4 0000003b--ee18795a08 and 0000003c--c7671c043b), n=742
# radar-corroborated consecutive 0x5D9 pairs 0.2-2.0 s apart: |dx2 - dx1 - 0.5 * (vx1 + vx2) * dt| p50 0.17 m, p95 1.55 m,
# p99 8.61 m, max 29.38 m. The 1 s tolerance (8 m) sits at p99; the 3b/8 phantom (residuals 1.28 / 0.42 / 3.32 m) passes it.
CONFIRM_DX_TOL_M = 8.0  # m: kinematic distance tolerance between confirmation frames
CONFIRM_DX_RATE_TOL = 6.0  # m/s: extra tolerance per second of gap (covers hard lead braking)
FALLBACK_MIN_GAP_NS = 800_000_000  # gate without carLogMux4MonoTime: a changed reading at least this late counts as a new frame
MAX_CURVATURE = 0.005  # 1/m
CRUISE_MARGIN_MS = 1.0  # ignore leads within this of the set speed
AUTO_OVERTAKE_ACTIVE = (2, 3)  # OvertakeState.OVERTAKING_LEFT / RIGHT
OVERRULED_COOLDOWN_NS = 10_000_000_000  # driver gas out of a full stop behind the target: no new entry for this long
AGE_SKEW_NS = 50_000_000  # card sends carStateSP first: SubMaster may pair this cycle's gate with the previous carState
# D1: deceleration an unconfirmed CH lead may cost (design authority, user-approved for Issue 2; not an rlog statistic).
A_CH_BP = [8.3, 13.9, 25.0, 33.3]  # m/s
A_CH_V = [1.0, 1.2, 1.5, 1.8]  # m/s^2
# D4: same 56-segment set, first radarState.leadOne detection of approaching leads that went on to <= 30 m (n=42): urban < 60 km/h
# (n=38) p50 18.5 m, p90 62.6 m, p95 84.3 m; highway (n=4) min 60.0 m, p50 103.4 m, p95 126.6 m. Below this an unconfirmed lead
# is vision's: it stops the 0000003c--c7671c043b seg 2 (29 m) and seg 3 (18 m) phantoms.
D_VS = 45.0  # m
# D5: same set, n=230 radar-corroborated slow / stopped leads (vLead <= 2 m/s): v_ego at the frame time + vx_rel min -3.82,
# p0.5 -3.46, p1 -2.61, p5 -1.78, p50 0.0 m/s. The 0000003b--ee18795a08 seg 8 phantom (-3.66 m/s^2) read 15.55 - 19.3 = -3.75.
V_ONC = 3.5  # m/s
V_HIST_NS = 3_000_000_000  # ego speed history for v_ego at the frame time (frames older than this never enter or update)
VISION_MATCH_FRAC = 0.2  # D2 / D3: radar leadOne within max(VISION_COVER_M, this * dRel) of the CH lead is the same car
VISION_CONFIRM_CYCLES = 2  # D2: consecutive matching radarState cycles that confirm the CH lead
JUMP_FAR_FRAMES = 2  # D6: new frames in a row beyond the held track that release it
DEFAULT_TUNING = LongitudinalTuning()  # without the planner's MPC: legacy defaults, follow times >= Official's for every personality
# TN-NoDEC's high_speed_comfort (tn_no_dec/long_mpc.py) lowers comfort_brake toward 1.8 m/s^2 between 15 and 25 m/s.
TN_COMFORT_BP, TN_COMFORT_MIN = [15.0, 25.0], 1.8


def _entry_max_dx(v_ego: float) -> float:
  return min(MAX_LEAD_DX_HIGHWAY, max(MAX_LEAD_DX, v_ego * ENTRY_MAX_HEADWAY_S))


def _dx_residual(prev_dx: float, prev_vx_rel: float, dt_ns: int, dx: float, vx_rel: float) -> tuple[float, float]:
  """(dx minus the distance moved by the mean relative speed, the confirmation tolerance) for two 0x5D9 frames."""
  dt_s = dt_ns * 1e-9
  return dx - (prev_dx + 0.5 * (prev_vx_rel + vx_rel) * dt_s), max(CONFIRM_DX_TOL_M, CONFIRM_DX_RATE_TOL * dt_s)


def _consistent(prev_dx: float, prev_vx_rel: float, dt_ns: int, dx: float, vx_rel: float) -> bool:
  """Two 0x5D9 frames of one target: the distance moved by the mean relative speed, within the confirmation tolerance."""
  residual, tol = _dx_residual(prev_dx, prev_vx_rel, dt_ns, dx, vx_rel)
  return abs(residual) <= tol


def _vision_tol(d_rel: float) -> float:
  return max(VISION_COVER_M, VISION_MATCH_FRAC * d_rel)


def authority_cap(v_ego: float) -> float:
  return float(np.interp(v_ego, A_CH_BP, A_CH_V))


def authority_distance(v_ego: float, v_lead: float, t_follow: float, a_cap: float,
                       tuning: LongitudinalTuning = DEFAULT_TUNING, official: bool | None = None) -> float:
  """Lead distance at which a constant -a_cap stop has zero mean error against the MPC's own gap target over its horizon nodes.

  The MPC's gap cost is symmetric, so from this distance it plans about a -a_cap stop. The floor is recomputed every cycle and so
  moves with the car: the smallest distance meeting the target at every node (the max) let the MPC plan to brake later forever
  (E2E, Official @ 90 km/h: -0.57 m/s^2 for a 1.5 cap). The lead keeps v_lead (aLeadK 0, as handed over). Obstacle and gap target
  are long_mpc's, translated for the tuning's comfort brake and stop distance by adjusted_obstacle(): Official (official True)
  does that at the current speed, the legacy solvers (False) at each node's; None (backend unknown) takes the nearer obstacle.
  """
  t = np.minimum(T_IDXS, max(v_ego, 0.0) / a_cap)
  v_t = np.maximum(v_ego - a_cap * t, 0.0)
  x_t = v_ego * t - 0.5 * a_cap * t ** 2
  lead_obstacle = v_lead * T_IDXS + get_stopped_equivalence_factor(v_lead)
  per_node = adjusted_obstacle(lead_obstacle, v_lead, v_t, tuning, t_follow)
  now = adjusted_obstacle(lead_obstacle, v_lead, v_ego, tuning, t_follow)
  obstacle = now if official else per_node if official is not None else np.minimum(per_node, now)
  return float(np.mean(x_t + get_safe_obstacle_distance(v_t, t_follow) - obstacle))


class TeslaChLead:
  def __init__(self, params=None, now_ns=boottime_ns, mpc=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self._mpc = mpc  # the planner's MPC: its live tuning bounds D1
    self._now_ns = now_ns  # only used when carState carries no logMonoTime (test stubs)
    self.enabled = False
    self._params_checked = float('-inf')
    self.active = False
    self.reason = "off"
    self.d_rel = 0.0  # valid while active: the true dead-reckoned distance every decision and replay uses
    self.d_mpc = 0.0  # the distance the MPC gets (D1)
    self.v_lead = 0.0
    self.vision_confirmed = False
    self._vision_hits = 0
    self._jump_far = 0
    self._cand_v_abs = 0.0
    self._v_hist = deque(maxlen=int(V_HIST_NS / 50_000_000) + 2)  # (ns, v_ego), 20 Hz
    self._stopped_hold = False
    self._enter_dx = 0.0
    self._lead_id = None
    self._frame_dx = 0.0
    self._frame_ns = 0
    self._frame_vx_rel = 0.0
    self._frame_id = None  # the adopted (held) frame
    self._closing0 = 0.0
    self._cand_v = 0.0  # latest frame's lead speed, fixed when the frame was first seen
    self._last_stamp_ns = 0
    self._overruled_until_ns = 0
    self._reset_confirm()
    self._fb_key = None
    self._fb_seq = 0
    self._fb_ns = 0
    self._radar_msg = None

  def refresh_params(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and now - self._params_checked < PARAM_REFRESH_S:
      return
    self._params_checked = now
    self.enabled = self.params.get_bool("TeslaChLongSafety") and self.params.get_bool("TeslaChCan")

  def _reset_confirm(self) -> None:
    self._hazard_id = None
    self._hazard_ns = 0
    self._hazard_dx = 0.0
    self._hazard_vx_rel = 0.0
    self._confirmed = False

  def _release(self, reason: str, *, reset_confirm: bool = True) -> bool:
    self.active, self.reason = False, reason
    self._stopped_hold = False
    self._lead_id = None
    self.vision_confirmed, self._vision_hits, self._jump_far = False, 0, 0
    if reset_confirm:
      self._reset_confirm()
    return False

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

  def start_veto(self) -> bool:
    """A stopped vision-confirmed CH lead holds the stopped car: a traffic-light GO must not override it (D4)."""
    return self.active and self.vision_confirmed and self.v_lead == 0.0 and self._stopped_hold

  def _full_stop(self, cs) -> bool:
    """Stopped vision-confirmed lead where re-entry is impossible: decided from this cycle's carState, not last cycle's _stopped_hold."""
    return self.active and self.vision_confirmed and self.v_lead == 0.0 and (bool(cs.standstill) or float(cs.vEgo) < MIN_EGO_SPEED)

  def _stopped_hold_kept(self, cs, long_enabled: bool, long_override: bool) -> bool:
    """Keep a full stop through 0x5D9 loss; only the driver (gas, override, disengage) ends it then."""
    if not (self._full_stop(cs) and long_enabled and not long_override and not cs.gasPressed):
      return False
    self.reason = "hold_no_frame"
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
    # A stopped scene repeats identical readings, which look old here; the 2.5 s carLogMux4Fresh gate bounds a held lead instead.
    return self._fb_seq, 0 if self.active else now_ns - self._fb_ns

  def _publish_lead(self, v_ego: float, now_ns: int) -> None:
    """Dead-reckon the stored frame's distance to now with the ego speed against the frame-time lead speed."""
    age_s = max(0, now_ns - self._frame_ns) * 1e-9
    closing = max(0.0, v_ego - self.v_lead)
    self.d_rel = max(0.0, self._frame_dx - 0.5 * (self._closing0 + closing) * age_s)

  @staticmethod
  def _radar_lead(sm):
    if not (sm.seen['radarState'] and sm.valid['radarState']):
      return None
    lead = sm['radarState'].leadOne
    return lead if lead.present else None

  def _hold(self, sm, v_ego: float, now_ns: int, reason: str | None = None) -> bool:
    """Publish the held lead, then vision confirmation (D2) and the unconfirmed-lead limits (D3 contradiction, D4 close range)."""
    self._publish_lead(v_ego, now_ns)
    if reason is not None:
      self.reason = reason
    lead = self._radar_lead(sm)
    if lead is not None and abs(lead.dRel - self.d_rel) <= _vision_tol(self.d_rel):
      self._vision_hits += 1
      self.vision_confirmed = self.vision_confirmed or self._vision_hits >= VISION_CONFIRM_CYCLES
    else:
      self._vision_hits = 0
    if self.vision_confirmed:
      return True
    if lead is not None and lead.dRel > self.d_rel + _vision_tol(self.d_rel):
      return self._release("vision_contradicts")
    if self.d_rel < D_VS:
      return self._release("unconfirmed_close")
    return True

  def _v_ego_at(self, ns: int, v_ego: float) -> float:
    """Ego speed at a frame time from the last V_HIST_NS (the oldest kept sample for an older frame)."""
    for t, v in reversed(self._v_hist):
      if t <= ns:
        return v
    return self._v_hist[0][1] if self._v_hist else v_ego

  def update(self, sm, long_enabled: bool, long_override: bool, v_cruise: float) -> bool:
    """Decide the CH lead for this planner cycle. True when active: self.d_rel / self.v_lead hold the lead."""
    if not self.enabled:
      self._last_stamp_ns = 0
      self._v_hist.clear()
      return self._release("off")

    cs = sm['carState']
    v_ego = float(cs.vEgo)
    if not (math.isfinite(v_ego) and math.isfinite(v_cruise)):
      self._last_stamp_ns = 0
      return self._release("invalid")

    now_ns = self._clock_ns(sm)
    if self._v_hist and now_ns < self._v_hist[-1][0]:
      self._v_hist.clear()
    self._v_hist.append((now_ns, v_ego))
    while now_ns - self._v_hist[0][0] > V_HIST_NS:
      self._v_hist.popleft()
    if not 0 < self._overruled_until_ns - now_ns <= OVERRULED_COOLDOWN_NS:
      self._overruled_until_ns = 0
    if cs.gasPressed and self.active and self.v_lead == 0.0 and (self._stopped_hold or cs.standstill):
      # Remember gas out of the stop even if the CAN frame is stale or out of order.
      self._overruled_until_ns = now_ns + OVERRULED_COOLDOWN_NS

    if not (sm.seen['carStateSP'] and sm.valid['carStateSP']):
      self._fb_key, self._last_stamp_ns = None, 0
      return self._keep_or_release(cs, long_enabled, long_override, v_ego, now_ns, "no_gate")
    gate = sm['carStateSP'].teslaLaneGate
    if not (gate.chEnabled and gate.carLogMux4Fresh):
      self._fb_key, self._last_stamp_ns = None, 0
      return self._keep_or_release(cs, long_enabled, long_override, v_ego, now_ns, "stale")
    # Sample before any early return, so a frame that arrived during a blinker or curve is never aged as new afterwards.
    if now_ns + AGE_SKEW_NS < self._last_stamp_ns:
      self._last_stamp_ns = 0
    frame_ns = int(getattr(gate, "carLogMux4MonoTime", 0) or 0)
    yield_reason = self._yield_reason(sm, cs, gate, long_enabled, long_override)
    if yield_reason not in (None, "driver") and self._full_stop(cs):
      yield_reason = None  # a blinker, curve, lane change or overtake state would launch the car at the target
    if 0 < frame_ns < self._last_stamp_ns:
      # Out-of-order older timestamp: never use its dx / vx_rel to update the lead, but still yield to the driver.
      if yield_reason is None and self.active and -AGE_SKEW_NS <= now_ns - self._frame_ns <= ACTIVE_MAX_AGE_NS:
        return self._hold(sm, v_ego, now_ns)
      if yield_reason is None and self._stopped_hold_kept(cs, long_enabled, long_override):
        self._publish_lead(v_ego, now_ns)
        return True
      return self._release(yield_reason or "stale")
    if frame_ns > self._last_stamp_ns:
      self._last_stamp_ns = frame_ns
    frame_id, age_ns = self._sample(gate, now_ns)

    if yield_reason is not None:
      return self._release(yield_reason)
    if cs.standstill and not self.active:
      return self._release("standstill")

    if not 0 <= age_ns <= (ACTIVE_MAX_AGE_NS if self.active else MAX_AGE_NS):
      # Keep pending 2-frame confirmation across a brief 1 Hz BLE jitter (> 1.2 s); CONFIRM_MAX_GAP_NS expires truly old hazards.
      if self._stopped_hold_kept(cs, long_enabled, long_override):
        self._publish_lead(v_ego, now_ns)
        return True
      return self._release("stale", reset_confirm=self.active or age_ns < 0)

    lead_dx, vx_rel = float(gate.leadTargetDx), float(gate.leadTargetVxRel)
    if not (gate.leadTargetVxRelValid and math.isfinite(lead_dx) and math.isfinite(vx_rel)) or lead_dx <= 0.0:
      return self._release("no_lead")
    new_frame = frame_id != self._lead_id
    sample_ns = now_ns - age_ns
    if new_frame:
      # The lead's own speed is fixed when its frame is first seen, from the ego speed at the frame time (D5): v_ego now + a stale
      # vx_rel would read a braking ego as a slowing lead.
      self._cand_v_abs = self._v_ego_at(sample_ns, v_ego) + vx_rel
      v_new = max(0.0, self._cand_v_abs)
      self._lead_id = frame_id
      self._cand_v = 0.0 if v_new < STOP_LEAD_SPEED else v_new
    full_stop = self._full_stop(cs)
    if self._cand_v_abs < -V_ONC:
      # D5 oncoming target: never a lead. A vision-confirmed lead treats it as a missed frame (kept through a full stop).
      if not (self.active and self.vision_confirmed) or (not full_stop and now_ns - self._frame_ns > ACTIVE_MAX_AGE_NS):
        return self._release("oncoming")
      return self._hold(sm, v_ego, now_ns, "hold_oncoming")
    if self.active and not full_stop and frame_id != self._frame_id and not (
        new_frame and _consistent(self._frame_dx, self._frame_vx_rel, sample_ns - self._frame_ns, lead_dx, vx_rel)):
      # Not the held target (a one-frame adjacent-lane pop-in, or a new target): treat it as a missed frame and dead-reckon the
      # held one for at most ACTIVE_MAX_AGE_NS; a real new target then re-enters through the entry rules. D6: two new frames in a
      # row beyond the held track mean it is gone; _hold() releases an unconfirmed lead below D_VS or contradicted by vision.
      if new_frame:
        residual, tol = _dx_residual(self._frame_dx, self._frame_vx_rel, sample_ns - self._frame_ns, lead_dx, vx_rel)
        self._jump_far = self._jump_far + 1 if residual > tol else 0
        if self._jump_far >= JUMP_FAR_FRAMES:
          return self._release("jump_far")
      if now_ns - self._frame_ns > ACTIVE_MAX_AGE_NS:
        return self._release("jump")
      return self._hold(sm, v_ego, now_ns, "hold_jump")
    v_lead = self._cand_v
    # Distance at now, not at the frame time: an aged frame must not pass the close-range floor or a vision check on its stale distance.
    closing = max(0.0, v_ego - v_lead)
    dx_now = max(0.0, lead_dx - closing * (age_ns * 1e-9))
    if not full_stop and self._bypassing_obstacle(sm, dx_now):
      return self._release("bypass")
    if not self.active:
      if self._overruled_until_ns:
        return self._release("overruled")
      if v_ego < MIN_EGO_SPEED:
        return self._release("slow")
      ttc_now = dx_now / max(closing, MIN_CLOSING)
      if dx_now > _entry_max_dx(v_ego) or vx_rel > -MIN_CLOSING or v_lead >= v_cruise - CRUISE_MARGIN_MS:
        return self._release("no_lead")
      # Never start when radar / vision already sees this car (or a closer one), or its state is unknown. A held lead is not
      # released for it: effective_radar_state() hands the MPC that closer radar lead each cycle, so a flicker falls back here.
      if not (sm.seen['radarState'] and sm.valid['radarState']):
        return self._release("no_radar")
      lead = sm['radarState'].leadOne
      if lead.present and lead.dRel <= dx_now + VISION_COVER_M:
        return self._release("vision_sees")
      if lead.present and lead.dRel > dx_now + _vision_tol(dx_now):
        return self._release("vision_contradicts")  # D3: vision sees the lane clear past the CH distance
      if not (ttc_now <= HAZARD_TTC_S or dx_now <= max(HAZARD_DX_MIN, v_ego * HAZARD_HEADWAY_S)):
        return self._release("no_hazard")
      if dx_now < max(D_VS, v_ego * MIN_ENTRY_HEADWAY_S) or ttc_now < MIN_ENTRY_TTC_S:
        return self._release("too_close")
      if frame_id != self._hazard_id:
        dt_ns = sample_ns - self._hazard_ns if self._hazard_id is not None else 0
        if self._hazard_id is None or dt_ns <= 0 or dt_ns > CONFIRM_MAX_GAP_NS:
          self._confirmed = False
          self._hazard_id, self._hazard_ns, self._hazard_dx, self._hazard_vx_rel = frame_id, sample_ns, lead_dx, vx_rel
        elif dt_ns >= CONFIRM_MIN_GAP_NS:
          self._confirmed = _consistent(self._hazard_dx, self._hazard_vx_rel, dt_ns, lead_dx, vx_rel)
          self._hazard_id, self._hazard_ns, self._hazard_dx, self._hazard_vx_rel = frame_id, sample_ns, lead_dx, vx_rel
      if not self._confirmed:
        self.reason = "confirming"
        return False
      self.active, self._enter_dx, self._confirmed = True, lead_dx, True
    elif vx_rel > RECEDING_VX_REL and (v_ego < MIN_EGO_SPEED or lead_dx > max(HAZARD_DX_MIN, v_ego * HAZARD_HEADWAY_S)):
      # Pulling away: end it. Above entry speed and inside the hazard headway keep following (the MPC opens the gap itself):
      # releasing there would re-accelerate at the target and need a fresh 2-frame entry (sawtooth).
      return self._release("receding")
    elif lead_dx > max(_entry_max_dx(v_ego), self._enter_dx * FAR_DX_FACTOR):
      return self._release("far")

    if new_frame:
      self.v_lead, self._frame_dx, self._frame_ns, self._frame_vx_rel = v_lead, lead_dx, sample_ns, vx_rel
      self._frame_id, self._closing0, self._jump_far = frame_id, max(0.0, -vx_rel), 0
    if not self._hold(sm, v_ego, now_ns, "active"):
      return False
    self._stopped_hold = bool(cs.standstill) and self.v_lead == 0.0 and self.vision_confirmed
    return True

  def _authority_distance(self, sm, v_ego: float) -> float:
    """D1 floor from the planner MPC's live tuning (user tuning included) and personality; never below what any backend asks."""
    tuning = getattr(self._mpc, 'runtime_tuning', DEFAULT_TUNING)
    if self._mpc is None or getattr(self._mpc, 'high_speed_comfort_enabled', False):
      comfort = float(np.interp(v_ego, TN_COMFORT_BP, [tuning.comfort_brake, min(tuning.comfort_brake, TN_COMFORT_MIN)]))
      tuning = replace(tuning, comfort_brake=comfort)
    try:
      t_follow = follow_distance_for_personality(sm['selfdriveState'].personality, tuning)
    except (AttributeError, KeyError, NotImplementedError):
      t_follow = follow_distance_for_personality(LongitudinalPersonality.relaxed, tuning)  # the longest follow time
    official = None if self._mpc is None else isinstance(self._mpc, OfficialMpc)
    return authority_distance(v_ego, self.v_lead, t_follow, authority_cap(v_ego), tuning, official)

  def effective_radar_state(self, sm, v_cruise: float):
    """radarState with the active CH 0x5D9 lead as leadOne, computed once per cycle; sm['radarState'] itself when nothing changes.

    modelProb 0 keeps the lead on the MPC's radar-only path (never fused with modelV2.leadsV3) and out of FCW (needs modelProb > 0.9).
    A radar leadOne that is closer than (or within VISION_COVER_M of) the CH lead is already the right lead: nothing changes.
    """
    radar = sm['radarState']
    self.update(sm, sm['carControl'].enabled, sm['carControl'].cruiseControl.override, v_cruise)
    if not self.active or (radar.leadOne.present and radar.leadOne.dRel <= self.d_rel + VISION_COVER_M):
      return radar
    v_ego = float(sm['carState'].vEgo)
    self.d_mpc = self.d_rel
    if not self.vision_confirmed:  # D1
      self.d_mpc = max(self.d_rel, self._authority_distance(sm, v_ego))
    msg = messaging.new_message('radarState')
    msg.radarState = radar  # real capnp copy; every other field (errors, leadTwo, ...) stays as the radar sent it
    if radar.leadOne.present and (not radar.leadTwo.present or radar.leadOne.dRel < radar.leadTwo.dRel):
      msg.radarState.leadTwo = radar.leadOne
    rs = msg.radarState
    lead = rs.init('leadOne')
    lead.present, lead.dRel, lead.yRel, lead.vLead, lead.vLeadK = True, self.d_mpc, 0.0, self.v_lead, self.v_lead
    lead.vRel, lead.aLeadK, lead.aLeadTau = self.v_lead - v_ego, 0.0, _LEAD_ACCEL_TAU
    lead.modelProb, lead.radar = 0.0, False
    self._radar_msg = msg  # keep the builder's message alive
    return rs

  def _keep_or_release(self, cs, long_enabled: bool, long_override: bool, v_ego: float, now_ns: int, reason: str) -> bool:
    if self._stopped_hold_kept(cs, long_enabled, long_override):
      self._publish_lead(v_ego, now_ns)
      return True
    return self._release(reason)
