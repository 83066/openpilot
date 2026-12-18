import json
import math
import os
import time
import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.selfdrive.controls.lib.tesla_signal import (
  SignalHistory, TLSSC_SHM_PATH, read_tlssc_shm, SHM_STALE_S, CONFIRM_RED_S, STOP_BUFFER_M, A_TLSSC_URGENT_MIN, J_TLSSC_URGENT_FALLBACK,
)
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.tesla_p4_lead import Reader as P4LeadReader
from openpilot.selfdrive.controls.lib.tesla_tl_shadow import LIGHT_OFF, FlashDetector, required_stop_distance
from openpilot.selfdrive.controls.lib.tesla_custom_config import (
  CONFIG_PATH as CUSTOM_CONFIG_PATH,
  LAUNCH_PROFILES,
  TLSSC_BRAKE_PROFILES,
  load_config as load_custom_config,
  tlssc_can_time,
)

TLSSC_PARAM_PATH = "/data/tesla_tlssc"

# 0x25D APP_trafficControl / DAS_road constants (verified on China Model Y HW3)
CTYPE_STOP = 2
CTYPE_TRAFFIC_LIGHT = 3

LIGHT_NONE = 0
LIGHT_RED = 1
LIGHT_GREEN = 2
LIGHT_YELLOW = 3

SM_ACTIVE_STATES = (1, 2, 3, 4, 5)  # STANDBY, AWARE, WARNING, STOPPING, STOPPED
SM_CONTINUING = 6

# Tuning & safety thresholds
MAX_DIST_M = 135.0              # Act on traffic lights up to 135m ahead for earlier, gentler braking
STOP_LINE_DISTANCE_SATURATION_M = 255.0  # Saturated 0xFF at the vehicle's 1 m/count scale
LATCH_DIST_M = 20.0             # Latch red stop below 20m to bridge head-car blindspot (STOP/NONE)
QUEUE_CREEP_RELEASE_DIST_M = 14.0  # If stopped by a queue >14m before stop line, release braking so car can creep up
QUEUE_CREEP_REARM_DIST_M = 12.0    # Re-arm red braking below 12m so car always stops cleanly at the stop line
CONFIRM_YELLOW_S = 0.10         # Fast yellow confirmation (2 frames) for short 3s yellow phase
CONFIRM_GREEN_S = 0.25          # Continuous green confirmation before releasing stop
CONFIRM_GREEN_MOVING_S = 0.10
GREEN_MOVING_MIN_V = 1.5       # m/s
FAR_DROP_RELEASE_S = 0.60       # Drop unlatched far red after signal disappears
GAS_OVERRIDE_COOLDOWN_S = 3.5   # Holdoff after driver taps gas to proceed through intersection

A_ONSET = -0.75                 # Start gentle braking earlier when required decel reaches -0.75 m/s^2
A_YELLOW_MAX_COMFORT = 2.5      # Stop for yellow when required decel <= 2.5 m/s^2 (~41m @ 50kph)
A_TLSSC_MIN = -2.4              # Comfortable max TLSSC braking (m/s^2); MPC/E2E retain full emergency braking
A_TLSSC_HOLD = -1.5             # Standstill hold accel when stopped at stop line
A_TLSSC_FINISH_MAX = -0.35      # Avoid endless creeping once actively braking
J_TLSSC_COMFORT = 1.2           # m/s^3 comfortable braking onset jerk
J_TLSSC_URGENT = 2.2            # m/s^3 firm braking onset jerk
J_TLSSC_RELEASE = 2.0           # m/s^3 jerk when easing off

# Route 000000d1 (2026-12-14) fixes
FINAL_SOFT_V = 18.0 / 3.6       # below this, a stop that overran the 2.5 m buffer finishes at the line instead of -2.8
FINAL_SOFT_A = -1.5             # only when the buffer target would need harder than this
FINAL_LINE_BUFFER_M = 1.2       # finish this far before the (dead-reckoned) stop line
DARK_HOLD_S = 3.0               # keep braking while Tesla drops the colour (NONE) but still tracks the same intersection
SAME_INTERSECTION_SLACK_M = 8.0 # stop-line distance may jitter up this much and still be the same intersection
DIST_JUMP_ACCEPT_S = 1.0        # single-frame stop-line jumps away (74 -> 118 m, 11 -> 84 m) are ignored this long

# Highway / closed-access suppression thresholds
HIGHWAY_CONFIRM_S = 0.40        # Debounce UI_controlledAccess=1
HIGHWAY_HOLDOFF_S = 2.50        # Stay suppressed briefly when leaving controlled access
HIGHWAY_SPEED_KPH = 90.0        # Never trigger TLSSC braking at >= 90 kph
HIGHWAY_LIMIT_KPH = 90.0        # Suppress on roads with >= 90 kph speed limit
HIGHWAY_CLASS1_LIMIT_KPH = 80.0 # Suppress on UI_roadClass=1 (CLASS_1_MAJOR) with >= 80 kph limit
MAP_DATA_STALE_S = 3.0          # 0x238 UI_driverAssistMapData (~1 Hz); expire stale highway flag after 3 s
CAN_FUTURE_TOLERANCE_S = 0.05   # Source frame can arrive just after this cycle reads the clock

# Require an observed stop and independent green samples before proposing a launch.
# The planner still has to grant permission on every cycle.
LAUNCH_WINDOW_S = 6.0           # max assist duration after trigger
ROLLING_GREEN_WINDOW_S = 1.0   # brief coast assist after a confirmed red-to-green transition
LAUNCH_END_V = 18.0 / 3.6       # stop assisting above 18 kph (model has clearly taken over)
LAUNCH_TRIGGER_MAX_V = 10.0 / 3.6  # only trigger from (near) standstill / crawling
LAUNCH_GREEN_MAX_DIST_M = 40.0  # green trigger only when the light is right at us
LAUNCH_A_START = 0.50           # m/s^2, crisp EV launch well above should_stop()'s 0.1 threshold
LAUNCH_A_MAX = 1.35             # m/s^2 brisk, linear pull-away (eliminates two-stage feel)
LAUNCH_JERK = 1.6               # m/s^3 responsive ramp
LAUNCH_E2E_ABORT = -0.60        # model braking harder than this (pedestrian, crossing traffic) aborts assist

# Ported from onemiless/openpilot dev-sp-chcan (MIT) traffic_control, re-implemented here; tesla_tl_shadow replays the
# same logic on real 0x25D logs (tools/tesla_tl_replay.py).
ACTUATOR_DELAY_S = 0.15         # brake request -> wheel decel: the planned stop starts after it (P0-3)
DIST_DEAD_RECKON_MAX_S = 0.6    # 0x25D arrives at 2-4 Hz: subtract our travel since the frame, up to this age (P0-3)
PRE_ARM_COAST_S = 2.0           # confirmed red within this travel time of braking onset: lift throttle first (P0-2)
COAST_RELEASE_J = 1.0           # m/s^3 from the current positive accel down to the 0 m/s^2 coast
QUEUE_GUARD_MIN_M = 5.0         # a queue owns the stop only while our stop target is beyond max(this, stop distance) (P1-1)
QUEUE_LEAD_CONFIRM_S = 0.5      # lead present this long before it may own the stop
QUEUE_LEAD_BRAKE = 2.0          # m/s^2 assumed for the lead's own stop when predicting where it ends
LAUNCH_VETO_DX_M = 10.0         # a car this close ahead that has not moved holds back the green launch assist (P1-2)
LAUNCH_VETO_MOVING_V = 0.5      # m/s: the car ahead counts as moving off above this
FLASH_HOLD_S = 1.5              # a confirmed flashing green stays flashing this long after its last OFF edge (P0-4)
RED_AT_LINE_M = 2.0             # a new red this close while moving is a light we are already at or past
GREEN_CONTINUING_AMBIGUOUS_S = 0.3  # green confirm while moving with Tesla CONTINUING, despite a distance-jump flag
MODEL_GO_ACCEL = 0.15           # held at a line whose light is out of view: the driving model's go (m/s^2) ...
MODEL_GO_S = 0.5                # ... held this long releases the stop (000000d6: no green on 0x25D, model went 3.9 s early)
MODEL_GO_RED_QUIET_S = 2.0      # ... and only with no RED on 0x25D this long
STANDSTILL_LOST_RELEASE_S = 2.0 # release stale latch if 0x25D completely drops the intersection while stopped
QUEUE_FOLLOW_CREEP_MIN_DIST_M = 6.5  # allow creeping behind a moving lead when stopped 6.5..14 m from the line
GREEN_REVERSAL_IGNORE_S = 6.0   # one signal head cannot go GREEN -> RED this fast without a yellow (China: flash + 3 s yellow)
A_FLASH_MAX_COMFORT = 2.0       # a flashing green is still green: stop for it only if this decel (with ramp) is enough


def read_tlssc_enabled(param_path: str = TLSSC_PARAM_PATH) -> bool:
  try:
    with open(param_path, "r", encoding="utf-8") as f:
      return f.read().strip().lower() in ("1", "true", "on", "yes")
  except OSError:
    return False


class TeslaTlsscController:
  """Conservative Tesla 0x25D TLSSC red-light smooth stopping controller with 0x238 highway suppression.

  Designed strictly as an additive safety/stopping constraint via min(mpc, cruise, e2e, tlssc):
  - Never weakens MPC lead braking or E2E braking.
  - Suppressed on closed-access highways/expressways (0x238 UI_controlledAccess, speed limit, speed).
  - Latches red stops inside 20m to bridge head-car overhead blindspot (STOP/NONE).
  - Releases conservatively on confirmed GREEN or driver accelerator tap.
  """

  def __init__(self, is_tesla: bool = True, dt: float = DT_MDL,
               param_path: str = TLSSC_PARAM_PATH, shm_path: str = TLSSC_SHM_PATH,
               config_path: str = CUSTOM_CONFIG_PATH):
    self.is_tesla = is_tesla
    self.dt = dt
    self.param_path = param_path
    self.shm_path = shm_path
    self.config_path = config_path
    self.frame = 0
    self.enabled = False
    self.launch_profile = LAUNCH_PROFILES[1]
    self.brake_profile = TLSSC_BRAKE_PROFILES[1]
    self.ui_shm_path = "/dev/shm/tesla_tlssc_ui.json"
    self._ui_chime_seq = 0
    self._ui_last_state = "IDLE"
    self._ui_last_chime = 0
    self._ui_last_pub = -10.0
    self.session_id = 0           # P0-5: +1 per armed stop (red/stoppable yellow/flashing green); never reset
    self.launch_session = 0       # session whose green started the launch assist
    self.flash = FlashDetector()
    self.p4_lead = P4LeadReader()
    self.reset()

  def reset(self) -> None:
    self.history = SignalHistory()
    self.signal_ambiguous = False
    self.green_pending = False
    self.red_confirm_s = 0.0
    self.green_since = None
    self.green_last = None
    self.lost_s = 0.0
    self.red_active = False
    self.red_latched = False
    self.braking = False
    self.last_dist = 254.0
    self.last_accel = 0.0
    self.gas_override_until = -10.0
    self.highway_confirm_s = 0.0
    self.highway_hold_until = -10.0
    self.highway_suppressed = False
    self.dark_s = 0.0
    self.dist_age = 0.0
    self.jump_s = 0.0
    self.dist_ts = 0.0
    self.queue_lead_s = 0.0
    self.queue_owned = False
    self.queue_handover = False
    self.coasting = False
    self.coast_accel = 0.0
    self.flash_until = -10.0
    self.last_frame_ts = 0.0
    self.launch_vetoed = False
    self.launch_pending = 0       # session whose green launch waits for the car ahead
    self.green_seen_ts = None     # last GREEN frame of this intersection since its last YELLOW (CAN time)
    self.green_seen_dist = 0.0
    self.green_seen_frame_ts = 0.0
    self.model_go_s = 0.0
    self.lost_target = None
    self.last_red_ts = -10.0
    self.launch_by_model = False
    self.red_reversal_ignored = False
    self.flash.reset()
    self._reset_launch()

  def _reset_launch(self) -> None:
    self.launch_until = -10.0
    self.launch_accel = 0.0
    self.launch_active = False
    self.launch_announced = False
    self.launch_rolling = False
    self.tl_red_visible = False
    self.engaged = False
    self.now = 0.0

  def _start_launch(self, now: float, *, rolling: bool = False, by_model: bool = False) -> None:
    self.launch_by_model = by_model
    if not self.launch_active:
      self.launch_accel = self.launch_profile["a_start"]
      self.launch_announced = False
    self.launch_active = True
    self.launch_rolling = rolling
    self.launch_until = now + (ROLLING_GREEN_WINDOW_S if rolling else LAUNCH_WINDOW_S)

  def _publish_ui_state(self, now: float, should_stop: bool) -> None:
    if self.launch_active and self.launch_announced:
      state = "LAUNCH"
    elif should_stop and self.red_latched and not self.tl_red_visible:
      state = "STOPPED_LATCH"
    elif should_stop:
      state = "STOPPED_RED"
    elif self.braking:
      state = "STOPPING"
    else:
      state = "IDLE"

    if (state == self._ui_last_state and
        self._ui_chime_seq == self._ui_last_chime and
        (state == "IDLE" or (now - self._ui_last_pub) < 0.25)):
      return

    self._ui_last_state = state
    self._ui_last_chime = self._ui_chime_seq
    self._ui_last_pub = now
    try:
      payload = {
        "ts": round(now, 2),
        "state": state,
        "dist": int(round(max(0.0, self.last_dist))),
        "chime_seq": self._ui_chime_seq,
        "sid": self.session_id,
      }
      tmp = f"{self.ui_shm_path}.tmp"
      with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, separators=(",", ":"))
      os.replace(tmp, self.ui_shm_path)
    except OSError:
      pass

  def launch_assist(self, v_ego: float, a_e2e: float, *, allowed: bool = False, allow_rolling: bool = False) -> tuple[bool, float]:
    """Called by the planner after update(): (active, launch accel floor for the e2e candidate)."""
    if not self.launch_active:
      return False, 0.0
    if (not allowed or not self.engaged or self.now >= self.launch_until or v_ego >= LAUNCH_END_V or
        a_e2e <= LAUNCH_E2E_ABORT or self.tl_red_visible or self.highway_suppressed or
        (self.launch_rolling and not allow_rolling)):
      self.launch_active = False
      self.launch_accel = 0.0
      self._publish_ui_state(self.now, False)
      return False, 0.0
    if not self.launch_announced:
      self.launch_announced = True
      self._ui_chime_seq += 1
    self._publish_ui_state(self.now, False)
    if self.launch_rolling:
      return True, 0.0
    self.launch_accel = min(self.launch_profile["a_max"], self.launch_accel + self.launch_profile["jerk"] * self.dt)
    return True, self.launch_accel

  def _clear_stop(self, *, keep_green=False) -> None:
    self.lost_target = None
    self.red_confirm_s = 0.0
    if not keep_green:
      self.green_since = self.green_last = None
    self.lost_s = 0.0
    self.red_active = False
    self.red_latched = False
    self.braking = False
    self.last_accel = 0.0
    self.dark_s = 0.0
    self.jump_s = 0.0
    self.queue_owned = False
    self.queue_handover = False
    self.coasting = False

  def _arm(self) -> None:
    if not self.red_active:
      self.session_id += 1
    self.red_active = True

  def _dist_now(self, v_ego: float, can_now: float) -> float:
    """Stop-line distance moved to now by our travel since the frame it came from (bounded age)."""
    age = min(max(can_now - self.dist_ts, 0.0), DIST_DEAD_RECKON_MAX_S) if self.dist_ts > 0.0 else 0.0
    return max(self.last_dist - v_ego * age, 0.0)

  def _set_dist(self, dist: float, ts: float) -> None:
    self.last_dist, self.dist_ts = dist, ts

  @staticmethod
  def _lead(sm):
    try:
      lead = sm['radarState'].leadOne
    except (KeyError, AttributeError):
      return None
    return lead if getattr(lead, 'present', False) else None

  def _queue_owns_stop(self, sm, v_ego: float, a_ego: float, d_line: float) -> bool:
    """P1-1: a confirmed lead that will itself be stopped before our stop target owns the motion; TLSSC steps back
    while the target is still beyond our own comfortable stop distance, so the lead going away leaves room to stop."""
    lead = self._lead(sm)
    if lead is None or not lead.dRel > 0.0:
      self.queue_lead_s = 0.0
      return False
    self.queue_lead_s += self.dt
    target = d_line - STOP_BUFFER_M
    lead_stop = lead.dRel + max(float(lead.vLead), 0.0) ** 2 / (2.0 * QUEUE_LEAD_BRAKE)
    guard = max(QUEUE_GUARD_MIN_M, required_stop_distance(v_ego, a_ego, ACTUATOR_DELAY_S,
                                                          -self.brake_profile["a_min"], self.brake_profile["j_comfort"]))
    return self.queue_lead_s >= QUEUE_LEAD_CONFIRM_S and lead_stop <= target and target > guard

  @staticmethod
  def _model_going(sm) -> bool:
    try:
      action = sm['modelV2'].action
    except (KeyError, AttributeError):
      return False  # unknown: never discount a red
    return not action.shouldStop and action.desiredAcceleration >= 0.0

  def _blind_clear(self, sm, now, v_ego):
    """Unknown sensor health or a second target cannot authorize a blind release."""
    keys = ["modelV2", "radarState", "carState"]
    try:
      if not sm.all_checks(keys) or not sm["carState"].canValid:
        return False
      if not all(0 < sm.logMonoTime[k]*1e-9 <= now <= sm.logMonoTime[k]*1e-9 + .15 for k in keys):
        return False
      r = sm["radarState"]
      e = r.radarErrors
      if r.leadTwo.present or e.canError or e.radarFault or e.wrongConfig or e.radarUnavailableTemporary:
        return False
      if r.leadOne.present and not (math.isfinite(r.leadOne.dRel) and r.leadOne.dRel > 0 and math.isfinite(r.leadOne.vLead)):
        return False
      act = sm["modelV2"].action
      return (not act.shouldStop and math.isfinite(act.desiredAcceleration) and act.desiredAcceleration >= MODEL_GO_ACCEL
              and not self._launch_blocked_by_lead(sm, v_ego))
    except (KeyError, AttributeError, TypeError, ValueError):
      return False

  def _lost_confirmed(self, ts, kind, dist):
    # Count elapsed source time, never planner ticks. Do not mix absent and distant targets.
    prev = self.lost_target
    if prev is None or kind != prev[0] or ts < prev[2] or ts-prev[2] > SHM_STALE_S or abs(dist-prev[3]) > 6.:
      self.lost_target = (kind, ts, ts, dist)
      return False
    if ts <= prev[2]:
      return False
    self.lost_target = (kind, prev[1], ts, prev[3])
    return ts-prev[1] >= STANDSTILL_LOST_RELEASE_S

  def _launch_blocked_by_lead(self, sm, v_ego: float) -> bool:
    """P1-2: a car right ahead that has not moved yet holds back the green launch assist. The camera/radar lead
    decides when it sees one; Tesla's 0x5D9 target (relayed by the P4, ~1 Hz) only covers when it sees none."""
    lead = self._lead(sm)
    if lead is not None:
      return lead.dRel < LAUNCH_VETO_DX_M and lead.vLead < LAUNCH_VETO_MOVING_V
    target = self.p4_lead.get()
    return target is not None and target[0] < LAUNCH_VETO_DX_M and v_ego + target[1] < LAUNCH_VETO_MOVING_V

  def _refresh_enabled(self) -> bool:
    if not self.is_tesla:
      return False
    if self.frame % max(1, int(round(1.0 / self.dt))) == 0:
      self.enabled = read_tlssc_enabled(self.param_path)
      cfg = load_custom_config(self.config_path)
      self.launch_profile = LAUNCH_PROFILES[cfg["launch_level"]]
      self.brake_profile = TLSSC_BRAKE_PROFILES[cfg["brake_level"]]
    self.frame += 1
    return self.enabled

  def update(self, sm, v_ego: float, a_prev: float, reset_state: bool,
             now: float | None = None, tlssc_data: dict | None = None) -> tuple[float, bool]:
    t_now = time.monotonic() if now is None else now
    can_now = tlssc_can_time() if now is None else now
    a_cmd, should_stop = self._update_core(sm, v_ego, a_prev, reset_state, t_now, can_now, tlssc_data)
    if not self.launch_active:
      self._publish_ui_state(t_now, should_stop)
    return a_cmd, should_stop

  def _update_core(self, sm, v_ego: float, a_prev: float, reset_state: bool,
                   now: float, can_now: float, tlssc_data: dict | None = None) -> tuple[float, bool]:
    if not self._refresh_enabled():
      self.reset()
      return ACCEL_MAX, False

    cs = sm['carState']
    sd = sm['selfdriveState']
    ctrl = sm['controlsState']

    engaged = sd.enabled and not ctrl.forceDecel and not cs.brakePressed
    self.now = now
    self.green_pending = False
    if not engaged:
      self.reset()
      return ACCEL_MAX, False
    self.engaged = True

    data = tlssc_data if tlssc_data is not None else read_tlssc_shm(self.shm_path)
    source_ts = float(data.get("ts", 0.0)) if data else 0.0
    data_ok = source_ts > 0.0 and -CAN_FUTURE_TOLERANCE_S <= can_now - source_ts <= SHM_STALE_S
    self.dist_age = max(0.0, can_now - source_ts) if data_ok else 0.0
    light_now = int(data.get("light", 0)) if data_ok else LIGHT_NONE
    vl_now = int(data.get("vL", 0)) if data_ok else 0
    ctype_now = int(data.get("ctype", 0)) if data_ok else 0
    self.tl_red_visible = (ctype_now == CTYPE_TRAFFIC_LIGHT and vl_now == 1 and light_now == LIGHT_RED)
    if light_now in (LIGHT_RED, LIGHT_YELLOW):
      self.last_red_ts = can_now
    if data_ok and source_ts != self.last_frame_ts:
      # P0-4: feed each new 0x25D frame once. Regular GREEN/dark alternation (dark = NONE or OFF; the dark half may drop
      # the control point for a frame) is a flashing green.
      self.last_frame_ts = source_ts
      if self.flash.observe(source_ts, light_now, 0):
        self.flash_until = now + FLASH_HOLD_S
      if light_now in (LIGHT_RED, LIGHT_YELLOW):
        self.flash_until = -10.0

    if cs.gasPressed:
      # A pedal override is not independent evidence of a green light.
      self.launch_active = False
      self.launch_accel = 0.0
      self._clear_stop()
      self.gas_override_until = now + GAS_OVERRIDE_COOLDOWN_S
      return ACCEL_MAX, False

    if not data_ok:
      self._clear_stop()
      self.launch_active = False
      self.launch_accel = 0.0
      return ACCEL_MAX, False

    # 1. Highway / closed-access suppression (0x238 + speed limit + speed)
    if "map_ts" in data:
      map_ts = float(data.get("map_ts", 0.0))
      map_ok = map_ts > 0.0 and -CAN_FUTURE_TOLERANCE_S <= can_now - map_ts <= MAP_DATA_STALE_S
    else:
      map_ok = True
    ctrl_access = int(data.get("ctrl_access", 0)) if map_ok else 0
    road_class = int(data.get("road_class", 0)) if map_ok else 0
    fused_lim_kph = float(data.get("fused_lim_kph", 0.0))

    map_lim_kph = 0.0
    try:
      lmd = sm['liveMapDataSP']
    except KeyError:
      lmd = None
    if lmd is not None and getattr(lmd, 'speedLimitValid', False):
      map_lim_kph = float(lmd.speedLimit) * CV.MS_TO_KPH

    eff_lim_kph = max(fused_lim_kph, map_lim_kph)
    v_kph = v_ego * CV.MS_TO_KPH

    if ctrl_access == 1:
      self.highway_confirm_s += self.dt
      if self.highway_confirm_s >= HIGHWAY_CONFIRM_S:
        self.highway_hold_until = now + HIGHWAY_HOLDOFF_S
    else:
      self.highway_confirm_s = 0.0

    is_highway = (
      ctrl_access == 1 or
      now < self.highway_hold_until or
      v_kph >= HIGHWAY_SPEED_KPH or
      eff_lim_kph >= HIGHWAY_LIMIT_KPH or
      (road_class == 1 and eff_lim_kph >= HIGHWAY_CLASS1_LIMIT_KPH)
    )
    self.highway_suppressed = is_highway
    if is_highway:
      self._clear_stop()
      return ACCEL_MAX, False

    if now < self.gas_override_until:
      return ACCEL_MAX, False

    # 2. Parse 0x25D TLSSC signals
    sm_state = int(data.get("sm", 0))
    ctype = int(data.get("ctype", 0))
    dist = float(data.get("dist", 254))
    light = int(data.get("light", 0))
    v_light = int(data.get("vL", 0))

    # On 60..88 kph expressways, dynamically extend stop-line lookahead up to 210 m so TLSSC
    # starts gentle pre-arm coasting / smooth braking early instead of late -2.7 m/s^2 stops.
    dyn_max_dist = self.brake_profile["max_dist"]
    if v_kph >= 60.0:
      dyn_max_dist = max(dyn_max_dist, min(210.0, 155.0 + (v_kph - 60.0) * 2.0))
    dist_valid = 0.0 <= dist < min(dyn_max_dist, STOP_LINE_DISTANCE_SATURATION_M)
    valid_tl_red_ctx = (
      ctype == CTYPE_TRAFFIC_LIGHT and v_light == 1 and dist_valid and
      sm_state in (*SM_ACTIVE_STATES, SM_CONTINUING)
    )
    red_now = valid_tl_red_ctx and light == LIGHT_RED
    # Yellow keeps the stop-biased constant-decel test: passing a ~3 s yellow from beyond this distance would cross on
    # red (test_continuing_yellow_arms_fast_and_escalates_urgent_braking, real seg 16: 47 m at 50 km/h must stop).
    yellow_stop_dist = (v_ego ** 2) / (2.0 * A_YELLOW_MAX_COMFORT) + STOP_BUFFER_M
    # P0-3/P0-4: a flashing green still leaves the rest of the flash plus the yellow, so carrying on is legal; stop only
    # when the stop fits after the actuator delay and the jerk-limited ramp from the measured accel.
    a_ego_now = float(getattr(cs, 'aEgo', 0.0))
    flash_stop_dist = required_stop_distance(v_ego, a_ego_now, ACTUATOR_DELAY_S, A_FLASH_MAX_COMFORT,
                                             self.brake_profile["j_urgent"]) + STOP_BUFFER_M
    yellow_now = valid_tl_red_ctx and light == LIGHT_YELLOW and (self.red_active or dist >= yellow_stop_dist)
    # A flashing green (China: green about to end) is never a go. Stop for it like a yellow when that is comfortable,
    # otherwise carry on through; a car already held keeps its hold.
    flashing = now < self.flash_until and light in (LIGHT_GREEN, LIGHT_OFF, LIGHT_NONE)
    # The dark half of this car's flash is NONE with vL=0 but still names the control point and its distance; the
    # confirming edge is always a dark frame, so accept it there.
    flash_ctx = (flashing and ctype == CTYPE_TRAFFIC_LIGHT and dist_valid and sm_state in (*SM_ACTIVE_STATES, SM_CONTINUING)
                 and (v_light == 1 or light in (LIGHT_NONE, LIGHT_OFF)))
    yellow_now = yellow_now or (flash_ctx and (self.red_active or dist >= flash_stop_dist))
    green_now = (ctype == CTYPE_TRAFFIC_LIGHT and light == LIGHT_GREEN and v_light == 1 and dist_valid
                 and not flashing)
    # A RED soon after a GREEN of the same intersection with no YELLOW between cannot be the same signal head: 0x25D has
    # no lane/arrow identity and briefly reports another head (e.g. the turn arrow beside our straight green).
    # 000000d3 (2026-12-14): GREEN at 12 m, the car ahead and we pulled away, then 4 RED frames at 10-8 m 2.3 s later
    # braked the follow launch to -1.18 m/s^2 while the model kept +1.5. Discount it only while already moving, with no
    # stop in progress and the driving model itself not stopping; a real change shows YELLOW first (291.6 s of that
    # drive). At a standstill the red still counts, so the signal history can cancel a doubtful green launch.
    self.red_reversal_ignored = False
    if source_ts != self.green_seen_frame_ts:
      self.green_seen_frame_ts = source_ts
      if light == LIGHT_YELLOW or not dist_valid:
        self.green_seen_ts = None
      elif ctype == CTYPE_TRAFFIC_LIGHT and light == LIGHT_GREEN:
        self.green_seen_ts, self.green_seen_dist = source_ts, dist
    if (red_now and self.green_seen_ts is not None and 0.0 <= source_ts - self.green_seen_ts <= GREEN_REVERSAL_IGNORE_S
        and dist <= self.green_seen_dist + SAME_INTERSECTION_SLACK_M
        and v_ego > 1.0 and not (self.red_active or self.red_latched or self.braking) and self._model_going(sm)):
      red_now = False
      self.red_reversal_ignored = True
    held = self.red_latched or self.braking
    if green_now or red_now:
      previous_conflict = self.history.conflict_until
      self.signal_ambiguous = bool(self.history.observe(source_ts, light, dist))
      if self.history.conflict_until > previous_conflict:
        self.green_since = self.green_last = None
      if source_ts < self.history.ts:
        green_now = False
    else:
      self.signal_ambiguous = can_now < self.history.conflict_until
    if not green_now or (self.green_last is not None and source_ts < self.green_last):
      # CONTINUING with no colour cannot authorise a launch or release a stopped car.
      self.green_since = self.green_last = None
      if not (self.launch_by_model and self.launch_active and not red_now and not yellow_now):
        self.launch_active = False
        self.launch_accel = 0.0
    else:
      self.red_confirm_s = 0.0
      moving = v_ego >= GREEN_MOVING_MIN_V
      confirm_time = CONFIRM_GREEN_MOVING_S if moving else CONFIRM_GREEN_S
      if self.signal_ambiguous:
        self.launch_active = False
        # Tesla's own state already says continue: the flag (a red's stop line jittering >= 4 m) must not hold a
        # moving car on the brake through a short green (000000d8 369 s: 0.75 s green, braked 1.9 s more).
        continuing = moving and sm_state == SM_CONTINUING and v_light == 1
        confirm_time = GREEN_CONTINUING_AMBIGUOUS_S if continuing else 0.8
      if self.green_last is None or source_ts - self.green_last > SHM_STALE_S:
        self.green_since = source_ts
        self.launch_active = False
      self.green_last = source_ts
      if source_ts - self.green_since >= confirm_time - 1e-6:
        rolling = LAUNCH_TRIGGER_MAX_V <= v_ego < LAUNCH_END_V
        # P1-2: a stop held for this session may still launch on the same green once the car ahead moves off.
        pending = self.launch_pending == self.session_id > 0
        if ((held or pending) and not self.signal_ambiguous and dist < LAUNCH_GREEN_MAX_DIST_M
            and v_ego < LAUNCH_END_V):
          self.launch_vetoed = not rolling and self._launch_blocked_by_lead(sm, v_ego)
          if self.launch_vetoed:
            self.launch_pending = self.session_id
          elif not self.launch_active:
            self._start_launch(now, rolling=rolling)
            self.launch_session, self.launch_pending = self.session_id, 0
        self._clear_stop(keep_green=True)
        return ACCEL_MAX, False
      self.green_pending = True
      # A single colour change cannot cancel an existing stop.
      if self.red_active or self.red_latched:
        self._set_dist(max(0., self._dist_now(v_ego, can_now) - v_ego * self.dt), can_now)

    # Stopped at the line of a held red whose light is out of view: below ~18 m 0x25D reports the stop line (STOP) with no
    # colour, so the GREEN never arrives. 000000d6 (2026-12-15): held at 4 m for 19 s; the driving model saw the green
    # 3.9 s before the driver gave up and pressed the pedal. Release on the model's own sustained go, never with a RED
    # in view or recently, never with the model asking to stop, never into a stopped car close ahead.
    blind = (self.red_latched and abs(v_ego) < .1 and light == LIGHT_NONE and not flashing
             and not self.signal_ambiguous
             and self._blind_clear(sm, now, v_ego))
    far = ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and dist > LATCH_DIST_M + 25.
    vanished = ctype == 0 and dist in (254., 255.)
    if not (blind and (far or vanished)):
      self.lost_target = None
    if (blind and ctype == CTYPE_STOP and dist_valid and dist <= LATCH_DIST_M + 5.
        and can_now-self.last_red_ts >= MODEL_GO_RED_QUIET_S):
      self.model_go_s += self.dt
      if self.model_go_s >= MODEL_GO_S - 1e-6:
        self.model_go_s = 0.0
        self._start_launch(now, by_model=True)
        self.launch_session, self.launch_pending = self.session_id, 0
        self._clear_stop()
        return ACCEL_MAX, False
    else:
      self.model_go_s = 0.0

    # 4. Red / stoppable yellow confirmation + near-line blindspot latch
    # A continuing intersection can report a crossing light at the line. Discard only that
    # observation. A corrected distance or a stopping state must be evaluated immediately.
    if (red_now and not held and not self.red_active and sm_state == SM_CONTINUING
        and v_ego > 2.0 and dist <= 1.0):
      self.red_confirm_s = 0.0
      return ACCEL_MAX, False
    # A red first reported at the line while moving is a light the car is already at or past (a far-side or crossing
    # head): 000000d8 209 s, a red at 0-1 m after crossing on green at 30 kph braked to -2.1. Never start a stop on it.
    # A late red further out (d1_late_red_stop) is still stopped for.
    if red_now and not held and not self.red_active and v_ego > 3.0 and dist_valid and dist <= RED_AT_LINE_M:
      self.red_confirm_s = 0.0
      return ACCEL_MAX, False
    if red_now or yellow_now:
      self.red_confirm_s += self.dt
      self.lost_s = 0.0
      self.dark_s = 0.0
      if self.red_active and dist > self.last_dist + SAME_INTERSECTION_SLACK_M and self.jump_s < DIST_JUMP_ACCEPT_S:
        # Implausible jump away from an armed stop line: dead-reckon instead of easing off the brake
        self.jump_s += self.dt
        self._set_dist(max(self._dist_now(v_ego, can_now) - v_ego * self.dt, 0.0), can_now)
      else:
        self.jump_s = 0.0
        self._set_dist(dist, source_ts)
      confirm_needed = CONFIRM_YELLOW_S if yellow_now else CONFIRM_RED_S
      if self.red_confirm_s >= confirm_needed:
        self._arm()
      if self.red_active and dist <= LATCH_DIST_M:
        self.red_latched = True
    elif green_now and (self.red_active or self.red_latched):
      pass  # Keep the projected line while green is unconfirmed.
    elif self.red_latched:
      # Head-car overhead blindspot: 0x25D often switches from TL/RED to STOP/NONE below ~12m while dist keeps counting down
      if ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and dist <= LATCH_DIST_M + 5.0:
        self.lost_s = 0.0
        self._set_dist(dist, source_ts)
      elif ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and dist > LATCH_DIST_M + 25.0 and v_ego > 2.0:
        # Clearly moved on to a distant next intersection while moving
        self._clear_stop()
        return ACCEL_MAX, False
      elif ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and not far:
        # A 25..45 m target is neither lost nor a confirmed change of intersection.
        self.lost_s = 0.0
      elif v_ego > 3.0:
        # Moving briskly with no intersection ahead -> release stale latch
        self.lost_s += self.dt
        if self.lost_s >= FAR_DROP_RELEASE_S:
          self._clear_stop()
          return ACCEL_MAX, False
      else:
        # A distant colourless target or explicit loss must persist on independent CAN frames.
        # Clearing this constraint never starts a launch assist.
        self.lost_s = 0.0
        if (blind and (far or vanished) and self._lost_confirmed(source_ts, ctype, dist)
            and can_now-self.last_red_ts >= MODEL_GO_RED_QUIET_S):
          self._clear_stop()
          return ACCEL_MAX, False
    elif self.red_active:
      self.red_confirm_s = 0.0
      same_intersection = (ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and
                           dist <= self.last_dist + SAME_INTERSECTION_SLACK_M)
      if same_intersection and self.dark_s < DARK_HOLD_S:
        # Colour dropped to NONE but the stop line is still tracked: keep the stop instead of releasing and
        # re-braking harder when red returns (2026-12-14: NONE at 35/24 m, red back at 16 m -> -2.6).
        self.dark_s += self.dt
        self._set_dist(dist, source_ts)
        if dist <= LATCH_DIST_M:
          self.red_latched = True
      else:
        # Far unlatched red signal disappeared -> release after debounce
        self.lost_s += self.dt
        if self.lost_s >= FAR_DROP_RELEASE_S:
          self._clear_stop()
          return ACCEL_MAX, False
    else:
      self.red_confirm_s = 0.0
      return ACCEL_MAX, False

    if not (self.red_active or self.red_latched):
      return ACCEL_MAX, False

    # 5. Smooth stopping acceleration profile targeting STOP_BUFFER_M before stop line
    a_ego = float(getattr(cs, 'aEgo', 0.0))
    d_line = self._dist_now(v_ego, can_now)
    d_eff = max(d_line - STOP_BUFFER_M, 0.0)

    # Standstill / final hold at stop line
    if v_ego < 1.0 and d_eff <= 2.5:
      self.braking = True
      self.coasting = False
      self.last_accel = A_TLSSC_HOLD
      return A_TLSSC_HOLD, True

    # P1-1: a queue ahead that stops before our line owns the motion; MPC follows it. TLSSC stays armed (red_active)
    # and takes over again from the current accel once the line is within our stop distance or the lead goes away.
    was_owned = self.queue_owned
    self.queue_owned = self._queue_owns_stop(sm, v_ego, a_ego, d_line)
    if was_owned and not self.queue_owned:
      # The car ahead left (turned off, changed lane) with the red still ahead: never speed up toward it again.
      self.queue_handover = True
    if self.queue_owned:
      self.braking = False
      self.coasting = False
      return ACCEL_MAX, False

    # Stopped far before the stop line behind a traffic queue (>14m), or 6.5..14m behind a lead that is pulling away:
    # release TLSSC braking hold so ordinary MPC following can creep up; TLSSC stays armed and re-engages smoothly
    # once speed/distance reaches the braking curve or nears the stop line.
    _lead_pulling_away = (
      self.last_dist > QUEUE_FOLLOW_CREEP_MIN_DIST_M and
      (lead := self._lead(sm)) is not None and
      lead.vLead > LAUNCH_VETO_MOVING_V and lead.dRel > 3.5
    )
    if self.braking and v_ego < 0.5 and (self.last_dist > QUEUE_CREEP_RELEASE_DIST_M or _lead_pulling_away):
      self.braking = False
      return ACCEL_MAX, False

    # P0-3: the command acts after the actuator delay, so plan the stop over the distance left after it.
    a_req = -(v_ego ** 2) / (2.0 * max(d_eff, 0.5))
    if v_ego < FINAL_SOFT_V and a_req < FINAL_SOFT_A:
      # Crawling inside the 2.5 m buffer: finish just before the line rather than a -2.8 last-second jerk.
      a_req = max(a_req, -(v_ego ** 2) / (2.0 * max(d_line - FINAL_LINE_BUFFER_M, 0.3)))

    if not self.braking:
      # P0-3: start when a jerk-limited onset brake from the measured accel, after the actuator delay, needs the
      # remaining distance (a car still accelerating starts earlier), or by the old constant-decel test.
      d_onset = required_stop_distance(v_ego, a_ego, ACTUATOR_DELAY_S, -self.brake_profile["a_onset"],
                                       self.brake_profile["j_comfort"])
      onset_due = (a_req <= self.brake_profile["a_onset"] or d_onset >= d_eff
                   or (self.last_dist <= QUEUE_CREEP_REARM_DIST_M and not _lead_pulling_away))
      if not onset_due:
        if v_ego > 1.0 and (self.queue_handover or d_eff - d_onset < v_ego * PRE_ARM_COAST_S):
          # P0-2: confirmed stop within 2 s of braking onset (or handed back by a queue): lift the throttle first
          # (ease to 0, never brake here).
          start = self.coast_accel if self.coasting else max(a_prev, 0.0)
          self.coast_accel = max(0.0, min(start, ACCEL_MAX) - COAST_RELEASE_J * self.dt)
          self.coasting = True
          return self.coast_accel, False
        self.coasting = False
        return ACCEL_MAX, False
      self.braking = True
      self.coasting = False
      self.queue_handover = False
      self.last_accel = min(a_prev, 0.0) if not reset_state else min(cs.aEgo, 0.0)

    urgent_escalate = a_req < self.brake_profile["a_min"]
    a_floor = min(self.brake_profile["a_min"], A_TLSSC_URGENT_MIN) if urgent_escalate else self.brake_profile["a_min"]
    a_raw = float(np.clip(a_req * 1.05, a_floor, A_TLSSC_FINISH_MAX))
    if urgent_escalate:
      j_down = max(self.brake_profile["j_urgent"], J_TLSSC_URGENT_FALLBACK)
    else:
      j_down = self.brake_profile["j_urgent"] if a_req < -2.0 else self.brake_profile["j_comfort"]
    a_cmd = float(np.clip(a_raw, self.last_accel - j_down * self.dt, self.last_accel + J_TLSSC_RELEASE * self.dt))
    self.last_accel = a_cmd
    should_stop = (v_ego < 1.0 and d_eff <= 3.0)
    return a_cmd, should_stop
