import json
import math
import os
import time
from typing import NamedTuple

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
LAUNCH_FLICKER_S = 0.5        # a running start outlasts the model's stop flag this long, if its path keeps driving off
MODEL_WAIT_S = 1.0            # fixed deadline from confirmed green, never renewed by cached frames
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
FAST_RED_MIN_V = 7.0           # m/s, exclude queue launches and creeping
BRAKE_LAG_S = 0.25             # extra response time used by the offline actuator model
ACTUATOR_DELAY_S = 0.15         # brake request -> wheel decel: the planned stop starts after it (P0-3)
DIST_DEAD_RECKON_MAX_S = 0.6    # 0x25D arrives at 2-4 Hz: subtract our travel since the frame, up to this age (P0-3)
PRE_ARM_COAST_S = 2.0           # confirmed red within this travel time of braking onset: lift throttle first (P0-2)
COAST_RELEASE_J = 1.0           # m/s^3 from the current positive accel down to the 0 m/s^2 coast
QUEUE_GUARD_MIN_M = 5.0         # a queue owns the stop only while our stop target is beyond max(this, stop distance) (P1-1)
QUEUE_LEAD_CONFIRM_S = 0.5      # lead present this long before it may own the stop
QUEUE_LEAD_BRAKE = 2.0          # m/s^2 assumed for the lead's own stop when predicting where it ends
# Adapted from dev-sp-chcan's near-lead clear gate. Count radar source time,
# not planner ticks. The normal MPC and tracked-lead launch remain independent.
NEAR_LEAD_CLEAR_NS = 400_000_000
NEAR_LEAD_MAX_GAP_NS = 150_000_000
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
GREEN_REVERSAL_IGNORE_S = 6.0   # diagnostic window for the first conflicting frame only
A_FLASH_MAX_COMFORT = 2.0       # a flashing green is still green: stop for it only if this decel (with ramp) is enough


def read_tlssc_enabled(param_path: str = TLSSC_PARAM_PATH) -> bool:
  try:
    with open(param_path, "r", encoding="utf-8") as f:
      return f.read().strip().lower() in ("1", "true", "on", "yes")
  except OSError:
    return False


class GreenWait(NamedTuple):
  start: float
  stamp: int
  session: int
  first_green: float
  timeout: float
  positive: bool = False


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
    self.approach_id = 0
    self.session_id = 0           # P0-5: +1 per armed stop (red/stoppable yellow/flashing green); never reset
    self.launch_session = 0       # session whose green started the launch assist
    self.flash = FlashDetector()
    self.p4_lead = P4LeadReader()
    self.p4_enabled = True
    self.reset()

  def reset(self) -> None:
    self.history = SignalHistory()
    self.signal_ambiguous = False
    self.green_pending = False
    self.stop_samples = None
    self.green_since = None
    self.green_last = None
    self.lost_s = 0.0
    self.moving_loss = None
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
    self.jump_samples = None
    self.hold_on_loss = False
    self.dist_ts = 0.0
    self.motion_ts = self.line_station = self.last_approach = None
    self.ego_m = self.last_speed = 0.0
    self.queue_lead_s = 0.0
    self.queue_owned = False
    self.queue_handover = False
    self.coasting = False
    self.coast_accel = 0.0
    self.flash_until = -10.0
    self.last_frame_ts = 0.0
    self.near_lead_blocked = False
    self.clear_start_ns = self.clear_last_ns = 0
    self.launch_vetoed = False
    self.launch_pending = 0       # session whose green launch waits for the car ahead
    self.green_seen_ts = None     # last GREEN frame of this intersection since its last YELLOW (CAN time)
    self.green_seen_dist = 0.0
    self.reversal_ts = None
    self.model_go_s = 0.0
    self.lost_target = None
    self.last_red_ts = -10.0
    self.launch_by_model = False
    self.red_reversal_ignored = False
    self.flash.reset()
    self._reset_launch()

  def _reset_launch(self) -> None:
    self.launch_resumed = False
    self.launch_flicker = None  # since when the model's stop flag shows during a running start
    self.launch_wait: GreenWait | None = None
    self.launch_until = -10.0
    self.launch_accel = 0.0
    self.launch_active = False
    self.launch_announced = False
    self.launch_rolling = False
    self.tl_red_visible = False
    self.engaged = False
    self.now = 0.0

  def _start_launch(self, now: float, *, rolling: bool = False, by_model: bool = False) -> None:
    self.launch_wait = None
    self.launch_resumed = False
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
        "approach_id": self.approach_id,
      }
      tmp = f"{self.ui_shm_path}.tmp"
      with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, separators=(",", ":"))
      os.replace(tmp, self.ui_shm_path)
    except OSError:
      pass

  def launch_assist(self, v_ego: float, a_e2e: float, *, allowed: bool = False, allow_rolling: bool = False,
                    model_stop: bool = False, model_ns: int = 0, model_a: float = 0., model_goes: bool = False) -> tuple[bool, float]:
    """Called by the planner after update(): (active, launch accel floor for the e2e candidate)."""
    if not self.launch_active:
      return False, 0.0
    # The caller checks all non-model gates on every tick. Never defer
    # a hard veto, a moving/implicit launch or an assist already in progress.
    # The stop flag can flip from frame to frame while the model's own path drives off (drive 114: one flip ended the
    # start after 50 ms, the car nudged, stopped and went again). A running start from rest outlasts a short flip.
    if not model_stop:
      self.launch_flicker = None
    elif self.launch_flicker is None:
      self.launch_flicker = self.now
    flicker = (model_stop and model_goes and self.launch_announced and not self.launch_rolling and not self.launch_by_model
               and self.launch_wait is None and v_ego < .3 and 0 <= self.now - self.launch_flicker < LAUNCH_FLICKER_S)
    if (model_stop and not flicker) or self.launch_wait is not None:
      eligible = (allowed and not self.launch_announced and not self.launch_rolling and not self.launch_by_model
                  and self.engaged and 0 <= v_ego < .3 and self.launch_session == self.session_id > 0
                  and self.green_last is not None and self.green_last == self.last_frame_ts and self.dist_age <= .55
                  and not (self.near_lead_blocked or self.tl_red_visible or self.highway_suppressed
                           or self.signal_ambiguous or self.green_pending or self.red_active or self.red_latched)
                  and self.now < self.launch_until and not self.p4_blocks_launch(v_ego)
                  and math.isfinite(a_e2e) and math.isfinite(model_a) and min(a_e2e, model_a) > LAUNCH_E2E_ABORT
                  and model_ns > 0)
      if eligible and self.launch_wait is None:
        self.launch_wait = GreenWait(self.now, model_ns, self.session_id, self.green_last,
                                     self.launch_profile.get("model_wait_s", MODEL_WAIT_S))
      wait = self.launch_wait
      ready = False
      if eligible and wait is not None:
        elapsed = self.now - wait.start
        extended = elapsed >= MODEL_WAIT_S
        eligible = (0 <= elapsed < wait.timeout and wait.session == self.session_id and model_ns >= wait.stamp
                    and (not extended or self.green_last > wait.first_green))
        # After the normal deadline require two consecutive fresh, positive model outputs.
        positive = not model_stop and min(a_e2e, model_a) > 0.
        fresh = model_ns > wait.stamp
        ready = positive and fresh and (not extended or (wait.positive and model_ns - wait.stamp <= 100_000_000))
        if eligible and not ready:
          self.launch_wait = wait._replace(stamp=model_ns, positive=positive and (fresh or wait.positive))
          self.launch_accel = 0.
          self._publish_ui_state(self.now, False)
          return False, 0.
      self.launch_wait = None
      allowed = eligible and ready
      if allowed:
        self.launch_resumed = True
        self.launch_accel = self.launch_profile["a_start"]
    if (not allowed or self.near_lead_blocked or self.p4_blocks_launch(v_ego) or not self.engaged or self.now >= self.launch_until or v_ego >= LAUNCH_END_V or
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
    if flicker:
      return True, self.launch_accel  # no further build-up until the flag clears
    # Only a deferred launch starts from the stationary floor. Preserve
    # the normal release curve on uninterrupted greens.
    if self.launch_resumed and v_ego < .3:
      self.launch_accel = self.launch_profile["a_start"]
    else:
      self.launch_accel = min(self.launch_profile["a_max"], self.launch_accel + self.launch_profile["jerk"] * self.dt)
    return True, self.launch_accel

  def _clear_stop(self, *, keep_green=False) -> None:
    self.hold_on_loss = False
    self.lost_target = None
    self.queue_lead_s = 0.0
    self.stop_samples = None
    if not keep_green:
      self.green_since = self.green_last = None
    self.lost_s = 0.0
    self.moving_loss = None
    self.red_active = False
    self.red_latched = False
    self.braking = False
    self.last_accel = 0.0
    self.dark_s = 0.0
    self.jump_samples = None
    self.queue_owned = False
    self.queue_handover = False
    self.coasting = False

  def _advance(self, now, v):
    # Integrate once per planner update, including ticks without a new 0x25D.
    if self.motion_ts is not None:
      dt = now - self.motion_ts
      if 0. < dt <= SHM_STALE_S:
        self.ego_m += .5 * (self.last_speed + v) * dt
      elif dt < 0. or dt > SHM_STALE_S:
        self.line_station = self.last_approach = None
    self.motion_ts, self.last_speed = now, v

  def _arm(self) -> None:
    if not self.red_active:
      self.session_id += 1
      # Preserve geometry identity across brief colour flips. Never reuse a
      # launch token: a rearmed red must still require a new confirmed green.
      if (self.last_approach is None or self.line_station is None
          or not 0 <= self.motion_ts - self.last_approach[0] <= 3.
          or self.ego_m > self.last_approach[1] + 1.
          or abs(self.line_station - self.last_approach[1]) > SAME_INTERSECTION_SLACK_M):
        self.approach_id += 1
    self.red_active = True

  def _dist_now(self, v_ego: float, can_now: float) -> float:
    """Stop-line distance moved to now by our travel since the frame it came from (bounded age)."""
    if self.line_station is not None and self.motion_ts == can_now:
      return max(0., self.line_station - self.ego_m)
    age = min(max(can_now - self.dist_ts, 0.0), DIST_DEAD_RECKON_MAX_S) if self.dist_ts > 0.0 else 0.0
    return max(self.last_dist - v_ego * age, 0.0)

  def _set_dist(self, dist: float, ts: float) -> None:
    self.last_dist, self.dist_ts = dist, ts
    age = max(0., self.motion_ts - ts) if self.motion_ts is not None else 0.
    self.line_station = self.ego_m + max(0., dist - self.last_speed * age)

  def _observe_line(self, dist, ts, *, dark=False):
    # Never let a cached frame move the station. A colourless line may
    # refine the estimate but cannot replace it or move it farther away.
    if self.red_active and self.line_station is not None:
      if ts <= self.dist_ts:
        return
      predicted = max(0., self.line_station - self.ego_m + self.last_speed * max(0., self.motion_ts - ts))
      if dark:
        if abs(dist - predicted) > SAME_INTERSECTION_SLACK_M:
          return
        # Do not let repeated colourless readings ratchet a closer line.
        floor = self.last_approach[1] - self.ego_m - 1. if self.last_approach else predicted
        dist = min(predicted, max(floor, dist))
      elif dist > predicted + 1.:
        # Bound positive innovations only. A nearer confirmed red must
        # never be delayed by smoothing.
        dist = min(dist, predicted + 1. + .5 * self.last_speed * (ts - self.dist_ts))
    self._set_dist(dist, ts)

  def _fresh(self, sm, key, age=.15):
    try:
      ts = sm.logMonoTime[key] * 1e-9
      return sm.all_checks([key]) and 0 < ts <= self.now <= ts + age
    except (KeyError, AttributeError, TypeError):
      return False

  def _update_near_lead(self, sm):
    """A vanished target must stay clear before we can boost into an empty lane."""
    if not self._fresh(sm, "radarState"):
      self.clear_start_ns = self.clear_last_ns = 0
      return
    radar = sm["radarState"]
    err = radar.radarErrors
    if err.canError or err.radarFault or err.wrongConfig or err.radarUnavailableTemporary:
      self.clear_start_ns = self.clear_last_ns = 0
      return
    for target in (radar.leadOne, getattr(radar, "leadTwo", None)):
      if target is None or not target.present:
        continue
      distance = getattr(target, "dRel", math.nan)
      if not math.isfinite(distance) or distance <= LAUNCH_VETO_DX_M:
        self.near_lead_blocked = True
        self.clear_start_ns = self.clear_last_ns = 0
        return
    if not self.near_lead_blocked:
      return
    ts = sm.logMonoTime["radarState"]
    if ts == self.clear_last_ns:
      return
    if not self.clear_start_ns or ts < self.clear_last_ns or ts - self.clear_last_ns > NEAR_LEAD_MAX_GAP_NS:
      self.clear_start_ns = ts
    self.clear_last_ns = ts
    if ts - self.clear_start_ns >= NEAR_LEAD_CLEAR_NS:
      self.near_lead_blocked = False

  def _lead(self, sm):
    if not self._fresh(sm, "radarState"):
      return None
    radar = sm["radarState"]
    err = radar.radarErrors
    if err.canError or err.radarFault or err.wrongConfig or err.radarUnavailableTemporary:
      return None
    lead = radar.leadOne
    if lead.present and math.isfinite(lead.dRel) and lead.dRel > 0 and math.isfinite(lead.vLead):
      return lead
    return None

  def _project_jump(self, dist, ts, now, speed):
    # Advance the prediction once to receipt time. Only independent,
    # mutually consistent source samples can replace the original line.
    prev = self.jump_samples
    if (prev is None or ts < prev[1] or ts-prev[1] > SHM_STALE_S
        or abs(dist - prev[2] + speed * (ts-prev[1])) > SAME_INTERSECTION_SLACK_M):
      self.jump_samples = (ts, ts, dist)
    elif ts > prev[1]:
      self.jump_samples = (prev[0], ts, dist)
      if ts-prev[0] >= DIST_JUMP_ACCEPT_S and not self.hold_on_loss:
        self.jump_samples = None
        self._set_dist(dist, ts)
        return
    self._set_dist(self._dist_now(speed, now), now)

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

  def _model_going(self, sm) -> bool:
    if not self._fresh(sm, "modelV2"):
      return False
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
    lead = self._lead(sm)
    return ((lead is not None and lead.dRel < LAUNCH_VETO_DX_M and lead.vLead < LAUNCH_VETO_MOVING_V)
            or self.p4_blocks_launch(v_ego))

  def p4_blocks_launch(self, v_ego: float) -> bool:
    if not self.p4_enabled:
      return False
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
      self.launch_wait = None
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
    self._advance(can_now, max(0., v_ego))
    if v_ego < LAUNCH_END_V or self.near_lead_blocked:
      self._update_near_lead(sm)

    data = tlssc_data if tlssc_data is not None else read_tlssc_shm(self.shm_path)
    source_ts = float(data.get("ts", 0.0)) if data else 0.0
    data_ok = source_ts > 0.0 and source_ts >= self.last_frame_ts and -CAN_FUTURE_TOLERANCE_S <= can_now - source_ts <= SHM_STALE_S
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
      self.launch_pending = 0
      self.green_seen_ts = None
      # A pedal override is not independent evidence of a green light.
      self.launch_active = False
      self.launch_accel = 0.0
      self._clear_stop()
      self.gas_override_until = now + GAS_OVERRIDE_COOLDOWN_S
      return ACCEL_MAX, False

    if not data_ok:
      self.highway_confirm_s = 0.0
      self.green_since = self.green_last = self.green_seen_ts = None
      self.stop_samples = self.jump_samples = self.lost_target = self.moving_loss = None
      self.model_go_s = 0.0
      self.launch_pending = 0
      self.launch_active = False
      self.launch_accel = 0.0
      if (not data and self.red_active and self.braking and self.line_station is not None
          and 0. < can_now - self.last_frame_ts <= FAR_DROP_RELEASE_S and not self.hold_on_loss):
        # A temporarily unreadable snapshot is not a green. Do not add
        # another grace period after the source has already expired.
        if v_ego < 1. and self._dist_now(v_ego, can_now) <= STOP_BUFFER_M + 2.5:
          self.hold_on_loss = True
        else:
          return min(0., self.last_accel), False
      if self.hold_on_loss and abs(v_ego) < 1.0:
        self.braking = True
        return A_TLSSC_HOLD, True
      self._clear_stop()
      return ACCEL_MAX, False

    # 1. Highway / closed-access suppression (0x238 + speed limit + speed)
    if "map_ts" in data:
      map_ts = float(data.get("map_ts", 0.0))
      map_ok = map_ts > 0.0 and -CAN_FUTURE_TOLERANCE_S <= can_now - map_ts <= MAP_DATA_STALE_S
    else:
      map_ok = False
    ctrl_access = int(data.get("ctrl_access", 0)) if map_ok else 0
    road_class = int(data.get("road_class", 0)) if map_ok else 0
    # The fused limit has its own DAS_status age check, independent of 0x238.
    fused_lim_kph = float(data.get("fused_lim_kph", 0.0))
    if not 0 < fused_lim_kph <= 150:
      fused_lim_kph = 0.0

    map_lim_kph = 0.0
    try:
      lmd = sm['liveMapDataSP']
    except KeyError:
      lmd = None
    if lmd is not None and self._fresh(sm, 'liveMapDataSP', MAP_DATA_STALE_S) and getattr(lmd, 'speedLimitValid', False):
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
    # Map classification must not release a stop already in progress.
    is_highway = is_highway and not (self.red_latched or self.braking)
    self.highway_suppressed = is_highway
    if is_highway:
      self.launch_active = False
      self.launch_pending = 0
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
    # A confirmed green may explain a single conflicting head. Never
    # discard a sequence of independent reds or rely on stale model output.
    self.red_reversal_ignored = False
    if light == LIGHT_YELLOW or not dist_valid or flashing:
      self.green_seen_ts = None
    if not red_now:
      self.reversal_ts = None
    elif (self.green_seen_ts is not None and 0 <= source_ts-self.green_seen_ts <= GREEN_REVERSAL_IGNORE_S
          and abs(dist-self.green_seen_dist) <= SAME_INTERSECTION_SLACK_M and v_ego > 1.0
          and not (self.red_active or self.red_latched or self.braking) and self._model_going(sm)):
      if self.reversal_ts is None:
        self.reversal_ts = source_ts
      self.red_reversal_ignored = source_ts == self.reversal_ts
    if red_now and not self.red_reversal_ignored:
      self.green_seen_ts = None
    held = self.red_latched or self.braking
    if green_now or (red_now and not self.red_reversal_ignored):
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
      self.launch_pending = 0
      if not (self.launch_by_model and self.launch_active and not red_now and not yellow_now):
        self.launch_active = False
        self.launch_accel = 0.0
    else:
      self.stop_samples = None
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
        if not self.signal_ambiguous:
          self.green_seen_ts, self.green_seen_dist = source_ts, dist
        rolling = LAUNCH_TRIGGER_MAX_V <= v_ego < LAUNCH_END_V
        # P1-2: a stop held for this session may still launch on the same green once the car ahead moves off.
        pending = self.launch_pending == self.session_id > 0
        if ((held or pending) and not self.signal_ambiguous and dist < LAUNCH_GREEN_MAX_DIST_M
            and v_ego < LAUNCH_END_V):
          self.launch_vetoed = self.near_lead_blocked or (not rolling and self._launch_blocked_by_lead(sm, v_ego))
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
        self._set_dist(self._dist_now(v_ego, can_now), can_now)

    # Stopped at the line of a held red whose light is out of view: below ~18 m 0x25D reports the stop line (STOP) with no
    # colour, so the GREEN never arrives. 000000d6 (2026-12-15): held at 4 m for 19 s; the driving model saw the green
    # 3.9 s before the driver gave up and pressed the pedal. Release on the model's own sustained go, never with a RED
    # in view or recently, never with the model asking to stop, never into a stopped car close ahead.
    blind = (self.red_latched and not self.near_lead_blocked and abs(v_ego) < .1 and light == LIGHT_NONE and not flashing
             and not self.signal_ambiguous
             and self._blind_clear(sm, now, v_ego))
    far = ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and dist > LATCH_DIST_M + 25.
    vanished = ctype == 0 and dist in (254., 255.)
    untracked = not dist_valid or ctype not in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT)
    moving_loss = (far and v_ego > 2.0) or (untracked and v_ego > 3.0)
    if not (self.red_latched and not (green_now or red_now or yellow_now) and moving_loss):
      self.moving_loss = None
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
      self.stop_samples = None
      return ACCEL_MAX, False
    # A red first reported at the line while moving is a light the car is already at or past (a far-side or crossing
    # head): 000000d8 209 s, a red at 0-1 m after crossing on green at 30 kph braked to -2.1. Never start a stop on it.
    # Evaluate a late red further out even if the stopping distance is insufficient.
    if red_now and not held and not self.red_active and v_ego > 3.0 and dist_valid and dist <= RED_AT_LINE_M:
      self.stop_samples = None
      return ACCEL_MAX, False
    if not (red_now or yellow_now):
      self.stop_samples = self.jump_samples = None
    if red_now or yellow_now:
      kind = LIGHT_RED if red_now else LIGHT_YELLOW
      # If waiting through the normal debounce would consume the braking reserve,
      # use two spatially consistent, independent red frames. Never shortcut at
      # the line (cross traffic), for a cached frame or a distant target jump.
      prev = self.stop_samples
      response_s = ACTUATOR_DELAY_S + BRAKE_LAG_S + CONFIRM_RED_S
      if (red_now and not self.red_active and v_ego >= FAST_RED_MIN_V and prev and prev[0] == kind
          and 0.0 < source_ts - prev[2] <= CONFIRM_RED_S and prev[2] != self.reversal_ts
          and self.dist_age <= CONFIRM_RED_S and min(dist, self.last_dist) > STOP_BUFFER_M + v_ego * response_s
          and abs(dist - self.last_dist + v_ego * (source_ts - prev[2])) <= 2.0):
        # CONTINUING can be an unrelated signal head. Only shorten its
        # debounce when even the urgent profile is running out of room.
        brake = -self.brake_profile["a_min"]
        jerk = self.brake_profile["j_urgent"]
        if sm_state == SM_CONTINUING:
          brake = max(brake, -A_TLSSC_URGENT_MIN)
          jerk = max(jerk, J_TLSSC_URGENT_FALLBACK)
        need = required_stop_distance(v_ego, a_ego_now, response_s, brake, jerk)
        if dist - v_ego * self.dist_age <= need + STOP_BUFFER_M:
          self._arm()
      if prev is None or prev[0] != kind or source_ts - prev[2] > SHM_STALE_S:
        self.stop_samples = (kind, source_ts, source_ts)
      elif source_ts > prev[2]:
        self.stop_samples = (kind, prev[1], source_ts)
      self.lost_s = self.dark_s = 0.0
      if self.red_active and dist > self.last_dist + SAME_INTERSECTION_SLACK_M:
        self._project_jump(dist, source_ts, can_now, v_ego)
      else:
        self.jump_samples = None
        self._observe_line(dist, source_ts)
      confirm_needed = CONFIRM_YELLOW_S if yellow_now else CONFIRM_RED_S
      # First observation contributes one cycle, as before. Require a
      # distinct second frame even if the control loop has stalled.
      if source_ts > self.stop_samples[1] and source_ts - self.stop_samples[1] + self.dt >= confirm_needed - 1e-6:
        self._arm()
      if self.red_active and dist <= LATCH_DIST_M:
        self.red_latched = True
    elif green_now and (self.red_active or self.red_latched):
      pass  # Keep the projected line while green is unconfirmed.
    elif self.red_latched:
      # Head-car overhead blindspot: 0x25D often switches from TL/RED to STOP/NONE below ~12m while dist keeps counting down
      if ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and dist <= LATCH_DIST_M + 5.0:
        self.lost_s = 0.0
        self._observe_line(dist, source_ts, dark=True)
      elif moving_loss:
        # A single cached jump or missing target cannot release an armed stop.
        prior = self.moving_loss
        if prior is None or prior[0] != far or source_ts - prior[2] > SHM_STALE_S:
          self.moving_loss = (far, source_ts, source_ts)
        elif source_ts > prior[2]:
          self.moving_loss = (far, prior[1], source_ts)
          if source_ts - prior[1] + self.dt >= FAR_DROP_RELEASE_S - 1e-6:
            self._clear_stop()
            return ACCEL_MAX, False
        self._set_dist(self._dist_now(v_ego, can_now), can_now)
      else:
        # A distant colourless target or explicit loss must persist on independent CAN frames.
        # Clearing this constraint never starts a launch assist.
        self.lost_s = 0.0
        if (blind and (far or vanished) and self._lost_confirmed(source_ts, ctype, dist)
            and can_now-self.last_red_ts >= MODEL_GO_RED_QUIET_S):
          self._clear_stop()
          return ACCEL_MAX, False
    elif self.red_active:
      self.stop_samples = None
      same_intersection = (ctype in (CTYPE_STOP, CTYPE_TRAFFIC_LIGHT) and dist_valid and
                           dist <= self.last_dist + SAME_INTERSECTION_SLACK_M)
      if same_intersection and self.dark_s < DARK_HOLD_S:
        # Colour dropped to NONE but the stop line is still tracked: keep the stop instead of releasing and
        # re-braking harder when red returns (2026-12-14: NONE at 35/24 m, red back at 16 m -> -2.6).
        self.lost_s = 0.0
        self.dark_s += self.dt
        self._observe_line(dist, source_ts, dark=True)
        if dist <= LATCH_DIST_M and self.dist_ts == source_ts and self._dist_now(v_ego, can_now) <= LATCH_DIST_M:
          self.red_latched = True
      else:
        # Far unlatched red signal disappeared -> release after debounce
        self.lost_s += self.dt
        if self.lost_s >= FAR_DROP_RELEASE_S:
          self._clear_stop()
          return ACCEL_MAX, False
    else:
      self.stop_samples = None
      return ACCEL_MAX, False

    if not (self.red_active or self.red_latched):
      return ACCEL_MAX, False

    # 5. Smooth stopping acceleration profile targeting STOP_BUFFER_M before stop line
    a_ego = float(getattr(cs, 'aEgo', 0.0))
    d_line = self._dist_now(v_ego, can_now)
    if (red_now or yellow_now) and self.line_station is not None and not self.jump_samples:
      self.last_approach = (source_ts, self.line_station)
    d_eff = max(d_line - STOP_BUFFER_M, 0.0)

    # Standstill / final hold at stop line
    if v_ego < 1.0 and (d_eff <= 2.5 or self.hold_on_loss):
      self.hold_on_loss = True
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

    # Nominal constant-deceleration target. Account for the ramp separately below.
    a_req = -(v_ego ** 2) / (2.0 * max(d_eff, 0.5))
    # A second green while a queue pulls away is not yet permission to go.
    # With reserve to stop, use the existing low-speed finish target during
    # confirmation. Re-evaluate each cycle; never remove the braking request.
    if (self.green_pending and self.signal_ambiguous and sm_state == SM_CONTINUING
        and self.green_last > self.green_since and self.dist_age <= GREEN_CONTINUING_AMBIGUOUS_S
        and abs(dist - v_ego * self.dist_age - d_line) <= 2.0
        and GREEN_MOVING_MIN_V <= v_ego < FINAL_SOFT_V and self.braking and self._blind_clear(sm, now, v_ego)):
      lead = self._lead(sm)
      if (lead is not None and lead.vLead > v_ego and lead.dRel > 3.5
          and required_stop_distance(v_ego, a_ego, ACTUATOR_DELAY_S + BRAKE_LAG_S + self.dt,
                                     -self.brake_profile["a_min"], self.brake_profile["j_urgent"]) < d_line - FINAL_LINE_BUFFER_M):
        a_req = -(v_ego ** 2) / (2.0 * (d_line - FINAL_LINE_BUFFER_M))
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

    # Constant deceleration alone underestimates demand on late approaches.
    # Use the existing urgent ramp if even the normal full profile cannot fit.
    # Do not change near-line, low-speed or green confirmation behaviour.
    if (red_now and v_ego >= FAST_RED_MIN_V and d_eff > v_ego * (ACTUATOR_DELAY_S + BRAKE_LAG_S)
        and required_stop_distance(v_ego, a_ego, ACTUATOR_DELAY_S + BRAKE_LAG_S,
                                   -self.brake_profile["a_min"], self.brake_profile["j_urgent"]) > d_eff):
      a_req = min(a_req, A_TLSSC_URGENT_MIN)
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
