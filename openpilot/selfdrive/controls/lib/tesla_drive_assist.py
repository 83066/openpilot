"""Tesla Model Y custom driving assist controllers (hot-reloadable, zero-regression).

Includes:
1. AutoPersonalityController: speed-based following personality with hysteresis
   (City <55 kph -> aggressive, Medium 60..85 kph -> standard, Highway >=90 kph -> relaxed)
2. TeslaSpeedLimitAssist: smooth downward cruise cap using Tesla fused visual/map speedLimit
   with configurable offset (0=off, 1=+0, 2=+5 kph, 3=+10%)
3. CutinPreDecelController: early gentle pre-deceleration on sudden close cut-in leads
   (uses radarState.leadOne sudden appearance / dRel jump; never overrides MPC emergency braking)
4. AutoLaneChangeSmoothController: speed-based lane-change smoothing
   (City <65 kph -> crisp, Highway >=75 kph -> smooth; never switches mid-maneuver)
"""
import json
import math
import os
import socket
import time

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib import p4_link
from openpilot.system.hardware.p4_diag import mirror
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.tesla_custom_config import (
  LEAD_LAUNCH_PROFILES,
  get_auto_lc_smooth_enabled,
  get_auto_personality_enabled,
  get_cem_enabled,
  get_cutin_assist_enabled,
  get_p4_enabled,
  get_side_avoid_enabled,
  load_config,
)

LongitudinalPersonality = log.LongitudinalPersonality

# 1. Auto Personality speed thresholds (kph, with hysteresis to prevent chatter)
# Matched to manual headway (expressway 60..100 kph P50 1.35s -> standard; true highway >=105 kph -> relaxed)
PERS_CITY_EXIT_KPH = 58.0
PERS_CITY_ENTER_KPH = 52.0
PERS_HWY_ENTER_KPH = 105.0
PERS_HWY_EXIT_KPH = 97.0

# 2. Tesla Visual Speed Limit Assist (SLA)
SLA_MIN_VALID_KPH = 30.0
SLA_MAX_VALID_KPH = 130.0
SLA_CHANGE_DEBOUNCE_S = 0.5
SLA_DECEL_RAMP_MS2 = 1.2  # smooth downward ramp rate on v_cruise cap

# 4. Cut-in Pre-Decel parameters
CUTIN_MIN_V_EGO = 3.0       # m/s (~11 kph)
CUTIN_MIN_D_REL = 4.0       # m
CUTIN_MAX_D_REL = 32.0      # m
CUTIN_MAX_V_REL = -1.2      # m/s (closing speed)
CUTIN_D_JUMP_M = 5.0        # m sudden drop in dRel between frames
CUTIN_WINDOW_S = 1.5        # max pre-decel window before MPC fully takes over
CUTIN_A_MIN = -1.2          # m/s^2 gentle cap (never harsh)
CUTIN_A_MAX = -0.5          # m/s^2
CUTIN_JERK = 1.5            # m/s^3

# 5. Auto Lane-Change Smoothing thresholds (kph, with hysteresis)
LCS_HWY_ENTER_KPH = 75.0
LCS_HWY_EXIT_KPH = 65.0


class AutoPersonalityController:
  def __init__(self):
    self._enabled = get_auto_personality_enabled()
    self._follow_level = load_config().get("follow_level", 1)
    self._cfg_cnt = 0
    self._tier = 1  # 0=aggressive, 1=standard, 2=relaxed

  def _refresh_config(self):
    if self._cfg_cnt % 20 == 0:
      self._enabled = get_auto_personality_enabled()
      self._follow_level = load_config().get("follow_level", 1)
    self._cfg_cnt += 1

  def update(self, v_ego: float, user_personality):
    self._refresh_config()
    if not self._enabled:
      return user_personality

    v_kph = v_ego * CV.MS_TO_KPH
    if self._tier == 0:
      if v_kph >= PERS_HWY_ENTER_KPH:
        self._tier = 2
      elif v_kph >= PERS_CITY_EXIT_KPH:
        self._tier = 1
    elif self._tier == 1:
      if v_kph < PERS_CITY_ENTER_KPH:
        self._tier = 0
      elif v_kph >= PERS_HWY_ENTER_KPH:
        self._tier = 2
    else:  # tier == 2
      if v_kph < PERS_CITY_ENTER_KPH:
        self._tier = 0
      elif v_kph < PERS_HWY_EXIT_KPH:
        self._tier = 1

    if self._tier == 2:
      return LongitudinalPersonality.relaxed
    # Only drop to tight aggressive (<1.2s) in 拥堵防塞 (follow_level == 2);
    # in 城区丝滑 (follow_level <= 1), keep comfortable ~1.5s standard headway in city!
    if self._tier == 0 and self._follow_level >= 2:
      return LongitudinalPersonality.aggressive
    return LongitudinalPersonality.standard


class TeslaSpeedLimitAssist:
  """Smoothly caps v_cruise downward using Tesla fused visual/map speedLimit."""

  def __init__(self):
    self._mode = load_config().get("sla_mode", 0)  # 0=off, 1=+0, 2=+5, 3=+10%
    self._cfg_cnt = 0
    self._confirmed_lim_kph = 0.0
    self._pending_lim_kph = 0.0
    self._pending_timer = 0.0
    self._fixed_target = None
    self._v_cap = None  # ramped speed cap in m/s
    self._prev_v_cruise = None
    self._override_lim_kph = 0.0

  def _refresh_config(self):
    if self._cfg_cnt % 20 == 0:
      self._mode = load_config().get("sla_mode", 0)
    self._cfg_cnt += 1

  def reset(self):
    self._fixed_target = None
    self._v_cap = None
    self._confirmed_lim_kph = self._pending_lim_kph = 0.0
    self._pending_timer = 0.0
    self._prev_v_cruise = None
    self._override_lim_kph = 0.0

  @staticmethod
  def apply_offset_kph(lim_kph: float, mode: int) -> float:
    if mode == 1:
      return lim_kph
    if mode == 2:
      return lim_kph + 5.0
    if mode == 3:
      return lim_kph * 1.10
    return lim_kph

  def _confirmed_target(self):
    return self._fixed_target or self.apply_offset_kph(self._confirmed_lim_kph, self._mode)

  def sync_ceiling_kph(self, lim_ms: float) -> float:
    if not self._mode:
      return 130.
    # A pending, missing or invalid sign must never authorize an upward tick.
    if not SLA_MIN_VALID_KPH <= lim_ms * CV.MS_TO_KPH <= SLA_MAX_VALID_KPH or self._pending_lim_kph or not self._confirmed_lim_kph:
      return 0.
    return self._confirmed_target()

  def update(self, v_ego: float, v_cruise: float, lim_ms: float, enabled: bool, gas_pressed: bool,
             dt: float = DT_MDL, v_cruise_driver: float | None = None, *, automatic_setting=False, verified_sign=0., road_cap=0.) -> float:
    self._refresh_config()
    self._fixed_target = None
    if self._mode == 0 or not enabled or gas_pressed:
      self.reset()
      return v_cruise

    lim_kph = float(lim_ms) * CV.MS_TO_KPH
    if not (SLA_MIN_VALID_KPH <= lim_kph <= SLA_MAX_VALID_KPH):
      self._pending_timer = 0.0
      self._pending_lim_kph = 0.0
      # A missing sample cannot lift a previously established cap.
      return min(v_cruise, self._v_cap) if self._v_cap is not None else v_cruise

    # Use the raw driver set speed (before curve speed reduction) to detect manual scroll-up
    # so exiting a curve and restoring cruise speed never falsely overrides the road speed limit.
    driver_v_cruise = v_cruise if v_cruise_driver is None else v_cruise_driver
    if not automatic_setting and self._prev_v_cruise is not None and driver_v_cruise > self._prev_v_cruise + 0.1:
      self._override_lim_kph = self._confirmed_lim_kph
    self._prev_v_cruise = driver_v_cruise

    # Both increases and decreases must persist. Keep the current cap
    # throughout a transient sign/map change, including a one-frame increase.
    if self._confirmed_lim_kph <= 0.0 or abs(lim_kph - self._confirmed_lim_kph) < 1.0:
      if self._confirmed_lim_kph <= 0.0:
        self._confirmed_lim_kph = lim_kph
      self._pending_lim_kph = self._pending_timer = 0.0
    else:
      if abs(lim_kph - self._pending_lim_kph) >= 1.0:
        self._pending_lim_kph = lim_kph
        self._pending_timer = 0.0
      self._pending_timer += dt
      if self._pending_timer >= SLA_CHANGE_DEBOUNCE_S - 1e-6:
        self._confirmed_lim_kph = lim_kph
        self._override_lim_kph = 0.0
        self._pending_timer = 0.0

    # One offset for the same confirmed sign. Keep independent lower signs, unconfirmed
    # transitions, map previews and the explicit unoffset/+5 modes as separate constraints.
    if (self._mode == 3 and not self._pending_lim_kph and 20 <= verified_sign <= 130
        and abs(verified_sign - lim_kph) < .1 and abs(verified_sign - self._confirmed_lim_kph) < .1
        and verified_sign <= road_cap <= min(130., verified_sign + 10.)):
      self._fixed_target = road_cap

    if self._override_lim_kph > 0.0 and abs(self._confirmed_lim_kph - self._override_lim_kph) < 1.0:
      self._v_cap = v_cruise
      return v_cruise

    target_ms = self._confirmed_target() * CV.KPH_TO_MS
    if target_ms >= v_cruise:
      self._v_cap = v_cruise
      return v_cruise

    # Smooth downward ramp from current speed/cap toward target_ms
    if self._v_cap is None:
      self._v_cap = max(v_ego, target_ms)
    self._v_cap = max(target_ms, self._v_cap - SLA_DECEL_RAMP_MS2 * dt)
    return min(v_cruise, self._v_cap)


# Dual-signal brief lead-dropout pre-coast + Tesla HW3 FCW assist
DROPOUT_RECENT_LOCK_S = 2.5       # remember an approaching lead lock for 2.5 s
DROPOUT_MAX_D_REL = 55.0          # m
DROPOUT_MAX_V_REL = -2.0          # m/s approaching speed
DROPOUT_MIN_PROB = 0.15           # residual leadsV3[0].prob required (prevents empty-road false triggers)
DROPOUT_MAX_E2E_A = -0.15         # E2E model must also be asking to decelerate
DROPOUT_HOLD_S = 1.5              # max pre-coast window while target re-locks
DROPOUT_A_CMD = -1.0              # gentle pre-coast (m/s^2)
DROPOUT_JERK = 1.8                # m/s^3
FCW_HOLD_S = 0.8                  # hold gentle-firm pre-brake for 0.8 s on Tesla HW3 FCW
FCW_A_CMD = -2.4                  # m/s^2
FCW_JERK = 3.0                    # m/s^3
FCW_MIN_V_EGO = 2.0               # m/s (~7.2 km/h)


class CutinPreDecelController:
  """Gentle early pre-deceleration on sudden close cut-in leads, brief approaching-lead dropouts
  corroborated by E2E deceleration, and Tesla HW3 forward collision warnings (stockFcw)."""

  def __init__(self):
    self._enabled = get_cutin_assist_enabled()
    self._cfg_cnt = 0
    self._prev_status = False
    self._prev_d_rel = 150.0
    self._active_timer = 0.0
    self._recent_approach_timer = 0.0
    self._dropout_timer = 0.0
    self._fcw_timer = 0.0
    self._a_cmd = 0.0

  def _refresh_config(self):
    if self._cfg_cnt % 20 == 0:
      self._enabled = get_cutin_assist_enabled()
    self._cfg_cnt += 1

  def reset(self):
    self._active_timer = 0.0
    self._dropout_timer = 0.0
    self._fcw_timer = 0.0
    self._a_cmd = 0.0

  def update(
    self,
    v_ego: float,
    enabled: bool,
    gas_pressed: bool,
    lead_status: bool,
    d_rel: float,
    v_rel: float,
    dt: float = DT_MDL,
    *,
    e2e_a: float = 0.0,
    lead_prob: float = 0.0,
    stock_fcw: bool = False,
  ) -> tuple[bool, float]:
    self._refresh_config()
    if not enabled or gas_pressed:
      self._prev_status = bool(lead_status)
      self._prev_d_rel = float(d_rel) if lead_status else 150.0
      self._recent_approach_timer = 0.0
      self.reset()
      return False, 0.0

    # 1. Tesla HW3 FCW (pedestrian / vehicle forward collision warning) -> always active when engaged
    if stock_fcw and v_ego >= FCW_MIN_V_EGO:
      self._fcw_timer = FCW_HOLD_S
    elif self._fcw_timer > 0.0:
      self._fcw_timer = max(0.0, self._fcw_timer - dt)

    if self._fcw_timer > 0.0 and v_ego >= FCW_MIN_V_EGO:
      self._prev_status = bool(lead_status)
      self._prev_d_rel = float(d_rel) if lead_status else 150.0
      max_step = FCW_JERK * dt
      self._a_cmd = max(FCW_A_CMD, self._a_cmd - max_step)
      return True, self._a_cmd

    if not self._enabled or v_ego < CUTIN_MIN_V_EGO:
      self._prev_status = bool(lead_status)
      self._prev_d_rel = float(d_rel) if lead_status else 150.0
      self._recent_approach_timer = 0.0
      self.reset()
      return False, 0.0

    # Track recent approaching lead lock for brief-dropout protection
    if lead_status and 0.5 < d_rel < DROPOUT_MAX_D_REL and v_rel <= DROPOUT_MAX_V_REL:
      self._recent_approach_timer = DROPOUT_RECENT_LOCK_S
      self._dropout_timer = 0.0
    elif self._recent_approach_timer > 0.0:
      self._recent_approach_timer = max(0.0, self._recent_approach_timer - dt)

    sudden_cutin = False
    if lead_status and CUTIN_MIN_D_REL < d_rel < CUTIN_MAX_D_REL and v_rel < CUTIN_MAX_V_REL:
      if (not self._prev_status) or (self._prev_d_rel - d_rel >= CUTIN_D_JUMP_M):
        sudden_cutin = True

    self._prev_status = bool(lead_status)
    self._prev_d_rel = float(d_rel) if lead_status else 150.0

    if sudden_cutin:
      self._active_timer = CUTIN_WINDOW_S

    if self._active_timer > 0.0 and lead_status and d_rel < CUTIN_MAX_D_REL and v_rel < -0.3:
      self._active_timer = max(0.0, self._active_timer - dt)
      a_des = max(CUTIN_A_MIN, min(CUTIN_A_MAX, v_rel * 0.35))
      max_step = CUTIN_JERK * dt
      if a_des < self._a_cmd:
        self._a_cmd = max(a_des, self._a_cmd - max_step)
      else:
        self._a_cmd = min(a_des, self._a_cmd + max_step)
      return True, self._a_cmd

    # 2. Dual-signal brief lead-dropout pre-coast (recent approaching lead + residual prob + E2E decel)
    if (not lead_status and self._recent_approach_timer > 0.0
        and lead_prob >= DROPOUT_MIN_PROB and e2e_a <= DROPOUT_MAX_E2E_A):
      if self._dropout_timer <= 0.0:
        self._dropout_timer = DROPOUT_HOLD_S
    elif lead_status or e2e_a > -0.05:
      self._dropout_timer = 0.0

    if self._dropout_timer > 0.0:
      self._dropout_timer = max(0.0, self._dropout_timer - dt)
      max_step = DROPOUT_JERK * dt
      self._a_cmd = max(DROPOUT_A_CMD, self._a_cmd - max_step)
      return True, self._a_cmd

    self.reset()
    return False, 0.0


class AutoLaneChangeSmoothController:
  """Selects crisp city vs smooth highway lane-change jerk factor with hysteresis."""

  def __init__(self):
    self._enabled = get_auto_lc_smooth_enabled()
    self._cfg_cnt = 0
    self._highway = False

  def _refresh_config(self):
    if self._cfg_cnt % 50 == 0:
      self._enabled = get_auto_lc_smooth_enabled()
    self._cfg_cnt += 1

  def get_auto_jerk_factor(self, v_ego: float, in_maneuver: bool) -> float | None:
    self._refresh_config()
    if not self._enabled:
      self._highway = False
      return None

    if not in_maneuver:
      v_kph = v_ego * CV.MS_TO_KPH
      if not self._highway and v_kph >= LCS_HWY_ENTER_KPH:
        self._highway = True
      elif self._highway and v_kph < LCS_HWY_EXIT_KPH:
        self._highway = False

    # Highway: LEVEL_MEDIUM (0.15) for smooth composed lane changes; City: None (stock crisp)
    return 0.15 if self._highway else None


# 6. Side-Vehicle / Truck Gentle Lane Offset + In-Lane Offset Obstacle Avoidance
# Openpilot desired_curvature sign convention (controlsd.py / latcontrol_angle.py):
#   angle_steers_des = VM.get_steer_from_curvature(-desired_curvature, ...)
#   -> NEGATIVE curvature (-) steers LEFT (+steeringAngleDeg)
#   -> POSITIVE curvature (+) steers RIGHT (-steeringAngleDeg)
SIDE_AVOID_MIN_V_KPH = 60.0        # highway / expressway adjacent blindspot nudge
SIDE_AVOID_MAX_BASE_CURV = 0.004   # straight / gentle curve only
SIDE_AVOID_MIN_OFFSET_M = 0.10     # require >= 10 cm escape-side room before shifting
SIDE_AVOID_MAX_OFFSET_M = 0.25     # subtle max in-lane highway shift (~25 cm)
SIDE_AVOID_MAX_LAT_ACCEL = 0.18    # m/s^2 cap on added lateral accel across all speeds
SIDE_AVOID_MAX_LAT_JERK = 0.20     # m/s^3 cap on lateral jerk when ramping in/out
SIDE_AVOID_CURV_BIAS = 0.00045     # absolute curvature ceiling (low-speed bound)
SIDE_AVOID_RAMP_RATE = 0.00035     # m^-1 / s base ramp rate (further capped by lat jerk)

# In-lane forward offset obstacle avoidance (radar/vision lead + laneLines/roadEdges + Tesla BSM)
OBS_MIN_V_KPH = 20.0               # city arterial / expressway
OBS_MAX_V_KPH = 80.0
OBS_MIN_DIST_M = 8.0
OBS_MAX_DIST_M = 55.0              # look ahead further (~3.5-5s in city) so we shift early, not last-second
OBS_MIN_Y_M = 0.75                 # obstacle clearly offset to one side (half-lane intrusion)
OBS_MAX_Y_M = 2.05                 # include parked cars hugging or slightly encroaching the lane line
OBS_MAX_VREL_MS = -1.0             # slower than ego (or absolute speed < 4.0 m/s)
OBS_SLOW_VLEAD_MS = 4.0
OBS_HALF_CAR_W_M = 0.96            # Model Y half body width (~1.92 m / 2)
OBS_LANE_MARGIN_M = 0.30           # minimum clearance to lane line / road edge
OBS_MIN_OFFSET_M = 0.12            # don't bother nudging if < 12 cm room
OBS_MAX_OFFSET_M = 0.35            # hard cap: 35 cm max in-lane shift (never cross lane line)
OBS_MAX_LAT_ACCEL = 0.35           # m/s^2 cap on added lateral accel for obstacle avoidance
OBS_MAX_CURV_BIAS = 0.00120        # responsive yet gentle curvature cap (~1/830 m)
OBS_AVOID_RAMP_RATE = 0.00100      # m^-1 / s (~0.8-1.0s ramp so shift completes well before obstacle)
OBS_LEAD_MIN_PROB = 0.40
OBS_LANE_MIN_PROB = 0.35
OBS_EDGE_MAX_STD = 1.0             # ignore uncertain roadEdge estimates
OBS_EDGE_LOOKAHEAD_MIN_M = 15.0    # start checking roadEdge pinch 15-45 m ahead
OBS_EDGE_LOOKAHEAD_MAX_M = 45.0
OBS_EDGE_PINCH_MIN_M = 0.35        # edge narrows inward by >= 35 cm relative to near baseline
OBS_EDGE_INTRUDE_MAX_Y_M = 2.25    # narrowed edge must actually encroach near our lane (< 2.25 m)
P4_NARROW_MIN_V_KPH = 2.0          # moving slowly in narrow city street
P4_NARROW_MAX_V_KPH = 30.0         # < 30 km/h ultrasonic narrow-road corner nudge
P4_NARROW_CLOSE_CM = 80            # trigger side <= 80 cm
P4_NARROW_CLEAR_CM = 150           # opposite side >= 150 cm (or clear)
P4_NARROW_CURV_BIAS = 0.00050      # very gentle in-lane nudge away from close corner
P4_NARROW_STALE_S = 0.6            # must be fresh from P4 UDP


def _p4_probe_cm(value) -> int:
  return value if type(value) is int and 1 <= value <= 500 else -1


def _p4_front_fresh(now: float, rx_ts: float, front_ts: float) -> bool:
  return (type(rx_ts) in (int, float) and type(front_ts) in (int, float)
          and 0 < front_ts <= rx_ts <= now <= front_ts + P4_NARROW_STALE_S)


class SideAvoidanceOffsetController:
  """Subtle, rate-limited in-lane lateral offset:
  1) Highway adjacent-blindspot gentle nudge (~18 cm);
  2) City/arterial forward offset obstacle in-lane nudge (up to 35 cm, never crosses lane line),
     fusing radar/vision lead, modelV2 laneLines/roadEdges, and Tesla surround blindspot."""

  def __init__(self):
    self._enabled = get_side_avoid_enabled()
    self._cfg_cnt = 0
    self._bias = 0.0
    self._p4_bias = False
    self._p4_last_read = 0.0
    self._p4_cache: dict | None = None

  def _refresh_config(self):
    if self._cfg_cnt % 50 == 0:
      self._enabled = get_side_avoid_enabled()
    self._cfg_cnt += 1

  def reset(self):
    self._bias = 0.0
    self._p4_bias = False
    self._p4_cache = None

  @staticmethod
  def _extract_forward_lead(CS, model_v2, radar_state):
    """Return closest qualifying (d_rel, y_right, v_rel) in modelV2 device frame (+y = RIGHT, -y = LEFT), or None."""
    candidates = []
    errors = getattr(radar_state, "radarErrors", None)
    if radar_state is not None and not (errors and (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)):
      l1 = getattr(radar_state, "leadOne", None)
      if l1 is not None and getattr(l1, "present", False):
        # radarState.yRel is +LEFT; negate to +RIGHT device convention
        candidates.append((float(l1.dRel), float(-l1.yRel), float(l1.vRel)))
    if not candidates:
      leads = getattr(model_v2, "leadsV3", None)
      if leads:
        for l_item in leads:
          if getattr(l_item, "prob", 0.0) >= OBS_LEAD_MIN_PROB and len(l_item.x) > 0 and len(l_item.y) > 0 and len(l_item.v) > 0:
            candidates.append((float(l_item.x[0]), float(l_item.y[0]), float(l_item.v[0]) - float(CS.vEgo)))
    best = None
    for d_rel, y_right, v_rel in candidates:
      if not (OBS_MIN_DIST_M <= d_rel <= OBS_MAX_DIST_M and math.isfinite(v_rel)):
        continue
      if not (OBS_MIN_Y_M <= abs(y_right) <= OBS_MAX_Y_M):
        continue
      v_lead = CS.vEgo + v_rel
      if v_rel > OBS_MAX_VREL_MS and v_lead >= OBS_SLOW_VLEAD_MS:
        continue
      if best is None or d_rel < best[0]:
        best = (d_rel, y_right, v_rel)
    return best

  @staticmethod
  def _min_boundary_dist(boundary, escape_left: bool, max_x_m: float) -> float | None:
    ys = getattr(boundary, "y", None)
    if not ys or len(ys) == 0:
      return None
    xs = getattr(boundary, "x", None)
    dists = []
    if xs is not None and len(xs) == len(ys) and max_x_m > 0.0:
      limit_x = max_x_m + 3.0
      for i, (x_val, y_val) in enumerate(zip(xs, ys, strict=True)):
        if i == 0 or (0.0 <= float(x_val) <= limit_x):
          dists.append(-float(y_val) if escape_left else float(y_val))
        elif float(x_val) > limit_x:
          # Include the first sample past the obstacle for interpolation coverage
          dists.append(-float(y_val) if escape_left else float(y_val))
          break
    else:
      dists.append(-float(ys[0]) if escape_left else float(ys[0]))
    if not dists:
      return None
    if not all(math.isfinite(d) for d in dists):
      return 0.0
    min_d = min(dists)
    return min_d if min_d > 0.0 else 0.0

  @staticmethod
  def _trusted_edge(model_v2, idx):
    stds = getattr(model_v2, "roadEdgeStds", None)
    return bool(stds and len(stds) > idx and 0. <= float(stds[idx]) <= OBS_EDGE_MAX_STD)

  @classmethod
  def _escape_side_clearance_m(cls, model_v2, escape_left: bool, max_x_m: float = 0.0) -> float:
    """Compute minimum available in-lane lateral shift (m) along the path up to the obstacle."""
    bounds = []
    lane_lines = getattr(model_v2, "laneLines", None)
    lane_probs = getattr(model_v2, "laneLineProbs", None)
    if lane_lines and len(lane_lines) >= 4:
      idx = 1 if escape_left else 2
      prob = float(lane_probs[idx]) if (lane_probs and len(lane_probs) > idx) else 0.0
      if OBS_LANE_MIN_PROB <= prob <= 1.:
        dist = cls._min_boundary_dist(lane_lines[idx], escape_left, max_x_m)
        if dist is not None:
          bounds.append(dist)
    road_edges = getattr(model_v2, "roadEdges", None)
    if road_edges and len(road_edges) >= 2:
      eidx = 0 if escape_left else 1
      edist = cls._min_boundary_dist(road_edges[eidx], escape_left, max_x_m)
      if edist is not None and cls._trusted_edge(model_v2, eidx):
        bounds.append(edist)
      elif edist is not None and edist < OBS_HALF_CAR_W_M + OBS_LANE_MARGIN_M + SIDE_AVOID_MAX_OFFSET_M:
        # An uncertain close edge may veto a shift, never establish free space.
        return 0.0
    if not bounds:
      return 0.0
    return min(bounds) - OBS_HALF_CAR_W_M - OBS_LANE_MARGIN_M

  @staticmethod
  def _road_edge_pinch(edge, is_left: bool) -> tuple[bool, float]:
    """Detect whether a single roadEdge pinches inward 15-45 m ahead (typical parked roadside car)."""
    xs = getattr(edge, "x", None)
    ys = getattr(edge, "y", None)
    if not xs or not ys or len(xs) != len(ys):
      return False, 0.0
    near_dists = []
    ahead_min = None
    ahead_x = 0.0
    for x_val, y_val in zip(xs, ys, strict=True):
      x = float(x_val)
      d = -float(y_val) if is_left else float(y_val)
      if d <= 0.0:
        continue
      if 0.0 <= x <= 6.0:
        near_dists.append(d)
      elif OBS_EDGE_LOOKAHEAD_MIN_M <= x <= OBS_EDGE_LOOKAHEAD_MAX_M:
        if ahead_min is None or d < ahead_min:
          ahead_min = d
          ahead_x = x
    if not near_dists or ahead_min is None:
      return False, 0.0
    y_near = min(near_dists)
    pinch = y_near - ahead_min
    return (pinch >= OBS_EDGE_PINCH_MIN_M and ahead_min <= OBS_EDGE_INTRUDE_MAX_Y_M), ahead_x

  def _compute_road_edge_intrusion_bias(self, CS, model_v2, v_kph: float) -> float:
    if not (OBS_MIN_V_KPH <= v_kph <= OBS_MAX_V_KPH):
      return 0.0
    road_edges = getattr(model_v2, "roadEdges", None)
    if not road_edges or len(road_edges) < 2:
      return 0.0
    left_ok = self._trusted_edge(model_v2, 0)
    right_ok = self._trusted_edge(model_v2, 1)
    left_pinch, left_x = self._road_edge_pinch(road_edges[0], is_left=True) if left_ok else (False, 0.0)
    right_pinch, right_x = self._road_edge_pinch(road_edges[1], is_left=False) if right_ok else (False, 0.0)
    # Only shift when exactly ONE side pinches (if both narrow, stay centered)
    if left_pinch == right_pinch:
      return 0.0

    escape_left = right_pinch
    pinch_x = right_x if right_pinch else left_x
    if escape_left and CS.leftBlindspot:
      return 0.0
    if (not escape_left) and CS.rightBlindspot:
      return 0.0

    avail_m = self._escape_side_clearance_m(model_v2, escape_left, max_x_m=pinch_x)
    if avail_m < OBS_MIN_OFFSET_M:
      return 0.0
    offset_m = min(avail_m, OBS_MAX_OFFSET_M)
    v_ego = max(float(CS.vEgo), 1.0)
    lookahead_m = max(16.0, v_ego * 1.5)
    curv = min(2.0 * offset_m / (lookahead_m * lookahead_m), OBS_MAX_LAT_ACCEL / (v_ego * v_ego), OBS_MAX_CURV_BIAS)
    # Openpilot desired_curvature: negative (-) steers LEFT, positive (+) steers RIGHT
    return -curv if escape_left else curv

  def _compute_forward_obstacle_bias(self, CS, model_v2, radar_state, v_kph: float) -> float:
    if not (OBS_MIN_V_KPH <= v_kph <= OBS_MAX_V_KPH):
      return 0.0
    lead = self._extract_forward_lead(CS, model_v2, radar_state)
    if lead is None:
      return self._compute_road_edge_intrusion_bias(CS, model_v2, v_kph)
    d_rel, y_right, _v_rel = lead

    # Obstacle on RIGHT (+y_right) -> escape LEFT (-curvature); on LEFT (-y_right) -> escape RIGHT (+curvature)
    escape_left = y_right > 0.0
    if escape_left and CS.leftBlindspot:
      return 0.0
    if (not escape_left) and CS.rightBlindspot:
      return 0.0

    avail_m = self._escape_side_clearance_m(model_v2, escape_left, max_x_m=d_rel)
    if avail_m < OBS_MIN_OFFSET_M:
      return 0.0
    offset_m = min(avail_m, OBS_MAX_OFFSET_M)
    v_ego = max(float(CS.vEgo), 1.0)
    lookahead_m = max(16.0, v_ego * 1.5)
    curv = min(2.0 * offset_m / (lookahead_m * lookahead_m), OBS_MAX_LAT_ACCEL / (v_ego * v_ego), OBS_MAX_CURV_BIAS)
    return -curv if escape_left else curv

  def _compute_highway_bsm_bias(self, CS, model_v2) -> float:
    """Speed- and clearance-aware highway adjacent-blindspot nudge (never shifts into a close guardrail/edge)."""
    escape_left = bool(CS.rightBlindspot and not CS.leftBlindspot)
    v_ego = max(float(CS.vEgo), 1.0)
    lookahead_m = max(25.0, v_ego * 1.8)
    avail_m = self._escape_side_clearance_m(model_v2, escape_left, max_x_m=lookahead_m)
    if avail_m < SIDE_AVOID_MIN_OFFSET_M:
      return 0.0
    offset_m = min(avail_m, SIDE_AVOID_MAX_OFFSET_M)
    curv = min(
      2.0 * offset_m / (lookahead_m * lookahead_m),
      SIDE_AVOID_MAX_LAT_ACCEL / (v_ego * v_ego),
      SIDE_AVOID_CURV_BIAS,
    )
    # Openpilot desired_curvature: negative (-) steers LEFT, positive (+) steers RIGHT
    return -curv if escape_left else curv

  def _read_p4_peer_cached(self, now: float) -> dict | None:
    if not 0 <= now - self._p4_last_read < 0.2:
      self._p4_last_read = now
      self._p4_cache = None
      if not get_p4_enabled():
        return None
      try:
        with open(P4_PEER_SHM_PATH, encoding="utf-8") as f:
          d = json.load(f)
        if isinstance(d, dict):
          self._p4_cache = d
      except (OSError, ValueError, TypeError):
        pass
    d = self._p4_cache
    if d is None or not _p4_front_fresh(now, d.get("ts"), d.get("front_ts")):
      self._p4_cache = None
    return self._p4_cache

  def _compute_p4_narrow_corner_bias(self, CS, v_kph: float, p4_peer: dict | None = None) -> float:
    """Gentle < 30 km/h narrow-road nudge using P4 0x20E left/right front corner probes."""
    if not (P4_NARROW_MIN_V_KPH <= v_kph < P4_NARROW_MAX_V_KPH):
      return 0.0
    peer = p4_peer if p4_peer is not None else self._read_p4_peer_cached(time.monotonic())
    if not peer:
      return 0.0
    if not isinstance(peer, dict) or not _p4_front_fresh(time.monotonic(), peer.get("ts"), peer.get("front_ts")):
      return 0.0
    left_cm = _p4_probe_cm(peer.get("front_left_corner_cm"))
    right_cm = _p4_probe_cm(peer.get("front_right_corner_cm"))
    if left_cm < 0 or right_cm < 0:
      return 0.0
    # A close corner counts only when the adjacent inner probe also sees the object (no single-probe nudges)
    left_close = (1 <= left_cm <= P4_NARROW_CLOSE_CM) and peer.get("front_left_corner_confirmed") is True
    right_close = (1 <= right_cm <= P4_NARROW_CLOSE_CM) and peer.get("front_right_corner_confirmed") is True
    if left_close == right_close:
      return 0.0
    if left_close:
      right_clear = right_cm >= P4_NARROW_CLEAR_CM
      if right_clear and not CS.rightBlindspot:
        return P4_NARROW_CURV_BIAS   # nudge right (+desired_curvature -> -steeringAngleDeg)
    else:
      left_clear = left_cm >= P4_NARROW_CLEAR_CM
      if left_clear and not CS.leftBlindspot:
        return -P4_NARROW_CURV_BIAS  # nudge left (-desired_curvature -> +steeringAngleDeg)
    return 0.0

  def update(self, CS, model_v2, lat_active: bool, base_curvature: float, dt: float = 0.01, radar_state=None, p4_peer: dict | None = None) -> float:
    self._refresh_config()
    if not self._enabled or not lat_active:
      self.reset()
      return base_curvature

    v_kph = CS.vEgo * CV.MS_TO_KPH
    lc_off = (model_v2.meta.laneChangeState == log.LaneChangeState.off)
    no_blinker = (not CS.leftBlinker) and (not CS.rightBlinker)
    both_bsm = CS.leftBlindspot and CS.rightBlindspot
    one_side_only = (CS.leftBlindspot != CS.rightBlindspot)

    # Drop an unsafe additive command here. The downstream curvature/angle
    # limiters still bound the physical steering transition.
    if (not lc_off or not no_blinker or CS.steeringPressed or both_bsm or
        not abs(base_curvature) < SIDE_AVOID_MAX_BASE_CURV or not math.isfinite(v_kph)):
      self.reset()
      return base_curvature

    highway_bsm = v_kph >= SIDE_AVOID_MIN_V_KPH and one_side_only
    v_ego = max(float(CS.vEgo), 1.0)
    ramp_rate = (min(SIDE_AVOID_RAMP_RATE, SIDE_AVOID_MAX_LAT_JERK / v_ego**2)
                 if v_kph >= SIDE_AVOID_MIN_V_KPH else OBS_AVOID_RAMP_RATE)
    from_p4 = False
    if highway_bsm:
      target_bias = self._compute_highway_bsm_bias(CS, model_v2)
    else:
      target_bias = self._compute_forward_obstacle_bias(CS, model_v2, radar_state, v_kph)
      if target_bias == 0.0:
        target_bias = self._compute_p4_narrow_corner_bias(CS, v_kph, p4_peer=p4_peer)
        from_p4 = target_bias != 0.
        if from_p4 and self._escape_side_clearance_m(model_v2, target_bias < 0., 16.) < OBS_MIN_OFFSET_M:
          target_bias = 0.
          from_p4 = False

    if self._bias:
      left = self._bias < 0.
      occupied = CS.leftBlindspot if left else CS.rightBlindspot
      unsafe = occupied or self._bias * target_bias < 0 or (self._p4_bias and not from_p4)
      if not target_bias and not unsafe:
        unsafe = self._escape_side_clearance_m(model_v2, left, max(16., v_ego * 1.8)) < OBS_MIN_OFFSET_M
      if unsafe or (highway_bsm and not target_bias):
        self.reset()
        return base_curvature
      if target_bias and abs(target_bias) < abs(self._bias):
        self._bias = target_bias
    self._p4_bias = from_p4
    max_step = ramp_rate * dt
    if target_bias > self._bias:
      self._bias = min(target_bias, self._bias + max_step)
    elif target_bias < self._bias:
      self._bias = max(target_bias, self._bias - max_step)

    return base_curvature + self._bias


# 7. Conditional Experimental Mode (CEM) fallback (inspired by FrogPilot)
CEM_HWY_ENTER_KPH = 70.0   # switch to pure MPC+Cruise above 70 kph when highway conditions are clear
CEM_HWY_EXIT_KPH = 62.0    # hysteresis: return to E2E below 62 kph
CEM_CURVE_TRIG = 0.05      # m/s^2 curve_offset threshold to keep E2E active
CEM_LEAD_DIST_M = 40.0     # rapid closing lead distance threshold
CEM_LEAD_VREL_MS = -3.0    # rapid closing lead relative speed threshold


class ConditionalExperimentalController:
  """Drops E2E longitudinal on clear high-speed highways to prevent phantom braking,
  while keeping E2E active in city streets, curves, traffic lights, and rapid closing traffic."""

  def __init__(self):
    self._enabled = get_cem_enabled()
    self._cfg_cnt = 0
    self._highway_chill = False

  def _refresh_config(self):
    if self._cfg_cnt % 20 == 0:
      self._enabled = get_cem_enabled()
    self._cfg_cnt += 1

  def should_use_e2e(self, v_ego: float, curve_offset: float, tlssc_active: bool,
                     lead_status: bool, d_rel: float, v_rel: float) -> bool:
    self._refresh_config()
    if not self._enabled:
      self._highway_chill = False
      return True

    v_kph = v_ego * CV.MS_TO_KPH
    if not self._highway_chill and v_kph >= CEM_HWY_ENTER_KPH:
      self._highway_chill = True
    elif self._highway_chill and v_kph < CEM_HWY_EXIT_KPH:
      self._highway_chill = False

    if not self._highway_chill:
      return True

    # Even on highway, immediately enable E2E for sharp curves, active TLSSC, or rapid closing lead
    if tlssc_active or abs(curve_offset) >= CEM_CURVE_TRIG:
      return True
    if lead_status and d_rel < CEM_LEAD_DIST_M and v_rel < CEM_LEAD_VREL_MS:
      return True
    return False


# 8. Hybrid Lat-Only Mode (人纵OP横: driver right-foot one-pedal throttle/regen, OP steers)
HYBRID_REGEN_ACCEL = -1.50   # m/s^2, matches Model Y stock single-pedal regen (-1.53 m/s^2 in 00000091)
HYBRID_REGEN_JERK = 2.0      # m/s^3, smooth regen onset on gas release
HYBRID_HOLD_ACCEL = -0.80    # m/s^2, gentle standstill hold


class HybridLatOnlyController:
  """In native MADS 混控 mode (control_mode == 1), longitudinal is released directly to Tesla DI
  via 0x2B9 cancel/standby in carcontroller.py for 100% native physical one-pedal driving;
  no simulated ACC regen is applied here."""

  def update(self, v_ego: float, a_ego: float, enabled: bool, gas_pressed: bool, dt: float = DT_MDL) -> tuple[bool, float, bool]:
    return False, 0.0, False


# 9. Stop-and-Go Traffic Jam Lead Pull-Away Launch Assist (0=保守, 1=标准, 2=迅捷)
LEAD_LAUNCH_MAX_DURATION_S = 6.0
LEAD_LAUNCH_E2E_ABORT = -0.60
LEAD_LAUNCH_MPC_MIN_A = 0.10
LEAD_LAUNCH_TRIGGER_MAX_V = 3.5   # ~12.6 kph (standstill or slow crawl)
# Stop-and-go follow relax: after a launch, the lead MPC holds ~0.6 m/s^2 until the gap reaches its
# 6 m + 1.45 s standoff even while the lead pulls away (2026-12-14 route 000000d2: 2-4 s at 0.6 with the
# model asking 0.8-1.5). While the lead is clearly opening the gap, let the model's accel through up to a
# shorter city gap, and only if we could still stop behind a lead that brakes at -6 m/s^2 right now.
LEAD_RELAX_MIN_VREL = 0.4         # lead pulling away at least this fast (m/s)
LEAD_RELAX_MIN_VLEAD = 1.0        # lead actually driving (m/s)
LEAD_RELAX_MIN_GAP = 4.0          # m
LEAD_RELAX_STANDOFF = 3.5         # m at standstill
LEAD_RELAX_TGAP = {0: 1.2, 1: 1.05, 2: 0.85}  # s, by lead_launch_level; never tailgate
LEAD_RELAX_LEAD_BRAKING = -0.5    # lead decelerating harder than this -> hand straight back to MPC (stop with it)
LEAD_RELAX_KP_GAP = 0.45          # (m/s^2)/m beyond the relaxed gap
LEAD_RELAX_KP_VREL = 0.75         # (m/s^2)/(m/s) of opening speed
LEAD_RELAX_EGO_BRAKE = 3.0        # we can always brake this hard (m/s^2)
LEAD_RELAX_LEAD_BRAKE = 6.0       # worst-case lead emergency brake (m/s^2)
LEAD_RELAX_REACTION_S = 0.5
LEAD_RELAX_MARGIN_M = 2.0
# A model that hesitates behind a departing lead (2026-12-22 route 00000113: green, lead gone to 10 m, accel -0.01..+0.07
# for 2 s, which reads as shouldStop, while its path reached 2 m/s in 2.5 s). At a real stop accel rests at -0.08 and the path at 0.
HESITATE_MIN_A = -0.05            # m/s^2, the model is not holding or braking
HESITATE_PLAN_IDX = 16            # 2.5 s into the model's path
HESITATE_PLAN_MIN_V = 1.0         # m/s there: the path drives off
HESITATE_CONFIRM_S = 0.25         # path and accel must agree this long
HESITATE_A_MAX = 0.5              # m/s^2, gentle until the model asks for more itself
HESITATE_OVER_A = 0.3             # m/s^2, the model has made up its mind
P4_RADAR_UDP_PORT = 19200
P4_RADAR_STALE_S = 0.50           # ignore P4 UDP data older than 500 ms (graceful fallback if P4 offline)
P4_RADAR_BLOCK_CM = 50            # <= 50 cm extreme-close physical front bumper obstacle blocks launch
P4_CORNER_GUARD_CM = 40           # <= 40 cm front-left/right corner probe (0 or 5) triggers gentle creep ease-off
P4_CORNER_GUARD_MAX_V = 8.0 / 3.6  # only active during very low-speed creep (< 8 km/h)
P4_CORNER_GUARD_ACCEL = -1.0      # gentle ease-off (m/s^2) to prevent fender scrape on tight cut-in
P4_CENTER_AEB_CM = 50             # front middle 4 probes (1..4) <= 50 cm -> extreme-close blindspot emergency stop
P4_CENTER_AEB_MAX_V = 25.0 / 3.6  # < 25 km/h urban low-speed ultrasonic guard
P4_CENTER_AEB_ACCEL = -2.8        # firm emergency stop (m/s^2)
P4_CENTER_AEB_CONFIRM = 2         # 2 consecutive fresh frames (~0.20 s) to reject wind/curb spikes
# Neighbour agreement is a heuristic, not proof of a common obstacle.
# One probe alone (2026-12-14, rain: probe 3 = 61 cm with both
# neighbours at 500 cm, 23 km/h) braked -2.8 with nothing ahead.
P4_NEIGHBOR_CONFIRM_CM = 150


def _p4_probe_confirmed(probes: list, idx: int, limit_cm: int) -> bool:
  """probes[idx] is within limit_cm and at least one adjacent probe sees an object within P4_NEIGHBOR_CONFIRM_CM."""
  if not 1 <= probes[idx] <= limit_cm:
    return False
  return any(0 <= j < len(probes) and 1 <= probes[j] <= P4_NEIGHBOR_CONFIRM_CM for j in (idx - 1, idx + 1))
P4_PEER_SHM_PATH = "/dev/shm/p4_peer.json"
P4_HELLO_INTERVAL_S = 1.0         # 1 Hz C4_HELLO heartbeat (+ instant send on op_active change)
P4_PEER_EXPIRE_S = 6.0            # clear cached P4 IP & stop sending heartbeats after 6 s offline
P4_PARKING_SHM_INTERVAL_S = 0.2   # 5 Hz shm refresh when close obstacle (<200 cm) for responsive parking HUD
P4_HARD_BRAKE_MIN_V = 8.5 / 3.6   # > 8.5 km/h (matches Tesla 0x3E9 dynamic brake light gate)
P4_HARD_BRAKE_EXIT_V = 8.0 / 3.6
P4_HARD_BRAKE_A_ENTER = -3.2      # m/s^2 planned target accel trigger
P4_HARD_BRAKE_A_EGO_ENTER = -3.5  # m/s^2 actual vehicle decel trigger
P4_HARD_BRAKE_A_EXIT = -2.2       # hysteresis release threshold
P4_HARD_BRAKE_RENEW_S = 0.4       # renew UDP C4_BRAKE 1 every 0.4 s (P4 lease is 1.5 s)


class P4RadarUdpClient:
  """Non-blocking UDP 19200 listener for ESP32-P4 0x20E/0x22E 12-probe radar stream.
  Discovery on the dedicated hotspot is optional. Only a radar payload arms
  the launch interlock. Once armed, data loss is not evidence of clear space."""

  def __init__(self, port: int = P4_RADAR_UDP_PORT, enabled: bool = True):
    self._port = port
    self._enabled = enabled
    self._runtime_enabled = True
    self._last_cfg_ts = 0.0
    self._sock: socket.socket | None = None
    self._next_bind_ts = 0.0
    self._last_hello_ts = 0.0
    self._last_shm_ts = 0.0
    self._last_op_sent: bool | None = None
    self._hard_brake_active = False
    self._last_brake_tx_ts = 0.0
    self.front_ts = self.front_rx_ts = self.gap_ms = 0.0
    self._seen_radar = False
    self._boot = self._boot_frame = None
    self._reset_measurements()
    self.last_rx_ts = 0.0
    self.p4_ip = ""
    self.udp_mode = ""
    self.eff_hz = 0
    self.front_min_cm = -1
    self.front_center_min_cm = -1
    self.front_left_corner_cm = -1
    self.front_right_corner_cm = -1
    self.front_corner_min_cm = -1
    self.rear_min_cm = -1
    self.front_blocked = False
    self.corner_close = False
    self.front_left_corner_confirmed = False
    self.front_right_corner_confirmed = False
    self._center_close_frames = 0
    self.preheat_on = False
    self.preheat_active = False
    self.preheat_heating = False
    self.preheat_target_c = 50.0
    self.pack_temp_c: float | None = None
    self.ambient_temp_c: float | None = None
    self.heat_kw = 0.0
    self.preheat_reason = ""

  def _reset_measurements(self):
    self.front_frame = self._front_ms = self._front_seq = None
    self.front_ts = self.front_rx_ts = 0.
    self._center_close_frames = self._center_mask = 0
    self._shadow_center_mask = 0
    self.shadow_center_confirmed = False
    self._near_pair_mask = 0
    self.shadow_near_pair = False
    self._clear_probes = False
    self.front_blocked = self.corner_close = False

  @property
  def integration_enabled(self):
    # Discovery alone must not require a P4 to start driving.
    return self._runtime_enabled and self._seen_radar

  def launch_permitted(self, now):
    # A car without a P4 never waits for UDP. Peer expiry alone cannot turn
    # an interrupted measurement stream into evidence of a clear bumper.
    return not self.integration_enabled or self.launch_clear(now)

  def launch_clear(self, now):
    return self._clear_probes and self._front_fresh(now) and not self.front_blocked

  def _ensure_socket(self, now: float) -> None:
    if not self._enabled or self._sock is not None or now < self._next_bind_ts:
      return
    s = None
    try:
      s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
      s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      if hasattr(socket, "SO_REUSEPORT"):
        try:
          s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
          pass
      p4_link.enable_metadata(s)
      s.bind(("", self._port))
      s.setblocking(False)
      self._sock = s
    except OSError:
      if s is not None:
        try:
          s.close()
        except OSError:
          pass
      self._next_bind_ts = now + 5.0

  def _publish_peer(self, now: float, force: bool = False) -> None:
    close_obstacle = (1 <= self.front_min_cm <= 200) or (1 <= self.rear_min_cm <= 200)
    min_interval = P4_PARKING_SHM_INTERVAL_S if close_obstacle else P4_HELLO_INTERVAL_S
    if not self._enabled or not self.p4_ip or (not force and (now - self._last_shm_ts) < min_interval):
      return
    self._last_shm_ts = now
    try:
      with open(P4_PEER_SHM_PATH, "w", encoding="utf-8") as f:
        json.dump({
          "p4_ip": self.p4_ip,
          "front_ts": self.front_ts,
          "diagnostic_probes": getattr(self, "_diagnostic_probes", {}),
          "front_frames": self.front_frame,
          "udp_ts": self.last_rx_ts,
          "gap_ms": self.gap_ms,
          "udp_mode": self.udp_mode,
          "eff_hz": self.eff_hz,
          "front_min_cm": self.front_min_cm,
          "front_center_min_cm": self.front_center_min_cm,
          "front_left_corner_cm": self.front_left_corner_cm,
          "front_right_corner_cm": self.front_right_corner_cm,
          "front_corner_min_cm": self.front_corner_min_cm,
          "front_left_corner_confirmed": self.front_left_corner_confirmed,
          "front_right_corner_confirmed": self.front_right_corner_confirmed,
          "rear_min_cm": self.rear_min_cm,
          "front_blocked": self.front_blocked,
          "preheat_on": self.preheat_on,
          "preheat_active": self.preheat_active,
          "preheat_heating": self.preheat_heating,
          "preheat_target_c": self.preheat_target_c,
          "pack_temp_c": self.pack_temp_c,
          "ambient_temp_c": self.ambient_temp_c,
          "heat_kw": self.heat_kw,
          "preheat_reason": self.preheat_reason,
          "hard_brake": self._hard_brake_active,
          "ts": now,
        }, f)
    except OSError:
      pass

  def ingest_payload(self, raw: bytes, now: float | None = None, sender_ip: str = "") -> bool:
    ts = time.monotonic() if now is None else now
    try:
      d = json.loads(raw.decode("utf-8"))
      if not isinstance(d, dict) or d.get("ok") is not True or (sender_ip and not p4_link.valid_peer(sender_ip)):
        return False
      # A discovery reply may establish the unicast address, never a radar
      # measurement. Do not replace an existing peer with a different sender.
      if not any(key in d for key in ("front", "front_min_cm", "front_block_100cm", "front_frames")):
        if not sender_ip or "p4_ip" not in d or (self.p4_ip and sender_ip != self.p4_ip):
          return False
        self.p4_ip = sender_ip
        self.last_rx_ts = ts
        return True
      boot, seq, source = (d.get(k) for k in ("boot", "seq", "front_ms"))
      if any(v is not None and (type(v) is not int or not 0 <= v < 2**32) for v in (boot, seq, source)):
        return False
      reboot = boot is not None and self._boot != boot
      if self._boot is not None and (boot is None or ((boot - self._boot) & 0xffffffff) >= 2**31):
        return False  # delayed packet from a prior boot
      frame = d.get("front_frames")
      if type(frame) is not int or not 0 <= frame < 2**32:
        frame = None
      # Keep the sequence watermark even after peer expiry. Only an actual new
      # boot resets it. A live duplicate can shorten, never refresh, its TTL.
      if boot is not None and not reboot and self._boot_frame is not None and frame is not None:
        delta = (frame - self._boot_frame) & 0xffffffff
        if delta >= 2**31 or (delta == 0 and (self.front_frame != frame or (sender_ip and sender_ip != self.p4_ip))):
          return False
      f_min = _p4_probe_cm(d.get("front_min_cm"))
      r_min = _p4_probe_cm(d.get("rear_min_cm"))
      f_age_ms = d.get("front_age_ms")
      fresh_on_p4 = type(f_age_ms) is int and 0 <= f_age_ms <= P4_NARROW_STALE_S * 1000
      front_arr = d.get("front")
      probes = [-1] * 6
      if fresh_on_p4 and isinstance(front_arr, list) and len(front_arr) == 6:
        probes = [_p4_probe_cm(v) for v in front_arr]
      had_corners = self.front_left_corner_cm > 0 and self.front_right_corner_cm > 0
      lost_corners = had_corners and (probes[0] < 0 or probes[5] < 0)
      previous_ip = self.p4_ip
      p4_ip = sender_ip
      if p4_ip:
        self.p4_ip = p4_ip
      # Optional telemetry must never invalidate a bumper reading or leak NaN to the UI.
      def number(key, default=None):
        value = d.get(key)
        return float(value) if type(value) in (float, int) and -10000 <= value <= 10000 else default

      self.udp_mode = d.get("udp_mode") if d.get("udp_mode") in ("broadcast", "unicast") else ""
      self.eff_hz = int(number("eff_hz", 0))
      prev_preheat = (self.preheat_on, self.preheat_target_c)
      self.preheat_on = d.get("preheat_on", self.preheat_on) is True
      self.preheat_active = d.get("preheat_active", self.preheat_active) is True
      self.preheat_heating = d.get("preheat_heating", self.preheat_heating) is True
      self.preheat_target_c = number("preheat_target_c", self.preheat_target_c)
      self.pack_temp_c = number("pack_temp_c")
      self.ambient_temp_c = number("ambient_temp_c")
      self.heat_kw = number("heat_kw", 0.)
      self.preheat_reason = d.get("preheat_reason") if isinstance(d.get("preheat_reason"), str) else ""
      self.rear_min_cm = r_min
      if reboot or (p4_ip and previous_ip and p4_ip != previous_ip):
        self._reset_measurements()
        self._boot = boot
        self._boot_frame = None
        self._last_op_sent = None
      self.gap_ms = round((ts - self.last_rx_ts) * 1000) if self.last_rx_ts and ts > self.last_rx_ts else self.gap_ms
      self.last_rx_ts = ts
      self._seen_radar = True
      if frame is not None and self.front_frame is not None:
        delta = (frame - self.front_frame) & 0xffffffff
        if delta == 0 or (delta >= 2**31 and ts - self.front_rx_ts <= P4_PEER_EXPIRE_S):
          # Peer heartbeats may continue long after the last CAN measurement.
          # A repeated frame can shorten its lifetime, never extend it.
          if delta == 0:
            self.front_ts = min(self.front_ts, ts - f_age_ms / 1000.) if fresh_on_p4 else 0.
          if not self._front_fresh(ts):
            self._center_close_frames = 0
            self.front_blocked = self.corner_close = False
          self._publish_peer(ts)
          return True
      # 10 Hz UDP samples a faster CAN stream. Require consecutive packets, not CAN IDs + 1.
      rx_gap = ts - self.front_rx_ts
      sample_gap = (ts - f_age_ms / 1000. - self.front_ts) if fresh_on_p4 else 0.
      if source is not None and self._front_ms is not None:
        sample_gap = ((source - self._front_ms) & 0xffffffff) / 1000.
      seq_ok = ((seq is None and self._front_seq is None) or
                (seq is not None and self._front_seq is not None and (seq - self._front_seq) & 0xffffffff == 1))
      continuous = (frame is not None and self.front_frame is not None and self._front_fresh(ts)
                    and seq_ok and 0.02 <= rx_gap <= 0.20 and 0.02 <= sample_gap <= 0.20)
      if frame is not None:
        self.front_frame = frame
        if boot is not None:
          self._boot_frame = frame
      self._front_seq, self._front_ms = seq, source
      self._clear_probes = (frame is not None and fresh_on_p4 and f_min > P4_RADAR_BLOCK_CM
                            and all(v > P4_RADAR_BLOCK_CM for v in probes))
      # Diagnostic copy only. Never feed rear samples into the control path.
      rear = d.get("rear_raw", d.get("rear"))
      rear_age = d.get("rear_age_ms")
      self._diagnostic_probes = {"front": probes, "rear": [_p4_probe_cm(v) for v in rear]
                                 if isinstance(rear, list) and len(rear) == 6 else [],
                                 "rear_ts": ts - rear_age / 1000 if type(rear_age) is int and 0 <= rear_age <= 500 else 0}
      self.front_rx_ts = ts
      self.front_ts = ts - f_age_ms / 1000.0 if fresh_on_p4 else 0.0
      self.front_min_cm = f_min if fresh_on_p4 else -1
      self.front_left_corner_cm, self.front_right_corner_cm = probes[0], probes[5]
      self.front_corner_min_cm = min((v for v in (probes[0], probes[5]) if v > 0), default=-1)
      self.front_center_min_cm = min((v for v in probes[1:5] if v > 0), default=-1)
      self.front_blocked = fresh_on_p4 and (
        (1 <= f_min <= P4_RADAR_BLOCK_CM) if f_min > 0 else bool(d.get("front_block_100cm", False))
      )
      # Corner nudge/guard and centre AEB act only on readings confirmed by an adjacent probe
      self.front_left_corner_confirmed = fresh_on_p4 and 1 <= probes[1] <= P4_NEIGHBOR_CONFIRM_CM
      self.front_right_corner_confirmed = fresh_on_p4 and 1 <= probes[4] <= P4_NEIGHBOR_CONFIRM_CM
      self.corner_close = fresh_on_p4 and (_p4_probe_confirmed(probes, 0, P4_CORNER_GUARD_CM) or
                                           _p4_probe_confirmed(probes, 5, P4_CORNER_GUARD_CM))
      mask = sum(1 << i for i in range(1, 5) if _p4_probe_confirmed(probes, i, P4_CENTER_AEB_CM))
      # Shadow only. A distant corner may be seeing a different object from
      # the inner probe. Test the existing launch exclusion radius for corners
      # without changing inner neighbours, launch blocking or live braking.
      shadow_mask = mask if frame is not None and fresh_on_p4 else 0
      for i, corner, inner in ((1, 0, 2), (4, 5, 3)):
        if probes[corner] > P4_RADAR_BLOCK_CM and not 1 <= probes[inner] <= P4_NEIGHBOR_CONFIRM_CM:
          shadow_mask &= ~(1 << i)
      self.shadow_center_confirmed = continuous and bool(shadow_mask & self._shadow_center_mask)
      self._shadow_center_mask = shadow_mask
      # Separate shadow for e4's 19/136 cm split. A narrow real obstacle can
      # also produce this pattern, so never use this vote to suppress braking.
      near_pair = 0
      for i in range(1, 5):
        if mask & (1 << i):
          for j in (i-1, i+1):
            if 1 <= probes[j] <= P4_RADAR_BLOCK_CM:
              near_pair |= 1 << min(i, j)
      self.shadow_near_pair = continuous and bool(near_pair & self._near_pair_mask)
      self._near_pair_mask = near_pair if frame is not None and fresh_on_p4 else 0
      if not continuous or not (mask & self._center_mask):
        self._center_close_frames = 0
      self._center_mask = mask if frame is not None and fresh_on_p4 else 0
      if self._center_mask:
        self._center_close_frames = min(self._center_close_frames + 1, 10)
      self._publish_peer(ts, force=reboot or lost_corners or (self.preheat_on, self.preheat_target_c) != prev_preheat)
      return True
    except (ValueError, TypeError, OverflowError, RecursionError):
      return False

  def _front_fresh(self, now: float) -> bool:
    return _p4_front_fresh(now, self.front_rx_ts, self.front_ts) and now - self.front_rx_ts <= P4_RADAR_STALE_S

  def _clear_offline_peer(self) -> None:
    if not self.last_rx_ts and not self.p4_ip and not self.front_rx_ts:
      return
    self.last_rx_ts = 0.
    self._reset_measurements()
    self.gap_ms = 0.
    self.p4_ip = ""
    self.udp_mode = ""
    self.eff_hz = 0
    self.front_min_cm = -1
    self.front_center_min_cm = -1
    self.front_left_corner_cm = -1
    self.front_right_corner_cm = -1
    self.front_corner_min_cm = -1
    self.rear_min_cm = -1
    self.front_blocked = False
    self.corner_close = False
    self.front_left_corner_confirmed = False
    self.front_right_corner_confirmed = False
    self._center_close_frames = 0
    self.preheat_on = False
    self.preheat_active = False
    self.preheat_heating = False
    self.pack_temp_c = None
    self.ambient_temp_c = None
    self.heat_kw = 0.0
    self.preheat_reason = ""
    self._last_op_sent = None
    self._hard_brake_active = False
    self._last_brake_tx_ts = 0.0
    if self._enabled:
      try:
        if os.path.exists(P4_PEER_SHM_PATH):
          os.unlink(P4_PEER_SHM_PATH)
      except OSError:
        pass

  def _is_active(self, ts: float) -> bool:
    if self._last_cfg_ts == 0.0 or (ts - self._last_cfg_ts) >= 1.0:
      self._last_cfg_ts = ts
      self._runtime_enabled = get_p4_enabled()
    return self._runtime_enabled

  def _close_socket(self) -> None:
    if self._sock is not None:
      try:
        self._sock.close()
      except OSError:
        pass
      self._sock = None

  def poll_front_blocked(self, now: float | None = None, op_active: bool = False) -> bool:
    ts = time.monotonic() if now is None else now
    if not self._is_active(ts):
      self._close_socket()
      self._seen_radar = False
      self._boot = self._boot_frame = None
      self._clear_offline_peer()
      return False
    self._ensure_socket(ts)
    got_fresh_pkt = False
    if self._sock is not None:
      for _ in range(8):
        try:
          data, sender_ip = p4_link.receive(self._sock)
          if data.startswith(b"{"):
            mirror(data, sender_ip)
        except (BlockingIOError, InterruptedError):
          break
        except OSError:
          # Network interface disappeared: retry discovery without spinning on a dead descriptor.
          self._close_socket()
          self._next_bind_ts = ts + 1.
          break
        if data.startswith(b"{") and self.ingest_payload(data, now=ts, sender_ip=sender_ip):
          got_fresh_pkt = True
        # HELLO is only an acknowledgement. Never change peer or radar freshness from its body.

    if not self.last_rx_ts:
      return False
    if ts - self.last_rx_ts > P4_PEER_EXPIRE_S:
      # P4 offline -> clear stale peer IP & shm, send ZERO wasted UDP packets
      self._clear_offline_peer()
      return False

    if self._sock is not None and self.p4_ip:
      # Instant handshake when P4 just appeared/is in broadcast, or op_active flipped, else 1 Hz
      op_changed = (self._last_op_sent is None) or (op_active != self._last_op_sent)
      need_unicast_lock = got_fresh_pkt and self.udp_mode == "broadcast" and (ts - self._last_hello_ts) >= 0.2
      if op_changed or need_unicast_lock or (ts - self._last_hello_ts) >= P4_HELLO_INTERVAL_S:
        self._last_hello_ts = ts
        self._last_op_sent = op_active
        try:
          msg = b"C4_HELLO op=1" if op_active else b"C4_HELLO op=0"
          self._sock.sendto(msg, (self.p4_ip, self._port))
        except OSError:
          pass

    if not self._front_fresh(ts):
      self._center_close_frames = 0
      self.front_blocked = self.corner_close = False
      return False
    return self.front_blocked

  def corner_guard_accel(self, v_ego: float, engaged: bool, gas_pressed: bool, now: float | None = None) -> tuple[bool, float]:
    """Gentle low-speed (<12 kph) ease-off when front-left/right corner probe <= 60 cm."""
    ts = time.monotonic() if now is None else now
    if (not engaged or gas_pressed or v_ego < 0.3 or v_ego >= P4_CORNER_GUARD_MAX_V
        or not self._front_fresh(ts) or not self.corner_close):
      return False, 0.0
    return True, P4_CORNER_GUARD_ACCEL

  def center_aeb_accel(self, v_ego: float, engaged: bool, gas_pressed: bool, now: float | None = None) -> tuple[bool, float]:
    """Low-speed (<25 kph) firm brake guard when front middle 4 probes (1..4) <= 80 cm for >= 2 frames."""
    ts = time.monotonic() if now is None else now
    if (not engaged or gas_pressed or v_ego < 0.3 or v_ego >= P4_CENTER_AEB_MAX_V
        or not self._front_fresh(ts)
        or self._center_close_frames < P4_CENTER_AEB_CONFIRM):
      return False, 0.0
    return True, P4_CENTER_AEB_ACCEL

  def update_hard_brake(
    self,
    engaged: bool,
    v_ego: float,
    a_target: float,
    a_ego: float,
    lead_present: bool,
    d_rel: float,
    v_rel: float,
    now: float | None = None,
  ) -> bool:
    """Trigger P4 dynamic brake light (CAN1 0x3E9 d2 bit6) over LAN UDP on OP hard braking.
    Sends immediately on state flip and renews at 2.5 Hz while active (P4 auto-clears in 1.5 s)."""
    ts = time.monotonic() if now is None else now
    if not self._is_active(ts) or not self.p4_ip:
      self._hard_brake_active = False
      return False
    prev = self._hard_brake_active
    if not engaged or v_ego <= (P4_HARD_BRAKE_EXIT_V if prev else P4_HARD_BRAKE_MIN_V):
      want = False
    else:
      sudden_lead_stop = lead_present and d_rel < 25.0 and v_rel <= -4.5 and a_target <= -2.6
      if not prev:
        want = (a_target <= P4_HARD_BRAKE_A_ENTER) or (a_ego <= P4_HARD_BRAKE_A_EGO_ENTER) or sudden_lead_stop
      else:
        want = (a_target <= P4_HARD_BRAKE_A_EXIT) or (a_ego <= (P4_HARD_BRAKE_A_EXIT - 0.3)) or sudden_lead_stop

    self._hard_brake_active = want
    if self._sock is not None and self.p4_ip:
      changed = (want != prev)
      need_renew = want and (ts - self._last_brake_tx_ts) >= P4_HARD_BRAKE_RENEW_S
      if changed or need_renew:
        self._last_brake_tx_ts = ts
        try:
          self._sock.sendto(b"C4_BRAKE 1" if want else b"C4_BRAKE 0", (self.p4_ip, self._port))
        except OSError:
          pass
    return want


def launch_inputs_valid(sm, now_ns: int, *, require_single_lead: bool = True) -> bool:
  services = ['radarState', 'modelV2', 'carState', 'controlsState', 'selfdriveState', 'carControl']
  errors = sm['radarState'].radarErrors
  return (sm.all_checks(services) and sm['carState'].canValid
          and (not require_single_lead or not sm['radarState'].leadTwo.present)
          and not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)
          and all(0 < sm.logMonoTime[k] <= now_ns <= sm.logMonoTime[k] + 150_000_000 for k in services))


def model_drives_off(model_a: float, model_v) -> bool:
  """The model neither holds nor brakes and its own path is moving 2.5 s from now, whatever its stop flag says."""
  path_v = float(model_v[HESITATE_PLAN_IDX]) if len(model_v) > HESITATE_PLAN_IDX else math.nan
  return model_a > HESITATE_MIN_A and path_v >= HESITATE_PLAN_MIN_V  # False for NaN


class LeadPullawayLaunchController:
  """Eliminates E2E standstill hesitation in stop-and-go traffic when the lead vehicle pulls away.

  Safety invariants:
  - Hard-blocked whenever TLSSC has an active red/yellow stop or latch (never follows a red-light runner;
    driver must explicitly tap the gas pedal to override a red light).
  - Hard-blocked if MPC requests stop or acceleration < 0.10 m/s^2 (MPC always owns collision avoidance).
  - Hard-aborted immediately if E2E commands emergency braking (<= -0.60 m/s^2, e.g. crossing pedestrian).
  - After P4 detection the planner requires fresh, clear front readings before extra acceleration.
  - update() lifts the E2E floor. follow_relax() requires a confirmed start from rest and a single lead.
  """

  def __init__(self, p4_radar: P4RadarUdpClient | None = None):
    self._level = load_config()["lead_launch_level"]
    self._profile = LEAD_LAUNCH_PROFILES[self._level]
    self._cfg_cnt = 0
    self._p4_blocked = False
    self._go_ns: tuple[int, int] | None = None  # first and last frame of the model's path driving off
    self._reset_trend()
    self.reset()
    self.p4_radar = p4_radar if p4_radar is not None else P4RadarUdpClient()

  def _reset_trend(self):
    self._release_sample = None
    self._trend_track_id: int | None = None
    self._trend_radar_ns: int | None = None
    self._trend_d0 = 0.0
    self._trend_last_d = 0.0
    self._trend_frames = 0
    self.trend_ready = False

  def observe_lead_trend(self, *, v_ego: float, lead_present: bool, d_rel: float, v_lead: float, v_rel: float,
                         red_light_blocking: bool, track_id: int = -1, radar_ns: int | None = None) -> bool:
    """Passively observe sustained lead departure while stopped (even while model_stop holds).
    Never triggers acceleration on its own; only trims post-release confirm delay once all hard gates open."""
    if (red_light_blocking or not lead_present or not (0.0 <= v_ego < 0.3)
        or not all(map(math.isfinite, (v_ego, d_rel, v_lead, v_rel)))
        or d_rel <= 0.0 or v_lead < 0.35 or v_rel < 0.15):
      self._reset_trend()
      return False
    if radar_ns is not None:
      if radar_ns <= 0:
        self._reset_trend()
        return False
      if self._trend_radar_ns is not None:
        dt_ns = radar_ns - self._trend_radar_ns
        if dt_ns == 0:
          return self.trend_ready  # ignore cached radar frame
        if not 0 < dt_ns <= 150_000_000:
          self._reset_trend()
          return False
    if self._trend_track_id != track_id or self._trend_frames == 0:
      self._trend_track_id = track_id
      self._trend_radar_ns = radar_ns
      self._trend_d0 = d_rel
      self._trend_last_d = d_rel
      self._trend_frames = 1
      self.trend_ready = False
      return False
    if d_rel < self._trend_last_d - 0.05 or d_rel - self._trend_last_d > 1.5:
      self._reset_trend()
      return False
    self._trend_radar_ns = radar_ns
    self._trend_last_d = d_rel
    self._trend_frames += 1
    self.trend_ready = (self._trend_frames >= 3 and (d_rel - self._trend_d0) >= 0.25)
    return self.trend_ready

  def _refresh_config(self):
    if self._cfg_cnt % 20 == 0:
      self._level = load_config()["lead_launch_level"]
      self._profile = LEAD_LAUNCH_PROFILES[self._level]
    self._cfg_cnt += 1

  def model_hesitates(self, *, v_ego: float, model_stop: bool, model_a: float, model_v, model_ns: int) -> bool:
    """The model says stop only because its accel is near zero, while its own path has been driving off for a moment and the
    lead is seen departing. Grants nothing by itself: update() and every other gate still decide.
    Call after observe_lead_trend() in the same cycle."""
    if not (0.0 <= max(v_ego, 0.0) < 0.3 and model_drives_off(model_a, model_v) and model_ns > 0):
      self._go_ns = None
      return False
    if self._go_ns is None or not 0 <= model_ns - self._go_ns[1] <= 150_000_000:
      self._go_ns = (model_ns, model_ns)
    self._go_ns = (self._go_ns[0], model_ns)
    return (model_stop and self._go_ns[1] - self._go_ns[0] >= HESITATE_CONFIRM_S * 1e9
            and (self._active or self._confirm_s > 0. or self.trend_ready))

  def release_motion(self, *, permitted, block, model_stop, hesitates, model_ns, model_a, mpc_a, observation):
    previous, self._release_sample = self._release_sample, None
    if not permitted or not self.trend_ready or model_ns <= 0:
      return None
    # Preserve the existing MPC hold path. A model-only hold can only help AFTER the stop clears.
    if block == "mpc_stop" and hesitates and 0. < mpc_a < .1:
      self._release_sample = (model_ns, observation, False)
    elif block is None and model_stop and not hesitates and model_a >= 0. and mpc_a >= LEAD_LAUNCH_MPC_MIN_A:
      self._release_sample = (model_ns, observation, True)
    if previous is None or block is not None:
      return None
    stamp, motion, model_only = previous
    if not 0 < model_ns - stamp <= 100_000_000:
      return None
    if (not model_stop and model_a > 0.) or (not model_only and hesitates):
      return motion
    return None

  def limit_hesitant(self, active: bool, a_cmd: float, *, model_hesitates: bool, model_a: float) -> tuple[bool, float]:
    """Call after update(). A launch the model hesitated on stays gentle until the model wants to go, and ends if it brakes."""
    if not active:
      self._hesitant = False
      return False, 0.0
    if model_hesitates:
      self._hesitant = True
    elif self._hesitant and model_a >= HESITATE_OVER_A:
      self._hesitant = False
    if self._hesitant:
      if not model_a > HESITATE_MIN_A:
        self.reset()
        return False, 0.0
      self._a_cmd = min(self._a_cmd, HESITATE_A_MAX)
      a_cmd = self._a_cmd
    return True, a_cmd

  def reset(self):
    self._relax_a = None
    self._hesitant = False
    self._from_stop = False
    self._rolling_speed = None
    self._radar_ns = None
    self._cached_lead = False
    self._track = None
    self._confirm_s = 0.0
    self._active = False
    self._elapsed_s = 0.0
    self._a_cmd = 0.0

  def update(self, v_ego: float, engaged: bool, sensors_valid: bool, red_light_blocking: bool,
             lead_present: bool, d_rel: float, v_lead: float, v_rel: float,
             mpc_a: float, mpc_should_stop: bool, e2e_a: float, dt: float = DT_MDL,
             op_active: bool | None = None, track_id: int = -1, p4_blocked: bool | None = None,
             radar_ns: int | None = None, ego_moving: bool = False, prior_motion: tuple[int, int, float, float, float] | None = None) -> tuple[bool, float]:
    self._refresh_config()
    p = self._profile
    if p4_blocked is None:
      p4_blocked = self.p4_radar.poll_front_blocked(op_active=engaged if op_active is None else op_active)
    self._p4_blocked = p4_blocked

    # Vision-only leads have no stable radar ID. Reject implausible range or velocity steps too.
    if self._track is not None:
      prev_id, prev_gap, prev_rel = self._track
      if (track_id != prev_id or abs(d_rel - prev_gap - prev_rel * dt) > 1.0 or abs(v_rel - prev_rel) > 2.0):
        self.reset()
        return False, 0.0
    if (not all(map(math.isfinite, (v_ego, d_rel, v_lead, v_rel, mpc_a, e2e_a, dt))) or not 0 < dt <= 0.15
        or not engaged or not sensors_valid or red_light_blocking or p4_blocked or not lead_present
        or mpc_should_stop or mpc_a < LEAD_LAUNCH_MPC_MIN_A
        or e2e_a <= LEAD_LAUNCH_E2E_ABORT or v_ego >= p["v_end"]):
      self.reset()
      return False, 0.0

    # A cached target cannot establish motion or build a larger launch ramp.
    if radar_ns is not None:
      if radar_ns <= 0 or (self._radar_ns is not None and not 0 <= radar_ns - self._radar_ns <= 150_000_000):
        self.reset()
        return False, 0.0
      self._cached_lead = self._radar_ns == radar_ns
      if self._cached_lead and not self._active:
        return False, 0.
      self._radar_ns = radar_ns
    self._track = (track_id, d_rel, v_rel)
    if not self._active:
      if (v_ego <= LEAD_LAUNCH_TRIGGER_MAX_V
          and v_lead >= p["v_lead_min"]
          and v_rel >= p["v_rel_min"]
          and d_rel >= p["d_rel_min"]):
        if not self._confirm_s:
          self._from_stop = 0 <= v_ego < 0.3
        self._confirm_s += dt
        # Even the fastest preset needs a second fresh radar observation from rest.
        # If passive pre-observation already confirmed sustained lead opening of this track, use trend_confirm_s.
        trend_ok = self.trend_ready and self._trend_track_id == track_id
        base_confirm = p.get("trend_confirm_s", p["confirm_s"]) if trend_ok else p["confirm_s"]
        minimum = max(base_confirm, 2 * dt) if radar_ns is not None and self._from_stop else base_confirm
        if self._level == 2 and self._from_stop and trend_ok and prior_motion is not None and radar_ns is not None:
          stamp, prev_id, gap, speed, rel = prior_motion
          elapsed = (radar_ns - stamp) * 1e-9
          if (prev_id == track_id and 0. < elapsed <= .1 and gap >= p["d_rel_min"] and speed >= p["v_lead_min"]
              and rel >= p["v_rel_min"] and abs(rel - v_rel) < .5 and abs(d_rel - gap - rel * elapsed) < .25):
            self._confirm_s += min(dt, elapsed)
        if self._confirm_s >= minimum:
          self._active = True
          self._elapsed_s = 0.0
          self._reset_trend()
          self._a_cmd = p["a_start"] if self._from_stop and radar_ns is not None else max(p["a_start"], e2e_a)
          return True, self._a_cmd
      else:
        self._confirm_s = 0.0
      return False, 0.0

    # When both cars halt, relative speed is near zero, so the closing-speed
    # check alone can carry an old acceleration ramp into the next departure.
    self._elapsed_s += dt
    if v_lead < 0.3 or self._elapsed_s >= LEAD_LAUNCH_MAX_DURATION_S or v_rel < -0.15 or d_rel < p["d_rel_min"] - 0.5:
      self.reset()
      return False, 0.0

    # A confirmed roll can precede 0.3 m/s. Require two increasing observations
    # and leave both the normal jerk limit and the MPC candidate intact.
    if self._from_stop and self._radar_ns is not None and v_ego < .3:
      rolling = (self._level == 2 and ego_moving and .15 <= v_ego and not self._cached_lead
                 and v_rel >= p["v_rel_min"] and v_lead >= p["v_lead_min"] and d_rel >= p["d_rel_min"]
                 and mpc_a > p["a_start"] and e2e_a > 0.)
      if rolling and self._rolling_speed is not None and v_ego > self._rolling_speed:
        self._a_cmd = min(mpc_a, p["a_max"], self._a_cmd + p["jerk"] * dt)
      else:
        self._a_cmd = p["a_start"]
      self._rolling_speed = v_ego if rolling else None
    elif not self._cached_lead:
      self._rolling_speed = None
      self._a_cmd = min(p["a_max"], self._a_cmd + p["jerk"] * dt)
    return True, self._a_cmd

  def follow_relax(self, v_ego: float, engaged: bool, red_light_blocking: bool, lead_present: bool,
                   d_rel: float, v_lead: float, v_rel: float, mpc_a: float, mpc_should_stop: bool,
                   e2e_a: float, dt: float = DT_MDL, a_lead: float = 0.0, *, single_lead_valid: bool = False) -> tuple[bool, float]:
    """Call after update() in the same cycle. Returns (active, accel floor for the lead MPC candidate).

    The result never exceeds the model's own request, the launch profile a_max, or the relaxed-gap law, and
    it is withdrawn at once (back to MPC) when the lead stops pulling away or the stop check fails."""
    p = self._profile
    off = (not self._active or not self._from_stop or not single_lead_valid
           or (self._radar_ns is not None and v_ego < .3)
           or not all(map(math.isfinite, (v_ego, d_rel, v_lead, v_rel, mpc_a, e2e_a, a_lead, dt)))
           or not 0 < dt <= 0.15 or mpc_a < LEAD_LAUNCH_MPC_MIN_A
           or not engaged or red_light_blocking or self._p4_blocked or not lead_present or mpc_should_stop
           or v_ego >= p["v_end"] or v_rel < LEAD_RELAX_MIN_VREL or v_lead < LEAD_RELAX_MIN_VLEAD
           or d_rel < LEAD_RELAX_MIN_GAP or e2e_a <= mpc_a or a_lead < LEAD_RELAX_LEAD_BRAKING)
    if not off:
      ego_stop = v_ego * LEAD_RELAX_REACTION_S + v_ego ** 2 / (2.0 * LEAD_RELAX_EGO_BRAKE)
      lead_stop = v_lead ** 2 / (2.0 * LEAD_RELAX_LEAD_BRAKE)
      off = ego_stop > d_rel + lead_stop - LEAD_RELAX_MARGIN_M
    if off:
      self._relax_a = None
      return False, mpc_a

    gap = LEAD_RELAX_STANDOFF + LEAD_RELAX_TGAP[self._level] * v_ego
    target = min(LEAD_RELAX_KP_GAP * (d_rel - gap) + LEAD_RELAX_KP_VREL * v_rel, e2e_a, p["a_max"])
    start = mpc_a if self._relax_a is None else self._relax_a
    self._relax_a = min(target, start if self._cached_lead else start + p["jerk"] * dt)
    if self._relax_a <= mpc_a:
      self._relax_a = mpc_a
      return False, mpc_a
    return True, self._relax_a
