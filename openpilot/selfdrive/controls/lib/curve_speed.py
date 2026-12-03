import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

MAX_LAT_ACCEL = 2.8
MAX_ACCEL_OFFSET = 0.5
MAX_OFFSET_JERK = 0.5
LOOKAHEAD_TIME = 6.0

# Mid-turn positive accel cap (m/s^2), strictest of wheel angle / curvature / lateral accel (C3 logs: -113 deg and +76.5 deg turns).
TURN_STEER_BP, TURN_CURV_BP, TURN_CAP_V = [25., 45., 60., 80.], [0.015, 0.025, 0.035, 0.05], [0.8, 0.35, 0.05, 0.0]
TURN_LAT_ACCEL_BP, TURN_LAT_ACCEL_V = [1.2, 1.8, 2.2], [0.8, 0.1, 0.0]
TURN_EXIT_HEADROOM, TURN_EXIT_MAX = 0.25, 0.8
TURN_LAUNCH_BP, TURN_LAUNCH_V = [1.0, 2.5], [0.5, 0.0]  # from-stop floor so a junction turn can still pull away
TURN_CAP_RELEASE_JERK = 0.8  # m/s^3 while still turning; the cap drops at once (never accelerate into a saturated turn)
TURN_CAP_STRAIGHT_RELEASE_JERK = 4.0  # m/s^3 once straightened out, so post-turn acceleration recovers promptly


class CurveSpeed:
  def __init__(self, dt):
    self.dt = dt
    self.accel_offset = 0.0

  def reset(self):
    self.accel_offset = 0.0

  def update(self, model, roll):
    target = 0.0
    for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
      # lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * (roll + predicted_roll)
      lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll
      if t < LOOKAHEAD_TIME and abs(lat_accel) >= MAX_LAT_ACCEL:
        target = -MAX_ACCEL_OFFSET
        break
    max_step = MAX_OFFSET_JERK * self.dt
    self.accel_offset = float(np.clip(target, self.accel_offset - max_step, self.accel_offset + max_step))
    return self.accel_offset


class TurnAccelCap:
  """Upper cap on positive accel while turning. Never raises accel or weakens braking: the planner takes min(target, cap)."""
  def __init__(self, dt):
    self.dt = dt
    self.cap = ACCEL_MAX

  def reset(self):
    self.cap = ACCEL_MAX

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    steer_deg = abs(sm['carState'].steeringAngleDeg)
    controls = sm['controlsState']
    actual_curv = abs(controls.curvature)
    max_curv = max(actual_curv, abs(controls.desiredCurvature), abs(sm['modelV2'].action.desiredCurvature))
    lat_accel = v_ego ** 2 * actual_curv
    lat_state = controls.lateralControlState
    saturated = bool(getattr(getattr(lat_state, lat_state.which()), 'saturated', False))

    in_turn = steer_deg > TURN_STEER_BP[0] or max_curv > TURN_CURV_BP[0] or lat_accel > TURN_LAT_ACCEL_BP[0]
    if not in_turn:
      target = ACCEL_MAX
    else:
      target = min(np.interp(steer_deg, TURN_STEER_BP, TURN_CAP_V), np.interp(max_curv, TURN_CURV_BP, TURN_CAP_V),
                   np.interp(lat_accel, TURN_LAT_ACCEL_BP, TURN_LAT_ACCEL_V))
      if saturated:
        target = min(target, 0.0)
      elif abs(controls.desiredCurvature) < 0.7 * actual_curv and steer_deg < 55. and lat_accel < 1.5:
        target = min(target + TURN_EXIT_HEADROOM, TURN_EXIT_MAX)  # unwinding: modest exit headroom
    if not (in_turn and saturated):
      target = max(target, np.interp(v_ego, TURN_LAUNCH_BP, TURN_LAUNCH_V))

    # Tightens at once; releases smoothly while turning and quickly once straightened out.
    release_jerk = TURN_CAP_RELEASE_JERK if in_turn else TURN_CAP_STRAIGHT_RELEASE_JERK
    self.cap = float(min(target, self.cap + release_jerk * self.dt))
    return self.cap
