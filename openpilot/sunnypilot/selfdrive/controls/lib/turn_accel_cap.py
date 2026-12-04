import math

import numpy as np

from opendbc.car.interfaces import ACCEL_MAX

# Mid-turn positive accel cap (m/s^2), driven by lateral acceleration v^2 * curvature only. Steering angle and curvature
# alone are speed-blind: Dec 4 rlogs 0000003b--ee18795a08 seg 4 11:58:35.524 (193.6 deg, 2.47 m/s, k~0.08) and
# 0000003c--c7671c043b seg 2 12:28:04.060 (206.5 deg, 3.09 m/s, k~0.08) are ~0.5 m/s^2 turns the old tables pinned to 0.
TURN_STEER_ON_DEG, TURN_CURV_ON = 25.0, 0.015  # turn detection only, never a cap
TURN_LAT_ACCEL_BP, TURN_LAT_ACCEL_V = [1.2, 1.8, 2.2], [0.8, 0.1, 0.0]
TURN_EXIT_HEADROOM, TURN_EXIT_MAX = 0.25, 0.8
TURN_CAP_RELEASE_JERK = 0.8  # m/s^3 while still turning; the cap drops at once (never accelerate into a saturated turn)
TURN_CAP_STRAIGHT_RELEASE_JERK = 4.0  # m/s^3 once straightened out, so post-turn acceleration recovers promptly


def _finite(x):
  x = float(x)
  return x if math.isfinite(x) else 0.0


class TurnAccelCap:
  """Upper cap on positive accel while turning. Never raises accel or weakens braking: the planner takes min(target, cap).
  Tesla only; any other brand gets ACCEL_MAX, so the planner output equals upstream."""
  def __init__(self, CP, dt):
    self.enabled = CP.brand == "tesla"
    self.dt = dt
    self.cap = ACCEL_MAX

  def reset(self):
    self.cap = ACCEL_MAX

  def update(self, sm, reset=False):
    if reset:
      self.reset()
    if not self.enabled:
      return ACCEL_MAX

    # A non-finite input counts as 0 (no turn evidence from it), so the cap never becomes NaN.
    v_ego = _finite(sm['carState'].vEgo)
    steer_deg = abs(_finite(sm['carState'].steeringAngleDeg))
    controls = sm['controlsState']
    actual_curv = abs(_finite(controls.curvature))
    desired_curv = abs(_finite(controls.desiredCurvature))
    # Desired / model curvature lead the measured one, so a fast curve entry is capped before the car has turned in.
    max_curv = max(actual_curv, desired_curv, abs(_finite(sm['modelV2'].action.desiredCurvature)))
    lat_accel_eff = v_ego ** 2 * max_curv
    lat_state = controls.lateralControlState
    saturated = bool(getattr(getattr(lat_state, lat_state.which()), 'saturated', False))

    in_turn = steer_deg > TURN_STEER_ON_DEG or max_curv > TURN_CURV_ON or lat_accel_eff > TURN_LAT_ACCEL_BP[0]
    if not in_turn:
      target = ACCEL_MAX
    else:
      target = float(np.interp(lat_accel_eff, TURN_LAT_ACCEL_BP, TURN_LAT_ACCEL_V))
      if saturated:  # latcontrol_angle only reports saturation above 5 m/s
        target = min(target, 0.0)
      elif desired_curv < 0.7 * actual_curv and steer_deg < 55. and lat_accel_eff < 1.5:
        target = min(target + TURN_EXIT_HEADROOM, TURN_EXIT_MAX)  # unwinding: modest exit headroom

    # Tightens at once; releases smoothly while turning and quickly once straightened out.
    release_jerk = TURN_CAP_RELEASE_JERK if in_turn else TURN_CAP_STRAIGHT_RELEASE_JERK
    self.cap = float(min(target, self.cap + release_jerk * self.dt))
    return self.cap
