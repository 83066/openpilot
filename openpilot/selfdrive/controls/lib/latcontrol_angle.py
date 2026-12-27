import math

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.latcontrol import LatControl

# TODO This is speed dependent
STEER_ANGLE_SATURATION_THRESHOLD = 2.5  # Degrees


class TurnExit:
  """Briefly reduce a residual same-side request while the driver unwinds a large city turn."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.peak = self.previous = self.remaining = self.relief = self.window = 0.

  def update(self, angle, request, speed, pressed, dt, signalling=False, *, torque):
    if (not all(map(math.isfinite, (angle, request, speed, dt, torque))) or not 0 < dt <= .11
        or not 3. <= speed <= 13. or angle * request <= 0 or angle * self.previous < 0):
      self.reset()
      return request
    self.window = max(0., self.window - dt)
    if abs(angle) >= 35.:
      self.peak = angle if not self.window or abs(angle) > abs(self.peak) else self.peak
      self.window = 1.2
    if signalling:
      # Remember the approach angle, but never modify a request under a turn signal.
      self.previous = angle
      self.remaining = self.relief = 0.
      return request
    if pressed and angle * torque >= 0:
      self.remaining = 0.
    elif (self.window and self.peak * angle > 0 and pressed and angle * torque < 0
          and abs(angle) < abs(self.previous) and abs(angle) < abs(self.peak) - 10.):
      self.remaining = .5
    self.previous = angle
    self.remaining = max(0., self.remaining - dt)
    # No added steering, no sign change, never demand less turn than measured.
    excess = max(0., abs(request) - abs(angle) - 3.)
    target = min(4., excess) if self.remaining and abs(request) < 30. else 0.
    self.relief = min(excess, max(self.relief - 8.*dt, min(target, self.relief + 8.*dt)))
    return request - math.copysign(self.relief, request)


class LatControlAngle(LatControl):
  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    self.turn_exit = TurnExit() if CP.brand == "tesla" else None
    self.sat_check_min_speed = 5.
    self.use_steer_limited_by_safety = CP.brand in ("tesla", "hyundai")

  def reset(self):
    super().reset()
    if self.turn_exit is not None:
      self.turn_exit.reset()

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    angle_log = log.ControlsState.LateralAngleState.new_message()

    if not active:
      angle_log.active = False
      angle_steers_des = float(CS.steeringAngleDeg)
    else:
      angle_log.active = True
      angle_steers_des = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
      angle_steers_des += params.angleOffsetDeg

    if self.turn_exit is not None:
      if not active or not CS.canValid or CS.leftBlindspot or CS.rightBlindspot or (CS.leftBlinker and CS.rightBlinker):
        self.turn_exit.reset()
      else:
        angle_steers_des = self.turn_exit.update(CS.steeringAngleDeg, angle_steers_des, CS.vEgo, CS.steeringPressed, self.dt,
                                                CS.leftBlinker or CS.rightBlinker, torque=CS.steeringTorque)

    if self.use_steer_limited_by_safety:
      # these cars' carcontrollers calculate max lateral accel and jerk, so we can rely on carOutput for saturation
      angle_control_saturated = steer_limited_by_safety
    else:
      # for cars which use a method of limiting torque such as a torque signal (Nissan and Toyota)
      # or relying on EPS (Ford Q3), carOutput does not capture maxing out torque  # TODO: this can be improved
      angle_control_saturated = abs(angle_steers_des - CS.steeringAngleDeg) > STEER_ANGLE_SATURATION_THRESHOLD
    angle_log.saturated = bool(self._check_saturation(angle_control_saturated, CS, False, curvature_limited))
    angle_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    angle_log.steeringAngleDesiredDeg = angle_steers_des
    return 0, float(angle_steers_des), angle_log
