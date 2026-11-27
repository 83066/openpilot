"""Tesla CH 0x5D9 mux 4 comfort cap on the planner's output acceleration (TeslaChLongAssist, needs TeslaChCan).

Strictly conservative: limit_accel() returns min(base_a_target, cap), so it never adds acceleration and never weakens
stronger braking. 0x5D9 mux 4 repeats at only ~1 Hz, so the cap moves at a bounded jerk instead of stepping on each update.
"""
import math

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL

PARAMS_PERIOD_S = 1.0
DOWN_JERK = UP_JERK = RELEASE_JERK = 0.5  # m/s^3
CLOSING_VX_REL = -1.0  # m/s: only a lead closing faster than this triggers the early decel
MIN_CLOSING_DECEL, MAX_CLOSING_DECEL = -0.15, -1.0  # m/s^2: ignore tiny caps; the comfort cap never brakes harder
COMPRESSION_GAP_M, COMPRESSION_VX_REL = 12.0, -0.5
SIDE_TARGET_M, SIDE_CAP = 10.0, 0.3
OFFSET_M = 0.15


def comfort_cap(gate, v_ego: float) -> float:
  """Raw cap from one fresh 0x5D9 mux 4 / 0x389 snapshot (ACCEL_MAX: no limit)."""
  cap = ACCEL_MAX
  lead_dx, vx_rel, vx_valid = gate.leadTargetDx, gate.leadTargetVxRel, gate.leadTargetVxRelValid
  if lead_dx > 0.0 and vx_valid and vx_rel < CLOSING_VX_REL:
    # Constant decel that matches the lead's speed a comfort margin before it.
    d_eff = max(lead_dx - max(8.0, v_ego * 0.8), 4.0)
    a_kin = -(vx_rel ** 2) / (2.0 * d_eff)
    if a_kin < MIN_CLOSING_DECEL:
      cap = min(cap, max(MAX_CLOSING_DECEL, a_kin))
  second_dx = gate.secondLeadTargetDx
  if lead_dx > 0.0 and lead_dx < second_dx < lead_dx + COMPRESSION_GAP_M and vx_valid and vx_rel < COMPRESSION_VX_REL:
    cap = min(cap, 0.0)  # traffic bunching ahead of a closing lead: stop adding speed
  offset_side = gate.offsetSide if gate.visualDebugFresh else 0  # a stale 0x24A keeps its last offsetSide readable
  if ((0.0 < gate.leftLaneTargetDx < SIDE_TARGET_M and offset_side in (2, 3)) or
      (0.0 < gate.rightLaneTargetDx < SIDE_TARGET_M and offset_side in (1, 3)) or
      (gate.status2Fresh and abs(gate.ppOffsetDesiredM) >= OFFSET_M)):
    cap = min(cap, SIDE_CAP)  # a close side target or a path offset: keep acceleration gentle
  return cap


class TeslaChLongitudinalAssist:
  def __init__(self, brand: str, dt: float = DT_MDL, params=None):
    self.tesla = brand == "tesla"
    self.dt = dt
    self.params = params
    self.enabled = False
    self.frame = -1
    self.accel_cap = ACCEL_MAX
    self.raw_cap = ACCEL_MAX
    self.active = False

  def update_params(self) -> None:
    if not self.tesla:
      return
    self.frame += 1
    if self.frame % max(1, round(PARAMS_PERIOD_S / self.dt)) == 0:
      if self.params is None:
        self.params = Params()
      self.enabled = self.params.get_bool("TeslaChLongAssist")

  def limit_accel(self, sm, v_ego: float, base_a_target: float, reset: bool = False) -> float:
    if not self.tesla or not (math.isfinite(v_ego) and math.isfinite(base_a_target)):
      return base_a_target  # never let a NaN / inf input poison the jerk-limited cap
    if reset:
      self.accel_cap, self.raw_cap, self.active = ACCEL_MAX, ACCEL_MAX, False
      return base_a_target
    gate = sm['carStateSP'].teslaLaneGate
    # alive: carStateSP keeps its last carLogMux4Fresh if card stops publishing
    self.active = bool(self.enabled and sm.seen['carStateSP'] and sm.valid['carStateSP'] and sm.alive['carStateSP'] and
                       gate.chEnabled and gate.carLogMux4Fresh)
    if not self.active:
      self.raw_cap = ACCEL_MAX
      self.accel_cap = min(ACCEL_MAX, self.accel_cap + RELEASE_JERK * self.dt)  # an active cap releases smoothly, never steps
      return min(base_a_target, self.accel_cap)

    self.raw_cap = comfort_cap(gate, v_ego)
    if self.raw_cap < self.accel_cap:
      # A cap above the live target does not bind; start the descent there so it bites without a step or a delay.
      self.accel_cap = min(self.accel_cap, max(base_a_target, self.raw_cap))
      self.accel_cap = max(self.raw_cap, self.accel_cap - DOWN_JERK * self.dt)
    else:
      self.accel_cap = min(self.raw_cap, self.accel_cap + UP_JERK * self.dt)
    return min(base_a_target, self.accel_cap)
