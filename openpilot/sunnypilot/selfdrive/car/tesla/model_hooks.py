"""Tesla modeld hooks (see modeld_v2/brand_hooks.py): CH data from a fresh carStateSP only tightens the model loop."""
import math

from openpilot.sunnypilot.modeld_v2.brand_hooks import ModelBrandHooks


def ch_obstacle_avoid(gate) -> bool:
  """Tesla CH reports an active side-obstacle offset (visual-debug offset side, or a planner offset >= 0.15 m); gate may be None."""
  return bool(gate is not None and gate.chEnabled and
              ((gate.visualDebugFresh and gate.offsetSide != 0) or
               (gate.status2Fresh and abs(gate.ppOffsetDesiredM) >= 0.15)))


class TeslaModelHooks(ModelBrandHooks):
  relc_minimum_speed = 0.

  def __init__(self, CP):
    super().__init__(CP)
    # Phone action clip: 350 deg steering-wheel angle keeps low-speed turns inside the Model Y 360 deg EPAS limit.
    self.phone_max_curvature = (math.radians(350.0 / CP.steerRatio) / CP.wheelbase
                                if CP.wheelbase > 0 and CP.steerRatio > 0 else None)

  def obstacle_avoid(self, sm) -> bool:
    return ch_obstacle_avoid(sm['carStateSP'].teslaLaneGate if sm.all_checks(['carStateSP']) else None)

  def suppress_lane_turn(self, sm, nav_flags: int) -> bool:
    # Phone nav model already steers a nav-owned turn signal; a LaneTurnDesire on top would double the turn. Driver blinkers unaffected.
    return (nav_flags & 12) == 12 and sm.all_checks(['carStateSP']) and sm['carStateSP'].teslaLaneGate.navOwned
