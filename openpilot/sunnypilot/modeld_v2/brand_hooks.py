"""Brand-specific modeld behavior behind one object. The model loops (selfdrive/modeld/modeld.py, modeld_v2/modeld.py) call
these hooks and never check CP.brand or import brand modules (docs/sp-npu/feature-standard.md). The base class is upstream
behavior; a brand subclass may only tighten it."""
from openpilot.sunnypilot.selfdrive.controls.lib.relc import MIN_SPEED as RELC_MIN_SPEED


class ModelBrandHooks:
  phone_max_curvature: float | None = None  # clip on the phone model's curvature action; None: no clip
  relc_minimum_speed: float = RELC_MIN_SPEED  # RoadEdgeLaneChangeController minimum_speed

  def __init__(self, CP):
    self.CP = CP

  def obstacle_avoid(self, sm) -> bool:
    """A brand side-obstacle signal that makes Blendful yield its centering this frame."""
    return False

  def suppress_lane_turn(self, sm, nav_flags: int) -> bool:
    """Suppress a LaneTurnDesire because the phone nav model already steers this turn."""
    return False


def model_brand_hooks(CP) -> ModelBrandHooks:
  if CP.brand == 'tesla':
    from openpilot.sunnypilot.selfdrive.car.tesla.model_hooks import TeslaModelHooks
    return TeslaModelHooks(CP)
  return ModelBrandHooks(CP)
