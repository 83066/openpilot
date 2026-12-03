from openpilot.common.realtime import DT_MDL


class AccelBoost:
  """Disabled: the e2e accel target passes through unchanged (zero bias, zero gain). Kept so imports and call sites stay stable."""
  def __init__(self, dt=DT_MDL):
    pass

  def reset(self):
    pass

  def update(self, sm, output_a_target_e2e, curve_offset):
    return output_a_target_e2e
