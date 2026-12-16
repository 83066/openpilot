"""Onroad GPU (chestnut) icon follows the model that is driving right now: FAILED after a fallback to the small model,
ACTIVE again once modeld has switched back by itself (sunnypilot/modeld_v2/chestnut_recovery)."""
import unittest
from types import SimpleNamespace


class FakeUI:
  def __init__(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    self.jetlink_view = None
    self.usb_unknown = True
    self.started = True
    self.chestnut_present = True
    self.chestnut_compiled = True
    self.chestnut_loading = False
    self.chestnut_active = True
    self.chestnut_state = ChestnutState.LOADING
    self.big = True
    self.alive = True

  @property
  def sm(self):
    ui = self
    class SM:
      alive = {"modelV2": ui.alive}
      def __getitem__(self, name):
        return {"deviceState": SimpleNamespace(chestnutPresent=True), "modelV2": SimpleNamespace(big=ui.big)}[name]
    return SM()

  def received_since_started(self, name):
    return True


class TestChestnutLiveState(unittest.TestCase):
  def step(self, ui):
    from openpilot.selfdrive.ui.ui_state import UIState
    UIState._update_chestnut_state(ui)
    return ui.chestnut_state

  def test_failed_then_recovered_shows_active_again(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    ui = FakeUI()
    self.assertEqual(self.step(ui), ChestnutState.ACTIVE)
    ui.big, ui.chestnut_active = False, False          # fell back to the small model
    self.assertEqual(self.step(ui), ChestnutState.FAILED)
    ui.big = True                                      # modeld back on the big model, param not re-read yet
    self.assertEqual(self.step(ui), ChestnutState.FAILED)
    ui.chestnut_active = True                          # next params pass (5 Hz)
    self.assertEqual(self.step(ui), ChestnutState.ACTIVE)

  def test_small_model_or_dead_modeld_is_failed(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    ui = FakeUI()
    ui.alive = False
    self.assertEqual(self.step(ui), ChestnutState.FAILED)


if __name__ == "__main__":
  unittest.main()
