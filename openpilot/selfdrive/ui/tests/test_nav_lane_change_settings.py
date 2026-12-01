import time
from unittest.mock import patch

import pyray as rl

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.system.ui.lib.application import MousePos, gui_app


def test_navigation_lane_change_toggle():
  with OpenpilotPrefix(), patch.object(gui_app, "font", return_value=rl.Font()):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla import TeslaSettings

    params = Params()
    params.put_bool("NavLaneChange", False, block=True)
    page = TeslaSettings()
    toggle = page.nav_lane_change.action_item.toggle
    assert not toggle.get_state()
    for enabled in (True, False):
      toggle._handle_mouse_release(MousePos(0, 0))
      deadline = time.monotonic() + 1
      while params.get_bool("NavLaneChange") != enabled and time.monotonic() < deadline:
        time.sleep(0.01)
      assert params.get_bool("NavLaneChange") == enabled
      assert TeslaSettings().nav_lane_change.action_item.toggle.get_state() == enabled


def test_tesla_rows_visibility():
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla import TeslaSettings
  from openpilot.selfdrive.ui.sunnypilot.tesla_settings import CAN_CHECK_KEYS
  from openpilot.selfdrive.ui.ui_state import ui_state
  with OpenpilotPrefix(), patch.object(gui_app, "font", return_value=rl.Font()):
    params = Params()
    with patch.object(ui_state, "params", params):
      page = TeslaSettings()
      assert tuple(page.sections) == ("Longitudinal", "Lateral/CAN", "Navigation", "Other")
      assert page.nav_lane_change in page.sections["Other"]
      assert page.control_profile.planner_settings in page.sections["Longitudinal"]
      assert page.byd_route_signals in page.sections["Navigation"]
      assert not params.get_bool("BydRouteLaneSignals")
      for advanced in (False, True):
        params.put_bool("ShowAdvancedControls", advanced, block=True)
        page.update_can()
        for key, item in page.can_toggles.items():
          assert item in page.sections["Lateral/CAN"]
          assert item.is_visible == (advanced or key not in CAN_CHECK_KEYS)


def test_feature_switches_persist_independently():
  with OpenpilotPrefix(), patch.object(gui_app, "font", return_value=rl.Font()):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla import TeslaSettings
    params = Params()
    page = TeslaSettings()
    assert "TeslaLaneLineCheck" not in page.can_toggles
    assert "TeslaLaneObstacleCheck" not in page.can_toggles
    for key, item in page.can_toggles.items():
      initial = params.get_bool(key)
      item.action_item.toggle._handle_mouse_release(MousePos(0, 0))
      deadline = time.monotonic() + 1
      while params.get_bool(key) == initial and time.monotonic() < deadline:
        time.sleep(0.01)
      assert params.get_bool(key) != initial
      reopened = TeslaSettings()
      assert reopened.can_toggles[key].action_item.toggle.get_state() != initial
