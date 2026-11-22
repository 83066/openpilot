import time
from unittest.mock import patch

import pyray as rl

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.system.ui.lib.application import MousePos, gui_app


def test_navigation_lane_change_toggle():
  with OpenpilotPrefix(), patch.object(gui_app, "font", return_value=rl.Font()):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.lane_change_settings import LaneChangeSettingsLayout

    params = Params()
    params.put_bool("NavLaneChange", False, block=True)
    page = LaneChangeSettingsLayout(lambda: None)
    toggle = page._nav_lane_change.action_item.toggle
    assert not toggle.get_state()
    for enabled in (True, False):
      toggle._handle_mouse_release(MousePos(0, 0))
      deadline = time.monotonic() + 1
      while params.get_bool("NavLaneChange") != enabled and time.monotonic() < deadline:
        time.sleep(0.01)
      assert params.get_bool("NavLaneChange") == enabled
      assert LaneChangeSettingsLayout(lambda: None)._nav_lane_change.action_item.toggle.get_state() == enabled


def test_tesla_rows_visibility():
  from types import SimpleNamespace
  with OpenpilotPrefix(), patch.object(gui_app, "font", return_value=rl.Font()):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts import lane_change_settings as mod
    from openpilot.selfdrive.ui.ui_state import ui_state
    page = mod.LaneChangeSettingsLayout(lambda: None)
    assert "SmartCruiseControlVision" not in page._feature_toggles
    params = Params()
    for cp, advanced, can_shown, tesla_shown in ((None, True, False, True), (SimpleNamespace(brand="toyota"), True, False, False),
                                                 (SimpleNamespace(brand="tesla"), False, False, True),
                                                 (SimpleNamespace(brand="tesla"), True, True, True)):
      params.put_bool("ShowAdvancedControls", advanced, block=True)
      with patch.object(ui_state, "CP", cp), patch.object(ui_state, "params", params), patch.object(mod, "has_bsm", return_value=False):
        page._update_toggles()
      for key, item in page._feature_toggles.items():
        expected = can_shown if key in mod.CAN_CHECK_KEYS else tesla_shown
        assert item.is_visible == expected, (key, cp, advanced)
        assert page._separators[item].is_visible == expected


def test_feature_switches_persist_independently():
  with OpenpilotPrefix(), patch.object(gui_app, "font", return_value=rl.Font()):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.lane_change_settings import LaneChangeSettingsLayout
    params = Params()
    page = LaneChangeSettingsLayout(lambda: None)
    assert "TeslaLaneLineCheck" not in page._feature_toggles
    assert "TeslaLaneObstacleCheck" not in page._feature_toggles
    for key, item in page._feature_toggles.items():
      initial = params.get_bool(key)
      item.action_item.toggle._handle_mouse_release(MousePos(0, 0))
      deadline = time.monotonic() + 1
      while params.get_bool(key) == initial and time.monotonic() < deadline:
        time.sleep(0.01)
      assert params.get_bool(key) != initial
      reopened = LaneChangeSettingsLayout(lambda: None)
      assert reopened._feature_toggles[key].action_item.toggle.get_state() != initial
