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
