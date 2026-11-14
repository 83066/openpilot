"""Run the real Bluetooth widgets with a fake radio and export a screenshot.

BIG=1 SCALE=1 python openpilot/selfdrive/ui/tests/bluetooth_ui_smoke.py /tmp/bluetooth.png
"""
import sys
import time
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import pyray as rl

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.bluetooth import BluetoothLayout
from openpilot.system.ui.lib.application import FontWeight, MouseEvent, MousePos, gui_app
from openpilot.system.ui.lib.bluetooth_manager import BluetoothDevice, BluetoothState
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations, multilang


def main():
  output = Path(sys.argv[1])
  multilang._language = "zh-CHS"
  multilang._translations, multilang._plurals = load_translations(TRANSLATIONS_DIR.joinpath("app_zh-CHS.po"))
  gui_app.init_window("C3 Bluetooth UI check")
  rl.set_window_state(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  page = BluetoothLayout()
  state = BluetoothState(True, True, "39:90:21:64:07:00", False, (
    BluetoothDevice("/org/bluez/hci0/dev_01", "TESLA-PARTY-BLE", "11:22:33:44:55:66", False, -52),
    BluetoothDevice("/org/bluez/hci0/dev_02", "BLE sensor", "22:33:44:55:66:77", False, None),
  ))

  def update(**changes):
    nonlocal state
    time.sleep(0.03)
    state = replace(state, **changes)
    return state

  radio = Mock()
  radio.refresh.side_effect = lambda: state
  radio.start_scan.side_effect = lambda: update(scanning=True)
  radio.stop_scan.side_effect = lambda: update(scanning=False)
  radio.set_power.side_effect = lambda powered: update(powered=powered, scanning=False)
  radio.set_connected.side_effect = lambda path, connected: update(scanning=False, devices=tuple(
    replace(device, connected=connected) if device.path == path else device for device in state.devices))
  page._manager = radio
  page.show_event()

  def frame(events=()):
    gui_app._mouse_events = list(events)
    rl.begin_drawing()
    rl.clear_background(rl.Color(10, 10, 10, 255))
    rl.draw_text_ex(gui_app.font(FontWeight.MEDIUM), "设置", rl.Vector2(90, 90), 65, 0, rl.WHITE)
    rl.draw_rectangle_rounded(rl.Rectangle(40, 300, 420, 110), .2, 5, rl.Color(41, 41, 41, 255))
    rl.draw_text_ex(gui_app.font(FontWeight.MEDIUM), "蓝牙", rl.Vector2(90, 322), 55, 0, rl.WHITE)
    page.render(rl.Rectangle(550, 25, 1560, 1030))
    rl.end_drawing()

  def settle():
    deadline = time.monotonic() + 3
    while page._future is not None:
      assert time.monotonic() < deadline, "UI action did not finish"
      frame()
    frame()

  def click(rect):
    pos = MousePos(rect.x + rect.width / 2, rect.y + rect.height / 2)
    frame((MouseEvent(pos, 0, True, False, True, time.monotonic()),))
    frame((MouseEvent(pos, 0, False, True, False, time.monotonic()),))
    frame()
    settle()

  settle()
  click(page._items[2].action_item._button.rect)
  assert state.scanning
  click(page._rows[state.devices[0].path].action_item._button.rect)
  assert state.devices[0].connected
  radio.set_connected.assert_called_once_with(state.devices[0].path, True)
  image = rl.load_image_from_screen()
  assert rl.export_image(image, str(output))
  rl.unload_image(image)
  original_scroll = page._scroller.scroll_panel
  update(devices=(state.devices[0],))
  page._submit(radio.refresh)
  settle()
  assert len(page._rows) == 1 and page._scroller.scroll_panel is original_scroll
  click(page._power_action.toggle.rect)
  assert not state.powered and not page._rows
  click(page._power_action.toggle.rect)
  assert state.powered
  radio.set_connected.side_effect = TimeoutError("device unavailable")
  click(page._rows[state.devices[0].path].action_item._button.rect)
  assert page._error
  image = rl.load_image_from_screen()
  assert rl.export_image(image, str(output.with_name(output.stem + "-error.png")))
  rl.unload_image(image)
  page.hide_event()
  page._future.result(timeout=3)
  assert not state.scanning
  page._executor.shutdown()
  gui_app.close()
  print("UI_POWER_SCAN_CONNECT_ERROR_AND_HIDE_OK")


if __name__ == "__main__":
  main()
