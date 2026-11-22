from unittest.mock import Mock

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.bluetooth import BluetoothLayout
from openpilot.system.ui.lib.bluetooth_manager import BluetoothDevice, BluetoothState


def test_turn_signal_toggle_resets_if_device_disconnected():
  page = BluetoothLayout.__new__(BluetoothLayout)
  page._state = BluetoothState(devices=(
    BluetoothDevice("/device", "ESP32", "11:22:33:44:55:66", False, None),
  ))
  page._turn_action = Mock()
  page._turn_action.get_state.return_value = True
  page._params = Mock()

  page._set_turn_peer()

  assert page._peer == ""
  page._turn_action.set_state.assert_called_once_with(False)
  page._params.put.assert_called_once_with("TeslaBleTurnSignalDevice", "", block=True)
