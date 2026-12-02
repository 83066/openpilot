import time
from concurrent.futures import Future, ThreadPoolExecutor
from collections.abc import Callable
from functools import partial

from jeepney.wrappers import DBusErrorResponse
from openpilot.common.params import Params

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.tesla.ch_can_bled import SERVICE_UUID as CH_SERVICE_UUID
from openpilot.system.ui.lib.bluetooth_manager import BluetoothManager, BluetoothState, connected_with_service, known_without_service
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import ButtonActionSP, ListItemSP, ToggleActionSP
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import text_item
from openpilot.system.ui.widgets.scroller_tici import Scroller


class BluetoothLayout(Widget):
  def __init__(self):
    super().__init__()
    self._manager = BluetoothManager()
    self._executor = ThreadPoolExecutor(max_workers=1)
    self._future: Future[BluetoothState] | None = None
    self._state = BluetoothState()
    self._devices = {}
    self._rows = {}
    self._error = ""
    self._last_refresh = 0.0
    self._visible = False
    self._params = Params()
    self._peer = self._params.get("TeslaChBleDevice", return_default=True)

    self._power_action = ToggleActionSP(enabled=lambda: self._state.available and self._future is None)
    power = ListItemSP(lambda: tr("Bluetooth"), action_item=self._power_action,
                       callback=lambda: self._submit(partial(self._manager.set_power, self._power_action.get_state())))
    scan_action = ButtonActionSP(lambda: tr("Stop") if self._state.scanning else tr("Scan"),
                                 enabled=lambda: self._state.powered and self._future is None)
    scan = ListItemSP(lambda: tr("Nearby BLE devices"), action_item=scan_action,
                      callback=lambda: self._submit(self._manager.stop_scan if self._state.scanning else self._manager.start_scan))
    address = text_item(lambda: tr("Bluetooth Address"), lambda: self._state.address)
    address.set_visible(lambda: self._state.available)
    error = ListItemSP(lambda: self._error)
    error.set_visible(lambda: bool(self._error))
    unavailable = ListItemSP(lambda: tr("No Bluetooth adapter found"))
    unavailable.set_visible(lambda: not self._state.available and self._future is None)
    empty = ListItemSP(lambda: tr("Scanning...") if self._state.scanning else tr("No devices found"))
    empty.set_visible(lambda: self._state.powered and not self._devices)
    self._turn_action = ToggleActionSP(enabled=lambda: self._future is None and (bool(self._peer) or len(self._ch_devices()) == 1))
    self._turn_action.set_state(bool(self._peer))
    turn = ListItemSP(lambda: tr("CH CAN Bluetooth device"), action_item=self._turn_action,
                     description=lambda: self._peer or tr("Connect one ESP32 CH CAN device, then enable to receive CH CAN frames over Bluetooth. Takes effect on the next drive."),  # noqa: E501
                     callback=self._set_turn_peer)
    turn.set_visible(lambda: ui_state.CP is None or ui_state.CP.brand == "tesla")
    self._items = [power, address, scan, turn, error, unavailable, empty]
    self._scroller = self._child(Scroller(self._items, spacing=0, line_separator=True))

  def _submit(self, operation: Callable[[], BluetoothState]):
    self._error = ""
    self._future = self._executor.submit(operation)

  def _ch_devices(self):
    # Only a connected device exposing the ESP32's Nordic UART service: never a phone or headset that is also connected.
    return connected_with_service(self._state.devices, CH_SERVICE_UUID)

  def _set_turn_peer(self):
    ch = self._ch_devices()
    self._peer = ch[0].address if self._turn_action.get_state() and len(ch) == 1 else ""
    self._turn_action.set_state(bool(self._peer))
    self._params.put("TeslaChBleDevice", self._peer, block=True)

  def show_event(self):
    super().show_event()
    self._visible = True
    self._submit(self._manager.refresh)

  def hide_event(self):
    self._visible = False
    self._submit(self._manager.stop_scan)
    super().hide_event()

  def _update_state(self):
    super()._update_state()
    if self._future is not None and self._future.done():
      try:
        self._state = self._future.result()
      except (DBusErrorResponse, OSError, TimeoutError):
        self._error = tr("Bluetooth operation failed. Please try again.")
      self._future = None
      self._last_refresh = time.monotonic()
      self._power_action.set_state(self._state.powered)
      if self._peer and known_without_service(self._state.devices, self._peer, CH_SERVICE_UUID):
        self._peer = ""  # saved by the old picker (a phone or headset): it can never stream CH CAN
        self._turn_action.set_state(False)
        self._params.put("TeslaChBleDevice", "", block=True)
      self._update_devices()
    if self._visible and self._future is None and time.monotonic() - self._last_refresh >= 1:
      self._future = self._executor.submit(self._manager.refresh)

  def _update_devices(self):
    self._devices = {device.path: device for device in self._state.devices} if self._state.powered else {}
    for path in self._devices:
      if path in self._rows:
        continue
      action = ButtonActionSP(lambda path=path: tr("Disconnect") if self._devices[path].connected else tr("Connect"),
                              enabled=lambda: self._future is None)
      action.set_value(lambda path=path: tr("Connected") if self._devices[path].connected else
                       (f"{self._devices[path].rssi} dBm" if self._devices[path].rssi is not None else ""))
      self._rows[path] = ListItemSP(lambda path=path: self._devices[path].name,
                                    description=lambda path=path: self._devices[path].address, action_item=action,
                                    callback=lambda path=path: self._submit(partial(
                                      self._manager.set_connected, path, not self._devices[path].connected)))
    self._rows = {path: self._rows[path] for path in self._devices}
    self._scroller.set_items([*self._items, *self._rows.values()])

  def _render(self, rect):
    self._scroller.render(rect)
