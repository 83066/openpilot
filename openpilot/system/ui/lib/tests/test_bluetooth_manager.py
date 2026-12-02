from unittest.mock import patch

from openpilot.system.ui.lib.bluetooth_manager import ADAPTER, DEVICE, BluetoothManager, connected_with_service

NUS = "6e400001-b5a3-f393-e0a9-e50e54dccaec"


def device(alias, address, connected, uuids=None):
  props = {"Adapter": ("o", "/org/bluez/hci0"), "Alias": ("s", alias), "Address": ("s", address), "Connected": ("b", connected)}
  if uuids is not None:
    props["UUIDs"] = ("as", uuids)
  return {DEVICE: props}


def test_refresh_reports_service_uuids_and_picks_only_the_ch_device():
  objects = {
    "/org/bluez/hci0": {ADAPTER: {"Powered": ("b", True), "Address": ("s", "00:11:22:33:44:55")}},
    "/org/bluez/hci0/dev_phone": device("Phone", "AA:AA:AA:AA:AA:AA", True, ["0000110a-0000-1000-8000-00805f9b34fb"]),
    "/org/bluez/hci0/dev_esp32": device("ESP32", "BB:BB:BB:BB:BB:BB", True, [NUS.upper()]),
    "/org/bluez/hci0/dev_old": device("Old", "CC:CC:CC:CC:CC:CC", False, [NUS]),
    "/org/bluez/hci0/dev_bare": device("Bare", "DD:DD:DD:DD:DD:DD", True),
  }
  with patch.object(BluetoothManager, "_objects", return_value=objects):
    state = BluetoothManager().refresh()
  assert {d.address: d.uuids for d in state.devices}["BB:BB:BB:BB:BB:BB"] == (NUS,)
  assert not any(d.services_resolved for d in state.devices)  # no ServicesResolved property reported here
  # A connected phone or headset must never be stored as the CH CAN peer; a disconnected ESP32 is not usable yet.
  assert [d.address for d in connected_with_service(state.devices, NUS)] == ["BB:BB:BB:BB:BB:BB"]


def test_start_notify_error_reply_raises_instead_of_waiting_forever():
  # jeepney returns D-Bus error replies without raising: a rejected StartNotify must end the link so ch_can_bled retries.
  from collections import deque
  from contextlib import nullcontext
  from types import SimpleNamespace

  import pytest
  from jeepney.low_level import HeaderFields, MessageType
  from jeepney.wrappers import DBusErrorResponse

  from openpilot.system.ui.lib import bluetooth_manager

  peer, service, char = "/org/bluez/hci0/dev_esp32", "/org/bluez/hci0/dev_esp32/service0010", "/org/bluez/hci0/dev_esp32/service0010/char0011"
  tx = "6e400003-b5a3-f393-e0a9-e50e54dccaec"
  objects = {
    "/org/bluez/hci0": {ADAPTER: {"Powered": ("b", True), "Address": ("s", "00:11:22:33:44:55")}},
    peer: {DEVICE: {**device("ESP32", "BB:BB:BB:BB:BB:BB", True, [NUS])[DEVICE], "ServicesResolved": ("b", True)}},
    service: {"org.bluez.GattService1": {"Device": ("o", peer), "UUID": ("s", NUS)}},
    char: {"org.bluez.GattCharacteristic1": {"Service": ("o", service), "UUID": ("s", tx), "Flags": ("as", ["notify"])}},
  }

  def reply(error=False):
    fields = {HeaderFields.error_name: "org.bluez.Error.NotPermitted"} if error else {}
    return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.error if error else MessageType.method_return, fields=fields),
                           body=("Notify not permitted",) if error else ())

  class Monitor:
    def __enter__(self):
      return self

    def __exit__(self, *args):
      return False

    def send_and_get_reply(self, message, timeout=None):
      return reply(error=message.header.fields[HeaderFields.member] == "StartNotify")

    def filter(self, rule, bufsize=1):
      return nullcontext(deque())

    def recv_messages(self, timeout=None):
      raise TimeoutError

  with (patch.object(BluetoothManager, "_objects", return_value=objects),
        patch.object(bluetooth_manager, "open_dbus_connection", return_value=Monitor())):
    with pytest.raises(DBusErrorResponse):
      next(BluetoothManager().notifications("BB:BB:BB:BB:BB:BB", NUS, tx, seconds=0.3))


def test_saved_peer_known_without_the_service_is_flagged():
  from openpilot.system.ui.lib.bluetooth_manager import BluetoothDevice, known_without_service
  other = "0000110a-0000-1000-8000-00805f9b34fb"
  devices = (BluetoothDevice("/p", "Phone", "AA:AA:AA:AA:AA:AA", True, None, (other,), True),
             BluetoothDevice("/e", "ESP32", "BB:BB:BB:BB:BB:BB", True, None, (NUS,), True),
             BluetoothDevice("/u", "New", "CC:CC:CC:CC:CC:CC", False, None, ()),
             # BlueZ exposes advertised UUIDs before GATT discovery finishes: a partial list proves nothing yet.
             BluetoothDevice("/x", "ESP32-2", "EE:EE:EE:EE:EE:EE", True, None, (other,), False))
  # A phone saved by the old "first connected device" picker is cleared; an ESP32 or an unresolved device stays.
  assert known_without_service(devices, "aa:aa:aa:aa:aa:aa", NUS)
  for address in ("BB:BB:BB:BB:BB:BB", "CC:CC:CC:CC:CC:CC", "DD:DD:DD:DD:DD:DD", "EE:EE:EE:EE:EE:EE"):
    assert not known_without_service(devices, address, NUS), address
