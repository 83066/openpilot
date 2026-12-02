import re
import time
from dataclasses import dataclass
from functools import cached_property

from jeepney import DBusAddress, new_method_call
from jeepney.bus_messages import MatchRule, message_bus
from jeepney.io.blocking import open_dbus_connection
from jeepney.low_level import HeaderFields
from jeepney.wrappers import Properties, unwrap_msg  # jeepney returns D-Bus error replies; unwrap_msg raises them

BLUEZ = "org.bluez"
ADAPTER = "org.bluez.Adapter1"
DEVICE = "org.bluez.Device1"


@dataclass(frozen=True)
class BluetoothDevice:
  path: str
  name: str
  address: str
  connected: bool
  rssi: int | None
  uuids: tuple[str, ...] = ()  # lowercase service UUIDs BlueZ knows for the device
  services_resolved: bool = False  # GATT discovery finished: uuids is complete, not only what was advertised


@dataclass(frozen=True)
class BluetoothState:
  available: bool = False
  powered: bool = False
  address: str = ""
  scanning: bool = False
  devices: tuple[BluetoothDevice, ...] = ()


def connected_with_service(devices, service_uuid: str) -> list[BluetoothDevice]:
  return [d for d in devices if d.connected and service_uuid.lower() in d.uuids]


def known_without_service(devices, address: str, service_uuid: str) -> bool:
  """BlueZ finished this device's service discovery and the given service is not among them (anything less proves nothing)."""
  return any(d.address.upper() == address.upper() and d.services_resolved and service_uuid.lower() not in d.uuids for d in devices)


class BluetoothManager:
  def __init__(self):
    self._adapter_path = ""
    self._scanning = False

  @cached_property
  def _bus(self):
    return open_dbus_connection(bus="SYSTEM")

  def _objects(self):
    return unwrap_msg(self._bus.send_and_get_reply(new_method_call(
      DBusAddress("/", bus_name=BLUEZ, interface="org.freedesktop.DBus.ObjectManager"), "GetManagedObjects"), timeout=10))[0]

  def refresh(self) -> BluetoothState:
    objects = self._objects()
    adapters = sorted(path for path, interfaces in objects.items() if ADAPTER in interfaces)
    if not adapters:
      self._adapter_path = ""
      self._scanning = False
      return BluetoothState()
    self._adapter_path = adapters[0]
    props = objects[self._adapter_path][ADAPTER]
    powered = props["Powered"][1]
    if not powered:
      self._scanning = False
    devices = []
    for path, interfaces in objects.items():
      if DEVICE not in interfaces:
        continue
      device = interfaces[DEVICE]
      if device["Adapter"][1] != self._adapter_path:
        continue
      devices.append(BluetoothDevice(path, device["Alias"][1], device["Address"][1], device["Connected"][1],
                                     device.get("RSSI", ("n", None))[1],
                                     tuple(uuid.lower() for uuid in device.get("UUIDs", ("as", []))[1]),
                                     bool(device.get("ServicesResolved", ("b", False))[1])))
    devices.sort(key=lambda device: (not device.connected, device.name.casefold(), device.address))
    return BluetoothState(True, powered, props["Address"][1], self._scanning, tuple(devices))

  def set_power(self, powered: bool) -> BluetoothState:
    if not powered and self._scanning:
      self.stop_scan()
    adapter = DBusAddress(self._adapter_path, bus_name=BLUEZ, interface=ADAPTER)
    unwrap_msg(self._bus.send_and_get_reply(Properties(adapter).set("Powered", "b", powered), timeout=10))
    return self.refresh()

  def start_scan(self) -> BluetoothState:
    adapter = DBusAddress(self._adapter_path, bus_name=BLUEZ, interface=ADAPTER)
    unwrap_msg(self._bus.send_and_get_reply(new_method_call(adapter, "SetDiscoveryFilter", "a{sv}", ({"Transport": ("s", "le")},)), timeout=10))
    unwrap_msg(self._bus.send_and_get_reply(new_method_call(adapter, "StartDiscovery"), timeout=10))
    self._scanning = True
    return self.refresh()

  def stop_scan(self) -> BluetoothState:
    # Discovery sessions belong to each D-Bus client; leave other clients' scans alone.
    if self._scanning:
      adapter = DBusAddress(self._adapter_path, bus_name=BLUEZ, interface=ADAPTER)
      unwrap_msg(self._bus.send_and_get_reply(new_method_call(adapter, "StopDiscovery"), timeout=10))
      self._scanning = False
    return self.refresh()

  def set_connected(self, path: str, connected: bool) -> BluetoothState:
    if connected and self._scanning:
      self.stop_scan()
    device = DBusAddress(path, bus_name=BLUEZ, interface=DEVICE)
    unwrap_msg(self._bus.send_and_get_reply(new_method_call(device, "Connect" if connected else "Disconnect"), timeout=25))
    return self.refresh()

  def notifications(self, address: str, service_uuid: str, characteristic_uuid: str, seconds: float | None = None):
    if re.fullmatch(r"[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}", address) is None:
      raise ValueError("An explicit BLE peer address is required")
    state = self.refresh()
    if not state.powered:
      raise ConnectionError("Bluetooth is not powered")
    deadline = time.monotonic() + 10
    try:
      while True:
        objects = self._objects()
        paths = [path for path, interfaces in objects.items() if DEVICE in interfaces and
                 interfaces[DEVICE]["Address"][1].upper() == address.upper() and
                 interfaces[DEVICE]["Adapter"][1] == self._adapter_path]
        if paths:
          break
        if time.monotonic() >= deadline:
          raise TimeoutError("The selected BLE peer was not found")
        if not self._scanning:
          self.start_scan()
        time.sleep(.1)
    finally:
      if self._scanning:
        self.stop_scan()
    peer = paths[0]
    props = objects[peer][DEVICE]
    if not props["Connected"][1]:
      self.set_connected(peer, True)
    deadline = time.monotonic() + 10
    while True:
      objects = self._objects()
      if objects[peer][DEVICE]["ServicesResolved"][1]:
        break
      if time.monotonic() >= deadline:
        raise TimeoutError("BLE GATT service discovery did not finish")
      time.sleep(.1)
    service_interface = "org.bluez.GattService1"
    characteristic_interface = "org.bluez.GattCharacteristic1"
    services = {path for path, interfaces in objects.items() if service_interface in interfaces and
                interfaces[service_interface]["Device"][1] == peer and
                interfaces[service_interface]["UUID"][1].lower() == service_uuid.lower()}
    characteristics = [path for path, interfaces in objects.items() if characteristic_interface in interfaces and
                       interfaces[characteristic_interface]["Service"][1] in services and
                       interfaces[characteristic_interface]["UUID"][1].lower() == characteristic_uuid.lower() and
                       "notify" in interfaces[characteristic_interface]["Flags"][1]]
    if len(characteristics) != 1:
      raise ValueError("The selected BLE peer does not expose the expected notification characteristic")
    characteristic = characteristics[0]
    rule = MatchRule(type="signal", interface="org.freedesktop.DBus.Properties", member="PropertiesChanged", path_namespace=peer)
    with open_dbus_connection(bus="SYSTEM") as monitor:
      unwrap_msg(monitor.send_and_get_reply(message_bus.AddMatch(rule), timeout=10))
      with monitor.filter(rule, bufsize=128) as signals:
        unwrap_msg(monitor.send_and_get_reply(new_method_call(
          DBusAddress(characteristic, bus_name=BLUEZ, interface=characteristic_interface), "StartNotify"), timeout=10))
        deadline = time.monotonic() + seconds if seconds is not None else float("inf")
        while time.monotonic() < deadline:
          while signals:
            message = signals.popleft()
            interface, changed, invalidated = message.body
            path = message.header.fields[HeaderFields.path]
            if path == peer and interface == DEVICE and ("Connected" in invalidated or
                ("Connected" in changed and not changed["Connected"][1])):
              raise ConnectionError("The BLE peer disconnected")
            if path == characteristic and interface == characteristic_interface and "Value" in changed:
              yield bytes(changed["Value"][1])
          try:
            monitor.recv_messages(timeout=min(1, max(0, deadline - time.monotonic())))
          except TimeoutError:
            pass
