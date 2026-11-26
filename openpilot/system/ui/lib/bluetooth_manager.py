from dataclasses import dataclass
from functools import cached_property

from jeepney import DBusAddress, new_method_call
from jeepney.io.blocking import open_dbus_connection
from jeepney.wrappers import Properties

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


@dataclass(frozen=True)
class BluetoothState:
  available: bool = False
  powered: bool = False
  address: str = ""
  scanning: bool = False
  devices: tuple[BluetoothDevice, ...] = ()


class BluetoothManager:
  def __init__(self):
    self._adapter_path = ""
    self._scanning = False

  @cached_property
  def _bus(self):
    return open_dbus_connection(bus="SYSTEM")

  def _objects(self):
    return self._bus.send_and_get_reply(new_method_call(
      DBusAddress("/", bus_name=BLUEZ, interface="org.freedesktop.DBus.ObjectManager"), "GetManagedObjects"), timeout=10).body[0]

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
                                     device.get("RSSI", ("n", None))[1]))
    devices.sort(key=lambda device: (not device.connected, device.name.casefold(), device.address))
    return BluetoothState(True, powered, props["Address"][1], self._scanning, tuple(devices))

  def set_power(self, powered: bool) -> BluetoothState:
    if not powered and self._scanning:
      self.stop_scan()
    adapter = DBusAddress(self._adapter_path, bus_name=BLUEZ, interface=ADAPTER)
    self._bus.send_and_get_reply(Properties(adapter).set("Powered", "b", powered), timeout=10)
    return self.refresh()

  def start_scan(self) -> BluetoothState:
    adapter = DBusAddress(self._adapter_path, bus_name=BLUEZ, interface=ADAPTER)
    self._bus.send_and_get_reply(new_method_call(adapter, "SetDiscoveryFilter", "a{sv}", ({"Transport": ("s", "le")},)), timeout=10)
    self._bus.send_and_get_reply(new_method_call(adapter, "StartDiscovery"), timeout=10)
    self._scanning = True
    return self.refresh()

  def stop_scan(self) -> BluetoothState:
    # Discovery sessions belong to each D-Bus client; leave other clients' scans alone.
    if self._scanning:
      adapter = DBusAddress(self._adapter_path, bus_name=BLUEZ, interface=ADAPTER)
      self._bus.send_and_get_reply(new_method_call(adapter, "StopDiscovery"), timeout=10)
      self._scanning = False
    return self.refresh()

  def set_connected(self, path: str, connected: bool) -> BluetoothState:
    if connected and self._scanning:
      self.stop_scan()
    device = DBusAddress(path, bus_name=BLUEZ, interface=DEVICE)
    self._bus.send_and_get_reply(new_method_call(device, "Connect" if connected else "Disconnect"), timeout=25)
    return self.refresh()
