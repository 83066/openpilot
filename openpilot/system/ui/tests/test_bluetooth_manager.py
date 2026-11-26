from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from jeepney.low_level import HeaderFields
from openpilot.system.ui.lib.bluetooth_manager import ADAPTER, DEVICE, BluetoothManager


class TestBluetoothManager(TestCase):
  def setUp(self):
    self.adapter = "/org/bluez/hci0"
    self.device = self.adapter + "/dev_11_22_33_44_55_66"
    self.objects = {
      self.adapter: {ADAPTER: {"Powered": ("b", True), "Address": ("s", "39:90:21:64:07:00")}},
      self.device: {DEVICE: {"Alias": ("s", "ESP32-S3"), "Address": ("s", "11:22:33:44:55:66"),
                            "Adapter": ("o", self.adapter), "Connected": ("b", False), "RSSI": ("n", -52)}},
    }
    self.manager = BluetoothManager()
    self.messages = []
    self.manager.__dict__["_bus"] = SimpleNamespace(send_and_get_reply=self.reply)

  def reply(self, message, **kwargs):
    self.messages.append(message)
    if message.header.fields[HeaderFields.member] == "Set":
      self.objects[self.adapter][ADAPTER]["Powered"] = message.body[2]
    return SimpleNamespace(body=(self.objects,))

  def members(self):
    return [message.header.fields[HeaderFields.member] for message in self.messages]

  def test_inventory_and_missing_adapter(self):
    self.objects["/org/bluez/hci1/dev_other"] = {DEVICE: {
      "Adapter": ("o", "/org/bluez/hci1")}}
    state = self.manager.refresh()
    self.assertTrue(state.powered)
    self.assertEqual([(d.name, d.rssi, d.connected) for d in state.devices], [("ESP32-S3", -52, False)])
    del self.objects[self.device][DEVICE]["RSSI"]
    self.assertIsNone(self.manager.refresh().devices[0].rssi)
    del self.objects[self.adapter]
    self.assertFalse(self.manager.refresh().available)

  def test_scan_lease_and_power(self):
    self.manager.refresh()
    self.manager.stop_scan()
    self.assertNotIn("StopDiscovery", self.members())
    self.assertTrue(self.manager.start_scan().scanning)
    discovery_filter = next(message for message in self.messages if message.header.fields[HeaderFields.member] == "SetDiscoveryFilter")
    self.assertEqual(discovery_filter.body, ({"Transport": ("s", "le")},))
    self.assertFalse(self.manager.set_power(False).powered)
    members = self.members()
    self.assertLess(members.index("StopDiscovery"), members.index("Set"))
    self.assertFalse(self.manager._scanning)

  def test_connect_stops_scan_and_propagates_device_errors(self):
    self.manager.refresh()
    self.manager.start_scan()
    self.manager.set_connected(self.device, True)
    members = self.members()
    self.assertLess(members.index("StopDiscovery"), members.index("Connect"))
    self.manager.set_connected(self.device, False)
    self.assertIn("Disconnect", self.members())
    self.manager.__dict__["_bus"] = SimpleNamespace(send_and_get_reply=Mock(side_effect=TimeoutError("device unavailable")))
    with self.assertRaises(TimeoutError):
      self.manager.set_connected(self.device, True)
