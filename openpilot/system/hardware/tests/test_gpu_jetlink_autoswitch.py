import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from openpilot.common.hardware import usb
from openpilot.selfdrive.modeld.helpers import wait_for_chestnut
from openpilot.system.hardware.hardwared import AcceleratorAutoSwitch


class _FakeParams:
  def __init__(self, initial=None):
    self.store = dict(initial or {})

  def get(self, key):
    return self.store.get(key)

  def put(self, key, val):
    if key == "JetlinkLink" and type(val) is not int:
      raise TypeError("JetlinkLink requires an integer")
    self.store[key] = val


class TestGpuJetlinkAutoSwitch(unittest.TestCase):
  def test_chestnut_forces_usb_jetlink_off_but_preserves_ios_wifi(self):
    p = _FakeParams({"JetlinkLink": 1, "JetlinkSpec": '{"ready": true}'})
    sw = AcceleratorAutoSwitch(p)
    # Runtime Chestnut (UT4G 3801:0001)
    sw.update([{"vendorId": 0x3801, "productId": 0x0001}], cable=True, host=False)
    self.assertEqual(p.get("JetlinkLink"), 0)

    # Bootloader/ROM Chestnut (174C:2464) also yields USB Jetlink
    p.put("JetlinkLink", 1)
    sw.update([{"vendorId": 0x174C, "productId": 0x2464}], cable=True, host=False)
    self.assertEqual(p.get("JetlinkLink"), 0)

    # Manual Wi-Fi (3) or iOS (2) mode must NOT be overwritten
    for manual_mode in (2, 3):
      p.put("JetlinkLink", manual_mode)
      sw.update([{"vendorId": 0x3801, "productId": 0x0001}], cable=True, host=False)
      self.assertEqual(p.get("JetlinkLink"), manual_mode)

  def test_usb_host_auto_enables_jetlink_and_resets_on_unplug(self):
    p = _FakeParams({"JetlinkLink": 0})  # no provisioning record on the first connection
    sw = AcceleratorAutoSwitch(p)

    # First host tick (0.5 s) -> debouncing, not yet flipped
    sw.update([], cable=True, host=True)
    self.assertEqual(p.get("JetlinkLink"), 0)

    # Second host tick (1.0 s) -> flips to Jetlink USB (1)
    sw.update([], cable=True, host=True)
    self.assertEqual(p.get("JetlinkLink"), 1)

    # Unplug for 4 ticks (2.0 s) -> resets back to 0 so next Chestnut boot is instant
    for _ in range(3):
      sw.update([], cable=False, host=False)
      self.assertEqual(p.get("JetlinkLink"), 1)
    sw.update([], cable=False, host=False)
    self.assertEqual(p.get("JetlinkLink"), 0)

  def test_mac_rejoins_after_chestnut_rom_and_runtime(self):
    p = _FakeParams({"JetlinkLink": 1})
    sw = AcceleratorAutoSwitch(p)
    sw.update([{"vendorId": 0x174C, "productId": 0x2464}], cable=True, host=True)
    sw.update([{"vendorId": 0x3801, "productId": 0x0001}], cable=True, host=True)
    self.assertEqual(p.get("JetlinkLink"), 0)
    sw.update([], cable=True, host=True)
    self.assertEqual(p.get("JetlinkLink"), 0)
    sw.update([], cable=True, host=True)
    self.assertEqual(p.get("JetlinkLink"), 1)

  def test_mac_detected_from_usbpd_before_gadget_binds(self):
    fields = {usb.USBPD_DATA_ROLE_PATH: "ufp", usb.CHARGER_TYPE_PATH: "USB_PD"}
    with (patch.object(usb, "read", side_effect=fields.get),
          patch.object(usb, "cable_connected", return_value=True)):
      self.assertTrue(usb.usb_host_connected())
      fields[usb.CHARGER_TYPE_PATH] = "USB_DCP"
      self.assertFalse(usb.usb_host_connected())

  def test_chestnut_host_role_wins_over_stale_gadget_state(self):
    with TemporaryDirectory() as directory:
      udc = Path(directory)
      (udc / "controller").mkdir()
      state = udc / "controller/state"
      fields = {usb.USBPD_DATA_ROLE_PATH: "dfp", state: "configured"}
      with patch.object(usb, "UDC_PATH", udc), patch.object(usb, "read", side_effect=fields.get):
        self.assertFalse(usb.usb_host_connected())

  def test_same_port_chestnut_reenumeration_changes_topology(self):
    device = Path("/sys/bus/usb/devices/1-1")
    with (patch.object(usb, "usb_devices", return_value=[device]),
          patch.object(usb, "read", side_effect=["3", "4"])):
      self.assertNotEqual(usb.get_usb_topology(), usb.get_usb_topology())

  def test_wait_for_chestnut_aborts_immediately_on_usb_host(self):
    with patch("openpilot.selfdrive.modeld.helpers.chestnut_present", return_value=False), \
         patch("openpilot.selfdrive.modeld.helpers.usb_host_connected", return_value=True):
      with self.assertRaises(RuntimeError):
        wait_for_chestnut(timeout=10.0)


if __name__ == "__main__":
  unittest.main()
