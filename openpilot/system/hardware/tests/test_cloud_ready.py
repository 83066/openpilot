import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from openpilot.system.hardware import cloud_ready as net, c4_ap_link as ap


class TestReady(unittest.TestCase):
  def setUp(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.multiple(net, STATE=root/"state", SWITCH=root/"switch", AGNOS=True))
    self.time = self.enterContext(patch.object(net.time, "monotonic", return_value=6))
    self.route = self.enterContext(patch.object(net, "route", return_value=""))
    self.probe = self.enterContext(patch.object(net, "probe", return_value=True))
    self.monitor = net.Monitor()

  def test_boot_and_route_loss(self):
    self.monitor.step()
    self.assertFalse(net.ready("comma"))
    self.route.return_value = "wlan0"
    self.monitor.step()
    self.probe.assert_not_called()
    self.time.return_value = 9
    self.monitor.step()
    self.assertTrue(net.ready("comma"))
    self.route.return_value = ""
    self.assertFalse(net.ready("comma"))
    self.monitor.step()
    self.assertEqual(len(net.read()["events"]), 4)

  def test_partial_dns(self):
    self.route.return_value = "wwan0"
    self.monitor.step()
    self.time.return_value = 9
    self.probe.side_effect = lambda host: host == net.HOSTS["mirror"]
    self.monitor.step()
    self.assertTrue(net.ready("catalog"))
    self.assertFalse(net.ready("sunny"))
    net.SWITCH.write_text("9")
    self.assertFalse(net.ready("catalog"))

  def test_one_targeted_switch(self):
    aps = "*:5320 MHz:80:11:22:33:44:55:66:home\n:2462 MHz:60:aa:bb:cc:dd:ee:ff:home\n:2412 MHz:95:22:22:22:22:22:22:other"
    def run(cmd, **kwargs):
      if "802-11-wireless.bssid" in cmd:
        return 0, ""
      return 0, aps if "wifi" in cmd else "infrastructure\nbg\nyes\n0"
    attempts = {}
    with patch.object(ap, "_run", side_effect=run), patch.object(ap, "_nmcli", return_value=(0,"")) as up:
      for _ in range(6):
        ap.ensure_sta("uuid", 5320, print, attempts)
      self.assertEqual(up.call_count, 3)
      self.assertIn("--temporary", up.call_args_list[0].args)
      self.assertEqual(up.call_args_list[1].args[-2:], ("ap","aa:bb:cc:dd:ee:ff"))
      self.assertEqual(up.call_args.args[-1], "")

  def test_no_matching_ap(self):
    with patch.object(ap, "_run", return_value=(0,"infrastructure\nbg\nyes\n0")), patch.object(ap, "_nmcli") as up:
      self.assertFalse(ap.ensure_sta("u", 5320, print, {}))
      up.assert_not_called()

  def test_no_internet_hotspot(self):
    link = ap.Link()
    with patch.object(ap.os.path, "exists", return_value=True), patch.object(ap,"devices",return_value={}), \
         patch.object(ap,"ensure_hotspot_profile",return_value=True), patch.object(ap,"write_status"), \
         patch.object(ap,"_nmcli",return_value=(0,"")) as up:
      link.step(print)
      self.assertIn("wlan1", up.call_args.args)
      self.probe.assert_not_called()
