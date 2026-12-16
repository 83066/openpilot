import unittest
from unittest.mock import patch

from openpilot.system.hardware import c4_ap_link as ap


class TestAP(unittest.TestCase):
  def test_modify_failure(self):
    with patch.object(ap, '_run', return_value=(0, 'wlan0\nno\n0\n0\nbg\n11')), \
         patch.object(ap, '_nmcli', return_value=(1, 'failed')):
      self.assertFalse(ap.ensure_hotspot_profile(lambda _: None))

  def test_profile_clean(self):
    with patch.object(ap, '_run', return_value=(0, '\n'.join(ap.HOTSPOT_SETTINGS.values()))), \
         patch.object(ap, '_nmcli') as write:
      self.assertTrue(ap.ensure_hotspot_profile(print))
      write.assert_not_called()

  def test_sta(self):
    with patch.object(ap, '_run', return_value=(0, 'infrastructure\na\nno\n36')), \
         patch.object(ap, '_nmcli', return_value=(0, '')) as write:
      self.assertFalse(ap.ensure_sta("u", 5180, print))
      self.assertIn('bg', write.call_args_list[0].args)
      self.assertIn('yes', write.call_args_list[0].args)
      self.assertNotIn('down', write.call_args.args)
      self.assertIn('wlan0', write.call_args.args)

  def test_retry(self):
    retry = ap.Retry()
    with patch.object(ap.time, 'monotonic', return_value=100):
      for delay in (1,2,4,8,16,30,30):
        retry.result(False)
        self.assertEqual(retry.until, 100+delay)
      retry.result(True)
      self.assertEqual(retry.until, 0)

  def test_steady_state(self):
    def run(cmd, **kwargs):
      if 'status' in cmd:
        return 0, 'wlan0:connected:u:home\nwlan1:connected:v:Hotspot'
      if 'IN-USE,FREQ' in cmd:
        return 0, '*:2462 MHz'
      if '802-11-wireless.ssid' in cmd:
        return 0, 'weedle-test'
      if 'mode' in cmd[2]:
        return 0, 'infrastructure\nbg\nyes\n0'
      return 0, '\n'.join(ap.HOTSPOT_SETTINGS.values())
    with patch.object(ap.os.path, 'exists', return_value=True), patch.object(ap, '_run', side_effect=run) as read, \
         patch.object(ap, '_nmcli') as write, patch.object(ap, 'write_status') as status:
      link = ap.Link()
      self.assertEqual(link.step(print), 1)
      read.reset_mock()
      self.assertEqual(link.step(print), 30)
      self.assertEqual(read.call_count, 3)
      status.assert_called_with(True, 2462, 'weedle-test')
      write.assert_not_called()
