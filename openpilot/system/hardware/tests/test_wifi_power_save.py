"""Wi-Fi power-save enforcement runs on hw_state_thread, never blocks the 2 Hz deviceState loop, and backs off on failure."""
from unittest import TestCase
from unittest.mock import patch

from openpilot.system.hardware import hardwared
from openpilot.system.hardware.hardwared import WifiPowerSaveKeeper


class TestWifiPowerSaveKeeper(TestCase):
  def test_enforce_only_when_wanted_with_backoff_and_reset(self):
    keeper = WifiPowerSaveKeeper()
    with patch.object(hardwared.HARDWARE, 'ensure_wifi_power_save', return_value=True) as ensure:
      keeper.step(0.0)
      ensure.assert_not_called()  # nothing requested yet: hardware_thread owns the transitions
      keeper.request(True)
      keeper.step(0.0)
      keeper.step(0.5)
      self.assertEqual(ensure.call_args_list[-1].args, (False,))
      self.assertEqual(ensure.call_count, 2)  # every hw_state_thread tick while it succeeds

      ensure.return_value = False
      keeper.step(1.0)
      keeper.step(1.5)
      self.assertEqual(ensure.call_count, 3)  # failed: wait 30 s
      keeper.step(31.0)
      self.assertEqual(ensure.call_count, 4)
      keeper.step(61.0)
      self.assertEqual(ensure.call_count, 4)  # second failure: wait 60 s
      keeper.step(91.0)
      self.assertEqual(ensure.call_count, 5)
      keeper.step(151.0)
      self.assertEqual(ensure.call_count, 6)  # capped at 60 s

      keeper.request(False)  # power save wanted: stop enforcing
      keeper.step(1000.0)
      self.assertEqual(ensure.call_count, 6)
      ensure.return_value = True
      keeper.request(True)  # transition resets the backoff
      keeper.step(1000.5)
      self.assertEqual(ensure.call_count, 7)

      ensure.side_effect = OSError("netlink")
      keeper.step(1001.0)
      keeper.step(1002.0)
      self.assertEqual(ensure.call_count, 8)  # an exception counts as a failure, never escapes the thread
      ensure.side_effect = None
      keeper.step(1031.0)
      keeper.step(1031.5)
      self.assertEqual(ensure.call_count, 10)  # success resets the backoff
