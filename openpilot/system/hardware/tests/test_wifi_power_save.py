"""Wi-Fi power save has one writer, hw_state_thread: it never blocks the 2 Hz deviceState loop, backs off on failure, and the
latest desired state wins even when a transition lands while an enforcement call is in flight."""
import threading
from unittest import TestCase
from unittest.mock import patch

from openpilot.system.hardware import hardwared
from openpilot.system.hardware.hardwared import WifiPowerSaveKeeper


class TestWifiPowerSaveKeeper(TestCase):
  def test_enforce_desired_state_with_backoff_and_reset(self):
    keeper = WifiPowerSaveKeeper()
    with patch.object(hardwared.HARDWARE, 'ensure_wifi_power_save', return_value=True) as ensure:
      keeper.step(0.0)
      ensure.assert_not_called()  # nothing requested yet
      keeper.request(False)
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

      ensure.return_value = True
      keeper.request(True)  # transition: retries at once, now enabling power save
      keeper.step(152.0)
      self.assertEqual((ensure.call_count, ensure.call_args_list[-1].args), (7, (True,)))
      keeper.request(True)  # same state: no reset, keeps enforcing
      keeper.step(152.5)
      self.assertEqual((ensure.call_count, ensure.call_args_list[-1].args), (8, (True,)))

      ensure.side_effect = OSError("netlink")
      keeper.step(1001.0)
      keeper.step(1002.0)
      self.assertEqual(ensure.call_count, 9)  # an exception counts as a failure, never escapes the thread
      ensure.side_effect = None
      keeper.step(1031.0)
      keeper.step(1031.5)
      self.assertEqual(ensure.call_count, 11)  # success resets the backoff

  def test_transition_during_in_flight_call_wins(self):
    """hardware_thread switches to power save while hw_state_thread is inside a slow 'off' call: the stale call must not
    be the last write."""
    keeper = WifiPowerSaveKeeper()
    keeper.request(False)
    entered, release = threading.Event(), threading.Event()
    kernel = []  # every write, in order: the last one is the final kernel state

    def ensure(power_save):
      if not kernel:
        entered.set()
        release.wait(2)  # slow netlink/sudo call
      kernel.append(power_save)
      return True

    with patch.object(hardwared.HARDWARE, 'ensure_wifi_power_save', side_effect=ensure):
      worker = threading.Thread(target=keeper.step, args=(0.0,))
      worker.start()
      self.assertTrue(entered.wait(2))
      keeper.request(True)  # foreground transition while the 'off' call is in flight
      release.set()
      worker.join(2)
      self.assertFalse(worker.is_alive())
    self.assertEqual(kernel, [False, True])  # redone for the new state before step returns

  def test_hardware_thread_never_writes_wifi(self):
    with patch('subprocess.run') as run:
      from openpilot.common.hardware.comma.hardware import HardwareComma
      hw = object.__new__(HardwareComma)
      with patch.object(HardwareComma, 'ensure_wifi_power_save') as ensure, \
           patch('openpilot.common.hardware.comma.hardware.sudo_write'), \
           patch('openpilot.common.hardware.comma.hardware.affine_irq'):
        hw.amplifier = None
        hw.set_power_save(True, wifi=False)
        ensure.assert_not_called()
        hw.set_power_save(False)
        ensure.assert_called_once_with(False)  # scripts and other callers keep the old behaviour
    run.assert_not_called()
