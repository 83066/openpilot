import unittest

from openpilot.system.ubloxd.recovery import Recovery


class TestUbloxRecovery(unittest.TestCase):
  def test_unknown_sats_keeps_assist_only_and_serial_reinit(self):
    monitor = Recovery(0)
    actions = [(t, a) for t in range(2100) if (a := monitor.update(t, True, False))]
    self.assertEqual(actions, [(120, "assist"), (720, "assist")])
    self.assertIsNone(monitor.update(2100, True, True))
    self.assertIsNone(monitor.update(2104, False))
    self.assertEqual(monitor.update(2105, False), "reinit")
    self.assertIsNone(monitor.update(2134, False))
    self.assertEqual(monitor.update(2135, False), "reinit")
    self.assertIsNone(monitor.update(2136, True, True))

  def test_weak_signal_with_visible_satellites_never_cold_resets(self):
    monitor = Recovery(0)
    actions = [(t, a) for t in range(1500) if (a := monitor.update(t, True, False, sats=3))]
    self.assertEqual(actions, [(120, "assist"), (720, "assist")])
    self.assertEqual(monitor.cold_resets, 0)

  def test_zero_satellite_wedge_escalates_with_bounded_backoff_and_recovers(self):
    monitor = Recovery(0)
    actions = [(t, a) for t in range(1200) if (a := monitor.update(t, True, False, sats=0))]
    self.assertEqual(actions, [
      (120, "assist"),
      (240, "cold_reinit"),
      (360, "assist"),
      (480, "cold_reinit"),
      (600, "assist"),
      (1080, "cold_reinit"),
    ])
    self.assertEqual(monitor.cold_resets, 3)

    # Once satellites reappear or fix locks, backoff counters clear cleanly
    self.assertIsNone(monitor.update(1085, True, False, sats=5))
    self.assertEqual(monitor.cold_resets, 0)
    self.assertIsNone(monitor.update(1090, True, True, sats=8))
    self.assertEqual(monitor.aids, 0)


def test_serial_alive_missing_messages():
  recovery = Recovery(0)
  assert [t for t in range(300) if recovery.update(t, True)] == [30, 90, 270]
  assert recovery.update(300, True, True, 6) is None
  assert recovery.update(329, True) is None
  assert recovery.update(330, True) == 'reinit'


if __name__ == "__main__":
  unittest.main()
