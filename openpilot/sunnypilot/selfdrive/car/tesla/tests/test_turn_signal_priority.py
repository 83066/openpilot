from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from openpilot.cereal import messaging

from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ble_turn_signals import BASE, PEER, controller, stock, warning


class State(dict):
  pass


class TestTurnSignalPriority(TestCase):
  def setUp(self):
    self.sm = State(modelDataV2SP=SimpleNamespace(navLaneChange=1, navigationActive=True, navigationModel=True),
                    modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState="off")),
                    bleTurnIntent=messaging.new_message("bleTurnIntent").bleTurnIntent)
    self.sm["bleTurnIntent"].receivedNanos = BASE
    self.sm["bleTurnIntent"].sourceAddress = PEER
    self.sm.valid = {"modelDataV2SP": True, "bleTurnIntent": True, "navStateSP": False}
    self.sm.updated = {"modelDataV2SP": True}
    self.sm.logMonoTime = {"modelDataV2SP": BASE}
    self.adapter = TeslaCardAdapter("tesla", SimpleNamespace(CS=None), self.sm)
    self.adapter.ambient = Mock()
    self.adapter.ambient.take_can_sends.side_effect = lambda _: []
    self.adapter.nav_enabled = True
    self.adapter.nav_template, self.adapter.nav_template_ns = stock(), BASE
    self.adapter.turn_signals = controller()
    self.adapter.turn_signals.observe_intent("none", BASE, PEER, True)
    self.cs = SimpleNamespace(canValid=True, vEgo=25., leftBlinker=False, rightBlinker=False,
                              leftBlindspot=False, rightBlindspot=False, steeringPressed=False,
                              gasPressed=False, brakePressed=False)
    self.cc = SimpleNamespace(enabled=True, latActive=True)

  def send(self, now=BASE):
    return self.adapter.control_sends(self.cs, self.cc, now)

  def test_neutral_ble_allows_navigation_and_continues_pulse(self):
    self.assertEqual(self.send()[0].dat[2] & 15, 2)
    self.adapter.nav_template, self.adapter.nav_template_ns = stock(6), BASE + 50_000_000
    self.assertEqual(self.send(BASE + 50_000_000)[0].dat[2] & 15, 2)

  def test_ble_wins_conflict(self):
    self.adapter.turn_signals = controller()
    self.sm["bleTurnIntent"].direction = "left"
    sends = self.send()
    self.assertEqual(len(sends), 1)
    self.assertEqual(sends[0].dat[2] & 15, 6)
    self.assertEqual(self.adapter.nav_turn, 0)

  def test_blocked_ble_does_not_fall_back(self):
    self.adapter.turn_signals = controller()
    self.sm["bleTurnIntent"].direction = "left"
    self.cs.brakePressed = True
    self.assertEqual(self.send(), [])

  def test_invalid_or_stale_ble_allows_navigation(self):
    for condition in ("invalid", "stale", "wrong_peer"):
      with self.subTest(condition=condition):
        self.setUp()
        self.sm["bleTurnIntent"].direction = "left"
        if condition == "invalid":
          self.sm.valid["bleTurnIntent"] = False
        if condition == "stale":
          self.sm["bleTurnIntent"].receivedNanos = BASE - 3_000_000_000
        if condition == "wrong_peer":
          self.sm["bleTurnIntent"].sourceAddress = "00:00:00:00:00:00"
        self.assertEqual(self.send()[0].dat[2] & 15, 2)

  def test_ble_preempts_navigation_without_immediate_reverse(self):
    self.assertEqual(len(self.send()), 1)
    now = BASE + 100_000_000
    self.sm["bleTurnIntent"].direction = "left"
    self.sm["bleTurnIntent"].receivedNanos = now
    self.adapter.turn_signals.observe_intent("left", now, PEER, True)
    self.adapter.turn_signals.observe_frame(now, 0x249, stock(6), 1)
    self.adapter.turn_signals.observe_frame(now, 0x311, warning(), 0)
    self.assertEqual(self.send(now), [])
    self.assertEqual(self.adapter.nav_turn, 0)

  def test_navigation_gates_remain(self):
    for condition in ("off", "stale", "blindspot", "inactive", "slow", "no_navigation"):
      with self.subTest(condition=condition):
        self.setUp()
        if condition == "off":
          self.adapter.nav_enabled = False
        if condition == "stale":
          self.sm.logMonoTime["modelDataV2SP"] -= 300_000_000
        if condition == "blindspot":
          self.cs.rightBlindspot = True
        if condition == "inactive":
          self.cc.latActive = False
        if condition == "slow":
          self.cs.vEgo = 0
        if condition == "no_navigation":
          self.sm["modelDataV2SP"].navigationActive = False
        if condition in ("blindspot", "slow"):
          self.assertEqual(len(self.send()), 1)
        else:
          self.assertEqual(self.send(), [])

  def test_blocked_ble_only_blocks_opposite_navigation(self):
    # The controller saw a neutral intent, so the fresh BLE request below is blocked (it sends nothing).
    self.sm["bleTurnIntent"].direction = "right"
    self.assertEqual(self.send()[0].dat[2] & 15, 2)  # same direction: navigation still signals
    self.setUp()
    self.sm["bleTurnIntent"].direction = "left"
    self.assertEqual(self.send(), [])  # opposite direction: blocked
    self.assertEqual(self.adapter.nav_turn, 0)

  def test_recent_ble_pulse_does_not_delay_navigation(self):
    self.adapter.turn_signals.last_started_ns = BASE - 1_000_000_000
    self.assertEqual(self.send()[0].dat[2] & 15, 2)

  def test_ble_signals_before_blindspot_clears(self):
    self.adapter.turn_signals = controller()
    self.sm["bleTurnIntent"].direction = "left"
    self.cs.leftBlindspot = True
    sends = self.send()
    self.assertEqual(len(sends), 1)
    self.assertEqual(sends[0].dat[2] & 15, 6)

  def test_raw_ch_updates_do_not_disarm_a_cached_intent(self):
    self.sm.updated["bleTurnIntent"] = True
    self.assertTrue(self.adapter.turn_signals.armed)
    self.adapter.update_context()
    self.assertTrue(self.adapter.turn_signals.armed)
    self.sm.valid["bleTurnIntent"] = False
    self.adapter.update_context()
    self.assertFalse(self.adapter.turn_signals.armed)
