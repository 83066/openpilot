from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from openpilot.cereal import messaging

from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate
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
    self.arbiter = self.adapter.turn_signals
    self.arbiter.nav_enabled = True
    self.arbiter.ble = controller(stalk=self.arbiter.stalk)  # also supplies the shared 0x249/0x311 frames
    self.arbiter.ble.observe_intent("none", BASE, PEER, True)
    self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = 10, BASE  # fresh CH 0x247: both sides available
    self.cs = SimpleNamespace(canValid=True, vEgo=25., leftBlinker=False, rightBlinker=False,
                              leftBlindspot=False, rightBlindspot=False, steeringPressed=False,
                              gasPressed=False, brakePressed=False)
    self.cc = SimpleNamespace(enabled=True, latActive=True)

  def send(self, now=BASE):
    return self.adapter.control_sends(self.cs, self.cc, now)

  def test_neutral_ble_allows_navigation_and_continues_pulse(self):
    self.assertEqual(self.send()[0].dat[2] & 15, 2)
    self.arbiter.observe_frame(BASE + 50_000_000, 0x249, stock(6), 1)
    self.assertEqual(self.send(BASE + 50_000_000)[0].dat[2] & 15, 2)

  def test_ble_wins_conflict(self):
    self.arbiter.ble = controller(stalk=self.arbiter.stalk)
    self.sm["bleTurnIntent"].direction = "left"
    sends = self.send()
    self.assertEqual(len(sends), 1)
    self.assertEqual(sends[0].dat[2] & 15, 6)
    self.assertEqual(self.arbiter.nav_turn, 0)

  def test_blocked_ble_does_not_fall_back(self):
    self.arbiter.ble = controller(stalk=self.arbiter.stalk)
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
    self.arbiter.ble.observe_intent("left", now, PEER, True)
    self.arbiter.observe_frame(now, 0x249, stock(6), 1)
    self.arbiter.observe_frame(now, 0x311, warning(), 0)
    self.assertEqual(self.send(now), [])
    self.assertEqual(self.arbiter.nav_turn, 0)

  def test_navigation_gates_remain(self):
    for condition in ("off", "stale", "blindspot", "inactive", "slow", "no_navigation"):
      with self.subTest(condition=condition):
        self.setUp()
        if condition == "off":
          self.arbiter.nav_enabled = False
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
    self.assertEqual(self.arbiter.nav_turn, 0)

  def test_navigation_uses_verified_shared_frames(self):
    self.arbiter.observe_frame(BASE, 0x311, warning(1), 0)  # fresh 0x311: left blinker active
    self.assertEqual(self.send(), [])
    self.setUp()
    self.arbiter.observe_frame(BASE, 0x249, bytes(4), 1)  # bad CRC: no template to clone
    self.assertEqual(self.send(), [])

  def test_recent_ble_pulse_does_not_delay_navigation(self):
    self.arbiter.stalk.last_started_ns = BASE - 1_000_000_000
    self.assertEqual(self.send()[0].dat[2] & 15, 2)

  def test_ble_signals_before_blindspot_clears(self):
    self.arbiter.ble = controller(stalk=self.arbiter.stalk)
    self.sm["bleTurnIntent"].direction = "left"
    self.cs.leftBlindspot = True
    sends = self.send()
    self.assertEqual(len(sends), 1)
    self.assertEqual(sends[0].dat[2] & 15, 6)

  def test_raw_ch_updates_do_not_disarm_a_cached_intent(self):
    self.sm.updated["bleTurnIntent"] = True
    self.assertTrue(self.arbiter.ble.armed)
    self.adapter.update_context()
    self.assertTrue(self.arbiter.ble.armed)
    self.sm.valid["bleTurnIntent"] = False
    self.adapter.update_context()
    self.assertFalse(self.arbiter.ble.armed)

  def test_navigation_tap_blocks_only_on_fresh_explicit_ch_block(self):
    # Missing/stale data and non-blocking states (0/2/3/4/9/10/28) allow a right navigation tap.
    for status, stamp in ((10, 0), (10, BASE - 800_000_000), (2, BASE - 800_000_000), (3, BASE - 800_000_000),
                          (0, BASE), (4, BASE), (9, BASE), (10, BASE), (28, BASE)):
      with self.subTest(allow_status=status, stamp=stamp):
        self.setUp()
        self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = status, stamp
        self.assertEqual(self.send()[0].dat[2] & 15, 2)
    # Explicit fresh CH blocks (left-only, road unsuitable, right blocked, blind spot) stop the right tap.
    for status in (1, 8, 14, 16, 27, 30, 36):
      with self.subTest(block_status=status):
        self.setUp()
        self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = status, BASE
        self.assertEqual(self.send(), [])
    # Fresh 0x247 slow target or 0x399 obstacle on the right also blocks the right tap.
    self.setUp()
    self.adapter.lane_gate.request_status = 21
    self.assertEqual(self.send(), [])
    self.setUp()
    self.adapter.lane_gate.auto_lane_status, self.adapter.lane_gate.auto_lane_status_ns = 12, BASE
    self.assertEqual(self.send(), [])

  def test_navigation_ignores_speed_and_lane_line_status(self):
    for status in (2, 3):
      for direction, turn in ((-1, 6), (1, 2)):
        with self.subTest(status=status, direction=direction):
          self.setUp()
          self.adapter.lane_gate.lane_status = status
          self.sm["modelDataV2SP"].navLaneChange = direction
          self.assertEqual([send.dat[2] & 15 for send in self.send()], [turn])
          state = messaging.new_message("carStateSP").carStateSP
          self.adapter.publish_state(state, BASE)
          self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)

  def test_navigation_signal_lane_change_fails_open_when_ble_ch_lost(self):
    state = messaging.new_message("carStateSP").carStateSP
    self.assertEqual(len(self.send()), 1)
    self.adapter.lane_gate.lane_status_ns = 0  # BLE CH data lost after the tap: fail open
    self.adapter.publish_state(state, BASE + 10_000_000)
    self.assertTrue(state.laneChangeRightAllowed)
    self.assertTrue(state.laneChangeLeftAllowed)
    self.assertEqual(describe_lane_gate(state.teslaLaneGate, "Right")[0], [])
    self.cs.rightBlinker = True
    self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = 30, BASE + 2_000_000_000  # explicit right block
    self.send(BASE + 2_000_000_000)
    self.adapter.publish_state(state, BASE + 2_000_000_000)
    self.assertFalse(state.laneChangeRightAllowed)
    self.assertTrue(state.laneChangeRightObstacle)
    self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = 28, BASE + 2_100_000_000  # right in progress
    self.adapter.publish_state(state, BASE + 2_100_000_000)
    self.assertTrue(state.laneChangeRightAllowed)
    self.assertFalse(state.laneChangeRightObstacle)

  def nav_turn_left(self, log_mono_time, recv_time):
    """Route left turn ahead below lane-change speed; navStateSP stamped with the given BOOTTIME/MONOTONIC times."""
    nav = messaging.new_message("navStateSP").navStateSP
    nav.phoneLocationOk = nav.routeOk = nav.hasNavState = True
    nav.navState.maneuverType, nav.navState.distanceToManeuverM = 15, 50.
    self.sm["navStateSP"] = nav
    self.sm.valid["navStateSP"] = True
    self.sm.logMonoTime["navStateSP"] = log_mono_time
    self.sm.recv_time = {"navStateSP": recv_time}
    self.sm["modelDataV2SP"].navLaneChange = 0
    self.cs.vEgo = 5.

  def test_nav_turn_signal_survives_suspend_clock_skew(self):
    # After a suspend CLOCK_BOOTTIME (logMonoTime) runs hours ahead of CLOCK_MONOTONIC (now_ns); recv_time is fresh.
    self.nav_turn_left(BASE + 3 * 3600 * 1_000_000_000, BASE / 1e9)
    self.assertEqual([send.dat[2] & 15 for send in self.send(BASE + 100_000_000)], [6])
    state = messaging.new_message("carStateSP").carStateSP
    self.adapter.publish_state(state, BASE + 100_000_000)
    self.assertFalse(state.laneTurnLeftBlocked)
    self.assertTrue(state.laneTurnRightBlocked)  # the route turns left
    self.sm.recv_time["navStateSP"] = (BASE - 600_000_000) / 1e9
    self.adapter.publish_state(state, BASE)
    self.assertTrue(state.laneTurnLeftBlocked)  # a stale receive time still blocks

  def test_manual_opposite_blinker_ends_navigation_ownership(self):
    self.nav_turn_left(BASE, BASE / 1e9)
    self.assertEqual([send.dat[2] & 15 for send in self.send()], [6])
    self.assertTrue(self.arbiter.nav_owned)
    self.cs.rightBlinker = True  # driver cancels left and signals right
    self.assertEqual(self.send(BASE + 500_000_000), [])
    self.assertEqual((self.arbiter.nav_owned, self.arbiter.nav_owned_dir, self.arbiter.nav_turn_signal_pulse), (False, 0, False))
    state = messaging.new_message("carStateSP").carStateSP
    self.adapter.publish_state(state, BASE + 500_000_000)
    self.assertFalse(state.laneTurnRightBlocked)  # the left route maneuver no longer restricts the manual right turn
    self.cs.rightBlinker, self.cs.leftBlinker = False, True
    self.send(BASE + 600_000_000)
    self.assertFalse(self.arbiter.nav_owned)  # released ownership does not return
