from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from openpilot.cereal import messaging

from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import intent_frame, lane_frame, auto_frame, das_status_frame
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_turn_signals import BASE, controller, stock, warning
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signal_arbiter import LEFT, Owner
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import TeslaChTurnSignals


class State(dict):
  pass


class TestTurnSignalPriority(TestCase):
  def setUp(self):
    self.sm = State(modelDataV2SP=SimpleNamespace(navLaneChange=1, navigationActive=True, navigationModel=True),
                    modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState="off")))
    self.sm.valid = {"modelDataV2SP": True, "navStateSP": False}
    self.sm.updated = {"modelDataV2SP": True}
    self.sm.logMonoTime = {"modelDataV2SP": BASE}
    self.adapter = TeslaCardAdapter("tesla", SimpleNamespace(CS=None), self.sm)
    self.adapter.ambient = Mock()
    self.adapter.ambient.take_can_sends.side_effect = lambda _: []
    self.arbiter = self.adapter.turn_signals
    self.arbiter.nav_enabled = True
    self.adapter.configure_ch(True, True)
    self.arbiter.ch = controller(stalk=self.arbiter.stalk)  # also supplies the shared 0x249/0x311 frames
    self.arbiter.ch.observe_intent("none", BASE)
    self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = 10, BASE  # fresh CH 0x247: both sides available
    self.cs = SimpleNamespace(canValid=True, vEgo=25., leftBlinker=False, rightBlinker=False,
                              leftBlindspot=False, rightBlindspot=False, steeringPressed=False,
                              gasPressed=False, brakePressed=False)
    self.cc = SimpleNamespace(enabled=True, latActive=True)

  def send(self, now=BASE):
    return self.adapter.control_sends(self.cs, self.cc, now)

  def test_neutral_ch_allows_navigation_and_continues_pulse(self):
    self.assertEqual(self.send()[0].dat[2] & 15, 2)
    self.arbiter.observe_frame(BASE + 50_000_000, 0x249, stock(6), 1)
    self.assertEqual(self.send(BASE + 50_000_000)[0].dat[2] & 15, 2)

  def test_ch_wins_conflict(self):
    self.arbiter.ch = controller(stalk=self.arbiter.stalk)
    sends = self.send()
    self.assertEqual(len(sends), 1)
    self.assertEqual(sends[0].dat[2] & 15, 6)
    self.assertEqual(self.arbiter.nav_turn, 0)

  def test_blocked_ch_does_not_fall_back(self):
    self.arbiter.ch = controller(stalk=self.arbiter.stalk)
    self.cs.brakePressed = True
    self.assertEqual(self.send(), [])

  def test_disabled_stale_or_foreign_ch_allows_navigation(self):
    for condition in ("disabled", "stale", "bus0", "short"):
      with self.subTest(condition=condition):
        self.setUp()
        self.arbiter.ch = TeslaChTurnSignals(True, self.arbiter.stalk)
        if condition == "disabled":
          self.adapter.observe_can([(BASE, [intent_frame("left")])])
          self.adapter.configure_ch(False, True)
        if condition == "stale":
          self.adapter.observe_can([(BASE - 3_000_000_000, [intent_frame("left")])])
        if condition == "bus0":
          self.adapter.observe_can([(BASE, [intent_frame("left", src=0)])])
        if condition == "short":
          self.adapter.observe_can([(BASE, [intent_frame("left", dlc=1)])])
        self.assertEqual(self.send()[0].dat[2] & 15, 2)

  def test_ch_preempts_navigation_without_immediate_reverse(self):
    self.assertEqual(len(self.send()), 1)
    now = BASE + 100_000_000
    self.adapter.observe_can([(now, [intent_frame("left"), (0x249, stock(6), 1), (0x311, warning(), 0)])])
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
        if condition == "slow":
          self.assertEqual(len(self.send()), 1)
        else:
          self.assertEqual(self.send(), [])

  def test_blocked_ch_only_blocks_opposite_navigation(self):
    # A request without a preceding neutral is blocked (it sends nothing) but stays a fresh CH intent.
    self.arbiter.ch = TeslaChTurnSignals(True, self.arbiter.stalk)
    self.adapter.observe_can([(BASE, [intent_frame("right")])])
    self.assertEqual(self.send()[0].dat[2] & 15, 2)  # same direction: navigation still signals
    self.setUp()
    self.arbiter.ch = TeslaChTurnSignals(True, self.arbiter.stalk)
    self.adapter.observe_can([(BASE, [intent_frame("left")])])
    self.assertEqual(self.send(), [])  # opposite direction: blocked
    self.assertEqual(self.arbiter.nav_turn, 0)

  def test_navigation_uses_verified_shared_frames(self):
    self.arbiter.observe_frame(BASE, 0x311, warning(1), 0)  # fresh 0x311: left blinker active
    self.assertEqual(self.send(), [])
    self.setUp()
    self.arbiter.observe_frame(BASE, 0x249, bytes(4), 1)  # bad CRC: no template to clone
    self.assertEqual(self.send(), [])

  def test_recent_ch_pulse_does_not_delay_navigation(self):
    self.arbiter.stalk.last_started_ns = BASE - 1_000_000_000
    self.assertEqual(self.send()[0].dat[2] & 15, 2)

  def test_ch_signals_before_blindspot_clears(self):
    self.arbiter.ch = controller(stalk=self.arbiter.stalk)
    self.cs.leftBlindspot = True
    sends = self.send()
    self.assertEqual(len(sends), 1)
    self.assertEqual(sends[0].dat[2] & 15, 6)

  def test_other_ch_frames_do_not_disarm_a_cached_intent(self):
    self.assertTrue(self.arbiter.ch.armed)
    self.adapter.observe_can([(BASE + 1, [(0x331, bytes(8), 1), lane_frame(10), auto_frame(0), intent_frame("left", src=2)])])
    self.assertTrue(self.arbiter.ch.armed)
    self.assertEqual(self.arbiter.ch.received_ns, BASE)
    self.adapter.observe_can([(BASE + 2, [intent_frame("left", dlc=1)])])
    self.assertFalse(self.arbiter.ch.armed)

  def test_navigation_tap_blocks_only_on_fresh_explicit_ch_block(self):
    # Missing/stale data and non-blocking states allow a right navigation tap.
    for status, stamp in ((10, 0), (10, BASE - 800_000_000), (30, BASE - 800_000_000), (2, BASE - 800_000_000),
                          (0, BASE), (1, BASE), (4, BASE), (5, BASE), (6, BASE), (7, BASE), (9, BASE), (10, BASE),
                          (27, BASE), (28, BASE), (29, BASE), (63, BASE)):
      with self.subTest(allow_status=status, stamp=stamp):
        self.setUp()
        self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = status, stamp
        self.assertEqual(self.send()[0].dat[2] & 15, 2)
    # Explicit fresh CH permission/obstacle blocks (only-left 8, blind spot 14/36, solid line 16, right blocked 30) stop the right tap.
    for status in (8, 14, 16, 30, 36):
      with self.subTest(block_status=status):
        self.setUp()
        self.adapter.lane_gate.lane_status, self.adapter.lane_gate.lane_status_ns = status, BASE
        self.assertEqual(self.send(), [])
    # Fresh 0x399 right-side permission blocks (only-left 6, solid line 21, right lane type 27) also stop the right tap.
    # Only-left 6 yields to an explicit fresh 0x247 right permission (10), so it is shown with 0x247 4.
    for auto, lane in ((6, 4), (21, 10), (27, 10)):
      with self.subTest(right_auto_block=auto):
        self.setUp()
        self.adapter.lane_gate.lane_status = lane
        self.adapter.lane_gate.auto_lane_status, self.adapter.lane_gate.auto_lane_status_ns = auto, BASE
        self.assertEqual(self.send(), [])
    # Fresh 0x247 slow target or 0x399 obstacle on the right also blocks the right tap.
    self.setUp()
    self.adapter.lane_gate.request_status = 21
    self.assertEqual(self.send(), [])
    self.setUp()
    self.adapter.lane_gate.auto_lane_status, self.adapter.lane_gate.auto_lane_status_ns = 12, BASE
    self.assertEqual(self.send(), [])

  def ch_left_pulse(self, **gate):
    """Confirmed CH left request with navigation asking right; returns the 0x249 turn nibbles sent."""
    self.setUp()
    self.arbiter.ch = controller(stalk=self.arbiter.stalk)
    lane_gate = self.adapter.lane_gate
    for key, value in gate.items():
      if key in lane_gate.checks:
        lane_gate.checks[key] = value
      else:
        setattr(lane_gate, key, value)
    return [send.dat[2] & 15 for send in self.send()]

  def test_ch_pulse_blocked_only_by_explicit_ch_block(self):
    for status in range(64):
      with self.subTest(lane_status=status):
        blocked = status in (3, 9, 14, 16, 29, 36)
        self.assertEqual(self.ch_left_pulse(lane_status=status), [] if blocked else [6])
        ch = self.arbiter.ch
        if blocked:
          # Held without 0x249; the fresh left intent still forbids the right navigation tap.
          self.assertEqual((ch.pending, ch.pulse, ch.armed, self.arbiter.nav_turn), ("none", "none", True, 0))
    for request in range(32):
      with self.subTest(request=request):
        self.assertEqual(self.ch_left_pulse(request_status=request), [] if request in (7, 8, 10, 11, 20) else [6])
    # Fresh 0x247 10 (setUp) outranks 0x399 NO_LANES 1 / only-right 7; solid lines and obstacles still block.
    for auto in range(32):
      with self.subTest(auto=auto):
        self.assertEqual(self.ch_left_pulse(auto_lane_status=auto, auto_lane_status_ns=BASE),
                         [] if auto in (11, 13, 15, 21, 22, 23, 26) else [6])
    self.assertEqual(self.ch_left_pulse(lane_status=4, auto_lane_status=7, auto_lane_status_ns=BASE), [])
    # 0x5D9 mux 4 near-side target: blocks by default, only on its own side, and its switch can turn it off.
    self.assertEqual(self.ch_left_pulse(near_side_target_ns={"Left": BASE}), [])
    self.assertEqual(self.ch_left_pulse(near_side_target_ns={"Left": BASE}, TeslaLaneNearSideCheck=False), [6])
    self.assertEqual(self.ch_left_pulse(near_side_target_ns={"Right": BASE}), [6])
    # Stale or switched-off explicit blocks no longer stop 0x24A.
    self.assertEqual(self.ch_left_pulse(lane_status=29, lane_status_ns=BASE - 800_000_000), [6])
    self.assertEqual(self.ch_left_pulse(lane_status=29, TeslaLanePermissionCheck=False), [6])
    self.assertEqual(self.ch_left_pulse(auto_lane_status=11, auto_lane_status_ns=BASE, TeslaLaneSideCheck=False), [6])
    self.assertEqual(self.ch_left_pulse(auto_lane_status=26, auto_lane_status_ns=BASE, TeslaLanePermissionCheck=False), [6])

  def test_blocked_ch_pulse_signals_after_block_clears(self):
    self.assertEqual(self.ch_left_pulse(lane_status=29), [])
    ch = self.arbiter.ch
    self.adapter.lane_gate.lane_status = 10  # block cleared; the 0x24A left intent continues at 10 Hz
    for k in range(1, 8):
      now = BASE + k * 100_000_000
      self.adapter.lane_gate.lane_status_ns = now
      self.adapter.observe_can([(now, [intent_frame("left"), (0x249, stock(5 + k), 1), (0x311, warning(), 0)])])
      sends = self.send(now)
      self.assertEqual([send.dat[2] & 15 for send in sends], [6] if k == 7 else [], k)  # re-confirmed 0.6 s after the window reopened
    self.assertEqual(ch.pulse, "left")

  def test_navigation_ignores_speed_and_blocks_no_lanes_status(self):
    # status=2 (speed out of range) is ignored; status=3 (NO_LANES, steady-state both solid) blocks under permission check.
    for direction, turn in ((-1, 6), (1, 2)):
      with self.subTest(status=2, direction=direction):
        self.setUp()
        self.adapter.lane_gate.lane_status = 2
        self.sm["modelDataV2SP"].navLaneChange = direction
        self.assertEqual([send.dat[2] & 15 for send in self.send()], [turn])
        state = messaging.new_message("carStateSP").carStateSP
        self.adapter.publish_state(state, BASE)
        self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
      with self.subTest(status=3, direction=direction):
        self.setUp()
        self.adapter.lane_gate.lane_status = 3
        self.sm["modelDataV2SP"].navLaneChange = direction
        self.assertEqual([send.dat[2] & 15 for send in self.send()], [])
        state = messaging.new_message("carStateSP").carStateSP
        self.adapter.publish_state(state, BASE)
        self.assertFalse(state.laneChangeLeftAllowed or state.laneChangeRightAllowed)

  def test_navigation_signal_lane_change_fails_open_when_ch_lost(self):
    state = messaging.new_message("carStateSP").carStateSP
    self.assertEqual(len(self.send()), 1)
    self.adapter.lane_gate.lane_status_ns = 0  # CH data lost after the tap: fail open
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

  def nav_turn_left(self, log_mono_time, recv_time, maneuver=15):
    """Route left turn (or the given maneuver) ahead below lane-change speed; navStateSP stamped with the given
    BOOTTIME/MONOTONIC times."""
    nav = messaging.new_message("navStateSP").navStateSP
    nav.phoneLocationOk = nav.routeOk = nav.hasNavState = nav.navState.onRoute = True
    nav.navState.maneuverType, nav.navState.distanceToManeuverM = maneuver, 50.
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
    self.assertFalse(state.laneTurnLeftBlocked)  # nav turn-signal tap keeps its 80 m window; manual 30 m cap does not override it
    self.sm["navStateSP"].navState.distanceToManeuverM = 30
    self.adapter.publish_state(state, BASE + 100_000_000)
    self.assertFalse(state.laneTurnLeftBlocked)
    self.assertTrue(state.laneTurnRightBlocked)  # the route turns left
    self.sm.recv_time["navStateSP"] = (BASE - 600_000_000) / 1e9
    self.adapter.publish_state(state, BASE)
    self.assertTrue(state.laneTurnLeftBlocked)  # a stale receive time still blocks

  def test_nav_turn_signal_needs_and_aborts_on_driver_input(self):
    for pedal in ("steeringPressed", "gasPressed", "brakePressed"):
      with self.subTest(pedal=pedal):
        self.setUp()
        self.nav_turn_left(BASE, BASE / 1e9)
        setattr(self.cs, pedal, True)
        self.assertEqual(self.send(), [])  # no start while the driver acts; the approach's tap is not spent
        setattr(self.cs, pedal, False)
        self.assertEqual([send.dat[2] & 15 for send in self.send(BASE + 10_000_000)], [6])
        self.arbiter.observe_frame(BASE + 50_000_000, 0x249, stock(6), 1)
        setattr(self.cs, pedal, True)  # mid-pulse driver input aborts at once
        self.assertEqual(self.send(BASE + 50_000_000), [])
        self.assertEqual(self.arbiter.nav_turn, 0)
        setattr(self.cs, pedal, False)
        for k, now in enumerate((BASE + 100_000_000, BASE + 150_000_000)):
          self.arbiter.observe_frame(now, 0x249, stock(7 + k), 1)
          self.assertEqual(self.send(now), [])  # never resumes this approach

  def test_manual_stalk_cancels_nav_pulse_on_arrival(self):
    self.nav_turn_left(BASE, BASE / 1e9)
    self.assertEqual([send.dat[2] & 15 for send in self.send()], [6])
    self.arbiter.observe_frame(BASE + 20_000_000, 0x249, stock(6, turn=2), 1)  # the driver moved the stalk
    self.assertEqual(self.arbiter.nav_turn, 0)
    self.arbiter.observe_frame(BASE + 50_000_000, 0x249, stock(7), 1)
    self.assertEqual(self.send(BASE + 50_000_000), [])

  def test_manual_opposite_blinker_ends_navigation_ownership(self):
    self.nav_turn_left(BASE, BASE / 1e9)
    self.assertEqual([send.dat[2] & 15 for send in self.send()], [6])
    self.assertTrue(self.arbiter.nav_owned)
    self.cs.rightBlinker = True  # driver cancels left and signals right
    self.assertEqual(self.send(BASE + 500_000_000), [])
    self.assertEqual((self.arbiter.nav_owned, self.arbiter.nav_owned_dir, self.arbiter.nav_turn_signal_pulse), (False, 0, False))
    state = messaging.new_message("carStateSP").carStateSP
    self.sm["navStateSP"].navState.distanceToManeuverM = 0xFFFFFFFF  # no valid distance: the manual-turn nav gate stands down
    self.adapter.publish_state(state, BASE + 500_000_000)
    self.assertFalse(state.laneTurnRightBlocked)  # the left route maneuver no longer restricts the manual right turn
    self.cs.rightBlinker, self.cs.leftBlinker = False, True
    self.send(BASE + 600_000_000)
    self.assertFalse(self.arbiter.nav_owned)  # released ownership does not return

  def test_nav_turn_aborts_and_releases_ownership_on_new_obstruction(self):
    for name, obstruct in (
      ("0x247 BLOCKED_LEFT", lambda now: setattr(self.adapter.lane_gate, "lane_status", 29) or setattr(self.adapter.lane_gate, "lane_status_ns", now)),
      ("leftBlindspot", lambda _now: setattr(self.cs, "leftBlindspot", True)),
      ("0x39B native left warning", lambda now: self.adapter.observe_can([(now, [das_status_frame(1, 0)])])),
    ):
      with self.subTest(name=name):
        self.setUp()
        self.nav_turn_left(BASE, BASE / 1e9)
        self.assertEqual([send.dat[2] & 15 for send in self.send()], [6])
        self.assertTrue(self.arbiter.nav_owned)
        now = BASE + 50_000_000
        self.arbiter.observe_frame(now, 0x249, stock(6), 1)
        obstruct(now)
        self.assertEqual(self.send(now), [])
        self.assertEqual((self.arbiter.nav_turn, self.arbiter.nav_owned, self.arbiter.nav_owned_dir), (0, False, 0))

    # Native 0x39B warning also blocks starting the nav turn even when cs.leftBlindspot is False.
    self.setUp()
    self.nav_turn_left(BASE, BASE / 1e9)
    self.adapter.observe_can([(BASE, [das_status_frame(2, 0)])])
    self.assertEqual(self.send(), [])
    self.assertFalse(self.arbiter.nav_owned)

  def turns(self, now=BASE):
    return [send.dat[2] & 15 for send in self.send(now)]

  def test_nav_turn_signal_ignores_lane_change_only_ch_blocks(self):
    # Route 82: NO_LANES (3), one-side-only (8/9), solid line (16, 0x247 11/16, 0x399 21/26/27), no lane (0x399 1/6/7) and
    # slow targets (20/21) restrict lane changes only. A junction turn still signals and the pulse is not cut short.
    blocks = ([("lane_status", s) for s in (3, 8, 9, 16)] + [("request_status", r) for r in (11, 16, 20, 21)] +
              [("auto_lane_status", a) for a in (1, 6, 7, 21, 26, 27)])
    for maneuver, turn in ((15, 6), (10, 2)):
      for key, value in blocks:
        with self.subTest(maneuver=maneuver, key=key, value=value):
          self.setUp()
          self.nav_turn_left(BASE, BASE / 1e9, maneuver)
          setattr(self.adapter.lane_gate, key, value)
          self.adapter.lane_gate.auto_lane_status_ns = BASE
          self.assertEqual(self.turns(), [turn])
          now = BASE + 50_000_000
          self.arbiter.observe_frame(now, 0x249, stock(6), 1)
          self.assertEqual(self.turns(now), [turn])
          self.assertTrue(self.arbiter.nav_turn_signal_pulse)

  def test_nav_turn_signal_held_by_obstruction_signals_once_clear(self):
    for owner, attr, blocked, clear in (
      ("lane_gate", "lane_status", 29, 10),  # 0x247 BLOCKED_LEFT
      ("lane_gate", "request_status", 7, 0),  # 0x247 left ultrasound blocked
      ("lane_gate", "auto_lane_status", 11, 0),  # 0x399 left-side obstacle
      ("cs", "leftBlindspot", True, False),
      ("stalk", "template_ns", BASE - 300_000_000, BASE - 300_000_000),  # stale 0x249 template; the next frame renews it
    ):
      with self.subTest(attr=attr):
        self.setUp()
        gate = self.adapter.lane_gate
        target = {"lane_gate": gate, "cs": self.cs, "stalk": self.arbiter.stalk}[owner]
        self.nav_turn_left(BASE, BASE / 1e9)
        gate.auto_lane_status_ns = BASE
        setattr(target, attr, blocked)
        self.assertEqual(self.send(), [])
        self.assertEqual(self.arbiter.nav_turn, 0)
        setattr(target, attr, clear)
        now = BASE + 100_000_000
        gate.lane_status_ns = gate.auto_lane_status_ns = now
        self.arbiter.observe_frame(now, 0x249, stock(6), 1)
        self.assertEqual(self.turns(now), [6])  # the held approach tap was not spent

  def test_nav_turn_retries_once_when_no_0x249_was_sent(self):
    for second_tx in (True, False):
      with self.subTest(second_tx=second_tx):
        self.setUp()
        self.nav_turn_left(BASE, BASE / 1e9)
        self.arbiter.stalk.last_counter = 5  # the fresh stock frame repeats an already-sent counter: nothing to send
        self.assertEqual(self.send(), [])
        self.assertEqual((self.arbiter.nav_turn, self.arbiter.lamp.tx), (-1, 0))
        starts, sent = {BASE}, []
        for k in range(1, 41):  # 50 ms steps for 2 s
          now = BASE + k * 50_000_000
          self.sm.recv_time["navStateSP"] = now / 1e9
          counter = (5 + k) & 15 if second_tx and k >= 8 else 5
          self.arbiter.observe_frame(now, 0x249, stock(counter), 1)
          sent += self.turns(now)
          if self.arbiter.nav_turn:
            starts.add(self.arbiter.lamp.since_ns)
        # The 0-frame pulse ends at 350 ms and re-arms once; the retry starts at 400 ms. A second 0-frame pulse is final.
        self.assertEqual(sorted(starts), [BASE, BASE + 400_000_000])
        self.assertEqual(bool(sent), second_tx)
        self.assertTrue(set(sent) <= {6})

  def test_nav_turn_retries_once_when_the_car_never_blinks(self):
    for case in ("unseen", "seen", "gas", "opposite", "ch_conflict"):
      with self.subTest(case=case):
        self.setUp()
        self.nav_turn_left(BASE, BASE / 1e9)
        self.assertEqual(self.turns(), [6])
        starts = {BASE}
        for k in range(1, 61):  # 50 ms steps for 3 s
          now = BASE + k * 50_000_000
          self.sm.recv_time["navStateSP"] = now / 1e9
          self.cs.leftBlinker = case == "seen" and k >= 6
          self.cs.gasPressed = case == "gas" and k == 10
          self.cs.rightBlinker = case == "opposite" and k == 10
          frames = [(0x249, stock((5 + k) & 15), 1)]
          if case == "ch_conflict" and k == 10:
            frames.append(intent_frame("right"))  # a fresh CH request for the other side
          self.adapter.observe_can([(now, frames)])
          self.send(now)
          if self.arbiter.nav_turn:
            starts.add(self.arbiter.lamp.since_ns)
        # Unseen: one retry 1.0 s after the first start, never a third. Seen, driver input or a conflict: no retry.
        self.assertEqual(sorted(starts), [BASE, BASE + 1_000_000_000] if case == "unseen" else [BASE])

  def junction_tick(self, k, *, speed=5., left=False, right=False, stalk=0, bits=0, distance=50, maneuver=15, reroute=False, valid=True):
    now = BASE + k * 100_000_000
    self.nav_turn_left(now, now / 1e9, maneuver)
    nav = self.sm["navStateSP"]
    self.sm.valid["navStateSP"] = valid
    nav.navState.distanceToManeuverM, nav.rerouting = distance, reroute
    self.cs.vEgo, self.cs.leftBlinker, self.cs.rightBlinker = speed, left, right
    self.adapter.observe_can([(now, [(0x249, stock(k & 15, stalk), 1), (0x311, warning(bits), 0)])])
    return self.turns(now)

  def test_driver_cancel_lasts_to_next_junction(self):
    for next_turn, expected in ((15, 6), (10, 2)):
      with self.subTest(next_turn=next_turn):
        self.setUp()
        self.assertEqual(self.junction_tick(0, distance=12), [6])
        self.assertEqual(self.junction_tick(1, left=True, bits=1, stalk=6, distance=12), [])
        for k in range(2, 25):
          self.assertEqual(self.junction_tick(k, speed=0., distance=(0xFFFFFFFF, 12, 81)[k % 3],
                                              maneuver=(10, 15)[k % 2], reroute=k % 4 == 0, valid=k % 5 != 0), [])
        for k in range(25, 51):
          self.assertEqual(self.junction_tick(k, distance=max(0, 12 - (k - 25) // 2)), [])
        for k in range(51, 55):
          self.assertEqual(self.junction_tick(k, distance=48, maneuver=next_turn), [])
        self.assertEqual(self.junction_tick(55, distance=46, maneuver=next_turn), [expected])

  def test_owned_stop_cancel_and_restart(self):
    self.assertEqual(self.junction_tick(0), [6])
    # Panda reports our TX on returned bus 0x81. The physical stalk then reports neutral.
    self.adapter.observe_can([(BASE, [(0x249, stock(1, 6), 0x81)])])
    for k in range(1, 6):
      self.junction_tick(k, left=True, bits=1)
    self.cs.brakePressed = True
    self.cc.latActive = False
    self.cs.standstill = True
    for k in range(6, 10):  # stopped within POST_START_CANCEL_GUARD_NS of the start tap: never merge a cancel into it
      self.assertEqual(self.junction_tick(k, speed=0.5, left=True, bits=1), [])
    self.assertEqual(self.junction_tick(10, speed=0.5, left=True, bits=1), [6])
    self.assertEqual(self.junction_tick(11, speed=0.), [])
    self.cs.brakePressed = self.cs.standstill = False
    self.assertEqual(self.junction_tick(12, reroute=True), [])
    self.assertEqual(self.junction_tick(13, maneuver=10), [])
    self.assertEqual(self.junction_tick(14, valid=False), [])
    self.assertEqual(self.junction_tick(15), [6])
    # Stop-and-go in the junction queue, without a stop count cap. Each stop cancel is a 2-frame burst (CANCEL_PULSE_NS at
    # 100 ms ticks) with the lamp lit throughout; each restart signals the turn again once the car really moves, so the car
    # never turns without a blinker and never leaves a stopped lamp on.
    k = 16
    for _ in range(6):
      for _ in range(11):  # creeping on with our lamp lit
        self.junction_tick(k, speed=1., left=True, bits=1)
        k += 1
      self.assertEqual([self.junction_tick(k + i, speed=0., left=True, bits=1) for i in range(3)], [[6], [6], []])
      k += 3
      self.assertEqual(self.junction_tick(k, speed=0.), [])
      self.assertEqual(self.junction_tick(k + 1, speed=1.), [])  # creep below TURN_RESTART_SPEED: not yet a restart
      self.assertEqual(self.junction_tick(k + 2, speed=1.5), [6])
      k += 3

  def test_same_side_restart_drops_stale_stop_cancel(self):
    # A same-side restart after a stop cancel was armed and sent must not inherit it: an inherited stop_ok skips the
    # re-init in _track_nav_stop, so stop_armed would block the next stop cancel and stop_sent could re-arm the junction tap.
    L = self.arbiter.lamp
    L.dir, L.stop_ok, L.stop_turn, L.stop_armed, L.stop_sent = LEFT, True, True, True, True
    self.arbiter._start_pulse(Owner.NAV_TURN, LEFT, BASE)
    self.assertEqual((L.stop_ok, L.stop_turn, L.stop_armed, L.stop_sent), (False, False, False, False))
    self.assertFalse(hasattr(self.arbiter, '_stop_rearm'))

  def stopped_nav_lamp(self, steer_touch=True):
    """C3 R20 seg 5-6: a 48 m junction tap lights the left lamp (echoed on 0x81), the driver briefly touches the wheel, the car stops."""
    self.assertEqual(self.junction_tick(0, speed=3.2, distance=48), [6])
    self.adapter.observe_can([(BASE, [(0x249, stock(1, 6), 0x81)])])
    for k in range(1, 20):
      self.cs.steeringPressed = steer_touch and k == 6
      sent = self.junction_tick(k, speed=3.2 if k < 15 else 1.5, left=True, bits=1, distance=48)
      self.assertEqual(sent, [6] if k < 4 else [])  # the 350 ms start pulse, then nothing while driving on
      if k == 6:
        self.assertEqual(self.arbiter.nav_owned, not steer_touch)  # the steering touch still takes navigation ownership back
    self.cs.steeringPressed = False

  def test_steering_touch_keeps_stop_cancel_for_nav_lamp(self):
    self.stopped_nav_lamp()
    self.cs.steeringPressed = True  # held steering defers the cancel without spending it
    self.assertEqual(self.junction_tick(20, speed=0., left=True, bits=1), [])
    self.cs.steeringPressed = False
    for k in (21, 22):  # the cancel burst lasts CANCEL_PULSE_NS, not one frame
      self.assertEqual(self.junction_tick(k, speed=0., left=True, bits=1), [6])
    self.assertEqual(self.junction_tick(23, speed=0., left=True, bits=1), [])
    self.assertEqual(self.junction_tick(24, speed=0., left=True, bits=1), [])
    for k in range(25, 60):  # lamp off: nothing more while stopped
      self.assertEqual(self.junction_tick(k, speed=0.), [])

  def test_stop_cancel_retries_while_the_lamp_stays_on(self):
    self.stopped_nav_lamp()
    sent = [k for k in range(20, 70) if self.junction_tick(k, speed=0., left=True, bits=1)]
    self.assertEqual(sent, [20, 21, 30, 31, 40, 41])  # two retries 1 s apart, never a fourth burst

  def test_physical_stalk_ends_stop_cancel(self):
    self.stopped_nav_lamp(steer_touch=False)
    self.junction_tick(20, speed=0., left=True, bits=1, stalk=6)  # the driver moves the stalk to the same side
    for k in range(21, 40):
      self.assertEqual(self.junction_tick(k, speed=0., left=True, bits=1), [])

  def test_corrupt_0x311_pauses_stop_cancel(self):
    self.stopped_nav_lamp()
    corrupt = bytearray(warning(1))
    corrupt[0] ^= 0xFF  # fails its checksum: the lamp state can't be verified
    sent = []
    for k in range(20, 70):
      if self.junction_tick(k, speed=0., left=True, bits=1):
        sent.append(k)
      if k == 20:
        self.adapter.observe_can([(BASE + k * 100_000_000 + 50_000_000, [(0x311, bytes(corrupt), 0)])])
    self.assertEqual(sent, [20, 30, 31, 40, 41])  # this burst stops at once; the same 3-burst budget resumes on a valid 0x311

  def test_stop_leaves_manual_and_hazards_alone(self):
    for bits, left, right in ((1, True, False), (4, False, True), (5, True, True)):
      self.setUp()
      self.assertEqual(self.junction_tick(0, left=left, right=right, bits=bits), [])
      self.assertEqual(self.junction_tick(1, speed=0., left=left, right=right, bits=bits), [])

  def test_manual_takeover_of_same_side_before_stop(self):
    for automatic in (False, True):
      with self.subTest(automatic=automatic):
        self.setUp()
        if automatic:
          self.assertEqual(self.junction_tick(0), [6])
        self.assertEqual(self.junction_tick(1, left=True, bits=1, stalk=6), [])
        self.assertEqual(self.junction_tick(2, speed=0., left=True, bits=1), [])
        self.assertEqual(self.junction_tick(3, reroute=True), [])
        self.assertEqual(self.junction_tick(4), [])
