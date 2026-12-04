from types import SimpleNamespace as S
from unittest import TestCase
from unittest.mock import patch

from openpilot.cereal import messaging, log
from openpilot.sunnypilot.selfdrive.controls.lib.desire_helper_sp import DesireHelperSP as DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Action
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import BASE, lane_frame, make_adapter, no_nav_sm
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_tesla_ch_overtake import lanes_frame
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signal_arbiter import Owner


class TestTurnVeto(TestCase):
  def setUp(self):
    with patch("openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change.Params") as params:
      params.return_value.get.return_value = 0
      params.return_value.get_bool.return_value = False
      self.dh = DesireHelper()
    self.dh.alc.update_params = lambda: None
    self.dh.lane_turn_controller.update_params = lambda: None
    self.dh.lane_turn_controller.enabled = True
    self.dh.lane_turn_controller.lane_turn_value = 8.5
    self.cs = S(vEgo=5., leftBlinker=True, rightBlinker=False, leftBlindspot=False,
                rightBlindspot=False, steeringPressed=False, steeringTorque=0., brakePressed=False)

  def test_veto_delays_current_signal_without_changing_it(self):
    self.dh.update(self.cs, True, 1., left_turn_blocked=True)
    self.assertEqual(self.dh.desire, log.Desire.none)
    self.assertTrue(self.cs.leftBlinker)
    self.dh.update(self.cs, True, 1., right_turn_blocked=True)
    self.assertEqual(self.dh.desire, log.Desire.turnLeft)
    self.dh.lane_turn_controller.enabled = False
    self.dh.update(self.cs, True, 1.)
    self.dh.lane_turn_controller.enabled = True
    self.dh.update(self.cs, True, 1., left_turn_blocked=True)
    self.assertEqual(self.dh.desire, log.Desire.none)
    self.dh.update(self.cs, True, 1.)
    # A later CH veto cannot withdraw an already issued turn; real BSM still can.
    self.dh.update(self.cs, True, 1., left_turn_blocked=True)
    self.assertEqual(self.dh.desire, log.Desire.turnLeft)
    self.cs.leftBlindspot = True
    self.dh.update(self.cs, True, 1.)
    self.assertEqual(self.dh.desire, log.Desire.none)

  def test_no_cached_request_after_cancel_direction_change_or_takeover(self):
    self.dh.update(self.cs, True, 1., left_turn_blocked=True)
    self.cs.leftBlinker = False
    self.dh.update(self.cs, True, 1.)
    self.assertEqual(self.dh.desire, log.Desire.none)
    self.cs.rightBlinker = True
    self.dh.update(self.cs, True, 1., right_turn_blocked=True)
    self.assertEqual(self.dh.desire, log.Desire.none)
    self.dh.update(self.cs, False, 1.)
    self.assertEqual(self.dh.desire, log.Desire.none)
    self.cs.steeringPressed = True
    self.dh.update(self.cs, True, 1.)
    self.assertEqual(self.dh.desire, log.Desire.none)
    self.cs.steeringPressed = False
    # A lane-change road edge (near curb) is not a junction-turn obstruction.
    self.dh.update(self.cs, True, 1., right_edge_detected=True)
    self.assertEqual(self.dh.desire, log.Desire.turnRight)

  def test_cancelled_turn_does_not_reissue_on_steering_release(self):
    self.dh.update(self.cs, True, 1.)
    self.assertEqual(self.dh.desire, log.Desire.turnLeft)

    for steering_pressed in (True, False, True, False):
      self.cs.steeringPressed = steering_pressed
      self.dh.update(self.cs, True, 1.)
      self.assertEqual(self.dh.desire, log.Desire.none)
      self.assertTrue(self.cs.leftBlinker)

    self.cs.leftBlinker = False
    self.dh.update(self.cs, True, 1.)
    self.cs.leftBlinker = True
    self.dh.update(self.cs, True, 1.)
    self.assertEqual(self.dh.desire, log.Desire.turnLeft)

  def run_tesla(self, ticks=20, **kwargs):
    desires = []
    for _ in range(ticks):
      self.dh.update(self.cs, True, 1., lane_change_speed_min=0., **kwargs)
      desires.append(self.dh.desire)
    return desires

  def nudgeless(self):
    self.dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
    self.dh.alc.lane_change_recheck = False

  def test_cancelled_low_speed_turn_never_becomes_lane_change(self):
    self.nudgeless()
    self.assertEqual(self.run_tesla(1), [log.Desire.turnLeft])
    self.cs.steeringPressed, self.cs.steeringTorque = True, 1.  # driver steers toward the turn: a lane-change nudge
    desires = self.run_tesla()
    self.cs.steeringPressed = False
    desires += self.run_tesla()
    self.assertEqual(set(desires), {log.Desire.none})
    self.assertEqual(self.dh.lane_change_state, LaneChangeState.off)

  def test_blocked_low_speed_turn_never_becomes_lane_change(self):
    self.nudgeless()
    self.assertEqual(set(self.run_tesla(left_turn_blocked=True)), {log.Desire.none})
    self.assertEqual(self.dh.lane_change_state, LaneChangeState.off)

  def test_low_speed_lane_change_without_lane_turn_desire(self):
    self.nudgeless()
    self.dh.lane_turn_controller.enabled = False
    self.assertIn(log.Desire.laneChangeLeft, self.run_tesla())

  def test_lane_change_above_turn_band(self):
    self.nudgeless()
    self.cs.vEgo = 9.
    self.assertIn(log.Desire.laneChangeLeft, self.run_tesla())

  def test_ch_turn_semantics_freshness_and_navigation_cancel(self):
    # CH reception is off (configure_ch not called): only physical obstructions and nav gate laneTurn*Blocked.
    adapter = TeslaCardAdapter('tesla', S(CS=None), no_nav_sm())
    state = messaging.new_message('carStateSP').carStateSP
    adapter.lane_gate.lane_status_ns = 1_000_000_000
    for status in range(64):
      adapter.lane_gate.lane_status = status
      adapter.publish_state(state, 1_000_000_001)
      self.assertEqual(state.laneTurnLeftBlocked, status in (14, 29, 36), status)
      self.assertEqual(state.laneTurnRightBlocked, status in (14, 30, 36), status)
    adapter.lane_gate.lane_status = 2
    adapter.lane_gate.request_status = 20  # Slow adjacent-lane target is a lane-change condition.
    adapter.lane_gate.auto_lane_status_ns = 1_000_000_000
    for status in (0, 11, 12, 13, 14, 22, 24):
      adapter.lane_gate.auto_lane_status = status
      adapter.publish_state(state, 1_000_000_001)
      self.assertEqual(state.laneTurnLeftBlocked, status in (11, 13, 22))
      self.assertEqual(state.laneTurnRightBlocked, status in (12, 14, 24))
    adapter.lane_gate.auto_lane_status_ns = 0
    adapter.lane_gate.lane_status = 29
    adapter.publish_state(state, 1_750_000_001)
    self.assertFalse(state.laneTurnLeftBlocked)
    adapter.publish_state(state, 999_999_999)
    self.assertFalse(state.laneTurnLeftBlocked)
    nav = messaging.new_message('navStateSP').navStateSP
    sm = S(valid={'navStateSP': True}, logMonoTime={'navStateSP': 1_000_000_000})
    class SM(dict):
      valid = sm.valid
      logMonoTime = sm.logMonoTime
    adapter.lane_gate.sm = SM(navStateSP=nav)
    lamp = adapter.turn_signals.lamp
    lamp.owner, lamp.lease_until = Owner.NAV_TURN, 1  # nav owns the lamp with a junction-turn tap
    adapter.publish_state(state, 1_000_000_001)
    self.assertTrue(state.laneTurnLeftBlocked)
    self.assertTrue(state.laneTurnRightBlocked)
    nav.phoneLocationOk = nav.routeOk = nav.hasNavState = nav.navState.onRoute = True
    nav.navState.maneuverType = 15
    adapter.lane_gate.lane_status = 2  # Low speed / missing lanes / inactive stock AP are normal at junctions.
    adapter.publish_state(state, 1_000_000_001)
    self.assertFalse(state.laneTurnLeftBlocked)
    self.assertTrue(state.laneTurnRightBlocked)

  def test_turn_available_is_the_physical_turn_veto(self):
    """The navigation junction-turn tap uses turn_available: physical obstructions only. With CH lane-change blocks out of
    play (CH reception off) and no nav, laneTurn*Blocked reduces to the same verdict."""
    adapter = TeslaCardAdapter('tesla', S(CS=None), no_nav_sm())
    gate = adapter.lane_gate
    state = messaging.new_message('carStateSP').carStateSP
    now = 1_000_000_001

    def apply(lane=10, request=0, auto=0, stamp=1_000_000_000):
      gate.lane_status, gate.request_status, gate.auto_lane_status = lane, request, auto
      gate.lane_status_ns = gate.auto_lane_status_ns = stamp

    cases = ([{'lane': s} for s in range(64)] + [{'request': r} for r in range(32)] + [{'auto': a} for a in range(32)])
    for case in cases:
      apply(**case)
      adapter.publish_state(state, now)
      self.assertEqual(gate.allows(Action.JUNCTION_TURN, -1, now), not state.laneTurnLeftBlocked, case)
      self.assertEqual(gate.allows(Action.JUNCTION_TURN, 1, now), not state.laneTurnRightBlocked, case)
      # The post-lane-change blinker cancel reads turn_available as the physical-obstacle verdict: it must match laneChange*Obstacle.
      self.assertEqual((state.laneChangeLeftObstacle, state.laneChangeRightObstacle),
                       (state.laneTurnLeftBlocked, state.laneTurnRightBlocked), case)
    # Route 82: NO_LANES, one-side-only, solid line, lane-marking type and slow targets restrict lane changes, not turns.
    # 0x399 1/6/7 are shown with 0x247 4: an explicit fresh 0x247 permission (10) outranks them.
    for case in ({'lane': 3}, {'lane': 8}, {'lane': 9}, {'lane': 16}, {'request': 11}, {'request': 16}, {'request': 20},
                 {'request': 21}, {'lane': 4, 'auto': 1}, {'lane': 4, 'auto': 6}, {'lane': 4, 'auto': 7}, {'auto': 21}, {'auto': 26}, {'auto': 27}):
      apply(**case)
      self.assertTrue(gate.allows(Action.JUNCTION_TURN, -1, now) and gate.allows(Action.JUNCTION_TURN, 1, now), case)
      self.assertFalse(gate.allows(Action.CH_0X24A, -1, now) and gate.allows(Action.CH_0X24A, 1, now), case)
    # Physical obstructions still block the obstructed side only (14/36 both sides).
    for case, left, right in (({'lane': 14}, False, False), ({'lane': 36}, False, False), ({'lane': 29}, False, True),
                              ({'lane': 30}, True, False), ({'request': 7}, False, True), ({'request': 8}, False, True),
                              ({'request': 10}, False, True), ({'request': 12}, True, False), ({'request': 13}, True, False),
                              ({'request': 15}, True, False), ({'auto': 11}, False, True), ({'auto': 13}, False, True),
                              ({'auto': 15}, False, True), ({'auto': 22}, False, True), ({'auto': 23}, False, True),
                              ({'auto': 12}, True, False), ({'auto': 14}, True, False), ({'auto': 16}, True, False),
                              ({'auto': 24}, True, False), ({'auto': 25}, True, False)):
      apply(**case)
      self.assertEqual((gate.allows(Action.JUNCTION_TURN, -1, now), gate.allows(Action.JUNCTION_TURN, 1, now)), (left, right), case)
    # Stale or never-seen CH data fails open; a switched-off check no longer blocks.
    apply(lane=29, stamp=now - 800_000_000)
    self.assertTrue(gate.allows(Action.JUNCTION_TURN, -1, now))
    apply(lane=29, stamp=0)
    self.assertTrue(gate.allows(Action.JUNCTION_TURN, -1, now))
    apply(auto=11)
    gate.checks["TeslaLaneSideCheck"] = False
    self.assertTrue(gate.allows(Action.JUNCTION_TURN, -1, now))

  def test_outer_lane_turn_through_0x239_no_lane(self):
    # Leftmost lane at a junction, no nav: fresh 0x239 reports no lane on the left. That holds a lane change, never the turn.
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(4), lanes_frame(left=False)])])
    state = messaging.new_message('carStateSP').carStateSP
    adapter.publish_state(state, BASE + 1)
    self.assertIn("0x239 reports no lane on this side", describe_lane_gate(state.teslaLaneGate, 'Left')[0])
    self.assertFalse(state.laneChangeLeftAllowed)
    self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
    self.dh.update(self.cs, True, 1., left_turn_blocked=state.laneTurnLeftBlocked)
    self.assertEqual(self.dh.desire, log.Desire.turnLeft)
