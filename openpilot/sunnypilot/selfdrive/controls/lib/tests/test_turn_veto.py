from types import SimpleNamespace as S
from unittest import TestCase
from unittest.mock import patch

from openpilot.cereal import messaging, log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter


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
    adapter = TeslaCardAdapter('tesla', S(CS=None), {})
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
    adapter.turn_signals.nav_owned = True
    adapter.turn_signals.nav_turn_signal_pulse = True
    adapter.publish_state(state, 1_000_000_001)
    self.assertTrue(state.laneTurnLeftBlocked)
    self.assertTrue(state.laneTurnRightBlocked)
    nav.phoneLocationOk = nav.routeOk = nav.hasNavState = True
    nav.navState.maneuverType = 15
    adapter.lane_gate.lane_status = 2  # Low speed / missing lanes / inactive stock AP are normal at junctions.
    adapter.publish_state(state, 1_000_000_001)
    self.assertFalse(state.laneTurnLeftBlocked)
    self.assertTrue(state.laneTurnRightBlocked)
