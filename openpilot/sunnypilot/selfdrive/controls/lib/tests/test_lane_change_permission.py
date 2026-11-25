from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate, disabled_check_keys

PEER = "11:22:33:44:55:66"
STAMP = 1_000_000_000

class SM(dict):
  updated = {'bleTurnIntent': True}
  valid = {'bleTurnIntent': True}

class TestLanePermission(OpenpilotTestCase):
  def test_ch_availability_all_states_expiry_and_source(self):
    message = messaging.new_message('bleTurnIntent', valid=True)
    intent = message.bleTurnIntent
    intent.sourceAddress = PEER
    intent.receivedNanos = STAMP
    sm = SM(bleTurnIntent=intent)
    sm.valid = {'bleTurnIntent': True}
    adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), sm)
    adapter.turn_signals.set_ble_peer(True, PEER)
    state = messaging.new_message('carStateSP').carStateSP
    for status in range(64):
      intent.laneChangeState = status
      intent.laneChangeReceivedNanos = STAMP + status
      adapter.update_context()
      adapter.publish_state(state, STAMP + 100)
      # The stock speed, lane-line, and same-side in-progress states do not add an openpilot restriction.
      assert state.laneChangeLeftAllowed == (status in (0, 2, 3, 4, 8, 10, 27)), status
      assert state.laneChangeRightAllowed == (status in (0, 2, 3, 4, 9, 10, 28)), status
    # Only an explicit, fresh CH status may block: no/expired/foreign/invalid data leaves lane changes allowed.
    intent.laneChangeState = 1
    intent.laneChangeReceivedNanos = STAMP + 100
    adapter.update_context()
    adapter.publish_state(state, STAMP + 101)
    assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed
    adapter.publish_state(state, STAMP + 750_000_101)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    blocks, ignored = describe_lane_gate(state.teslaLaneGate, 'Left')
    assert not blocks and '0x247 data is stale' in ignored[0]
    adapter.publish_state(state, STAMP - 1)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    intent.sourceAddress = 'wrong-peer'
    adapter.update_context()
    adapter.publish_state(state, STAMP + 101)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    intent.sourceAddress = PEER
    adapter.update_context()
    adapter.publish_state(state, STAMP + 101)
    assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed
    sm.valid['bleTurnIntent'] = False
    adapter.update_context()
    adapter.publish_state(state, STAMP + 101)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    sm.valid['bleTurnIntent'] = True
    adapter.update_context()
    adapter.lane_gate.checks['TeslaLanePermissionCheck'] = False
    adapter.publish_state(state, STAMP + 101)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert describe_lane_gate(state.teslaLaneGate, 'Left')[1] == ['0x247 availability=1: Road not suitable']
    assert disabled_check_keys(state.teslaLaneGate.disabledChecksMask) == ['TeslaLanePermissionCheck']
    # Reason text is built on demand only: the 100 Hz message carries no strings.
    assert not any(len(getattr(state, f)) for f in ('laneChangeLeftBlockReasons', 'laneChangeRightBlockReasons',
                                                    'laneChangeLeftIgnoredReasons', 'laneChangeRightIgnoredReasons',
                                                    'laneChangeDisabledChecks'))

  def test_permission_only_starts_maneuver_and_bsm_still_rechecks(self):
    for left in (True, False):
      dh = DesireHelper()
      dh.alc.update_params = lambda: None
      dh.alc.lane_change_set_timer = AutoLaneChangeMode.HALF_SECOND
      dh.alc.lane_change_recheck = True
      dh.lane_turn_controller.update_params = lambda: None
      dh.lane_turn_controller.enabled = False
      cs = SimpleNamespace(vEgo=15., leftBlinker=left, rightBlinker=not left,
                           leftBlindspot=False, rightBlindspot=False, brakePressed=False,
                           steeringPressed=False, steeringTorque=0.)
      for _ in range(20):
        dh.update(cs, True, 1., left_lane_allowed=False, right_lane_allowed=False, lane_change_speed_min=0.)
      assert dh.lane_change_state == LaneChangeState.preLaneChange
      dh.update(cs, True, 1., left_lane_allowed=left, right_lane_allowed=not left, lane_change_speed_min=0.)
      assert dh.lane_change_state == LaneChangeState.laneChangeStarting
      dh.update(cs, True, 1., left_lane_allowed=False, right_lane_allowed=False, lane_change_speed_min=0.)
      assert dh.lane_change_state == LaneChangeState.laneChangeStarting
      cs.leftBlindspot, cs.rightBlindspot = left, not left
      dh.update(cs, True, 1., left_lane_allowed=True, right_lane_allowed=True, lane_change_speed_min=0.)
      assert dh.lane_change_state == LaneChangeState.preLaneChange
      assert dh.desire == 0

  def test_modeld_desire_helper_wiring(self):
    from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_SPEED_MIN, update_desire_helper

    class SM(dict):
      fresh = True
      def all_checks(self, _):
        return self.fresh

    state = messaging.new_message('carStateSP').carStateSP
    state.laneChangeLeftAllowed = state.laneChangeRightObstacle = state.laneTurnLeftBlocked = True
    sm = SM(carStateSP=state, carState='cs', carControl=SimpleNamespace(latActive=True))
    for brand, fresh, allowed, speed, obstacles, turn_blocked in (
      ('tesla', True, (True, False), 0., (False, True), (True, False)),
      ('tesla', False, (True, True), 0., (False, False), (False, False)),  # stale/missing CH fails open
      ('toyota', False, (True, True), LANE_CHANGE_SPEED_MIN, (False, False), (False, False)),
    ):
      dh = Mock()
      sm.fresh = fresh
      update_desire_helper(dh, sm, brand, .5, False, True)
      args, kwargs = dh.update.call_args
      assert args == ('cs', True, .5, False, True, *allowed), brand
      assert kwargs == {'lane_change_speed_min': speed, 'left_obstacle': obstacles[0], 'right_obstacle': obstacles[1],
                        'left_turn_blocked': turn_blocked[0], 'right_turn_blocked': turn_blocked[1]}, (brand, fresh)

  def test_old_party_status_is_not_a_blocker(self):
    adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), {})
    adapter.ambient = Mock()
    adapter.lighting_parser = None
    adapter.observe_can([(STAMP, [(0x39b, bytes(8), 2)])])
    state = messaging.new_message('carStateSP').carStateSP
    adapter.publish_state(state, STAMP + 1)
    # Without CH data nothing explicit blocks; party-bus 0x39B is never used as the 0x247 source.
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert describe_lane_gate(state.teslaLaneGate, 'Left') == ([], ['0x247 no valid data received'])
    assert describe_lane_gate(state.teslaLaneGate, 'Right') == ([], ['0x247 no valid data received'])
