from types import SimpleNamespace
from unittest.mock import Mock

from opendbc.can import CANPacker
from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter


class TestLanePermission(OpenpilotTestCase):
  def test_wait_then_allow_both_directions(self):
    for left in (True, False):
      dh = DesireHelper()
      dh.alc.update_params = lambda: None
      dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
      cs = SimpleNamespace(vEgo=2., leftBlinker=left, rightBlinker=not left,
                           leftBlindspot=False, rightBlindspot=False, brakePressed=False,
                           steeringPressed=True, steeringTorque=1 if left else -1)
      for _ in range(100):
        dh.update(cs, True, 1., lane_change_speed_min=0., left_lane_allowed=False, right_lane_allowed=False)
      assert dh.lane_change_state == LaneChangeState.preLaneChange
      dh.update(cs, True, 1., lane_change_speed_min=0., left_lane_allowed=left, right_lane_allowed=not left)
      assert dh.lane_change_state == LaneChangeState.laneChangeStarting
      dh.update(cs, True, 1., lane_change_speed_min=0., left_lane_allowed=False, right_lane_allowed=False)
      assert dh.lane_change_state == LaneChangeState.preLaneChange
      assert dh.desire == 0
      dh.update(cs, True, 1., lane_change_speed_min=0., left_lane_allowed=left, right_lane_allowed=not left)
      assert dh.lane_change_state == LaneChangeState.laneChangeStarting
      cs.leftBlindspot, cs.rightBlindspot = left, not left
      dh.update(cs, True, 1., lane_change_speed_min=0., left_lane_allowed=left, right_lane_allowed=not left)
      assert dh.lane_change_state == LaneChangeState.preLaneChange
      assert dh.desire == 0

  def test_all_oem_states_and_expiry(self):
    adapter = TeslaCardAdapter("tesla", SimpleNamespace(CS=None), {})
    adapter.ambient = Mock()
    adapter.lighting_parser = None
    state = messaging.new_message("carStateSP").carStateSP
    packer = CANPacker("tesla_model3_party")
    for status in range(32):
      payload = packer.make_can_msg("DAS_status", 2, {"DAS_autoLaneChangeState": status, "DAS_statusCounter": status % 16})[1]
      adapter.observe_can([(1_000_000_000, [(0x39b, payload, 2)])])
      adapter.publish_state(state, 1_000_000_001)
      assert state.laneChangeLeftAllowed == (status in (0, 1, 6, 8, 9))
      assert state.laneChangeRightAllowed == (status in (0, 1, 7, 8, 10))
    adapter.lane_status = 8
    adapter.publish_state(state, 1_750_000_001)
    assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed

    bad = bytearray(packer.make_can_msg("DAS_status", 2, {"DAS_autoLaneChangeState": 8})[1])
    bad[7] ^= 1
    adapter.observe_can([(2_000_000_000, [(0x39b, bytes(bad), 2)])])
    adapter.publish_state(state, 2_000_000_001)
    assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed

  def test_no_lanes_status_allows_but_blindspot_still_blocks(self):
    adapter = TeslaCardAdapter("tesla", SimpleNamespace(CS=None), {})
    adapter.ambient = Mock()
    adapter.lighting_parser = None
    state = messaging.new_message("carStateSP").carStateSP
    payload = CANPacker("tesla_model3_party").make_can_msg("DAS_status", 2, {"DAS_autoLaneChangeState": 1})[1]
    adapter.observe_can([(1_000_000_000, [(0x39b, payload, 2)])])
    adapter.publish_state(state, 1_000_000_001)
    for left in (True, False):
      dh = DesireHelper()
      dh.alc.update_params = lambda: None
      dh.alc.lane_change_set_timer = AutoLaneChangeMode.HALF_SECOND
      dh.lane_turn_controller.update_params = lambda: None
      dh.lane_turn_controller.enabled = False
      cs = SimpleNamespace(vEgo=15., leftBlinker=left, rightBlinker=not left,
                           leftBlindspot=False, rightBlindspot=False, brakePressed=False,
                           steeringPressed=False, steeringTorque=0.)
      for _ in range(20):
        dh.update(cs, True, 1., left_lane_allowed=state.laneChangeLeftAllowed,
                  right_lane_allowed=state.laneChangeRightAllowed, lane_change_speed_min=0.)
      assert dh.lane_change_state == LaneChangeState.laneChangeStarting
      cs.leftBlindspot, cs.rightBlindspot = left, not left
      dh.update(cs, True, 1., left_lane_allowed=state.laneChangeLeftAllowed,
                right_lane_allowed=state.laneChangeRightAllowed, lane_change_speed_min=0.)
      assert dh.lane_change_state == LaneChangeState.preLaneChange
      assert dh.desire == 0
