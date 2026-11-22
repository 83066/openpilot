from types import SimpleNamespace
from unittest.mock import Mock, patch

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.car.tesla import ble_turn_intentd
from openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent import decode_notification
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import CHECK_BITS, describe_lane_gate, disabled_check_keys
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode

PEER = '11:22:33:44:55:66'
STAMP = 1_000_000_000

class SM(dict):
  updated = {'bleTurnIntent': True}
  valid = {'bleTurnIntent': True}


def packet(address, value, stamp=STAMP, flags=0, dlc=8):
  import struct
  raw = struct.pack('<IBB8sBBI', address, dlc, flags, value.to_bytes(8, 'little'), 0, 0, 1000)
  return {**decode_notification(raw), 'received_ns': stamp}


def reason_text(state):
  return '\n'.join(reason for side in ('Left', 'Right') for reasons in describe_lane_gate(state.teslaLaneGate, side)
                   for reason in reasons)


def publish_frames(frames):
  publisher = Mock()
  with patch.object(ble_turn_intentd, 'Params') as params, \
       patch.object(ble_turn_intentd.messaging, 'PubMaster', return_value=publisher), \
       patch.object(ble_turn_intentd, 'receive', return_value=iter(frames)):
    params.return_value.get.return_value = PEER
    ble_turn_intentd.main()
  return [c.args[1] for c in publisher.send.call_args_list]


class TestObstaclePath(OpenpilotTestCase):
  def test_packets_cache_card_desire_and_display(self):
    for req, alc, left_blocked, right_blocked in (
      (0, 0, False, False), (20, 0, True, False), (21, 0, False, True),
      (0, 11, True, False), (0, 12, False, True), (0, 13, True, False),
      (0, 14, False, True), (0, 22, True, False), (0, 24, False, True),
      (20, 24, True, True), (21, 14, False, True),
    ):
      frames = publish_frames([packet(0x247, (10 << 50) | (req << 40)),
                               packet(0x399, alc << 46), packet(0x331, 0, STAMP + 1)])
      # The latest unrelated notification must retain both independently timestamped states.
      sm = SM(bleTurnIntent=frames[-2].bleTurnIntent)
      adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), sm)
      adapter.turn_signals.set_ble_peer(True, PEER)
      adapter.update_context()
      state = messaging.new_message('carStateSP').carStateSP
      adapter.publish_state(state, STAMP + 1)
      assert (state.laneChangeLeftAllowed, state.laneChangeRightAllowed) == (not left_blocked, not right_blocked)
      assert (state.laneChangeLeftObstacle, state.laneChangeRightObstacle) == (left_blocked, right_blocked)
      cs = SimpleNamespace(vEgo=15., leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
                           brakePressed=False, steeringPressed=False, steeringTorque=0.)
      lines = reason_text(state)
      if req:
        assert f'0x247 request status={req}' in lines
      if alc:
        assert f'0x399 lane change status={alc}' in lines
      for left, blocked in ((True, left_blocked), (False, right_blocked)):
        dh = DesireHelper()
        dh.alc.update_params = lambda: None
        dh.alc.lane_change_set_timer = AutoLaneChangeMode.HALF_SECOND
        dh.alc.lane_change_recheck = True
        dh.lane_turn_controller.update_params = lambda: None
        dh.lane_turn_controller.enabled = False
        cs.leftBlinker, cs.rightBlinker = left, not left
        for _ in range(20):
          dh.update(cs, True, 1., left_lane_allowed=state.laneChangeLeftAllowed,
                    right_lane_allowed=state.laneChangeRightAllowed, lane_change_speed_min=0.,
                    left_obstacle=state.laneChangeLeftObstacle, right_obstacle=state.laneChangeRightObstacle)
        assert dh.lane_change_state == (LaneChangeState.preLaneChange if blocked else LaneChangeState.laneChangeStarting)
        if blocked:
          dh.lane_change_state = LaneChangeState.laneChangeStarting
          dh.update(cs, True, 1., left_obstacle=left_blocked, right_obstacle=right_blocked)
          assert dh.lane_change_state == LaneChangeState.preLaneChange
          assert dh.desire == 0
          dh.alc.lane_change_recheck = False
          dh.lane_change_state = LaneChangeState.laneChangeStarting
          dh.update(cs, True, 1., left_obstacle=left_blocked, right_obstacle=right_blocked)
          assert dh.lane_change_state == LaneChangeState.laneChangeStarting
      # Disconnection revokes cached reasons; without explicit CH data nothing blocks.
      sm['bleTurnIntent'] = frames[-1].bleTurnIntent
      adapter.update_context()
      adapter.publish_state(state, STAMP + 2)
      assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
      assert not state.laneChangeLeftObstacle and not state.laneChangeRightObstacle
      assert '0x247 no valid data received' in reason_text(state)

  def test_availability_reasons_and_expiry(self):
    frames = publish_frames([packet(0x247, (8 << 50) | (21 << 40)), packet(0x399, 14 << 46)])
    sm = SM(bleTurnIntent=frames[-2].bleTurnIntent)
    adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), sm)
    adapter.turn_signals.set_ble_peer(True, PEER)
    adapter.update_context()
    state = messaging.new_message('carStateSP').carStateSP
    adapter.publish_state(state, STAMP + 1)
    assert len(describe_lane_gate(state.teslaLaneGate, 'Right')[0]) == 3
    assert state.laneChangeLeftAllowed
    adapter.lane_gate.checks['TeslaLanePermissionCheck'] = False
    adapter.publish_state(state, STAMP + 1)
    assert not state.laneChangeRightAllowed  # Availability switch cannot bypass an obstacle.
    assert len(describe_lane_gate(state.teslaLaneGate, 'Right')[0]) == 2
    assert disabled_check_keys(state.teslaLaneGate.disabledChecksMask) == ['TeslaLanePermissionCheck']
    adapter.publish_state(state, STAMP + 750_000_001)
    assert state.laneChangeRightAllowed and not state.laneChangeRightObstacle
    adapter.lane_gate.checks['TeslaLanePermissionCheck'] = True
    adapter.publish_state(state, STAMP + 750_000_001)
    assert state.laneChangeRightAllowed and describe_lane_gate(state.teslaLaneGate, 'Right') == ([], ['0x247 data is stale'])
    assert describe_lane_gate(state.teslaLaneGate, 'Right', tr_fn=lambda text: f'<{text}>')[1] == ['<0x247 data is stale>']
    sm['bleTurnIntent'].sourceAddress = 'wrong-peer'
    adapter.update_context()
    adapter.publish_state(state, STAMP + 1)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert not state.laneChangeLeftObstacle and not state.laneChangeRightObstacle

  def test_each_obstacle_switch_both_sides(self):
    for key, request, status in [('TeslaLaneRequestCheck', 20, 0), ('TeslaLaneRequestCheck', 21, 0),
                                 ('TeslaLaneSideCheck', 0, 11), ('TeslaLaneSideCheck', 0, 12),
                                 ('TeslaLaneFrontCheck', 0, 13), ('TeslaLaneFrontCheck', 0, 14),
                                 ('TeslaLaneTtcCheck', 0, 22), ('TeslaLaneTtcCheck', 0, 24)]:
      adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), {})
      gate = adapter.lane_gate
      gate.lane_status, gate.lane_status_ns = 10, STAMP
      gate.request_status, gate.auto_lane_status, gate.auto_lane_status_ns = request, status, STAMP
      side = 'Left' if request == 20 or status in (11, 13, 22) else 'Right'
      state = messaging.new_message('carStateSP').carStateSP
      for enabled in (True, False, True):
        gate.checks[key] = enabled
        adapter.publish_state(state, STAMP + 1)
        assert getattr(state, f'laneChange{side}Allowed') == (not enabled)
        assert getattr(state, f'laneChange{side}Obstacle') == enabled
        assert bool(describe_lane_gate(state.teslaLaneGate, side)[1]) == (not enabled)
        assert state.teslaLaneGate.disabledChecksMask == (0 if enabled else CHECK_BITS[key])
      # A second independent blocker still wins when this one is disabled.
      gate.checks[key] = False
      gate.lane_status = 1  # explicit "road not suitable"; 0/4 no longer block
      adapter.publish_state(state, STAMP + 1)
      assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed

  def test_invalid_frames_and_no_false_obstacles(self):
    for req in range(32):
      for alc in range(32):
        frames = publish_frames([packet(0x247, (10 << 50) | (req << 40)), packet(0x399, alc << 46)])
        sm = SM(bleTurnIntent=frames[-2].bleTurnIntent)
        adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), sm)
        adapter.turn_signals.set_ble_peer(True, PEER)
        adapter.update_context()
        state = messaging.new_message('carStateSP').carStateSP
        adapter.publish_state(state, STAMP + 1)
        assert state.laneChangeLeftObstacle == (req == 20 or alc in (11, 13, 22))
        assert state.laneChangeRightObstacle == (req == 21 or alc in (12, 14, 24))
    for invalid in (packet(0x399, 14 << 46, flags=2), packet(0x399, 14 << 46, dlc=7)):
      frames = publish_frames([packet(0x247, 10 << 50), packet(0x399, 14 << 46), invalid])
      assert frames[-2].bleTurnIntent.autoLaneChangeReceivedNanos == 0
      assert frames[-2].bleTurnIntent.laneChangeReceivedNanos == STAMP
