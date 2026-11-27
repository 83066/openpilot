from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import CHECK_BITS, describe_lane_gate, disabled_check_keys
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import auto_frame, lane_frame

STAMP = 1_000_000_000


def ch_adapter(*frames, stamp=STAMP):
  """Adapter fed one bus 1 CAN batch, as card receives it."""
  adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), {})
  adapter.ambient = Mock()
  adapter.configure_ch(True, False)
  adapter.observe_can([(stamp, list(frames))])
  return adapter


def reason_text(state):
  return '\n'.join(reason for side in ('Left', 'Right') for reasons in describe_lane_gate(state.teslaLaneGate, side)
                   for reason in reasons)


class TestObstaclePath(OpenpilotTestCase):
  def test_packets_cache_card_desire_and_display(self):
    for req, alc, left_blocked, right_blocked in (
      (0, 0, False, False), (20, 0, True, False), (21, 0, False, True),
      (0, 11, True, False), (0, 12, False, True), (0, 13, True, False),
      (0, 14, False, True), (0, 22, True, False), (0, 24, False, True),
      (20, 24, True, True), (21, 14, False, True),
    ):
      adapter = ch_adapter(lane_frame(10, req), auto_frame(alc))
      # A later unrelated bus 1 frame must retain both independently timestamped states.
      adapter.observe_can([(STAMP + 1, [(0x331, bytes(8), 1)])])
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
      # Turning CH CAN off revokes cached reasons; without explicit CH data nothing blocks.
      adapter.configure_ch(False, False)
      adapter.publish_state(state, STAMP + 2)
      assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
      assert not state.laneChangeLeftObstacle and not state.laneChangeRightObstacle
      assert '0x247 no valid data received' in reason_text(state)

  def test_availability_reasons_and_expiry(self):
    adapter = ch_adapter(lane_frame(30, 21), auto_frame(14))
    state = messaging.new_message('carStateSP').carStateSP
    adapter.publish_state(state, STAMP + 1)
    assert len(describe_lane_gate(state.teslaLaneGate, 'Right')[0]) == 3
    assert state.laneChangeLeftAllowed
    adapter.lane_gate.checks['TeslaLanePermissionCheck'] = False
    adapter.publish_state(state, STAMP + 1)
    assert not state.laneChangeRightAllowed  # Availability switch cannot bypass an obstacle.
    assert len(describe_lane_gate(state.teslaLaneGate, 'Right')[0]) == 2
    assert disabled_check_keys(state.teslaLaneGate.disabledChecksMask) == ['TeslaLanePermissionCheck', 'TeslaLaneNearSideCheck']
    adapter.publish_state(state, STAMP + 750_000_001)
    assert state.laneChangeRightAllowed and not state.laneChangeRightObstacle
    adapter.lane_gate.checks['TeslaLanePermissionCheck'] = True
    adapter.publish_state(state, STAMP + 750_000_001)
    assert state.laneChangeRightAllowed and describe_lane_gate(state.teslaLaneGate, 'Right') == ([], ['0x247 data is stale'])
    assert describe_lane_gate(state.teslaLaneGate, 'Right', tr_fn=lambda text: f'<{text}>')[1] == ['<0x247 data is stale>']
    later = STAMP + 1_000_000_000  # same IDs on the party/autopilot buses never renew expired CH data
    adapter.observe_can([(later, [lane_frame(30, 21, src=0), auto_frame(14, src=2)])])
    adapter.publish_state(state, later)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert not state.laneChangeLeftObstacle and not state.laneChangeRightObstacle

  def test_each_obstacle_switch_both_sides(self):
    for key, request, status in [('TeslaLaneRequestCheck', 20, 0), ('TeslaLaneRequestCheck', 21, 0),
                                 ('TeslaLaneSideCheck', 0, 11), ('TeslaLaneSideCheck', 0, 12),
                                 ('TeslaLaneFrontCheck', 0, 13), ('TeslaLaneFrontCheck', 0, 14),
                                 ('TeslaLaneTtcCheck', 0, 22), ('TeslaLaneTtcCheck', 0, 24),
                                 ('TeslaLaneSideCheck', 7, 0), ('TeslaLaneSideCheck', 8, 0), ('TeslaLaneSideCheck', 10, 0),
                                 ('TeslaLaneSideCheck', 12, 0), ('TeslaLaneSideCheck', 13, 0), ('TeslaLaneSideCheck', 15, 0),
                                 ('TeslaLaneSideCheck', 0, 15), ('TeslaLaneSideCheck', 0, 16),
                                 ('TeslaLaneTtcCheck', 0, 23), ('TeslaLaneTtcCheck', 0, 25)]:
      adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), {})
      gate = adapter.lane_gate
      gate.lane_status, gate.lane_status_ns = 10, STAMP
      gate.request_status, gate.auto_lane_status, gate.auto_lane_status_ns = request, status, STAMP
      side = 'Left' if request in (20, 7, 8, 10) or status in (11, 13, 15, 22, 23) else 'Right'
      state = messaging.new_message('carStateSP').carStateSP
      for enabled in (True, False, True):
        gate.checks[key] = enabled
        adapter.publish_state(state, STAMP + 1)
        assert getattr(state, f'laneChange{side}Allowed') == (not enabled)
        assert getattr(state, f'laneChange{side}Obstacle') == enabled
        assert bool(describe_lane_gate(state.teslaLaneGate, side)[1]) == (not enabled)
        assert state.teslaLaneGate.disabledChecksMask == CHECK_BITS['TeslaLaneNearSideCheck'] | (0 if enabled else CHECK_BITS[key])
      # A second independent blocker still wins when this one is disabled.
      gate.checks[key] = False
      gate.lane_status = 14  # explicit "blind spot occupied"; non-explicit states such as 1 never block
      adapter.publish_state(state, STAMP + 1)
      assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed

  def test_invalid_frames_and_no_false_obstacles(self):
    for req in range(32):
      for alc in range(32):
        adapter = ch_adapter(lane_frame(10, req), auto_frame(alc))
        state = messaging.new_message('carStateSP').carStateSP
        adapter.publish_state(state, STAMP + 1)
        # 0x247 9/14 (camera invalid) and 11/16 (lane type) are never side obstacles.
        assert state.laneChangeLeftObstacle == (req in (20, 7, 8, 10) or alc in (11, 13, 15, 22, 23))
        assert state.laneChangeRightObstacle == (req in (21, 12, 13, 15) or alc in (12, 14, 16, 24, 25))
    # A short same-ID frame neither replaces, renews nor revokes the cached 8-byte CH state.
    for invalid in (auto_frame(0, dlc=3), auto_frame(0, dlc=7), lane_frame(1, dlc=7)):
      adapter = ch_adapter(lane_frame(10), auto_frame(14))
      adapter.observe_can([(STAMP + 1, [invalid])])
      gate = adapter.lane_gate
      assert (gate.lane_status, gate.lane_status_ns, gate.auto_lane_status, gate.auto_lane_status_ns) == (10, STAMP, 14, STAMP)
      assert gate.rejected_frames == 1
