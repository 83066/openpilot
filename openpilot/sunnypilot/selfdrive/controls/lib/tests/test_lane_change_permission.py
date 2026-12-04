from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.desire_helper_sp import DesireHelperSP as DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Level, describe_lane_gate, disabled_check_keys, side_verdict
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import lane_frame, no_nav_sm

STAMP = 1_000_000_000


def publish_levels(state):
  """These fixtures set raw gate fields by hand: publish the levels the gate derives from them (a side the fixture marks not
  allowed is FORBIDDEN), since cross-process consumers read sideLevel{Left,Right}."""
  gate = state.teslaLaneGate
  for side in ("Left", "Right"):
    level = side_verdict(gate, side).level
    setattr(gate, f"sideLevel{side}", int(min(level, Level.FORBIDDEN) if not getattr(state, f"laneChange{side}Allowed") else level))


class TestLanePermission(OpenpilotTestCase):
  def test_ch_availability_all_states_expiry_and_source(self):
    adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), no_nav_sm())
    adapter.ambient = Mock()
    adapter.configure_ch(True, False)
    state = messaging.new_message('carStateSP').carStateSP
    for status in range(64):
      adapter.observe_can([(STAMP + status, [lane_frame(status)])])
      adapter.publish_state(state, STAMP + 100)
      # Explicit blind-spot / side-blocked, NO_LANES (3), and directional/line availability states (8/9/16) restrict permission;
      # only obstacle/side-blocked states (14/29/30/36) raise obstacle blocks. A manual junction turn is blocked by those
      # physical obstructions only, never by a lane-change permission state.
      assert state.laneChangeLeftAllowed == (status not in (3, 9, 14, 16, 29, 36)), status
      assert state.laneChangeRightAllowed == (status not in (3, 8, 14, 16, 30, 36)), status
      assert state.laneChangeLeftObstacle == (status in (14, 29, 36)), status
      assert state.laneChangeRightObstacle == (status in (14, 30, 36)), status
      assert state.laneTurnLeftBlocked == state.laneChangeLeftObstacle, status
      assert state.laneTurnRightBlocked == state.laneChangeRightObstacle, status
      for side, available in (('Left', (8, 10, 27)), ('Right', (9, 10, 28))):
        blocks, ignored = describe_lane_gate(state.teslaLaneGate, side)
        shown = [r for r in blocks + ignored if r.startswith(f'0x247 availability={status}:')]
        assert len(shown) == (status not in available), (status, side, blocks, ignored)
    # Only an explicit, fresh BLE CH status may block: no/expired/foreign (incl. Vehicle bus 1)/short data leaves lane changes allowed.
    adapter.observe_can([(STAMP + 100, [lane_frame(14)])])
    adapter.publish_state(state, STAMP + 101)
    assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed
    adapter.publish_state(state, STAMP + 750_000_101)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    blocks, ignored = describe_lane_gate(state.teslaLaneGate, 'Left')
    assert not blocks and '0x247 data is stale' in ignored[0]
    adapter.publish_state(state, STAMP - 1)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    later = STAMP + 800_000_000
    adapter.observe_can([(later, [lane_frame(14, src=0), lane_frame(14, src=1), lane_frame(14, src=2), lane_frame(14, dlc=7)])])
    adapter.publish_state(state, later)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    adapter.observe_can([(later, [lane_frame(14)])])
    adapter.publish_state(state, later)
    assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed
    adapter.configure_ch(False, False)
    adapter.publish_state(state, later)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    adapter.configure_ch(True, False)
    adapter.observe_can([(STAMP + 100, [lane_frame(14)])])
    adapter.lane_gate.checks['TeslaLanePermissionCheck'] = False
    adapter.publish_state(state, STAMP + 101)
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert describe_lane_gate(state.teslaLaneGate, 'Left')[1] == ['0x247 availability=14: Canceled: blind spot occupied']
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
    from openpilot.sunnypilot.selfdrive.controls.lib.desire_helper_sp import LANE_CHANGE_SPEED_MIN, update_desire_helper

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
                        'left_turn_blocked': turn_blocked[0], 'right_turn_blocked': turn_blocked[1],
                        'still_in_origin_lane': None, 'suppress_lane_turn': False,
                        'left_blindspot_critical': False, 'right_blindspot_critical': False}, (brand, fresh)

    # Fresh CH affirmatively confirming left lane suppresses a false-positive model road-edge block on that side only;
    # solid line, AP inactive, missing adjacent lane, or CH block keeps RELC active.
    gate = state.teslaLaneGate
    gate.chEnabled = gate.lanesFresh = gate.leftLaneExists = gate.rightLaneExists = True
    gate.laneStatusFresh, gate.laneStatus = True, 10
    state.laneChangeLeftAllowed, state.laneChangeRightAllowed = True, False
    sm.fresh = True
    dh = Mock()
    publish_levels(state)
    update_desire_helper(dh, sm, 'tesla', .5, True, True)
    assert dh.update.call_args.args[3:5] == (False, True)  # left suppressed, right still CH-blocked so edge kept

    for mutate in (
      lambda g: setattr(g, 'laneStatus', 4),           # Stock AP inactive: permission unknown
      lambda g: setattr(g, 'laneStatus', 16),          # Solid line / lane marking type
      lambda g: setattr(g, 'requestStatus', 11),       # Left lane marking type
      lambda g: setattr(g, 'leftLaneExists', False),   # 0x239 reports no left lane
      lambda g: setattr(g, 'laneStatusFresh', False),  # 0x247 & 0x399 both stale
    ):
      state2 = messaging.new_message('carStateSP').carStateSP
      state2.laneChangeLeftAllowed = state2.laneChangeRightAllowed = True
      g2 = state2.teslaLaneGate
      g2.chEnabled = g2.lanesFresh = g2.leftLaneExists = g2.rightLaneExists = True
      g2.laneStatusFresh, g2.laneStatus = True, 10
      mutate(g2)
      sm2 = SM(carStateSP=state2, carState='cs', carControl=SimpleNamespace(latActive=True))
      dh2 = Mock()
      publish_levels(state2)
      update_desire_helper(dh2, sm2, 'tesla', .5, True, False)
      assert dh2.update.call_args.args[3] is True

  def test_critical_blindspot_wiring_from_native_level(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.desire_helper_sp import update_desire_helper

    class SM(dict):
      fresh = True
      def all_checks(self, _):
        return self.fresh

    state = messaging.new_message('carStateSP').carStateSP
    state.laneChangeLeftAllowed = state.laneChangeRightAllowed = True
    sm = SM(carStateSP=state, carState='cs', carControl=SimpleNamespace(latActive=True))
    for level_left, level_right, fresh, brand, expected in ((2, 1, True, 'tesla', (True, False)), (1, 2, True, 'tesla', (False, True)),
                                                            (2, 2, False, 'tesla', (False, False)), (2, 2, True, 'toyota', (False, False))):
      state.teslaLaneGate.blindSpotLevelLeft, state.teslaLaneGate.blindSpotLevelRight = level_left, level_right
      sm.fresh = fresh
      dh = Mock()
      update_desire_helper(dh, sm, brand, .5, False, False)
      kwargs = dh.update.call_args.kwargs
      assert (kwargs['left_blindspot_critical'], kwargs['right_blindspot_critical']) == expected, (level_left, level_right, fresh, brand)

  def test_level2_blindspot_aborts_unconditionally_and_latches_until_blinker_off(self):
    for left in (True, False):
      for recheck in (True, False):
        dh = DesireHelper()
        dh.alc.update_params = lambda: None
        dh.alc.lane_change_set_timer = AutoLaneChangeMode.HALF_SECOND
        dh.alc.lane_change_recheck = recheck
        dh.lane_turn_controller.update_params = lambda: None
        dh.lane_turn_controller.enabled = False
        cs = SimpleNamespace(vEgo=15., leftBlinker=left, rightBlinker=not left, leftBlindspot=False, rightBlindspot=False,
                             brakePressed=False, steeringPressed=False, steeringTorque=0.)
        critical = {'left_blindspot_critical': left, 'right_blindspot_critical': not left}
        clear = {'left_blindspot_critical': False, 'right_blindspot_critical': False}
        for _ in range(60):  # 3 s: well past every recheck point of no return
          dh.update(cs, True, 1., lane_change_speed_min=0., **clear)
        assert dh.lane_change_state == LaneChangeState.laneChangeStarting and dh.lane_change_timer > dh.recheck_time_max
        assert dh.desire != 0
        # The other side's level 2 is irrelevant.
        dh.update(cs, True, 1., lane_change_speed_min=0., left_blindspot_critical=not left, right_blindspot_critical=left)
        assert dh.lane_change_state == LaneChangeState.laneChangeStarting
        dh.update(cs, True, 1., lane_change_speed_min=0., **critical)
        assert (dh.lane_change_state, dh.lane_change_direction, dh.desire) == (LaneChangeState.off, 0, 0), (left, recheck)
        # Latched while the blinker stays on, even once level 2 clears: never a second cut-in.
        for _ in range(40):
          dh.update(cs, True, 1., lane_change_speed_min=0., **clear)
          assert dh.lane_change_state == LaneChangeState.off and dh.desire == 0
        dh.update(cs, False, 1., lane_change_speed_min=0., **clear)  # a lateral blip resets prev_one_blinker ...
        dh.update(cs, True, 1., lane_change_speed_min=0., **clear)
        assert dh.lane_change_state == LaneChangeState.off  # ... but the latch holds until the blinker goes off
        cs.leftBlinker = cs.rightBlinker = False
        dh.update(cs, True, 1., lane_change_speed_min=0., **clear)
        cs.leftBlinker, cs.rightBlinker = left, not left
        dh.update(cs, True, 1., lane_change_speed_min=0., **clear)
        assert dh.lane_change_state == LaneChangeState.preLaneChange  # a fresh blinker starts a new request

  def test_old_party_status_is_not_a_blocker(self):
    adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), no_nav_sm())
    adapter.ambient = Mock()
    adapter.lighting_parser = None
    adapter.configure_ch(True, False)
    adapter.observe_can([(STAMP, [(0x39b, bytes(8), 2)])])
    state = messaging.new_message('carStateSP').carStateSP
    adapter.publish_state(state, STAMP + 1)
    # Without CH data nothing explicit blocks; party-bus 0x39B is never used as the 0x247 source.
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert describe_lane_gate(state.teslaLaneGate, 'Left') == ([], ['0x247 no valid data received'])
    assert describe_lane_gate(state.teslaLaneGate, 'Right') == ([], ['0x247 no valid data received'])

  def test_lane_change_block_categories_and_explicit_alerts(self):
    from openpilot.selfdrive.selfdrived.events import lane_change_blocked_alert
    from openpilot.selfdrive.ui.onroad.alert_localizer import localize_alert_text
    from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import lane_change_block_category
    from openpilot.sunnypilot.selfdrive.car.tesla.lane_change_alert import set_block_category

    adapter = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), no_nav_sm())
    adapter.ambient = Mock()
    adapter.configure_ch(True, False)
    state = messaging.new_message('carStateSP').carStateSP

    cases = (
      ([lane_frame(16)], 'Left', 'solid_line', '实线限制：无法变道'),
      ([lane_frame(10, 11)], 'Left', 'solid_line', '实线限制：无法变道'),
      ([lane_frame(3)], 'Left', 'no_lane', '无可变道车道：无法变道'),
      ([lane_frame(10, 7)], 'Left', 'obstacle', '侧方/前方有障碍：无法变道'),
      ([lane_frame(10, 20)], 'Left', 'slow_target', '目标车道车辆过慢：无法变道'),
    )
    for frames, side, expected_cat, expected_zh in cases:
      adapter.lane_gate.reset()
      adapter.observe_can([(STAMP, frames)])
      adapter.publish_state(state, STAMP + 10)
      cat = lane_change_block_category(state.teslaLaneGate, side)
      assert cat == expected_cat, (frames, cat)
      set_block_category(cat)
      alert = lane_change_blocked_alert(None, None, None, True, 0, None)
      zh_text1, _ = localize_alert_text('laneChangeBlocked/warning', alert.alert_text_1, alert.alert_text_2, 'zh-CHS')
      assert zh_text1 == expected_zh, (expected_cat, alert.alert_text_1, zh_text1)

    # Default (no CH block category) stays blindspot alert.
    set_block_category(None)
    alert = lane_change_blocked_alert(None, None, None, True, 0, None)
    assert localize_alert_text('laneChangeBlocked/warning', alert.alert_text_1, alert.alert_text_2, 'zh-CHS')[0] == '盲区检测到障碍'
