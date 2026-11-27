from types import SimpleNamespace
from unittest.mock import patch

import pyray as rl
from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate, disabled_check_keys
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import BASE, MS, car_log_frame, make_adapter
from openpilot.selfdrive.ui.sunnypilot.onroad import lane_change_status as hud


def test_each_obstacle_switch_both_sides():
  for key, request, status in [('TeslaLaneRequestCheck', 20, 0), ('TeslaLaneRequestCheck', 21, 0),
                              ('TeslaLaneSideCheck', 0, 11), ('TeslaLaneSideCheck', 0, 12),
                              ('TeslaLaneFrontCheck', 0, 13), ('TeslaLaneFrontCheck', 0, 14),
                              ('TeslaLaneTtcCheck', 0, 22), ('TeslaLaneTtcCheck', 0, 24),
                              ('TeslaLaneSideCheck', 7, 0), ('TeslaLaneSideCheck', 8, 0), ('TeslaLaneSideCheck', 10, 0),
                              ('TeslaLaneSideCheck', 12, 0), ('TeslaLaneSideCheck', 13, 0), ('TeslaLaneSideCheck', 15, 0),
                              ('TeslaLaneSideCheck', 0, 15), ('TeslaLaneSideCheck', 0, 16),
                              ('TeslaLaneTtcCheck', 0, 23), ('TeslaLaneTtcCheck', 0, 25)]:
    a = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), {})
    a.lane_gate.lane_status, a.lane_gate.lane_status_ns = 10, 1_000_000_000
    a.lane_gate.request_status, a.lane_gate.auto_lane_status, a.lane_gate.auto_lane_status_ns = request, status, 1_000_000_000
    side = 'Left' if request in (20, 7, 8, 10) or status in (11, 13, 15, 22, 23) else 'Right'
    state = messaging.new_message('carStateSP').carStateSP
    cs = SimpleNamespace(leftBlindspot=False, rightBlindspot=False)
    for enabled in (True, False, True):
      a.lane_gate.checks[key] = enabled
      a.publish_state(state, 1_000_000_001)
      assert getattr(state, f'laneChange{side}Allowed') == (not enabled)
      assert getattr(state, f'laneChange{side}Obstacle') == enabled
      blocks, ignored = describe_lane_gate(state.teslaLaneGate, side)
      assert bool(blocks) == enabled
      assert bool(ignored) == (not enabled)
      assert (key in disabled_check_keys(state.teslaLaneGate.disabledChecksMask)) == (not enabled)
      assert (hud.CHECK_LABELS[key] in hud.disabled_checks(state)) == (not enabled)
      rendered = '\n'.join(hud.lane_change_lines(cs, state, True))
      assert (f'{side}: Blocked' in rendered) == enabled
      assert (f'{side}: Skipped' in rendered) == (not enabled)
    # A second independent blocker still wins when this one is disabled.
    a.lane_gate.checks[key] = False
    a.lane_gate.lane_status = 1  # explicit "road not suitable"; 0/4 no longer block
    a.publish_state(state, 1_000_000_001)
    assert not state.laneChangeLeftAllowed and not state.laneChangeRightAllowed


def test_mux4_near_side_blocks_only_lane_change_start_and_shows_reason():
  adapter = make_adapter()
  cs = SimpleNamespace(leftBlindspot=False, rightBlindspot=False)
  state = messaging.new_message('carStateSP').carStateSP
  close_left = car_log_frame(4, left_raw=48, right_raw=49)

  def update(now, *frames):
    adapter.observe_can([(now, list(frames))])
    adapter.publish_state(state, now)

  update(BASE, close_left, close_left)
  update(BASE + 400 * MS, car_log_frame(4, left_raw=32, src=2), car_log_frame(4, left_raw=32, dlc=7), car_log_frame(0))
  assert state.laneChangeLeftAllowed

  update(BASE + 700 * MS, close_left)
  assert state.laneChangeLeftAllowed
  assert any('Left: Skipped' in line and '0x5D9' in line for line in hud.lane_change_lines(cs, state, True))
  adapter.lane_gate.service_params(SimpleNamespace(get=lambda key, return_default: 3 if key == "TeslaLaneNearSideDistance" else True))
  adapter.publish_state(state, BASE + 700 * MS)
  assert not state.laneChangeLeftAllowed and state.laneChangeRightAllowed
  assert not state.laneTurnLeftBlocked and not state.laneChangeLeftObstacle
  assert adapter.lane_gate.ch_available(1, BASE + 700 * MS)
  assert not adapter.lane_gate.ch_available(-1, BASE + 700 * MS)
  assert any('Left: Blocked' in line and '0x5D9' in line for line in hud.lane_change_lines(cs, state, True))

  update(BASE + 1_300 * MS, car_log_frame(4, right_raw=32))
  assert not state.laneChangeLeftAllowed and state.laneChangeRightAllowed
  update(BASE + 1_900 * MS, car_log_frame(4, right_raw=32))
  assert not state.laneChangeRightAllowed and not state.laneChangeRightObstacle and not state.laneTurnRightBlocked
  update(BASE + 2_201 * MS)
  assert state.laneChangeLeftAllowed and not state.laneChangeRightAllowed
  adapter.configure_ch(False, False)
  adapter.configure_ch(True, False)
  update(BASE + 2_202 * MS, car_log_frame(4, right_raw=32))
  assert state.laneChangeRightAllowed


def test_ch_gps_hud_decodes_only_fresh_valid_bus_one_frames():
  adapter = make_adapter()
  state = messaging.new_message('carStateSP').carStateSP
  position = (37_123_456 | ((-122_456_789 & ((1 << 29) - 1)) << 28) | 12 << 57).to_bytes(8, "little")
  motion = (7 | 11_520 << 8 | 9_216 << 24).to_bytes(8, "little")

  def read(now, *frames):
    adapter.observe_can([(now, list(frames))])
    adapter.publish_state(state, now)
    return hud.ch_debug_lines(state.teslaLaneGate)[-1]

  assert read(BASE, (0x309, position, 2), (0x2F8, motion[:7], 1)) == 'CH GPS 0x309=-- 0x2F8=--'
  assert read(BASE, (0x309, position, 1), (0x2F8, motion, 1)) == (
    'CH GPS 0x309=37.123456,-122.456789 ±2.4 m 0x2F8=36.0 km/h 90° HDOP 0.7')
  assert read(BASE + 1_501 * MS, (0x2F8, motion, 1)) == 'CH GPS 0x309=-- 0x2F8=36.0 km/h 90° HDOP 0.7'
  invalid_position = (int.from_bytes(position, "little") | 127 << 57).to_bytes(8, "little")
  invalid_motion = (int.from_bytes(motion, "little") | 1 << 53).to_bytes(8, "little")
  assert read(BASE + 1_502 * MS, (0x309, invalid_position, 1), (0x2F8, invalid_motion, 1)) == 'CH GPS 0x309=-- 0x2F8=--'


def test_ignored_reason_is_visible_and_font_does_not_shrink():
  state = messaging.new_message('carStateSP').carStateSP
  state.laneChangeLeftIgnoredReasons = ['0x399 lane change status=13: Waiting for left-front obstacle to clear']
  cs = SimpleNamespace(leftBlindspot=False, rightBlindspot=False)
  assert 'Left: Skipped' in '\n'.join(hud.lane_change_lines(cs, state, True))
  sm = {'carState': cs, 'carStateSP': state}
  class SM(dict):
    recv_frame = {'carStateSP': 1}
    def all_checks(self, names): return True
  ui = SimpleNamespace(CP=SimpleNamespace(brand='tesla'), sm=SM(sm), started_frame=0, developer_ui=1)
  with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
       patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line]), \
       patch.object(hud.rl, 'draw_rectangle_rec'), patch.object(hud.rl, 'draw_text_ex') as draw:
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 1080))
    assert draw.call_args_list
    assert all(call.args[3] >= 44 for call in draw.call_args_list)


def test_can_overlay_hidden_unless_developer_ui():
  state = messaging.new_message('carStateSP').carStateSP
  class SM(dict):
    recv_frame = {'carStateSP': 1}
    def all_checks(self, names): return True
  sm = SM({'carState': SimpleNamespace(leftBlindspot=False, rightBlindspot=False), 'carStateSP': state})
  for developer_ui, cp, shown in ((None, SimpleNamespace(brand='tesla'), False), (0, SimpleNamespace(brand='tesla'), False),
                                  (1, None, False), (3, SimpleNamespace(brand='toyota'), False),
                                  (1, SimpleNamespace(brand='tesla'), True)):
    ui = SimpleNamespace(CP=cp, sm=sm, started_frame=0, developer_ui=developer_ui)
    with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
         patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line]), \
         patch.object(hud.rl, 'draw_rectangle_rec') as box, patch.object(hud.rl, 'draw_text_ex'):
      hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 1080))
      assert box.called == shown


def test_disabled_checks_legacy_list():
  state = messaging.new_message('carStateSP').carStateSP
  state.laneChangeDisabledChecks = ['TeslaLaneSideCheck', 'Unknown']
  assert hud.disabled_checks(state) == ['Side obstacle']


def test_settings_switches_reach_adapter():
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.system.ui.lib.application import MousePos, gui_app
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.lane_change_settings import LaneChangeSettingsLayout
  import time
  with OpenpilotPrefix(), patch.object(gui_app, 'font', return_value=rl.Font()):
    params = Params()
    # Match manager initialization before constructing parameter-backed toggles.
    for key in Params().all_keys():
      default = params.get_default_value(key)
      if default is not None and params.get(key) is None:
        params.put(key, default, block=True)
    page = LaneChangeSettingsLayout(lambda: None)
    a = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), {})
    a._startup_configured = True
    a.ambient = None
    for key in tuple(a.lane_gate.checks):
      enabled = key != "TeslaLaneNearSideCheck"
      assert params.get(key, return_default=True) == enabled
      page._feature_toggles[key].action_item.toggle._handle_mouse_release(MousePos(0, 0))
      deadline = time.monotonic() + 1
      while params.get(key, return_default=True) == enabled and time.monotonic() < deadline:
        time.sleep(.01)
      a.nav_param_ns = 0
      a.service_params(params)
      assert a.lane_gate.checks[key] != enabled
    for key in ('TeslaChCan', 'TeslaChTurnSignal'):
      assert not params.get_bool(key)  # both default off
    page._feature_toggles['TeslaChCan'].action_item.toggle._handle_mouse_release(MousePos(0, 0))
    deadline = time.monotonic() + 1
    while not params.get_bool('TeslaChCan') and time.monotonic() < deadline:
      time.sleep(.01)
    a.nav_param_ns = 0
    a.service_params(params)
    assert a.lane_gate.enabled
    assert not a.turn_signals.ch.enabled  # 0x249 also needs CarParamsSP CH_TURN_SIGNAL from the next drive


    distance = page._near_side_distance.action_item
    assert distance.get_displayed_value() == '3 m'
    address, payload, _ = car_log_frame(4, left_raw=56)
    state = messaging.new_message('carStateSP').carStateSP
    for t in (BASE, BASE + 500 * MS):
      a.lane_gate.observe_status(address, payload, t)
    a.publish_state(state, BASE + 500 * MS)
    assert state.laneChangeLeftAllowed

    for meters, blocked in ((4, True), (3, False)):
      distance.set_value(meters)
      deadline = time.monotonic() + 1
      while params.get("TeslaLaneNearSideDistance") != meters and time.monotonic() < deadline:
        time.sleep(.01)
      assert params.get("TeslaLaneNearSideDistance") == meters
      a.nav_param_ns = 0
      a.service_params(params)
      a.publish_state(state, BASE + 600 * MS)
      assert state.laneChangeLeftAllowed
      if blocked:
        a.lane_gate.observe_status(address, payload, BASE + 600 * MS)
        a.publish_state(state, BASE + 600 * MS)
        assert not state.laneChangeLeftAllowed


def test_ch_debug_lines_and_overlay():
  state = messaging.new_message('carStateSP').carStateSP
  gate = state.teslaLaneGate
  assert hud.ch_debug_lines(gate) == []  # CH CAN off: no debug lines
  gate.chEnabled = gate.turnSignalEnabled = gate.turnIntentFresh = True
  gate.turnIntent, gate.turnPending, gate.turnArmed = 1, 1, False
  gate.laneStatusSeen = gate.laneStatusFresh = True
  gate.laneStatus, gate.requestStatus, gate.autoLaneStatus, gate.rejectedFrames = 10, 21, 12, 3
  text = '\n'.join(hud.ch_debug_lines(gate))
  for part in ('0x24A=left (fresh)', 'armed=no', 'pending=left', 'TX=on', '0x247 lane=10 req=21 (fresh)',
               '0x399 auto=12 (stale)', 'bad DLC=3'):
    assert part in text, (part, text)
  gate.laneStatusFresh = gate.turnIntentFresh = False
  gate.laneStatusSeen = False
  gate.turnIntent, gate.turnPending, gate.turnSignalEnabled = 2, 0, False
  text = '\n'.join(hud.ch_debug_lines(gate))
  for part in ('0x24A=right (stale)', 'pending=none', 'TX=off', '(missing)'):
    assert part in text, (part, text)

  # Third line: read-only diagnostics; stale or NO_TARGET values show as --.
  lines = hud.ch_debug_lines(gate)
  assert len(lines) == 4 and lines[2] == '0x5D9 L=-- R=-- m0=-- 0x24A plan=-- off=-- 0x247 alc=-- rep=-- 0x389 off=--', lines
  gate.carLogMux4Fresh = gate.carLogMux0Fresh = gate.visualDebugFresh = gate.status2Fresh = gate.laneStatusFresh = True
  gate.leftLaneTargetDx, gate.rightLaneTargetDx = 1.25, 0.0
  gate.carLogAlcState, gate.carLogAlcAbortReason = 6, 0
  gate.plannerState, gate.offsetSide, gate.alcInternalState, gate.behaviorReport = 5, 2, 6, 8
  gate.ppOffsetDesiredM = -0.28
  assert hud.ch_debug_lines(gate)[2] == \
    '0x5D9 L=1.2m R=-- m0=6/0 0x24A plan=5 off=2 0x247 alc=6 rep=8 0x389 off=-0.28m', hud.ch_debug_lines(gate)
  gate.ppOffsetDesiredM, gate.rightLaneTargetDx, gate.carLogMux4Fresh = 0.0, 3.0, False
  assert hud.ch_debug_lines(gate)[2].startswith('0x5D9 L=-- R=-- m0=6/0'), hud.ch_debug_lines(gate)
  assert hud.ch_debug_lines(gate)[2].endswith('0x389 off=+0.00m'), hud.ch_debug_lines(gate)

  class SM(dict):
    recv_frame = {'carStateSP': 1}
    def all_checks(self, names): return True
  sm = SM({'carState': SimpleNamespace(leftBlindspot=False, rightBlindspot=False), 'carStateSP': state})
  # CH CAN on shows the overlay without Developer UI, with the CH lines on top.
  ui = SimpleNamespace(CP=SimpleNamespace(brand='tesla'), sm=sm, started_frame=0, developer_ui=0)
  with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
       patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line]), \
       patch.object(hud.rl, 'draw_rectangle_rec') as box, patch.object(hud.rl, 'draw_text_ex') as draw:
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 1080))
    assert box.called
    drawn = [call.args[1] for call in draw.call_args_list]
    assert drawn[0].startswith('CH CAN 0x24A=right'), drawn
    gate.chEnabled = False
    box.reset_mock()
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 1080))
    assert not box.called
