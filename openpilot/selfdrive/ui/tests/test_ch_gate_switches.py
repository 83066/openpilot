from types import SimpleNamespace
from unittest.mock import patch

import pyray as rl
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Action, describe_lane_gate, disabled_check_keys
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import BASE, CH, MS, car_log_frame, make_adapter, no_nav_sm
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
    a = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), no_nav_sm())
    a.lane_gate.lane_status, a.lane_gate.lane_status_ns = 10, 1_000_000_000
    a.lane_gate.request_status, a.lane_gate.auto_lane_status, a.lane_gate.auto_lane_status_ns = request, status, 1_000_000_000
    side = 'Left' if request in (20, 7, 8, 10) or status in (11, 13, 15, 22, 23) else 'Right'
    state = messaging.new_message('carStateSP').carStateSP
    cs = SimpleNamespace(leftBlindspot=False, rightBlindspot=False)
    for enabled in (True, False, True):
      a.lane_gate.checks[key] = enabled
      a.publish_state(state, 1_000_000_001)
      assert getattr(state, f'laneChange{side}Allowed') == (not enabled)
      # Slow targets (TeslaLaneRequestCheck) block the start only and are never mid-lane-change obstacles.
      assert getattr(state, f'laneChange{side}Obstacle') == (enabled and key != 'TeslaLaneRequestCheck')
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
    a.lane_gate.lane_status = 14  # explicit "blind spot occupied"; non-explicit states such as 1 never block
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

  # One in-range 1 Hz frame blocks at once at the default 3 m; the 3.06 m right target stays open.
  update(BASE, close_left)
  assert not state.laneChangeLeftAllowed and state.laneChangeRightAllowed
  assert state.laneChangeLeftObstacle  # near side also aborts before crossing
  assert state.laneTurnLeftBlocked and not state.laneTurnRightBlocked  # explicit CH block, no nearby nav turn
  assert adapter.lane_gate.allows(Action.CH_0X24A, 1, BASE)
  assert not adapter.lane_gate.allows(Action.CH_0X24A, -1, BASE)
  assert any('Left: Blocked' in line and '0x5D9' in line for line in hud.lane_change_lines(cs, state, True))

  # The car moves alongside the B-pillar and mux 4 drops to 0: the side holds 1.5 s from that frame, 0 -> 0 never renews it.
  update(BASE + 400 * MS, car_log_frame(0))
  update(BASE + 1_000 * MS, car_log_frame(4))
  assert not state.laneChangeLeftAllowed
  update(BASE + 2_000 * MS, car_log_frame(4))
  assert not state.laneChangeLeftAllowed
  update(BASE + 2_501 * MS)
  assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed
  # Foreign-bus and short frames never block.
  update(BASE + 2_600 * MS, car_log_frame(4, left_raw=32, src=2), car_log_frame(4, left_raw=32, dlc=7))
  assert state.laneChangeLeftAllowed

  update(BASE + 2_700 * MS, close_left)
  assert not state.laneChangeLeftAllowed
  adapter.lane_gate.service_params(SimpleNamespace(get=lambda key, return_default: 3 if key == "TeslaLaneNearSideDistance" else
                                                   key != "TeslaLaneNearSideCheck"))
  adapter.publish_state(state, BASE + 2_700 * MS)
  assert state.laneChangeLeftAllowed
  assert any('Left: Skipped' in line and '0x5D9' in line for line in hud.lane_change_lines(cs, state, True))
  adapter.lane_gate.service_params(SimpleNamespace(get=lambda key, return_default: 3 if key == "TeslaLaneNearSideDistance" else True))

  update(BASE + 3_000 * MS, car_log_frame(4, right_raw=32))
  assert not state.laneChangeRightAllowed and state.laneChangeRightObstacle and state.laneTurnRightBlocked
  adapter.configure_ch(False, False)
  adapter.configure_ch(True, False)
  adapter.publish_state(state, BASE + 3_001 * MS)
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

  assert read(BASE, (0x309, position, 2), (0x2F8, motion[:7], CH)) == 'CH GPS: No data'
  assert read(BASE, (0x309, position, CH), (0x2F8, motion, CH)) == (
    'CH GPS: 37.123456,-122.456789 ±2.4 m / 36.0 km/h 90° HDOP 0.7')
  assert read(BASE + 1_501 * MS, (0x2F8, motion, CH)) == 'CH GPS: 36.0 km/h 90° HDOP 0.7'
  invalid_position = (int.from_bytes(position, "little") | 127 << 57).to_bytes(8, "little")
  invalid_motion = (int.from_bytes(motion, "little") | 1 << 53).to_bytes(8, "little")
  assert read(BASE + 1_502 * MS, (0x309, invalid_position, CH), (0x2F8, invalid_motion, CH)) == 'CH GPS: No data'


def test_ignored_reason_is_visible_and_font_does_not_shrink():
  state = messaging.new_message('carStateSP').carStateSP
  state.laneChangeLeftIgnoredReasons = ['0x399 lane change status=13: Waiting for left-front obstacle to clear']
  cs = SimpleNamespace(leftBlindspot=False, rightBlindspot=False)
  assert 'Left: Skipped' in '\n'.join(hud.lane_change_lines(cs, state, True))
  sm = {'carState': cs, 'carStateSP': state}
  class SM(dict):
    recv_frame = {'carStateSP': 1}
    valid = alive = {'carStateSP': True}
    def all_checks(self, names): return False  # 20 FPS UI: the 100 Hz carStateSP always fails the frequency check
  ui = SimpleNamespace(CP=SimpleNamespace(brand='tesla'), sm=SM(sm), started_frame=0, developer_ui=1)
  with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
       patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line]), \
       patch.object(hud.rl, 'draw_rectangle_rec'), patch.object(hud.rl, 'draw_text_ex') as draw:
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 1080))
    assert draw.call_args_list
    assert all(call.args[3] >= 88 for call in draw.call_args_list)


def test_can_overlay_hidden_unless_developer_ui():
  state = messaging.new_message('carStateSP').carStateSP
  class SM(dict):
    recv_frame = {'carStateSP': 1}
    valid = alive = {'carStateSP': True}
    def all_checks(self, names): return False  # 20 FPS UI: the 100 Hz carStateSP always fails the frequency check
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
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla import TeslaSettings
  import time
  with OpenpilotPrefix(), patch.object(gui_app, 'font', return_value=rl.Font()):
    params = Params()
    # Match manager initialization before constructing parameter-backed toggles.
    for key in Params().all_keys():
      default = params.get_default_value(key)
      if default is not None and params.get(key) is None:
        params.put(key, default, block=True)
    page = TeslaSettings()
    a = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), no_nav_sm())
    a._startup_configured = True
    a.ambient = None

    def serve():  # params thread snapshot, then a card-thread entry point applies it
      a.nav_param_ns = 0
      a.service_params(params)
      a.publish_state(messaging.new_message('carStateSP').carStateSP)
    for key in tuple(a.lane_gate.checks):
      enabled = True  # every check defaults on, near side included
      assert params.get(key, return_default=True) == enabled
      page.can_toggles[key].action_item.toggle._handle_mouse_release(MousePos(0, 0))
      deadline = time.monotonic() + 1
      while params.get(key, return_default=True) == enabled and time.monotonic() < deadline:
        time.sleep(.01)
      serve()
      assert a.lane_gate.checks[key] != enabled
    for key in ('TeslaChCan', 'TeslaChTurnSignal'):
      assert not params.get_bool(key)  # both default off
    page.can_toggles['TeslaChCan'].action_item.toggle._handle_mouse_release(MousePos(0, 0))
    deadline = time.monotonic() + 1
    while not params.get_bool('TeslaChCan') and time.monotonic() < deadline:
      time.sleep(.01)
    serve()
    assert a.lane_gate.enabled
    assert not a.turn_signals.ch.enabled  # 0x249 also needs CarParamsSP CH_TURN_SIGNAL from the next drive
    from openpilot.selfdrive.ui.ui_state import ui_state
    with patch.object(ui_state, 'params', params):  # ui_state.params was created before this prefix
      page.update_can()
      overtake = page.can_toggles['TeslaAutoOvertake']
      assert 'TeslaChLongAssist' not in page.can_toggles
      assert not params.get_bool('TeslaAutoOvertake')  # opt-in
      assert not overtake.action_item.enabled  # overtake also needs CH CAN Turn Signals
      params.put_bool('TeslaChTurnSignal', True, block=True)
      page.update_can()
      assert overtake.action_item.enabled
      overtake.action_item.toggle._handle_mouse_release(MousePos(0, 0))
      deadline = time.monotonic() + 1
      while not params.get_bool('TeslaAutoOvertake') and time.monotonic() < deadline:
        time.sleep(.01)
      serve()
      assert a._applied_ch_config[-1] and not a.turn_signals.auto_overtake.enabled  # no CH_TURN_SIGNAL flag on this drive
      a.car_interface.CP_SP = SimpleNamespace(flags=TeslaFlagsSP.CH_TURN_SIGNAL)
      serve()
      assert a.turn_signals.ch.enabled and a.turn_signals.auto_overtake.enabled


    params.put_bool("TeslaLaneNearSideCheck", True, block=True)  # the loop above switched it off
    distance = page.near_side_distance.action_item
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
  gate.chEnabled = gate.turnIntentFresh = True
  gate.turnIntent = 1
  gate.laneStatusSeen = gate.laneStatusFresh = gate.autoLaneStatusFresh = True
  gate.laneStatus, gate.autoLaneStatus = 29, 14
  from pathlib import Path
  from openpilot.system.ui.lib.multilang import load_translations
  translations, _ = load_translations(Path('openpilot/selfdrive/ui/translations/app_zh-CHS.po'))
  with patch.object(hud, 'tr', side_effect=lambda key: translations.get(key, key)):
    lines = hud.ch_debug_lines(gate)
    assert lines[0] == '0x24A: 请求向左变道'
    assert lines[1] == '0x247: ' + translations.get('Left side blocked', 'Left side blocked')
    assert lines[2] == '0x399: ' + translations['Waiting for right-front obstacle to clear']
    assert lines[3] == '0x5D9: 等待报文'
    assert lines[4] == 'CH GPS: 等待报文'
  gate.turnIntent = 2
  gate.requestStatus = 20
  gate.disabledChecksMask = 2 | 32
  gate.carLogMux4Fresh = gate.nearSideTargetLeft = True
  gate.leftLaneTargetDx, gate.rightLaneTargetDx = 1.25, 0.0
  lines = hud.ch_debug_lines(gate)
  assert lines[1] == '0x247: Left side blocked', lines  # a skipped request never hides the active left block
  gate.disabledChecksMask = 1 | 2 | 32
  lines = hud.ch_debug_lines(gate)
  assert lines[1].endswith('Left target vehicle too slow · Skipped')
  gate.disabledChecksMask = 2 | 32
  lines = hud.ch_debug_lines(gate)
  assert lines[3] == '0x5D9: Left 1.2 m · Skipped'
  gate.disabledChecksMask = 2
  assert hud.ch_debug_lines(gate)[3] == '0x5D9: Left 1.2 m · Blocked'
  gate.carLogMux4Fresh = gate.nearSideTargetLeft = False
  assert hud.ch_debug_lines(gate)[3] == '0x5D9: No data'

  class SM(dict):
    recv_frame = {'carStateSP': 1}
    valid = alive = {'carStateSP': True}
    def all_checks(self, names): return False  # 20 FPS UI: the 100 Hz carStateSP always fails the frequency check
  sm = SM({'carState': SimpleNamespace(leftBlindspot=False, rightBlindspot=False), 'carStateSP': state})
  # CH CAN on shows the overlay without Developer UI, with the CH lines on top.
  ui = SimpleNamespace(CP=SimpleNamespace(brand='tesla'), sm=sm, started_frame=0, developer_ui=0)
  with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
       patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line] * 3), \
       patch.object(hud.rl, 'draw_rectangle_rec') as box, patch.object(hud.rl, 'draw_text_ex') as draw:
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 1080))
    assert box.called
    drawn = [call.args[1] for call in draw.call_args_list]
    assert drawn[0] == '0x24A: Right lane change requested', drawn
    panel, color = box.call_args.args
    assert panel.width < 2160 / 2 and color.a < 150
    assert panel.y >= 0 and panel.y + panel.height <= 1080
    assert all(call.args[3] >= 72 for call in draw.call_args_list)
    gate.chEnabled = False
    box.reset_mock()
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 1080))
    assert not box.called


def test_ch_hud_offset_codes_and_warning_priority():
  from pathlib import Path
  from openpilot.system.ui.lib.multilang import load_translations
  state = messaging.new_message('carStateSP').carStateSP
  gate = state.teslaLaneGate
  gate.chEnabled = gate.laneStatusFresh = gate.laneStatusSeen = gate.autoLaneStatusFresh = gate.status2Fresh = True
  gate.laneStatus = 10
  for raw, shown in ((129, True), (127, True), (128, False)):
    gate.ppOffsetDesiredM = (raw - 128) * 0.01  # float32: raw 129 reads back as 0.0099999998
    assert any(line.startswith('0x389: Path offset') for line in hud.ch_debug_lines(gate)) == shown, raw

  # Every DAS_autoLaneChangeState code has a label; codes without one show their raw value.
  assert set(hud.AUTO_LANE_REASONS) == set(range(32))
  for raw in (1, 3, 4, 17, 18, 21, 26, 27, 28, 30):
    gate.autoLaneStatus = raw
    assert hud.ch_debug_lines(gate)[2] == '0x399: ' + hud.AUTO_LANE_REASONS[raw]
  gate.laneStatus, gate.requestStatus = 3, 0
  assert hud.ch_debug_lines(gate)[1] == '0x247: No available lane for change'
  for req, label in ((11, 'Left lane marking type blocks lane change'), (16, 'Right lane marking type blocks lane change')):
    gate.laneStatus, gate.requestStatus = 10, req
    assert hud.ch_debug_lines(gate)[1] == '0x247: ' + label
  gate.requestStatus = 0
  gate.laneStatus = 50
  assert hud.ch_debug_lines(gate)[1] == '0x247: Unknown state (50)'
  for po in ('app_zh-CHS.po', 'app_zh-CHT.po'):
    translations, _ = load_translations(Path('openpilot/selfdrive/ui/translations') / po)
    missing = [text for text in hud.AUTO_LANE_REASONS.values() if text not in translations]
    assert not missing, (po, missing)

  # A small panel truncates diagnostics, never the active blind-spot warning.
  class SM(dict):
    recv_frame = {'carStateSP': 1}
    valid = alive = {'carStateSP': True}
    def all_checks(self, names): return False  # 20 FPS UI: the 100 Hz carStateSP always fails the frequency check
  sm = SM({'carState': SimpleNamespace(leftBlindspot=True, rightBlindspot=False), 'carStateSP': state})
  ui = SimpleNamespace(CP=SimpleNamespace(brand='tesla'), sm=sm, started_frame=0, developer_ui=0)
  with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
       patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line, line]), \
       patch.object(hud.rl, 'draw_rectangle_rec'), patch.object(hud.rl, 'draw_text_ex') as draw:
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 300))
    drawn = [call.args[1] for call in draw.call_args_list]
    assert len(drawn) == 3 and drawn[0] == '0x39B: Left Blind spot occupied', drawn
