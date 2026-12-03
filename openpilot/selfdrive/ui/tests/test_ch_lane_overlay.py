"""Tesla CH 0x239 lane-line styles and the 3-lane / 0x5D9 card.

Failure modes covered: the stock lane-line look changes while CH is inactive (non-Tesla, TeslaChCan off, stale carStateSP or
0x239); line indices swap sides; a lane shows green despite a CH block or blind-spot vehicle; stale 0x5D9 targets stay drawn;
an invalid vxRel reads as 0; the card leaves its rect or covers the set speed / CH debug box; the card raises on edge values;
the CH debug box loses its last GPS line or blind-spot priority; a new label has no zh translation; the card, lane colors
or CH debug box vanish at the 20 FPS UI rate, where the 100 Hz carStateSP fails SubMaster's frequency check.
Amap lane shadow: a missing, corrupt, partial or stale xlink_lane_shadow.json shows nothing (never raises); the file is read at
most every 250 ms; the route strategy or N-lane strip overflows the card or overlaps the overtake status; a stale navStateSP
still shows a limit or turn; a link-lanes-only shadow is rejected or reads as an error; the road limit / turn badge vanishes
without a shadow although navStateSP is fresh, or changes the card when neither exists.
"""
import json
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pyray as rl

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.sunnypilot.onroad import ch_lane_overlay as overlay
from openpilot.selfdrive.ui.sunnypilot.onroad import lane_change_status as hud
from openpilot.selfdrive.ui.sunnypilot.onroad import model_renderer as sp_model
from openpilot.selfdrive.ui.sunnypilot.onroad.traffic_control import traffic_card_rect
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Level, side_verdict
from openpilot.sunnypilot.system.lane_fusion_shadow import LaneShadow
from openpilot.system.ui.lib.multilang import load_translations

RECT = rl.Rectangle(0, 0, 2160, 1080)


class SM(dict):
  def __init__(self, car_state, state_sp, fresh=True, recv_frame=5):
    super().__init__(carState=car_state, carStateSP=state_sp)
    self.recv_frame, self.frame = {'carStateSP': recv_frame}, 1
    self.valid, self.alive = {'carStateSP': fresh}, {'carStateSP': fresh}

  @property
  def fresh(self):
    return self.valid['carStateSP'] and self.alive['carStateSP']

  @fresh.setter
  def fresh(self, value):
    self.valid['carStateSP'] = self.alive['carStateSP'] = value

  def all_checks(self, names):
    return False  # C3XL renders at 20 FPS: the 100 Hz carStateSP always fails SubMaster's average-frequency check


def make_sm(left=True, right=False, left_allowed=True, right_allowed=True, left_blind=False, right_blind=False, **kw):
  state = messaging.new_message('carStateSP').carStateSP
  gate = state.teslaLaneGate
  gate.chEnabled = gate.lanesFresh = True
  gate.laneStatusFresh, gate.laneStatus = True, 10  # affirmative 0x247 BOTH unless overridden
  gate.leftLaneExists, gate.rightLaneExists = left, right
  gate.virtualLaneWidth, gate.virtualLaneViewRange = 3.5625, 60
  state.laneChangeLeftAllowed, state.laneChangeRightAllowed = left_allowed, right_allowed
  for key, value in kw.items():
    setattr(gate, key, value)
  for side, side_allowed in (("Left", left_allowed), ("Right", right_allowed)):  # carStateSP publishes the gate's verdict level
    level = side_verdict(gate, side).level
    setattr(gate, f"sideLevel{side}", int(level if side_allowed else min(level, Level.FORBIDDEN)))
  car_state = SimpleNamespace(leftBlindspot=left_blind, rightBlindspot=right_blind)
  return SM(car_state, state)


def test_renders_at_20_fps_and_hides_stale_or_invalid():
  # valid and alive, all_checks False: lane styling, the 3-lane card and the CH debug box all still render.
  sm = make_sm(carLogMux4Fresh=True, leadTargetDx=30.0)
  assert overlay.lane_line_styles(sm, True, 0) is not None
  assert overlay.build_lane_strip_state(sm, True, 0) is not None
  ui = SimpleNamespace(CP=SimpleNamespace(brand='tesla'), sm=sm, started_frame=0, developer_ui=0)
  with patch.object(overlay, 'ui_state', ui), patch.object(overlay.ChLaneOverlayRenderer, '_draw') as card:
    overlay.ChLaneOverlayRenderer().render(RECT)
  assert card.called
  with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
       patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line]), \
       patch.object(hud.rl, 'draw_rectangle_rec') as box, patch.object(hud.rl, 'draw_text_ex') as draw:
    hud.draw_lane_change_status(RECT)
  assert box.call_args.args[0].x >= RECT.width / 2
  assert draw.call_args_list[0].args[1].startswith('0x24A')

  now = time.monotonic()
  sm.recv_time = {'carStateSP': now - 0.1}
  assert hud.car_state_sp_fresh(sm, 0)
  sm.recv_time = {'carStateSP': now - 0.6}  # older than 0.5 s
  assert not hud.car_state_sp_fresh(sm, 0) and overlay.lane_line_styles(sm, True, 0) is None
  sm.recv_time = {'carStateSP': now - 0.1}
  for service_map in (sm.valid, sm.alive):
    service_map['carStateSP'] = False
    assert not hud.car_state_sp_fresh(sm, 0) and overlay.build_lane_strip_state(sm, True, 0) is None
    service_map['carStateSP'] = True


def test_inactive_keeps_stock_lane_lines():
  sm = make_sm()
  assert overlay.lane_line_styles(sm, True, 0) is not None
  assert overlay.lane_line_styles(sm, False, 0) is None  # non-Tesla
  assert overlay.lane_line_styles(sm, True, 6) is None  # carStateSP from before this drive
  sm.fresh = False
  assert overlay.lane_line_styles(sm, True, 0) is None  # invalid / not alive
  for field in ('chEnabled', 'lanesFresh'):
    sm = make_sm(**{field: False})
    assert overlay.lane_line_styles(sm, True, 0) is None, field
  assert overlay.build_lane_strip_state(make_sm(chEnabled=False, carLogMux4Fresh=True), True, 0) is None
  assert overlay.build_lane_strip_state(make_sm(lanesFresh=False), True, 0) is None

  # ModelRendererSP returns the exact stock width and color whenever the styles are None.
  renderer = object.__new__(sp_model.ModelRendererSP)
  renderer._ch_styles_frame, renderer._ch_styles = -1, None
  ui = SimpleNamespace(sm=make_sm(chEnabled=False), CP=SimpleNamespace(brand='tesla'), started_frame=0)
  with patch.object(sp_model, 'ui_state', ui):
    for i in range(4):
      for prob in (0.0, 0.3, 0.7, 0.95):
        assert renderer._lane_line_width(i, prob) == 0.025 * prob
        color = renderer._lane_line_color(i, prob)
        stock = int(np.clip(prob, 0.0, 0.7) * 255)
        assert (color.r, color.g, color.b, color.a) == (255, 255, 255, stock)


def test_0x239_left_lane_changeable_right_absent():
  styles = overlay.lane_line_styles(make_sm(left=True, right=False), True, 0)
  assert styles == [(0.05, overlay.OUTER_ON), (0.08, overlay.GREEN), (0.08, overlay.GREY), (0.05, overlay.OUTER_OFF)]

  renderer = object.__new__(sp_model.ModelRendererSP)
  renderer._ch_styles_frame, renderer._ch_styles = -1, None
  ui = SimpleNamespace(sm=make_sm(left=True, right=False), CP=SimpleNamespace(brand='tesla'), started_frame=0)
  with patch.object(sp_model, 'ui_state', ui):
    assert renderer._lane_line_width(1, 0.9) == 0.08 * 0.9 and renderer._lane_line_width(0, 0.9) == 0.05 * 0.9
    ego_left, ego_right = renderer._lane_line_color(1, 0.9), renderer._lane_line_color(2, 0.9)
    assert (ego_left.r, ego_left.g, ego_left.b, ego_left.a) == (0, 255, 64, int(0.75 * 255))
    assert (ego_right.r, ego_right.g, ego_right.b) == overlay.GREY
    assert renderer._lane_line_color(3, 0.0).a == 0
    ui.sm = make_sm(left=False, right=True)  # cached per SubMaster frame: a new frame recomputes
    assert renderer._lane_line_color(1, 0.9).g == 255
    ui.sm.frame = 2
    assert (renderer._lane_line_color(1, 0.9).r, renderer._lane_line_color(2, 0.9).g) == (150, 255)


def test_block_or_blindspot_turns_lane_grey():
  for kwargs in ({'left_allowed': False}, {'left_blind': True}, {'left': False}):
    styles = overlay.lane_line_styles(make_sm(**{'left': True, 'right': True, **kwargs}), True, 0)
    assert styles[1][1] == overlay.GREY and styles[2][1] == overlay.GREEN, kwargs
  styles = overlay.lane_line_styles(make_sm(left=True, right=True, right_blind=True), True, 0)
  assert styles[1][1] == overlay.GREEN and styles[2][1] == overlay.GREY


def test_solid_line_or_unconfirmed_permission_stays_grey():
  # Unknown/inactive permission or solid-line restriction must stay grey even when fail-open laneChange*Allowed is True.
  both_grey = [
    {'laneStatusFresh': False, 'autoLaneStatusFresh': False},   # both 0x247 & 0x399 stale
    {'laneStatus': 4},                                          # 0x247 stock AP inactive
    {'laneStatus': 1},                                          # 0x247 road not suitable
    {'laneStatus': 0},                                          # 0x247 disabled
    {'laneStatus': 16},                                         # 0x247 lane marking type (solid line)
    {'autoLaneStatusFresh': True, 'autoLaneStatus': 21},        # 0x399 solid lane line
  ]
  for kw in both_grey:
    styles = overlay.lane_line_styles(make_sm(left=True, right=True, **kw), True, 0)
    assert styles[1][1] == overlay.GREY and styles[2][1] == overlay.GREY, kw

  # Directional restrictions (including solid-line marking type on one side) turn only that side grey.
  left_green_right_grey = [
    {'laneStatus': 8},                                                            # 0x247 left only
    {'laneStatus': 10, 'requestStatus': 16},                                      # 0x247 right line type
    {'laneStatus': 10, 'autoLaneStatusFresh': True, 'autoLaneStatus': 27},        # 0x399 right line type
    {'laneStatusFresh': False, 'autoLaneStatusFresh': True, 'autoLaneStatus': 6}, # 0x399 alone confirms left only
  ]
  for kw in left_green_right_grey:
    styles = overlay.lane_line_styles(make_sm(left=True, right=True, **kw), True, 0)
    assert styles[1][1] == overlay.GREEN and styles[2][1] == overlay.GREY, kw
  # Fresh 10 Hz 0x247 both-sides permission outranks a slower 0x399 one-side-only (6/7): both stay green.
  for auto in (6, 7):
    styles = overlay.lane_line_styles(make_sm(left=True, right=True, laneStatus=10, autoLaneStatusFresh=True, autoLaneStatus=auto), True, 0)
    assert styles[1][1] == overlay.GREEN and styles[2][1] == overlay.GREEN, auto

  right_green_left_grey = [
    {'laneStatus': 9},                                                            # 0x247 right only
    {'laneStatus': 10, 'requestStatus': 11},                                      # 0x247 left line type
    {'laneStatus': 10, 'autoLaneStatusFresh': True, 'autoLaneStatus': 26},        # 0x399 left line type
    {'laneStatusFresh': False, 'autoLaneStatusFresh': True, 'autoLaneStatus': 7}, # 0x399 alone confirms right only
  ]
  for kw in right_green_left_grey:
    styles = overlay.lane_line_styles(make_sm(left=True, right=True, **kw), True, 0)
    assert styles[1][1] == overlay.GREY and styles[2][1] == overlay.GREEN, kw


def test_strip_state_targets_and_overtake():
  sm = make_sm(left=True, right=True, right_blind=True, carLogMux4Fresh=True, leadTargetDx=16.5, leadTargetVxRel=-2.3,
               leadTargetVxRelValid=True, secondLeadTargetDx=24.0, leftLaneTargetDx=45.0, rightLaneTargetDx=6.0,
               nearSideTargetRight=True, autoOvertakeState=2, autoOvertakeDirection=1, autoOvertakeReason=10)
  s = overlay.build_lane_strip_state(sm, True, 0)
  assert (s['left_changeable'], s['right_changeable'], s['lane_width_m'], s['lane_view_range_m']) == (True, False, 3.5625, 60)
  assert (s['lead_dx'], round(s['lead_vx_rel'], 3), s['second_lead_dx']) == (16.5, -2.3, 24.0)
  assert (s['left_dx'], s['right_dx'], s['right_near_blocked'], s['right_blindspot']) == (45.0, 6.0, True, True)
  assert (s['overtake_state'], s['overtake_dir'], s['overtake_reason']) == (2, 1, 10)

  sm['carStateSP'].teslaLaneGate.leadTargetVxRelValid = False
  assert overlay.build_lane_strip_state(sm, True, 0)['lead_vx_rel'] is None
  sm['carStateSP'].teslaLaneGate.carLogMux4Fresh = False  # stale 0x5D9: targets hidden, lanes kept
  s = overlay.build_lane_strip_state(sm, True, 0)
  assert (s['lead_dx'], s['left_dx'], s['right_dx'], s['second_lead_dx'], s['lanes_fresh']) == (0.0, 0.0, 0.0, 0.0, True)
  # 0x5D9 alone (no 0x239) still shows targets; lanes read absent and never changeable.
  s = overlay.build_lane_strip_state(make_sm(lanesFresh=False, carLogMux4Fresh=True, leadTargetDx=30.0), True, 0)
  assert s['lead_dx'] == 30.0 and not (s['left_exists'] or s['left_changeable']) and s['lane_width_m'] is None

  assert overlay.lead_color(12.0, None) == overlay.RED  # inside 15 m
  assert overlay.lead_color(30.0, -9.0) == overlay.RED  # TTC 3.3 s
  assert overlay.lead_color(30.0, -2.0) == overlay.AMBER
  assert overlay.lead_color(30.0, 2.0) == overlay.GREEN
  assert overlay.lead_color(30.0, None) == overlay.WHITE
  assert overlay.side_color(40.0, True) == overlay.RED
  assert overlay.side_color(20.0, False) == overlay.AMBER
  assert overlay.side_color(40.0, False) == overlay.CYAN


def _render(sm, rect=RECT, shadow=None):
  ui = SimpleNamespace(sm=sm, CP=SimpleNamespace(brand='tesla'), started_frame=0)
  draws = {name: patch.object(overlay.rl, name) for name in
           ('draw_rectangle_rounded', 'draw_rectangle_rec', 'draw_line_ex', 'draw_text_ex', 'draw_rectangle_rounded_lines_ex')}
  with patch.object(overlay, 'ui_state', ui), patch.object(overlay.gui_app, 'font', return_value=rl.Font()), \
       patch.object(overlay, 'measure_text_cached', return_value=rl.Vector2(60, 26)):
    mocks = {name: p.start() for name, p in draws.items()}
    try:
      with patch.object(overlay, 'read_lane_shadow', return_value=shadow), \
           patch.object(overlay, 'boottime_ns', return_value=shadow["stamp_ns"] if shadow else 0):
        overlay.ChLaneOverlayRenderer().render(rect)
    finally:
      for p in draws.values():
        p.stop()
  return mocks


def test_overtake_card_clears_the_traffic_light_with_or_without_sidebar():
  from openpilot.selfdrive.ui.layouts.sidebar import SIDEBAR_WIDTH
  for inset in (0, SIDEBAR_WIDTH):
    view = rl.Rectangle(inset, RECT.y, RECT.width - inset, RECT.height)
    light = traffic_card_rect(view)
    card = overlay.ChLaneOverlayRenderer().card_rect(view)
    assert light.x + light.width < card.x
    assert card.x + card.width < view.x + view.width / 2


def test_renderer_bounds_and_labels():
  sm = make_sm(left=True, right=True, left_blind=True, carLogMux4Fresh=True, leadTargetDx=60.0, leadTargetVxRel=-8.0,
               leadTargetVxRelValid=True, secondLeadTargetDx=62.0, leftLaneTargetDx=0.5, rightLaneTargetDx=30.0,
               autoOvertakeState=4, autoOvertakeReason=6)
  mocks = _render(sm)
  card = overlay.ChLaneOverlayRenderer().card_rect(RECT)
  assert RECT.x <= card.x and card.x + card.width <= RECT.x + RECT.width / 2
  assert card.y >= 45 + 230  # below the set-speed box
  assert card.x + card.width <= RECT.width and card.y + card.height <= RECT.height

  def inside(x, y):
    return card.x - 1 <= x <= card.x + card.width + 1 and card.y - 1 <= y <= card.y + card.height + 1
  for name in ('draw_rectangle_rounded', 'draw_rectangle_rec', 'draw_rectangle_rounded_lines_ex'):
    for call in mocks[name].call_args_list:
      r = call.args[0]
      assert inside(r.x, r.y) and inside(r.x + r.width, r.y + r.height), (name, r.x, r.y, r.width, r.height)
  for call in mocks['draw_line_ex'].call_args_list:
    assert inside(call.args[0].x, call.args[0].y) and inside(call.args[1].x, call.args[1].y)
  texts = [call.args[1] for call in mocks['draw_text_ex'].call_args_list]
  for call in mocks['draw_text_ex'].call_args_list:
    assert inside(call.args[2].x, call.args[2].y), call.args[1]
  assert {'3.6m', '2nd', '60.0m', '-8.0m/s', '0.5m', '30.0m', 'Overtake: Blocked'} <= set(texts), texts
  assert 'Target lane occupied' in texts, texts  # the blocking reason is shown under the state
  pill_sizes = [call.args[3] for call in mocks['draw_text_ex'].call_args_list if call.args[1] in ('Overtake: Blocked', 'Target lane occupied')]
  assert min(pill_sizes) >= 34, pill_sizes
  lead_box, second_box = (next(c.args[0] for c in mocks[name].call_args_list if c.args[0].width < card.width / 3 and
                                              abs(c.args[0].x + c.args[0].width / 2 - (card.x + card.width / 2)) < 1)
                          for name in ('draw_rectangle_rounded', 'draw_rectangle_rounded_lines_ex'))
  assert second_box.y + second_box.height < lead_box.y  # 2 m apart in 0x5D9, still drawn without overlap
  lines = [call.args[3] for call in mocks['draw_line_ex'].call_args_list if call.args[2] == 6]
  assert [(c.r, c.g, c.b) for c in lines] == [overlay.GREY, overlay.GREEN]  # left blind spot: grey; right clear: green

  # Lead and 2nd lead beyond the 80 m range: the lead pins to the top, the 2nd marker is hidden rather than drawn off the card.
  sm['carStateSP'].teslaLaneGate.leadTargetDx, sm['carStateSP'].teslaLaneGate.secondLeadTargetDx = 200.0, 230.0
  texts = [call.args[1] for call in _render(sm)['draw_text_ex'].call_args_list]
  assert '200.0m' in texts and '2nd' not in texts

  assert not any(m.called for m in _render(make_sm(chEnabled=False)).values())
  mocks = _render(make_sm(left=False, right=False, virtualLaneViewRange=0), rl.Rectangle(0, 0, 400, 200))
  texts = [call.args[1] for call in mocks['draw_text_ex'].call_args_list]
  assert texts == []  # no width (view range 0), no targets, no overtake pill


def test_ch_debug_lines_add_lanes_and_lead():
  sm = make_sm(left=True, right=False, carLogMux4Fresh=True, leadTargetDx=16.5, leadTargetVxRel=2.3, leadTargetVxRelValid=True,
               leftLaneTargetDx=8.0)
  gate = sm['carStateSP'].teslaLaneGate
  lines = hud.ch_debug_lines(gate)
  assert lines[3] == '0x5D9: Lead 16.5 m +2.3 m/s / Left 8.0 m', lines
  assert lines[-2] == '0x239: Left Lane present / Right No lane · Lane width 3.6 m', lines
  assert lines[-1].startswith('CH GPS:')
  gate.leadTargetVxRelValid, gate.virtualLaneViewRange = False, 0
  lines = hud.ch_debug_lines(gate)
  assert lines[3] == '0x5D9: Lead 16.5 m / Left 8.0 m' and lines[-2] == '0x239: Left Lane present / Right No lane'
  gate.lanesFresh = gate.carLogMux4Fresh = False
  assert not any(line.startswith('0x239') for line in hud.ch_debug_lines(gate))
  assert hud.ch_debug_lines(gate)[3] == '0x5D9: No data'

  # Blind-spot warning stays first ahead of the longer CH box.
  gate.lanesFresh = True
  sm['carState'].leftBlindspot = True
  ui = SimpleNamespace(CP=SimpleNamespace(brand='tesla'), sm=sm, started_frame=0, developer_ui=0)
  with patch.object(hud, 'ui_state', ui), patch.object(hud.gui_app, 'font', return_value=rl.Font()), \
       patch.object(hud, 'wrap_text', side_effect=lambda font, line, size, width: [line]), \
       patch.object(hud.rl, 'draw_rectangle_rec'), patch.object(hud.rl, 'draw_text_ex') as draw:
    hud.draw_lane_change_status(rl.Rectangle(0, 0, 2160, 420))
    drawn = [call.args[1] for call in draw.call_args_list]
    assert drawn[0] == '0x39B: Left Blind spot occupied', drawn


def shadow(**kw):
  data = {"count": 3, "lanes": [1], "goals": [2, 3], "actions": [1], "move": 1, "source": "tesla",
          "reason": "unanimous adjacent move", "signal_qualified": True, "stamp_ns": 5_000_000_000}
  return {**data, **kw}


def link_only_shadow(**kw):
  return shadow(count=5, lanes=[2, 3, 4], goals=[], actions=[], move=0, reason="link lanes only", signal_qualified=False,
                link_lanes=5, link_match=False, lanes_match=False, rec_fresh=False, uncertain_flags=[], **kw)


def nav_sm(sm, kph=60, maneuver=15, distance=120, age=0.1):
  sm['navStateSP'] = SimpleNamespace(phoneLocationOk=True, routeOk=True, hasRoadAttributes=True, hasNavState=True,
                                     roadAttributes=SimpleNamespace(speedLimitKph=kph),
                                     navState=SimpleNamespace(maneuverType=maneuver, distanceToManeuverM=distance))
  sm.valid['navStateSP'] = True
  sm.recv_time = {'navStateSP': time.monotonic() - age}
  return sm


def test_lane_shadow_file_is_fail_safe(tmp_path):
  path = tmp_path / "xlink_lane_shadow.json"
  now = 6_000_000_000
  assert overlay.read_lane_shadow(path, now) is None  # missing
  for raw in ("{", "[]", json.dumps(shadow(count=0)), json.dumps(shadow(lanes=[4])), json.dumps(shadow(move=2)),
              json.dumps({k: v for k, v in shadow().items() if k != "goals"}), json.dumps(shadow(stamp_ns="x"))):
    path.write_text(raw)
    assert overlay.read_lane_shadow(path, now) is None, raw
  path.write_text(json.dumps(shadow()))
  assert overlay.read_lane_shadow(path, now)["lanes"] == [1]
  path.write_text(json.dumps(link_only_shadow()))
  assert overlay.read_lane_shadow(path, now)["goals"] == []
  assert overlay.read_lane_shadow(path, 7_000_000_000) is None  # 2 s old


def test_mismatched_junction_arrows_keep_current_lane_strip(tmp_path):
  path = tmp_path / "xlink_lane_shadow.json"
  now = 5_000_000_000
  gate = SimpleNamespace(chEnabled=True, lanesFresh=True, virtualLaneViewRange=65, virtualLaneWidth=3.5,
                         leftFork=3, rightFork=3, leftLaneExists=False, rightLaneExists=True, navDriverPaused=False)
  car = SimpleNamespace(leftBlinker=False, rightBlinker=False)
  model = SimpleNamespace(laneLines=[], laneLineProbs=[], meta=SimpleNamespace(laneChangeState="off"))
  report = {"path": 3, "front": [0, 0, 0], "segment": 5, "link": 10, "rec_segment": 5, "rec_link": 11, "rec_active": True}
  for fields, title in (({"count": 2, "group": 7}, "Route: Keep"), ({"link_lanes": 2}, "Road lanes")):
    result = LaneShadow().observe((now, {**report, **fields}), now, gate, car, model, True, True)
    path.write_text(json.dumps(dict(result, stamp_ns=now)))
    data = overlay.read_lane_shadow(path, now)
    assert data is not None
    route = overlay.build_lane_strip_state(make_sm(), True, 0, data)["route"]
    assert (route["title"], route["count"], route["goals"], route["direction"], route["qualified"]) == (title, 2, [], 0, False)


def test_lane_shadow_read_is_throttled(tmp_path):
  reads, clock = [], [10_000_000_000]
  renderer = overlay.ChLaneOverlayRenderer()
  with patch.object(overlay, 'read_lane_shadow', side_effect=lambda path, now: reads.append(now) or shadow(stamp_ns=now)), \
       patch.object(overlay, 'boottime_ns', side_effect=lambda: clock[0]):
    for _ in range(6):  # 100 ms apart
      renderer.lane_shadow()
      clock[0] += 100_000_000
    assert len(reads) == 2
    clock[0] += 2_000_000_000  # no fresh read yet: the cached shadow expires on its own stamp
    reads.clear()
    with patch.object(overlay, 'read_lane_shadow', return_value=None):
      assert renderer.lane_shadow() is None


def test_route_state_strategy_and_nav_badge():
  sm = make_sm(left=False, right=True)
  assert overlay.build_lane_strip_state(sm, True, 0)['route'] is None
  r = overlay.build_lane_strip_state(nav_sm(sm), True, 0, shadow())['route']
  assert (r['count'], r['lanes'], r['goals'], r['direction'], r['qualified']) == (3, [1], [2, 3], 1, True)
  assert (r['title'], r['detail'], r['limit_kph'], r['turn'], r['turn_m']) == ('Route: Move right', '1 -> 2,3 · Tesla', 60, 'Left turn', 120)
  cases = [
    (shadow(move=0, reason="side not confirmed clear", signal_qualified=False), 'Route: Move right', 'Side blocked'),
    (shadow(lanes=[2], actions=[0], move=0, reason="already recommended"), 'Route: Keep', 'Already in lane'),
    (shadow(move=0, reason="different link or lane count, or guide unavailable"), 'Route: Move right', 'Guide unavailable'),
    (shadow(move=0, reason="driver cancelled"), 'Route: Move right', 'Driver paused'),
    (shadow(lanes=[2, 3], goals=[1, 4], actions=[-1, 1], move=0, reason="candidates disagree"), 'Route: Keep', 'Candidates disagree'),
    (shadow(source="edges", signal_qualified=False), 'Route: Move right', '1 -> 2,3 · Road edges'),
  ]
  for data, title, detail in cases:
    r = overlay.build_lane_strip_state(sm, True, 0, data)['route']
    assert (r['title'], r['detail']) == (title, detail), data
    assert not r['qualified'] or data['move']
  # Stale or invalid navStateSP: no badge. Unknown (0) / none (254) limits and straight maneuvers are hidden.
  for kw in ({'age': 2.5}, {'kph': 0, 'maneuver': 8}, {'kph': 254, 'distance': 0xFFFFFFFF}):
    r = overlay.build_lane_strip_state(nav_sm(make_sm(), **kw), True, 0, shadow())['route']
    assert (r['limit_kph'], r['turn']) == (None, None), kw
  r = overlay.build_lane_strip_state(nav_sm(make_sm(), maneuver=13), True, 0, shadow())['route']
  assert r['turn'] == 'U-turn'
  # Ordinary road, link lanes only: the road's lanes, never a move or an error label.
  r = overlay.build_lane_strip_state(nav_sm(make_sm()), True, 0, link_only_shadow())['route']
  assert (r['count'], r['goals'], r['direction'], r['qualified']) == (5, [], 0, False)
  assert (r['title'], r['detail'], r['limit_kph']) == ('Road lanes', '2,3,4 · Tesla', 60)


def test_nav_badge_without_shadow():
  sm = make_sm()
  assert overlay.build_lane_strip_state(sm, True, 0)['nav_badge'] is None  # navStateSP not subscribed
  state = overlay.build_lane_strip_state(nav_sm(make_sm()), True, 0)
  assert state['route'] is None and state['nav_badge'] == {'limit_kph': 60, 'turn': 'Left turn', 'turn_m': 120}
  assert overlay.build_lane_strip_state(nav_sm(make_sm(), kph=0, maneuver=8), True, 0)['nav_badge'] is None
  assert overlay.build_lane_strip_state(nav_sm(make_sm(), age=2.5), True, 0)['nav_badge'] is None
  assert overlay.build_lane_strip_state(nav_sm(make_sm(), kph=0), True, 0)['nav_badge'] == {'limit_kph': None, 'turn': 'Left turn',
                                                                                            'turn_m': 120}
  # The shadow carries the badge itself.
  assert overlay.build_lane_strip_state(nav_sm(make_sm()), True, 0, shadow())['nav_badge'] is None


def test_nav_badge_card_bounds_without_shadow():
  from openpilot.selfdrive.ui.layouts.sidebar import SIDEBAR_WIDTH
  renderer = overlay.ChLaneOverlayRenderer()
  kw = {'left': True, 'right': True, 'carLogMux4Fresh': True, 'leadTargetDx': 60.0, 'autoOvertakeState': 4, 'autoOvertakeReason': 6}
  for inset in (0, SIDEBAR_WIDTH):
    view = rl.Rectangle(inset, RECT.y, RECT.width - inset, RECT.height)
    plain = _render(make_sm(**kw), view)
    base = renderer.card_rect(view)
    background = plain['draw_rectangle_rounded'].call_args_list[0].args[0]
    assert (background.y, background.height) == (base.y, base.height)  # no shadow, no navStateSP: the card is unchanged
    assert 'km/h' not in ' '.join(c.args[1] for c in plain['draw_text_ex'].call_args_list)

    mocks = _render(nav_sm(make_sm(**kw)), view)
    card = renderer.card_rect(view, renderer.route_extra(False, True))
    assert base.height < card.height < renderer.card_rect(view, renderer.route_extra(True)).height
    assert mocks['draw_rectangle_rounded'].call_args_list[0].args[0].height == card.height
    light = traffic_card_rect(view)
    assert light.x + light.width < card.x and card.y >= 45 + 230 and card.y + card.height <= view.y + view.height

    def inside(x, y, card=card):
      return card.x - 1 <= x <= card.x + card.width + 1 and card.y - 1 <= y <= card.y + card.height + 1
    for name in ('draw_rectangle_rounded', 'draw_rectangle_rec', 'draw_rectangle_rounded_lines_ex'):
      for call in mocks[name].call_args_list:
        r = call.args[0]
        assert inside(r.x, r.y) and inside(r.x + r.width, r.y + r.height), (name, r.x, r.y, r.width, r.height)
    texts = {call.args[1]: call.args[2].y for call in mocks['draw_text_ex'].call_args_list}
    assert texts['60 km/h · Left turn 120 m'] + 26 < texts['60.0m'] < texts['Overtake: Blocked'], texts
    lanes_top = min(c.args[0].y for c in mocks['draw_rectangle_rec'].call_args_list)
    assert texts['60 km/h · Left turn 120 m'] + 26 <= lanes_top  # the badge never overlaps the 3-lane view


def test_link_only_strip_renders():
  sm = nav_sm(make_sm(left=True, right=True))
  mocks = _render(sm, RECT, link_only_shadow())
  card = overlay.ChLaneOverlayRenderer().card_rect(RECT, overlay.ChLaneOverlayRenderer().route_extra(True))
  texts = [c.args[1] for c in mocks['draw_text_ex'].call_args_list]
  assert {'Road lanes', '2,3,4 · Tesla', '60 km/h · Left turn 120 m'} <= set(texts), texts
  strip = [c.args for c in mocks['draw_rectangle_rounded'].call_args_list if c.args[0].height == overlay.ChLaneOverlayRenderer.STRIP_H]
  assert len(strip) == 5 and all((c[3].r, c[3].g, c[3].b) != overlay.GREEN for c in strip)  # no recommended lane
  assert len(mocks['draw_rectangle_rounded_lines_ex'].call_args_list) == 3  # ego candidates 2,3,4
  assert all(card.y <= c[0].y for c in strip)


def test_unified_card_bounds_with_route_and_overtake():
  from openpilot.selfdrive.ui.layouts.sidebar import SIDEBAR_WIDTH
  sm = nav_sm(make_sm(left=True, right=True, carLogMux4Fresh=True, leadTargetDx=60.0, leadTargetVxRel=-8.0, leadTargetVxRelValid=True,
                      leftLaneTargetDx=0.5, rightLaneTargetDx=30.0, autoOvertakeState=4, autoOvertakeReason=6))
  data = shadow(count=8, lanes=[3, 4], goals=[1, 2], actions=[-1], move=-1)
  renderer = overlay.ChLaneOverlayRenderer()
  for inset in (0, SIDEBAR_WIDTH):
    view = rl.Rectangle(inset, RECT.y, RECT.width - inset, RECT.height)
    mocks = _render(sm, view, data)
    card = renderer.card_rect(view, renderer.route_extra(True))
    light = traffic_card_rect(view)
    assert view.x <= card.x and light.x + light.width < card.x and card.x + card.width < view.x + view.width / 2
    assert card.y >= 45 + 230 and card.y + card.height <= view.y + view.height
    assert card.height > renderer.card_rect(view).height  # grows for the strip and the strategy instead of squeezing the lanes

    def inside(x, y, card=card):
      return card.x - 1 <= x <= card.x + card.width + 1 and card.y - 1 <= y <= card.y + card.height + 1
    for name in ('draw_rectangle_rounded', 'draw_rectangle_rec', 'draw_rectangle_rounded_lines_ex'):
      for call in mocks[name].call_args_list:
        r = call.args[0]
        assert inside(r.x, r.y) and inside(r.x + r.width, r.y + r.height), (name, r.x, r.y, r.width, r.height)
    for call in mocks['draw_line_ex'].call_args_list:
      assert inside(call.args[0].x, call.args[0].y) and inside(call.args[1].x, call.args[1].y)
    texts = {call.args[1]: call.args[2].y for call in mocks['draw_text_ex'].call_args_list}
    for call in mocks['draw_text_ex'].call_args_list:
      assert inside(call.args[2].x, call.args[2].y), call.args[1]
    assert {'Route: Move left', '3,4 -> 1,2 · Tesla', 'Overtake: Blocked', 'Target lane occupied', '60 km/h · Left turn 120 m'} <= set(texts)
    # Stacked: lane strip, badge, 3-lane view, route strategy, overtake status.
    assert texts['60 km/h · Left turn 120 m'] < texts['60.0m'] < texts['Route: Move left'] < texts['3,4 -> 1,2 · Tesla'] \
      < texts['Overtake: Blocked'] < texts['Target lane occupied']
    pill = max((c.args[0] for c in mocks['draw_rectangle_rounded'].call_args_list), key=lambda r: r.y)
    assert texts['3,4 -> 1,2 · Tesla'] + 26 <= pill.y  # the strategy never overlaps the overtake pill
    strip = [c.args[0] for c in mocks['draw_rectangle_rounded'].call_args_list if c.args[0].y < texts['60 km/h · Left turn 120 m']]
    assert len(strip) >= 8 + 1  # card background plus one box per lane


def test_new_labels_translated():
  assert set(overlay.ROUTE_SOURCE_LABELS) == {"map", "tesla", "tracked", "edges", "unanchored"}  # every LaneTracker source
  keys = ['Lead', 'Lane present', 'No lane', 'Lane width', overlay.LINK_ONLY_TITLE, *overlay.OVERTAKE_LABELS.values(),
          *overlay.OVERTAKE_REASON_LABELS.values(), *overlay.ROUTE_TITLES.values(), *overlay.ROUTE_REASON_LABELS.values(),
          *overlay.ROUTE_SOURCE_LABELS.values(), *overlay.TURN_LABELS.values()]
  for po in ('app_zh-CHS.po', 'app_zh-CHT.po'):
    translations, _ = load_translations(Path('openpilot/selfdrive/ui/translations') / po)
    assert not [key for key in keys if key not in translations], po
