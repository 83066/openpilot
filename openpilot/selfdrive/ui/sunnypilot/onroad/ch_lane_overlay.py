"""Tesla CH CAN onroad overlay: mici-style 0x239 lane-line colors and one card with the Amap N-lane strip, the
3-lane / 0x5D9 target view, the route lane strategy and the auto-overtake status.

The pure helpers (lane_line_styles, build_lane_strip_state, read_lane_shadow, lead_color, side_color) read only a SubMaster,
a lane-shadow dict or a file, so they test headlessly. Every helper returns None unless the car is a Tesla, carStateSP
is fresh and TeslaChCan is on, so the stock ModelRenderer path stays byte-for-byte unchanged otherwise.
"""
import json
import time
from pathlib import Path

import numpy as np
import pyray as rl

from openpilot.common.hardware.hw import Paths
from openpilot.sunnypilot.common.clock import boottime_ns
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import read_maneuver
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import TURN_LEFT, TURN_RIGHT
from openpilot.selfdrive.ui.sunnypilot.onroad.lane_change_status import car_state_sp_fresh
from openpilot.selfdrive.ui.sunnypilot.onroad.traffic_control import traffic_card_rect
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Action, published_allows
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.lib.text_measure import measure_text_cached

GREEN, GREY = (0, 255, 64), (150, 150, 150)
OUTER_ON, OUTER_OFF = (200, 200, 200), (110, 110, 110)
RED, AMBER, CYAN, WHITE = (255, 64, 48), (255, 176, 0), (90, 220, 255), (235, 235, 235)
EGO_WIDTH, OUTER_WIDTH = 0.08, 0.05  # half width in m per unit lane-line probability (stock: 0.025)
LINE_ALPHA_MAX = 0.75
STRIP_RANGE_M = 80.0  # card top = 80 m ahead of ego
NEAR_LEAD_M, LEAD_TTC_S, NEAR_SIDE_M = 15.0, 4.0, 25.0
OVERTAKE_LABELS = {1: tr_noop("Overtake: Evaluating"), 2: tr_noop("Overtaking left"), 3: tr_noop("Overtaking right"),
                   4: tr_noop("Overtake: Blocked"), 5: tr_noop("Overtake: Cooldown")}
# carStateSP.teslaLaneGate.autoOvertakeReason, shown under "Overtake: Blocked".
OVERTAKE_REASON_LABELS = {2: tr_noop("Speed too low"), 3: tr_noop("No slow lead"), 4: tr_noop("No passing lane"),
                          5: tr_noop("Lane blocked"), 6: tr_noop("Target lane occupied"), 7: tr_noop("Curve ahead"),
                          8: tr_noop("Navigation or stalk conflict"), 11: tr_noop("Traffic light or stop ahead"),
                          12: tr_noop("Lead stopping"), 13: tr_noop("Navigation route"), 14: tr_noop("Road type unknown")}
# phonelinkd xlink_lane_shadow.json (lane_fusion_shadow): the route lane strategy.
SHADOW_STALE_NS, SHADOW_READ_NS = 2_000_000_000, 250_000_000
NAV_FRESH_S = 2.0
ROUTE_TITLES = {-1: tr_noop("Route: Move left"), 0: tr_noop("Route: Keep"), 1: tr_noop("Route: Move right")}
LINK_ONLY_TITLE = tr_noop("Road lanes")  # lane_fusion_shadow "link lanes only": the strip without a junction lane guide
ROUTE_REASON_LABELS = {"different link or lane count, or guide unavailable": tr_noop("Guide unavailable"),
                       "driver cancelled": tr_noop("Driver paused"), "geometry uncertain or crossing in progress": tr_noop("Lane uncertain"),
                       "insufficient lane evidence": tr_noop("Lane unknown"), "candidates disagree": tr_noop("Candidates disagree"),
                       "already recommended": tr_noop("Already in lane"), "side not confirmed clear": tr_noop("Side blocked")}
ROUTE_SOURCE_LABELS = {"map": tr_noop("Map"), "tesla": tr_noop("Tesla"), "tracked": tr_noop("Tracked"), "edges": tr_noop("Road edges"),
                       "unanchored": tr_noop("Unanchored")}
TURN_LABELS = {**dict.fromkeys((TURN_LEFT[1], TURN_LEFT[2]), tr_noop("Left turn")),
               **dict.fromkeys((TURN_RIGHT[0], TURN_RIGHT[1]), tr_noop("Right turn")),
               **dict.fromkeys((TURN_LEFT[0], TURN_RIGHT[2]), tr_noop("U-turn"))}


def _gate(sm, is_tesla: bool, started_frame: int):
  if not is_tesla or not car_state_sp_fresh(sm, started_frame):
    return None
  gate = sm['carStateSP'].teslaLaneGate
  return gate if gate.chEnabled else None


def _changeable(sm, gate) -> tuple[bool, bool]:
  """A side is changeable only when 0x239 reports its lane, fresh 0x247/0x399 affirmatively permits it without
  line-type or CH gate blocks, and no blind-spot vehicle is there."""
  state_sp, car_state = sm['carStateSP'], sm['carState']
  return (published_allows(Action.CONFIRMED_OPEN, state_sp, "Left", car_state.leftBlindspot),
          published_allows(Action.CONFIRMED_OPEN, state_sp, "Right", car_state.rightBlindspot))


def lane_line_styles(sm, is_tesla: bool, started_frame: int) -> list[tuple[float, tuple[int, int, int]]] | None:
  """(half-width factor, RGB) for model lane lines 0 outer-left, 1 ego-left, 2 ego-right, 3 outer-right; None keeps stock."""
  gate = _gate(sm, is_tesla, started_frame)
  if gate is None or not gate.lanesFresh:
    return None
  left, right = _changeable(sm, gate)
  return [(OUTER_WIDTH, OUTER_ON if gate.leftLaneExists else OUTER_OFF),
          (EGO_WIDTH, GREEN if left else GREY),
          (EGO_WIDTH, GREEN if right else GREY),
          (OUTER_WIDTH, OUTER_ON if gate.rightLaneExists else OUTER_OFF)]


def lane_line_alpha(prob: float) -> int:
  return int(np.clip(prob, 0.0, LINE_ALPHA_MAX) * 255)


def read_lane_shadow(path: Path, now_ns: int) -> dict | None:
  """The phonelinkd lane shadow when fresh and well formed; None on a missing, corrupt, partial or stale file."""
  try:
    data = json.loads(path.read_bytes())
    n = data["count"]
    if not (type(n) is int and 1 <= n <= 32 and type(data["stamp_ns"]) is int and 0 <= now_ns - data["stamp_ns"] < SHADOW_STALE_NS and
            all(type(v) is int and 1 <= v <= n for key in ("lanes", "goals") for v in data[key]) and
            all(type(v) is int for v in data["actions"]) and data["move"] in (-1, 0, 1) and
            isinstance(data["reason"], str) and isinstance(data["source"], str)):
      return None
    return data
  except (OSError, ValueError, TypeError, KeyError):
    return None


def _nav(sm):
  """Fresh navStateSP, or None (not subscribed, invalid or older than NAV_FRESH_S)."""
  try:
    nav = sm['navStateSP']
  except KeyError:
    return None
  recv = getattr(sm, 'recv_time', {}).get('navStateSP', 0.)
  return nav if sm.valid.get('navStateSP', False) and recv > 0 and time.monotonic() - recv <= NAV_FRESH_S else None


def _nav_badge(nav, v_ego: float = 0.0) -> dict:
  """The road speed limit and upcoming turn from fresh navStateSP; each None when unknown."""
  limit_kph = turn = turn_m = None
  if nav is not None and nav.phoneLocationOk:
    kph = nav.roadAttributes.speedLimitKph
    limit_kph = int(kph) if nav.hasRoadAttributes and 1 <= kph <= 250 else None  # 0 unknown, 254 no limit
    m = read_maneuver(nav, v_ego=v_ego)
    if m.valid and m.maneuver_type in TURN_LABELS and m.distance_m is not None and 0 < m.distance_m:
      turn, turn_m = TURN_LABELS[m.maneuver_type], int(m.distance_m)
  return {'limit_kph': limit_kph, 'turn': turn, 'turn_m': turn_m}


def _route_state(shadow: dict, nav, v_ego: float = 0.0) -> dict:
  lanes, goals = shadow["lanes"], shadow["goals"]
  actions = shadow["actions"]
  direction = actions[0] if len(actions) == 1 and actions[0] in (-1, 1) else 0
  link_only = shadow["reason"] == "link lanes only"
  reason = ROUTE_REASON_LABELS.get(shadow["reason"])
  source = ROUTE_SOURCE_LABELS.get(shadow["source"], shadow["source"])
  if link_only:
    detail = f"{','.join(map(str, lanes)) or '?'} · {tr(source)}"
  elif reason:
    detail = tr(reason)
  else:
    detail = f"{','.join(map(str, lanes)) or '?'} -> {','.join(map(str, goals)) or '?'} · {tr(source)}"
  return {
    'count': shadow["count"], 'lanes': lanes, 'goals': goals, 'direction': direction,
    'qualified': bool(shadow.get("signal_qualified")) and shadow["move"] != 0,
    'title': LINK_ONLY_TITLE if link_only else ROUTE_TITLES[direction],
    'detail': detail,
    **_nav_badge(nav, v_ego),
  }


def build_lane_strip_state(sm, is_tesla: bool, started_frame: int, shadow: dict | None = None) -> dict | None:
  gate = _gate(sm, is_tesla, started_frame)
  if gate is None or not (gate.lanesFresh or gate.carLogMux4Fresh):
    return None
  left, right = _changeable(sm, gate)
  lanes, targets = bool(gate.lanesFresh), bool(gate.carLogMux4Fresh)
  car_state = sm['carState']
  nav = _nav(sm)
  badge = None if shadow else _nav_badge(nav, getattr(car_state, 'vEgo', 0.0))

  def target(value: float) -> float:
    return float(value) if targets else 0.0  # stale 0x5D9 targets are hidden, never drawn at their last position

  return {
    'lanes_fresh': lanes,
    'left_exists': lanes and bool(gate.leftLaneExists),
    'right_exists': lanes and bool(gate.rightLaneExists),
    'left_changeable': left,
    'right_changeable': right,
    'lane_width_m': float(gate.virtualLaneWidth) if lanes and gate.virtualLaneViewRange > 0 else None,
    'lane_view_range_m': int(gate.virtualLaneViewRange) if lanes else 0,
    'lane_c0_m': float(gate.virtualLaneC0) if lanes else 0.0,
    'targets_fresh': targets,
    'lead_dx': target(gate.leadTargetDx),
    'lead_vx_rel': float(gate.leadTargetVxRel) if targets and gate.leadTargetVxRelValid else None,
    'second_lead_dx': target(gate.secondLeadTargetDx),
    'left_dx': target(gate.leftLaneTargetDx),
    'right_dx': target(gate.rightLaneTargetDx),
    'left_near_blocked': bool(gate.nearSideTargetLeft),
    'right_near_blocked': bool(gate.nearSideTargetRight),
    'left_blindspot': bool(car_state.leftBlindspot),
    'right_blindspot': bool(car_state.rightBlindspot),
    'overtake_state': int(gate.autoOvertakeState),
    'overtake_dir': int(gate.autoOvertakeDirection),
    'overtake_reason': int(gate.autoOvertakeReason),
    'route': _route_state(shadow, nav, getattr(car_state, 'vEgo', 0.0)) if shadow else None,
    'nav_badge': badge if badge and (badge['limit_kph'] or badge['turn']) else None,  # without a shadow: badge row only
  }


def lead_color(dx: float, vx_rel: float | None) -> tuple[int, int, int]:
  """Red when close or closing with TTC < 4 s, amber when closing, green when pulling away, white otherwise."""
  closing = vx_rel is not None and vx_rel < -0.3
  if dx < NEAR_LEAD_M or (closing and dx / -vx_rel < LEAD_TTC_S):
    return RED
  if closing:
    return AMBER
  return GREEN if vx_rel is not None and vx_rel > 0.3 else WHITE


def side_color(dx: float, blocked: bool) -> tuple[int, int, int]:
  return RED if blocked else AMBER if dx < NEAR_SIDE_M else CYAN


def _color(rgb, alpha: int = 255) -> rl.Color:
  return rl.Color(rgb[0], rgb[1], rgb[2], alpha)


class ChLaneOverlayRenderer:
  """Upper-left card, top to bottom: the Amap N-lane strip with the road limit / turn badge, three lanes with 0x239
  changeability dividers and 0x5D9 lead / side targets, the route lane strategy and the auto-overtake state."""
  PAD, PILL_H = 16, 96
  STRIP_H, BADGE_H, ROUTE_H = 34, 32, 70

  def __init__(self):
    self.shadow_path = Path(Paths.shm_path()) / "xlink_lane_shadow.json"
    self._shadow = None
    self._shadow_check = 0

  def lane_shadow(self) -> dict | None:
    now = boottime_ns()
    if now - self._shadow_check >= SHADOW_READ_NS:
      self._shadow_check = now
      self._shadow = read_lane_shadow(self.shadow_path, now)
    if self._shadow is not None and now - self._shadow["stamp_ns"] >= SHADOW_STALE_NS:
      self._shadow = None
    return self._shadow

  def render(self, rect: rl.Rectangle) -> None:
    is_tesla = ui_state.CP is not None and ui_state.CP.brand == 'tesla'
    state = build_lane_strip_state(ui_state.sm, is_tesla, ui_state.started_frame, self.lane_shadow() if is_tesla else None)
    if state is not None:
      self._draw(rect, state)

  def route_extra(self, route: bool, badge: bool = False) -> int:
    return self.STRIP_H + 8 + self.BADGE_H + self.ROUTE_H if route else self.BADGE_H + 8 if badge else 0

  def card_rect(self, rect: rl.Rectangle, extra: int = 0) -> rl.Rectangle:
    width = min(380, int(rect.width * 0.19))
    height = min(380, int(rect.height * 0.40))
    height += max(0, min(extra, int(rect.height * 0.62) - height))  # the route rows grow the card while it fits
    light = traffic_card_rect(rect)
    x = light.x + light.width + self.PAD
    y = min(rect.y + rect.height * 0.28, rect.y + rect.height - height - 30)
    return rl.Rectangle(x, max(rect.y, y), width, height)

  def _text(self, text: str, center_x: float, y: float, size: int, rgb, bold: bool = False) -> None:
    font = gui_app.font(FontWeight.BOLD if bold else FontWeight.MEDIUM)
    width = measure_text_cached(font, text, size).x
    rl.draw_text_ex(font, text, rl.Vector2(center_x - width / 2, y), size, 0, _color(rgb))

  def _fit_text(self, text: str, center_x: float, y: float, size: int, max_width: float, rgb) -> None:
    """Centered text that shrinks (never below 28 px) to fit max_width."""
    font = gui_app.font(FontWeight.MEDIUM)
    width = measure_text_cached(font, text, size).x
    if width > max_width:
      size = max(28, int(size * max_width / width))
    self._text(text, center_x, y, size, rgb)

  def _draw_route_strip(self, card: rl.Rectangle, top: float, route: dict) -> None:
    """All Amap lanes: recommended lanes green, ego candidates outlined white with a blue marker."""
    pad, n = self.PAD, route['count']
    lane_w = (card.width - 2 * pad) / n
    for lane in range(1, n + 1):
      box = rl.Rectangle(card.x + pad + (lane - 1) * lane_w + 2, top, lane_w - 4, self.STRIP_H)
      goal, ego = lane in route['goals'], lane in route['lanes']
      rl.draw_rectangle_rounded(box, 0.3, 6, _color(GREEN, 170) if goal else rl.Color(255, 255, 255, 40))
      if ego:
        rl.draw_rectangle_rounded_lines_ex(box, 0.3, 6, 3, _color(WHITE))
        marker = min(box.width * 0.5, 18)
        rl.draw_rectangle_rounded(rl.Rectangle(box.x + (box.width - marker) / 2, top + self.STRIP_H - 12, marker, 8), 0.5, 4,
                                  rl.Color(80, 160, 255, 255))
    self._draw_badge(card, top + self.STRIP_H + 4, route)

  def _draw_badge(self, card: rl.Rectangle, y: float, info: dict) -> None:
    badge = [f"{info['limit_kph']} {tr('km/h')}"] if info['limit_kph'] else []
    if info['turn']:
      badge.append(f"{tr(info['turn'])} {info['turn_m']} m")
    if badge:
      self._fit_text(" · ".join(badge), card.x + card.width / 2, y, 28, card.width - 2 * self.PAD, WHITE)

  def _draw_route_strategy(self, card: rl.Rectangle, y: float, route: dict) -> None:
    rgb = GREEN if route['qualified'] else WHITE if route['direction'] == 0 else AMBER
    center, width = card.x + card.width / 2, card.width - 2 * self.PAD
    self._fit_text(tr(route['title']), center, y, 32, width, rgb)
    self._fit_text(route['detail'], center, y + 36, 28, width, WHITE)

  def _draw(self, rect: rl.Rectangle, s: dict) -> None:
    route, nav_badge = s.get('route'), s.get('nav_badge')
    card = self.card_rect(rect, self.route_extra(route is not None, nav_badge is not None))
    rl.draw_rectangle_rounded(card, 0.12, 8, rl.Color(0, 0, 0, 120))
    pad = self.PAD
    top, bottom = card.y + pad, card.y + card.height - pad - self.PILL_H - 8
    if route is not None:
      self._draw_route_strip(card, top, route)
      top += self.STRIP_H + 8 + self.BADGE_H
      bottom -= self.ROUTE_H
      self._draw_route_strategy(card, bottom + 4, route)
    elif nav_badge is not None:
      self._draw_badge(card, top, nav_badge)
      top += self.BADGE_H + 8
    col_w = (card.width - 2 * pad) / 3
    left_x = card.x + pad
    cols = [left_x + col_w * i for i in range(4)]  # lane boundaries

    for exists, x in ((s['left_exists'], cols[0]), (s['right_exists'], cols[2])):
      rl.draw_rectangle_rec(rl.Rectangle(x, top, col_w, bottom - top), rl.Color(255, 255, 255, 26 if exists else 0))
      if not exists:
        for y in range(int(top), int(bottom), 24):  # hatched: no lane reported
          rl.draw_line_ex(rl.Vector2(x + 6, y + 14), rl.Vector2(x + col_w - 6, y), 2, rl.Color(110, 110, 110, 90))
    rl.draw_rectangle_rec(rl.Rectangle(cols[1], top, col_w, bottom - top), rl.Color(255, 255, 255, 40))

    for x, exists in ((cols[0], s['left_exists']), (cols[3], s['right_exists'])):
      rl.draw_line_ex(rl.Vector2(x, top), rl.Vector2(x, bottom), 3, _color(OUTER_ON if exists else OUTER_OFF, 200))
    for x, changeable in ((cols[1], s['left_changeable']), (cols[2], s['right_changeable'])):
      rl.draw_line_ex(rl.Vector2(x, top), rl.Vector2(x, bottom), 6, _color(GREEN if changeable else GREY))

    car_w, car_h = col_w * 0.5, 54
    ego_top = bottom - car_h - 6
    ego_cx = cols[1] + col_w / 2

    def y_of(dx: float) -> float:
      return ego_top - min(dx, STRIP_RANGE_M) / STRIP_RANGE_M * (ego_top - top - 34)

    rl.draw_rectangle_rounded(rl.Rectangle(ego_cx - car_w / 2, ego_top, car_w, car_h), 0.3, 6, rl.Color(80, 160, 255, 230))
    if s['lane_width_m'] is not None:
      self._text(f"{s['lane_width_m']:.1f}m", ego_cx, ego_top + car_h / 2 - 13, 26, (0, 0, 0), bold=True)

    for blind, x in ((s['left_blindspot'], cols[1] - 16), (s['right_blindspot'], cols[2] + 6)):
      if blind:
        rl.draw_rectangle_rec(rl.Rectangle(x, ego_top - 30, 10, car_h + 36), _color(RED))

    block_w, block_h = col_w * 0.7, 34
    lead_y = min(y_of(s['lead_dx']), ego_top - 28)  # keeps the relative speed clear of the ego car
    if s['second_lead_dx'] > s['lead_dx'] > 0:
      y = min(y_of(s['second_lead_dx']), lead_y - block_h - 4)  # always stacked behind the lead, never overlapping it
      if y - block_h >= card.y:
        rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(ego_cx - block_w / 2, y - block_h, block_w, block_h), 0.3, 6, 2,
                                           _color(WHITE, 160))
        self._text("2nd", ego_cx, y - block_h + 5, 22, WHITE)
    if s['lead_dx'] > 0:
      rgb, y = lead_color(s['lead_dx'], s['lead_vx_rel']), lead_y
      rl.draw_rectangle_rounded(rl.Rectangle(ego_cx - block_w / 2, y - block_h, block_w, block_h), 0.3, 6, _color(rgb))
      self._text(f"{s['lead_dx']:.1f}m", ego_cx, y - block_h + 4, 26, (0, 0, 0), bold=True)
      if s['lead_vx_rel'] is not None:
        self._text(f"{s['lead_vx_rel']:+.1f}m/s", ego_cx, y + 2, 24, rgb)

    for dx, blocked, x in ((s['left_dx'], s['left_near_blocked'] or s['left_blindspot'], cols[0]),
                           (s['right_dx'], s['right_near_blocked'] or s['right_blindspot'], cols[2])):
      if dx > 0:
        rgb, y, cx = side_color(dx, blocked), y_of(dx), x + col_w / 2
        rl.draw_rectangle_rounded(rl.Rectangle(cx - block_w / 2, y - block_h, block_w, block_h), 0.3, 6, _color(rgb))
        self._text(f"{dx:.1f}m", cx, y - block_h + 4, 26, (0, 0, 0), bold=True)

    label = OVERTAKE_LABELS.get(s['overtake_state'])
    if label:
      pill = rl.Rectangle(card.x + pad, card.y + card.height - pad - self.PILL_H, card.width - 2 * pad, self.PILL_H)
      rgb = GREEN if s['overtake_state'] in (2, 3) else AMBER if s['overtake_state'] == 4 else WHITE
      reason = OVERTAKE_REASON_LABELS.get(s['overtake_reason']) if s['overtake_state'] == 4 else None
      rl.draw_rectangle_rounded(pill, 0.4, 8, rl.Color(20, 20, 20, 200))
      self._text(tr(label), pill.x + pill.width / 2, pill.y + (6 if reason else 28), 38, rgb, bold=True)
      if reason:
        self._fit_text(tr(reason), pill.x + pill.width / 2, pill.y + 50, 36, pill.width - 12, WHITE)
