"""Tesla CH CAN onroad overlay: mici-style 0x239 lane-line colors and a compact 3-lane / 0x5D9 target card.

The pure helpers (lane_line_styles, build_lane_strip_state, lead_color, side_color) read only a SubMaster, so they test
headlessly. Every helper returns None unless the car is a Tesla, carStateSP is fresh and TeslaChCan is on, so the stock
ModelRenderer path stays byte-for-byte unchanged otherwise.
"""
import numpy as np
import pyray as rl

from openpilot.selfdrive.ui.sunnypilot.onroad.lane_change_status import car_state_sp_fresh
from openpilot.selfdrive.ui.sunnypilot.onroad.traffic_control import traffic_card_rect
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import ch_side_open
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
                          12: tr_noop("Lead stopping"), 13: tr_noop("Navigation route")}


def _gate(sm, is_tesla: bool, started_frame: int):
  if not is_tesla or not car_state_sp_fresh(sm, started_frame):
    return None
  gate = sm['carStateSP'].teslaLaneGate
  return gate if gate.chEnabled else None


def _changeable(sm, gate) -> tuple[bool, bool]:
  """A side is changeable only when 0x239 reports its lane, fresh 0x247/0x399 affirmatively permits it without
  line-type or CH gate blocks, and no blind-spot vehicle is there."""
  state_sp, car_state = sm['carStateSP'], sm['carState']
  left = ch_side_open(state_sp, "Left") and not car_state.leftBlindspot
  right = ch_side_open(state_sp, "Right") and not car_state.rightBlindspot
  return bool(left), bool(right)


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


def build_lane_strip_state(sm, is_tesla: bool, started_frame: int) -> dict | None:
  gate = _gate(sm, is_tesla, started_frame)
  if gate is None or not (gate.lanesFresh or gate.carLogMux4Fresh):
    return None
  left, right = _changeable(sm, gate)
  lanes, targets = bool(gate.lanesFresh), bool(gate.carLogMux4Fresh)
  car_state = sm['carState']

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
  """Upper-left card: three lanes, 0x239 changeability dividers, 0x5D9 lead / side targets and the auto-overtake state."""
  PAD, PILL_H = 16, 96

  def render(self, rect: rl.Rectangle) -> None:
    is_tesla = ui_state.CP is not None and ui_state.CP.brand == 'tesla'
    state = build_lane_strip_state(ui_state.sm, is_tesla, ui_state.started_frame)
    if state is not None:
      self._draw(rect, state)

  def card_rect(self, rect: rl.Rectangle) -> rl.Rectangle:
    width = min(380, int(rect.width * 0.19))
    height = min(380, int(rect.height * 0.40))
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

  def _draw(self, rect: rl.Rectangle, s: dict) -> None:
    card = self.card_rect(rect)
    rl.draw_rectangle_rounded(card, 0.12, 8, rl.Color(0, 0, 0, 120))
    pad = self.PAD
    top, bottom = card.y + pad, card.y + card.height - pad - self.PILL_H - 8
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
