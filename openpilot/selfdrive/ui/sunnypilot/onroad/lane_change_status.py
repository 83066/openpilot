"""Show the same OEM blockers that card publishes to the lane-change controller."""
import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached


def lane_change_lines(car_state, state, fresh):
  if not fresh:
    return ["左右启动受限：carStateSP 数据无效或过期"]
  lines = []
  for side, label, blindspot in (("Left", "左", car_state.leftBlindspot), ("Right", "右", car_state.rightBlindspot)):
    reasons = list(getattr(state, f"laneChange{side}BlockReasons"))
    if blindspot:
      reasons.append(f"0x39B 盲区占用：DAS_blindSpotRear{side}")
    lines.extend(f"{label}：{reason}" for reason in reasons)
    if not reasons:
      lines.append(f"{label}：报文检查通过")
  return lines


def draw_lane_change_status(rect):
  if ui_state.CP.brand != 'tesla':
    return
  sm = ui_state.sm
  fresh = sm.all_checks(['carStateSP']) and sm.recv_frame['carStateSP'] >= ui_state.started_frame
  lines = ["变道启动报文检查"] + lane_change_lines(sm['carState'], sm['carStateSP'], fresh)
  font = gui_app.font(FontWeight.MEDIUM)
  size = max(12, min(30, int(rect.width / 60)))
  margin = max(8, size // 2)
  width = rect.width - margin * 4
  longest = max(measure_text_cached(font, line, size).x for line in lines)
  size = min(size, size * width / max(1, longest))
  height = (size + margin) * len(lines) + margin
  x, y = rect.x + margin * 2, rect.y + rect.height * 0.35
  panel_width = min(width, longest) + margin * 2
  rl.draw_rectangle_rec(rl.Rectangle(x, y, panel_width, height), rl.Color(0, 0, 0, 180))
  for index, line in enumerate(lines):
    rl.draw_text_ex(font, line, rl.Vector2(x + margin, y + margin + index * (size + margin)), size, 0, rl.Color(255, 210, 100, 255))
