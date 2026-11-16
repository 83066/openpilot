"""Show the same OEM blockers that card publishes to the lane-change controller."""
import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.wrap_text import wrap_text


def lane_change_lines(car_state, state, fresh):
  if not fresh:
    return ["左右启动受限：carStateSP 数据无效或过期"]
  lines = []
  for side, label, blindspot in (("Left", "左", car_state.leftBlindspot), ("Right", "右", car_state.rightBlindspot)):
    reasons = list(getattr(state, f"laneChange{side}BlockReasons"))
    if blindspot:
      reasons.append(f"0x39B 盲区占用：DAS_blindSpotRear{side}")
    lines.extend(f"{label}：阻止 · {reason}" for reason in reasons)
    if not reasons:
      lines.append(f"{label}：已启用报文检查通过")
    lines.extend(f"{label}：已跳过 · {reason}" for reason in getattr(state, f"laneChange{side}IgnoredReasons"))
  return lines


def draw_lane_change_status(rect):
  if ui_state.CP.brand != 'tesla':
    return
  sm = ui_state.sm
  fresh = sm.all_checks(['carStateSP']) and sm.recv_frame['carStateSP'] >= ui_state.started_frame
  font = gui_app.font(FontWeight.MEDIUM)
  size, margin, step = 48, 20, 58
  x, y = rect.x + margin, rect.y + rect.height * 0.30
  width = rect.width - margin * 2
  column_width = (width - margin * 3) / 2
  lines = lane_change_lines(sm['carState'], sm['carStateSP'], fresh)
  columns = [[line for line in lines if line.startswith(side + '：') or not fresh] for side in ('左', '右')]
  columns = [[part for line in column for part in wrap_text(font, line, size, int(column_width))] for column in columns]
  labels = {'TeslaLanePermissionCheck': '可用状态', 'TeslaLaneRequestCheck': '目标车过慢',
            'TeslaLaneSideCheck': '侧方障碍', 'TeslaLaneFrontCheck': '前方障碍', 'TeslaLaneTtcCheck': '碰撞时间'}
  disabled = [labels[key] for key in sm['carStateSP'].laneChangeDisabledChecks if key in labels] if fresh else []
  header = '报文检查（不包含所有变道条件）'
  if disabled:
    header += ' · 已关闭：' + '/'.join(disabled)
  headers = wrap_text(font, header, size, int(width - margin * 2))
  height = (len(headers) + max(map(len, columns))) * step + margin * 2
  rl.draw_rectangle_rec(rl.Rectangle(x, y, width, height), rl.Color(0, 0, 0, 210))
  for index, line in enumerate(headers):
    rl.draw_text_ex(font, line, rl.Vector2(x + margin, y + margin + index * step), size, 0, rl.WHITE)
  for column, lines in enumerate(columns):
    for index, line in enumerate(lines):
      rl.draw_text_ex(font, line, rl.Vector2(x + margin + column * (column_width + margin),
                                           y + margin + (len(headers) + index) * step),
                      size, 0, rl.Color(255, 210, 100, 255))
