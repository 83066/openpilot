"""Show the same OEM blockers that card publishes to the lane-change controller."""
import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text


def _localize_reason(reason: str) -> str:
  prefix, _, detail = reason.partition(": ")
  field, separator, value = prefix.partition("=")
  if not separator:
    return tr(reason)
  return f"{tr(field)}={value}: {tr(detail)}"


try:  # shortcut: assumes ai/opus-ctrl exposes describe_lane_gate(gate, car_state) -> list[str]; verify after merge
  from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate
except ImportError:
  describe_lane_gate = None

CHECK_LABELS = {'TeslaLanePermissionCheck': 'Availability', 'TeslaLaneRequestCheck': 'Slow target vehicle',
                'TeslaLaneSideCheck': 'Side obstacle', 'TeslaLaneFrontCheck': 'Front obstacle', 'TeslaLaneTtcCheck': 'Time to collision'}


def _lane_gate(state):
  """Structured teslaLaneGate when the schema has it and it carries data, else None (legacy lists)."""
  gate = getattr(state, 'teslaLaneGate', None)
  if gate is None or describe_lane_gate is None:
    return None
  legacy = any(getattr(state, f"laneChange{side}{kind}Reasons") for side in ("Left", "Right") for kind in ("Block", "Ignored"))
  active = (gate.laneStatusSeen or gate.laneStatusFresh or gate.autoLaneStatusFresh or gate.disabledChecksMask or gate.navOwned
            or not legacy)
  return gate if active else None


def disabled_checks(state):
  gate = _lane_gate(state)
  if gate is not None:
    keys = [key for bit, key in enumerate(CHECK_LABELS) if gate.disabledChecksMask & (1 << bit)]
  else:
    keys = [key for key in state.laneChangeDisabledChecks if key in CHECK_LABELS]
  return [tr(CHECK_LABELS[key]) for key in keys]


def lane_change_lines(car_state, state, fresh):
  if not fresh:
    return [tr("Both sides blocked: carStateSP data is invalid or stale")]
  if (gate := _lane_gate(state)) is not None:
    return describe_lane_gate(gate, car_state)
  lines = []
  for side, label, blindspot in (("Left", tr("Left"), car_state.leftBlindspot), ("Right", tr("Right"), car_state.rightBlindspot)):
    reasons = [_localize_reason(reason) for reason in getattr(state, f"laneChange{side}BlockReasons")]
    if blindspot:
      reasons.append(f"0x39B {tr('Blind spot occupied')}: DAS_blindSpotRear{side}")
    lines.extend(f"{label}: {tr('Blocked')} - {reason}" for reason in reasons)
    if not reasons:
      lines.append(f"{label}: {tr('Enabled CAN checks passed')}")
    lines.extend(f"{label}: {tr('Skipped')} - {_localize_reason(reason)}"
                 for reason in getattr(state, f"laneChange{side}IgnoredReasons"))
  return lines


def draw_lane_change_status(rect):
  # Raw CAN debug overlay: only with Developer UI on (ui_state.developer_ui is cached from DevUIInfo on param updates).
  if not ui_state.developer_ui or ui_state.CP is None or ui_state.CP.brand != 'tesla':
    return
  sm = ui_state.sm
  fresh = sm.all_checks(['carStateSP']) and sm.recv_frame['carStateSP'] >= ui_state.started_frame
  font = gui_app.font(FontWeight.MEDIUM)
  size, margin, step = 48, 20, 58
  x, y = rect.x + margin, rect.y + rect.height * 0.30
  width = rect.width - margin * 2
  column_width = (width - margin * 3) / 2
  lines = lane_change_lines(sm['carState'], sm['carStateSP'], fresh)
  columns = [[line for line in lines if line.startswith(side + ': ') or not fresh] for side in (tr("Left"), tr("Right"))]
  columns = [[part for line in column for part in wrap_text(font, line, size, int(column_width))] for column in columns]
  disabled = disabled_checks(sm['carStateSP']) if fresh else []
  header = tr("CAN checks (other lane change conditions also apply)")
  if disabled:
    header += f" - {tr('Disabled')}: " + '/'.join(disabled)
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
