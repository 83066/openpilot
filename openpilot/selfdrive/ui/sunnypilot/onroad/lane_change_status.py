"""Show the same OEM blockers that card publishes to the lane-change controller."""
import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate, disabled_check_keys
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text


def _localize_reason(reason: str) -> str:
  prefix, _, detail = reason.partition(": ")
  field, separator, value = prefix.partition("=")
  if not separator:
    return tr(reason)
  return f"{tr(field)}={value}: {tr(detail)}"


CHECK_LABELS = {'TeslaLanePermissionCheck': 'Availability', 'TeslaLaneRequestCheck': 'Slow target vehicle',
                'TeslaLaneSideCheck': 'Side obstacle', 'TeslaLaneFrontCheck': 'Front obstacle', 'TeslaLaneTtcCheck': 'Time to collision',
                'TeslaLaneNearSideCheck': 'Front-side target'}


def _lane_gate(state):
  """Structured teslaLaneGate when present and not overridden by legacy text fields."""
  gate = getattr(state, 'teslaLaneGate', None)
  if gate is None:
    return None
  legacy = (any(getattr(state, f"laneChange{side}{kind}Reasons") for side in ("Left", "Right") for kind in ("Block", "Ignored"))
            or bool(state.laneChangeDisabledChecks))
  active = (gate.laneStatusSeen or gate.laneStatusFresh or gate.autoLaneStatusFresh or gate.disabledChecksMask or gate.navOwned
            or gate.chEnabled or not legacy)
  return gate if active else None


DIRECTIONS = ("none", "left", "right")


def ch_debug_lines(gate):
  """Raw bus 1 CH CAN state while TeslaChCan is on."""
  if not gate.chEnabled:
    return []

  def age(fresh, seen=True):
    return tr("fresh") if fresh else tr("stale") if seen else tr("missing")

  def direction(code):
    return DIRECTIONS[code] if code < len(DIRECTIONS) else str(code)

  def dx(value):
    return f"{value:.1f}m" if gate.carLogMux4Fresh and value > 0 else "--"

  def shown(fresh, text):
    return text if fresh else "--"

  gps_position = shown(gate.gpsPositionValid, f"{gate.gpsLatitude:.6f},{gate.gpsLongitude:.6f} ±{gate.gpsAccuracyM:.1f} m")
  gps_motion = shown(gate.gpsMotionValid, f"{gate.gpsSpeedKph:.1f} km/h {gate.gpsHeadingDeg:.0f}° HDOP {gate.gpsHdop:.1f}")
  return [
    f"CH CAN 0x24A={direction(gate.turnIntent)} ({age(gate.turnIntentFresh)}) armed={'yes' if gate.turnArmed else 'no'} " +
    f"pending={direction(gate.turnPending)} TX={'on' if gate.turnSignalEnabled else 'off'}",
    f"0x247 lane={gate.laneStatus} req={gate.requestStatus} ({age(gate.laneStatusFresh, gate.laneStatusSeen)}) " +
    f"0x399 auto={gate.autoLaneStatus} ({age(gate.autoLaneStatusFresh)}) bad DLC={gate.rejectedFrames}",
    # -- is stale/missing (or NO_TARGET for Dx). alc/rep share laneStatusFresh, so logs without @18/@19 show 0.
    f"0x5D9 L={dx(gate.leftLaneTargetDx)} R={dx(gate.rightLaneTargetDx)} " +
    f"m0={shown(gate.carLogMux0Fresh, f'{gate.carLogAlcState}/{gate.carLogAlcAbortReason}')} " +
    f"0x24A plan={shown(gate.visualDebugFresh, gate.plannerState)} off={shown(gate.visualDebugFresh, gate.offsetSide)} " +
    f"0x247 alc={shown(gate.laneStatusFresh, gate.alcInternalState)} rep={shown(gate.laneStatusFresh, gate.behaviorReport)} " +
    f"0x389 off={shown(gate.status2Fresh, f'{gate.ppOffsetDesiredM:+.2f}m')}",
    f"CH GPS 0x309={gps_position} 0x2F8={gps_motion}",
  ]


def disabled_checks(state):
  gate = _lane_gate(state)
  if gate is not None:
    keys = [key for key in disabled_check_keys(gate.disabledChecksMask) if key in CHECK_LABELS]
  else:
    keys = [key for key in state.laneChangeDisabledChecks if key in CHECK_LABELS]
  return [tr(CHECK_LABELS[key]) for key in keys]


def lane_change_lines(car_state, state, fresh):
  if not fresh:
    return [tr("Both sides blocked: carStateSP data is invalid or stale")]
  gate = _lane_gate(state)
  lines = []
  for side, label, blindspot in (("Left", tr("Left"), car_state.leftBlindspot), ("Right", tr("Right"), car_state.rightBlindspot)):
    if gate is not None:
      reasons, ignored = describe_lane_gate(gate, side, tr_fn=tr)
    else:
      reasons = [_localize_reason(reason) for reason in getattr(state, f"laneChange{side}BlockReasons")]
      ignored = [_localize_reason(reason) for reason in getattr(state, f"laneChange{side}IgnoredReasons")]
    if blindspot:
      reasons.append(f"0x39B {tr('Blind spot occupied')}: DAS_blindSpotRear{side}")
    lines.extend(f"{label}: {tr('Blocked')} - {reason}" for reason in reasons)
    if not reasons:
      lines.append(f"{label}: {tr('Enabled CAN checks passed')}")
    lines.extend(f"{label}: {tr('Skipped')} - {reason}" for reason in ignored)
  return lines


def draw_lane_change_status(rect):
  # Raw CAN debug overlay: with Developer UI on (ui_state.developer_ui is cached from DevUIInfo on param updates)
  # or while card reports CH CAN on (TeslaChCan).
  if ui_state.CP is None or ui_state.CP.brand != 'tesla':
    return
  sm = ui_state.sm
  fresh = sm.all_checks(['carStateSP']) and sm.recv_frame['carStateSP'] >= ui_state.started_frame
  ch_lines = ch_debug_lines(sm['carStateSP'].teslaLaneGate) if fresh else []
  if not ui_state.developer_ui and not ch_lines:
    return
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
  headers = [part for line in (*ch_lines, header) for part in wrap_text(font, line, size, int(width - margin * 2))]
  height = (len(headers) + max(map(len, columns))) * step + margin * 2
  rl.draw_rectangle_rec(rl.Rectangle(x, y, width, height), rl.Color(0, 0, 0, 210))
  for index, line in enumerate(headers):
    rl.draw_text_ex(font, line, rl.Vector2(x + margin, y + margin + index * step), size, 0, rl.WHITE)
  for column, lines in enumerate(columns):
    for index, line in enumerate(lines):
      rl.draw_text_ex(font, line, rl.Vector2(x + margin + column * (column_width + margin),
                                           y + margin + (len(headers) + index) * step),
                      size, 0, rl.Color(255, 210, 100, 255))
