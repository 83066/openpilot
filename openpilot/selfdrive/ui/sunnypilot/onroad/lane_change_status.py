"""Show the same OEM blockers that card publishes to the lane-change controller."""
import time

import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import (AUTO_LANE_PERMISSION_REASONS, CHECK_BITS, LANE_STATE_REASONS,
                                                                 OBSTACLE_CHECKS, OBSTACLE_REASONS, REQUEST_CHECKS, REQUEST_REASONS,
                                                                 describe_lane_gate, disabled_check_keys, side_verdict)
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text


def car_state_sp_fresh(sm, started_frame: int, max_age_s: float = 0.5) -> bool:
  """carStateSP valid, alive, from this drive and at most max_age_s old. Not sm.all_checks(['carStateSP']): the UI updates
  its SubMaster at 20 FPS on C3XL, so the 100 Hz service always fails the average-frequency check there."""
  if not (sm.valid['carStateSP'] and sm.alive['carStateSP'] and sm.recv_frame['carStateSP'] >= started_frame):
    return False
  recv_time = getattr(sm, 'recv_time', {}).get('carStateSP', 0)
  return recv_time <= 0 or 0.0 <= time.monotonic() - recv_time <= max_age_s  # recv_time 0: stub without a clock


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


TURN_INTENTS = {0: "No lane change requested", 1: "Left lane change requested", 2: "Right lane change requested"}
AUTO_LANE_REASONS = {  # 0x399 DAS_autoLaneChangeState, opendbc tesla_can.dbc VAL_ 921
  **OBSTACLE_REASONS, **AUTO_LANE_PERMISSION_REASONS,
  0: LANE_STATE_REASONS[0], 1: LANE_STATE_REASONS[3], 2: LANE_STATE_REASONS[6], 3: "Unavailable: follow mode",
  4: "Unavailable: exiting highway", 5: LANE_STATE_REASONS[2],
  8: LANE_STATE_REASONS[10], 9: LANE_STATE_REASONS[27], 10: LANE_STATE_REASONS[28], 17: "Aborted: poor view range",
  18: "Aborted: lane change health bad", 19: LANE_STATE_REASONS[12], 20: "Canceled: other reason",
  28: "Waiting for hands on wheel", 29: LANE_STATE_REASONS[13], 30: "Aborted: mission plan invalid", 31: "No data",
}
AUTO_LANE_CHECKS = OBSTACLE_CHECKS | dict.fromkeys(AUTO_LANE_PERMISSION_REASONS, "TeslaLanePermissionCheck")
REQUEST_LINE_TYPE_REASONS = {11: AUTO_LANE_PERMISSION_REASONS[26], 16: AUTO_LANE_PERMISSION_REASONS[27]}
REQUEST_DISPLAY_REASONS = {**REQUEST_REASONS, **REQUEST_LINE_TYPE_REASONS}
REQUEST_DISPLAY_CHECKS = {**REQUEST_CHECKS, 11: "TeslaLanePermissionCheck", 16: "TeslaLanePermissionCheck"}


def ch_debug_lines(gate):
  if not gate.chEnabled:
    return []

  def status(fresh, raw, labels, checks):
    if not fresh:
      return tr("No data")
    description = tr(labels[raw]) if raw in labels else f"{tr('Unknown state')} ({raw})"
    if raw in checks and gate.disabledChecksMask & CHECK_BITS[checks[raw]]:
      return f"{description} · {tr('Skipped')}"
    return description

  direction = status(gate.turnIntentFresh, gate.turnIntent, TURN_INTENTS, {})
  request_skipped = (gate.requestStatus in REQUEST_REASONS and
                     bool(gate.disabledChecksMask & CHECK_BITS[REQUEST_CHECKS[gate.requestStatus]]))
  # A skipped request never hides 0x247 availability that actively blocks a side.
  lane_blocking = any(code[0] == "availability" for side in ("Left", "Right") for code in side_verdict(gate, side).codes)
  if gate.laneStatusFresh and gate.requestStatus in REQUEST_DISPLAY_REASONS and not (request_skipped and lane_blocking):
    lane = status(True, gate.requestStatus, REQUEST_DISPLAY_REASONS, REQUEST_DISPLAY_CHECKS)
  else:
    lane = status(gate.laneStatusFresh, gate.laneStatus, LANE_STATE_REASONS, {})
  auto_lane = status(gate.autoLaneStatusFresh, gate.autoLaneStatus, AUTO_LANE_REASONS, AUTO_LANE_CHECKS)

  targets = []
  if gate.carLogMux4Fresh and gate.leadTargetDx > 0:
    lead = f"{tr('Lead')} {gate.leadTargetDx:.1f} m"
    targets.append(lead + (f" {gate.leadTargetVxRel:+.1f} m/s" if gate.leadTargetVxRelValid else ""))
  if gate.carLogMux4Fresh:
    for side, dx, confirmed in (("Left", gate.leftLaneTargetDx, gate.nearSideTargetLeft),
                                ("Right", gate.rightLaneTargetDx, gate.nearSideTargetRight)):
      if dx > 0 or confirmed:
        detail = tr(side) if not dx else f"{tr(side)} {dx:.1f} m"
        if confirmed:
          action = "Skipped" if gate.disabledChecksMask & CHECK_BITS["TeslaLaneNearSideCheck"] else "Blocked"
          detail += f" · {tr(action)}"
        targets.append(detail)

  lines = [f"0x24A: {direction}", f"0x247: {lane}", f"0x399: {auto_lane}",
           f"0x5D9: {' / '.join(targets) or tr('No target reported' if gate.carLogMux4Fresh else 'No data')}"]
  if gate.status2Fresh and abs(gate.ppOffsetDesiredM) >= 0.005:  # float32: raw 129 reads back as 0.0099999998
    lines.append(f"0x389: {tr('Path offset')} {gate.ppOffsetDesiredM:+.2f} m")
  if gate.lanesFresh:
    lanes = ' / '.join(f"{tr(side)} {tr('Lane present' if exists else 'No lane')}"
                       for side, exists in (("Left", gate.leftLaneExists), ("Right", gate.rightLaneExists)))
    width = f" · {tr('Lane width')} {gate.virtualLaneWidth:.1f} m" if gate.virtualLaneViewRange > 0 else ""
    lines.append(f"0x239: {lanes}{width}")
  gps = []
  if gate.gpsPositionValid:
    gps.append(f"{gate.gpsLatitude:.6f},{gate.gpsLongitude:.6f} ±{gate.gpsAccuracyM:.1f} m")
  if gate.gpsMotionValid:
    gps.append(f"{gate.gpsSpeedKph:.1f} km/h {gate.gpsHeadingDeg:.0f}° HDOP {gate.gpsHdop:.1f}")
  lines.append(f"CH GPS: {' / '.join(gps) or tr('No data')}")
  return lines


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
  if ui_state.CP is None or ui_state.CP.brand != 'tesla':
    return
  sm = ui_state.sm
  fresh = car_state_sp_fresh(sm, ui_state.started_frame)
  lines = ch_debug_lines(sm['carStateSP'].teslaLaneGate) if fresh else []
  compact = bool(lines)
  if compact:
    car_state = sm['carState']
    blind_sides = [tr(side) for side, on in (("Left", car_state.leftBlindspot), ("Right", car_state.rightBlindspot)) if on]
    if blind_sides:  # first, so truncation drops diagnostics, never the active warning
      lines.insert(0, f"0x39B: {' / '.join(blind_sides)} {tr('Blind spot occupied')}")
  elif ui_state.developer_ui:
    lines = lane_change_lines(sm['carState'], sm['carStateSP'], fresh)
    disabled = disabled_checks(sm['carStateSP']) if fresh else []
    if disabled:
      lines.append(f"{tr('Disabled')}: {' / '.join(disabled)}")
  else:
    return

  font = gui_app.font(FontWeight.MEDIUM)
  size, margin = (72 if compact else 88), 12
  step = size + 6
  width = int(rect.width * 0.40)
  max_lines = max(0, int((rect.height - margin * 4) // step))
  lines = [part for line in lines for part in wrap_text(font, line, size, width - margin * 2)][:max_lines]
  if not lines:
    return
  height = len(lines) * step + margin * 2
  x = rect.x + rect.width - width - margin
  y = min(rect.y + rect.height * 0.30, rect.y + rect.height - height - margin)
  rl.draw_rectangle_rec(rl.Rectangle(x, y, width, height), rl.Color(0, 0, 0, 108))
  for index, line in enumerate(lines):
    rl.draw_text_ex(font, line, rl.Vector2(x + margin, y + margin + index * step), size, 0, rl.WHITE)
