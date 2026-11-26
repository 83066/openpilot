"""Tesla CH 0x247 / 0x399 lane-change permission, obstacle and junction-turn veto gate.

The frames come from Panda bus 1, where a CAN gateway forwards the stock Chassis bus; only 8-byte frames are CH frames.

carStateSP carries the raw inputs (teslaLaneGate) plus boolean verdicts at 100 Hz. Reason text is never built there:
describe_lane_gate() derives it on demand from the same reason codes that decide the verdicts.
"""
from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, TURN_LEFT, TURN_RIGHT

CH_FRESH_NS = 750_000_000
LANE_ADDRESS, AUTO_LANE_ADDRESS = 0x247, 0x399
NAV_STATE_FRESH_NS = 500_000_000

CHECK_BITS = {"TeslaLanePermissionCheck": 1, "TeslaLaneRequestCheck": 2, "TeslaLaneSideCheck": 4,
              "TeslaLaneFrontCheck": 8, "TeslaLaneTtcCheck": 16}
CHECK_KEYS = tuple(CHECK_BITS)

LANE_STATE_REASONS = {
  0: "Feature disabled", 1: "Road not suitable", 2: "Vehicle speed out of range", 3: "No lane markings", 4: "Stock Autopilot inactive",
  5: "Fork mode", 6: "Ultrasonic sensors not ready", 7: "Invalid mode", 8: "Only left lane change available", 9: "Only right lane change available",
  10: "Both lane changes available", 11: "Canceled: stock Autopilot inactive", 12: "Canceled: turn signal", 13: "Canceled: timeout",
  14: "Canceled: blind spot occupied", 15: "Canceled: invalid mode", 16: "Canceled: lane marking type", 17: "Canceled: fork available",
  18: "Visual localization lost", 19: "Canceled: ACC or Autosteer activation", 20: "Turn signal confirmation timed out",
  21: "Canceled: invalid behavior", 22: "Canceled: below minimum speed", 23: "Canceled: behavior changed", 24: "Lane change progress error too large",
  25: "Lane change confirmation timed out", 26: "Lane change requested before confirmation", 27: "Changing lanes left", 28: "Changing lanes right",
  29: "Left side blocked", 30: "Right side blocked", 31: "Canceled: gore area", 32: "Canceled: roadworks", 33: "Canceled: toll booth",
  34: "Canceled: sharp bend", 35: "Canceled: weather", 36: "Blind spot restriction", 37: "Canceled: hands off wheel",
  38: "No rear target", 39: "Source and target lanes merge", 40: "Canceled: deferred", 41: "Turn signal latch restriction",
  42: "Autopilot is canceling", 43: "Target lane is unstable", 63: "Unknown state",
}
LANE_STATE_IGNORED_SPEED_AND_LINES = (2, 3)
LANE_STATE_NOT_BLOCKING = (0, 4, *LANE_STATE_IGNORED_SPEED_AND_LINES)  # feature off / AP inactive / speed / lane lines: never block
OBSTACLE_REASONS = {11: "Waiting for left-side obstacle to clear", 12: "Waiting for right-side obstacle to clear",
                    13: "Waiting for left-front obstacle to clear", 14: "Waiting for right-front obstacle to clear",
                    22: "Left-side time-to-collision restriction", 24: "Right-side time-to-collision restriction"}

# side: (0x247 available/in-progress states, 0x247 slow-target request status, 0x399 obstacle states, 0x247 junction-turn obstruction states)
SIDES = {"Left": ((8, 10, 27), 20, (11, 13, 22), (14, 29, 36)), "Right": ((9, 10, 28), 21, (12, 14, 24), (14, 30, 36))}
FIXED_REASONS = {"stale": "0x247 data is stale", "missing": "0x247 no valid data received",
                 "nav": "Navigation lane change: 0x247 has not confirmed availability"}


def nav_state_fresh(sm, now_ns: int) -> bool:
  """navStateSP logMonoTime is CLOCK_BOOTTIME (C++ bigmodeld) and runs ahead of now_ns (CLOCK_MONOTONIC) after a suspend.
  SubMaster.recv_time shares now_ns's clock (replay feeds it log time); stubs without it fall back to logMonoTime."""
  if not sm.valid["navStateSP"]:
    return False
  recv_time = getattr(sm, "recv_time", {}).get("navStateSP", 0)
  stamp = int(recv_time * 1e9) if recv_time > 0 else sm.logMonoTime["navStateSP"]
  return 0 <= now_ns - stamp <= NAV_STATE_FRESH_NS


def disabled_check_keys(mask: int) -> list[str]:
  return [key for key, bit in CHECK_BITS.items() if mask & bit]


def _obstacle_check(status: int) -> str:
  return "TeslaLaneSideCheck" if status in (11, 12) else "TeslaLaneFrontCheck" if status in (13, 14) else "TeslaLaneTtcCheck"


def _side_codes(gate, side: str) -> tuple[list, list]:
  """(blocking, ignored) reason codes in display order. Codes are tuples, so 100 Hz callers build no text."""
  available, request, obstacles, _ = SIDES[side]
  mask = gate.disabledChecksMask
  blocks, ignored = [], []
  if gate.laneStatusFresh and gate.requestStatus == request:
    (ignored if mask & CHECK_BITS["TeslaLaneRequestCheck"] else blocks).append(("request", request))
  if gate.autoLaneStatusFresh and gate.autoLaneStatus in obstacles:
    (ignored if mask & CHECK_BITS[_obstacle_check(gate.autoLaneStatus)] else blocks).append(("auto", gate.autoLaneStatus))
  # Only an explicit, fresh 0x247 status blocks; missing/expired data and states 0/2/3/4 stay visible as skipped.
  if not gate.laneStatusFresh:
    ignored.insert(0, ("stale",) if gate.laneStatusSeen else ("missing",))
  elif gate.laneStatus not in available:
    explicit = gate.laneStatus not in LANE_STATE_NOT_BLOCKING
    (blocks if explicit and not mask & CHECK_BITS["TeslaLanePermissionCheck"] else ignored).insert(0, ("availability", gate.laneStatus))
  return blocks, ignored


def _reason_text(code, side: str, tr) -> str:
  kind = code[0]
  if kind == "request":
    return f"{tr('0x247 request status')}={code[1]}: {tr(f'{side} target vehicle too slow')}"
  if kind == "auto":
    return f"{tr('0x399 lane change status')}={code[1]}: {tr(OBSTACLE_REASONS[code[1]])}"
  if kind == "availability":
    return f"{tr('0x247 availability')}={code[1]}: {tr(LANE_STATE_REASONS.get(code[1], 'Undefined state'))}"
  return tr(FIXED_REASONS[kind])


def describe_lane_gate(gate, side: str, *, tr_fn=None) -> tuple[list[str], list[str]]:
  """(block_reasons, ignored_reasons) for 'Left'/'Right' from a carStateSP.teslaLaneGate reader."""
  tr = tr_fn or (lambda text: text)
  blocks, ignored = _side_codes(gate, side)
  return [_reason_text(code, side, tr) for code in blocks], [_reason_text(code, side, tr) for code in ignored]


class TeslaChLaneGate:
  def __init__(self, sm):
    self.sm = sm
    self.checks = dict.fromkeys(CHECK_KEYS, True)
    self.lane_status = 0
    self.lane_status_ns = 0
    self.request_status = 0
    self.auto_lane_status = 0
    self.auto_lane_status_ns = 0
    self.enabled = False  # TeslaChCan: consume bus 1 CH frames
    self.rejected_frames = 0  # bus 1 CH IDs with a length other than 8

  def service_params(self, params) -> None:
    for key in CHECK_KEYS:
      self.checks[key] = params.get(key, return_default=True)

  def reset(self) -> None:
    self.lane_status_ns = self.auto_lane_status_ns = 0

  def observe_status(self, address: int, data: bytes, now_ns: int) -> None:
    """Cache an 8-byte bus 1 0x247 / 0x399 frame; each keeps its own timestamp, so other frames never renew it."""
    value = int.from_bytes(data, "little")
    if address == LANE_ADDRESS and now_ns >= self.lane_status_ns:
      self.lane_status = (value >> 50) & 0x3F
      self.request_status = (value >> 40) & 0x1F
      self.lane_status_ns = now_ns
    elif address == AUTO_LANE_ADDRESS and now_ns >= self.auto_lane_status_ns:
      self.auto_lane_status = (value >> 46) & 0x1F
      self.auto_lane_status_ns = now_ns

  def _lane_fresh(self, now_ns: int) -> bool:
    return 0 < self.lane_status_ns <= now_ns and now_ns - self.lane_status_ns <= CH_FRESH_NS

  def ch_available(self, direction: int, now_ns: int) -> bool:
    """Permissive CH gate (-1 left, 1 right): missing/stale/0/2/3/4 allow; only an explicit fresh block stops it."""
    side = "Left" if direction == LEFT else "Right"
    gate = SimpleNamespace(
      laneStatusFresh=self._lane_fresh(now_ns),
      laneStatusSeen=self.lane_status_ns != 0,
      laneStatus=self.lane_status,
      requestStatus=self.request_status,
      autoLaneStatusFresh=0 < self.auto_lane_status_ns <= now_ns and now_ns - self.auto_lane_status_ns <= CH_FRESH_NS,
      autoLaneStatus=self.auto_lane_status,
      disabledChecksMask=sum(bit for key, bit in CHECK_BITS.items() if not self.checks[key]),
      navOwned=False,
    )
    blocks, _ = _side_codes(gate, side)
    return not blocks

  def _turn_blocked(self, side: str, gate, now_ns: int, nav_turn_signal: bool) -> bool:
    # Junction turns use physical obstruction states, not lane-change speed/line/AP requirements.
    _, _, obstacles, turn_states = SIDES[side]
    mask = gate.disabledChecksMask
    blocked = ((gate.laneStatusFresh and self.lane_status in turn_states and not mask & CHECK_BITS["TeslaLanePermissionCheck"]) or
               (gate.autoLaneStatusFresh and self.auto_lane_status in obstacles and
                not mask & CHECK_BITS[_obstacle_check(self.auto_lane_status)]))
    if nav_turn_signal:
      nav = self.sm["navStateSP"]
      blocked |= not (nav_state_fresh(self.sm, now_ns) and
                      nav.phoneLocationOk and nav.routeOk and not nav.rerouting and nav.hasNavState and
                      nav.navState.maneuverType in (TURN_LEFT if side == "Left" else TURN_RIGHT))
    return blocked

  def publish(self, state_sp, now_ns: int, nav_owned: bool = False, nav_turn_signal_pulse: bool = False) -> None:
    gate = state_sp.teslaLaneGate
    gate.laneStatusFresh = self._lane_fresh(now_ns)
    gate.laneStatusSeen = self.lane_status_ns != 0
    gate.laneStatus = self.lane_status
    gate.requestStatus = self.request_status
    gate.autoLaneStatusFresh = 0 < self.auto_lane_status_ns <= now_ns and now_ns - self.auto_lane_status_ns <= CH_FRESH_NS
    gate.autoLaneStatus = self.auto_lane_status
    gate.disabledChecksMask = sum(bit for key, bit in CHECK_BITS.items() if not self.checks[key])
    gate.navOwned = nav_owned
    gate.chEnabled = self.enabled
    gate.rejectedFrames = self.rejected_frames & 0xFFFFFFFF
    left, _ = _side_codes(gate, "Left")
    right, _ = _side_codes(gate, "Right")
    state_sp.laneChangeLeftAllowed = not left
    state_sp.laneChangeRightAllowed = not right
    state_sp.laneChangeLeftObstacle = any(
      code[0] in ("request", "auto") or (code[0] == "availability" and code[1] in SIDES["Left"][3]) for code in left)
    state_sp.laneChangeRightObstacle = any(
      code[0] in ("request", "auto") or (code[0] == "availability" and code[1] in SIDES["Right"][3]) for code in right)
    nav_turn_signal = nav_owned and nav_turn_signal_pulse
    state_sp.laneTurnLeftBlocked = self._turn_blocked("Left", gate, now_ns, nav_turn_signal)
    state_sp.laneTurnRightBlocked = self._turn_blocked("Right", gate, now_ns, nav_turn_signal)
