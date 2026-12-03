"""Tesla CH 0x247 / 0x399 lane-change permission, obstacle and junction-turn veto gate.

The frames come from the stock Chassis bus through an ESP32, wired onto Panda bus 1 under CH_BUS1_REMAP IDs or over BLE
(ch_can_bled); only 8-byte frames are CH frames.
0x5D9 mux 4 can optionally veto a lane-change start. The other diagnostic fields are read-only.
Rear blind spots come only from native Panda bus 2 0x39B DAS_status (card_adapter decodes it); 0x399's blind-spot bits
are never read, 0x399 only supplies DAS_autoLaneChangeState.

carStateSP carries the raw inputs (teslaLaneGate) plus boolean verdicts at 100 Hz. Reason text is never built there:
describe_lane_gate() derives it on demand from the same reason codes that decide the verdicts.
"""
from types import SimpleNamespace

from opendbc.car.tesla.teslacan import tesla_checksum
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, TURN_LEFT, TURN_RIGHT

CH_FRESH_NS = 750_000_000
AUTO_LANE_FRESH_NS = 1_000_000_000  # 0x399 over BLE: R20 had a 978 ms gap between forward, checksum-valid frames
SELFDRIVED_SP_FRESH_NS = 500_000_000  # selfdrived: max carState to carStateSP age for lane-change alerts
CAR_LOG_FRESH_NS = 2_500_000_000  # 0x5D9 cycles 5 muxes at ~5 Hz, so each mux repeats at only ~1 Hz
LANE_ADDRESS, AUTO_LANE_ADDRESS = 0x247, 0x399
VISUAL_DEBUG_ADDRESS, CAR_LOG_ADDRESS, STATUS2_ADDRESS = 0x24A, 0x5D9, 0x389
GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, LANES_ADDRESS = 0x309, 0x2F8, 0x239
# Every Chassis bus frame card reads; ch_can_bled relays only these.
CH_ADDRESSES = (VISUAL_DEBUG_ADDRESS, 0x238, LANE_ADDRESS, AUTO_LANE_ADDRESS, CAR_LOG_ADDRESS, STATUS2_ADDRESS,
                GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, LANES_ADDRESS)
# Wired link: the ESP32 forwards the same CH frames onto the Vehicle bus (Panda bus 1) under these free IDs, raw 8-byte
# payload untouched. card restores the original ID before decoding and checksum checks.
CH_BUS1_REMAP: dict[int, int] = {0x600: 0x238, 0x601: LANES_ADDRESS, 0x602: LANE_ADDRESS, 0x603: VISUAL_DEBUG_ADDRESS,
                                 0x604: GPS_MOTION_ADDRESS, 0x605: GPS_POSITION_ADDRESS, 0x606: STATUS2_ADDRESS,
                                 0x607: AUTO_LANE_ADDRESS, 0x608: CAR_LOG_ADDRESS}
# Other 0x5D9 muxes are valid frames that are not decoded.
DIAGNOSTIC_KEYS = (LANE_ADDRESS, VISUAL_DEBUG_ADDRESS, STATUS2_ADDRESS, (CAR_LOG_ADDRESS, 0), (CAR_LOG_ADDRESS, 4),
                   GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, LANES_ADDRESS, 0x238)
NAV_STATE_FRESH_NS = 500_000_000
GPS_FRESH_NS = 1_500_000_000
ROAD_CONTEXT_FRESH_NS = 1_500_000_000  # 0x238 UI_driverAssistMapData repeats at 2 Hz; survive 2 missed frames
NEAR_SIDE_TARGET_NS = 1_500_000_000
NEAR_SIDE_MIN_M, NEAR_SIDE_MAX_M = 1, 8
BLINDSPOT_CLEAR, BLINDSPOT_SNA = 0, 3  # 0x39B DAS_blindSpotRear{Left,Right}: 1/2 = warning levels
DAS_STATUS_ADDRESS, DAS_STATUS_BUS = 0x39B, 2  # native Panda bus 2 (autopilot party); never relayed over BLE
DAS_STATUS_FRESH_NS = 1_000_000_000

CHECK_BITS = {"TeslaLanePermissionCheck": 1, "TeslaLaneRequestCheck": 2, "TeslaLaneSideCheck": 4,
              "TeslaLaneFrontCheck": 8, "TeslaLaneTtcCheck": 16, "TeslaLaneNearSideCheck": 32}
CHECK_KEYS = tuple(CHECK_BITS)

LANE_STATE_REASONS = {
  0: "Feature disabled", 1: "Road not suitable", 2: "Vehicle speed out of range", 3: "No available lane for change", 4: "Stock Autopilot inactive",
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
AUTO_LANE_PERMISSION_REASONS = {1: LANE_STATE_REASONS[3],
                                6: LANE_STATE_REASONS[8], 7: LANE_STATE_REASONS[9],
                                21: "Solid lane line restricts lane change",
                                26: "Left lane marking type blocks lane change", 27: "Right lane marking type blocks lane change"}
AUTO_LANE_PERMISSION_BLOCKS = {"Left": (1, 7, 21, 26), "Right": (1, 6, 21, 27)}
OBSTACLE_REASONS = {11: "Waiting for left-side obstacle to clear", 12: "Waiting for right-side obstacle to clear",
                    13: "Waiting for left-front obstacle to clear", 14: "Waiting for right-front obstacle to clear",
                    15: "Aborted: left-side obstacle present", 16: "Aborted: right-side obstacle present",
                    22: "Left-side time-to-collision restriction", 24: "Right-side time-to-collision restriction",
                    23: "Left-side TTC and ultrasonic restriction", 25: "Right-side TTC and ultrasonic restriction"}
OBSTACLE_CHECKS = {11: "TeslaLaneSideCheck", 12: "TeslaLaneSideCheck", 15: "TeslaLaneSideCheck", 16: "TeslaLaneSideCheck",
                   13: "TeslaLaneFrontCheck", 14: "TeslaLaneFrontCheck",
                   22: "TeslaLaneTtcCheck", 23: "TeslaLaneTtcCheck", 24: "TeslaLaneTtcCheck", 25: "TeslaLaneTtcCheck"}
# 0x247 DAS_rqstedBehaviorStatus. 9/14 (blind-spot camera invalid) are absent; 11/16 (lane marking type) are gated under
# TeslaLanePermissionCheck via REQUEST_LINE_TYPE_BLOCKS so solid lines block starts without triggering obstacle aborts.
REQUEST_REASONS = {20: "Left target vehicle too slow", 21: "Right target vehicle too slow",
                   7: "Left ultrasound blocked", 8: "Left blind-spot camera blocked", 10: "Left ultrasound and camera blocked",
                   12: "Right ultrasound blocked", 13: "Right blind-spot camera blocked", 15: "Right ultrasound and camera blocked"}
REQUEST_CHECKS = {code: "TeslaLaneRequestCheck" if code in (20, 21) else "TeslaLaneSideCheck" for code in REQUEST_REASONS}

# side: (0x247 available/in-progress states, 0x247 request statuses, 0x399 obstacle states, 0x247 physical obstruction states).
# Physical obstructions (14/29/30/36) also set laneChange*Obstacle and block junction turns. Directional availability (8/9),
# NO_LANES (3, steady-state when both sides are solid) and lane-marking type (16) block lane-change permission only, matching 0x399 1/6/7/21/26/27.
SIDES = {"Left": ((8, 10, 27), (20, 7, 8, 10), (11, 13, 15, 22, 23), (14, 29, 36)),
         "Right": ((9, 10, 28), (21, 12, 13, 15), (12, 14, 16, 24, 25), (14, 30, 36))}
LANE_PERMISSION_BLOCKS = {"Left": (3, 9, 14, 16, 29, 36), "Right": (3, 8, 14, 16, 30, 36)}
AUTO_LANE_ALLOWED = {"Left": (6, 8, 9), "Right": (7, 8, 10)}
REQUEST_LINE_TYPE_BLOCKS = {"Left": 11, "Right": 16}
# Alert categories: solid-line vs no-lane codes, per source (0x247 laneStatus "availability", 0x399 autoLaneStatus "auto").
SOLID_LINE_AVAILABILITY, SOLID_LINE_AUTO = (16,), (21, 26, 27)
NO_LANE_AVAILABILITY, NO_LANE_AUTO = (3, 8, 9), (1, 6, 7)
OVERTAKE_AUTO_SOLID = {"Left": (21, 26), "Right": (21, 27)}
FIXED_REASONS = {"stale": "0x247 data is stale", "missing": "0x247 no valid data received",
                 "nav": "Navigation lane change: 0x247 has not confirmed availability",
                 "blindspot": "0x39B rear blind spot warning",
                 "no_lane_exists": "0x239 reports no lane on this side"}
# 0x239 geometry that may stand in for 0x247 NO_LANES (3) / 0x399 NO_LANES (1) on ordinary urban roads.
GEOMETRY_LINE_USABLE = (1, 2)  # DAS_{left,right}LineUsage AVAILABLE / FUSED
GEOMETRY_MIN_VIEW_M = 15
GEOMETRY_FORK_SELECTED = 2
MANUAL_TURN_APPROACH_M = 30  # a fresh nav turn this close lets a junction turn through CH lane-change blocks


def sm_fresh(sm, service: str, sm_now_ns: int, window: int, prefer_log_time: bool = False) -> bool:
  """Valid and received within window of sm_now_ns.
  Live (prefer_log_time False): sm_now_ns is CLOCK_MONOTONIC, the SubMaster clock, never the can clock. logMonoTime is
  CLOCK_BOOTTIME for C++ publishers and runs ahead after a suspend, so SubMaster.recv_time is used; stubs without it fall
  back to logMonoTime. Replay (prefer_log_time True): sm_now_ns is recorded log time and recv_time is host time, so
  logMonoTime is used."""
  if not sm.valid[service]:
    return False
  recv_time = 0 if prefer_log_time else getattr(sm, "recv_time", {}).get(service, 0)
  stamp = int(recv_time * 1e9) if recv_time > 0 else sm.logMonoTime[service]
  return 0 <= sm_now_ns - stamp <= window


def nav_state_fresh(sm, sm_now_ns: int, prefer_log_time: bool = False) -> bool:
  return sm_fresh(sm, "navStateSP", sm_now_ns, NAV_STATE_FRESH_NS, prefer_log_time)


def disabled_check_keys(mask: int) -> list[str]:
  return [key for key, bit in CHECK_BITS.items() if mask & bit]


def _fresh(stamp: int, now_ns: int, window: int = CH_FRESH_NS) -> bool:
  return 0 < stamp <= now_ns and now_ns - stamp <= window


def ch_geometry_usable(gate, side: str) -> bool:
  """Fresh 0x239 reports a usable, unforked lane on 'Left'/'Right' with enough view range."""
  left = side == "Left"
  return bool(gate is not None and gate.chEnabled and gate.lanesFresh and
              (gate.leftLaneExists if left else gate.rightLaneExists) and
              (gate.leftLineUsage if left else gate.rightLineUsage) in GEOMETRY_LINE_USABLE and
              gate.virtualLaneViewRange >= GEOMETRY_MIN_VIEW_M and
              (gate.leftFork if left else gate.rightFork) != GEOMETRY_FORK_SELECTED)


def _permission_relaxed(gate, side: str, code, lane_newer: bool | None = None) -> bool:
  """Fresh 10 Hz 0x247 explicit permission overrides a slower, older 2 Hz 0x399 non-solid-line code (1/6/7).
  Double-solid NO_LANES (0x247 3 / 0x399 1 when 0x247 does not explicitly permit), solid-line and obstacle codes never relax."""
  kind, value = code[0], code[-1]
  if lane_newer is None:
    lane_newer = getattr(gate, "laneNewerThanAuto", True)
  return bool(kind == "auto_permission" and value in NO_LANE_AUTO and lane_newer and
              gate.laneStatusFresh and gate.laneStatus in SIDES[side][0])


def _side_codes(gate, side: str, blindspot_warn: bool | None = None, lane_newer: bool | None = None) -> tuple[list, list]:
  """(blocking, ignored) reason codes in display order. Codes are tuples, so 100 Hz callers build no text.
  blindspot_warn: raw fresh native 0x39B rear blind-spot warning; None reads gate.blindSpotWarn{side} (absent on capnp)."""
  available, requests, obstacles, explicit_blocks = SIDES[side]
  mask = gate.disabledChecksMask
  check_permission = not (mask & CHECK_BITS["TeslaLanePermissionCheck"])
  blocks, ignored = [], []
  if gate.laneStatusFresh and gate.requestStatus in requests:
    (ignored if mask & CHECK_BITS[REQUEST_CHECKS[gate.requestStatus]] else blocks).append(("request", gate.requestStatus))
  if gate.laneStatusFresh and gate.requestStatus == REQUEST_LINE_TYPE_BLOCKS[side]:
    (blocks if check_permission else ignored).append(("request_line_type", gate.requestStatus))
  if gate.autoLaneStatusFresh and gate.autoLaneStatus in obstacles:
    (ignored if mask & CHECK_BITS[OBSTACLE_CHECKS[gate.autoLaneStatus]] else blocks).append(("auto", gate.autoLaneStatus))
  if gate.autoLaneStatusFresh and gate.autoLaneStatus in AUTO_LANE_PERMISSION_BLOCKS[side]:
    (blocks if check_permission else ignored).append(("auto_permission", gate.autoLaneStatus))
  near_target = gate.nearSideTargetLeft if side == "Left" else gate.nearSideTargetRight
  if near_target:
    (ignored if mask & CHECK_BITS["TeslaLaneNearSideCheck"] else blocks).append(("near_side",))
  if blindspot_warn is None:
    blindspot_warn = getattr(gate, f"blindSpotWarn{side}", False)
  if blindspot_warn:
    blocks.append(("blindspot",))  # physical hard block: no check switch relaxes it
  # Fresh 0x239 with enough view range explicitly reports no lane on that side; missing/stale/short-range 0x239 never blocks.
  if (getattr(gate, "chEnabled", False) and getattr(gate, "lanesFresh", False) and
      gate.virtualLaneViewRange >= GEOMETRY_MIN_VIEW_M and not (gate.leftLaneExists if side == "Left" else gate.rightLaneExists)):
    (blocks if check_permission else ignored).append(("no_lane_exists",))
  # Missing/expired 0x247 data and non-explicit unavailable states stay visible as skipped.
  if not gate.laneStatusFresh:
    ignored.insert(0, ("stale",) if gate.laneStatusSeen else ("missing",))
  elif gate.laneStatus not in available:
    explicit = gate.laneStatus in LANE_PERMISSION_BLOCKS[side]
    (blocks if explicit and check_permission else ignored).insert(0, ("availability", gate.laneStatus))
  relaxed = [code for code in blocks if _permission_relaxed(gate, side, code, lane_newer)]
  return [code for code in blocks if code not in relaxed], relaxed + ignored


def _physical_obstacle(code, side: str) -> bool:
  """A blocking code that sets laneChange*Obstacle (mid-lane-change recheck). Slow targets 20/21 only gate the start."""
  return (code[0] in ("auto", "blindspot", "near_side") or
          (code[0] == "request" and REQUEST_CHECKS[code[1]] == "TeslaLaneSideCheck") or
          (code[0] == "availability" and code[1] in SIDES[side][3]))


def valid_tesla_checksum(address: int, data: bytes, checksum_byte: int = 7) -> bool:
  """Standard Tesla additive checksum: address bytes plus every other data byte, mod 256."""
  return len(data) > checksum_byte and tesla_checksum(address, SimpleNamespace(start_bit=checksum_byte * 8), data) == data[checksum_byte]


def _reason_text(code, side: str, tr) -> str:
  kind = code[0]
  if kind == "request":
    return f"{tr('0x247 request status')}={code[1]}: {tr(REQUEST_REASONS[code[1]])}"
  if kind == "request_line_type":
    label = AUTO_LANE_PERMISSION_REASONS[26 if code[1] == 11 else 27]
    return f"{tr('0x247 request status')}={code[1]}: {tr(label)}"
  if kind == "auto":
    return f"{tr('0x399 lane change status')}={code[1]}: {tr(OBSTACLE_REASONS[code[1]])}"
  if kind == "auto_permission":
    return f"{tr('0x399 lane change status')}={code[1]}: {tr(AUTO_LANE_PERMISSION_REASONS[code[1]])}"
  if kind == "availability":
    return f"{tr('0x247 availability')}={code[1]}: {tr(LANE_STATE_REASONS.get(code[1], 'Undefined state'))}"
  if kind == "near_side":
    return f"0x5D9 {tr('Front-side target nearby')}"
  return tr(FIXED_REASONS[kind])


def lane_change_block_category(gate, side: str) -> str | None:
  """Classify the highest-priority active CH blocker on 'Left'/'Right' for onroad alerts."""
  if gate is None:
    return None
  blocks, _ = _side_codes(gate, side)
  if not blocks:
    return None
  matchers = (
    ("obstacle", lambda c: (c[0] in ("auto", "near_side", "blindspot") or (c[0] == "request" and c[1] not in (20, 21)) or
                            (c[0] == "availability" and c[1] in SIDES[side][3]))),
    ("solid_line", lambda c: (c[0] == "request_line_type" or (c[0] == "availability" and c[1] in SOLID_LINE_AVAILABILITY) or
                              (c[0] == "auto_permission" and c[1] in SOLID_LINE_AUTO))),
    ("no_lane", lambda c: (c[0] == "no_lane_exists" or (c[0] == "availability" and c[1] in NO_LANE_AVAILABILITY) or
                           (c[0] == "auto_permission" and c[1] in NO_LANE_AUTO))),
    ("slow_target", lambda c: c[0] == "request" and c[1] in (20, 21)),
  )
  return next((category for category, match in matchers if any(match(code) for code in blocks)), "permission")


def overtake_side_blocks(gate, side: str, *, blindspot: bool = False) -> tuple[str, ...]:
  """Hard overtake vetoes for 'Left'/'Right', independent of TeslaLanePermissionCheck and stalk readiness.
  Blind-spot freshness is native 0x39B's (gate.blindSpotFresh), never 0x399's."""
  blocks = []
  lane_fresh, auto_fresh = gate.laneStatusFresh, gate.autoLaneStatusFresh
  if ((lane_fresh and gate.laneStatus == 3 and not _permission_relaxed(gate, side, ("availability", 3))) or
      (auto_fresh and gate.autoLaneStatus == 1 and not _permission_relaxed(gate, side, ("auto_permission", 1)))):
    blocks.append("no_lanes")
  if (lane_fresh and (gate.laneStatus in SOLID_LINE_AVAILABILITY or gate.requestStatus == REQUEST_LINE_TYPE_BLOCKS[side]) or
      auto_fresh and gate.autoLaneStatus in OVERTAKE_AUTO_SOLID[side]):
    blocks.append("solid_line")
  blindspot_fresh = getattr(gate, "blindSpotFresh", False)
  if not blindspot_fresh:
    blocks.append("blindspot_stale")
  if blindspot or getattr(gate, f"blindSpotWarn{side}", False):
    blocks.append("blindspot_occupied")
  elif blindspot_fresh and not getattr(gate, f"blindSpotClear{side}"):
    blocks.append("blindspot_unconfirmed")
  return tuple(blocks)


def describe_lane_gate(gate, side: str, *, tr_fn=None) -> tuple[list[str], list[str]]:
  """(block_reasons, ignored_reasons) for 'Left'/'Right' from a carStateSP.teslaLaneGate reader."""
  tr = tr_fn or (lambda text: text)
  blocks, ignored = _side_codes(gate, side)
  return [_reason_text(code, side, tr) for code in blocks], [_reason_text(code, side, tr) for code in ignored]


def ch_side_confirmed(gate, side: str) -> bool:
  """Affirmative CH permission for 'Left'/'Right': CH enabled, fresh 0x239 lane exists, at least one fresh 0x247/0x399,
  neither source reports a directional or lane-marking-type restriction (see _permission_relaxed), and either one
  explicitly permits that side or usable 0x239 geometry stands in with no fresh obstacle."""
  if gate is None or not (gate.chEnabled and gate.lanesFresh):
    return False
  if not (gate.leftLaneExists if side == "Left" else gate.rightLaneExists):
    return False
  lane_fresh, auto_fresh = gate.laneStatusFresh, gate.autoLaneStatusFresh
  if not (lane_fresh or auto_fresh):
    return False  # both permission sources stale: solid lines are unknown
  if lane_fresh and gate.requestStatus == REQUEST_LINE_TYPE_BLOCKS[side]:
    return False
  codes = ([("availability", gate.laneStatus)] if lane_fresh and gate.laneStatus in LANE_PERMISSION_BLOCKS[side] else []) + \
          ([("auto_permission", gate.autoLaneStatus)] if auto_fresh and gate.autoLaneStatus in AUTO_LANE_PERMISSION_BLOCKS[side] else [])
  if not all(_permission_relaxed(gate, side, code) for code in codes):
    return False
  if (lane_fresh and gate.laneStatus in SIDES[side][0]) or (auto_fresh and gate.autoLaneStatus in AUTO_LANE_ALLOWED[side]):
    return True
  _, requests, obstacles, _ = SIDES[side]
  obstacle = ((lane_fresh and gate.requestStatus in requests) or (auto_fresh and gate.autoLaneStatus in obstacles) or
              getattr(gate, f"blindSpotWarn{side}", False))
  return ch_geometry_usable(gate, side) and not obstacle


def ch_side_open(cs_sp, side: str) -> bool:
  """carStateSP confirms CH permission for 'Left'/'Right' and its published verdict allows the lane change."""
  return (cs_sp is not None and ch_side_confirmed(getattr(cs_sp, 'teslaLaneGate', None), side) and
          bool(cs_sp.laneChangeLeftAllowed if side == "Left" else cs_sp.laneChangeRightAllowed))


def blindspot_clear(raw: int | None, cs_level: int | None) -> bool:
  """Affirmative clear: a fresh raw native 0x39B reading of 0 and no warning from CarState's level. CarState's level cannot
  confirm a clear, since opendbc folds raw 3 (SNA) into 0, so it only vetoes."""
  return raw == BLINDSPOT_CLEAR and cs_level not in (1, 2)


class TeslaChLaneGate:
  def __init__(self, sm, prefer_log_time: bool = False):
    self.sm = sm
    self.prefer_log_time = prefer_log_time  # replay: navStateSP freshness on logMonoTime, see sm_fresh
    self.checks = dict.fromkeys(CHECK_KEYS, True)
    self.lane_status = 0
    self.lane_status_ns = 0
    self.request_status = 0
    self.auto_lane_status = 0
    self.auto_lane_status_ns = 0
    self.auto_lane_counter: int | None = None  # 0x399 data[6] >> 4 rolling counter of the last accepted frame
    self.blindspot_raw = (BLINDSPOT_SNA, BLINDSPOT_SNA)  # last native bus 2 0x39B DAS_blindSpotRear{Left,Right}
    self.blindspot_ns = 0
    self.gps_position_seq = 0  # accepted 0x309 frames; never reset, so a consumer always sees a new frame as a change
    self.diagnostics = {}  # address or (0x5D9, mux) -> (value, logMonoTime)
    self.near_side_target_ns = {}
    self._near_side_in_range_ns: dict[str, int] = {}
    self.near_side_distance_raw = 3 * 16
    self.enabled = False  # TeslaChCan: consume bus 1 CH frames
    self.rejected_frames = 0  # bus 1 CH frames with a length other than 8, or a 0x399 with a bad checksum / non-forward counter

  @staticmethod
  def read_params(params) -> tuple[dict, int]:
    """(checks, near-side distance raw): a snapshot the params thread can hand to the card thread."""
    distance = params.get("TeslaLaneNearSideDistance", return_default=True)
    return ({key: params.get(key, return_default=True) for key in CHECK_KEYS},
            min(max(distance, NEAR_SIDE_MIN_M), NEAR_SIDE_MAX_M) * 16)

  def service_params(self, params) -> None:
    self.apply_config(*self.read_params(params))

  def apply_config(self, checks: dict, raw: int) -> None:
    self.checks.update(checks)
    if raw != self.near_side_distance_raw:
      self.near_side_target_ns.clear()
      self._near_side_in_range_ns.clear()
      self.near_side_distance_raw = raw

  def reset(self) -> None:
    self.lane_status_ns = self.auto_lane_status_ns = 0
    self.auto_lane_counter = None
    self.diagnostics.clear()
    self.near_side_target_ns.clear()
    self._near_side_in_range_ns.clear()

  def observe_status(self, address: int, data: bytes, now_ns: int) -> None:
    """Cache an 8-byte bus 1 CH frame; each ID (and 0x5D9 mux) keeps its own timestamp, so other frames never renew it."""
    value = int.from_bytes(data, "little")
    if address == 0x238 and not valid_tesla_checksum(address, data):
      self.diagnostics.pop(address, None)
      return
    if address == LANE_ADDRESS and now_ns >= self.lane_status_ns:
      self.lane_status = (value >> 50) & 0x3F
      self.request_status = (value >> 40) & 0x1F
      self.lane_status_ns = now_ns
    elif address == AUTO_LANE_ADDRESS:
      # A corrupt, repeated or delayed 0x399 must never renew or clear a fresh obstacle veto. While fresh, only a forward
      # modulo-16 step of 1..7 (normal +1, the 15 -> 0 wrap, up to 6 lost frames) is accepted; 0 is a repeat and 8..15 is
      # a frame from the past (4 -> 5 -> 4 is a step of 15). A stale gate resyncs on any frame with a valid checksum.
      counter = (data[6] >> 4) & 0xF
      fresh = self._auto_lane_fresh(now_ns) and self.auto_lane_counter is not None
      if not valid_tesla_checksum(address, data) or (fresh and not 1 <= (counter - self.auto_lane_counter) & 0xF <= 7):
        self.rejected_frames += 1
        return
      if now_ns >= self.auto_lane_status_ns:
        self.auto_lane_status = (value >> 46) & 0x1F
        self.auto_lane_status_ns = now_ns
        self.auto_lane_counter = counter
    key = (address, value & 0xF) if address == CAR_LOG_ADDRESS else address
    previous, previous_ns = self.diagnostics.get(key, (0, 0))
    if key == (CAR_LOG_ADDRESS, 4) and now_ns >= previous_ns:
      # One 1 Hz frame within range blocks at once. A fresh in-range target that drops to 0 (alongside the B-pillar, out
      # of the sensor's view) holds the block for NEAR_SIDE_TARGET_NS; a following 0 -> 0 frame never re-stamps it.
      # Track in-range timestamps separately from diagnostics so threshold changes in apply_config cannot resurrect old frames.
      for side, shift in (("Left", 28), ("Right", 40)):
        new_dx = (value >> shift) & 0xFFF
        prev_in_range_ns = self._near_side_in_range_ns.get(side, 0)
        if 0 < new_dx <= self.near_side_distance_raw:
          self.near_side_target_ns[side] = now_ns
          self._near_side_in_range_ns[side] = now_ns
        elif new_dx == 0:
          if 0 < prev_in_range_ns < now_ns and _fresh(prev_in_range_ns, now_ns, NEAR_SIDE_TARGET_NS):
            self.near_side_target_ns[side] = now_ns
          self._near_side_in_range_ns.pop(side, None)
        else:
          self._near_side_in_range_ns.pop(side, None)
    if key in DIAGNOSTIC_KEYS and now_ns >= previous_ns:
      self.diagnostics[key] = (value, now_ns)
      if key == GPS_POSITION_ADDRESS:
        self.gps_position_seq += 1  # every frame, even a stationary repeat with identical coordinates

  def observe_das_status(self, left_raw: int, right_raw: int, now_ns: int) -> None:
    """A checksum-valid native bus 2 0x39B; never renewed or replaced by an older frame. Kept across CH resets."""
    if now_ns >= self.blindspot_ns:
      self.blindspot_raw, self.blindspot_ns = (left_raw & 3, right_raw & 3), now_ns

  def _blindspot_raw(self, side: str, now_ns: int) -> int | None:
    """Fresh raw native 0x39B level for 'Left'/'Right' (0 clear, 1/2 warning, 3 SNA); None when stale."""
    if not _fresh(self.blindspot_ns, now_ns, DAS_STATUS_FRESH_NS):
      return None
    return self.blindspot_raw[0 if side == "Left" else 1]

  def _near_side_target(self, side: str, now_ns: int) -> bool:
    return _fresh(self.near_side_target_ns.get(side, 0), now_ns, NEAR_SIDE_TARGET_NS)

  def _diagnostic(self, key, now_ns: int, window: int = CH_FRESH_NS) -> tuple[int | None, bool]:
    """(raw value or None if never seen since reset, fresh)."""
    value, stamp = self.diagnostics.get(key, (None, 0))
    return value, _fresh(stamp, now_ns, window)

  def _age_ms(self, key, now_ns: int) -> int:
    """Age of the last accepted frame in ms (UInt32); 0 when never seen since reset."""
    stamp = self.diagnostics.get(key, (None, 0))[1]
    return min(0xFFFFFFFF, max(0, (now_ns - stamp) // 1_000_000)) if stamp > 0 else 0

  def _lane_fresh(self, now_ns: int) -> bool:
    return _fresh(self.lane_status_ns, now_ns)

  def _auto_lane_fresh(self, now_ns: int) -> bool:
    return _fresh(self.auto_lane_status_ns, now_ns, AUTO_LANE_FRESH_NS)

  def _raw_blindspot_warn(self, side: str, now_ns: int) -> bool:
    """Fresh native 0x39B DAS_blindSpotRear{Left,Right} at a warning level (1/2); 0 clear and 3 SNA do not warn."""
    return self._blindspot_raw(side, now_ns) in (1, 2)

  def _blindspot_level(self, side: str, now_ns: int) -> int:
    """carStateSP blindSpotLevel{Left,Right}: the fresh native warning level, 0 when clear, SNA or stale."""
    raw = self._blindspot_raw(side, now_ns)
    return raw if raw in (1, 2) else 0

  def _gate_ns(self, now_ns: int) -> SimpleNamespace:
    """The teslaLaneGate fields _side_codes / _turn_blocked read, built without a carStateSP message."""
    auto_fresh = self._auto_lane_fresh(now_ns)
    gate = SimpleNamespace(
      laneStatusFresh=self._lane_fresh(now_ns),
      laneStatusSeen=self.lane_status_ns != 0,
      laneStatus=self.lane_status,
      requestStatus=self.request_status,
      autoLaneStatusFresh=auto_fresh,
      autoLaneStatus=self.auto_lane_status,
      disabledChecksMask=sum(bit for key, bit in CHECK_BITS.items() if not self.checks[key]),
      navOwned=False,
      nearSideTargetLeft=self._near_side_target("Left", now_ns),
      nearSideTargetRight=self._near_side_target("Right", now_ns),
      blindSpotWarnLeft=self._raw_blindspot_warn("Left", now_ns),
      blindSpotWarnRight=self._raw_blindspot_warn("Right", now_ns),
      laneNewerThanAuto=self.lane_status_ns >= self.auto_lane_status_ns,
      chEnabled=self.enabled, leftLaneExists=False, rightLaneExists=False, virtualLaneWidth=0.0, virtualLaneViewRange=0,
      virtualLaneC0=0.0, leftLineUsage=0, rightLineUsage=0, leftFork=0, rightFork=0,
    )
    self._publish_lanes(gate, now_ns)
    return gate

  def ch_available(self, direction: int, now_ns: int) -> bool:
    """Permissive CH gate (-1 left, 1 right): missing/stale/non-explicit states allow; only an explicit fresh block stops it."""
    blocks, _ = _side_codes(self._gate_ns(now_ns), "Left" if direction == LEFT else "Right")
    return not blocks

  def turn_available(self, direction: int, now_ns: int) -> bool:
    """Physical-obstruction gate (-1 left, 1 right): only a fresh physical obstruction blocks. The arbiter also uses it for
    mid-lane-change obstacle aborts, so NO_LANES, one-side-only, lane-marking type, slow-target and nav states never block."""
    return not self._turn_blocked("Left" if direction == LEFT else "Right", self._gate_ns(now_ns), now_ns, 0, False)

  def _turn_blocked(self, side: str, gate, now_ns: int, sm_now_ns: int, nav_turn_signal: bool,
                    lane_codes: list | None = None) -> bool:
    """lane_codes: that side's blocking _side_codes, given only for the published laneTurn*Blocked; None keeps the
    physical-obstruction-only verdict turn_available relies on."""
    # Junction turns use physical obstruction states, not lane-change speed/line/AP requirements.
    # Slow-target 0x247 requests (20/21) are not physical obstructions; 0x247 side obstacles are.
    _, requests, obstacles, turn_states = SIDES[side]
    mask = gate.disabledChecksMask
    side_request = (self.request_status in requests and REQUEST_CHECKS[self.request_status] == "TeslaLaneSideCheck")
    blocked = (self._raw_blindspot_warn(side, now_ns) or
               (gate.laneStatusFresh and self.lane_status in turn_states and not mask & CHECK_BITS["TeslaLanePermissionCheck"]) or
               (gate.laneStatusFresh and side_request and not mask & CHECK_BITS["TeslaLaneSideCheck"]) or
               (gate.autoLaneStatusFresh and self.auto_lane_status in obstacles and
                not mask & CHECK_BITS[OBSTACLE_CHECKS[self.auto_lane_status]]))
    if lane_codes is None and not nav_turn_signal:
      return blocked
    nav_valid = nav_state_fresh(self.sm, sm_now_ns, self.prefer_log_time)  # checked first: sm may not carry navStateSP
    nav = self.sm["navStateSP"] if nav_valid else None
    nav_valid = nav_valid and nav.phoneLocationOk and nav.routeOk and not nav.rerouting and nav.hasNavState
    nav_same_turn = nav_valid and nav.navState.maneuverType in (TURN_LEFT if side == "Left" else TURN_RIGHT)
    nav_dist_valid = nav_valid and nav.navState.distanceToManeuverM != 0xFFFFFFFF
    nav_near_turn = nav_same_turn and nav_dist_valid and nav.navState.distanceToManeuverM <= MANUAL_TURN_APPROACH_M
    if nav_turn_signal:
      blocked |= not nav_same_turn
    elif lane_codes is not None:
      # Manual turn (explicit-block only): absent, stale, rerouting or invalid-distance nav and CH never block.
      # Slow-target requests (20/21) gate highway lane-change starts, not junction turns.
      blocked |= nav_dist_valid and not nav_near_turn  # valid nav: no turn this way within the approach distance
      turn_lane_codes = [code for code in lane_codes if not (code[0] == "request" and code[1] in (20, 21))]
      blocked |= (bool(turn_lane_codes) and gate.chEnabled and not gate.disabledChecksMask & CHECK_BITS["TeslaLanePermissionCheck"] and
                  not nav_near_turn)
    return blocked

  def publish(self, state_sp, now_ns: int, nav_owned: bool = False, nav_turn_signal_pulse: bool = False,
              sm_now_ns: int | None = None) -> None:
    """now_ns: can clock for CH frames; sm_now_ns: SubMaster clock for navStateSP (defaults to now_ns)."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    gate = state_sp.teslaLaneGate
    gate.laneStatusFresh = self._lane_fresh(now_ns)
    gate.laneStatusSeen = self.lane_status_ns != 0
    gate.laneStatus = self.lane_status
    gate.requestStatus = self.request_status
    gate.autoLaneStatusFresh = self._auto_lane_fresh(now_ns)
    gate.autoLaneStatus = self.auto_lane_status
    gate.disabledChecksMask = sum(bit for key, bit in CHECK_BITS.items() if not self.checks[key])
    gate.navOwned = nav_owned
    gate.chEnabled = self.enabled
    gate.rejectedFrames = self.rejected_frames & 0xFFFFFFFF
    self._publish_diagnostics(gate, now_ns)
    gate.nearSideTargetLeft = self._near_side_target("Left", now_ns)
    gate.nearSideTargetRight = self._near_side_target("Right", now_ns)
    lane_newer = self.lane_status_ns >= self.auto_lane_status_ns
    left, _ = _side_codes(gate, "Left", self._raw_blindspot_warn("Left", now_ns), lane_newer)
    right, _ = _side_codes(gate, "Right", self._raw_blindspot_warn("Right", now_ns), lane_newer)
    gate.blindSpotClearLeft = self._blindspot_raw("Left", now_ns) == BLINDSPOT_CLEAR
    gate.blindSpotClearRight = self._blindspot_raw("Right", now_ns) == BLINDSPOT_CLEAR
    gate.blindSpotLevelLeft = self._blindspot_level("Left", now_ns)
    gate.blindSpotLevelRight = self._blindspot_level("Right", now_ns)
    state_sp.laneChangeLeftAllowed = not left
    state_sp.laneChangeRightAllowed = not right
    state_sp.laneChangeLeftObstacle = any(_physical_obstacle(code, "Left") for code in left)
    state_sp.laneChangeRightObstacle = any(_physical_obstacle(code, "Right") for code in right)
    nav_turn_signal = nav_owned and nav_turn_signal_pulse
    state_sp.laneTurnLeftBlocked = self._turn_blocked("Left", gate, now_ns, sm_now_ns, nav_turn_signal, left)
    state_sp.laneTurnRightBlocked = self._turn_blocked("Right", gate, now_ns, sm_now_ns, nav_turn_signal, right)

  def snapshot(self, now_ns: int, cs_blindspot_levels: tuple = (None, None)) -> SimpleNamespace:
    """The decoded teslaLaneGate fields auto-overtake reads, built on the card thread without a carStateSP message.
    cs_blindspot_levels: CarState tesla_blindspot_{left,right}_level (opendbc's decode of the same bus 2 0x39B), None
    when the CarState has none."""
    auto_fresh = self._auto_lane_fresh(now_ns)
    raw_left, raw_right = self._blindspot_raw("Left", now_ns), self._blindspot_raw("Right", now_ns)
    level_left = max(raw_left if raw_left in (1, 2) else 0, cs_blindspot_levels[0] if cs_blindspot_levels[0] in (1, 2) else 0)
    level_right = max(raw_right if raw_right in (1, 2) else 0, cs_blindspot_levels[1] if cs_blindspot_levels[1] in (1, 2) else 0)
    road, fresh = self._diagnostic(0x238, now_ns, ROAD_CONTEXT_FRESH_NS)
    matched = fresh and bool(road & (1 << 28)) and 1 <= ((road >> 3) & 7) <= 6
    ordinary_road = not (road & (1 << 37)) if matched else None
    car_log_mux4_ns = self.diagnostics.get((CAR_LOG_ADDRESS, 4), (None, 0))[1]
    gate = SimpleNamespace(ordinaryRoad=ordinary_road, chEnabled=self.enabled, laneStatusFresh=self._lane_fresh(now_ns), laneStatus=self.lane_status,
                           requestStatus=self.request_status, autoLaneStatusFresh=auto_fresh,
                           autoLaneStatus=self.auto_lane_status, leftLaneExists=False, rightLaneExists=False, virtualLaneWidth=0.0,
                           virtualLaneViewRange=0, virtualLaneC0=0.0, leftLineUsage=0, rightLineUsage=0, leftFork=0, rightFork=0,
                           carLogMux4Ns=car_log_mux4_ns,
                           blindSpotClearLeft=blindspot_clear(raw_left, cs_blindspot_levels[0]),
                           blindSpotClearRight=blindspot_clear(raw_right, cs_blindspot_levels[1]),
                           blindSpotWarnLeft=level_left > 0, blindSpotWarnRight=level_right > 0,
                           blindSpotLevelLeft=level_left, blindSpotLevelRight=level_right,
                           blindSpotFresh=_fresh(self.blindspot_ns, now_ns, DAS_STATUS_FRESH_NS),
                           laneNewerThanAuto=self.lane_status_ns >= self.auto_lane_status_ns,
                           nearSideCheckEnabled=bool(self.checks["TeslaLaneNearSideCheck"]))
    self._publish_diagnostics(gate, now_ns)
    gate.nearSideTargetLeft = self._near_side_target("Left", now_ns)
    gate.nearSideTargetRight = self._near_side_target("Right", now_ns)
    return gate

  def _publish_diagnostics(self, gate, now_ns: int) -> None:
    """Stale values stay readable next to their fresh flags. 0x247 extras share laneStatusFresh."""
    visual, gate.visualDebugFresh = self._diagnostic(VISUAL_DEBUG_ADDRESS, now_ns)
    gate.plannerState = ((visual or 0) >> 28) & 0xF
    gate.offsetSide = ((visual or 0) >> 14) & 0x3
    lane, _ = self._diagnostic(LANE_ADDRESS, now_ns)
    gate.alcInternalState = ((lane or 0) >> 12) & 0xF
    gate.behaviorReport = ((lane or 0) >> 16) & 0x7F
    targets, gate.carLogMux4Fresh = self._diagnostic((CAR_LOG_ADDRESS, 4), now_ns, CAR_LOG_FRESH_NS)
    gate.carLogMux4MonoTime = self.diagnostics.get((CAR_LOG_ADDRESS, 4), (None, 0))[1]  # can logMonoTime (CLOCK_BOOTTIME)
    targets = targets or 0
    gate.leftLaneTargetDx = ((targets >> 28) & 0xFFF) * 0.0625  # 0 = NO_TARGET
    gate.rightLaneTargetDx = ((targets >> 40) & 0xFFF) * 0.0625
    lead_dx_raw, vx_raw = (targets >> 4) & 0xFFF, (targets >> 52) & 0x3FF
    gate.leadTargetDx = lead_dx_raw * 0.0625
    gate.secondLeadTargetDx = ((targets >> 16) & 0xFFF) * 0.0625
    gate.leadTargetVxRelValid = lead_dx_raw > 0 and vx_raw > 0
    gate.leadTargetVxRel = vx_raw * 0.1 - 51.1 if gate.leadTargetVxRelValid else 0.0
    alc, gate.carLogMux0Fresh = self._diagnostic((CAR_LOG_ADDRESS, 0), now_ns, CAR_LOG_FRESH_NS)
    gate.carLogAlcAbortReason = ((alc or 0) >> 11) & 0xF
    gate.carLogAlcState = ((alc or 0) >> 15) & 0x7
    status2, gate.status2Fresh = self._diagnostic(STATUS2_ADDRESS, now_ns)
    gate.ppOffsetDesiredM = (((status2 >> 40) & 0xFF) - 128) * 0.01 if status2 is not None else 0.0  # raw 128 = no offset
    self._publish_lanes(gate, now_ns)
    self._publish_gps(gate, now_ns)

  def _publish_lanes(self, gate, now_ns: int) -> None:
    lanes, gate.lanesFresh = self._diagnostic(LANES_ADDRESS, now_ns)
    if lanes is not None:
      gate.leftLaneExists, gate.rightLaneExists = bool(lanes & 1), bool((lanes >> 1) & 1)
      gate.virtualLaneWidth = 2.0 + 0.3125 * ((lanes >> 4) & 0xF)
      gate.virtualLaneViewRange = (lanes >> 8) & 0xFF
      gate.virtualLaneC0 = 0.035 * ((lanes >> 16) & 0xFF) - 3.5
      gate.leftLineUsage, gate.rightLineUsage = (lanes >> 48) & 0x3, (lanes >> 50) & 0x3
      gate.leftFork, gate.rightFork = (lanes >> 52) & 0x3, (lanes >> 54) & 0x3

  def _publish_gps(self, gate, now_ns: int) -> None:
    gate.gpsPositionAgeMs = self._age_ms(GPS_POSITION_ADDRESS, now_ns)
    gate.gpsPositionSeq = self.gps_position_seq & 0xFFFFFFFF
    gate.gpsPositionMonoTime = self.diagnostics.get(GPS_POSITION_ADDRESS, (None, 0))[1]  # can logMonoTime (CLOCK_BOOTTIME)
    gate.gpsMotionAgeMs = self._age_ms(GPS_MOTION_ADDRESS, now_ns)
    position, position_fresh = self._diagnostic(GPS_POSITION_ADDRESS, now_ns, GPS_FRESH_NS)
    position = position or 0
    lat_raw, lon_raw, accuracy_raw = position & 0xFFFFFFF, (position >> 28) & 0x1FFFFFFF, position >> 57
    gate.gpsLatitude = (lat_raw - 2 * (lat_raw & (1 << 27))) * 1e-6
    gate.gpsLongitude = (lon_raw - 2 * (lon_raw & (1 << 28))) * 1e-6
    gate.gpsAccuracyM = accuracy_raw * 0.2
    gate.gpsPositionValid = (position_fresh and accuracy_raw != 127 and bool(lat_raw or lon_raw)
                             and abs(gate.gpsLatitude) <= 90 and abs(gate.gpsLongitude) <= 180)

    motion, motion_fresh = self._diagnostic(GPS_MOTION_ADDRESS, now_ns, GPS_FRESH_NS)
    motion = motion or 0
    gate.gpsHeadingDeg = ((motion >> 8) & 0xFFFF) / 128
    gate.gpsSpeedKph = ((motion >> 24) & 0xFFFF) / 256
    gate.gpsHdop = (motion & 0xFF) * 0.1
    gate.gpsMotionValid = motion_fresh and not ((motion >> 53) & 3) and gate.gpsHeadingDeg < 360
