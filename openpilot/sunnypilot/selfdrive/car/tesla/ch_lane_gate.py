"""Tesla CH 0x247 / 0x399 lane-change permission, obstacle and junction-turn veto gate.

The frames come from the stock Chassis bus through an ESP32, wired onto Panda bus 1 under CH_BUS1_REMAP IDs or over BLE
(ch_can_bled). ch_frames.ChFrameIntake owns every transport rule (DLC, wired priority, ordering, checksums, counters) and
hands this gate decoded frames; the signal layout and freshness windows are ch_frames.MESSAGES.
0x5D9 mux 4 can optionally veto a lane-change start. The other diagnostic fields are read-only.
Rear blind spots come only from native Panda bus 2 0x39B DAS_status (the intake decodes it); 0x399's blind-spot bits
are never read, 0x399 only supplies DAS_autoLaneChangeState.

carStateSP carries the raw inputs (teslaLaneGate) plus the per-side verdict at 100 Hz: side_verdict() builds one Verdict (level, blocking
reason codes, recent-obstruction latches) per side and is_allowed() is the one policy table every consumer asks. Reason text is never built
there: describe_lane_gate() derives it on demand from the same reason codes that decide the verdicts.
"""
import math
from dataclasses import dataclass, replace
from enum import IntEnum
from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.car.tesla.ch_frames import (  # noqa: F401  (re-exports: other modules import these from here)
  AUTO_LANE_ADDRESS, CAR_LOG_ADDRESS, CH_ADDRESSES, CH_BUS1_REMAP, CH_FRESH_NS, DAS_STATUS_ADDRESS, DAS_STATUS_BUS,
  GEOMETRY_FORK_SELECTED, GEOMETRY_LINE_USABLE, GPS_MOTION_ADDRESS, GPS_POSITION_ADDRESS, LANE_ADDRESS, LANES_ADDRESS,
  MESSAGES, MUX_SIGNAL, ROAD_ADDRESS, STATUS2_ADDRESS, VISUAL_DEBUG_ADDRESS, ZERO_FRAMES, ChFrame, decode, extract,
  fresh as _fresh, valid_tesla_checksum)
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import read_maneuver

# Freshness windows live next to each message's period in ch_frames.MESSAGES.
AUTO_LANE_FRESH_NS = MESSAGES[AUTO_LANE_ADDRESS].fresh_ns
CAR_LOG_FRESH_NS = MESSAGES[(CAR_LOG_ADDRESS, 4)].fresh_ns
GPS_FRESH_NS = MESSAGES[GPS_POSITION_ADDRESS].fresh_ns
ROAD_CONTEXT_FRESH_NS = MESSAGES[ROAD_ADDRESS].fresh_ns
DAS_STATUS_FRESH_NS = MESSAGES[DAS_STATUS_ADDRESS].fresh_ns
SELFDRIVED_SP_FRESH_NS = 500_000_000  # selfdrived: max carState to carStateSP age for lane-change alerts
NAV_STATE_FRESH_NS = 500_000_000
NEAR_SIDE_TARGET_NS = 1_500_000_000
NEAR_SIDE_MIN_M, NEAR_SIDE_MAX_M = 1, 8
BLINDSPOT_CLEAR, BLINDSPOT_SNA = 0, 3  # 0x39B DAS_blindSpotRear{Left,Right}: 1/2 = warning levels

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
GEOMETRY_MIN_VIEW_M = 15
MANUAL_TURN_APPROACH_M = 30  # a fresh nav turn this close lets a junction turn through CH lane-change blocks
# Self-initiated actions (auto-overtake) stay off a side that was recently obstructed. Field 0000002a seg 7: mux 4 right 0.625 m,
# 0.53 s later 0 (then a far 52.75 m car); 0x39B warned only 1.74 s after the 0.
NEAR_SIDE_VANISH_DX_M = 12.0
NEAR_SIDE_VANISH_JUMP_M = 15.0
NEAR_SIDE_VANISH_HOLD_NS = 3_500_000_000
BLINDSPOT_CLEAR_HOLD_NS = 1_500_000_000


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


def _confirmed(gate, side: str, blindspot_warn: bool) -> bool:
  """Affirmative CH permission for 'Left'/'Right': CH enabled, fresh 0x239 lane exists, at least one fresh 0x247/0x399,
  neither source reports a directional or lane-marking-type restriction (see _permission_relaxed), and either one
  explicitly permits that side or usable 0x239 geometry stands in with no fresh obstacle."""
  if not (gate.chEnabled and gate.lanesFresh):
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
  obstacle = (lane_fresh and gate.requestStatus in requests) or (auto_fresh and gate.autoLaneStatus in obstacles) or blindspot_warn
  return ch_geometry_usable(gate, side) and not obstacle


class Level(IntEnum):
  """One per-side verdict, ordered: a lower level is more restrictive. Published as teslaLaneGate.sideLevel{Left,Right}."""
  OBSTACLE = 0    # a blocking code that is a physical obstacle (_physical_obstacle)
  FORBIDDEN = 1   # other blocking codes: line type, no lane, directional / NO_LANES, slow target, ...
  UNKNOWN = 2     # no blocking code, but CH is disabled or both 0x247 and 0x399 are stale
  OPEN = 3        # no blocking code, CH fresh, not affirmatively confirmed
  CONFIRMED = 4   # _confirmed and no blocking code


class Action(IntEnum):
  DRIVER_LANE_CHANGE = 0  # published laneChange{Left,Right}Allowed (modeld / selfdrived)
  NAV_LANE_CHANGE = 1     # navigation model lane-change tap
  CH_0X24A = 2            # stock 0x24A intent clone
  ABORT = 3               # mid-lane-change recheck: published laneChange{Left,Right}Obstacle
  JUNCTION_TURN = 4       # physical obstruction only (nav junction tap)
  MANUAL_TURN = 5         # published laneTurn{Left,Right}Blocked (needs a TurnNav)
  ROUTE_ADVICE = 6        # route lane advice signal / phone lane shadow
  AUTO_OVERTAKE = 7       # start of a self-initiated overtake
  OVERTAKE_PULSE = 8      # recheck while the overtake blinker pulse is sent
  CONFIRMED_OPEN = 9      # UI lane-open and road-edge suppression: affirmative CH permission only


@dataclass(frozen=True)
class Verdict:
  level: int
  codes: tuple = ()           # blocking reason codes in display order (describe_lane_gate / lane_change_block_category read these)
  physical: tuple = ()        # the subset of codes that is a physical obstacle
  hard: tuple = ()            # overtake_side_blocks: mask-independent hard overtake vetoes
  near_target: bool = False   # fresh near-side target hold, whatever TeslaLaneNearSideCheck says
  blind_clear: bool = False   # affirmative native 0x39B clear
  blind_level: int = 0        # 0x39B warning level 0 / 1 / 2
  recent_blind: bool = False  # a blind-spot warning within BLINDSPOT_CLEAR_HOLD_NS
  recent_near: bool = False   # a near mux 4 side target or its vanish within NEAR_SIDE_VANISH_HOLD_NS
  permission_check: bool = False  # CH enabled and TeslaLanePermissionCheck on

  @property
  def recently_obstructed(self) -> bool:
    return self.recent_blind or self.recent_near

  def with_blindspot(self, warn: bool) -> "Verdict":
    """The same side with another source's (CarState) blind-spot warning folded in."""
    if not warn:
      return self
    code = ("blindspot",)
    return replace(self, level=Level.OBSTACLE, codes=self.codes + (code,) if code not in self.codes else self.codes,
                   physical=self.physical + (code,) if code not in self.physical else self.physical,
                   hard=self.hard + ("blindspot_occupied",) if "blindspot_occupied" not in self.hard else self.hard,
                   blind_clear=False, blind_level=max(self.blind_level, 1))


@dataclass(frozen=True)
class TurnNav:
  """Navigation facts MANUAL_TURN needs for one side (built by the gate; the policy stays free of SubMaster)."""
  pulse: bool       # the nav turn-signal pulse is active
  same_turn: bool   # a valid nav turn this way (during our own pulse, also the turn of an aged-out sample)
  dist_valid: bool  # valid nav with a known distance to the maneuver
  near: bool        # that turn is within MANUAL_TURN_APPROACH_M


def side_verdict(gate, side: str, blindspot_warn: bool | None = None, lane_newer: bool | None = None) -> Verdict:
  """The single per-side verdict for 'Left'/'Right' from a gate-like object (SimpleNamespace or teslaLaneGate reader).
  blindspot_warn: raw fresh native 0x39B warning; None reads gate.blindSpotWarn{side} (the fused CarState + 0x39B warning in
  TeslaChLaneGate.snapshot, absent on capnp). Recent latches and clear / level / near-target fields are read when present."""
  blocks, _ = _side_codes(gate, side, blindspot_warn, lane_newer)
  physical = tuple(code for code in blocks if _physical_obstacle(code, side))
  warn = getattr(gate, f"blindSpotWarn{side}", False) if blindspot_warn is None else blindspot_warn
  if physical:
    level = Level.OBSTACLE
  elif blocks:
    level = Level.FORBIDDEN
  elif _confirmed(gate, side, bool(warn)):
    level = Level.CONFIRMED
  elif not gate.chEnabled or not (gate.laneStatusFresh or gate.autoLaneStatusFresh):
    level = Level.UNKNOWN
  else:
    level = Level.OPEN
  mask = gate.disabledChecksMask
  return Verdict(level, tuple(blocks), physical, overtake_side_blocks(gate, side),
                 bool(getattr(gate, f"nearSideTarget{side}", False)), bool(getattr(gate, f"blindSpotClear{side}", False)),
                 int(getattr(gate, f"blindSpotLevel{side}", 0)), bool(getattr(gate, f"recentBlind{side}", False)),
                 bool(getattr(gate, f"recentNear{side}", False)), bool(gate.chEnabled and not mask & CHECK_BITS["TeslaLanePermissionCheck"]))


def is_allowed(action: Action, v: Verdict, nav: TurnNav | None = None) -> bool:
  """Is this side allowed for the action? Every consumer asks here; each row is one action's rule over the verdict.
  Distinctions the single level cannot express stay explicit below."""
  if action in (Action.DRIVER_LANE_CHANGE, Action.NAV_LANE_CHANGE, Action.CH_0X24A):
    return v.level >= Level.UNKNOWN  # permissive: only an explicit fresh block stops it
  if action == Action.ABORT:
    return v.level != Level.OBSTACLE  # the near-side target counts here ...
  if action == Action.JUNCTION_TURN:
    return all(code[0] == "near_side" for code in v.physical)  # ... but not for a junction turn
  if action == Action.MANUAL_TURN:
    blocked = not is_allowed(Action.JUNCTION_TURN, v)
    if nav.pulse:
      return not (blocked or not nav.same_turn)
    # Manual turn (explicit-block only): absent, stale, rerouting or invalid-distance nav and CH never block.
    # Slow-target requests (20/21) gate highway lane-change starts, not junction turns; nor does a near-side target (as JUNCTION_TURN).
    turn_codes = [code for code in v.codes if code[0] != "near_side" and not (code[0] == "request" and code[1] in (20, 21))]
    return not (blocked or (nav.dist_valid and not nav.near) or (bool(turn_codes) and v.permission_check and not nav.near))
  if action == Action.ROUTE_ADVICE:
    return v.level == Level.CONFIRMED and v.blind_clear and not v.near_target  # near_target counts even with TeslaLaneNearSideCheck off
  if action == Action.CONFIRMED_OPEN:
    return v.level == Level.CONFIRMED
  if action in (Action.AUTO_OVERTAKE, Action.OVERTAKE_PULSE):
    # hard vetoes ignore TeslaLanePermissionCheck; the blind-spot latch only gates a start; the near-side latch keeps its own
    # overtake reason (TARGET_LANE_OCCUPIED), so the planner reads v.recent_near itself.
    return not v.hard and v.level >= Level.UNKNOWN and not (action == Action.AUTO_OVERTAKE and v.recent_blind)
  raise ValueError(action)


def published_verdict(cs_sp, side: str, cs_blindspot: bool = False) -> Verdict:
  """The verdict as carStateSP published it, for cross-process consumers (codes are not published)."""
  gate = cs_sp.teslaLaneGate
  return Verdict(Level(getattr(gate, f"sideLevel{side}")), near_target=getattr(gate, f"nearSideTarget{side}"),
                 blind_clear=getattr(gate, f"blindSpotClear{side}")).with_blindspot(cs_blindspot)


def published_allows(action: Action, cs_sp, side: str, cs_blindspot: bool = False) -> bool:
  """is_allowed() on a carStateSP; a missing carStateSP allows nothing."""
  return cs_sp is not None and is_allowed(action, published_verdict(cs_sp, side, cs_blindspot))


class RecentObstruction:
  """Per-side latches for self-initiated actions: a near mux 4 side target (<= NEAR_SIDE_VANISH_DX_M) or its vanish / jump away
  holds the side NEAR_SIDE_VANISH_HOLD_NS (a car sliding into the blind-spot transition zone before 0x39B reports it), and a
  blind-spot warning holds it BLINDSPOT_CLEAR_HOLD_NS past clearing."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.near_dx = {"Left": 0.0, "Right": 0.0}  # last fresh mux 4 near side target, 0: none
    self.frame_ns = 0
    self.near_until = {"Left": 0, "Right": 0}
    self.blind_until = {"Left": 0, "Right": 0}

  def update(self, now_ns: int, blind_warn: tuple, mux4_fresh: bool, mux4_ns: int, target_dx: tuple) -> None:
    """Every cycle. blind_warn / target_dx: (left, right)."""
    for side, warn in zip(("Left", "Right"), blind_warn, strict=True):
      if warn:
        self.blind_until[side] = now_ns + BLINDSPOT_CLEAR_HOLD_NS
    if not mux4_fresh or (mux4_ns > 0 and mux4_ns == self.frame_ns):
      return  # each mux 4 frame is judged once; stale data neither latches nor forgets a near target
    self.frame_ns = mux4_ns
    for side, dx in zip(("Left", "Right"), target_dx, strict=True):
      dx = float(dx) if math.isfinite(dx) else 0.0
      near, previous = 0.0 < dx <= NEAR_SIDE_VANISH_DX_M, self.near_dx[side]
      if near or (previous > 0.0 and (dx <= 0.0 or dx - previous > NEAR_SIDE_VANISH_JUMP_M)):
        self.near_until[side] = now_ns + NEAR_SIDE_VANISH_HOLD_NS
      self.near_dx[side] = dx if near else 0.0

  def blind(self, side: str, now_ns: int) -> bool:
    return now_ns < self.blind_until[side]

  def near(self, side: str, now_ns: int) -> bool:
    return now_ns < self.near_until[side]


def blindspot_clear(raw: int | None, cs_level: int | None) -> bool:
  """Affirmative clear: a fresh raw native 0x39B reading of 0 and no warning from CarState's level. CarState's level cannot
  confirm a clear, since opendbc folds raw 3 (SNA) into 0, so it only vetoes."""
  return raw == BLINDSPOT_CLEAR and cs_level not in (1, 2)


class TeslaChLaneGate:
  def __init__(self, sm, prefer_log_time: bool = False):
    self.sm = sm
    self.v_ego = 0.0  # last ego speed the card reported, for the nav distance age compensation
    self.prefer_log_time = prefer_log_time  # replay: navStateSP freshness on logMonoTime, see sm_fresh
    self.checks = dict.fromkeys(CHECK_KEYS, True)
    self.lane_status = 0
    self.lane_status_ns = 0
    self.request_status = 0
    self.auto_lane_status = 0
    self.auto_lane_status_ns = 0
    self.blindspot_raw = (BLINDSPOT_SNA, BLINDSPOT_SNA)  # last native bus 2 0x39B DAS_blindSpotRear{Left,Right}
    self.blindspot_ns = 0
    self.gps_position_seq = 0  # accepted 0x309 frames; never reset, so a consumer always sees a new frame as a change
    self.diagnostics: dict = {}  # address or (0x5D9, mux) -> last accepted ChFrame
    self.near_side_target_ns = {}
    self._near_side_in_range_ns: dict[str, int] = {}
    self.recent = RecentObstruction()  # updated by snapshot(), once per card cycle
    self.near_side_distance_raw = 3 * 16
    self.enabled = False  # TeslaChCan: consume CH frames
    self.rejected_frames = 0  # counted by ch_frames.ChFrameIntake, published as rejectedFrames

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
    self.diagnostics.clear()
    self.near_side_target_ns.clear()
    self._near_side_in_range_ns.clear()
    self.recent.reset()

  def accept(self, frame: ChFrame) -> None:
    """Cache one decoded CH frame the intake accepted (checksum, counter and ordering already done); each ID (and 0x5D9
    mux) keeps its own timestamp, so other frames never renew it."""
    key, now_ns, raw = frame.key, frame.stamp_ns, frame.raw
    if key == LANE_ADDRESS:
      self.lane_status, self.request_status = raw["laneChangeState"], raw["requestedBehaviorStatus"]
      self.lane_status_ns = now_ns
    elif key == AUTO_LANE_ADDRESS:
      self.auto_lane_status, self.auto_lane_status_ns = raw["DAS_autoLaneChangeState"], now_ns
      return  # not a diagnostic
    elif key == (CAR_LOG_ADDRESS, 4):
      # One 1 Hz frame within range blocks at once. A fresh in-range target that drops to 0 (alongside the B-pillar, out
      # of the sensor's view) holds the block for NEAR_SIDE_TARGET_NS; a following 0 -> 0 frame never re-stamps it.
      # Track in-range timestamps separately from diagnostics so threshold changes in apply_config cannot resurrect old frames.
      for side, name in (("Left", "leftLaneTargetDx"), ("Right", "rightLaneTargetDx")):
        new_dx = raw[name]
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
    self.diagnostics[key] = frame
    if key == GPS_POSITION_ADDRESS:
      self.gps_position_seq += 1  # every frame, even a stationary repeat with identical coordinates

  def drop(self, key) -> None:
    """Forget a cached frame (a corrupt one arrived)."""
    self.diagnostics.pop(key, None)

  def observe_status(self, address: int, data: bytes, now_ns: int) -> None:
    """Decode and cache an 8-byte CH frame without any transport rule (no checksum, counter or ordering): for tests and
    replay that drive the gate directly. Cards feed ch_frames.ChFrameIntake instead."""
    key = (address, extract(int.from_bytes(data, "little"), MUX_SIGNAL[address])) if address in MUX_SIGNAL else address
    if key in MESSAGES:
      self.accept(decode(key, data, now_ns))

  def observe_das_status(self, left_raw: int, right_raw: int, now_ns: int) -> None:
    """A checksum-valid, in-order native bus 2 0x39B (the intake checks both). Kept across CH resets."""
    self.blindspot_raw, self.blindspot_ns = (left_raw & 3, right_raw & 3), now_ns

  def _blindspot_raw(self, side: str, now_ns: int) -> int | None:
    """Fresh raw native 0x39B level for 'Left'/'Right' (0 clear, 1/2 warning, 3 SNA); None when stale."""
    if not _fresh(self.blindspot_ns, now_ns, DAS_STATUS_FRESH_NS):
      return None
    return self.blindspot_raw[0 if side == "Left" else 1]

  def _near_side_target(self, side: str, now_ns: int) -> bool:
    return _fresh(self.near_side_target_ns.get(side, 0), now_ns, NEAR_SIDE_TARGET_NS)

  def _diagnostic(self, key, now_ns: int) -> tuple[ChFrame | None, bool]:
    """(last accepted frame or None if never seen since reset, fresh within the message's window)."""
    frame = self.diagnostics.get(key)
    return frame, frame is not None and _fresh(frame.stamp_ns, now_ns, MESSAGES[key].fresh_ns)

  def _stamp(self, key) -> int:
    """Stamp of the last accepted frame; 0 when never seen since reset."""
    return self.diagnostics[key].stamp_ns if key in self.diagnostics else 0

  def _values(self, key) -> dict:
    """Physical values of the last accepted frame; all-zero raw values before the first one, stale ones stay readable."""
    return (self.diagnostics.get(key) or ZERO_FRAMES[key]).values

  def _age_ms(self, key, now_ns: int) -> int:
    """Age of the last accepted frame in ms (UInt32); 0 when never seen since reset."""
    stamp = self._stamp(key)
    return min(0xFFFFFFFF, max(0, (now_ns - stamp) // 1_000_000)) if stamp > 0 else 0

  def _lane_fresh(self, now_ns: int) -> bool:
    return _fresh(self.lane_status_ns, now_ns)

  def _auto_lane_fresh(self, now_ns: int) -> bool:
    return _fresh(self.auto_lane_status_ns, now_ns, AUTO_LANE_FRESH_NS)

  def _gate_ns(self, now_ns: int, cs_levels: tuple = (None, None)) -> SimpleNamespace:
    """The one gate state every verdict is built from, without a carStateSP message. cs_levels: CarState
    tesla_blindspot_{left,right}_level (opendbc's decode of the same bus 2 0x39B), None when the CarState has none; the
    blind-spot warning / level fields fuse them with the native 0x39B, and are the raw native values without them."""
    raw = {side: self._blindspot_raw(side, now_ns) for side in ("Left", "Right")}
    level = {side: max(raw[side] if raw[side] in (1, 2) else 0, cs_levels[i] if cs_levels[i] in (1, 2) else 0)
             for i, side in enumerate(("Left", "Right"))}
    gate = SimpleNamespace(
      laneStatusFresh=self._lane_fresh(now_ns),
      laneStatusSeen=self.lane_status_ns != 0,
      laneStatus=self.lane_status,
      requestStatus=self.request_status,
      autoLaneStatusFresh=self._auto_lane_fresh(now_ns),
      autoLaneStatus=self.auto_lane_status,
      disabledChecksMask=sum(bit for key, bit in CHECK_BITS.items() if not self.checks[key]),
      navOwned=False,
      nearSideTargetLeft=self._near_side_target("Left", now_ns),
      nearSideTargetRight=self._near_side_target("Right", now_ns),
      nearSideCheckEnabled=bool(self.checks["TeslaLaneNearSideCheck"]),
      blindSpotWarnLeft=level["Left"] > 0, blindSpotWarnRight=level["Right"] > 0,
      blindSpotLevelLeft=level["Left"], blindSpotLevelRight=level["Right"],
      blindSpotClearLeft=blindspot_clear(raw["Left"], cs_levels[0]), blindSpotClearRight=blindspot_clear(raw["Right"], cs_levels[1]),
      blindSpotFresh=_fresh(self.blindspot_ns, now_ns, DAS_STATUS_FRESH_NS),
      recentBlindLeft=self.recent.blind("Left", now_ns), recentBlindRight=self.recent.blind("Right", now_ns),
      recentNearLeft=self.recent.near("Left", now_ns), recentNearRight=self.recent.near("Right", now_ns),
      laneNewerThanAuto=self.lane_status_ns >= self.auto_lane_status_ns,
      chEnabled=self.enabled, leftLaneExists=False, rightLaneExists=False, virtualLaneWidth=0.0, virtualLaneViewRange=0,
      virtualLaneC0=0.0, leftLineUsage=0, rightLineUsage=0, leftFork=0, rightFork=0,
    )
    self._publish_lanes(gate, now_ns)
    return gate

  def verdict(self, direction: int, now_ns: int) -> Verdict:
    """Raw-native-only verdict for -1 left / 1 right (the 0x24A path and direct callers)."""
    return side_verdict(self._gate_ns(now_ns), "Left" if direction == LEFT else "Right")

  def allows(self, action: Action, direction: int, now_ns: int) -> bool:
    """is_allowed(action) on this gate's current raw-native verdict; direction -1 left, 1 right."""
    return is_allowed(action, self.verdict(direction, now_ns))

  def _turn_nav(self, side: str, sm_now_ns: int, pulse: bool) -> TurnNav:
    fresh = nav_state_fresh(self.sm, sm_now_ns, self.prefer_log_time)  # checked first: sm may not carry navStateSP
    m = read_maneuver(self.sm["navStateSP"] if fresh else None, v_ego=self.v_ego)
    # Our own nav pulse keeps its turn through an aged-out phone sample: that sample is the pulse's last valid maneuver.
    same_turn = bool((m.valid or (pulse and m.stale)) and m.turn == (LEFT if side == "Left" else RIGHT))
    dist_valid = bool(m.valid and m.distance_m is not None)
    return TurnNav(pulse, same_turn, dist_valid, bool(same_turn and dist_valid and m.distance_m <= MANUAL_TURN_APPROACH_M))

  def publish(self, state_sp, now_ns: int, nav_owned: bool = False, nav_turn_signal_pulse: bool = False,
              sm_now_ns: int | None = None) -> None:
    """now_ns: can clock for CH frames; sm_now_ns: SubMaster clock for navStateSP (defaults to now_ns)."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    gate = state_sp.teslaLaneGate
    ns = self._gate_ns(now_ns)
    gate.laneStatusFresh, gate.laneStatusSeen = ns.laneStatusFresh, ns.laneStatusSeen
    gate.laneStatus = self.lane_status
    gate.requestStatus = self.request_status
    gate.autoLaneStatusFresh = ns.autoLaneStatusFresh
    gate.autoLaneStatus = self.auto_lane_status
    gate.disabledChecksMask = ns.disabledChecksMask
    gate.navOwned = nav_owned
    gate.chEnabled = self.enabled
    gate.rejectedFrames = self.rejected_frames & 0xFFFFFFFF
    self._publish_diagnostics(gate, now_ns)
    gate.nearSideTargetLeft, gate.nearSideTargetRight = ns.nearSideTargetLeft, ns.nearSideTargetRight
    gate.blindSpotClearLeft, gate.blindSpotClearRight = ns.blindSpotClearLeft, ns.blindSpotClearRight
    gate.blindSpotLevelLeft, gate.blindSpotLevelRight = ns.blindSpotLevelLeft, ns.blindSpotLevelRight
    nav_turn_signal = nav_owned and nav_turn_signal_pulse
    for side in ("Left", "Right"):
      v = side_verdict(ns, side)
      setattr(gate, f"sideLevel{side}", int(v.level))
      setattr(gate, f"recentlyObstructed{side}", v.recently_obstructed)
      setattr(state_sp, f"laneChange{side}Allowed", is_allowed(Action.DRIVER_LANE_CHANGE, v))
      setattr(state_sp, f"laneChange{side}Obstacle", not is_allowed(Action.ABORT, v))
      setattr(state_sp, f"laneTurn{side}Blocked", not is_allowed(Action.MANUAL_TURN, v, self._turn_nav(side, sm_now_ns, nav_turn_signal)))

  def snapshot(self, now_ns: int, cs_levels: tuple = (None, None), cs_blindspot: tuple = (False, False)) -> SimpleNamespace:
    """The decoded teslaLaneGate fields the turn-signal arbiter and auto-overtake read, built on the card thread without a
    carStateSP message. cs_blindspot: CarState leftBlindspot / rightBlindspot, only for the recent-obstruction latch."""
    gate = self._gate_ns(now_ns, cs_levels)
    road, road_fresh = self._diagnostic(ROAD_ADDRESS, now_ns)
    matched = road_fresh and bool(road.raw["UI_gpsRoadMatch"]) and 1 <= road.raw["UI_roadClass"] <= 6
    gate.ordinaryRoad = not road.raw["UI_controlledAccess"] if matched else None
    gate.carLogMux4Ns = self._stamp((CAR_LOG_ADDRESS, 4))
    self._publish_diagnostics(gate, now_ns)
    if self.enabled:
      self.recent.update(now_ns, (gate.blindSpotWarnLeft or cs_blindspot[0], gate.blindSpotWarnRight or cs_blindspot[1]),
                         gate.carLogMux4Fresh, gate.carLogMux4Ns, (gate.leftLaneTargetDx, gate.rightLaneTargetDx))
      for side in ("Left", "Right"):
        setattr(gate, f"recentBlind{side}", self.recent.blind(side, now_ns))
        setattr(gate, f"recentNear{side}", self.recent.near(side, now_ns))
    return gate

  def _publish_diagnostics(self, gate, now_ns: int) -> None:
    """Stale values stay readable next to their fresh flags. 0x247 extras share laneStatusFresh."""
    visual = self._values(VISUAL_DEBUG_ADDRESS)
    gate.visualDebugFresh = self._diagnostic(VISUAL_DEBUG_ADDRESS, now_ns)[1]
    gate.plannerState, gate.offsetSide = visual["DAS_plannerState"], visual["DAS_offsetSide"]
    lane = self._values(LANE_ADDRESS)
    gate.alcInternalState, gate.behaviorReport = lane["alcInternalState"], lane["behaviorReport"]
    targets_frame, gate.carLogMux4Fresh = self._diagnostic((CAR_LOG_ADDRESS, 4), now_ns)
    gate.carLogMux4MonoTime = self._stamp((CAR_LOG_ADDRESS, 4))  # can logMonoTime (CLOCK_BOOTTIME)
    targets = (targets_frame or ZERO_FRAMES[(CAR_LOG_ADDRESS, 4)])
    gate.leftLaneTargetDx, gate.rightLaneTargetDx = targets.values["leftLaneTargetDx"], targets.values["rightLaneTargetDx"]  # 0 = NO_TARGET
    gate.leadTargetDx, gate.secondLeadTargetDx = targets.values["leadTargetDx"], targets.values["secondLeadTargetDx"]
    gate.leadTargetVxRelValid = targets.raw["leadTargetDx"] > 0 and targets.raw["leadTargetVxRel"] > 0
    gate.leadTargetVxRel = targets.values["leadTargetVxRel"] if gate.leadTargetVxRelValid else 0.0
    alc = self._values((CAR_LOG_ADDRESS, 0))
    gate.carLogMux0Fresh = self._diagnostic((CAR_LOG_ADDRESS, 0), now_ns)[1]
    gate.carLogAlcAbortReason, gate.carLogAlcState = alc["alcAbortReason"], alc["alcState"]
    status2, gate.status2Fresh = self._diagnostic(STATUS2_ADDRESS, now_ns)
    gate.ppOffsetDesiredM = status2.values["DAS_ppOffsetDesiredRamp"] if status2 is not None else 0.0
    self._publish_lanes(gate, now_ns)
    self._publish_gps(gate, now_ns)

  def _publish_lanes(self, gate, now_ns: int) -> None:
    lanes, gate.lanesFresh = self._diagnostic(LANES_ADDRESS, now_ns)
    if lanes is not None:
      v = lanes.values
      gate.leftLaneExists, gate.rightLaneExists = bool(v["DAS_leftLaneExists"]), bool(v["DAS_rightLaneExists"])
      gate.virtualLaneWidth = v["DAS_virtualLaneWidth"]
      gate.virtualLaneViewRange = v["DAS_virtualLaneViewRange"]
      gate.virtualLaneC0 = v["DAS_virtualLaneC0"]
      gate.leftLineUsage, gate.rightLineUsage = v["DAS_leftLineUsage"], v["DAS_rightLineUsage"]
      gate.leftFork, gate.rightFork = v["DAS_leftFork"], v["DAS_rightFork"]

  def _publish_gps(self, gate, now_ns: int) -> None:
    gate.gpsPositionAgeMs = self._age_ms(GPS_POSITION_ADDRESS, now_ns)
    gate.gpsPositionSeq = self.gps_position_seq & 0xFFFFFFFF
    gate.gpsPositionMonoTime = self._stamp(GPS_POSITION_ADDRESS)  # can logMonoTime (CLOCK_BOOTTIME)
    gate.gpsMotionAgeMs = self._age_ms(GPS_MOTION_ADDRESS, now_ns)
    position_frame, position_fresh = self._diagnostic(GPS_POSITION_ADDRESS, now_ns)
    position = position_frame or ZERO_FRAMES[GPS_POSITION_ADDRESS]
    gate.gpsLatitude, gate.gpsLongitude = position.values["latitude"], position.values["longitude"]
    gate.gpsAccuracyM = position.values["accuracy"]
    gate.gpsPositionValid = (position_fresh and position.raw["accuracy"] != 127 and bool(position.raw["latitude"] or position.raw["longitude"])
                             and abs(gate.gpsLatitude) <= 90 and abs(gate.gpsLongitude) <= 180)

    motion_frame, motion_fresh = self._diagnostic(GPS_MOTION_ADDRESS, now_ns)
    motion = motion_frame or ZERO_FRAMES[GPS_MOTION_ADDRESS]
    gate.gpsHeadingDeg = motion.values["UI_gpsVehicleHeading"]
    gate.gpsSpeedKph = motion.values["UI_gpsVehicleSpeed"]
    gate.gpsHdop = motion.values["UI_gpsHDOP"]
    gate.gpsMotionValid = motion_fresh and not motion.raw["UI_gpsNmeaMIA"] and gate.gpsHeadingDeg < 360
