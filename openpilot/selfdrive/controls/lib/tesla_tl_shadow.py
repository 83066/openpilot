"""Shadow-only Tesla traffic-light analysis. Pure logic: no CAN, publisher, actuator or file IO.

Ideas adapted from sunnypilot dev-sp-chcan traffic_control (MIT, (c) comma.ai and contributors) and
re-implemented for this car's 0x25D (bus 2) stream:
  1. full 0x25D field decode
  2. stop-line tracking in an ego "station" frame with jump rejection and next-control-point detection
  3. stop distance with measured aEgo, actuator delay and a jerk-limited brake build-up
  4. one stop session id per intersection approach
  5. flashing-green detection from GREEN/OFF alternation (NONE is "no light", never "off")
Nothing here commands the car. Results are for logs and offline replay until each part is validated.
"""
from __future__ import annotations

import math

# ---- 1. 0x25D decode --------------------------------------------------------------------------------------------

TRAFFIC_CONTROL_ADDRESS = 0x25D
DIST_SNA = 255
DIST_FAR_M = 240   # route 000000cf: 245..254 m appear as "far / not yet measured" placeholders, never real geometry
LIGHT_NONE, LIGHT_RED, LIGHT_GREEN, LIGHT_YELLOW, LIGHT_OFF, LIGHT_WHITE, LIGHT_OTHER = range(7)
LIGHT_NAMES = ("NONE", "RED", "GREEN", "YELLOW", "OFF", "WHITE", "OTHER", "7")
CTYPE_STOP_SIGN, CTYPE_TRAFFIC_LIGHT = 2, 3
SOURCE_NAMES = ("NONE", "MAP", "VISION", "MAP_AND_VISION")
SM_CONTINUING = 6

# (name, start bit, length), Intel byte order. Same bits as tesla_modely_hw4_perception APP_trafficControl and
# tesla_model3_party DAS_road (whose 0.5 m distance scale is wrong for this car: 1 m per count).
FIELDS_25D = (
  ("feature", 0, 2), ("sm", 2, 3), ("source", 9, 2), ("ctype", 11, 5), ("dist", 16, 8), ("light", 24, 3),
  ("continuation", 27, 4), ("confirmation", 31, 2), ("warn_suppress", 33, 5), ("unavailable", 38, 4),
  ("v_light", 42, 1), ("v_sign", 43, 1), ("v_road_marking", 44, 1), ("v_line", 45, 1),
)


def decode_25d(payload: bytes) -> dict | None:
  if len(payload) < 6:
    return None
  raw = int.from_bytes(payload[:8].ljust(8, b"\0"), "little")
  return {name: (raw >> start) & ((1 << length) - 1) for name, start, length in FIELDS_25D}


# ---- 3. stopping distance ---------------------------------------------------------------------------------------

def required_stop_distance(v: float, a: float, delay: float, brake: float, jerk: float) -> float:
  """Distance to standstill: hold the measured accel `a` for `delay`, ramp at `jerk` to -`brake`, then hold it.

  A positive `a` (still accelerating) lengthens the stop; strong braking already under way can end it during the
  delay. Inputs are magnitudes for brake/jerk. Returns inf for non-finite input.
  """
  if not all(math.isfinite(x) for x in (v, a, delay, brake, jerk)):
    return math.inf
  v, delay = max(v, 0.0), max(delay, 0.0)
  brake, jerk = max(brake, 0.1), max(jerk, 0.1)
  a = max(a, -brake)
  if v <= 0.0:
    return 0.0
  t = min(delay, v / -a) if a < 0.0 else delay
  dist = max(0.0, v * t + 0.5 * a * t * t)
  v = max(0.0, v + a * t)
  if v <= 0.0:
    return dist
  # jerk-limited ramp a -> -brake, or standstill during the ramp (positive root of v + a t - j t^2 / 2 = 0)
  t = min((a + brake) / jerk, (a + math.sqrt(a * a + 2.0 * jerk * v)) / jerk)
  dist += max(0.0, v * t + 0.5 * a * t * t - jerk * t ** 3 / 6.0)
  v = max(0.0, v + a * t - 0.5 * jerk * t * t)
  return dist + v * v / (2.0 * brake)


# ---- 2. stop-line tracking --------------------------------------------------------------------------------------

SAME_APPROACH_GATE_MIN_M = 15.0     # innovation beyond max(15 m, 30 % of d) is not the same stop line
SAME_APPROACH_GATE_RATIO = 0.30
PASSED_MARGIN_M = 3.0               # a new distance seen after passing the tracked line by this much is the next one
REPLACE_CONFIRM_S = 1.0             # an out-of-gate distance must persist this long before it replaces the track
REPLACE_AGREE_M = 6.0               # ...with consecutive samples agreeing (after ego travel) within this
TRACK_STALE_S = 2.0                 # no distance this long -> next sample starts a new track


def _gain(d: float) -> float:
  # trust CAN more near the line where it is sharper and sparse (2 Hz)
  points = ((0.0, 0.90), (20.0, 0.80), (50.0, 0.55), (200.0, 0.30))
  for (x0, y0), (x1, y1) in zip(points, points[1:], strict=False):
    if d <= x1:
      return y0 + (y1 - y0) * (max(d, x0) - x0) / (x1 - x0)
  return points[-1][1]


class StopLineTracker:
  """Keeps the stop line as an absolute station (ego odometry + CAN distance) so 2 Hz CAN noise, single-frame
  jumps and a switch to the next intersection can be told apart from real geometry."""

  def __init__(self):
    self.ego = 0.0            # ego station, m travelled
    self.track_id = 0
    self.station = None       # fused stop-line station
    self.last_t = None        # last accepted distance time
    self.last_ego = 0.0       # ego station at last accepted distance
    self.pending = None       # (first_t, station, last_t) of an out-of-gate replacement candidate
    self.innovation = 0.0

  def advance(self, ds: float) -> None:
    self.ego += max(ds, 0.0)

  @property
  def remaining(self) -> float | None:
    return None if self.station is None else self.station - self.ego

  def _start(self, t: float, d: float, event: str) -> str:
    self.track_id += 1
    self.station, self.last_t, self.last_ego, self.pending, self.innovation = self.ego + d, t, self.ego, None, 0.0
    return event

  def observe(self, t: float, d: float) -> str:
    """Feed one CAN distance (m). Returns: new | fuse | jump_rejected | replaced | next_point."""
    if self.station is None or self.last_t is None or t - self.last_t > TRACK_STALE_S:
      return self._start(t, d, "new")
    predicted = self.station - self.ego
    if predicted < -PASSED_MARGIN_M and d > predicted + PASSED_MARGIN_M:
      return self._start(t, d, "next_point")
    self.innovation = d - predicted
    gate = max(SAME_APPROACH_GATE_MIN_M, SAME_APPROACH_GATE_RATIO * max(d, predicted, 0.0))
    if abs(self.innovation) > gate:
      sample = self.ego + d
      if self.pending is None or abs(sample - self.pending[1]) > REPLACE_AGREE_M:
        self.pending = (t, sample, t)
        return "jump_rejected"
      self.pending = (self.pending[0], sample, t)
      if t - self.pending[0] >= REPLACE_CONFIRM_S:
        return self._start(t, d, "replaced")
      return "jump_rejected"
    self.pending = None
    travel = self.ego - self.last_ego
    limit = max(2.0 if d <= 20.0 else 1.0, 0.8 * travel + 0.5)
    correction = max(-limit, min(limit, _gain(d) * self.innovation))
    self.station = self.ego + max(0.0, predicted + correction)
    self.last_t, self.last_ego = t, self.ego
    return "fuse"


# ---- 5. flashing green ------------------------------------------------------------------------------------------

# China: a green about to end flashes about 0.5 s on / 0.5 s off for 3 s, then yellow. This car's 0x25D reports the dark
# half as NONE (sometimes with the control point dropped for a frame or two) or, less often, explicit OFF. A plain
# detection dropout looks the same for one cycle, so confirmation needs two complete flash-sized cycles: green phases
# 0.3-0.8 s between dark phases 0.25-0.75 s, confirmed on the third green->dark edge. Tuned on ten drives (c7-d3,
# 2026-12): all 4 real flashes found 0.9-4.1 s before the yellow, no false alarm (one cycle alone gave 7-13).
FLASH_GREEN_MIN_S = 0.3
FLASH_GREEN_MAX_S = 0.8
FLASH_DARK_MIN_S = 0.25
FLASH_DARK_MAX_S = 0.75
FLASH_EDGES = 3
FLASH_FIRST_GREEN_MIN_S = 0.15
FLASH_STALE_S = 0.75


class FlashDetector:
  """Flashing-green detector over CAN frame times only. GREEN is lit; NONE and OFF are dark; any other light, a frame
  gap or a track change resets it."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.color = None   # 'G' or 'D'
    self.since = self.last = 0.0
    self.edges = 0      # green->dark edges in a row whose phases had flash timing
    self.track = None

  def observe(self, t: float, light: int, track_id: int) -> bool:
    c = 'G' if light == LIGHT_GREEN else ('D' if light in (LIGHT_NONE, LIGHT_OFF) else None)
    if c is None or (self.track is not None and track_id != self.track) or (self.last and t - self.last > FLASH_STALE_S):
      self.reset()
      if c is None:
        return False
    if t <= self.last:
      return False
    self.track = track_id
    confirmed = False
    held = t - self.since
    if c != self.color:
      if self.color == 'D' and not FLASH_DARK_MIN_S <= held <= FLASH_DARK_MAX_S:
        self.edges = 0
      elif self.color == 'G' and c == 'D':
        if self.edges == 0:
          self.edges = 1 if held >= FLASH_FIRST_GREEN_MIN_S else 0  # the green before the flash may be long
        elif FLASH_GREEN_MIN_S <= held <= FLASH_GREEN_MAX_S:
          self.edges += 1
          confirmed = self.edges >= FLASH_EDGES
        else:
          self.edges = 1
      self.color, self.since = c, t
    elif c == 'D' and held > FLASH_DARK_MAX_S:
      self.edges = 0  # a long dark is lost detection, not a flash
    self.last = t
    return confirmed


# ---- 4. stop sessions -------------------------------------------------------------------------------------------

RED_CONFIRM_S = 0.25
GREEN_RELEASE_S = 1.0     # stable green this long ends the stop (a short green flicker keeps the same session)
EVIDENCE_LOST_S = 2.0     # no RED/YELLOW and no GREEN this long while moving -> session ends as signal_lost
STOPPED_V = 0.1
MOVING_V = 0.5


class StopSession:
  def __init__(self, sid: int, t: float, light: int, raw: float, fused: float, v: float, a: float, need: float):
    self.id, self.t0, self.first_light = sid, t, LIGHT_NAMES[light]
    self.first_raw, self.first_fused, self.v0, self.a0 = raw, fused, v, a
    self.need0 = need
    self.margin0 = fused - need
    self.req_decel0 = v * v / (2.0 * max(fused, 0.5))
    self.min_a = a
    self.flips = 0
    self.jumps = 0
    self.light = light
    self.stopped_t = self.green_t = self.go_t = None
    self.stop_margin = None
    self.flash = False
    self.end_t = None
    self.end = None

  def summary(self) -> dict:
    r = lambda x, n=2: None if x is None else round(x, n)  # noqa: E731
    return dict(id=self.id, t=r(self.t0), first_light=self.first_light, v0_kph=r(self.v0 * 3.6, 1), a0=r(self.a0),
                first_raw_m=r(self.first_raw, 1), first_fused_m=r(self.first_fused, 1), need_m=r(self.need0, 1),
                margin_m=r(self.margin0, 1), req_decel=r(self.req_decel0), min_a=r(self.min_a), flips=self.flips,
                jumps=self.jumps, flash=self.flash, stopped_after_s=r(None if self.stopped_t is None else self.stopped_t - self.t0, 1),
                stop_margin_m=r(self.stop_margin, 1),
                wait_s=r(None if self.green_t is None or self.stopped_t is None else self.green_t - self.stopped_t, 1),
                launch_delay_s=r(None if self.go_t is None or self.green_t is None else self.go_t - self.green_t),
                end=self.end, end_t=r(self.end_t))


class TrafficShadow:
  """Feeds motion and 0x25D frames through the tracker, flash detector and session logic."""

  def __init__(self, brake: float = 2.8, jerk: float = 2.8, delay: float = 0.25):
    self.brake, self.jerk, self.delay = brake, jerk, delay
    self.tracker = StopLineTracker()
    self.flash = FlashDetector()
    self.session_seq = 0
    self.session: StopSession | None = None
    self.closed: list[StopSession] = []
    self.t = None
    self.v = self.a = 0.0
    self.red_since = self.green_since = self.evidence_t = None
    self.light = LIGHT_NONE
    self.counts = {}

  def motion(self, t: float, v: float, a: float) -> None:
    if self.t is not None and t > self.t:
      self.tracker.advance(0.5 * (self.v + max(v, 0.0)) * (t - self.t))
    self.t, self.v, self.a = t, max(v, 0.0), a
    s = self.session
    if s is None:
      return
    s.min_a = min(s.min_a, a)
    if s.stopped_t is None and self.v < STOPPED_V:
      s.stopped_t = t
      s.stop_margin = self.tracker.remaining
    if s.green_t is not None and s.go_t is None and self.v > MOVING_V:
      s.go_t = t
    rem = self.tracker.remaining
    if rem is not None and rem < -PASSED_MARGIN_M and self.v > MOVING_V and s.green_t is None:
      self._close(t, "passed_line")
    elif self.evidence_t is not None and t - self.evidence_t > EVIDENCE_LOST_S and self.v > MOVING_V:
      self._close(t, "signal_lost")

  def _close(self, t: float, why: str) -> None:
    if self.session is not None:
      self.session.end, self.session.end_t = why, t
      self.closed.append(self.session)
    self.session = None
    self.red_since = self.green_since = None

  def frame(self, t: float, f: dict) -> dict:
    """One decoded 0x25D frame at CAN time t (after motion() for the same instant). Returns a shadow row."""
    light, dist, ctype = f["light"], f["dist"], f["ctype"]
    self.counts[LIGHT_NAMES[light]] = self.counts.get(LIGHT_NAMES[light], 0) + 1
    event = None
    if dist < DIST_FAR_M and ctype in (CTYPE_STOP_SIGN, CTYPE_TRAFFIC_LIGHT):
      event = self.tracker.observe(t, float(dist))
    s = self.session
    if s is not None and event == "next_point":
      self._close(t, event)
      s = None
    if s is not None and event in ("jump_rejected", "replaced", "new"):
      # Same approach until we pass the line: a re-measured line (or a short gap) keeps the session id
      s.jumps += 1
    flash = self.flash.observe(t, light, self.tracker.track_id)
    stop_color = light in (LIGHT_RED, LIGHT_YELLOW) or flash
    if stop_color:
      self.evidence_t = t
      self.green_since = None
      self.red_since = self.red_since if self.red_since is not None else t
    elif light == LIGHT_GREEN:
      self.evidence_t = t
      self.red_since = None
      self.green_since = self.green_since if self.green_since is not None else t
    else:
      self.red_since = None
    rem = self.tracker.remaining
    need = required_stop_distance(self.v, self.a, self.delay, self.brake, self.jerk)
    if s is None and stop_color and rem is not None and rem >= 0.0 and (flash or t - self.red_since >= RED_CONFIRM_S - 1e-6):
      self.session_seq += 1
      s = self.session = StopSession(self.session_seq, t, light if not flash else LIGHT_GREEN, float(dist), rem,
                                     self.v, self.a, need)
      s.flash = flash
    if s is not None:
      if light != s.light and light in (LIGHT_RED, LIGHT_GREEN, LIGHT_YELLOW, LIGHT_OFF, LIGHT_NONE):
        s.flips += 1
        s.light = light
      if light == LIGHT_GREEN and self.green_since is not None and t - self.green_since >= GREEN_RELEASE_S and s.green_t is None:
        s.green_t = self.green_since
      if s.green_t is not None and s.go_t is not None:
        self._close(t, "green_go")
      elif s.green_t is not None and s.stopped_t is None and self.v > MOVING_V:
        self._close(t, "green_release")
    return dict(t=t, light=LIGHT_NAMES[light], raw=dist, fused=None if rem is None else round(rem, 2),
                innovation=round(self.tracker.innovation, 2), track=self.tracker.track_id, event=event, flash=flash,
                session=self.session.id if self.session else 0, need_m=round(need, 2) if math.isfinite(need) else None,
                margin_m=None if rem is None or not math.isfinite(need) else round(rem - need, 2))

  def finish(self) -> list[dict]:
    if self.session is not None:
      self._close(self.t or 0.0, "end_of_log")
    return [s.summary() for s in self.closed]
