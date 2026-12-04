"""Debounce independent map observations and spend a single adjacent-lane request."""
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import JUNCTION_MATCH_M
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import read_maneuver

ADVANCE_MAX_GAP_NS = 2_000_000_000  # dead-reckon across arbiter gaps up to this long (a CH pulse skips advance() for 350 ms)
ROUTE_ADVICE_MIN_SPEED = 20 / 3.6  # advice lane changes from 20 km/h, the auto-overtake floor


class RouteAdviceLatch:
  def __init__(self):
    self.key = self.spent = self.paused = None
    self.candidate = 0
    self.first = self.latest = 0
    self.remaining = None
    self.clock = None
    self.last_distance = None
    self.last_junction = self.locked_junction = None  # NavManeuver.junction_m: last seen, and of the locked junction

  def advance(self, now, speed, nav, advice):
    if self.clock is not None and 0 <= now - self.clock <= ADVANCE_MAX_GAP_NS:
      travelled = max(speed, 0.0) * (now - self.clock) / 1e9
      if self.remaining is not None:
        self.remaining -= travelled
      if self.last_distance is not None:
        self.last_distance -= travelled  # dead-reckon the last maneuver distance through a nav or advice gap
    else:
      self.last_distance = None
    self.clock = now
    m = read_maneuver(nav, v_ego=speed)
    if advice is None or not 0 <= now-advice.sampleMonoTime < 1_500_000_000 or not m.valid or m.distance_m is None:
      return
    distance = m.distance_m
    self.last_distance, self.last_junction = distance, m.junction_m
    locked = self.paused or (self.spent[0] if self.spent else None)
    if locked and self.remaining is None and advice.pathId == locked[0]:
      # Locked with no distance at all: count from the locked route's next sample. A new route's maneuver is another junction
      # and could end the veto early, so such a lock waits (fail-safe: no advice) rather than guess.
      self.remaining = distance
      self.locked_junction = m.junction_m
    if locked and self.locked_junction is not None and m.junction_m is not None:
      # Route identity: the same junction_m is the locked junction still ahead; a later one on the same path is passage.
      if abs(m.junction_m - self.locked_junction) <= JUNCTION_MATCH_M:
        return
      if advice.pathId == locked[0] and m.junction_m < self.locked_junction:
        self._release()
        return
    # Past the locked maneuver, the next segment of the same path or a new path (reroute / new route) proves passage.
    if (locked and self.remaining is not None and self.remaining < -30 and distance > 30 and
        (advice.pathId != locked[0] or advice.segment > locked[2])):
      self._release()

  def _release(self):
    self.spent = self.paused = self.remaining = self.locked_junction = None
    self.candidate = 0

  def cancel(self):
    if self.key is not None and (self.candidate or self.spent):
      if not self.spent:
        self.locked_junction = self.last_junction  # a new lock: this junction (a spent tap locked it already)
      self.paused = self.spent[0] if self.spent else self.key
      if self.remaining is None:
        self.remaining = self.last_distance
    self.candidate = 0

  def spend(self, now):
    self.spent_at = now
    self.spent = (self.key, self.candidate)
    self.remaining = self.last_distance
    self.locked_junction = self.last_junction

  def observe(self, advice, now):
    if advice is None or not 0 <= now - advice.sampleMonoTime < 1_500_000_000:
      self.candidate = 0
      return 0
    key = (advice.pathId, advice.groupId, advice.segment, advice.link)
    if min(advice.segment, advice.link) < 0 or advice.pathId <= 0 or advice.groupId < -1:  # group -1: ordinary road
      self.candidate = 0
      return 0
    if key != self.key:
      self.key = key
      self.candidate = 0
    if self.spent and advice.confirmedCrossing == self.spent[1] and self.spent[0] == key and self.spent_at < advice.crossingMonoTime <= now:
      self.spent = self.locked_junction = None
      self.candidate = 0
    if self.paused is not None or self.spent is not None and self.spent[0] != key:
      # An advice link can change inside the same junction. Require the independent junction
      # tracker to prove passage before dropping a driver's veto or an unconfirmed tap.
      self.candidate = 0
      return 0
    direction = advice.direction
    if self.spent or direction not in (-1, 1):
      self.candidate = 0
      return 0
    stamp = advice.sampleMonoTime
    if self.candidate != direction or stamp < self.latest or stamp - self.latest > 1_500_000_000:
      self.candidate, self.first = direction, stamp
    self.latest = stamp
    return direction if stamp - self.first >= 750_000_000 else 0
