"""Debounce independent map observations and spend a single adjacent-lane request."""


class RouteAdviceLatch:
  def __init__(self):
    self.key = self.spent = self.paused = None
    self.candidate = 0
    self.first = self.latest = 0
    self.remaining = None
    self.clock = None
    self.last_distance = None

  def advance(self, now, speed, nav, advice):
    if self.clock is not None and self.remaining is not None and 0 <= now - self.clock <= 250_000_000:
      self.remaining -= max(speed, 0.0) * (now - self.clock) / 1e9
    self.clock = now
    self.last_distance = None
    if (nav is None or advice is None or not 0 <= now-advice.sampleMonoTime < 1_500_000_000 or
        not (nav.hasNavState and nav.phoneLocationOk and nav.routeOk and nav.navState.onRoute) or nav.rerouting or nav.navState.navigationFed):
      return
    distance = nav.navState.distanceToManeuverM
    if distance == 0xFFFFFFFF:
      return
    self.last_distance = distance
    locked = self.paused or (self.spent[0] if self.spent else None)
    if locked and self.remaining is not None and self.remaining < -30 and distance > 30 and advice.pathId == locked[0] and advice.segment > locked[2]:
      self.spent = self.paused = self.remaining = None
      self.candidate = 0

  def cancel(self):
    if self.key is not None and (self.candidate or self.spent):
      self.paused = self.spent[0] if self.spent else self.key
      if self.remaining is None:
        self.remaining = self.last_distance
    self.candidate = 0

  def spend(self, now):
    self.spent_at = now
    self.spent = (self.key, self.candidate)
    self.remaining = self.last_distance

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
      self.spent = None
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
