"""One reader of the phone navigation maneuver (navStateSP) for every process: a pure NavManeuverTracker, no SubMaster.

The caller passes the navStateSP reader (or None), whether it is fresh and ego speed; the answer is one immutable
NavManeuver. Every maneuver consumer shares one validity rule and one age-compensated distance. Speed-limit-only readers
(speed_limit_resolver, the UI badge's limit) need no maneuver and keep their own looser rule. DistanceLatch dead-reckons a
distance through brief dropouts and lives here so route_lane_policy and the traffic-control latch share it."""
from dataclasses import dataclass
import math

from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import TURN_LEFT, TURN_RIGHT

LEFT, RIGHT = -1, 1
INVALID_DISTANCE = 0xFFFFFFFF
INVALID_MANEUVER = 255
NAV_MAX_AGE_MS = 2000  # bigmodeld drops navState this old (host_io.h); 0xFFFE saturated / 0xFFFF unknown are older


class DistanceLatch:
  """Last observed forward distance, dead-reckoned with ego speed through brief sensor / nav dropouts."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.remaining_m = 0.0
    self.last_seen_ns = 0
    self.last_update_ns = 0
    self.last_sample_id = None
    self.active = False

  def observe(self, distance_m: float, now_ns: int, *, sample_id=None, v_ego: float = 0.0,
              max_age_ns: int | None = None, clear_past_m: float = -30.0) -> bool:
    """Record a fresh distance reading. When sample_id repeats the previous cached sample, dead-reckon instead of
    resetting remaining_m and last_seen_ns so 100 Hz callers do not hold a stale distance frozen across its fresh window."""
    if sample_id is not None and sample_id == self.last_sample_id:
      if not self.active:
        return False
      if max_age_ns is not None:
        return self.step(v_ego, now_ns, max_age_ns=max_age_ns, clear_past_m=clear_past_m)
      return True
    self.remaining_m = float(distance_m)
    self.last_seen_ns = self.last_update_ns = now_ns
    self.last_sample_id = sample_id
    self.active = True
    return True

  def step(self, v_ego: float, now_ns: int, *, max_age_ns: int, clear_past_m: float = -30.0) -> bool:
    """Advance by ego travel; True while the latched point is still ahead of (or less than -clear_past_m behind) ego."""
    if not self.active:
      return False
    if now_ns < self.last_update_ns or now_ns - self.last_seen_ns > max_age_ns:
      self.active = False
      return False
    dt = min(max((now_ns - self.last_update_ns) / 1e9, 0.0), 1.0)
    speed = max(v_ego, 0.0) if math.isfinite(v_ego) else 0.0
    self.remaining_m -= speed * dt
    self.last_update_ns = now_ns
    if self.remaining_m <= clear_past_m:
      self.active = False
      return False
    return True


@dataclass(frozen=True)
class NavManeuver:
  valid: bool = False
  maneuver_type: int = INVALID_MANEUVER
  turn: int = 0                   # LEFT, RIGHT or 0 (not a left/right turn)
  distance_m: float | None = None  # None when unknown; v_ego given: reported minus travel during ageMs
  reported_m: float | None = None  # as the phone reported it
  on_route: bool = False
  rerouting: bool = False
  age_ms: int = 0
  status: str = ''
  stale: bool = False  # every rule but the age holds: navStateSP still flows, the phone maneuver aged out (ageMs >= NAV_MAX_AGE_MS)
  # routeRemainingM - distanceToManeuverM: the route left after this maneuver. Both shrink together as ego drives, so it stays
  # fixed for one physical junction until a reroute; None when either distance is invalid or inconsistent.
  junction_m: float | None = None


NO_MANEUVER = NavManeuver()


def read_maneuver(nav, *, v_ego: float, fresh: bool = True) -> NavManeuver:
  """nav: navStateSP reader or None; fresh: the caller's receive-time freshness verdict; v_ego (m/s) compensates the
  distance for the ageMs the phone took to send it (ageMs unknown / stale is an invalid maneuver, as in map_controller).
  Unknown fields read as invalid, never raise."""
  if nav is None or not fresh:
    return NO_MANEUVER
  state = getattr(nav, 'navState', None)
  age_ms = int(getattr(state, 'ageMs', 0) or 0)
  on_route = bool(getattr(state, 'onRoute', True))  # a stub without the field cannot say it is off route
  rerouting = bool(getattr(nav, 'rerouting', False))
  route_ok = bool(getattr(nav, 'phoneLocationOk', False) and getattr(nav, 'routeOk', False) and getattr(nav, 'hasNavState', False) and
                  not rerouting and on_route)
  valid, stale = route_ok and age_ms < NAV_MAX_AGE_MS, route_ok and age_ms >= NAV_MAX_AGE_MS
  reported = getattr(state, 'distanceToManeuverM', INVALID_DISTANCE)
  reported_m = None if reported >= INVALID_DISTANCE else reported
  speed = max(v_ego, 0.0) if math.isfinite(v_ego) else 0.0
  distance_m = None if reported_m is None else max(0.0, reported_m - speed * age_ms / 1000.0)
  remaining = getattr(state, 'routeRemainingM', INVALID_DISTANCE)
  # The route left always includes the way to the maneuver: a smaller (or default 0) routeRemainingM is no identity.
  junction_m = None if reported_m is None or not reported_m <= remaining < INVALID_DISTANCE else float(remaining - reported_m)
  maneuver = getattr(state, 'maneuverType', INVALID_MANEUVER)
  return NavManeuver(valid, maneuver, LEFT if maneuver in TURN_LEFT else RIGHT if maneuver in TURN_RIGHT else 0,
                     distance_m, reported_m, on_route, rerouting, age_ms, str(getattr(state, 'status', '')), stale, junction_m)


class NavManeuverTracker:
  """A consumer's view of the phone maneuver plus the DistanceLatch it dead-reckons with."""

  def __init__(self):
    self.latch = DistanceLatch()

  def update(self, nav, *, v_ego: float, fresh: bool = True) -> NavManeuver:
    return read_maneuver(nav, v_ego=v_ego, fresh=fresh)
