"""One reader of the phone navigation maneuver (navStateSP) for every process: a pure NavManeuverTracker, no SubMaster.

The caller passes the navStateSP reader (or None) and whether it is fresh; the answer is one immutable NavManeuver. Each
consumer names the validity rule it needs (NAV_RULE_*) so a looser reader can say so. DistanceLatch dead-reckons a
distance through brief dropouts and lives here so the nav readers and route_lane_policy share it."""
from dataclasses import dataclass, replace
import math

from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import TURN_LEFT, TURN_RIGHT

LEFT, RIGHT = -1, 1
INVALID_DISTANCE = 0xFFFFFFFF
INVALID_MANEUVER = 255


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
class NavRule:
  """Which navStateSP facts make a maneuver usable. max_age_ms: ageMs must be below it (0xFFFE saturated and 0xFFFF
  unknown are older than any limit)."""
  phone_ok: bool = True
  route_ok: bool = True
  has_state: bool = True
  no_reroute: bool = True
  on_route: bool = False
  max_age_ms: int | None = None


NAV_RULE_TURN = NavRule()                                  # TurnSignal, ch_lane_gate MANUAL_TURN
NAV_RULE_ON_ROUTE = replace(NAV_RULE_TURN, on_route=True)  # route advice, arbiter advice gates
NAV_RULE_POLICY = replace(NAV_RULE_TURN, no_reroute=False)  # route_lane_policy: a reroute keeps the latch (reads .rerouting)
NAV_RULE_BADGE = NavRule(route_ok=False, no_reroute=False)  # UI badge: phone position and a maneuver only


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


NO_MANEUVER = NavManeuver()


def read_maneuver(nav, rule: NavRule, *, fresh: bool = True, v_ego: float | None = None) -> NavManeuver:
  """nav: navStateSP reader or None; fresh: the caller's receive-time freshness verdict; v_ego (m/s): compensate the
  distance for ageMs. Unknown fields read as invalid, never raise."""
  if nav is None or not fresh:
    return NO_MANEUVER
  state = getattr(nav, 'navState', None)
  age_ms = int(getattr(state, 'ageMs', 0) or 0)
  on_route = bool(getattr(state, 'onRoute', False))
  rerouting = bool(getattr(nav, 'rerouting', False))
  valid = bool((getattr(nav, 'phoneLocationOk', False) or not rule.phone_ok) and (getattr(nav, 'routeOk', False) or not rule.route_ok) and
               (getattr(nav, 'hasNavState', False) or not rule.has_state) and not (rule.no_reroute and rerouting) and
               (on_route or not rule.on_route) and (rule.max_age_ms is None or age_ms < rule.max_age_ms))
  reported = getattr(state, 'distanceToManeuverM', INVALID_DISTANCE)
  reported_m = None if reported >= INVALID_DISTANCE else reported
  distance_m = reported_m
  if v_ego is not None and reported_m is not None:
    distance_m = max(0.0, reported_m - max(v_ego, 0.0) * age_ms / 1000.0)
  maneuver = getattr(state, 'maneuverType', INVALID_MANEUVER)
  return NavManeuver(valid, maneuver, LEFT if maneuver in TURN_LEFT else RIGHT if maneuver in TURN_RIGHT else 0,
                     distance_m, reported_m, on_route, rerouting, age_ms, str(getattr(state, 'status', '')))


class NavManeuverTracker:
  """A consumer's view of the phone maneuver: its rule plus the DistanceLatch it dead-reckons with."""

  def __init__(self, rule: NavRule):
    self.rule = rule
    self.latch = DistanceLatch()

  def update(self, nav, *, fresh: bool = True, v_ego: float | None = None) -> NavManeuver:
    return read_maneuver(nav, self.rule, fresh=fresh, v_ego=v_ego)
