"""Navigation-route lane protection for self-initiated (auto-overtake) lane changes.

Near an upcoming navigation junction both sides are blocked; on a longer turn approach the side away from the turn is
forbidden so an overtake never leaves the lane the route needs. The navStateSP distance is dead-reckoned through brief
nav dropouts or reroutes by DistanceLatch, and a straight / continue / invalid maneuver clears it at once.
"""
from dataclasses import dataclass
import math

from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import nav_state_fresh
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import (ROUTE_ALL_JUNCTIONS, ROUTE_LEFT,  # noqa: F401  (re-exported)
                                                                        ROUTE_NEUTRAL_JUNCTION, ROUTE_RIGHT)

INVALID_DISTANCE = 0xFFFFFFFF
ROUTE_LATCH_MAX_AGE_NS = 15_000_000_000
ROUTE_LATCH_CLEAR_PAST_M = -30.0
ROUTE_ZONE_MAX_M = 300.0  # navigation junction restrictions start no farther out than this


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
class RouteLaneDecision:
  block_both: bool = False
  forbidden_dir: int = 0  # 0, LEFT or RIGHT
  in_turn_approach: bool = False


CLEAR_DECISION = RouteLaneDecision()


def _zones(v_ego: float) -> tuple[float, float]:
  v = max(v_ego, 0.0) if math.isfinite(v_ego) else 0.0
  return min(ROUTE_ZONE_MAX_M, max(150.0, 10.0 * v)), ROUTE_ZONE_MAX_M


class RouteLanePolicy:
  def __init__(self):
    self.latch = DistanceLatch()
    self.maneuver = 0
    self.forbidden_dir = 0

  def reset(self) -> None:
    self.latch.reset()
    self.maneuver = self.forbidden_dir = 0

  def _from_latch(self, v_ego: float, now_ns: int) -> RouteLaneDecision:
    if not self.latch.step(v_ego, now_ns, max_age_ns=ROUTE_LATCH_MAX_AGE_NS, clear_past_m=ROUTE_LATCH_CLEAR_PAST_M):
      self.maneuver = self.forbidden_dir = 0
      return CLEAR_DECISION
    near_zone_m, dir_zone_m = _zones(v_ego)
    remaining = self.latch.remaining_m  # stays <= near_zone_m while ego traverses the junction (-30 m < remaining <= 0)
    in_turn_approach = bool(self.forbidden_dir != 0 and remaining <= dir_zone_m)
    return RouteLaneDecision(block_both=bool(remaining <= near_zone_m),
                             forbidden_dir=self.forbidden_dir if in_turn_approach else 0,
                             in_turn_approach=in_turn_approach)

  def update(self, sm, v_ego: float, now_ns: int, sm_now_ns: int | None = None,
             prefer_log_time: bool = False) -> RouteLaneDecision:
    """now_ns: clock for dead reckoning; sm_now_ns: SubMaster clock for navStateSP freshness (defaults to now_ns)."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    valid_map = getattr(sm, 'valid', None)
    if not isinstance(valid_map, dict) or 'navStateSP' not in valid_map or not nav_state_fresh(sm, sm_now_ns, prefer_log_time):
      return self._from_latch(v_ego, now_ns)
    nav = sm['navStateSP']
    if nav.rerouting:
      return self._from_latch(v_ego, now_ns)  # brief reroute: keep the latched junction
    status = str(getattr(nav.navState, 'status', ''))
    if status in ('arrived', 'idle', 'mapMissing', 'fault') or not (nav.phoneLocationOk and nav.routeOk and nav.hasNavState):
      self.reset()
      return CLEAR_DECISION
    maneuver = int(nav.navState.maneuverType)
    dist = int(nav.navState.distanceToManeuverM)
    if dist >= INVALID_DISTANCE or maneuver not in ROUTE_ALL_JUNCTIONS:
      self.reset()  # straight / continue / invalid clears an old turn latch
      return CLEAR_DECISION
    near_zone_m, dir_zone_m = _zones(v_ego)
    forbidden_dir = RIGHT if maneuver in ROUTE_LEFT else LEFT if maneuver in ROUTE_RIGHT else 0
    in_turn_approach = bool(forbidden_dir != 0 and dist <= dir_zone_m)
    block_both = bool(dist <= near_zone_m)
    if block_both or in_turn_approach:
      log_time = int(sm.logMonoTime.get('navStateSP', 0) or 0)
      frame_idx = int(getattr(nav, 'frameIndex', 0) or 0)
      recv_ns = int(round(float(getattr(sm, 'recv_time', {}).get('navStateSP', 0.0) or 0.0) * 1e9))
      sample_id = (log_time, frame_idx, recv_ns) if (log_time or frame_idx or recv_ns) else None
      if sample_id is not None and sample_id == self.latch.last_sample_id:
        return self._from_latch(v_ego, now_ns)
      self.latch.observe(dist, now_ns, sample_id=sample_id, v_ego=v_ego,
                         max_age_ns=ROUTE_LATCH_MAX_AGE_NS, clear_past_m=ROUTE_LATCH_CLEAR_PAST_M)
      self.maneuver, self.forbidden_dir = maneuver, forbidden_dir
    else:
      self.reset()
    return RouteLaneDecision(block_both=block_both, forbidden_dir=forbidden_dir if in_turn_approach else 0,
                             in_turn_approach=in_turn_approach)
