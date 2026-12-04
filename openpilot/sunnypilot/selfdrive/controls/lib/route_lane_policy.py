"""Navigation-route lane protection for self-initiated (auto-overtake) lane changes.

Near an upcoming navigation junction both sides are blocked; on a longer turn approach the side away from the turn is
forbidden so an overtake never leaves the lane the route needs. The navStateSP distance is dead-reckoned through brief
nav dropouts or reroutes by DistanceLatch, and a straight / continue / invalid maneuver clears it at once.
"""
from dataclasses import dataclass
import math

from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import nav_state_fresh
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import (DistanceLatch, INVALID_DISTANCE, LEFT,  # noqa: F401  (re-exported)
                                                                      NAV_MAX_AGE_MS, NavManeuverTracker, RIGHT)
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import (ROUTE_ALL_JUNCTIONS, ROUTE_LEFT,  # noqa: F401  (re-exported)
                                                                        ROUTE_NEUTRAL_JUNCTION, ROUTE_RIGHT)

ROUTE_LATCH_MAX_AGE_NS = 15_000_000_000
ROUTE_LATCH_CLEAR_PAST_M = -30.0
ROUTE_ZONE_MAX_M = 300.0  # navigation junction restrictions start no farther out than this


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
    self.nav = NavManeuverTracker()
    self.latch = self.nav.latch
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
    m = self.nav.update(nav, v_ego=v_ego)
    if m.rerouting:
      return self._from_latch(v_ego, now_ns)  # brief reroute: keep the latched junction
    stale_only = (m.status not in ('arrived', 'idle', 'mapMissing', 'fault') and m.on_route and m.age_ms >= NAV_MAX_AGE_MS and
                  bool(getattr(nav, 'phoneLocationOk', False) and getattr(nav, 'routeOk', False) and getattr(nav, 'hasNavState', False)))
    if stale_only:
      return self._from_latch(v_ego, now_ns)  # phone maneuver aged out while navStateSP still flows: dead-reckon the latch
    if m.status in ('arrived', 'idle', 'mapMissing', 'fault') or not m.valid:
      self.reset()
      return CLEAR_DECISION
    maneuver = int(m.maneuver_type)
    if m.distance_m is None or maneuver not in ROUTE_ALL_JUNCTIONS:
      self.reset()  # straight / continue / invalid clears an old turn latch
      return CLEAR_DECISION
    dist = int(m.distance_m)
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
