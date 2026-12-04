"""Navigation side approach (NavSideLaneChange): before a turn or an exit, ask for one lane change at a time toward the
maneuver side while a lane still exists there; from the outermost lane, signal an exit / fork once.

Fallback for the AMap lane advice, which had no junction lane list ("link lanes only") 78% of the time in the 2026-12-04
logs. Pure policy over nav_maneuver.read_maneuver() and per-side lane presence; the brand adapter owns the stalk, the
spacing between taps and every safety gate. No brand import."""
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import JUNCTION_MATCH_M, TURN_DISTANCE_M, TURN_MIN_SPEED
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import LEFT, RIGHT, NavManeuver
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import EXIT_LEFT, EXIT_RIGHT, TURN_LEFT, TURN_RIGHT

MOVE, EXIT = 1, 2  # a lane change toward the side; the exit / fork signal from the outermost lane
# shortcut: window constants are design choices, not rlog statistics; derive them from approach logs once the feature runs.
MOVE_LEAD_S, MOVE_MIN_M, MOVE_MAX_M = 25.0, 250.0, 800.0  # start moving this early: v * 25 s, clamped to 250..800 m
MOVE_STOP_S, MOVE_STOP_MIN_M = 3.0, TURN_DISTANCE_M  # no new lane change closer than max(80 m, v * 3 s): the turn band
MOVE_MIN_SPEED = 20 / 3.6  # the route-advice / auto-overtake floor
EXIT_LEAD_S = 6.0  # exit signal within max(TURN_DISTANCE_M, v * 6 s)
NEW_APPROACH_JUMP_M = 50.0  # without junction_m, a distance this much longer than the last one is another maneuver


def maneuver_side(maneuver_type: int) -> int:
  if maneuver_type in TURN_RIGHT or maneuver_type in EXIT_RIGHT:
    return RIGHT
  if maneuver_type in TURN_LEFT or maneuver_type in EXIT_LEFT:
    return LEFT
  return 0


class NavSideApproach:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.side = 0
    self.junction_m = None
    self.last_distance = None
    self.paused = False  # the driver cancelled a tap on this approach
    self.exit_spent = False

  def pause(self) -> None:
    if self.side:
      self.paused = True

  def spend(self, kind: int) -> None:
    if kind == EXIT:
      self.exit_spent = True

  def _track(self, m: NavManeuver, side: int) -> None:
    if m.junction_m is not None and self.junction_m is not None:
      new = abs(m.junction_m - self.junction_m) > JUNCTION_MATCH_M
    else:
      new = self.last_distance is not None and m.distance_m > self.last_distance + NEW_APPROACH_JUMP_M
    if side != self.side or new:
      self.reset()
      self.side = side
    if m.junction_m is not None:
      self.junction_m = m.junction_m
    self.last_distance = m.distance_m

  def update(self, m: NavManeuver, v_ego: float, lanes: tuple[bool, bool] | None) -> tuple[int, int]:
    """(direction, MOVE or EXIT) to request now, else (0, 0). lanes: fresh (left, right) lane presence, None when unknown
    (nothing is requested). A lane on the maneuver side means a move; none means ego is in the outermost lane."""
    side = maneuver_side(m.maneuver_type) if m.valid and m.distance_m is not None else 0
    if not side:
      return 0, 0  # a dropout or a neutral maneuver keeps the approach state
    self._track(m, side)
    if self.paused or lanes is None:
      return 0, 0
    lane_on_side = lanes[0] if side == LEFT else lanes[1]
    v = max(v_ego, 0.0)
    d = m.distance_m
    if lane_on_side:
      start_m = min(MOVE_MAX_M, max(MOVE_MIN_M, v * MOVE_LEAD_S))
      if v >= MOVE_MIN_SPEED and max(MOVE_STOP_MIN_M, v * MOVE_STOP_S) <= d <= start_m:
        return side, MOVE
      return 0, 0
    if m.maneuver_type in EXIT_RIGHT + EXIT_LEFT and not self.exit_spent and v >= TURN_MIN_SPEED and \
       0 < d <= max(TURN_DISTANCE_M, v * EXIT_LEAD_S):
      return side, EXIT
    return 0, 0
