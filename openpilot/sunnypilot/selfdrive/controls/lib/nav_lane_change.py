"""Phone-model blinker/desire intent; ready supplies vehicle/control gates. No phone road attributes are available."""
from openpilot.sunnypilot.modeld_v2.constants import Meta
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import TURN_LEFT, TURN_RIGHT

LEFT, RIGHT = -1, 1
INTENT_HOLD_NS = 1_000_000_000
SPACING_NS = 8_000_000_000
MIN_SPEED = 30 / 3.6  # model lane-change requests only from 30 km/h (xpilot nav_lane_change)
TURN_MAX_SPEED = 20 * 0.44704 - 3 / 3.6  # below SP's 20 mph lane-change floor with margin: the blinker only signals the turn
TURN_MIN_SPEED = 1 / 3.6  # stopped (vEgo filter noise included): never signal
TURN_DISTANCE_M = 80  # ponytail: fixed xpilot default (XpNavTurnSignalDistance); add a param if it needs tuning
TURN_POSITION_MARGIN_M = 15  # tolerate navigation distance jitter around the estimated junction
TURN_MAX_STARTS = 2  # one retry per approach, so a failed tap can never keep the shared 0x249 start gap busy
TURN_RESTART_SPEED = 1.2  # after a stop cancel, the restart tap waits for real movement: this speed ...
TURN_RESTART_DISTANCE_M = 2.  # ... or this much travel since the stop cancel

LEFT_DESIRES, RIGHT_DESIRES = [1, 3, 5], [2, 4, 6]  # log.Desire turnLeft/laneChangeLeft/keepLeft and the right ones


def intent_probs(output):
  """Candidate probabilities per side: driver blinker now/+2 s (meta), summed left/right desire classes of
  desire_state and of the first two desire_pred rows. Any one above the threshold is an intent."""
  meta, state, pred = output['meta'][0], output['desire_state'][0], output['desire_pred'][0][:2]
  return tuple([*meta[blinker][:2], state[desires].sum(), *pred[:, desires].sum(axis=1)]
               for blinker, desires in ((Meta.LEFT_BLINKER, LEFT_DESIRES), (Meta.RIGHT_BLINKER, RIGHT_DESIRES)))


class Decider:
  def __init__(self):
    self.direction = 0
    self.since = 0
    self.last_tap = -SPACING_NS
    self.last_big_ns = None

  def update(self, now_ns, navigation_active, big_frame, left_probs, right_probs, ready,
             blindspot_left=False, blindspot_right=False):
    if self.last_big_ns is not None and now_ns - self.last_big_ns > 200_000_000:
      self.direction = 0
    if not big_frame:
      return 0  # A short fallback may preserve confirmation, but cannot request a signal.
    self.last_big_ns = now_ns
    left, right = (max(left_probs), max(right_probs)) if big_frame and navigation_active else (0., 0.)
    want = LEFT if left > 0.6 and left >= right else RIGHT if right > 0.6 else 0
    if want != self.direction:
      self.direction, self.since = want, now_ns
    if (not want or now_ns - self.since < INTENT_HOLD_NS or not ready or now_ns - self.last_tap < SPACING_NS or
        (blindspot_left if want == LEFT else blindspot_right)):
      return 0
    self.last_tap = now_ns
    return want


class TurnSignal:
  """A tap and its retry budget belong to one physical approach, including time stopped or without navigation."""

  def __init__(self):
    self.fired = False
    self.starts = 0
    self.restart_from_m = None  # remaining_m at the last stop cancel; the restart tap waits for movement from here
    self.direction = 0
    self.remaining_m = self.closest_m = 0.
    self.last_ns = None
    self.driver_paused = False
    self.next_candidate = None

  def advance(self, now_ns, speed):
    if self.last_ns is not None and self.direction and speed >= TURN_MIN_SPEED:
      self.remaining_m -= speed * min(1., max(0., (now_ns - self.last_ns) / 1e9))
    self.last_ns = now_ns

  def observe(self, nav, physical_stalk=False):
    if not (nav.phoneLocationOk and nav.routeOk and not nav.rerouting and nav.hasNavState):
      return 0
    distance = nav.navState.distanceToManeuverM
    maneuver = nav.navState.maneuverType
    want = LEFT if maneuver in TURN_LEFT else RIGHT if maneuver in TURN_RIGHT else 0
    if not want or distance == 0xFFFFFFFF:
      return 0
    # Nav has no junction ID. After passing the old point, require the new target to persist over actual travel.
    if self.direction and self.remaining_m <= 0 and distance > self.closest_m + TURN_POSITION_MARGIN_M:
      if self.next_candidate is None or self.next_candidate[0] != want or abs(distance - self.next_candidate[1]) > TURN_POSITION_MARGIN_M:
        self.next_candidate = (want, distance, self.remaining_m)
      elif self.next_candidate[2] - self.remaining_m >= 2.:
        self.direction = self.starts = 0
        self.fired = self.driver_paused = False
        self.restart_from_m = None
        self.next_candidate = None
    else:
      self.next_candidate = None
    if distance > TURN_DISTANCE_M:
      return 0
    if self.direction == want and abs(self.remaining_m - distance) <= TURN_POSITION_MARGIN_M:
      self.closest_m = min(self.closest_m, distance)
    if physical_stalk and distance > 0:
      if not self.direction:
        self.direction, self.remaining_m, self.closest_m = want, distance, distance
      self.driver_paused = True
    return want if distance > 0 else 0

  def update(self, nav, v_ego, blinker_on, blocked=0, start_allowed=None):
    want = self.observe(nav)
    distance = nav.navState.distanceToManeuverM
    if (not want or self.fired or self.driver_paused or blinker_on or want == blocked or not TURN_MIN_SPEED <= v_ego < TURN_MAX_SPEED or
        (self.direction and (self.direction != want or abs(self.remaining_m - distance) > TURN_POSITION_MARGIN_M))):
      return 0
    if (self.restart_from_m is not None and
        (v_ego < 0.5 or (v_ego < TURN_RESTART_SPEED and self.restart_from_m - self.remaining_m < TURN_RESTART_DISTANCE_M))):
      return 0  # stay off while crawling inside the stop-cancel band or before real restart movement
    if start_allowed is not None and not start_allowed(want):
      return 0
    self.direction, self.remaining_m, self.closest_m = want, distance, distance
    self.fired = True
    self.restart_from_m = None
    self.starts += 1
    return want

  def rearm(self) -> bool:
    """Allow another tap this approach; False once TURN_MAX_STARTS taps have started."""
    if self.starts >= TURN_MAX_STARTS:
      return False
    self.fired = False
    return True

  def rearm_after_stop(self) -> None:
    """A stop cancelled the lamp our tap lit: the restart taps again, at every queue stop, without spending the failed-tap
    retry, once the car moves TURN_RESTART_SPEED or TURN_RESTART_DISTANCE_M."""
    self.starts = max(0, self.starts - 1)
    self.fired = False
    self.restart_from_m = self.remaining_m
