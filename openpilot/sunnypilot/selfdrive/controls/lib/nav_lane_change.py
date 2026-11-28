"""Phone-model blinker/desire intent; ready supplies vehicle/control gates. No phone road attributes are available."""
from openpilot.sunnypilot.modeld_v2.constants import Meta

LEFT, RIGHT = -1, 1
INTENT_HOLD_NS = 1_000_000_000
SPACING_NS = 8_000_000_000
MIN_SPEED = 30 / 3.6  # model lane-change requests only from 30 km/h (xpilot nav_lane_change)
TURN_MAX_SPEED = 20 * 0.44704 - 3 / 3.6  # below SP's 20 mph lane-change floor with margin: the blinker only signals the turn
TURN_MIN_SPEED = 1 / 3.6  # stopped (vEgo filter noise included): never signal
TURN_DISTANCE_M = 80  # ponytail: fixed xpilot default (XpNavTurnSignalDistance); add a param if it needs tuning
TURN_RIGHT, TURN_LEFT = (10, 11, 12), (13, 14, 15)  # Valhalla: right/sharp right/U-turn right, U-turn/sharp left/left
TURN_MAX_STARTS = 2  # one retry per approach, so a failed tap can never keep the shared 0x249 start gap busy

LEFT_DESIRES, RIGHT_DESIRES = [1, 3, 5], [2, 4, 6]  # log.Desire turnLeft/laneChangeLeft/keepLeft and the right ones


def intent_probs(output):
  """Candidate probabilities per side: driver blinker now/+2 s (meta), summed left/right desire classes of
  desire_state and of the first two desire_pred rows. Any one above the threshold is an intent."""
  meta, state, pred = output['meta'][0], output['desire_state'][0], output['desire_pred'][0][:2]
  return tuple([*meta[blinker][:2], state[desires].sum(), *pred[:, desires].sum(axis=1)]
               for blinker, desires in ((Meta.LEFT_BLINKER, LEFT_DESIRES), (Meta.RIGHT_BLINKER, RIGHT_DESIRES)))


def category_probs(output):
  """(left, right) candidate probabilities per desire category: 'lane_change' (laneChange* 3/4) and 'keep' (keep* 5/6)
  read that class of desire_state and of the first two desire_pred rows; 'all' is intent_probs."""
  state, pred = output['desire_state'][0], output['desire_pred'][0][:2]
  probs = {kind: tuple([state[cls], *pred[:, cls]] for cls in classes)
           for kind, classes in (('lane_change', (3, 4)), ('keep', (5, 6)))}
  probs['all'] = intent_probs(output)
  return probs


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
  """Navigation turn signal (xpilot nav_lane_change TurnSignal): one stalk tap when the route's next maneuver is a turn
  within TURN_DISTANCE_M and the car is below TURN_MAX_SPEED. Once per approach: re-arms after the condition is false;
  rearm() allows one retry when a tap never reached the car."""

  def __init__(self):
    self.fired = False
    self.starts = 0  # taps started this approach

  def update(self, nav, v_ego, blinker_on, blocked=0, start_allowed=None):
    """nav: navStateSP. blocked: direction held back (a BLE request for the other side); it is not spent.
    start_allowed(direction) -> bool: False holds the tap (obstruction, no 0x249 template) without spending it."""
    want = 0
    if (nav.phoneLocationOk and nav.routeOk and not nav.rerouting and nav.hasNavState and
        0 < nav.navState.distanceToManeuverM <= TURN_DISTANCE_M and v_ego < TURN_MAX_SPEED):
      maneuver = nav.navState.maneuverType
      want = LEFT if maneuver in TURN_LEFT else RIGHT if maneuver in TURN_RIGHT else 0
    if not want:
      self.fired = False
      self.starts = 0
      return 0
    if self.fired or blinker_on or want == blocked or v_ego < TURN_MIN_SPEED:  # stopped: held, not spent or re-armed
      return 0
    if start_allowed is not None and not start_allowed(want):
      return 0
    self.fired = True
    self.starts += 1
    return want

  def rearm(self) -> bool:
    """Allow another tap this approach; False once TURN_MAX_STARTS taps have started."""
    if self.starts >= TURN_MAX_STARTS:
      return False
    self.fired = False
    return True
