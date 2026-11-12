"""Phone-model blinker intent; ready supplies vehicle/control gates. No phone road attributes are available."""

LEFT, RIGHT = -1, 1
INTENT_HOLD_NS = 1_000_000_000
SPACING_NS = 8_000_000_000
MIN_SPEED = 30 / 3.6


class Decider:
  def __init__(self):
    self.direction = 0
    self.since = 0
    self.last_tap = -SPACING_NS

  def update(self, now_ns, navigation_active, big_frame, left_probs, right_probs, ready, blindspot_left, blindspot_right):
    left, right = (max(left_probs[:2]), max(right_probs[:2])) if big_frame and navigation_active else (0., 0.)
    want = LEFT if left > 0.6 and left >= right else RIGHT if right > 0.6 else 0
    if want != self.direction:
      self.direction, self.since = want, now_ns
    if (not want or now_ns - self.since < INTENT_HOLD_NS or not ready or now_ns - self.last_tap < SPACING_NS or
        (blindspot_left if want == LEFT else blindspot_right)):
      return 0
    self.last_tap = now_ns
    return want
