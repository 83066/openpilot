"""Single owner of the C3 VEHICLE-bus 0x249 stalk: bus 1 CH 0x24A intent wins over navigation taps."""
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import nav_state_fresh, sm_fresh
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, PULSE_NS, StalkFrames, TeslaChTurnSignals
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT, SPACING_NS, TurnSignal

NAV_OWN_HOLD_NS = 1_000_000_000  # a navigation tap owns the blinker until it has been off this long
MODEL_FRESH_NS = 200_000_000
DIRECTION_NAMES = {LEFT: "left", RIGHT: "right"}


class TurnSignalArbiter:
  def __init__(self, sm):
    self.sm = sm
    self.stalk = StalkFrames()
    self.ch = TeslaChTurnSignals(False, self.stalk)
    self.nav_enabled = False
    self.nav_turn = 0  # direction of the active navigation pulse (-1 left, 1 right)
    self.nav_pulse_ns = 0
    self.nav_last_tap = -SPACING_NS
    self.nav_turn_signal = TurnSignal()
    self.nav_turn_signal_pulse = False  # the navigation signal comes from a route turn, not a model lane change
    self.nav_own_until = 0
    self.nav_owned = False
    self.nav_owned_dir = 0  # side the navigation tap owns; the other blinker is the driver's

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int) -> None:
    self.ch.observe_frame(now_ns, address, data, source)

  def _start_nav(self, direction: int, now_ns: int, turn_signal: bool) -> None:
    self.nav_turn, self.nav_pulse_ns, self.nav_turn_signal_pulse = direction, now_ns, turn_signal
    self.nav_own_until, self.nav_owned_dir = now_ns + NAV_OWN_HOLD_NS, direction
    self.stalk.last_started_ns = now_ns

  def _release_nav(self) -> None:
    self.nav_turn = self.nav_own_until = self.nav_owned_dir = 0
    self.nav_owned = self.nav_turn_signal_pulse = False

  def _ch_conflict(self, now_ns: int) -> int:
    """Navigation direction a fresh CH request for the other side forbids (0: none)."""
    received_ns = self.ch.received_ns
    if 0 < received_ns <= now_ns and now_ns - received_ns <= INTENT_FRESH_NS:
      return {'left': RIGHT, 'right': LEFT}.get(self.ch.direction, 0)
    return 0

  def update(self, cs, car_control, now_ns: int, ch_available, sm_now_ns: int | None = None) -> list:
    """ch_available(direction, now_ns): permissive CH gate (blocks only on fresh explicit CH block).
    now_ns is the can clock (CH and stalk frames); sm_now_ns the SubMaster clock for model/nav freshness (defaults to now_ns)."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    allowed = (car_control.enabled and car_control.latActive and
               not (cs.steeringPressed or cs.gasPressed or cs.brakePressed))
    # An explicit fresh CH block on the requested side holds the 0x24A request; its fresh intent still forbids opposite navigation.
    ch_sends = self.ch.update(cs, allowed, now_ns,
                              lambda name: ch_available(LEFT if name == "left" else RIGHT, now_ns))
    # CH wins while it signals. A fresh but blocked CH request only blocks navigation in the opposite direction.
    if ch_sends or self.ch.pulse != "none":
      self._release_nav()
      if ch_sends:
        self.nav_last_tap = now_ns
      return ch_sends
    ch_conflict = self._ch_conflict(now_ns)

    model = self.sm['modelDataV2SP']
    safe = (self.nav_enabled and cs.canValid and car_control.latActive and
            not (cs.steeringPressed or cs.gasPressed or cs.brakePressed))
    fresh = sm_fresh(self.sm, 'modelDataV2SP', sm_now_ns, MODEL_FRESH_NS)
    direction = model.navLaneChange if self.sm.updated['modelDataV2SP'] and fresh else 0
    if (safe and direction in (LEFT, RIGHT) and direction != ch_conflict and not self.nav_turn and
        now_ns - self.nav_last_tap >= SPACING_NS and model.navigationActive and model.navigationModel and
        not (cs.leftBlinker or cs.rightBlinker) and str(self.sm['modelV2'].meta.laneChangeState) == 'off' and
        ch_available(direction, now_ns)):
      self._start_nav(direction, now_ns, False)
      self.nav_last_tap = now_ns
    elif (not self.nav_turn and self.nav_enabled and cs.canValid and car_control.enabled and nav_state_fresh(self.sm, sm_now_ns)):
      # Navigation turn signal (xpilot): below lane-change speed, no lateral/model gates; panda still needs engagement.
      turn = self.nav_turn_signal.update(self.sm['navStateSP'], cs.vEgo, cs.leftBlinker or cs.rightBlinker, ch_conflict)
      if turn:
        self._start_nav(turn, now_ns, True)

    if self.nav_own_until:
      own, opposite = (cs.leftBlinker, cs.rightBlinker) if self.nav_owned_dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if own and not opposite and not cs.steeringPressed:
        self.nav_own_until = max(self.nav_own_until, now_ns + NAV_OWN_HOLD_NS)
      # The driver's opposite blinker or steering (outside the tap) takes the signal back from navigation.
      if opposite or (cs.steeringPressed and not self.nav_turn) or now_ns >= self.nav_own_until:
        self._release_nav()
    self.nav_owned = now_ns < self.nav_own_until

    pulse_over = now_ns - self.nav_pulse_ns >= PULSE_NS
    if self.nav_turn_signal_pulse:
      stop = not self.nav_enabled or not car_control.enabled or pulse_over
    else:
      stop = not safe or not fresh or not model.navigationActive or not model.navigationModel or pulse_over
    if stop or self.nav_turn == ch_conflict:
      self.nav_turn = 0
    if not self.nav_turn:
      return []
    name = DIRECTION_NAMES[self.nav_turn]
    # 0x311 is optional for navigation, but a fresh status showing the other side or hazards aborts the pulse.
    if self.stalk.warning_fresh(now_ns):
      own_status, opposite_status = self.stalk.blinker_status(name)
      if opposite_status != 0 or own_status == 3:
        self.nav_turn = 0
        return []
    return self.stalk.send(name, now_ns)
