"""Single owner of the C3 VEHICLE-bus 0x249 stalk: bus 1 CH 0x24A intent wins over navigation taps, which win over auto-overtake."""
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import nav_state_fresh, sm_fresh
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, MIN_GAP_NS, PULSE_NS, StalkFrames, TeslaChTurnSignals
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import MODEL_FRESH_NS, TeslaAutoOvertake
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT, SPACING_NS, TurnSignal

NAV_OWN_HOLD_NS = 1_000_000_000  # a navigation tap owns the blinker until it has been off this long
DIRECTION_NAMES = {LEFT: "left", RIGHT: "right"}


def driver_input(cs) -> bool:
  return bool(cs.steeringPressed or cs.gasPressed or cs.brakePressed)


def raw_blindspot_warn(gate, direction: int) -> bool:
  if gate is None:
    return False
  return bool(getattr(gate, "blindSpotWarnLeft" if direction == LEFT else "blindSpotWarnRight", False))


class TurnSignalArbiter:
  def __init__(self, sm, prefer_log_time: bool = False):
    self.sm = sm
    self.prefer_log_time = prefer_log_time  # replay: model/nav freshness on logMonoTime, see sm_fresh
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
    self.auto_overtake = TeslaAutoOvertake()
    self.overtake_turn = 0  # direction of the active auto-overtake pulse
    self.overtake_pulse_ns = 0

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int) -> None:
    # An invalid 0x249 (the driver moved the stalk) or 0x311, or a 0x311 showing the other side or hazards, ends any
    # navigation or auto-overtake pulse at once instead of at the next update.
    if not self.ch.observe_frame(now_ns, address, data, source):
      self._cancel_overtake()
      self._release_nav()
    elif (address, source) == (0x311, 0):
      if self.overtake_turn and self._status_conflict(self.overtake_turn):
        self._cancel_overtake()
      if self.nav_turn and self._status_conflict(self.nav_turn):
        self._release_nav()

  def _status_conflict(self, direction: int) -> bool:
    own_status, opposite_status = self.stalk.blinker_status(DIRECTION_NAMES[direction])
    return opposite_status != 0 or own_status == 3

  def _cancel_overtake(self) -> None:
    if self.overtake_turn:
      self.overtake_turn = 0
      self.auto_overtake.abort()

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

  def _stalk_ready(self, now_ns: int) -> bool:
    """A new auto-overtake pulse needs the same fresh 0x249 / 0x311, start gap and idle blinkers as a 0x24A pulse."""
    return (self.stalk.template_fresh(now_ns) and self.stalk.warning_fresh(now_ns) and
            now_ns - self.stalk.last_started_ns >= MIN_GAP_NS and self.stalk.blinkers & 15 == 0)

  def _update_overtake(self, cs, car_control, now_ns: int, ch_available, gate, ch_conflict: int, nav_active: bool,
                       sm_now_ns: int) -> list:
    if not self.overtake_turn:
      ready = self._stalk_ready(now_ns)
      direction = self.auto_overtake.update(cs, car_control, gate, self.sm, now_ns,
                                            lambda side, t: ready and ch_available(side, t), ch_conflict, nav_active,
                                            sm_now_ns, self.prefer_log_time)
      if not direction:
        return []
      self.overtake_turn, self.overtake_pulse_ns = direction, now_ns
      self.stalk.last_started_ns = self.nav_last_tap = now_ns  # shares the stalk start gap and the navigation tap spacing
    if now_ns - self.overtake_pulse_ns >= PULSE_NS:
      self.overtake_turn = 0  # completed: the HUD keeps showing it
      return []
    name = DIRECTION_NAMES[self.overtake_turn]
    left = name == "left"
    # Rechecked before every frame: TeslaAutoOvertake off, driver input, the opposite blinker, loss of raw blind-spot
    # clearance (warning or SNA), a new explicit CH block, 0x311 hazards / opposite side, a stale 0x311, navigation or
    # 0x24A abort the pulse and clear the HUD.
    raw_clear = gate is not None and (gate.blindSpotClearLeft if left else gate.blindSpotClearRight)
    if (not self.auto_overtake.enabled or not (car_control.enabled and car_control.latActive and cs.canValid) or
        driver_input(cs) or (cs.rightBlinker if left else cs.leftBlinker) or (cs.leftBlindspot if left else cs.rightBlindspot) or
        not raw_clear or not gate.ordinaryRoad or not ch_available(self.overtake_turn, now_ns) or not self.stalk.warning_fresh(now_ns) or
        self._status_conflict(self.overtake_turn) or nav_active or ch_conflict):
      self._cancel_overtake()
      return []
    return self.stalk.send(name, now_ns)

  def update(self, cs, car_control, now_ns: int, ch_available, sm_now_ns: int | None = None, gate=None) -> list:
    """ch_available(direction, now_ns): permissive CH gate (blocks only on fresh explicit CH block).
    now_ns is the can clock (CH and stalk frames); sm_now_ns the SubMaster clock for model/nav freshness (defaults to now_ns).
    gate: TeslaChLaneGate.snapshot() for auto-overtake, None while it is off."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    allowed = car_control.enabled and car_control.latActive and not driver_input(cs)
    # Suppress stock 0x24A only on confirmed ordinary roads while auto-overtake is active; keep 0x24A on highways or when 0x238 is absent/unmatched.
    stock_signal = not (self.auto_overtake.enabled and gate is not None and gate.ordinaryRoad is True)
    ch_sends = self.ch.update(cs, allowed and stock_signal, now_ns,
                              lambda name: ch_available(LEFT if name == "left" else RIGHT, now_ns))
    # CH wins while it signals. A fresh but blocked CH request only blocks navigation in the opposite direction.
    if ch_sends or self.ch.pulse != "none":
      self._release_nav()
      self.overtake_turn = 0
      self.auto_overtake.preempt()
      if ch_sends:
        self.nav_last_tap = now_ns
      return ch_sends
    ch_conflict = self._ch_conflict(now_ns)

    model = self.sm['modelDataV2SP']
    safe = self.nav_enabled and cs.canValid and car_control.latActive and not driver_input(cs)
    fresh = sm_fresh(self.sm, 'modelDataV2SP', sm_now_ns, MODEL_FRESH_NS, self.prefer_log_time)
    direction = model.navLaneChange if self.sm.updated['modelDataV2SP'] and fresh else 0
    if (safe and direction in (LEFT, RIGHT) and direction != ch_conflict and not self.nav_turn and
        now_ns - self.nav_last_tap >= SPACING_NS and model.navigationActive and model.navigationModel and
        not (cs.leftBlinker or cs.rightBlinker) and str(self.sm['modelV2'].meta.laneChangeState) == 'off' and
        ch_available(direction, now_ns)):
      self._start_nav(direction, now_ns, False)
      self.nav_last_tap = now_ns
    elif (not self.nav_turn and self.nav_enabled and cs.canValid and car_control.enabled and not driver_input(cs) and
          nav_state_fresh(self.sm, sm_now_ns, self.prefer_log_time)):
      # Navigation turn signal (xpilot): below lane-change speed, no lateral/model gates; panda still needs engagement.
      turn = self.nav_turn_signal.update(self.sm['navStateSP'], cs.vEgo, cs.leftBlinker or cs.rightBlinker, ch_conflict)
      if (turn and not (cs.leftBlindspot if turn == LEFT else cs.rightBlindspot) and
          not raw_blindspot_warn(gate, turn) and ch_available(turn, now_ns)):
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
    if self.nav_turn:
      nav_left = self.nav_turn == LEFT
      if self.nav_turn_signal_pulse:
        nav_obstructed = ((cs.leftBlindspot if nav_left else cs.rightBlindspot) or
                          raw_blindspot_warn(gate, self.nav_turn) or not ch_available(self.nav_turn, now_ns))
        cancel = not self.nav_enabled or not car_control.enabled or driver_input(cs) or nav_obstructed
      else:
        nav_obstructed = not ch_available(self.nav_turn, now_ns)
        cancel = not safe or not fresh or not model.navigationActive or not model.navigationModel or nav_obstructed
      if cancel or self.nav_turn == ch_conflict:
        self._release_nav()
      elif pulse_over:
        self.nav_turn = 0
    # Auto-overtake only while 0x24A has nothing pending and navigation neither requests, signals nor owns the blinker.
    nav_active = bool(self.nav_turn or self.nav_owned or direction in (LEFT, RIGHT) or self.ch.pending != "none")
    overtake_sends = self._update_overtake(cs, car_control, now_ns, ch_available, gate, ch_conflict, nav_active, sm_now_ns)
    if not self.nav_turn:
      return overtake_sends
    name = DIRECTION_NAMES[self.nav_turn]
    # 0x311 is optional for navigation, but a fresh status showing the other side or hazards aborts the pulse.
    if self.stalk.warning_fresh(now_ns):
      own_status, opposite_status = self.stalk.blinker_status(name)
      if opposite_status != 0 or own_status == 3:
        self._release_nav()
        return []
    return self.stalk.send(name, now_ns)
