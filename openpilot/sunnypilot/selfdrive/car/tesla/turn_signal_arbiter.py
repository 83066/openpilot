"""Single owner of the C3 VEHICLE-bus 0x249 stalk: CH BLE intent wins over navigation taps."""
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import nav_state_fresh
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, PULSE_NS, StalkFrames, TeslaBleTurnSignals
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT, SPACING_NS, TurnSignal

NAV_OWN_HOLD_NS = 1_000_000_000  # a navigation tap owns the blinker until it has been off this long
MODEL_FRESH_NS = 200_000_000
DIRECTION_NAMES = {LEFT: "left", RIGHT: "right"}


class TurnSignalArbiter:
  def __init__(self, sm):
    self.sm = sm
    self.stalk = StalkFrames()
    self.ble: TeslaBleTurnSignals | None = None
    self.nav_enabled = False
    self.nav_turn = 0  # direction of the active navigation pulse (-1 left, 1 right)
    self.nav_pulse_ns = 0
    self.nav_last_tap = -SPACING_NS
    self.nav_turn_signal = TurnSignal()
    self.nav_turn_signal_pulse = False  # the navigation signal comes from a route turn, not a model lane change
    self.nav_own_until = 0
    self.nav_owned = False
    self.nav_owned_dir = 0  # side the navigation tap owns; the other blinker is the driver's

  def set_ble_peer(self, enabled: bool, peer: str) -> None:
    self.ble = TeslaBleTurnSignals(enabled, peer, self.stalk)

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int) -> None:
    if self.ble is not None:
      self.ble.observe_frame(now_ns, address, data, source)
    else:
      self.stalk.observe_frame(now_ns, address, data, source)

  def _start_nav(self, direction: int, now_ns: int, turn_signal: bool) -> None:
    self.nav_turn, self.nav_pulse_ns, self.nav_turn_signal_pulse = direction, now_ns, turn_signal
    self.nav_own_until, self.nav_owned_dir = now_ns + NAV_OWN_HOLD_NS, direction
    self.stalk.last_started_ns = now_ns

  def _release_nav(self) -> None:
    self.nav_turn = self.nav_own_until = self.nav_owned_dir = 0
    self.nav_owned = self.nav_turn_signal_pulse = False

  def _ble_conflict(self, now_ns: int) -> int:
    """Navigation direction a fresh BLE request for the other side forbids (0: none)."""
    intent = self.sm['bleTurnIntent']
    if (self.sm.valid['bleTurnIntent'] and intent.sourceAddress == self.ble.peer and
        0 < intent.receivedNanos <= now_ns and now_ns - intent.receivedNanos <= INTENT_FRESH_NS):
      return {'left': RIGHT, 'right': LEFT}.get(str(intent.direction), 0)
    return 0

  def update(self, cs, car_control, now_ns: int, ch_available) -> list:
    """ch_available(direction, now_ns): fresh CH 0x247 explicitly allows a lane change on that side."""
    ble_conflict = 0
    if self.ble is not None:
      allowed = (car_control.enabled and car_control.latActive and
                 not (cs.steeringPressed or cs.gasPressed or cs.brakePressed))
      ble_sends = self.ble.update(cs, allowed, now_ns)
      # BLE wins while it signals. A fresh but blocked BLE request only blocks navigation in the opposite direction.
      if ble_sends or self.ble.pulse != "none":
        self._release_nav()
        if ble_sends:
          self.nav_last_tap = now_ns
        return ble_sends
      ble_conflict = self._ble_conflict(now_ns)

    model = self.sm['modelDataV2SP']
    safe = (self.nav_enabled and cs.canValid and car_control.latActive and
            not (cs.steeringPressed or cs.gasPressed or cs.brakePressed))
    fresh = self.sm.valid['modelDataV2SP'] and 0 <= now_ns - self.sm.logMonoTime['modelDataV2SP'] <= MODEL_FRESH_NS
    direction = model.navLaneChange if self.sm.updated['modelDataV2SP'] and fresh else 0
    if (safe and direction in (LEFT, RIGHT) and direction != ble_conflict and not self.nav_turn and
        now_ns - self.nav_last_tap >= SPACING_NS and model.navigationActive and model.navigationModel and
        not (cs.leftBlinker or cs.rightBlinker) and str(self.sm['modelV2'].meta.laneChangeState) == 'off' and
        ch_available(direction, now_ns)):
      self._start_nav(direction, now_ns, False)
      self.nav_last_tap = now_ns
    elif (not self.nav_turn and self.nav_enabled and cs.canValid and car_control.enabled and nav_state_fresh(self.sm, now_ns)):
      # Navigation turn signal (xpilot): below lane-change speed, no lateral/model gates; panda still needs engagement.
      turn = self.nav_turn_signal.update(self.sm['navStateSP'], cs.vEgo, cs.leftBlinker or cs.rightBlinker, ble_conflict)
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
    if stop or self.nav_turn == ble_conflict:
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
