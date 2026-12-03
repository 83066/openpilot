"""Single owner of the C3 VEHICLE-bus 0x249 stalk: bus 1 CH 0x24A intent wins over navigation taps, which win over auto-overtake."""
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import ch_side_confirmed, nav_state_fresh, sm_fresh
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, MIN_GAP_NS, PULSE_NS, StalkFrames, TeslaChTurnSignals, stalk_checksum
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import FORK_SELECTED, MODEL_FRESH_NS, TeslaAutoOvertake
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import (LEFT, RIGHT, SPACING_NS, TURN_DISTANCE_M, TURN_MIN_SPEED,
                                                                       TURN_POSITION_MARGIN_M, TurnSignal)
from openpilot.sunnypilot.selfdrive.controls.lib.route_lane_policy import RouteLanePolicy
from openpilot.sunnypilot.selfdrive.car.tesla.route_advice_signal import ROUTE_ADVICE_MIN_SPEED, RouteAdviceLatch

NAV_OWN_HOLD_NS = 1_000_000_000  # a navigation tap owns the blinker until it has been off this long
# Closed-loop same-side 1st-detent cancel of a latched blinker, after a lane change completes or for a stopped nav lamp.
CANCEL_PULSE_NS = 150_000_000  # one cancel burst: too short to turn the lamp off and then re-light it
CANCEL_MAX_FRAMES = 3  # 0x249 frames per cancel burst
CANCEL_MAX_PULSES = 3  # bursts per pending cancel: the first plus up to 2 retries while the lamp stays on
CANCEL_HOLD_MAX_NS = 2_000_000_000  # a post-lane-change cancel held this long by driver input or lost lateral is dropped
LANE_CHANGE_MIN_COMPLETE_NS = 1_000_000_000  # matches DesireHelper LANE_CHANGE_START_TIME (1.0 s)
POST_START_CANCEL_GUARD_NS = 1_000_000_000  # never cancel a blinker within 1 s of a 0x249 start pulse; also the retry spacing
STOP_CANCEL_SPEED = 0.5  # m/s: below this for STOP_CANCEL_HOLD_NS counts as stopped for the nav-lamp stop cancel
STOP_CANCEL_HOLD_NS = 300_000_000
NAV_TURN_VERIFY_NS = 1_000_000_000  # a junction tap the car never shows as its own-side blinker this soon is retried once
C3_LAMP_CONFIRM_NS = 2_000_000_000  # a C3 start pulse whose own-side lamp never lit this soon owns nothing
DIRECTION_NAMES = {LEFT: "left", RIGHT: "right"}
DESIRE_LC_LEFT_IDX = 3
DESIRE_LC_RIGHT_IDX = 4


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
    self.route_advice_enabled = False
    self.lane_turn_speed_limit = 0.0  # m/s: when LaneTurnDesire is enabled, match DesireHelper's turn-band floor
    self.route_advice = RouteAdviceLatch()
    self.advice_pulse = False
    self.nav_enabled = False
    self.nav_turn = 0  # direction of the active navigation pulse (-1 left, 1 right)
    self.nav_pulse_ns = 0
    self.nav_last_tap = -SPACING_NS
    self.nav_turn_signal = TurnSignal()
    self.nav_turn_signal_pulse = False  # the navigation signal comes from a route turn, not a model lane change
    self.nav_stop_dir = 0  # side of a confirmed nav-started lamp (any nav source) a stop may cancel; outlives nav ownership
    self.nav_stop_turn = False  # that lamp is a junction turn tap's: a stop cancel of it re-arms nav_turn_signal
    self.nav_stop_armed = False  # a stop cancel was armed for that lamp
    self.nav_stop_sent = False  # a stop cancel frame was sent for that lamp
    self.slow_since_ns = None  # start of the current run below STOP_CANCEL_SPEED
    self.stopped = False
    self.physical_stalk = False
    self.nav_pulse_tx_count = 0  # 0x249 frames sent for the current navigation pulse
    self.nav_verify_ns = 0  # start of a junction tap still waiting for its own-side carState blinker (0: none)
    self.nav_own_until = 0
    self.nav_owned_light_seen = False
    self.nav_owned = False
    self.nav_owned_dir = 0  # side the navigation tap owns; the other blinker is the driver's
    self.auto_overtake = TeslaAutoOvertake()
    self.route_policy = RouteLanePolicy()  # navigation-junction lane protection for auto-overtake only
    self.overtake_turn = 0  # direction of the active auto-overtake pulse
    self.overtake_pulse_ns = 0
    # Post-lane-change blinker cancel state (same-side 1st-detent 0x249 tap once laneChangeStarting finishes)
    self.lc_prev_state = "off"
    self.lc_active_dir = 0
    self.lc_started_ns = 0
    self.lc_prob_seen = False
    self.lc_has_desire_state = False
    self.lc_driver_stalk = False
    self.cancel_dir = 0  # side of the pending closed-loop cancel (0: none)
    self.cancel_reason = None  # "lane_change" or "stop"
    self.cancel_attempts = 0  # bursts started
    self.cancel_last_ns = 0  # start of the last burst
    self.cancel_frames = 0  # frames sent in the current burst
    self.cancel_burst = False
    self.cancel_held_ns = 0  # start of the current hold by a failed gate (0: not held)
    # Lamp lit by a C3 0x249 start pulse (auto-overtake, navigation / route advice or a 0x24A clone), never the driver's stalk.
    self.c3_lamp_dir = 0
    self.c3_lamp_source = None  # "overtake", "nav" or "ch"
    self.c3_lamp_ns = 0
    self.c3_lamp_seen = False

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int) -> None:
    # An invalid 0x249 (the driver moved the stalk) or 0x311, or a 0x311 showing the other side or hazards, ends any
    # navigation, auto-overtake, or cancel pulse at once instead of at the next update.
    if (address, source) == (0x249, 0xC1) and self.cancel_burst:
      # Panda rejected a cancel clone: stop this burst so a gap cannot split one tap into off-then-relight; retry handles it.
      self.cancel_burst = False
      return
    if not self.ch.observe_frame(now_ns, address, data, source):
      if ((address, source) == (0x249, 1) and len(data) == 4 and data[0] == stalk_checksum(data) and
          1 <= (data[2] & 15) <= 8):
        self.physical_stalk = True
        self.lc_driver_stalk = True
        self._clear_c3_lamp()  # the driver's stalk owns the lamp now
        self.nav_stop_dir = 0  # the driver's stalk owns the lamp now
        self.route_advice.cancel()
        if self.nav_turn_signal.direction:
          self.nav_turn_signal.driver_paused = True
      self._cancel_overtake()
      self._release_nav()
      self._clear_cancel()
    elif (address, source) == (0x311, 0):
      if self.overtake_turn and self._status_conflict(self.overtake_turn):
        self._cancel_overtake()
      if self.nav_owned_dir and self._status_conflict(self.nav_owned_dir):
        self._release_nav()
      if self.cancel_dir:
        own_status, opposite_status = self.stalk.blinker_status(DIRECTION_NAMES[self.cancel_dir])
        if own_status == 0 or opposite_status != 0 or own_status == 3:
          self._clear_cancel()  # lamp off (done), the other side or hazards: stop at once

  def _status_conflict(self, direction: int) -> bool:
    own_status, opposite_status = self.stalk.blinker_status(DIRECTION_NAMES[direction])
    return opposite_status != 0 or own_status == 3

  def _cancel_overtake(self, reason=None) -> None:
    if self.overtake_turn:
      self.overtake_turn = 0
      if reason is None:
        self.auto_overtake.abort()
      else:
        self.auto_overtake.abort(reason)

  def _own_c3_lamp(self, direction: int, source: str, now_ns: int) -> None:
    self.c3_lamp_dir, self.c3_lamp_source, self.c3_lamp_ns, self.c3_lamp_seen = direction, source, now_ns, False

  def _clear_c3_lamp(self) -> None:
    self.c3_lamp_dir, self.c3_lamp_source, self.c3_lamp_ns, self.c3_lamp_seen = 0, None, 0, False

  def _track_c3_lamp(self, cs, now_ns: int) -> None:
    """C3 ownership ends when its lamp goes off, the opposite side lights, or the lamp never lit after the start pulse."""
    if not self.c3_lamp_dir:
      return
    own, opposite = (cs.leftBlinker, cs.rightBlinker) if self.c3_lamp_dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
    if opposite or (not own and (self.c3_lamp_seen or now_ns - self.c3_lamp_ns >= C3_LAMP_CONFIRM_NS)):
      self._clear_c3_lamp()
    elif own:
      self.c3_lamp_seen = True

  def _arm_obstacle_abort(self, direction: int) -> None:
    """Closed-loop cancel of a C3 lamp whose lane change an obstacle withdrew; at most once per lamp."""
    self._arm_cancel(direction, "obstacle_abort")
    self._clear_c3_lamp()

  def _start_nav(self, direction: int, now_ns: int, turn_signal: bool) -> None:
    self.nav_turn, self.nav_pulse_ns, self.nav_turn_signal_pulse = direction, now_ns, turn_signal
    self.advice_pulse = False  # the caller sets it for a route-advice pulse
    self.nav_own_until, self.nav_owned_dir = now_ns + NAV_OWN_HOLD_NS, direction
    self.stalk.last_started_ns = now_ns
    self.nav_pulse_tx_count = 0
    self.nav_owned_light_seen = False
    self.nav_verify_ns = now_ns if turn_signal else 0
    self._clear_cancel()
    self._own_c3_lamp(direction, "nav", now_ns)

  def _release_nav(self) -> None:
    # Every release is a driver, CH or obstruction cancel (or the ownership timeout after verification): never retried.
    self.nav_turn = self.nav_own_until = self.nav_owned_dir = self.nav_verify_ns = 0
    self.nav_owned = self.nav_turn_signal_pulse = self.advice_pulse = False

  def _retry_nav_turn(self) -> None:
    self.nav_verify_ns = 0
    self.nav_turn_signal.rearm()

  def _verify_nav_turn(self, cs, now_ns: int, ch_conflict: int) -> None:
    """Re-arm the junction tap once when the car never showed the own-side blinker within NAV_TURN_VERIFY_NS of the start."""
    if not self.nav_verify_ns:
      return
    left = self.nav_owned_dir == LEFT
    own, opposite = (cs.leftBlinker, cs.rightBlinker) if left else (cs.rightBlinker, cs.leftBlinker)
    if own or opposite or driver_input(cs) or ch_conflict == self.nav_owned_dir:
      self.nav_verify_ns = 0  # signalled, or the driver / CH took over: this approach's tap is spent
    elif now_ns - self.nav_verify_ns >= NAV_TURN_VERIFY_NS:
      self._retry_nav_turn()

  def _track_lane_change_completion(self, cs, car_control, now_ns: int, sm_now_ns: int, gate, turn_available=None) -> None:
    """Arm one bounded same-side 0x249 cancel tap when a completed lane change leaves the blinker latched on.
    turn_available: the physical-obstacle CH gate (same verdict as laneChange*Obstacle); None skips the CH obstacle check."""
    try:
      model_v2 = self.sm['modelV2']
    except KeyError:
      return
    meta = getattr(model_v2, 'meta', None)
    if meta is None:
      return
    # Accept modelV2 when fresh, or when tests supply a minimal stub without modelV2 in sm.valid.
    valid_map = getattr(self.sm, 'valid', None)
    if isinstance(valid_map, dict) and 'modelV2' in valid_map and not sm_fresh(self.sm, 'modelV2', sm_now_ns, MODEL_FRESH_NS, self.prefer_log_time):
      return
    lc_state = str(getattr(meta, 'laneChangeState', 'off'))
    lc_dir_raw = str(getattr(meta, 'laneChangeDirection', 'none'))
    desire_state = getattr(meta, 'desireState', None)

    if lc_state == 'laneChangeStarting':
      if self.lc_prev_state != 'laneChangeStarting':
        self._clear_cancel()
        self.lc_started_ns = now_ns
        self.lc_prob_seen = False
        self.lc_has_desire_state = False
        self.lc_driver_stalk = False
      if lc_dir_raw == 'left':
        self.lc_active_dir = LEFT
      elif lc_dir_raw == 'right':
        self.lc_active_dir = RIGHT
      elif cs.leftBlinker != cs.rightBlinker:
        self.lc_active_dir = LEFT if cs.leftBlinker else RIGHT
      if desire_state is not None and len(desire_state) > DESIRE_LC_RIGHT_IDX:
        self.lc_has_desire_state = True
        idx = DESIRE_LC_LEFT_IDX if self.lc_active_dir == LEFT else DESIRE_LC_RIGHT_IDX
        if float(desire_state[idx]) >= 0.05:
          self.lc_prob_seen = True
    elif self.lc_prev_state == 'laneChangeStarting' and self.lc_active_dir in (LEFT, RIGHT):
      completed_dir = self.lc_active_dir
      left = completed_dir == LEFT
      duration_ok = self.lc_started_ns > 0 and now_ns - self.lc_started_ns >= LANE_CHANGE_MIN_COMPLETE_NS
      prob_ok = (not self.lc_has_desire_state) or self.lc_prob_seen
      near_side_abort = bool(gate is not None and getattr(gate, "nearSideCheckEnabled", False) and
                             (gate.nearSideTargetLeft if left else gate.nearSideTargetRight))
      aborted_by_obstacle = bool((cs.leftBlindspot if left else cs.rightBlindspot) or raw_blindspot_warn(gate, completed_dir) or
                                 near_side_abort or (turn_available is not None and not turn_available(completed_dir, now_ns)))
      own_blinker = cs.leftBlinker if left else cs.rightBlinker
      opposite_blinker = cs.rightBlinker if left else cs.leftBlinker
      stalk_capable = self.ch.enabled or self.nav_enabled or self.auto_overtake.enabled
      # Require active lateral and no driver stalk takeover during the maneuver (lateral drop forces lc_state='off').
      if (stalk_capable and duration_ok and prob_ok and not aborted_by_obstacle and not self.lc_driver_stalk and
          car_control.enabled and car_control.latActive and cs.canValid and own_blinker and not opposite_blinker):
        self._arm_cancel(completed_dir, "lane_change")
      elif (aborted_by_obstacle and lc_state in ('preLaneChange', 'off') and self.c3_lamp_dir == completed_dir and
            self.c3_lamp_source in ("overtake", "nav") and own_blinker and not opposite_blinker and
            not (self.nav_turn or self.overtake_turn)):
        self._arm_obstacle_abort(completed_dir)  # an auto-overtake / navigation lane change withdrawn for an obstacle
      self.lc_active_dir = 0
      self.lc_started_ns = 0
      self.lc_prob_seen = False
      self.lc_has_desire_state = False
      self.lc_driver_stalk = False

    # Level 2 on the side of a C3 lamp (any C3 source, never the driver's stalk): cancel it now; DesireHelper aborts too.
    if self.c3_lamp_dir and lc_state in ('preLaneChange', 'laneChangeStarting') and not (self.nav_turn or self.overtake_turn):
      left = self.c3_lamp_dir == LEFT
      own_blinker, opposite_blinker = (cs.leftBlinker, cs.rightBlinker) if left else (cs.rightBlinker, cs.leftBlinker)
      if (own_blinker and not opposite_blinker and gate is not None and
          getattr(gate, "blindSpotLevelLeft" if left else "blindSpotLevelRight", 0) == 2):
        self._arm_obstacle_abort(self.c3_lamp_dir)

    self.lc_prev_state = lc_state

  def _clear_cancel(self) -> None:
    self.cancel_dir = self.cancel_attempts = self.cancel_last_ns = self.cancel_frames = self.cancel_held_ns = 0
    self.cancel_reason = None
    self.cancel_burst = False

  def _arm_cancel(self, direction: int, reason: str) -> None:
    if self.cancel_dir != direction:
      self._clear_cancel()
      self.cancel_dir = direction
    self.cancel_reason = reason  # same lamp: keep the bursts already spent
    self.cancel_held_ns = 0

  def _update_cancel(self, cs, car_control, now_ns: int) -> list:
    """Closed-loop same-side cancel: short bursts, retried POST_START_CANCEL_GUARD_NS apart while the lamp stays on."""
    name = DIRECTION_NAMES[self.cancel_dir]
    left = self.cancel_dir == LEFT
    own_blinker, opposite_blinker = (cs.leftBlinker, cs.rightBlinker) if left else (cs.rightBlinker, cs.leftBlinker)
    own_status, opposite_status = self.stalk.blinker_status(name)
    if (not own_blinker or opposite_blinker or
        (self.stalk.warning_fresh(now_ns) and (own_status not in (1, 2) or opposite_status != 0))):
      self._clear_cancel()  # lamp off (done), or the driver's other side / hazards
      return []
    if self.cancel_reason in ("lane_change", "obstacle_abort"):
      allowed = car_control.latActive and not driver_input(cs)
    else:
      allowed = self.nav_enabled and self.stopped and not (cs.gasPressed or cs.steeringPressed)
    ready = (car_control.enabled and cs.canValid and allowed and
             self.stalk.template_fresh(now_ns) and self.stalk.warning_fresh(now_ns))
    if self.cancel_burst and (not ready or now_ns - self.cancel_last_ns >= CANCEL_PULSE_NS or self.cancel_frames >= CANCEL_MAX_FRAMES):
      self.cancel_burst = False
    if not self.cancel_burst:
      if self.cancel_attempts >= CANCEL_MAX_PULSES:
        if now_ns - self.cancel_last_ns >= POST_START_CANCEL_GUARD_NS:
          self._clear_cancel()  # every burst left the lamp on: leave it to the driver
        return []
      if not ready:
        self.cancel_held_ns = self.cancel_held_ns or now_ns
        if self.cancel_reason in ("lane_change", "obstacle_abort") and now_ns - self.cancel_held_ns >= CANCEL_HOLD_MAX_NS:
          self._clear_cancel()  # the driver kept steering / braking or lateral stayed off: the blinker is theirs
        return []
      self.cancel_held_ns = 0
      if (now_ns - self.stalk.last_started_ns < POST_START_CANCEL_GUARD_NS or
          (self.cancel_attempts and now_ns - self.cancel_last_ns < POST_START_CANCEL_GUARD_NS)):
        return []  # would merge into the start tap, or the last burst has not had time to act
      self.cancel_burst, self.cancel_last_ns, self.cancel_frames = True, now_ns, 0
      self.cancel_attempts += 1
    sends = self.stalk.send(name, now_ns)
    if sends:
      self.cancel_frames += 1
      if self.cancel_reason == "stop":
        self.nav_stop_sent = True
        self._release_nav()
    return sends

  def _track_nav_stop(self, cs) -> None:
    """Stop-cancel eligibility: set once any navigation tap (model lane change, route advice or junction turn) that sent
    0x249 shows its own-side lamp, kept through a steering takeover of the ownership, cleared when the lamp goes off or the
    opposite side lights (driver stalk and CH clear it elsewhere)."""
    if self.nav_pulse_tx_count and self.nav_owned_dir:
      own, opposite = (cs.leftBlinker, cs.rightBlinker) if self.nav_owned_dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if own and not opposite:
        if self.nav_stop_dir != self.nav_owned_dir:
          self.nav_stop_dir, self.nav_stop_turn = self.nav_owned_dir, False
          self.nav_stop_armed = self.nav_stop_sent = False
        self.nav_stop_turn = self.nav_stop_turn or self.nav_turn_signal_pulse
    if self.nav_stop_dir:
      own, opposite = (cs.leftBlinker, cs.rightBlinker) if self.nav_stop_dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if not own or opposite:
        if self.nav_stop_sent and self.nav_stop_turn and not opposite:
          self.nav_turn_signal.rearm_after_stop()  # our stop cancel turned the junction lamp off: the restart signals again
        self.nav_stop_dir = 0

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
                       sm_now_ns: int, traffic_control=None, route_decision=None) -> list:
    just_started = False
    if not self.overtake_turn:
      ready = self._stalk_ready(now_ns)
      direction = self.auto_overtake.update(cs, car_control, gate, self.sm, now_ns,
                                            lambda side, t: ready and ch_available(side, t), ch_conflict, nav_active,
                                            sm_now_ns, self.prefer_log_time,
                                            traffic_control=traffic_control, route_decision=route_decision)
      if not direction:
        return []
      self.overtake_turn, self.overtake_pulse_ns = direction, now_ns
      self._own_c3_lamp(direction, "overtake", now_ns)
      self.stalk.last_started_ns = self.nav_last_tap = now_ns  # shares the stalk start gap and the navigation tap spacing
      just_started = True
    if now_ns - self.overtake_pulse_ns >= PULSE_NS:
      self.overtake_turn = 0  # completed: the HUD keeps showing it
      return []
    name = DIRECTION_NAMES[self.overtake_turn]
    left = name == "left"
    # Rechecked before every frame: TeslaAutoOvertake off, driver input, the opposite blinker, loss of raw blind-spot
    # clearance (warning or SNA), a new explicit CH block, 0x311 hazards / opposite side, a stale 0x311, navigation,
    # 0x24A, traffic control, shouldStop, route-lane conflict, or a stopped lead abort the pulse and clear the HUD.
    raw_clear = gate is not None and (gate.blindSpotClearLeft if left else gate.blindSpotClearRight)
    if (not self.auto_overtake.enabled or not (car_control.enabled and car_control.latActive and cs.canValid) or
        driver_input(cs) or (cs.rightBlinker if left else cs.leftBlinker) or (cs.leftBlindspot if left else cs.rightBlindspot) or
        not raw_clear or not gate.ordinaryRoad or not ch_available(self.overtake_turn, now_ns) or not self.stalk.warning_fresh(now_ns) or
        self._status_conflict(self.overtake_turn) or nav_active or ch_conflict):
      self._cancel_overtake()
      return []
    if not just_started:
      mid_reason = self.auto_overtake.mid_pulse_veto_reason(
        cs, gate, self.sm, now_ns, sm_now_ns, self.prefer_log_time,
        self.overtake_turn, traffic_control, route_decision)
      if mid_reason:
        self._cancel_overtake(mid_reason)
        return []
    return self.stalk.send(name, now_ns)

  def update(self, cs, car_control, now_ns: int, ch_available, sm_now_ns: int | None = None, gate=None,
             turn_available=None, traffic_control=None) -> list:
    """ch_available(direction, now_ns): permissive CH gate (blocks only on fresh explicit CH block) for 0x24A, model
    lane changes and auto-overtake. turn_available(direction, now_ns): junction-turn gate (physical obstructions only)
    for navigation turn taps; defaults to ch_available.
    now_ns is the can clock (CH and stalk frames); sm_now_ns the SubMaster clock for model/nav freshness (defaults to now_ns).
    gate: TeslaChLaneGate.snapshot() for auto-overtake, None while it is off.
    traffic_control: TeslaTrafficControlObserver.snapshot() for the auto-overtake traffic-control veto (optional)."""
    sm_now_ns = now_ns if sm_now_ns is None else sm_now_ns
    turn_speed = 0. if getattr(cs, "standstill", False) else cs.vEgo
    if turn_speed >= STOP_CANCEL_SPEED:
      self.slow_since_ns = None
    elif self.slow_since_ns is None:
      self.slow_since_ns = now_ns
    self.stopped = turn_speed < TURN_MIN_SPEED or (self.slow_since_ns is not None and now_ns - self.slow_since_ns >= STOP_CANCEL_HOLD_NS)
    self.nav_turn_signal.advance(now_ns, turn_speed if cs.canValid else 0.)
    fresh_nav = self.nav_enabled and nav_state_fresh(self.sm, sm_now_ns, self.prefer_log_time)
    if fresh_nav:
      self.nav_turn_signal.observe(self.sm['navStateSP'], self.physical_stalk)
    self.physical_stalk = False
    self._track_c3_lamp(cs, now_ns)
    self._track_lane_change_completion(cs, car_control, now_ns, sm_now_ns, gate, turn_available)
    turn_available = ch_available if turn_available is None else turn_available
    # Updated every cycle (before any early return) so the route latch dead-reckons continuously.
    if self.auto_overtake.enabled:
      route_decision = self.route_policy.update(self.sm, cs.vEgo, now_ns, sm_now_ns, self.prefer_log_time)
    else:
      self.route_policy.reset()
      route_decision = None
    allowed = car_control.enabled and car_control.latActive and not driver_input(cs)
    # Suppress stock 0x24A only on confirmed ordinary roads while auto-overtake is active; keep 0x24A on highways or when 0x238 is absent/unmatched.
    stock_signal = not (self.auto_overtake.enabled and gate is not None and gate.ordinaryRoad is True)
    ch_sends = self.ch.update(cs, allowed and stock_signal, now_ns,
                              lambda name: ch_available(LEFT if name == "left" else RIGHT, now_ns))
    # CH wins while it signals. A fresh but blocked CH request only blocks navigation in the opposite direction.
    if ch_sends or self.ch.pulse != "none":
      self._release_nav()
      self.overtake_turn = 0
      self._clear_cancel()
      self.nav_stop_dir = 0
      self.auto_overtake.preempt()
      if ch_sends:
        self.nav_last_tap = now_ns
        ch_dir = {"left": LEFT, "right": RIGHT}.get(self.ch.pulse, 0)
        if ch_dir and (self.c3_lamp_dir, self.c3_lamp_source) != (ch_dir, "ch"):
          self._own_c3_lamp(ch_dir, "ch", now_ns)  # once per pulse, not per frame
      return ch_sends
    ch_conflict = self._ch_conflict(now_ns)
    self._track_nav_stop(cs)
    if turn_speed < TURN_MIN_SPEED and self.nav_turn_signal_pulse:
      self.nav_turn = self.nav_verify_ns = 0
      if not self.nav_stop_dir:
        own, opposite = (cs.leftBlinker, cs.rightBlinker) if self.nav_owned_dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
        if not self.nav_pulse_tx_count:
          self.nav_turn_signal.rearm()
          self._release_nav()
        elif not (own or opposite) and not self.nav_owned_light_seen:
          self.nav_turn_signal.rearm()
    if self.stopped and self.nav_stop_dir and not self.nav_stop_armed and not self.nav_turn:
      self.nav_stop_armed = True
      self._arm_cancel(self.nav_stop_dir, "stop")
    if self.cancel_dir:
      if self.nav_turn or self.overtake_turn:
        self._clear_cancel()  # a start pulse owns the stalk
      else:
        sends = self._update_cancel(cs, car_control, now_ns)
        if sends or self.cancel_burst:
          return sends
    self._verify_nav_turn(cs, now_ns, ch_conflict)

    model = self.sm['modelDataV2SP']
    safe = self.nav_enabled and cs.canValid and car_control.latActive and not driver_input(cs)
    fresh = sm_fresh(self.sm, 'modelDataV2SP', sm_now_ns, MODEL_FRESH_NS, self.prefer_log_time)
    direction = model.navLaneChange if self.sm.updated['modelDataV2SP'] and fresh else 0
    driver_paused = self.nav_turn_signal.driver_paused and self.nav_turn_signal.remaining_m >= -TURN_POSITION_MARGIN_M
    advice = None
    if self.route_advice_enabled and self.sm.valid.get('routeLaneAdvice', False) and sm_fresh(
        self.sm, 'routeLaneAdvice', sm_now_ns, MODEL_FRESH_NS, self.prefer_log_time):
      advice = self.sm['routeLaneAdvice']
    nav = self.sm['navStateSP'] if fresh_nav else None
    self.route_advice.advance(now_ns, turn_speed, nav, advice)
    suggested = self.route_advice.observe(advice, now_ns)
    def advice_allowed(d, mid_pulse=False):
      # Mid-pulse our own blinker lights up as intended: only the opposite side (or hazards) cancels here; a 0x311
      # opposite/hazard status releases the pulse below.
      left = d == LEFT
      meta = self.sm['modelV2'].meta
      lane_change = str(meta.laneChangeState)
      # Mid-pulse DesireHelper answers our own blinker with a same-side lane change on the next model frame.
      lane_change_ok = lane_change == 'off' or (mid_pulse and lane_change in ('preLaneChange', 'laneChangeStarting') and
                                                str(meta.laneChangeDirection) == ('left' if left else 'right'))
      blinkers = (cs.rightBlinker if left else cs.leftBlinker) if mid_pulse else (cs.leftBlinker or cs.rightBlinker or self.stalk.blinkers)
      if not (self.route_advice_enabled and safe and car_control.enabled and fresh_nav and nav.routeOk and nav.phoneLocationOk and
              nav.hasNavState and nav.navState.onRoute and not nav.rerouting and
              TURN_DISTANCE_M < nav.navState.distanceToManeuverM < 0xffffffff and
              turn_speed >= max(ROUTE_ADVICE_MIN_SPEED, self.lane_turn_speed_limit) and gate and gate.virtualLaneViewRange > 0 and
              gate.leftFork != FORK_SELECTED and gate.rightFork != FORK_SELECTED and
              self.stalk.warning_fresh(now_ns) and self.stalk.template_fresh(now_ns) and not blinkers and
              self.sm.valid.get('modelV2', False) and sm_fresh(self.sm,'modelV2',sm_now_ns,MODEL_FRESH_NS,self.prefer_log_time)):
        return False
      return (ch_side_confirmed(gate, 'Left' if left else 'Right') and ch_available(d, now_ns) and
              (gate.blindSpotClearLeft if left else gate.blindSpotClearRight) and not (gate.nearSideTargetLeft if left else gate.nearSideTargetRight) and
              not (cs.leftBlindspot if left else cs.rightBlindspot) and lane_change_ok)
    if (safe and not driver_paused and direction in (LEFT, RIGHT) and direction != ch_conflict and not self.nav_turn and
        now_ns - self.nav_last_tap >= SPACING_NS and model.navigationActive and model.navigationModel and
        not (cs.leftBlinker or cs.rightBlinker) and str(self.sm['modelV2'].meta.laneChangeState) == 'off' and
        not (cs.leftBlindspot if direction == LEFT else cs.rightBlindspot) and not raw_blindspot_warn(gate, direction) and
        ch_available(direction, now_ns)):
      self._start_nav(direction, now_ns, False)
      self.nav_last_tap = now_ns
    elif (suggested and not driver_paused and not self.nav_turn and not self.nav_owned and not self.cancel_dir and
          not self.overtake_turn and self.ch.pending == "none" and not direction and not ch_conflict and
          now_ns-self.nav_last_tap >= SPACING_NS and now_ns-self.stalk.last_started_ns >= MIN_GAP_NS and advice_allowed(suggested)):
      self._start_nav(suggested, now_ns, False)
      self.advice_pulse = True
      self.route_advice.spend(now_ns)
      self.nav_last_tap = now_ns
    elif not self.nav_turn and fresh_nav and cs.canValid and car_control.enabled and not driver_input(cs):
      # Navigation turn signal (xpilot): below lane-change speed, no lateral/model gates; panda still needs engagement.
      # An obstruction or a missing 0x249 template holds the tap without spending it.
      turn = self.nav_turn_signal.update(
        self.sm['navStateSP'], turn_speed, cs.leftBlinker or cs.rightBlinker, ch_conflict,
        lambda d: (not (cs.leftBlindspot if d == LEFT else cs.rightBlindspot) and not raw_blindspot_warn(gate, d) and
                   turn_available(d, now_ns) and self.stalk.template_fresh(now_ns) and
                   (not self.stalk.warning_fresh(now_ns) or self.stalk.blinkers == 0)))
      if turn:
        self._start_nav(turn, now_ns, True)

    if self.nav_own_until:
      own, opposite = (cs.leftBlinker, cs.rightBlinker) if self.nav_owned_dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if own and not opposite and not cs.steeringPressed:
        self.nav_owned_light_seen = bool(self.nav_pulse_tx_count)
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
                          raw_blindspot_warn(gate, self.nav_turn) or not turn_available(self.nav_turn, now_ns))
        cancel = not self.nav_enabled or not car_control.enabled or driver_input(cs) or nav_obstructed
      elif self.advice_pulse:
        nav_obstructed = not advice_allowed(self.nav_turn, mid_pulse=True)
        cancel = (advice is None or advice.direction != self.nav_turn or nav_obstructed or driver_paused or
                  not 0 <= now_ns-advice.sampleMonoTime < 1_500_000_000 or
                  self.route_advice.spent != ((advice.pathId,advice.groupId,advice.segment,advice.link),self.nav_turn))
      else:
        nav_obstructed = ((cs.leftBlindspot if nav_left else cs.rightBlindspot) or
                          raw_blindspot_warn(gate, self.nav_turn) or not ch_available(self.nav_turn, now_ns))
        cancel = not safe or not fresh or not model.navigationActive or not model.navigationModel or nav_obstructed
      if (self.nav_turn_signal_pulse and self.nav_owned_light_seen and cs.brakePressed and not cs.steeringPressed and
          not nav_obstructed and self.nav_enabled and car_control.enabled and self.nav_turn != ch_conflict):
        self.nav_turn = 0  # end the start pulse while braking, retain the confirmed lamp for the stop
      elif cancel or self.nav_turn == ch_conflict:
        self._release_nav()
      elif pulse_over:
        self.nav_turn = 0
        self.advice_pulse = False
        if self.nav_turn_signal_pulse and not self.nav_pulse_tx_count:
          self._retry_nav_turn()  # no 0x249 frame reached the car
    # Auto-overtake only while 0x24A has nothing pending and navigation neither requests, signals nor owns the blinker,
    # and never against a valid, qualified AMap lane recommendation.
    route_valid = bool(suggested and fresh_nav and nav.routeOk and nav.phoneLocationOk and nav.hasNavState and
                       getattr(nav.navState, 'onRoute', False) and not nav.rerouting)
    nav_active = bool(self.nav_turn or self.nav_owned or direction in (LEFT, RIGHT) or
                      route_valid or self.ch.pending != "none")
    overtake_sends = self._update_overtake(cs, car_control, now_ns, ch_available, gate, ch_conflict, nav_active, sm_now_ns,
                                           traffic_control, route_decision)
    if self.overtake_turn:
      self._clear_cancel()
    if not self.nav_turn:
      return overtake_sends
    name = DIRECTION_NAMES[self.nav_turn]
    # 0x311 is optional for navigation, but a fresh status showing the other side or hazards aborts the pulse.
    if self.stalk.warning_fresh(now_ns):
      own_status, opposite_status = self.stalk.blinker_status(name)
      if opposite_status != 0 or own_status == 3:
        self._release_nav()
        return []
    sends = self.stalk.send(name, now_ns)
    self.nav_pulse_tx_count += len(sends)
    return sends
