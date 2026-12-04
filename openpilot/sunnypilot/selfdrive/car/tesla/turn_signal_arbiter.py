"""Single owner of the C3 VEHICLE-bus 0x249 stalk: bus 1 CH 0x24A intent wins over navigation taps, which win over auto-overtake.

Who owns the lamp is ONE state, `TurnSignalArbiter.lamp` (owner x phase x direction); see docs/tesla-ch-can.md. Only the
`_start_pulse` / `_end_pulse` / `_track_lamp` / `_arm_cancel` / `_clear_cancel` / `_driver_takes` / `_release_nav` / `_end_owner`
transitions change owner or phase; "may this source start / cancel / retry / preempt" is read from that state."""
from enum import IntEnum
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Action, is_allowed, nav_state_fresh, side_verdict, sm_fresh
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, MIN_GAP_NS, PULSE_NS, StalkFrames, TeslaChTurnSignals, stalk_checksum
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import FORK_SELECTED, MODEL_FRESH_NS, TeslaAutoOvertake
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import (LEFT, RIGHT, SPACING_NS, TURN_DISTANCE_M, TURN_MIN_SPEED,
                                                                       TURN_POSITION_MARGIN_M, TurnSignal)
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import read_maneuver
from openpilot.sunnypilot.selfdrive.controls.lib.nav_side_lane import MOVE, NavSideApproach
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


class Owner(IntEnum):
  NONE = 0  # nobody we know of owns the lamp
  DRIVER = 1  # the physical stalk (0x249 on bus 1) took the lamp
  CH = 2  # CH 0x24A intent clone
  NAV_LC = 3  # navigation model lane-change tap
  NAV_TURN = 4  # navigation junction-turn tap
  ADVICE = 5  # route lane advice tap
  OVERTAKE = 6  # auto-overtake pulse
  NAV_SIDE = 7  # navigation side-approach tap (NavSideLaneChange): toward a turn / exit side, or the exit signal


class Phase(IntEnum):
  IDLE = 0  # no C3 lamp (owner NONE / DRIVER)
  PULSE = 1  # our start pulse is being sent on 0x249 (nav / advice / overtake)
  WAIT_LIT = 2  # start pulse over (CH: sent), own-side lamp not yet seen lit
  LIT = 3  # own-side lamp seen lit
  CANCELLING = 4  # closed-loop same-side cancel pending / bursting; the lamp (owner) keeps its identity


NAV_OWNERS = (Owner.NAV_LC, Owner.NAV_TURN, Owner.ADVICE, Owner.NAV_SIDE)
C3_OWNERS = (Owner.CH, Owner.OVERTAKE) + NAV_OWNERS


class Lamp:
  """The single lamp-ownership state. Everything here is about the one lamp the arbiter may drive."""
  def __init__(self):
    self.owner, self.phase, self.dir = Owner.NONE, Phase.IDLE, 0
    self.since_ns = 0  # start of the current start pulse / C3 lamp
    self.lit = False  # own-side lamp seen lit since the start (CANCELLING / PULSE hide it from `phase`)
    self.abort_spent = False  # the obstacle-abort cancel was armed for this lamp: at most once
    # Navigation lease: nav keeps the blinker until it has been off NAV_OWN_HOLD_NS; outlives the pulse, not the lamp.
    self.lease_until = 0
    self.lease_lit = False  # lamp confirmed lit while leased and 0x249 frames were sent
    self.tx = 0  # 0x249 frames sent for the current navigation pulse
    self.verify_ns = 0  # junction tap start still waiting for its own-side carState blinker (0: none)
    # Stop-cancel eligibility of a confirmed nav-started lamp (outlives the lease).
    self.stop_ok = False
    self.stop_turn = False  # junction turn tap's lamp: a stop cancel re-arms nav_turn_signal
    self.stop_armed = False
    self.stop_sent = False
    # Cancel burst bookkeeping while phase == CANCELLING.
    self.cancel_reason = None  # "lane_change", "obstacle_abort" or "stop"
    self.cancel_attempts = self.cancel_last_ns = self.cancel_frames = self.cancel_held_ns = 0
    self.cancel_burst = False


def driver_input(cs) -> bool:
  return bool(cs.steeringPressed or cs.gasPressed or cs.brakePressed)


class TurnSignalArbiter:
  def __init__(self, sm, prefer_log_time: bool = False):
    self.sm = sm
    self.prefer_log_time = prefer_log_time  # replay: model/nav freshness on logMonoTime, see sm_fresh
    self.stalk = StalkFrames()
    self.ch = TeslaChTurnSignals(False, self.stalk)
    self.route_advice_enabled = False
    self.lane_turn_speed_limit = 0.0  # m/s: when LaneTurnDesire is enabled, match DesireHelper's turn-band floor
    self.route_advice = RouteAdviceLatch()
    self.nav_enabled = False
    self.nav_last_tap = -SPACING_NS
    self.nav_turn_signal = TurnSignal()
    self.nav_side_enabled = False
    self.nav_side = NavSideApproach()
    self.nav_side_kind = 0  # MOVE or EXIT of the running NAV_SIDE tap
    self.slow_since_ns = None  # start of the current run below STOP_CANCEL_SPEED
    self.stopped = False
    self.physical_stalk = False
    self.lamp = Lamp()
    self.auto_overtake = TeslaAutoOvertake()
    self.route_policy = RouteLanePolicy()  # navigation-junction lane protection for auto-overtake only
    # Post-lane-change blinker cancel state (same-side 1st-detent 0x249 tap once laneChangeStarting finishes)
    self.lc_prev_state = "off"
    self.lc_active_dir = 0
    self.lc_started_ns = 0
    self.lc_prob_seen = False
    self.lc_has_desire_state = False
    self.lc_driver_stalk = False

  # ---- read-only views of the lamp state (card_adapter / HUD / tests read these) ----
  @property
  def nav_turn(self) -> int:
    """Direction of the navigation / advice start pulse being sent (0: none)."""
    L = self.lamp
    return L.dir if L.phase == Phase.PULSE and L.owner in NAV_OWNERS else 0

  @property
  def overtake_turn(self) -> int:
    """Direction of the auto-overtake start pulse being sent (0: none; the HUD keeps its own state)."""
    L = self.lamp
    return L.dir if L.phase == Phase.PULSE and L.owner == Owner.OVERTAKE else 0

  @property
  def nav_owned(self) -> bool:
    return self.lamp.lease_until != 0

  @property
  def nav_owned_dir(self) -> int:
    """Side the navigation tap owns; the other blinker is the driver's."""
    return self.lamp.dir if self.lamp.lease_until else 0

  @property
  def nav_turn_signal_pulse(self) -> bool:
    """The navigation signal comes from a route turn, not a model lane change."""
    return self.lamp.owner == Owner.NAV_TURN and self.lamp.lease_until != 0

  @property
  def advice_pulse(self) -> bool:
    return self.lamp.owner == Owner.ADVICE and self.lamp.phase == Phase.PULSE

  def _c3_dir(self) -> int:
    """Side of a lamp lit by a C3 start pulse (never the driver's stalk) whose obstacle abort is still unspent."""
    L = self.lamp
    return L.dir if L.owner in C3_OWNERS and not L.abort_spent else 0

  # ---- the only places that change owner / phase ----
  def _settle(self) -> None:
    """Back to the resting phase of the current owner once a pulse or cancel ends."""
    L = self.lamp
    if L.owner in (Owner.NONE, Owner.DRIVER):
      L.phase, L.dir = Phase.IDLE, 0
    else:
      L.phase = Phase.LIT if L.lit else Phase.WAIT_LIT

  def _start_pulse(self, owner: Owner, direction: int, now_ns: int) -> None:
    """A source (CH, navigation, advice, auto-overtake) starts the lamp: it owns the stalk, any pending cancel is dropped."""
    L = self.lamp
    # A stop-cancel eligibility belongs to one tap's lamp: _track_nav_stop re-arms it once this pulse's own lamp shows.
    L.stop_ok = L.stop_turn = L.stop_armed = L.stop_sent = False
    L.owner, L.dir, L.since_ns, L.lit, L.abort_spent, L.tx, L.lease_lit = owner, direction, now_ns, False, False, 0, False
    L.lease_until = L.verify_ns = 0
    if owner in NAV_OWNERS:
      L.lease_until = now_ns + NAV_OWN_HOLD_NS
      L.verify_ns = now_ns if owner == Owner.NAV_TURN else 0
    self._reset_cancel()
    L.phase = Phase.WAIT_LIT if owner == Owner.CH else Phase.PULSE  # the CH pulse is timed by TeslaChTurnSignals

  def _end_pulse(self) -> None:
    if self.lamp.phase == Phase.PULSE:
      self._settle()

  def _end_owner(self, force: bool = False) -> None:
    """The lamp is off / never lit: the owner ends, unless a nav lease, a stop-cancel eligibility or its pulse still lives."""
    L = self.lamp
    if not force and (L.lease_until or L.stop_ok or L.phase == Phase.PULSE):
      return
    L.owner, L.since_ns, L.lit, L.abort_spent, L.tx, L.lease_lit = Owner.NONE, 0, False, False, 0, False
    L.lease_until = L.verify_ns = 0
    L.stop_ok = L.stop_armed = L.stop_sent = L.stop_turn = False
    if L.phase != Phase.CANCELLING:
      L.phase, L.dir = Phase.IDLE, 0

  def _driver_takes(self) -> None:
    """The driver's physical stalk owns the lamp now."""
    self._end_owner(force=True)
    self.lamp.owner = Owner.DRIVER

  def _track_lamp(self, cs, now_ns: int) -> None:
    """A C3 lamp is confirmed lit (WAIT_LIT -> LIT) or ends: it goes off, the opposite side lights, or it never lit after the start."""
    L = self.lamp
    if L.owner == Owner.DRIVER:
      if L.phase == Phase.IDLE and not (cs.leftBlinker or cs.rightBlinker):
        L.owner = Owner.NONE
      return
    if L.owner == Owner.NONE:
      return
    own, opposite = (cs.leftBlinker, cs.rightBlinker) if L.dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
    if opposite or (not own and (L.lit or now_ns - L.since_ns >= C3_LAMP_CONFIRM_NS)):
      self._end_owner()
    elif own:
      L.lit = True
      if L.phase == Phase.WAIT_LIT:
        L.phase = Phase.LIT

  def _release_nav(self) -> None:
    # Every release is a driver, CH or obstruction cancel (or the ownership timeout after verification): never retried.
    L = self.lamp
    if L.owner in NAV_OWNERS:
      self._end_pulse()
    L.lease_until = L.verify_ns = 0

  def _cancel_overtake(self, reason=None) -> None:
    if self.overtake_turn:
      self._end_pulse()
      if reason is None:
        self.auto_overtake.abort()
      else:
        self.auto_overtake.abort(reason)

  def _reset_cancel(self) -> None:
    L = self.lamp
    L.cancel_reason = None
    L.cancel_attempts = L.cancel_last_ns = L.cancel_frames = L.cancel_held_ns = 0
    L.cancel_burst = False

  def _clear_cancel(self) -> None:
    self._reset_cancel()
    if self.lamp.phase == Phase.CANCELLING:
      self._settle()

  def _arm_cancel(self, direction: int, reason: str) -> None:
    L = self.lamp
    if L.phase == Phase.PULSE:
      return  # a start pulse owns the stalk
    if not (L.phase == Phase.CANCELLING and L.dir == direction):
      self._clear_cancel()
      if L.owner not in (Owner.NONE, Owner.DRIVER) and L.dir != direction:
        self._end_owner(force=True)  # the old owner's side is not the lamp being cancelled
      L.dir, L.phase = direction, Phase.CANCELLING
    L.cancel_reason = reason  # same lamp: keep the bursts already spent
    L.cancel_held_ns = 0

  def _arm_obstacle_abort(self, direction: int) -> None:
    """Closed-loop cancel of a C3 lamp whose lane change an obstacle withdrew; at most once per lamp."""
    self._arm_cancel(direction, "obstacle_abort")
    self.lamp.abort_spent = True

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int) -> None:
    # An invalid 0x249 (the driver moved the stalk) or 0x311, or a 0x311 showing the other side or hazards, ends any
    # navigation, auto-overtake, or cancel pulse at once instead of at the next update.
    L = self.lamp
    if (address, source) == (0x249, 0xC1) and L.cancel_burst:
      # Panda rejected a cancel clone: stop this burst so a gap cannot split one tap into off-then-relight; retry handles it.
      L.cancel_burst = False
      return
    if not self.ch.observe_frame(now_ns, address, data, source):
      physical = ((address, source) == (0x249, 1) and len(data) == 4 and data[0] == stalk_checksum(data) and
                  1 <= (data[2] & 15) <= 8)
      if physical:
        self.physical_stalk = True
        self.lc_driver_stalk = True
        self.route_advice.cancel()
        self.nav_side.pause()
        if self.nav_turn_signal.direction:
          self.nav_turn_signal.driver_paused = True
      self._cancel_overtake()
      self._release_nav()
      if physical:
        self._clear_cancel()
        self._driver_takes()  # the driver's stalk owns the lamp now
      else:
        L.cancel_burst = False  # unverifiable frame: stop this burst; _update_cancel resumes only on a fresh valid 0x249 / 0x311
    elif (address, source) == (0x311, 0):
      if self.overtake_turn and self._status_conflict(self.overtake_turn):
        self._cancel_overtake()
      if self.nav_owned_dir and self._status_conflict(self.nav_owned_dir):
        self._release_nav()
      if L.phase == Phase.CANCELLING:
        own_status, opposite_status = self.stalk.blinker_status(DIRECTION_NAMES[L.dir])
        if own_status == 0 or opposite_status != 0 or own_status == 3:
          self._clear_cancel()  # lamp off (done), the other side or hazards: stop at once

  def _status_conflict(self, direction: int) -> bool:
    own_status, opposite_status = self.stalk.blinker_status(DIRECTION_NAMES[direction])
    return opposite_status != 0 or own_status == 3

  def _start_nav(self, direction: int, now_ns: int, owner: Owner) -> None:
    if self.overtake_turn and now_ns - self.lamp.since_ns < PULSE_NS:
      self.auto_overtake.abort()  # a navigation start takes the stalk from a running auto-overtake pulse
    self._start_pulse(owner, direction, now_ns)
    self.stalk.last_started_ns = now_ns

  def _retry_nav_turn(self) -> None:
    self.lamp.verify_ns = 0
    self.nav_turn_signal.rearm()

  def _verify_nav_turn(self, cs, now_ns: int, ch_conflict: int) -> None:
    """Re-arm the junction tap once when the car never showed the own-side blinker within NAV_TURN_VERIFY_NS of the start."""
    L = self.lamp
    if not L.verify_ns:
      return
    left = self.nav_owned_dir == LEFT
    own, opposite = (cs.leftBlinker, cs.rightBlinker) if left else (cs.rightBlinker, cs.leftBlinker)
    if own or opposite or driver_input(cs) or ch_conflict == self.nav_owned_dir:
      L.verify_ns = 0  # signalled, or the driver / CH took over: this approach's tap is spent
    elif now_ns - L.verify_ns >= NAV_TURN_VERIFY_NS:
      self._retry_nav_turn()

  @staticmethod
  def _verdicts(cs, gate) -> dict:
    """Per-direction verdicts from the gate snapshot, with CarState's own blind-spot flag folded in."""
    return {LEFT: side_verdict(gate, "Left").with_blindspot(cs.leftBlindspot),
            RIGHT: side_verdict(gate, "Right").with_blindspot(cs.rightBlindspot)}
  def _track_lane_change_completion(self, cs, car_control, now_ns: int, sm_now_ns: int, gate, verdicts) -> None:
    """Arm one bounded same-side 0x249 cancel tap when a completed lane change leaves the blinker latched on."""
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
      aborted_by_obstacle = not is_allowed(Action.ABORT, verdicts[completed_dir])
      own_blinker = cs.leftBlinker if left else cs.rightBlinker
      opposite_blinker = cs.rightBlinker if left else cs.leftBlinker
      stalk_capable = self.ch.enabled or self.nav_enabled or self.auto_overtake.enabled
      # Require active lateral and no driver stalk takeover during the maneuver (lateral drop forces lc_state='off').
      if (stalk_capable and duration_ok and prob_ok and not aborted_by_obstacle and not self.lc_driver_stalk and
          car_control.enabled and car_control.latActive and cs.canValid and own_blinker and not opposite_blinker):
        self._arm_cancel(completed_dir, "lane_change")
      elif (aborted_by_obstacle and lc_state in ('preLaneChange', 'off') and self._c3_dir() == completed_dir and
            self.lamp.owner in (Owner.OVERTAKE,) + NAV_OWNERS and own_blinker and not opposite_blinker and
            not (self.nav_turn or self.overtake_turn)):
        self._arm_obstacle_abort(completed_dir)  # an auto-overtake / navigation lane change withdrawn for an obstacle
      self.lc_active_dir = 0
      self.lc_started_ns = 0
      self.lc_prob_seen = False
      self.lc_has_desire_state = False
      self.lc_driver_stalk = False

    # Level 2 on the side of a C3 lamp (any C3 source, never the driver's stalk): cancel it now; DesireHelper aborts too.
    if self._c3_dir() and lc_state in ('preLaneChange', 'laneChangeStarting') and not (self.nav_turn or self.overtake_turn):
      c3_dir = self._c3_dir()
      own_blinker, opposite_blinker = (cs.leftBlinker, cs.rightBlinker) if c3_dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if own_blinker and not opposite_blinker and verdicts[c3_dir].blind_level == 2:
        self._arm_obstacle_abort(c3_dir)

    self.lc_prev_state = lc_state


  def _update_cancel(self, cs, car_control, now_ns: int) -> list:
    """Closed-loop same-side cancel: short bursts, retried POST_START_CANCEL_GUARD_NS apart while the lamp stays on."""
    L = self.lamp
    name = DIRECTION_NAMES[L.dir]
    left = L.dir == LEFT
    own_blinker, opposite_blinker = (cs.leftBlinker, cs.rightBlinker) if left else (cs.rightBlinker, cs.leftBlinker)
    own_status, opposite_status = self.stalk.blinker_status(name)
    if (not own_blinker or opposite_blinker or
        (self.stalk.warning_fresh(now_ns) and (own_status not in (1, 2) or opposite_status != 0))):
      self._clear_cancel()  # lamp off (done), or the driver's other side / hazards
      return []
    if L.cancel_reason in ("lane_change", "obstacle_abort"):
      allowed = car_control.latActive and not driver_input(cs)
    else:
      allowed = self.nav_enabled and self.stopped and not (cs.gasPressed or cs.steeringPressed)
    ready = (car_control.enabled and cs.canValid and allowed and
             self.stalk.template_fresh(now_ns) and self.stalk.warning_fresh(now_ns))
    if L.cancel_burst and (not ready or now_ns - L.cancel_last_ns >= CANCEL_PULSE_NS or L.cancel_frames >= CANCEL_MAX_FRAMES):
      L.cancel_burst = False
    if not L.cancel_burst:
      if L.cancel_attempts >= CANCEL_MAX_PULSES:
        if now_ns - L.cancel_last_ns >= POST_START_CANCEL_GUARD_NS:
          self._clear_cancel()  # every burst left the lamp on: leave it to the driver
        return []
      if not ready:
        L.cancel_held_ns = L.cancel_held_ns or now_ns
        if L.cancel_reason in ("lane_change", "obstacle_abort") and now_ns - L.cancel_held_ns >= CANCEL_HOLD_MAX_NS:
          self._clear_cancel()  # the driver kept steering / braking or lateral stayed off: the blinker is theirs
        return []
      L.cancel_held_ns = 0
      if (now_ns - self.stalk.last_started_ns < POST_START_CANCEL_GUARD_NS or
          (L.cancel_attempts and now_ns - L.cancel_last_ns < POST_START_CANCEL_GUARD_NS)):
        return []  # would merge into the start tap, or the last burst has not had time to act
      L.cancel_burst, L.cancel_last_ns, L.cancel_frames = True, now_ns, 0
      L.cancel_attempts += 1
    sends = self.stalk.send(name, now_ns)
    if sends:
      L.cancel_frames += 1
      if L.cancel_reason == "stop":
        L.stop_sent = True
        self._release_nav()
    return sends

  def _track_nav_stop(self, cs) -> None:
    """Stop-cancel eligibility: set once any navigation tap (model lane change, route advice or junction turn) that sent
    0x249 shows its own-side lamp, kept through a steering takeover of the lease, cleared when the lamp goes off or the
    opposite side lights (driver stalk and CH clear it elsewhere)."""
    L = self.lamp
    if L.tx and self.nav_owned_dir:
      own, opposite = (cs.leftBlinker, cs.rightBlinker) if L.dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if own and not opposite:
        if not L.stop_ok:
          L.stop_ok, L.stop_turn, L.stop_armed, L.stop_sent = True, False, False, False
        L.stop_turn = L.stop_turn or self.nav_turn_signal_pulse
    if L.stop_ok:
      own, opposite = (cs.leftBlinker, cs.rightBlinker) if L.dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if not own or opposite:
        if L.stop_sent and L.stop_turn and not opposite:
          self.nav_turn_signal.rearm_after_stop()  # our stop cancel turned the junction lamp off: the restart signals again
        L.stop_ok = False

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

  def _update_overtake(self, cs, car_control, now_ns: int, gate, verdicts, ch_conflict: int, nav_active: bool,
                       sm_now_ns: int, traffic_control=None, route_decision=None) -> list:
    just_started = False
    if not self.overtake_turn:
      ready = self._stalk_ready(now_ns)
      direction = self.auto_overtake.update(cs, car_control, gate, self.sm, now_ns,
                                            lambda side, t: ready, ch_conflict, nav_active,
                                            sm_now_ns, self.prefer_log_time,
                                            traffic_control=traffic_control, route_decision=route_decision)
      if not direction:
        return []
      self._start_pulse(Owner.OVERTAKE, direction, now_ns)
      self.stalk.last_started_ns = self.nav_last_tap = now_ns  # shares the stalk start gap and the navigation tap spacing
      just_started = True
    if now_ns - self.lamp.since_ns >= PULSE_NS:
      self._end_pulse()  # completed: the HUD keeps showing it
      return []
    turn = self.lamp.dir
    name = DIRECTION_NAMES[turn]
    left = name == "left"
    # Rechecked before every frame: TeslaAutoOvertake off, driver input, the opposite blinker, loss of raw blind-spot
    # clearance (warning or SNA), a new explicit CH block or hard veto, 0x311 hazards / opposite side, a stale 0x311, navigation,
    # 0x24A, traffic control, shouldStop, route-lane conflict, or a stopped lead abort the pulse and clear the HUD.
    if (not self.auto_overtake.enabled or not (car_control.enabled and car_control.latActive and cs.canValid) or
        driver_input(cs) or (cs.rightBlinker if left else cs.leftBlinker) or
        gate is None or not is_allowed(Action.OVERTAKE_PULSE, verdicts[turn]) or gate.ordinaryRoad is None or
        not self.stalk.warning_fresh(now_ns) or
        self._status_conflict(turn) or nav_active or ch_conflict):
      self._cancel_overtake()
      return []
    if not just_started:
      mid_reason = self.auto_overtake.mid_pulse_veto_reason(
        cs, gate, self.sm, now_ns, sm_now_ns, self.prefer_log_time,
        turn, traffic_control, route_decision)
      if mid_reason:
        self._cancel_overtake(mid_reason)
        return []
    return self.stalk.send(name, now_ns)

  def update(self, cs, car_control, now_ns: int, ch_available, sm_now_ns: int | None = None, gate=None,
             traffic_control=None) -> list:
    """ch_available(direction, now_ns): permissive CH gate (blocks only on fresh explicit CH block) for 0x24A pulses; every
    other side decision reads the gate's verdicts through ch_lane_gate.is_allowed.
    now_ns is the can clock (CH and stalk frames); sm_now_ns the SubMaster clock for model/nav freshness (defaults to now_ns).
    gate: TeslaChLaneGate.snapshot().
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
      self.nav_turn_signal.observe(self.sm['navStateSP'], self.physical_stalk, turn_speed)
    self.physical_stalk = False
    self._track_lamp(cs, now_ns)
    verdicts = self._verdicts(cs, gate)
    self._track_lane_change_completion(cs, car_control, now_ns, sm_now_ns, gate, verdicts)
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
      if self.overtake_turn:
        self._end_pulse()  # preempt() below clears the HUD
      self._clear_cancel()
      self.lamp.stop_ok = False
      self.auto_overtake.preempt()
      if ch_sends:
        self.nav_last_tap = now_ns
        ch_dir = {"left": LEFT, "right": RIGHT}.get(self.ch.pulse, 0)
        if ch_dir and ((self.lamp.owner, self.lamp.dir) != (Owner.CH, ch_dir) or self.lamp.abort_spent):
          self._start_pulse(Owner.CH, ch_dir, now_ns)  # once per pulse, not per frame
      return ch_sends
    ch_conflict = self._ch_conflict(now_ns)
    self._track_nav_stop(cs)
    L = self.lamp
    if turn_speed < TURN_MIN_SPEED and self.nav_turn_signal_pulse:
      self._end_pulse()
      L.verify_ns = 0
      if not L.stop_ok:
        own, opposite = (cs.leftBlinker, cs.rightBlinker) if L.dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
        if not L.tx:
          self.nav_turn_signal.rearm()
          self._release_nav()
        elif not (own or opposite) and not L.lease_lit:
          self.nav_turn_signal.rearm()
    if self.stopped and L.stop_ok and not L.stop_armed and not self.nav_turn:
      L.stop_armed = True
      self._arm_cancel(L.dir, "stop")
    if L.phase == Phase.CANCELLING:  # a start pulse never coexists with a cancel: starting one drops it
      sends = self._update_cancel(cs, car_control, now_ns)
      if sends or L.cancel_burst:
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
    nav_m = read_maneuver(nav, v_ego=turn_speed)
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
      if not ((self.route_advice_enabled or self.nav_side_enabled) and safe and car_control.enabled and nav_m.valid and
              nav_m.distance_m is not None and TURN_DISTANCE_M < nav_m.distance_m and
              turn_speed >= max(ROUTE_ADVICE_MIN_SPEED, self.lane_turn_speed_limit) and gate and gate.virtualLaneViewRange > 0 and
              gate.leftFork != FORK_SELECTED and gate.rightFork != FORK_SELECTED and
              self.stalk.warning_fresh(now_ns) and self.stalk.template_fresh(now_ns) and not blinkers and
              self.sm.valid.get('modelV2', False) and sm_fresh(self.sm,'modelV2',sm_now_ns,MODEL_FRESH_NS,self.prefer_log_time)):
        return False
      return is_allowed(Action.ROUTE_ADVICE, verdicts[d]) and lane_change_ok
    side_dir, side_kind = 0, 0
    if self.nav_side_enabled:
      lanes = (bool(gate.leftLaneExists), bool(gate.rightLaneExists)) if gate is not None and gate.lanesFresh else None
      side_dir, side_kind = self.nav_side.update(nav_m, turn_speed, lanes)
    else:
      self.nav_side.reset()
    def side_allowed(d, kind, mid_pulse=False):
      # A move is a lane change: the strict route-advice gate. The exit signal from the outermost lane is a junction tap.
      if kind == MOVE:
        return advice_allowed(d, mid_pulse)
      blinkers = (cs.rightBlinker if d == LEFT else cs.leftBlinker) if mid_pulse else (cs.leftBlinker or cs.rightBlinker)
      return (self.nav_side_enabled and fresh_nav and cs.canValid and car_control.enabled and not driver_input(cs) and not blinkers and
              is_allowed(Action.JUNCTION_TURN, verdicts[d]) and self.stalk.template_fresh(now_ns) and
              (mid_pulse or not self.stalk.warning_fresh(now_ns) or self.stalk.blinkers == 0))
    if (safe and not driver_paused and direction in (LEFT, RIGHT) and direction != ch_conflict and not self.nav_turn and
        now_ns - self.nav_last_tap >= SPACING_NS and model.navigationActive and model.navigationModel and
        not (cs.leftBlinker or cs.rightBlinker) and str(self.sm['modelV2'].meta.laneChangeState) == 'off' and
        is_allowed(Action.NAV_LANE_CHANGE, verdicts[direction])):
      self._start_nav(direction, now_ns, Owner.NAV_LC)
      self.nav_last_tap = now_ns
    elif (suggested and not driver_paused and not self.nav_turn and not self.nav_owned and L.phase != Phase.CANCELLING and
          not self.overtake_turn and self.ch.pending == "none" and not direction and not ch_conflict and
          now_ns-self.nav_last_tap >= SPACING_NS and now_ns-self.stalk.last_started_ns >= MIN_GAP_NS and advice_allowed(suggested)):
      self._start_nav(suggested, now_ns, Owner.ADVICE)
      self.route_advice.spend(now_ns)
      self.nav_last_tap = now_ns
    elif (side_dir and not driver_paused and not self.nav_turn and not self.nav_owned and L.phase != Phase.CANCELLING and
          not self.overtake_turn and self.ch.pending == "none" and not direction and not ch_conflict and
          now_ns-self.nav_last_tap >= SPACING_NS and now_ns-self.stalk.last_started_ns >= MIN_GAP_NS and side_allowed(side_dir, side_kind)):
      self._start_nav(side_dir, now_ns, Owner.NAV_SIDE)
      self.nav_side.spend(side_kind)
      self.nav_side_kind = side_kind
      self.nav_last_tap = now_ns
    elif not self.nav_turn and fresh_nav and cs.canValid and car_control.enabled and not driver_input(cs):
      # Navigation turn signal (xpilot): below lane-change speed, no lateral/model gates; panda still needs engagement.
      # An obstruction or a missing 0x249 template holds the tap without spending it.
      turn = self.nav_turn_signal.update(
        self.sm['navStateSP'], turn_speed, cs.leftBlinker or cs.rightBlinker, ch_conflict,
        lambda d: (is_allowed(Action.JUNCTION_TURN, verdicts[d]) and self.stalk.template_fresh(now_ns) and
                   (not self.stalk.warning_fresh(now_ns) or self.stalk.blinkers == 0)))
      if turn:
        self._start_nav(turn, now_ns, Owner.NAV_TURN)

    if L.lease_until:
      own, opposite = (cs.leftBlinker, cs.rightBlinker) if L.dir == LEFT else (cs.rightBlinker, cs.leftBlinker)
      if own and not opposite and not cs.steeringPressed:
        L.lease_lit = bool(L.tx)
        L.lease_until = max(L.lease_until, now_ns + NAV_OWN_HOLD_NS)
      # The driver's opposite blinker or steering (outside the tap) takes the signal back from navigation.
      if opposite or (cs.steeringPressed and not self.nav_turn) or now_ns >= L.lease_until:
        if L.owner == Owner.NAV_SIDE and (opposite or cs.steeringPressed):
          self.nav_side.pause()  # the driver declined this approach's move or exit signal
        self._release_nav()

    pulse_over = now_ns - L.since_ns >= PULSE_NS
    nav_dir = self.nav_turn
    if nav_dir:
      if L.owner == Owner.NAV_TURN:
        nav_obstructed = not is_allowed(Action.JUNCTION_TURN, verdicts[nav_dir])
        cancel = not self.nav_enabled or not car_control.enabled or driver_input(cs) or nav_obstructed
      elif L.owner == Owner.ADVICE:
        nav_obstructed = not advice_allowed(nav_dir, mid_pulse=True)
        cancel = (advice is None or advice.direction != nav_dir or nav_obstructed or driver_paused or
                  not 0 <= now_ns-advice.sampleMonoTime < 1_500_000_000 or
                  self.route_advice.spent != ((advice.pathId,advice.groupId,advice.segment,advice.link),nav_dir))
      elif L.owner == Owner.NAV_SIDE:
        nav_obstructed = not side_allowed(nav_dir, self.nav_side_kind, mid_pulse=True)
        if driver_input(cs):
          self.nav_side.pause()
        cancel = not self.nav_side_enabled or not car_control.enabled or driver_input(cs) or nav_obstructed
      else:
        nav_obstructed = not is_allowed(Action.NAV_LANE_CHANGE, verdicts[nav_dir])
        cancel = not safe or not fresh or not model.navigationActive or not model.navigationModel or nav_obstructed
      if (L.owner == Owner.NAV_TURN and L.lease_lit and cs.brakePressed and not cs.steeringPressed and
          not nav_obstructed and self.nav_enabled and car_control.enabled and nav_dir != ch_conflict):
        self._end_pulse()  # end the start pulse while braking, retain the confirmed lamp for the stop
      elif cancel or nav_dir == ch_conflict:
        self._release_nav()
      elif pulse_over:
        self._end_pulse()
        if L.owner == Owner.NAV_TURN and not L.tx:
          self._retry_nav_turn()  # no 0x249 frame reached the car
    # Auto-overtake only while 0x24A has nothing pending and navigation neither requests, signals nor owns the blinker,
    # and never against a valid, qualified AMap lane recommendation.
    route_valid = bool(suggested and nav_m.valid)
    nav_active = bool(self.nav_turn or self.nav_owned or direction in (LEFT, RIGHT) or
                      route_valid or self.ch.pending != "none")
    overtake_sends = self._update_overtake(cs, car_control, now_ns, gate, verdicts, ch_conflict, nav_active, sm_now_ns,
                                           traffic_control, route_decision)
    if not self.nav_turn:
      return overtake_sends
    name = DIRECTION_NAMES[L.dir]
    # 0x311 is optional for navigation, but a fresh status showing the other side or hazards aborts the pulse.
    if self.stalk.warning_fresh(now_ns):
      own_status, opposite_status = self.stalk.blinker_status(name)
      if opposite_status != 0 or own_status == 3:
        self._release_nav()
        return []
    sends = self.stalk.send(name, now_ns)
    L.tx += len(sends)
    return sends
