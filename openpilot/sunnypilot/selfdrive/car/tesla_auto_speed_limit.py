"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tesla automatic speed limit: keeps the Tesla cruise set speed on the resolved speed limit by injecting single right
scroll wheel ticks (VCLEFT_switchStatus 0x3C2 mux 1) on the VEHICLE bus, closed loop on the cluster set speed.
Independent of SpeedLimitMode, but inert while Speed Limit Assist is selected so the two never fight.
The panda safety (tesla.h) only allows ticks copied from a fresh idle frame, rate limited, while controls are allowed.
"""
import math

from opendbc.car.can_definitions import CanData
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode

SWITCH_STATUS_ADDR = 0x3C2  # VCLEFT_switchStatus
DI_STATE_ADDR = 0x286  # DI_state
VEHICLE_BUS = 1
PARTY_BUS = 0

# every time is a CAN mono_time (ns), the clock of the can and longitudinalPlanSP logMonoTime
TEMPLATE_MAX_AGE_NS = 1_500_000_000
MIN_TX_INTERVAL_NS = 500_000_000
TARGET_STABLE_NS = 500_000_000
FEEDBACK_TIMEOUT_NS = 1_200_000_000
FEEDBACK_RETRY_COOLDOWN_NS = 2_000_000_000
MAX_FEEDBACK_RETRIES = 2
SPEED_AUTO_RESUME_GESTURE_NS = 1_500_000_000
PLAN_MAX_AGE_NS = 200_000_000
PLAN_FUTURE_SKEW_NS = 50_000_000
PARAMS_READ_INTERVAL_NS = 100_000_000
MAX_EXPECTED_TICK_DELTA = 2

KPH_TO_MS = 1. / 3.6
MPH_TO_MS = 0.44704
UNIT_TO_MS = {"KPH": KPH_TO_MS, "MPH": MPH_TO_MS}
# Tesla set speed range in display units, a limit outside it can't be reached and would retry forever
SET_SPEED_RANGE = {"KPH": (30, 140), "MPH": (18, 85)}


def create_speed_wheel_frame(template: bytes, tick: int) -> bytes:
  """The idle mux 1 frame with VCLEFT_swcRightScrollTicks set to tick (+1 or -1)"""
  if len(template) != 8 or (template[0] & 0x03) != 1 or (template[3] & 0x3F) != 0:
    raise ValueError("Tesla speed wheel template must be an idle 0x3C2 mux 1 frame")
  if tick not in (-1, 1):
    raise ValueError("Tesla speed wheel tick must be -1 or +1")
  data = bytearray(template)
  data[3] = (data[3] & 0xC0) | (tick & 0x3F)
  return bytes(data)


def to_display_speed(speed_ms: float, speed_units: str) -> int:
  return round(max(0., speed_ms) / UNIT_TO_MS[speed_units])


class TeslaAutoSpeedLimit:
  def __init__(self, params):
    self.params = params
    self._fallback_units = "KPH" if params.get_bool("IsMetric") else "MPH"
    self.speed_units: str | None = None  # DI_speedUnits, once seen

    self._last_can_mono_time = 0
    self._can_fresh = False
    self._template: bytes | None = None
    self._template_nanos = 0

    # physical right scroll wheel
    self._wheel_direction = 0
    self._wheel_nanos = 0
    self._resume_wait_idle = False
    self._wheel_event: str | None = None

    self._assist_mode = int(self.params.get("SpeedLimitMode", return_default=True) or 0) == Mode.assist
    self._params_thread_active = False
    self._mode_read_nanos: int | None = None

    self.manual_override_active = False
    self._resume_guard_until_nanos = 0
    self.sp_enabled_prev = False
    self.long_active_prev = False
    self.last_tx_nanos = 0
    self.current_display = 0
    self.target_display = 0
    self._reset()

  @property
  def units(self) -> str:
    return self.speed_units or self._fallback_units

  def _reset_pending(self) -> None:
    self.pending_since_nanos = 0
    self.pending_direction = 0
    self.pending_speed_display = 0

  def _reset(self) -> None:
    # gating and target loss keep the driver's override
    self._reset_pending()
    self.remaining_steps = 0
    self.feedback_blocked_signature: tuple[int, int] | None = None
    self.feedback_retry_after_nanos = 0
    self.feedback_retry_count = 0
    self.last_current_display: int | None = None
    self.planned_target_display = 0
    self.target_change_nanos = 0
    self.target_stabilizing = False

  def observe(self, can_list) -> None:
    """Walks every (mono_time, frames) of card's can_list in order"""
    self._can_fresh = bool(can_list)
    for mono_time, frames in can_list:
      if mono_time > self._last_can_mono_time:
        self._last_can_mono_time = mono_time
      for addr, dat, src in frames:
        # exact buses: the panda echoes our own TX with src | 0x80
        if src == VEHICLE_BUS and addr == SWITCH_STATUS_ADDR and len(dat) == 8 and (dat[0] & 0x03) == 1:
          self._observe_switch_status(mono_time, dat)
        elif src == PARTY_BUS and addr == DI_STATE_ADDR and len(dat) == 8:
          self.speed_units = "KPH" if dat[3] & 0x01 else "MPH"

  def _observe_switch_status(self, mono_time: int, dat: bytes) -> None:
    raw_tick = dat[3] & 0x3F  # VCLEFT_swcRightScrollTicks, signed 6 bit
    if raw_tick == 0:
      self._template = bytes(dat)
      self._template_nanos = mono_time
      self._resume_wait_idle = False
      return

    if self._resume_wait_idle:
      return  # trailing frames of the resume gesture

    direction = -1 if raw_tick & 0x20 else 1
    if (self._wheel_direction and direction != self._wheel_direction and
        0 <= mono_time - self._wheel_nanos <= SPEED_AUTO_RESUME_GESTURE_NS):
      self._wheel_event = "resume"
      self._resume_wait_idle = True
      self._wheel_direction = 0
    else:
      self._wheel_event = "manual"
      self._wheel_direction = direction
      self._wheel_nanos = mono_time

  def update_params(self) -> None:
    """Called from card's 10 Hz params_thread so the 100 Hz CAN loop does no Params I/O."""
    self._params_thread_active = True
    self._assist_mode = int(self.params.get("SpeedLimitMode", return_default=True) or 0) == Mode.assist

  def _update_mode(self, now_nanos: int) -> None:
    if self._params_thread_active:
      return
    if self._mode_read_nanos is None or now_nanos - self._mode_read_nanos >= PARAMS_READ_INTERVAL_NS:
      self._mode_read_nanos = now_nanos
      self._assist_mode = int(self.params.get("SpeedLimitMode", return_default=True) or 0) == Mode.assist

  @staticmethod
  def _plan_target(sm, now_nanos: int) -> float | None:
    if not sm.seen['longitudinalPlanSP'] or not sm.valid['longitudinalPlanSP']:
      return None
    plan_ts = sm.logMonoTime['longitudinalPlanSP']
    if plan_ts <= 0:
      return None
    age_ns = now_nanos - plan_ts
    if age_ns < -PLAN_FUTURE_SKEW_NS or age_ns > PLAN_MAX_AGE_NS:
      return None
    resolver = sm['longitudinalPlanSP'].speedLimit.resolver
    target = float(resolver.speedLimitFinal)
    if not resolver.speedLimitValid or not math.isfinite(target) or target <= 0.:
      return None
    return target

  def update(self, CS, CC, sm) -> list[CanData]:
    now_nanos = self._last_can_mono_time
    self._update_mode(now_nanos)

    wheel_event = self._wheel_event
    self._wheel_event = None
    manual_event = wheel_event == "manual"
    resume_event = wheel_event == "resume"

    sp_started = (CC.enabled and not self.sp_enabled_prev) or (CC.longActive and not self.long_active_prev)
    self.sp_enabled_prev = bool(CC.enabled)
    self.long_active_prev = bool(CC.longActive)
    if sp_started:
      self.manual_override_active = False
      self._reset()
      self._resume_guard_until_nanos = now_nanos + FEEDBACK_TIMEOUT_NS

    # physical gestures are consumed even while gated, so a latched override can always be cleared
    if resume_event:
      self.manual_override_active = False
      self._resume_guard_until_nanos = now_nanos + FEEDBACK_TIMEOUT_NS
    elif manual_event and not sp_started and CC.enabled and CS.cruiseState.enabled and not CC.cruiseControl.cancel:
      self.manual_override_active = True
      self._resume_guard_until_nanos = 0
      self._reset_pending()

    # Speed Limit Assist owns the set speed when selected or active
    assist_active = bool(sm.seen['longitudinalPlanSP'] and sm['longitudinalPlanSP'].speedLimit.assist.enabled)
    if self._assist_mode or assist_active:
      self._reset()
      return []

    if now_nanos <= 0 or not self._can_fresh:
      self._reset()
      return []

    # MISSING_DAS_SETTINGS cars always report invalidLkasSetting=False: accepted, the panda still requires controls_allowed
    if (not (CC.enabled and CC.longActive) or not CS.cruiseState.enabled or not CS.canValid or CS.brakePressed or
        CC.cruiseControl.cancel or CS.invalidLkasSetting or not math.isfinite(CS.cruiseState.speedCluster)):
      self._reset()
      return []

    target_speed = self._plan_target(sm, now_nanos)
    if target_speed is None:
      self._reset()
      return []

    units = self.units
    current_display = to_display_speed(CS.cruiseState.speedCluster, units)
    min_display, max_display = SET_SPEED_RANGE[units]
    target_display = min(max(to_display_speed(target_speed, units), min_display), max_display)
    self.current_display = current_display
    self.target_display = target_display
    signature = (target_display, current_display)

    target_changed = target_display != self.planned_target_display
    if target_changed:
      self._reset_pending()
      self.feedback_blocked_signature = None
      self.feedback_retry_after_nanos = 0
      self.feedback_retry_count = 0
      self.planned_target_display = target_display
      self.target_change_nanos = now_nanos
      # wait for the resolver to settle (e.g. limit then offset), so no wrong direction tick is sent
      self.target_stabilizing = True

    resume_guard_active = now_nanos < self._resume_guard_until_nanos
    external_speed_change = (self.last_current_display is not None and current_display != self.last_current_display and
                             not self.pending_direction and self.feedback_blocked_signature is None and
                             not self.target_stabilizing and not resume_guard_active and
                             not target_changed and not manual_event and not resume_event)
    self.last_current_display = current_display
    if external_speed_change:
      self.manual_override_active = True

    if self.manual_override_active:
      self.remaining_steps = 0
      return []

    if self.target_stabilizing:
      if now_nanos - self.target_change_nanos < TARGET_STABLE_NS:
        self.remaining_steps = target_display - current_display
        return []
      self.target_stabilizing = False

    if self.pending_direction:
      feedback_delta = current_display - self.pending_speed_display
      feedback_timed_out = now_nanos - self.pending_since_nanos >= FEEDBACK_TIMEOUT_NS
      if feedback_delta == 0 and not feedback_timed_out:
        return []
      expected_dir = self.pending_direction
      self._reset_pending()
      if feedback_delta == 0:
        self.feedback_blocked_signature = signature
        self.feedback_retry_after_nanos = now_nanos + FEEDBACK_RETRY_COOLDOWN_NS
        return []
      signed_delta = feedback_delta * expected_dir
      if signed_delta <= 0 or signed_delta > MAX_EXPECTED_TICK_DELTA:
        # Incompatible speed jump (e.g. driver changed speed on screen): latch manual override
        self.manual_override_active = True
        self.remaining_steps = 0
        return []
      self.feedback_retry_count = 0

    if self.feedback_blocked_signature is not None:
      if signature == self.feedback_blocked_signature:
        if now_nanos < self.feedback_retry_after_nanos or self.feedback_retry_count >= MAX_FEEDBACK_RETRIES:
          return []
        self.feedback_retry_count += 1
      else:
        self.feedback_retry_count = 0
      self.feedback_blocked_signature = None
      self.feedback_retry_after_nanos = 0

    self.remaining_steps = target_display - current_display
    if self.remaining_steps == 0:
      return []
    if self.last_tx_nanos and now_nanos - self.last_tx_nanos < MIN_TX_INTERVAL_NS:
      return []

    # The panda keeps its own template with µs timestamps: if another left stalk switch toggles in the same instant,
    # its template can be newer than ours. It then drops the frame harmlessly and the feedback timeout retries.
    if self._template is None or now_nanos - self._template_nanos > TEMPLATE_MAX_AGE_NS:
      return []

    direction = 1 if self.remaining_steps > 0 else -1
    self.last_tx_nanos = now_nanos
    self.pending_since_nanos = now_nanos
    self.pending_direction = direction
    self.pending_speed_display = current_display
    return [CanData(SWITCH_STATUS_ADDR, create_speed_wheel_frame(self._template, direction), VEHICLE_BUS)]
