"""Thin card Adapter for Tesla state-machine context.

The vehicle state machine remains in opendbc. This Module supplies fresh
planner/control context and observes the original speed-wheel template without
adding Tesla branches throughout generic card.
"""

import time
from typing import Any, NamedTuple

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.sunnypilot.common.clock import boottime_ns
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import (CH_ADDRESSES, CH_BUS1_REMAP, DAS_STATUS_ADDRESS, DAS_STATUS_BUS,
                                                                    VISUAL_DEBUG_ADDRESS as CH_INTENT_ADDRESS, TeslaChLaneGate,
                                                                    valid_tesla_checksum)
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signal_arbiter import TurnSignalArbiter
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, decode_intent
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import (DIRECTION_CODES as OVERTAKE_DIRECTION_CODES,
                                                                          MIN_SPEED_KPH_MAX, MIN_SPEED_KPH_MIN)

from openpilot.sunnypilot.selfdrive.car.tesla.ambient_lighting import AmbientLightingController
from openpilot.sunnypilot.selfdrive.car.tesla.control_profile import snapshot_as_dict

from openpilot.sunnypilot.selfdrive.traffic_control.tesla_observer import (
  TeslaTrafficControlObserver, publish_tesla_traffic_control,
)


CONTEXT_STALE_S = 0.2
LIGHTING_STALE_NS = 2_000_000_000
LIGHTING_MESSAGE = "ID3F5VCFRONT_lighting"
DISPLAY_MESSAGE = "UI_status2"
CONTEXT_SERVICES = ("selfdriveStateSP", "radarState", "modelV2", "modelDataV2SP", "navStateSP", "routeLaneAdvice")
# Stock Chassis bus frames arrive wired on Panda bus 1 under CH_BUS1_REMAP IDs (0x600-0x608), or over BLE
# (ch_can_bled -> bleTurnIntent). Bus 1 is the Vehicle bus, whose own 0x24A (1 byte) and 0x399 (3 bytes) must not be read
# as CH frames, so only remapped IDs are CH frames there. Only 8-byte frames are CH frames.
CH_BLE_SOURCE = 64  # pseudo can source; pandad sources are 0-3, +128 returned, +192 rejected
CH_DLC = 8
# A valid wired frame this recent (can clock) mutes BLE CH frames and BLE disconnects: never mix two links' counters.
CH_WIRED_PRIORITY_NS = 2_000_000_000
DIRECTION_CODES = {"invalid": 0, "none": 0, "left": 1, "right": 2}


# Now on the can clock. pandad stamps can with nanos_since_boot() (CLOCK_BOOTTIME), which runs ahead of
# CLOCK_MONOTONIC (time.monotonic_ns, SubMaster) after a suspend; frame ages must be measured on the same clock.
can_now_ns = boottime_ns


class LongitudinalContext(NamedTuple):
  """Positional arguments of CarState.update_longitudinal_context, in its signature order."""
  plan_source: int
  plan_updated: bool
  plan_valid: bool
  plan_recv_time: float
  lane_change_active: bool
  lane_change_valid: bool
  lateral_control_ready: bool
  now: float
  sp_long_active: bool
  sp_requested_accel: float
  sp_longitudinal_context_valid: bool


def _plan_valid(sm, now: float) -> bool:
  return (sm.seen["longitudinalPlanSP"] and sm.valid["longitudinalPlanSP"] and
          now - float(sm.recv_time["longitudinalPlanSP"]) <= CONTEXT_STALE_S)


def longitudinal_context(sm, now: float) -> LongitudinalContext:
  plan = sm["longitudinalPlanSP"]
  plan_source = int(getattr(plan.longitudinalPlanSource, "raw", plan.longitudinalPlanSource))

  car_control = sm["carControl"]
  car_control_valid = (sm.seen["carControl"] and sm.valid["carControl"] and
                       now - sm.recv_time["carControl"] <= CONTEXT_STALE_S)
  lane_change_active = bool(car_control.leftBlinker or car_control.rightBlinker)

  selfdrive_state_sp = sm["selfdriveStateSP"]
  mads_state_valid = (sm.seen["selfdriveStateSP"] and sm.valid["selfdriveStateSP"] and
                      now - sm.recv_time["selfdriveStateSP"] <= CONTEXT_STALE_S)
  lateral_control_ready = ((car_control_valid and bool(car_control.latActive)) or
                           (mads_state_valid and bool(selfdrive_state_sp.mads.active)))

  return LongitudinalContext(plan_source, sm.updated["longitudinalPlanSP"], _plan_valid(sm, now),
                             float(sm.recv_time["longitudinalPlanSP"]), lane_change_active, car_control_valid,
                             lateral_control_ready, now, bool(car_control.longActive),
                             float(car_control.actuators.accel), car_control_valid)


def speed_limit_context(sm, now: float, enabled: bool) -> tuple[float, bool]:
  plan = sm["longitudinalPlanSP"]
  target = float(plan.speedLimit.teslaTarget)
  valid = _plan_valid(sm, now) and enabled and target > 0.0
  return (target if valid else 0.0, valid)


def ble_can_list(messages) -> list:
  """bleTurnIntent messages, in arrival order, as can_list entries on CH_BLE_SOURCE stamped on the can clock.
  An invalid message (ESP32 BOOT / BUS_OFF, BLE disconnect) becomes an empty 0x24A: like any wrong-length CH frame it
  disarms the intent, and cached gate frames expire on their own."""
  entries = []
  for message in messages:
    ble = message.bleTurnIntent
    if not message.valid:
      entries.append((0, [(CH_INTENT_ADDRESS, b"", CH_BLE_SOURCE)]))
    elif ble.chFlags == 0:
      entries.append((ble.chReceivedNanos, [(ble.chAddress, bytes(ble.chData), CH_BLE_SOURCE)]))
  return entries


class TeslaCardAdapter:
  SPEED_BUTTON_ADDRESS = 0x3C2
  VEHICLE_BUS = 1

  def __init__(self, brand: str, car_interface: Any, submaster: Any, params=None, prefer_log_time: bool = False):
    """prefer_log_time: replay, where the SubMaster clock passed in is recorded log time (see sm_fresh)."""
    self.enabled = brand == "tesla"
    self.car_interface = car_interface
    self.sm = submaster
    self.traffic_control_observer = TeslaTrafficControlObserver() if self.enabled else None
    self.lighting_parser = self._create_lighting_parser() if self.enabled else None
    self.speed_limit_config = (False, 1)
    self.ambient = AmbientLightingController() if self.enabled else None

    self.lane_gate = TeslaChLaneGate(submaster, prefer_log_time)
    self._last_wired_ch_ns = 0  # can clock of the newest 8-byte wired (bus 1 remapped) CH frame
    self.nav_param_ns = 0
    self.turn_signals = TurnSignalArbiter(submaster, prefer_log_time)
    self._startup_configured = False
    # The params thread only publishes an immutable snapshot; the card thread applies it (no reset mid-update).
    self._pending_ch_config: tuple | None = None
    self._applied_ch_config: tuple | None = None
    if params is not None:
      self.service_params(params)
      self._apply_pending_config()

  def defer_controls_ready(self, car_state) -> bool:
    """Keep panda out of SAFETY_TESLA (relay closed) while an OEM TACC/Autopilot session that was engaged
    before sunnypilot finished starting is still running, e.g. engaged right after leaving Park offroad."""
    return self.enabled and car_state.cruiseState.enabled

  def _create_lighting_parser(self):
    try:
      from opendbc.can import CANParser
      from opendbc.car import Bus
      from opendbc.car.tesla.values import CANBUS, DBC

      fingerprint = self.car_interface.CP.carFingerprint
      return CANParser(DBC[fingerprint][Bus.adas], [(LIGHTING_MESSAGE, float("nan")), (DISPLAY_MESSAGE, float("nan"))], CANBUS.vehicle)
    except (AttributeError, KeyError):
      return None

  def _night_mode(self, now_ns: int | None = None) -> bool:
    if self.lighting_parser is None:
      return True
    now_ns = can_now_ns() if now_ns is None else now_ns  # lighting frames carry can-clock timestamps
    timestamp = self.lighting_parser.ts_nanos.get(DISPLAY_MESSAGE, {}).get("UI_displayInDarkMode", 0)
    if timestamp > 0 and 0 <= now_ns - timestamp <= LIGHTING_STALE_NS:
      return bool(self.lighting_parser.vl[DISPLAY_MESSAGE]["UI_displayInDarkMode"])
    timestamps = self.lighting_parser.ts_nanos.get(LIGHTING_MESSAGE, {})
    timestamp = max(timestamps.values(), default=0)
    if timestamp <= 0 or not 0 <= now_ns - timestamp <= LIGHTING_STALE_NS:
      return True
    values = self.lighting_parser.vl[LIGHTING_MESSAGE]
    low_beam_on = (int(values["VCFRONT_lowBeamLeftStatus"]) == 1 or
                   int(values["VCFRONT_lowBeamRightStatus"]) == 1)
    return low_beam_on and not bool(values["VCFRONT_lowBeamsOnForDRL"])

  def observe_can(self, can_list, now_ns: int | None = None, ble_messages=()) -> list:
    if not self.enabled:
      return []
    self._apply_pending_config()
    now_ns = can_now_ns() if now_ns is None else now_ns

    if self.traffic_control_observer is not None:
      self.traffic_control_observer.update(can_list, now_ns)
    if self.lighting_parser is not None:
      self.lighting_parser.update(can_list)

    state = getattr(self.car_interface, "CS", None)
    update_template = getattr(state, "update_speed_button_template", None)

    for mono_time, frames in can_list + ble_can_list(ble_messages):
      for address, data, source in frames:
        if source == self.VEHICLE_BUS and address in CH_BUS1_REMAP:
          if len(data) == CH_DLC and self.lane_gate.enabled:
            self._last_wired_ch_ns = max(self._last_wired_ch_ns, mono_time)
          self._observe_ch(mono_time, CH_BUS1_REMAP[address], data)
        elif source == CH_BLE_SOURCE and address in CH_ADDRESSES:
          if not self._wired_ch_active(mono_time or now_ns, now_ns):  # invalid BLE entries carry mono_time 0
            self._observe_ch(mono_time, address, data)
        elif (source, address) == (DAS_STATUS_BUS, DAS_STATUS_ADDRESS) and len(data) == CH_DLC and valid_tesla_checksum(address, data):
          # Native DAS_status: the only blind-spot source. DAS_blindSpotRearLeft bits 4..5, ...Right bits 6..7.
          self.lane_gate.observe_das_status((data[0] >> 4) & 3, (data[0] >> 6) & 3, mono_time)
        self.turn_signals.observe_frame(mono_time, address, data, source)
        if self.ambient is not None:
          self.ambient.observe_frame(mono_time, address, data, source)
        if update_template is not None and source == self.VEHICLE_BUS and address == self.SPEED_BUTTON_ADDRESS:
          update_template(data, mono_time)

    return self.ambient.take_can_sends(now_ns)

  def _wired_ch_active(self, frame_ns: int, now_ns: int) -> bool:
    """A delayed BLE frame older than the newest wired one (negative age) is muted too."""
    last = self._last_wired_ch_ns
    return 0 < last <= now_ns and frame_ns - last <= CH_WIRED_PRIORITY_NS

  def _observe_ch(self, mono_time: int, address: int, data: bytes) -> None:
    if not self.lane_gate.enabled:
      return
    if len(data) != CH_DLC:
      self.lane_gate.rejected_frames += 1
      if address == CH_INTENT_ADDRESS:
        self.turn_signals.ch.reject()
      return  # never parsed; cached lane gate frames keep their own timestamps and expire on their own
    if address == CH_INTENT_ADDRESS:
      self.turn_signals.ch.observe_intent(decode_intent(data), mono_time)
    self.lane_gate.observe_status(address, data, mono_time)  # 0x24A also carries read-only planner diagnostics

  def configure_ch(self, enabled: bool, turn_signal: bool, auto_overtake: bool = False) -> None:
    """TeslaChCan selects wired bus 1 (preferred) or BLE CH frames; 0x24A may also pulse 0x249 when the CH_TURN_SIGNAL CarParamsSP flag is set.
    TeslaAutoOvertake needs both."""
    if not enabled:
      self._last_wired_ch_ns = 0
    if not enabled and self.lane_gate.enabled:
      self.lane_gate.reset()
      self.turn_signals.ch.reset()
    self.lane_gate.enabled = enabled
    self.turn_signals.ch.enabled = enabled and turn_signal
    self.turn_signals.auto_overtake.set_enabled(enabled and turn_signal and auto_overtake)

  def control_sends(self, car_state, car_control, now_nanos: int | None = None, sm_now_ns: int | None = None) -> list:
    """now_nanos: can clock (default can_now_ns()); sm_now_ns: SubMaster clock (default now_nanos if given, else monotonic)."""
    if not self.enabled:
      return []
    self._apply_pending_config()
    if sm_now_ns is None:
      sm_now_ns = time.monotonic_ns() if now_nanos is None else now_nanos
    now_nanos = can_now_ns() if now_nanos is None else now_nanos
    state = getattr(self.car_interface, "CS", None)
    cs_levels = (getattr(state, "tesla_blindspot_left_level", None), getattr(state, "tesla_blindspot_right_level", None))
    left_level = int(cs_levels[0] if cs_levels[0] is not None else 2 if getattr(car_state, "leftBlindspot", False) else 0)
    right_level = int(cs_levels[1] if cs_levels[1] is not None else 2 if getattr(car_state, "rightBlindspot", False) else 0)
    self.ambient.update_blindspot(left_level, right_level, self._night_mode(now_nanos), now_nanos)
    sends = self.ambient.take_can_sends(now_nanos)
    gate = self.lane_gate.snapshot(now_nanos, cs_levels)
    traffic_control = self.traffic_control_observer.snapshot(now_nanos) if self.traffic_control_observer is not None else None
    return sends + self.turn_signals.update(car_state, car_control, now_nanos, self.lane_gate.ch_available, sm_now_ns, gate,
                                            self.lane_gate.turn_available, traffic_control=traffic_control)

  def _apply_pending_config(self) -> None:
    """Card thread only: apply the newest params snapshot once."""
    config = self._pending_ch_config  # one atomic read; a newer snapshot is applied on the next call
    if config is None or config is self._applied_ch_config:
      return
    nav_enabled, checks, near_side_raw, ch_enabled, turn_signal, overtake_min_speed_kph, advice_enabled, lane_turn_speed_limit, auto_overtake = config
    self.turn_signals.nav_enabled = nav_enabled
    self.turn_signals.route_advice_enabled = advice_enabled
    self.turn_signals.lane_turn_speed_limit = lane_turn_speed_limit
    self.turn_signals.auto_overtake.set_min_speed_kph(overtake_min_speed_kph)
    self.lane_gate.apply_config(checks, near_side_raw)
    if self.enabled:
      self.configure_ch(ch_enabled, turn_signal, auto_overtake)
    self._applied_ch_config = config

  def service_params(self, params) -> None:
    now_ns = time.monotonic_ns()
    if now_ns - self.nav_param_ns >= 1_000_000_000:
      cp_sp = getattr(self.car_interface, "CP_SP", None)
      turn_signal = cp_sp is not None and bool(cp_sp.flags & TeslaFlagsSP.CH_TURN_SIGNAL)
      checks, near_side_raw = self.lane_gate.read_params(params)
      min_speed_kph = int(params.get("TeslaAutoOvertakeMinSpeedKph", return_default=True) or MIN_SPEED_KPH_MIN)
      min_speed_kph = max(MIN_SPEED_KPH_MIN, min(MIN_SPEED_KPH_MAX, min_speed_kph))
      lane_turn_limit = (min(20.0, float(params.get("LaneTurnValue", return_default=True) or 0.0)) * 0.44704
                         if params.get_bool("LaneTurnDesire") else 0.0)
      # auto_overtake stays last: callers read _applied_ch_config[-1]
      self._pending_ch_config = (params.get_bool("NavLaneChange"), checks, near_side_raw,
                                 params.get_bool("TeslaChCan"), turn_signal, min_speed_kph,
                                 params.get_bool("BydRouteLaneSignals"), lane_turn_limit, params.get_bool("TeslaAutoOvertake"))
      self.nav_param_ns = now_ns
    if self.enabled and not self._startup_configured:
      update_config = getattr(getattr(self.car_interface, "CS", None), "update_config", None)
      if update_config is not None:
        update_config(snapshot_as_dict(params))
      self._startup_configured = True
    if self.enabled:
      self.speed_limit_config = (params.get("TeslaSpeedLimitEnabled", return_default=True),
                                 params.get("TeslaSpeedLimitStep", return_default=True))
    if self.ambient is not None:
      self.ambient.service_params(params)

  def publish_state(self, state_sp, now_ns: int | None = None, sm_now_ns: int | None = None) -> None:
    """now_ns: can clock (default can_now_ns()); sm_now_ns: SubMaster clock (default now_ns if given, else monotonic)."""
    if self.traffic_control_observer is None:
      return
    self._apply_pending_config()
    if sm_now_ns is None:
      sm_now_ns = time.monotonic_ns() if now_ns is None else now_ns
    now = can_now_ns() if now_ns is None else now_ns
    self.lane_gate.publish(state_sp, now, self.turn_signals.nav_owned, self.turn_signals.nav_turn_signal_pulse, sm_now_ns)
    ch, gate = self.turn_signals.ch, state_sp.teslaLaneGate
    gate.navDriverPaused = self.turn_signals.nav_turn_signal.driver_paused or (self.turn_signals.route_advice_enabled and self.turn_signals.route_advice.paused is not None)
    gate.turnSignalEnabled = ch.enabled
    gate.turnIntent = DIRECTION_CODES[ch.direction]
    gate.turnIntentFresh = 0 < ch.received_ns <= now and now - ch.received_ns <= INTENT_FRESH_NS
    gate.turnArmed = ch.armed
    gate.turnPending = DIRECTION_CODES[ch.pulse if ch.pulse != "none" else ch.pending]
    overtake = self.turn_signals.auto_overtake
    gate.autoOvertakeState, gate.autoOvertakeReason = int(overtake.state), int(overtake.reason)
    gate.autoOvertakeDirection = OVERTAKE_DIRECTION_CODES[overtake.direction]
    publish_tesla_traffic_control(
      state_sp,
      self.traffic_control_observer.snapshot(now),
    )

  def update_context(self, now: float | None = None) -> None:
    state = getattr(self.car_interface, "CS", None)
    update_longitudinal = getattr(state, "update_longitudinal_context", None)
    if not self.enabled or update_longitudinal is None:
      return

    timestamp = time.monotonic() if now is None else now
    update_longitudinal(*longitudinal_context(self.sm, timestamp))

    update_speed_limit = getattr(state, "update_speed_limit_target", None)
    if update_speed_limit is not None:
      state.tesla_speed_limit_assist_enabled, state.tesla_speed_limit_step = self.speed_limit_config
      update_speed_limit(*speed_limit_context(self.sm, timestamp, state.tesla_speed_limit_assist_enabled))
