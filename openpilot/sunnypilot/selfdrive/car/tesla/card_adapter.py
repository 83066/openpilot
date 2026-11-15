"""Thin card Adapter for Tesla state-machine context.

The vehicle state machine remains in opendbc. This Module supplies fresh
planner/control context and observes the original speed-wheel template without
adding Tesla branches throughout generic card.
"""

import time
from typing import Any

from opendbc.can import CANParser
from opendbc.car.can_definitions import CanData
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, MIN_GAP_NS, PEER_PARAM, TeslaBleTurnSignals
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import SPACING_NS

from openpilot.sunnypilot.selfdrive.car.tesla.ambient_lighting import AmbientLightingController
from openpilot.sunnypilot.selfdrive.car.tesla.control_profile import snapshot_as_dict
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode

from openpilot.sunnypilot.selfdrive.traffic_control.tesla_observer import (
  TeslaTrafficControlObserver, publish_tesla_traffic_control,
)


CONTEXT_STALE_S = 0.2
LIGHTING_STALE_NS = 2_000_000_000
LIGHTING_MESSAGE = "ID3F5VCFRONT_lighting"
DISPLAY_MESSAGE = "UI_status2"
CONTEXT_SERVICES = ("selfdriveStateSP", "modelV2", "modelDataV2SP", "bleTurnIntent")


def longitudinal_context(sm, now: float) -> tuple[int, bool, bool, float, bool, bool, bool, float, bool, float, bool]:
  plan = sm["longitudinalPlanSP"]
  plan_source = int(getattr(plan.longitudinalPlanSource, "raw", plan.longitudinalPlanSource))
  plan_recv_time = float(sm.recv_time["longitudinalPlanSP"])
  plan_valid = (sm.seen["longitudinalPlanSP"] and sm.valid["longitudinalPlanSP"] and
                now - plan_recv_time <= CONTEXT_STALE_S)

  car_control = sm["carControl"]
  car_control_valid = (sm.seen["carControl"] and sm.valid["carControl"] and
                       now - sm.recv_time["carControl"] <= CONTEXT_STALE_S)
  lane_change_active = bool(car_control.leftBlinker or car_control.rightBlinker)

  selfdrive_state_sp = sm["selfdriveStateSP"]
  mads_state_valid = (sm.seen["selfdriveStateSP"] and sm.valid["selfdriveStateSP"] and
                      now - sm.recv_time["selfdriveStateSP"] <= CONTEXT_STALE_S)
  lateral_control_ready = ((car_control_valid and bool(car_control.latActive)) or
                           (mads_state_valid and bool(selfdrive_state_sp.mads.active)))

  return (plan_source, sm.updated["longitudinalPlanSP"], plan_valid, plan_recv_time,
          lane_change_active, car_control_valid, lateral_control_ready, now,
          bool(car_control.longActive), float(car_control.actuators.accel), car_control_valid)


def speed_limit_context(sm, now: float, assist_configured: bool | None = None) -> tuple[float, bool]:
  plan = sm["longitudinalPlanSP"]
  plan_recv_time = float(sm.recv_time["longitudinalPlanSP"])
  plan_valid = (sm.seen["longitudinalPlanSP"] and sm.valid["longitudinalPlanSP"] and
                now - plan_recv_time <= CONTEXT_STALE_S)
  resolver = plan.speedLimit.resolver
  limit_valid = bool(resolver.speedLimitValid or resolver.speedLimitLastValid)
  target = float(resolver.speedLimitFinalLast)
  configured = bool(plan.speedLimit.assist.enabled) if assist_configured is None else assist_configured
  valid = plan_valid and configured and limit_valid and target > 0.0
  return (target if valid else 0.0, valid)


class TeslaCardAdapter:
  SPEED_BUTTON_ADDRESS = 0x3C2
  VEHICLE_BUS = 1

  def __init__(self, brand: str, car_interface: Any, submaster: Any, params=None):
    self.enabled = brand == "tesla"
    self.car_interface = car_interface
    self.sm = submaster
    self.traffic_control_observer = TeslaTrafficControlObserver() if self.enabled else None
    self.lighting_parser = self._create_lighting_parser() if self.enabled else None
    self.speed_limit_assist_configured: bool | None = None
    self.ambient = AmbientLightingController() if self.enabled else None

    self.lane_parser = CANParser("tesla_model3_party", [("DAS_status", 0)], 2) if self.enabled else None
    self.lane_permission_check = self.lane_line_check = self.lane_obstacle_check = True
    self.lane_status = 31
    self.lane_status_ns = 0
    self.nav_enabled = False
    self.nav_param_ns = 0
    self.nav_template = None
    self.nav_template_ns = self.nav_sent_ns = self.nav_pulse_until = 0
    self.nav_last_tap = -SPACING_NS
    self.nav_turn = 0
    self.turn_signals = None
    self._startup_configured = False
    if params is not None:
      self.service_params(params)

  def _create_lighting_parser(self):
    try:
      from opendbc.can import CANParser
      from opendbc.car import Bus
      from opendbc.car.tesla.values import CANBUS, DBC

      fingerprint = self.car_interface.CP.carFingerprint
      return CANParser(DBC[fingerprint][Bus.adas], [(LIGHTING_MESSAGE, float("nan")), (DISPLAY_MESSAGE, float("nan"))], CANBUS.vehicle)
    except (AttributeError, KeyError):
      return None

  def _night_mode(self, now_ns: int) -> bool:
    if self.lighting_parser is None:
      return True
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

  def observe_can(self, can_list) -> list:
    if not self.enabled:
      return []

    if self.traffic_control_observer is not None:
      self.traffic_control_observer.update(can_list, time.monotonic_ns())
    if self.lighting_parser is not None:
      self.lighting_parser.update(can_list)

    state = getattr(self.car_interface, "CS", None)
    update_template = getattr(state, "update_speed_button_template", None)

    for mono_time, frames in can_list:
      for address, data, source in frames:
        if source == 2 and address == 0x39B and len(data) == 8:
          updated = self.lane_parser.update([(mono_time, [(address, data, source)])])
          self.lane_status = int(self.lane_parser.vl["DAS_status"]["DAS_autoLaneChangeState"])
          self.lane_status_ns = mono_time if address in updated else 0
        if self.turn_signals is not None:
          self.turn_signals.observe_frame(mono_time, address, data, source)
        if source == self.VEHICLE_BUS and address == 0x249:
          self.nav_template = bytes(data) if len(data) == 4 and data[2] & 0x0F == 0 else None
          self.nav_template_ns = mono_time
        if self.ambient is not None:
          self.ambient.observe_frame(mono_time, address, data, source)
        if update_template is not None and source == self.VEHICLE_BUS and address == self.SPEED_BUTTON_ADDRESS:
          update_template(data, mono_time)

    now_nanos = time.monotonic_ns()
    return self.ambient.take_can_sends(now_nanos)

  def control_sends(self, car_state, car_control, now_nanos: int) -> list:
    if not self.enabled:
      return []
    state = getattr(self.car_interface, "CS", None)
    left_level = int(getattr(state, "tesla_blindspot_left_level", 2 if getattr(car_state, "leftBlindspot", False) else 0))
    right_level = int(getattr(state, "tesla_blindspot_right_level", 2 if getattr(car_state, "rightBlindspot", False) else 0))
    self.ambient.update_blindspot(left_level, right_level, self._night_mode(now_nanos), now_nanos)
    sends = self.ambient.take_can_sends(now_nanos)
    if self.turn_signals is not None:
      allowed = (car_control.enabled and car_control.latActive and
                 not (car_state.steeringPressed or car_state.gasPressed or car_state.brakePressed))
      ble_sends = self.turn_signals.update(car_state, allowed, now_nanos)
      intent = self.sm['bleTurnIntent']
      ble_requested = (self.sm.valid['bleTurnIntent'] and intent.sourceAddress == self.turn_signals.peer and
                       0 < intent.receivedNanos <= now_nanos and now_nanos - intent.receivedNanos <= INTENT_FRESH_NS and
                       str(intent.direction) in ('left', 'right'))
      # A blocked BLE request must not be bypassed by a conflicting navigation request.
      if ble_requested or ble_sends or self.turn_signals.pulse != "none" or not self.turn_signals.enabled:
        self.nav_turn = 0
        if ble_sends:
          self.nav_last_tap = now_nanos
        return sends + ble_sends
      if not self.nav_turn and now_nanos - self.turn_signals.last_started_ns < MIN_GAP_NS:
        return sends
    model = self.sm['modelDataV2SP']
    cs = car_state
    safe = (self.nav_enabled and cs.canValid and car_control.latActive and
            not (cs.steeringPressed or cs.gasPressed or cs.brakePressed))
    fresh = (self.sm.valid['modelDataV2SP'] and
             0 <= now_nanos - self.sm.logMonoTime['modelDataV2SP'] <= 200_000_000)
    direction = model.navLaneChange if self.sm.updated['modelDataV2SP'] and fresh else 0
    if (safe and direction in (-1, 1) and not self.nav_turn and
        now_nanos - self.nav_last_tap >= SPACING_NS and model.navigationActive and model.navigationModel and
        not (cs.leftBlinker or cs.rightBlinker) and str(self.sm['modelV2'].meta.laneChangeState) == 'off'):
      self.nav_turn = 6 if direction == -1 else 2
      self.nav_pulse_until = now_nanos + 600_000_000
      self.nav_last_tap = now_nanos
      if self.turn_signals is not None:
        self.turn_signals.last_started_ns = now_nanos
    if (not safe or not fresh or not model.navigationActive or not model.navigationModel or now_nanos >= self.nav_pulse_until):
      self.nav_turn = 0
    if (self.nav_turn and self.nav_template is not None and self.nav_template_ns > self.nav_sent_ns and
        0 <= now_nanos - self.nav_template_ns <= 300_000_000):
      data = bytearray(self.nav_template)
      counter = (data[1] + 1) & 0x0F
      data[1] = (data[1] & 0xF0) | counter
      data[2] = (data[2] & 0xF8) | self.nav_turn
      crc = 0
      for value in (data[1] & 0xF0, data[2], data[3], 0):
        crc ^= value
        for _ in range(8):
          crc = ((crc << 1) ^ 0x2F) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
      data[0] = crc ^ (0x9B, 0xE8, 0x2A, 0xD3, 0xD3, 0x83, 0x4C, 0x5E, 0x3F, 0x5E, 0xE2, 0x28, 0x3A, 0x13, 0xAF, 0xCE)[counter]
      sends.append(CanData(0x249, bytes(data), self.VEHICLE_BUS))
      self.nav_sent_ns = self.nav_template_ns
    return sends

  def service_params(self, params) -> None:
    now_ns = time.monotonic_ns()
    if now_ns - self.nav_param_ns >= 1_000_000_000:
      self.nav_enabled = params.get_bool("NavLaneChange")
      self.lane_permission_check = params.get("TeslaLanePermissionCheck", return_default=True)
      self.lane_line_check = params.get("TeslaLaneLineCheck", return_default=True)
      self.lane_obstacle_check = params.get("TeslaLaneObstacleCheck", return_default=True)
      self.nav_param_ns = now_ns
    if self.enabled and not self._startup_configured:
      peer = params.get(PEER_PARAM, return_default=True)
      if peer:
        self.turn_signals = TeslaBleTurnSignals(bool(self.car_interface.CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS), peer)
      update_config = getattr(getattr(self.car_interface, "CS", None), "update_config", None)
      if update_config is not None:
        update_config(snapshot_as_dict(params))
      self._startup_configured = True
    self.speed_limit_assist_configured = params.get("SpeedLimitMode", return_default=True) == Mode.assist
    if self.ambient is not None:
      self.ambient.service_params(params)

  def publish_state(self, state_sp, now_ns: int | None = None) -> None:
    if self.traffic_control_observer is None:
      return
    now = time.monotonic_ns() if now_ns is None else now_ns
    fresh = 0 < self.lane_status_ns <= now and now - self.lane_status_ns <= 750_000_000
    checks_enabled = self.lane_permission_check or self.lane_line_check or self.lane_obstacle_check
    if not checks_enabled:
      left = right = True
    elif not fresh or self.lane_status == 31:
      left = right = False
    elif self.lane_status in (21, 26, 27):
      left = not self.lane_line_check or self.lane_status == 27
      right = not self.lane_line_check or self.lane_status == 26
    elif self.lane_status in (11, 12, 13, 14, 15, 16, 22, 23, 24, 25):
      left = not self.lane_obstacle_check or self.lane_status in (12, 14, 16, 24, 25)
      right = not self.lane_obstacle_check or self.lane_status in (11, 13, 15, 22, 23)
    else:
      # Disabled, no-lanes and OEM speed-unavailable do not veto SP.
      left = not self.lane_permission_check or self.lane_status in (0, 1, 5, 6, 8, 9)
      right = not self.lane_permission_check or self.lane_status in (0, 1, 5, 7, 8, 10)
    state_sp.laneChangeLeftAllowed = left
    state_sp.laneChangeRightAllowed = right
    publish_tesla_traffic_control(
      state_sp,
      self.traffic_control_observer.snapshot(time.monotonic_ns() if now_ns is None else now_ns),
    )

  def update_context(self, now: float | None = None) -> None:
    if self.turn_signals is not None and self.sm.updated['bleTurnIntent']:
      intent = self.sm['bleTurnIntent']
      self.turn_signals.observe_intent(str(intent.direction), intent.receivedNanos, intent.sourceAddress,
                                       self.sm.valid['bleTurnIntent'])
    state = getattr(self.car_interface, "CS", None)
    update_longitudinal = getattr(state, "update_longitudinal_context", None)
    if not self.enabled or update_longitudinal is None:
      return

    timestamp = time.monotonic() if now is None else now
    update_longitudinal(*longitudinal_context(self.sm, timestamp))

    update_speed_limit = getattr(state, "update_speed_limit_target", None)
    if update_speed_limit is not None:
      state.tesla_speed_limit_assist_enabled = self.speed_limit_assist_configured
      update_speed_limit(*speed_limit_context(self.sm, timestamp, self.speed_limit_assist_configured))
