"""Thin card Adapter for Tesla state-machine context.

The vehicle state machine remains in opendbc. This Module supplies fresh
planner/control context and observes the original speed-wheel template without
adding Tesla branches throughout generic card.
"""

import time
from typing import Any

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signal_arbiter import TurnSignalArbiter
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import PEER_PARAM
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import TURN_LEFT, TURN_RIGHT

from openpilot.sunnypilot.selfdrive.car.tesla.ambient_lighting import AmbientLightingController
from openpilot.sunnypilot.selfdrive.car.tesla.control_profile import snapshot_as_dict
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode

from openpilot.sunnypilot.selfdrive.traffic_control.tesla_observer import (
  TeslaTrafficControlObserver, publish_tesla_traffic_control,
)


LANE_STATE_REASONS = {
  0: "Feature disabled", 1: "Road not suitable", 2: "Vehicle speed out of range", 3: "No lane markings", 4: "Stock Autopilot inactive",
  5: "Fork mode", 6: "Ultrasonic sensors not ready", 7: "Invalid mode", 8: "Only left lane change available", 9: "Only right lane change available",
  10: "Both lane changes available", 11: "Canceled: stock Autopilot inactive", 12: "Canceled: turn signal", 13: "Canceled: timeout",
  14: "Canceled: blind spot occupied", 15: "Canceled: invalid mode", 16: "Canceled: lane marking type", 17: "Canceled: fork available",
  18: "Visual localization lost", 19: "Canceled: ACC or Autosteer activation", 20: "Turn signal confirmation timed out",
  21: "Canceled: invalid behavior", 22: "Canceled: below minimum speed", 23: "Canceled: behavior changed", 24: "Lane change progress error too large",
  25: "Lane change confirmation timed out", 26: "Lane change requested before confirmation", 27: "Changing lanes left", 28: "Changing lanes right",
  29: "Left side blocked", 30: "Right side blocked", 31: "Canceled: gore area", 32: "Canceled: roadworks", 33: "Canceled: toll booth",
  34: "Canceled: sharp bend", 35: "Canceled: weather", 36: "Blind spot restriction", 37: "Canceled: hands off wheel",
  38: "No rear target", 39: "Source and target lanes merge", 40: "Canceled: deferred", 41: "Turn signal latch restriction",
  42: "Autopilot is canceling", 43: "Target lane is unstable", 63: "Unknown state",
}
LANE_STATE_NOT_BLOCKING = (0, 4)
OBSTACLE_REASONS = {11: "Waiting for left-side obstacle to clear", 12: "Waiting for right-side obstacle to clear",
                    13: "Waiting for left-front obstacle to clear", 14: "Waiting for right-front obstacle to clear",
                    22: "Left-side time-to-collision restriction", 24: "Right-side time-to-collision restriction"}

CONTEXT_STALE_S = 0.2
CH_FRESH_NS = 750_000_000
LIGHTING_STALE_NS = 2_000_000_000
LIGHTING_MESSAGE = "ID3F5VCFRONT_lighting"
DISPLAY_MESSAGE = "UI_status2"
CONTEXT_SERVICES = ("selfdriveStateSP", "modelV2", "modelDataV2SP", "bleTurnIntent", "navStateSP")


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

    self.lane_permission_check = True
    self.lane_obstacle_checks = dict.fromkeys(("TeslaLaneRequestCheck", "TeslaLaneSideCheck", "TeslaLaneFrontCheck", "TeslaLaneTtcCheck"), True)
    self.lane_status = 0
    self.lane_status_ns = 0
    self.request_status = 0
    self.auto_lane_status = 0
    self.auto_lane_status_ns = 0
    self.nav_param_ns = 0
    self.turn_signals = TurnSignalArbiter(submaster)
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
        self.turn_signals.observe_frame(mono_time, address, data, source)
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
    return sends + self.turn_signals.update(car_state, car_control, now_nanos, self.ch_available)

  def ch_available(self, direction: int, now_ns: int) -> bool:
    """Fresh CH 0x247 explicitly allows initiation on this side (-1 left, 1 right)."""
    return (0 < self.lane_status_ns <= now_ns and now_ns - self.lane_status_ns <= CH_FRESH_NS and
            self.lane_status in ((8, 10) if direction == -1 else (9, 10)))

  def service_params(self, params) -> None:
    now_ns = time.monotonic_ns()
    if now_ns - self.nav_param_ns >= 1_000_000_000:
      self.turn_signals.nav_enabled = params.get_bool("NavLaneChange")
      self.lane_permission_check = params.get("TeslaLanePermissionCheck", return_default=True)
      for key in self.lane_obstacle_checks:
        self.lane_obstacle_checks[key] = params.get(key, return_default=True)
      self.nav_param_ns = now_ns
    if self.enabled and not self._startup_configured:
      peer = params.get(PEER_PARAM, return_default=True)
      if peer:
        self.turn_signals.set_ble_peer(bool(self.car_interface.CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS), peer)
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
    fresh = 0 < self.lane_status_ns <= now and now - self.lane_status_ns <= CH_FRESH_NS
    auto_fresh = 0 < self.auto_lane_status_ns <= now and now - self.auto_lane_status_ns <= 750_000_000
    state_sp.laneChangeDisabledChecks = (["TeslaLanePermissionCheck"] if not self.lane_permission_check else []) + [
      key for key, enabled in self.lane_obstacle_checks.items() if not enabled]
    for side, available, request, obstacles in (("Left", (8, 10), 20, (11, 13, 22)),
                                                ("Right", (9, 10), 21, (12, 14, 24))):
      reasons = []
      ignored = []
      if fresh and self.request_status == request:
        (reasons if self.lane_obstacle_checks["TeslaLaneRequestCheck"] else ignored).append(f"0x247 request status={request}: {side} target vehicle too slow")
      if auto_fresh and self.auto_lane_status in obstacles:
        key = "TeslaLaneSideCheck" if self.auto_lane_status in (11, 12) else "TeslaLaneFrontCheck" if self.auto_lane_status in (13, 14) else "TeslaLaneTtcCheck"
        reason = f"0x399 lane change status={self.auto_lane_status}: {OBSTACLE_REASONS[self.auto_lane_status]}"
        (reasons if self.lane_obstacle_checks[key] else ignored).append(reason)
      setattr(state_sp, f"laneChange{side}Obstacle", bool(reasons))
      # Junction turns use physical obstruction states, not lane-change speed/line/AP requirements.
      turn_blocked = ((fresh and self.lane_status in (14, 36, 29 if side == "Left" else 30)) or
                      (auto_fresh and self.auto_lane_status in obstacles))
      if self.turn_signals.nav_owned and self.turn_signals.nav_turn_signal_pulse:
        nav = self.sm["navStateSP"]
        turn_blocked |= not (self.sm.valid["navStateSP"] and
                             0 <= now - self.sm.logMonoTime["navStateSP"] <= 500_000_000 and
                             nav.phoneLocationOk and nav.routeOk and not nav.rerouting and nav.hasNavState and
                             nav.navState.maneuverType in (TURN_LEFT if side == "Left" else TURN_RIGHT))
      setattr(state_sp, f"laneTurn{side}Blocked", turn_blocked)
      # Only an explicit, fresh CH 0x247 status blocks. Missing/expired data and states 0/4 (feature off /
      # stock AP inactive, normal while openpilot steers) stay visible as skipped but never block.
      if not fresh:
        ignored.insert(0, "0x247 data is stale" if self.lane_status_ns else "0x247 no valid data received")
      elif self.lane_status not in available:
        reason = f"0x247 availability={self.lane_status}: {LANE_STATE_REASONS.get(self.lane_status, 'Undefined state')}"
        explicit_block = self.lane_status not in LANE_STATE_NOT_BLOCKING
        (reasons if self.lane_permission_check and explicit_block else ignored).insert(0, reason)
      # A navigation-triggered signal never relies on missing CH data: it needs an explicit, fresh availability.
      if self.turn_signals.nav_owned and not self.ch_available(-1 if side == "Left" else 1, now):
        reasons.append("Navigation lane change: 0x247 has not confirmed availability")
      setattr(state_sp, f"laneChange{side}Allowed", not reasons)
      setattr(state_sp, f"laneChange{side}BlockReasons", reasons)
      setattr(state_sp, f"laneChange{side}IgnoredReasons", ignored)
    publish_tesla_traffic_control(
      state_sp,
      self.traffic_control_observer.snapshot(time.monotonic_ns() if now_ns is None else now_ns),
    )

  def update_context(self, now: float | None = None) -> None:
    ble = self.turn_signals.ble
    if ble is not None and self.sm.updated['bleTurnIntent']:
      intent = self.sm['bleTurnIntent']
      if (self.sm.valid['bleTurnIntent'] and intent.sourceAddress == ble.peer and
          intent.laneChangeReceivedNanos >= self.lane_status_ns):
        self.lane_status = intent.laneChangeState
        self.lane_status_ns = intent.laneChangeReceivedNanos
        self.request_status = intent.requestedBehaviorStatus
      else:
        self.lane_status_ns = 0
      if (self.sm.valid['bleTurnIntent'] and intent.sourceAddress == ble.peer and
          intent.autoLaneChangeReceivedNanos >= self.auto_lane_status_ns):
        self.auto_lane_status = intent.autoLaneChangeState
        self.auto_lane_status_ns = intent.autoLaneChangeReceivedNanos
      else:
        self.auto_lane_status_ns = 0
      ble.observe_intent(str(intent.direction), intent.receivedNanos, intent.sourceAddress, self.sm.valid['bleTurnIntent'])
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
