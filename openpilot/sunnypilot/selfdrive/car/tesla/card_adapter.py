"""Thin card Adapter for Tesla state-machine context.

The vehicle state machine remains in opendbc. This Module supplies fresh
planner/control context and observes the original speed-wheel template without
adding Tesla branches throughout generic card.
"""

import time
from typing import Any

from opendbc.car.can_definitions import CanData
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_FRESH_NS, PEER_PARAM, TeslaBleTurnSignals
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import SPACING_NS, TURN_LEFT, TURN_RIGHT, TurnSignal

from openpilot.sunnypilot.selfdrive.car.tesla.ambient_lighting import AmbientLightingController
from openpilot.sunnypilot.selfdrive.car.tesla.control_profile import snapshot_as_dict
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode

from openpilot.sunnypilot.selfdrive.traffic_control.tesla_observer import (
  TeslaTrafficControlObserver, publish_tesla_traffic_control,
)


LANE_STATE_REASONS = {
  0: "功能禁用", 1: "道路不适用", 2: "车速不满足", 3: "无车道线", 4: "原车未激活",
  5: "岔路模式", 6: "超声波未就绪", 7: "模式无效", 8: "仅左侧可用", 9: "仅右侧可用",
  10: "双侧可用", 11: "原车失活中止", 12: "转向灯原因中止", 13: "超时中止",
  14: "盲区占用中止", 15: "模式无效中止", 16: "车道线类型中止", 17: "岔路可用中止",
  18: "视觉定位丢失", 19: "ACC/自动转向激活中止", 20: "转向灯确认超时",
  21: "行为无效中止", 22: "低于最低速度中止", 23: "行为变化中止", 24: "变道进度误差过大",
  25: "变道确认超时", 26: "确认前请求变道", 27: "正在左变道", 28: "正在右变道",
  29: "左侧受阻", 30: "右侧受阻", 31: "导流区中止", 32: "施工中止", 33: "收费站中止",
  34: "急弯中止", 35: "天气原因中止", 36: "盲区限制", 37: "未握方向盘中止",
  38: "无后方目标", 39: "源/目标车道合并", 40: "暂缓中止", 41: "转向灯锁存限制",
  42: "Autopilot 正在中止", 43: "目标车道不稳定", 63: "未知状态",
}
LANE_STATE_NOT_BLOCKING = (0, 4)
OBSTACLE_REASONS = {11: "等待左侧障碍物通过", 12: "等待右侧障碍物通过",
                    13: "等待左前方障碍物通过", 14: "等待右前方障碍物通过",
                    22: "左侧车辆碰撞时间受限", 24: "右侧车辆碰撞时间受限"}

CONTEXT_STALE_S = 0.2
CH_FRESH_NS = 750_000_000
NAV_OWN_HOLD_NS = 1_000_000_000  # a navigation tap owns the blinker until it has been off this long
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
    self.nav_enabled = False
    self.nav_param_ns = 0
    self.nav_template = None
    self.nav_template_ns = self.nav_sent_ns = self.nav_pulse_until = 0
    self.nav_last_tap = -SPACING_NS
    self.nav_turn = 0
    self.nav_turn_signal = TurnSignal()
    self.nav_turn_signal_pulse = False
    self.nav_own_until = 0
    self.nav_owned = False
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
    ble_conflict = 0  # navigation direction (-1 left, 1 right) that a fresh BLE request for the other side forbids
    if self.turn_signals is not None:
      allowed = (car_control.enabled and car_control.latActive and
                 not (car_state.steeringPressed or car_state.gasPressed or car_state.brakePressed))
      ble_sends = self.turn_signals.update(car_state, allowed, now_nanos)
      intent = self.sm['bleTurnIntent']
      ble_requested = (self.sm.valid['bleTurnIntent'] and intent.sourceAddress == self.turn_signals.peer and
                       0 < intent.receivedNanos <= now_nanos and now_nanos - intent.receivedNanos <= INTENT_FRESH_NS and
                       str(intent.direction) in ('left', 'right'))
      # BLE wins while it signals. A fresh but blocked BLE request only blocks navigation in the opposite direction.
      if ble_sends or self.turn_signals.pulse != "none":
        self.nav_turn = 0
        self.nav_own_until, self.nav_owned = 0, False
        if ble_sends:
          self.nav_last_tap = now_nanos
        return sends + ble_sends
      if ble_requested:
        ble_conflict = 1 if str(intent.direction) == 'left' else -1
    model = self.sm['modelDataV2SP']
    cs = car_state
    safe = (self.nav_enabled and cs.canValid and car_control.latActive and
            not (cs.steeringPressed or cs.gasPressed or cs.brakePressed))
    fresh = (self.sm.valid['modelDataV2SP'] and
             0 <= now_nanos - self.sm.logMonoTime['modelDataV2SP'] <= 200_000_000)
    direction = model.navLaneChange if self.sm.updated['modelDataV2SP'] and fresh else 0
    if (safe and direction in (-1, 1) and direction != ble_conflict and not self.nav_turn and
        now_nanos - self.nav_last_tap >= SPACING_NS and model.navigationActive and model.navigationModel and
        not (cs.leftBlinker or cs.rightBlinker) and str(self.sm['modelV2'].meta.laneChangeState) == 'off' and
        self.ch_available(direction, now_nanos)):
      self.nav_turn = 6 if direction == -1 else 2
      self.nav_own_until = now_nanos + NAV_OWN_HOLD_NS
      self.nav_pulse_until = now_nanos + 600_000_000
      self.nav_last_tap = now_nanos
      self.nav_turn_signal_pulse = False
      if self.turn_signals is not None:
        self.turn_signals.last_started_ns = now_nanos
    elif (not self.nav_turn and self.nav_enabled and cs.canValid and car_control.enabled and self.sm.valid['navStateSP'] and
          0 <= now_nanos - self.sm.logMonoTime['navStateSP'] <= 500_000_000):
      # Navigation turn signal (xpilot): below lane-change speed, no lateral/model gates; panda still needs engagement.
      turn = self.nav_turn_signal.update(self.sm['navStateSP'], cs.vEgo, cs.leftBlinker or cs.rightBlinker, ble_conflict)
      if turn:
        self.nav_turn = 6 if turn == -1 else 2
        self.nav_pulse_until = now_nanos + 600_000_000
        self.nav_turn_signal_pulse = True
        self.nav_own_until = now_nanos + NAV_OWN_HOLD_NS
        if self.turn_signals is not None:
          self.turn_signals.last_started_ns = now_nanos
    if self.nav_own_until and (cs.leftBlinker or cs.rightBlinker):
      self.nav_own_until = max(self.nav_own_until, now_nanos + NAV_OWN_HOLD_NS)
    self.nav_owned = now_nanos < self.nav_own_until
    if ble_conflict and self.nav_turn == (6 if ble_conflict == -1 else 2):
      self.nav_turn = 0
    elif self.nav_turn_signal_pulse:
      if not self.nav_enabled or not car_control.enabled or now_nanos >= self.nav_pulse_until:
        self.nav_turn = 0
    elif (not safe or not fresh or not model.navigationActive or not model.navigationModel or now_nanos >= self.nav_pulse_until):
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

  def ch_available(self, direction: int, now_ns: int) -> bool:
    """Fresh CH 0x247 explicitly allows initiation on this side (-1 left, 1 right)."""
    return (0 < self.lane_status_ns <= now_ns and now_ns - self.lane_status_ns <= CH_FRESH_NS and
            self.lane_status in ((8, 10) if direction == -1 else (9, 10)))

  def service_params(self, params) -> None:
    now_ns = time.monotonic_ns()
    if now_ns - self.nav_param_ns >= 1_000_000_000:
      self.nav_enabled = params.get_bool("NavLaneChange")
      self.lane_permission_check = params.get("TeslaLanePermissionCheck", return_default=True)
      for key in self.lane_obstacle_checks:
        self.lane_obstacle_checks[key] = params.get(key, return_default=True)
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
    fresh = 0 < self.lane_status_ns <= now and now - self.lane_status_ns <= CH_FRESH_NS
    auto_fresh = 0 < self.auto_lane_status_ns <= now and now - self.auto_lane_status_ns <= 750_000_000
    state_sp.laneChangeDisabledChecks = (["TeslaLanePermissionCheck"] if not self.lane_permission_check else []) + [
      key for key, enabled in self.lane_obstacle_checks.items() if not enabled]
    for side, available, request, obstacles in (("Left", (8, 10), 20, (11, 13, 22)),
                                                ("Right", (9, 10), 21, (12, 14, 24))):
      reasons = []
      ignored = []
      if fresh and self.request_status == request:
        (reasons if self.lane_obstacle_checks["TeslaLaneRequestCheck"] else ignored).append(f"0x247 请求状态={request}：{'左' if side == 'Left' else '右'}侧目标车过慢")
      if auto_fresh and self.auto_lane_status in obstacles:
        key = "TeslaLaneSideCheck" if self.auto_lane_status in (11, 12) else "TeslaLaneFrontCheck" if self.auto_lane_status in (13, 14) else "TeslaLaneTtcCheck"
        (reasons if self.lane_obstacle_checks[key] else ignored).append(f"0x399 变道状态={self.auto_lane_status}：{OBSTACLE_REASONS[self.auto_lane_status]}")
      setattr(state_sp, f"laneChange{side}Obstacle", bool(reasons))
      # Junction turns use physical obstruction states, not lane-change speed/line/AP requirements.
      turn_blocked = ((fresh and self.lane_status in (14, 36, 29 if side == "Left" else 30)) or
                      (auto_fresh and self.auto_lane_status in obstacles))
      if self.nav_owned and self.nav_turn_signal_pulse:
        nav = self.sm["navStateSP"]
        turn_blocked |= not (self.sm.valid["navStateSP"] and
                             0 <= now - self.sm.logMonoTime["navStateSP"] <= 500_000_000 and
                             nav.phoneLocationOk and nav.routeOk and not nav.rerouting and nav.hasNavState and
                             nav.navState.maneuverType in (TURN_LEFT if side == "Left" else TURN_RIGHT))
      setattr(state_sp, f"laneTurn{side}Blocked", turn_blocked)
      # Only an explicit, fresh CH 0x247 status blocks. Missing/expired data and states 0/4 (feature off /
      # stock AP inactive, normal while openpilot steers) stay visible as skipped but never block.
      if not fresh:
        ignored.insert(0, "0x247 数据过期" if self.lane_status_ns else "0x247 未收到有效数据")
      elif self.lane_status not in available:
        reason = f"0x247 可用状态={self.lane_status}：{LANE_STATE_REASONS.get(self.lane_status, '未定义状态')}"
        explicit_block = self.lane_status not in LANE_STATE_NOT_BLOCKING
        (reasons if self.lane_permission_check and explicit_block else ignored).insert(0, reason)
      # A navigation-triggered signal never relies on missing CH data: it needs an explicit, fresh availability.
      if self.nav_owned and not self.ch_available(-1 if side == "Left" else 1, now):
        reasons.append("导航变道：0x247 未确认该侧可用")
      setattr(state_sp, f"laneChange{side}Allowed", not reasons)
      setattr(state_sp, f"laneChange{side}BlockReasons", reasons)
      setattr(state_sp, f"laneChange{side}IgnoredReasons", ignored)
    publish_tesla_traffic_control(
      state_sp,
      self.traffic_control_observer.snapshot(time.monotonic_ns() if now_ns is None else now_ns),
    )

  def update_context(self, now: float | None = None) -> None:
    if self.turn_signals is not None and self.sm.updated['bleTurnIntent']:
      intent = self.sm['bleTurnIntent']
      if (self.sm.valid['bleTurnIntent'] and intent.sourceAddress == self.turn_signals.peer and
          intent.laneChangeReceivedNanos >= self.lane_status_ns):
        self.lane_status = intent.laneChangeState
        self.lane_status_ns = intent.laneChangeReceivedNanos
        self.request_status = intent.requestedBehaviorStatus
      else:
        self.lane_status_ns = 0
      if (self.sm.valid['bleTurnIntent'] and intent.sourceAddress == self.turn_signals.peer and
          intent.autoLaneChangeReceivedNanos >= self.auto_lane_status_ns):
        self.auto_lane_status = intent.autoLaneChangeState
        self.auto_lane_status_ns = intent.autoLaneChangeReceivedNanos
      else:
        self.auto_lane_status_ns = 0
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
