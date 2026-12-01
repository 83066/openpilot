"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import time
from pathlib import Path
from openpilot.common.hardware.hw import Paths
from openpilot.sunnypilot.common.clock import boottime_ns
import pyray as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiRenderer, DeveloperUiState, get_bottom_dev_ui_offset
from openpilot.selfdrive.ui.sunnypilot.onroad.road_name import RoadNameRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.rocket_fuel import RocketFuel
from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit import SpeedLimitRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.smart_cruise_control import SmartCruiseControlRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.turn_signal import TurnSignalController
from openpilot.selfdrive.ui.sunnypilot.onroad.traffic_control import TrafficControlRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.lane_change_status import draw_lane_change_status
from openpilot.selfdrive.ui.sunnypilot.onroad.ch_lane_overlay import ChLaneOverlayRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.circular_alerts import CircularAlertsRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.speed_renderer import SpeedRenderer
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer, UI_CONFIG, FONT_SIZES, COLORS, CRUISE_DISABLED_CHAR
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

SLA_ACTIVE_COLOR = rl.Color(0x91, 0x9b, 0x95, 0xff)
# Hold the NPU icon green briefly across short Wi-Fi / timeout jitter while SourceBlender transitions,
# then drop to grey if phone frames stay absent.
NPU_ICON_HOLD_S = 1.0


def npu_icon_active(model_ok: bool, phone_frame: bool, now: float,
                    last_phone_t: float | None, hold_s: float = NPU_ICON_HOLD_S) -> tuple[bool, float | None]:
  if not model_ok:
    return False, None
  if phone_frame:
    return True, now
  if last_phone_t is not None and 0.0 <= now - last_phone_t <= hold_s:
    return True, last_phone_t
  return False, None


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.developer_ui = DeveloperUiRenderer()
    self.road_name_renderer = RoadNameRenderer()
    self.rocket_fuel = RocketFuel()
    self.speed_limit_renderer = SpeedLimitRenderer()
    self.smart_cruise_control_renderer = SmartCruiseControlRenderer()
    self.turn_signal_controller = TurnSignalController()
    self.traffic_control_renderer = TrafficControlRenderer()
    self.circular_alerts_renderer = CircularAlertsRenderer()
    self.speed_renderer = SpeedRenderer()
    self.shadow_path = Path(Paths.shm_path()) / "xlink_lane_shadow.json"
    self.shadow_check = 0
    self.shadow_label = ""
    self.ch_lane_overlay = ChLaneOverlayRenderer()
    self._torque_bar = TorqueBar(scale=3.0, always=True)
    self._npu_icon = gui_app.texture('icons_mici/NPU.png', 144, 106)
    self._npu_icon_started_frame: int = -1
    self._npu_last_phone_t: float | None = None

    self.pcm_cruise_speed: bool = True
    self.show_icbm_status: bool = False
    self.icbm_active_counter: int = 0
    self.speed_cluster: float = 0.0
    self.speed_conv: float = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH

  def _update_state(self) -> None:
    if ui_state.sm.recv_frame["carState"] < ui_state.started_frame:
      return

    if ui_state.CP_SP is not None:
      self.pcm_cruise_speed = ui_state.CP_SP.pcmCruiseSpeed
    self.speed_conv = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed_cluster = ui_state.sm['carState'].cruiseState.speedCluster * self.speed_conv

    super()._update_state()
    self.road_name_renderer.update()
    self.speed_limit_renderer.update()
    self.smart_cruise_control_renderer.update()
    self.turn_signal_controller.update()
    self.circular_alerts_renderer.update()
    self.traffic_control_renderer.update()
    self.speed_renderer.update()

  def _get_icbm_status(self):
    if not self.pcm_cruise_speed and ui_state.sm['carControl'].enabled:
      if round(self.set_speed) != round(self.speed_cluster):
        self.icbm_active_counter = 3 * gui_app.target_fps  # 3 seconds usually
      elif self.icbm_active_counter > 0:
        self.icbm_active_counter -= 1
    else:
      self.icbm_active_counter = 0

    self.show_icbm_status = self.icbm_active_counter > 0

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    long_plan_sp = ui_state.sm['longitudinalPlanSP']
    long_override = ui_state.sm['carControl'].cruiseControl.override
    self._get_icbm_status()

    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if long_plan_sp.speedLimit.assist.active:
        set_speed_color = SLA_ACTIVE_COLOR if long_override else rl.Color(0, 0xff, 0, 0xff)
        max_color = SLA_ACTIVE_COLOR if long_override else rl.Color(0x80, 0xd8, 0xa6, 0xff)
      else:
        if ui_state.status == UIStatus.ENGAGED:
          max_color = COLORS.ENGAGED
        elif ui_state.status == UIStatus.DISENGAGED:
          max_color = COLORS.DISENGAGED
        elif ui_state.status == UIStatus.OVERRIDE:
          max_color = COLORS.OVERRIDE

    max_str_size = 60 if self.show_icbm_status else 40
    max_str_y = 15 if self.show_icbm_status else 27

    max_text = str(round(self.speed_cluster)) if self.show_icbm_status else tr("MAX")
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, max_str_size).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + max_str_y),
      max_str_size,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    self.speed_renderer.render(rect)

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)

    if ui_state.torque_bar:
      torque_rect = rect
      if ui_state.developer_ui in (DeveloperUiState.BOTTOM, DeveloperUiState.BOTH):
        torque_rect = rl.Rectangle(rect.x, rect.y, rect.width, rect.height - get_bottom_dev_ui_offset())
      self._torque_bar.render(torque_rect)

    self.developer_ui.render(rect)
    self.road_name_renderer.render(rect)
    self.speed_limit_renderer.render(rect)
    self.smart_cruise_control_renderer.render(rect)
    self.turn_signal_controller.render(rect)
    self.circular_alerts_renderer.render(rect)
    self.traffic_control_renderer.render(rect)
    draw_lane_change_status(rect)
    self._draw_lane_shadow(rect)
    self.ch_lane_overlay.render(rect)
    self.rocket_fuel.render(rect, ui_state.sm)
    self._draw_npu_icon(rect)

  def _draw_lane_shadow(self, rect):
    if not ui_state.started or ui_state.CP is None or ui_state.CP.brand != "tesla":
      return
    now = boottime_ns()
    if now-self.shadow_check >= 250_000_000:
      self.shadow_check = now
      self.shadow_label = ""
      try:
        data = json.loads(self.shadow_path.read_bytes())
        if 0 <= now-data["stamp_ns"] < 2_000_000_000:
          move = {-1: "向左一条", 0: "保持", 1: "向右一条"}[data["move"]]
          lanes = ",".join(map(str, data["lanes"])) or "?"
          goals = ",".join(map(str, data["goals"])) or "?"
          self.shadow_label = f"车道观察  {lanes} → {goals}  {move}"
      except (OSError, ValueError, TypeError, KeyError):
        pass
    if self.shadow_label:
      size = 36
      pos = rl.Vector2(rect.x + 32, rect.y + rect.height * .72)
      font = gui_app.font()
      w = measure_text_cached(font, self.shadow_label, size).x
      rl.draw_rectangle(int(pos.x)-8, int(pos.y)-4, int(w)+16, size+10, rl.Color(0,0,0,150))
      rl.draw_text_ex(font, self.shadow_label, pos, size, 0, rl.WHITE)

  def _draw_npu_icon(self, rect: rl.Rectangle) -> None:
    # Phone NPU source: green = phone active (with short hysteresis across transient timeouts),
    # grey = local model. Hidden with chestnut.
    if not ui_state.started or ui_state.chestnut_present:
      self._npu_last_phone_t = None
      return
    if self._npu_icon_started_frame != ui_state.started_frame:
      self._npu_icon_started_frame = ui_state.started_frame
      self._npu_last_phone_t = None
    sm = ui_state.sm
    model_ok = (sm.alive['modelV2'] and sm.valid['modelV2'] and
                sm.recv_frame['modelV2'] >= ui_state.started_frame)
    phone_frame = model_ok and sm['modelV2'].big
    phone, self._npu_last_phone_t = npu_icon_active(model_ok, phone_frame, time.monotonic(), self._npu_last_phone_t)
    position = rl.Vector2(rect.x + 30, rect.y + rect.height - self._npu_icon.height - 60 - get_bottom_dev_ui_offset())
    rl.draw_texture_ex(self._npu_icon, position, 0.0, 1.0, COLORS.ENGAGED if phone else COLORS.GREY)
