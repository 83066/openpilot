import json
from openpilot.system.hardware import road_speed_control as road_speed
import subprocess
import time
from dataclasses import replace
from openpilot.selfdrive.controls.lib.tesla_custom_config import get_tlssc_alert_enabled
from enum import StrEnum
from typing import NamedTuple
import raylib_nb as rl
import random
import string
from openpilot.cereal import log
from openpilot.selfdrive.ui.onroad.alert_renderer import Alert, get_alert
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.common.filter_simple import BounceFilter, FirstOrderFilter
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel

from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit import SpeedLimitAlertRenderer

AlertStatus = log.SelfdriveState.AlertStatus

ALERT_MARGIN = 20
ALERT_TITLE_LETTER_SPACING = -0.02
ALERT_TITLE_MIN_FONT = 64

ALERT_FONT_SMALL = 66 - 50
ALERT_FONT_BIG = 88 - 40

# Constants
ALERT_COLORS = {
  AlertStatus.normal: rl.Color(0, 0, 0, 255),
  AlertStatus.userPrompt: rl.Color(255, 115, 0, 255),
  AlertStatus.critical: rl.Color(255, 0, 21, 255),
}

TURN_SIGNAL_BLINK_PERIOD = 1 / (80 / 60)  # Mazda heartbeat turn signal BPM

DEBUG = False


ALERT_TEXT_ZH = {
  "Changing Lanes": "正在变道",
  "Turning Left": "正在左转",
  "Turning Right": "正在右转",
  "Steer Left": "轻推左转",
  "Steer Right": "轻推右转",
  "Confirm Lane Change": "确认变道",
  "Car in Blindspot": "盲区有车",
  "Big Model Ready": "大模型已就绪",
  "Big Model Active": "大模型运行中",
  "Big Model Failed": "大模型加载失败",
  "Re-engage to switch": "重新开启以切换",
  "Automatic Lane Centering is OFF": "自动车道居中已关闭",
  "Manual Steering Required": "请手动控制方向",
  "Touch Steering Wheel": "请轻触方向盘",
  "Touch Steering Wheel: No Face Detected": "请轻触方向盘：未检测到人脸",
  "Driver Unresponsive": "驾驶员未响应",
  "Pay Attention": "请注意前方路况",
  "Gear not D": "未挂入 D 挡",
  "openpilot Unavailable": "openpilot 暂不可用",
  "DISENGAGE IMMEDIATELY": "请立即退出辅助驾驶",
  "TAKE CONTROL IMMEDIATELY": "请立即接管车辆",
  "TAKE CONTROL": "请接管车辆",
  "Resume Driving Manually": "请手动恢复驾驶",
  "Brake Hold Active": "驻车保持已激活",
  "Speed Too Low": "车速过低",
  "Vehicle Parameter Identification Failed": "车辆参数识别失败",
}


def _localize_alert(alert: Alert | None) -> Alert | None:
  if alert is None:
    return None
  t1 = ALERT_TEXT_ZH.get(alert.text1, alert.text1)
  t2 = ALERT_TEXT_ZH.get(alert.text2, alert.text2)
  if t1 == alert.text1 and t2 == alert.text2:
    return alert
  return replace(alert, text1=t1, text2=t2)


class IconSide(StrEnum):
  left = 'left'
  right = 'right'


class IconLayout(NamedTuple):
  texture: rl.Texture
  side: IconSide
  margin_x: int
  margin_y: int
  alpha: float = 255.0


class AlertLayout(NamedTuple):
  text_rect: rl.Rectangle
  icon: IconLayout | None


class AlertRenderer(Widget, SpeedLimitAlertRenderer):
  def __init__(self):
    Widget.__init__(self)
    SpeedLimitAlertRenderer.__init__(self)

    self._alert_text1_label = UnifiedLabel(text="", font_size=ALERT_FONT_BIG, font_weight=FontWeight.DISPLAY, line_height=0.86,
                                           letter_spacing=ALERT_TITLE_LETTER_SPACING)
    self._alert_text2_label = UnifiedLabel(text="", font_size=ALERT_FONT_SMALL, font_weight=FontWeight.ROMAN, line_height=0.86,
                                           letter_spacing=0.025)

    # Load Chinese glyphs before the first driving alert, including on English devices.
    self._zh_available = gui_app.has_fallback_font("zh-CHS")
    self._prev_alert: Alert | None = None
    self._pending_alert: tuple[Alert | None, bool] | None = None
    self._speed_check_ns = 0
    self._speed_status = {}
    self._tlssc_last_read = 0.0
    self._tlssc_cached_alert: Alert | None = None
    self._tlssc_last_chime_seq = 0
    self._tlssc_alert_enabled = get_tlssc_alert_enabled()
    self._tlssc_cfg_last = 0.0
    self._p4_park_last_read = 0.0
    self._p4_park_cached_alert: Alert | None = None
    self._text_gen_time = 0
    self._alert_text2_gen = ''

    # animation filters
    # TODO: use 0.1 but with proper alert height calculation
    self._alert_y_filter = BounceFilter(0, 0.1, 1 / gui_app.target_fps)
    self._alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)

    self._turn_signal_timer = 0.0
    self._turn_signal_alpha_filter = FirstOrderFilter(0.0, 0.3, 1 / gui_app.target_fps)
    self._last_icon_side: IconSide | None = None

    self._load_icons()
    ui_state.add_offroad_transition_callback(self._offroad_transition)

  def _offroad_transition(self):
    # Don't fade out an alert from the previous onroad session
    self._prev_alert = None
    self._pending_alert = None
    self._tlssc_last_chime_seq = 0
    self._tlssc_cached_alert = None
    self._p4_park_cached_alert = None

  def _load_icons(self):
    self._txt_turn_signal_left = gui_app.texture('icons_mici/onroad/turn_signal_left.png', 104, 96)
    self._txt_turn_signal_right = gui_app.texture('icons_mici/onroad/turn_signal_left.png', 104, 96, flip_x=True)
    self._txt_blind_spot_left = gui_app.texture('icons_mici/onroad/blind_spot_left.png', 134, 150)
    self._txt_blind_spot_right = gui_app.texture('icons_mici/onroad/blind_spot_left.png', 134, 150, flip_x=True)

  def _get_tlssc_alert(self) -> Alert | None:
    now = time.monotonic()
    if now - self._tlssc_cfg_last >= 1.0:
      self._tlssc_cfg_last = now
      self._tlssc_alert_enabled = get_tlssc_alert_enabled()
    if not self._tlssc_alert_enabled:
      self._tlssc_cached_alert = None
      return None
    if now - self._tlssc_last_read < 0.2:
      return self._tlssc_cached_alert
    self._tlssc_last_read = now
    try:
      with open("/dev/shm/tesla_tlssc_ui.json", "r", encoding="utf-8") as f:
        d = json.load(f)
      # The publisher rounds its monotonic timestamp to hundredths of a second.
      if not isinstance(d, dict) or not -0.01 <= now - float(d["ts"]) <= 1.0:
        self._tlssc_cached_alert = None
        return None
      chime_seq = int(d.get("chime_seq", 0))
      dist = int(d.get("dist", 0))
    except (OSError, KeyError, TypeError, ValueError, OverflowError):
      self._tlssc_cached_alert = None
      return None
    if chime_seq < self._tlssc_last_chime_seq:
      self._tlssc_last_chime_seq = 0
    if chime_seq > self._tlssc_last_chime_seq:
      self._tlssc_last_chime_seq = chime_seq
      try:
        subprocess.Popen(["aplay", "-q", "/data/openpilot/openpilot/selfdrive/assets/sounds/prompt_single_high.wav"],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
      except OSError:
        pass
    st = d.get("state", "IDLE")
    if st == "STOPPING":
      self._tlssc_cached_alert = Alert(text1=f"红灯减速 {dist}m", text2="", alert_type="tlssc/normal",
                                       size=log.SelfdriveState.AlertSize.small, status=AlertStatus.normal)
    elif st == "STOPPED_LATCH":
      self._tlssc_cached_alert = Alert(text1="红灯等待", text2="绿灯请轻点油门", alert_type="tlssc/normal",
                                       size=log.SelfdriveState.AlertSize.mid, status=AlertStatus.normal)
    elif st == "STOPPED_RED":
      self._tlssc_cached_alert = Alert(text1="红灯等待", text2="", alert_type="tlssc/normal",
                                       size=log.SelfdriveState.AlertSize.small, status=AlertStatus.normal)
    elif st == "LAUNCH":
      self._tlssc_cached_alert = Alert(text1="绿灯起步", text2="", alert_type="tlssc/normal",
                                       size=log.SelfdriveState.AlertSize.small, status=AlertStatus.normal)
    else:
      self._tlssc_cached_alert = None
    return self._tlssc_cached_alert

  def _get_p4_parking_alert(self) -> Alert | None:
    """Low-speed (<8 km/h) or Reverse gear front/rear 12-probe cm alert from P4-CAN."""
    now = time.monotonic()
    if now - self._p4_park_last_read < 0.2:
      return self._p4_park_cached_alert
    self._p4_park_last_read = now
    try:
      cs = ui_state.sm["carState"]
      gear_str = str(cs.gearShifter).lower()
      v_ego = float(cs.vEgo)

      is_reverse = (gear_str == "reverse")
      is_park = (gear_str == "park")
      if is_park or (not is_reverse and v_ego >= (8.0 / 3.6)):
        self._p4_park_cached_alert = None
        return None

      with open("/dev/shm/p4_peer.json", "r", encoding="utf-8") as f:
        d = json.load(f)
      if not isinstance(d, dict) or (now - float(d.get("ts", -1e9))) > 1.2:
        self._p4_park_cached_alert = None
        return None

      f_cm = int(d.get("front_min_cm", -1))
      r_cm = int(d.get("rear_min_cm", -1))
      max_show_cm = 200 if is_reverse else 120
      f_valid = 1 <= f_cm <= max_show_cm and 0 <= now - float(d.get("front_ts", -1e9)) <= .6
      r_valid = (1 <= r_cm <= max_show_cm)
      if not f_valid and not r_valid:
        self._p4_park_cached_alert = None
        return None

      parts = []
      min_cm = 999
      if f_valid:
        parts.append(f"前 {f_cm}cm")
        min_cm = min(min_cm, f_cm)
      if r_valid:
        parts.append(f"后 {r_cm}cm")
        min_cm = min(min_cm, r_cm)
      title = " · ".join(parts)
      if min_cm <= 40:
        self._p4_park_cached_alert = Alert(text1=title, text2="注意近距防剐蹭", alert_type="p4park/warning",
                                       size=log.SelfdriveState.AlertSize.mid, status=AlertStatus.userPrompt)
      else:
        self._p4_park_cached_alert = Alert(text1=title, text2="P4雷达测距", alert_type="p4park/normal",
                                       size=log.SelfdriveState.AlertSize.small, status=AlertStatus.normal)
      return self._p4_park_cached_alert
    except Exception:
      self._p4_park_cached_alert = None
      return None

  def _get_speed_warning(self) -> Alert | None:
    now = time.monotonic_ns()
    if now >= self._speed_check_ns:
      self._speed_status = road_speed.status(now)
      self._speed_check_ns = now + 200_000_000
    limit = road_speed.warning_limit(self._speed_status, now)
    if limit is None:
      return None
    title = f"前方限速 {limit} km/h" if self._zh_available else f"Limit ahead: {limit} km/h"
    subtitle = "距离不足，请减速" if self._zh_available else "Short distance, slow down"
    shortfall = self._speed_status.get("preview_shortfall_m")
    if type(shortfall) in (int, float) and shortfall > 0.:
      subtitle = "巡航减速不足，请主动减速" if self._zh_available else "Cruise braking insufficient, slow down"
    elif self._speed_status.get("state") == "stable":
      title = f"地图预告 {limit} km/h" if self._zh_available else f"Map preview: {limit} km/h"
      subtitle = "距离较短，请核实限速" if self._zh_available else "Check limit ahead"
    return Alert(text1=title, text2=subtitle, alert_type="roadSpeed/normal",
                 size=log.SelfdriveState.AlertSize.mid, status=AlertStatus.normal)

  def will_render(self) -> tuple[Alert | None, bool]:
    alert = get_alert(ui_state.sm)
    if self._zh_available:
      alert = _localize_alert(alert)
    if alert is None:
      alert = self._get_tlssc_alert() or self._get_p4_parking_alert() or self._get_speed_warning()
      if alert is not None and not self._zh_available:
        # These local overlays have no source-language version in selfdriveState.
        title = alert.text1.replace("红灯减速", "Red light").replace("红灯等待", "Stopped at red").replace("绿灯起步", "Green light")
        title = title.replace("前 ", "Front ").replace("后 ", "Rear ")
        subtitles = {"绿灯请轻点油门": "Green light: tap accelerator", "注意近距防剐蹭": "Obstacle close", "P4雷达测距": "P4 distance"}
        alert = replace(alert, text1=title, text2=subtitles.get(alert.text2, alert.text2))
    # Layout and paint must use the same frame, including parking alerts.
    self._pending_alert = (alert or self._prev_alert, alert is None)
    return self._pending_alert

  def _icon_helper(self, alert: Alert) -> AlertLayout:
    icon_side = None
    txt_icon = None
    icon_alpha = 255.0
    icon_margin_x = 20
    icon_margin_y = 18

    # alert_type format is "EventName/eventType" (e.g., "preLaneChangeLeft/warning")
    event_name = alert.alert_type.split('/')[0] if alert.alert_type else ''

    if event_name == 'preLaneChangeLeft':
      icon_side = IconSide.left
      txt_icon = self._txt_turn_signal_left
      icon_margin_x = 2
      icon_margin_y = 5

    elif event_name == 'preLaneChangeRight':
      icon_side = IconSide.right
      txt_icon = self._txt_turn_signal_right
      icon_margin_x = 2
      icon_margin_y = 5

    elif event_name == 'laneChange':
      icon_side = self._last_icon_side
      txt_icon = self._txt_turn_signal_left if self._last_icon_side == 'left' else self._txt_turn_signal_right
      icon_margin_x = 2
      icon_margin_y = 5

    elif event_name == 'laneChangeBlocked':
      CS = ui_state.sm['carState']
      if CS.leftBlinker:
        icon_side = IconSide.left
      elif CS.rightBlinker:
        icon_side = IconSide.right
      else:
        icon_side = self._last_icon_side
      txt_icon = self._txt_blind_spot_left if icon_side == 'left' else self._txt_blind_spot_right
      icon_margin_x = 8
      icon_margin_y = 0

    elif event_name == 'speedLimitPreActive':
      icon_side, txt_icon, icon_alpha, icon_margin_x, icon_margin_y = SpeedLimitAlertRenderer.speed_limit_pre_active_icon_helper(self)

    else:
      self._turn_signal_timer = 0.0

    self._last_icon_side = icon_side

    # create text rect based on icon presence
    text_x = self._rect.x + ALERT_MARGIN
    text_width = self._rect.width - 2 * ALERT_MARGIN
    if icon_side == 'left':
      text_x = self._rect.x + self._txt_turn_signal_right.width
      text_width = self._rect.width - ALERT_MARGIN - self._txt_turn_signal_right.width
    elif icon_side == 'right':
      text_x = self._rect.x + ALERT_MARGIN
      text_width = self._rect.width - ALERT_MARGIN - self._txt_turn_signal_right.width

    text_rect = rl.Rectangle(
      text_x,
      self._alert_y_filter.x,
      text_width,
      self._rect.height,
    )
    icon_layout = IconLayout(txt_icon, icon_side, icon_margin_x, icon_margin_y, icon_alpha) if txt_icon is not None and icon_side is not None else None
    return AlertLayout(text_rect, icon_layout)

  def _render(self, rect: rl.Rectangle) -> bool:
    alert, fading = self._pending_alert or self.will_render()
    self._pending_alert = None
    if fading:
      alert = None

    # Animate fade and slide in/out
    self._alert_y_filter.update(self._rect.y - 50 if alert is None else self._rect.y)
    self._alpha_filter.update(0 if alert is None else 1)

    if gui_app.sunnypilot_ui():
      ui_state.onroad_brightness_handle_alerts(ui_state, alert)

    if alert is None:
      # If still animating out, keep the previous alert
      if self._alpha_filter.x > 0.01 and self._prev_alert is not None:
        alert = self._prev_alert
      else:
        self._prev_alert = None
        return False
    else:
      self._prev_alert = alert

    self._draw_background(alert)

    # update speed limit UI states
    SpeedLimitAlertRenderer.update(self)

    alert_layout = self._icon_helper(alert)
    self._draw_text(alert, alert_layout)
    self._draw_icons(alert_layout)

    return True

  def _draw_icons(self, alert_layout: AlertLayout) -> None:
    if alert_layout.icon is None:
      return

    if time.monotonic() - self._turn_signal_timer > TURN_SIGNAL_BLINK_PERIOD:
      self._turn_signal_timer = time.monotonic()
      self._turn_signal_alpha_filter.x = 255 * 2
    else:
      self._turn_signal_alpha_filter.update(255 * 0.2)

    if alert_layout.icon.side == 'left':
      pos_x = int(self._rect.x + alert_layout.icon.margin_x)
    else:
      pos_x = int(self._rect.x + self._rect.width - alert_layout.icon.margin_x - alert_layout.icon.texture.width)

    if alert_layout.icon.texture not in (self._txt_turn_signal_left, self._txt_turn_signal_right):
      icon_alpha = alert_layout.icon.alpha
    else:
      icon_alpha = int(min(self._turn_signal_alpha_filter.x, 255))

    rl.draw_texture_ex(alert_layout.icon.texture, rl.Vector2(pos_x, self._rect.y + alert_layout.icon.margin_y), 0.0, 1.0,
                       rl.Color(255, 255, 255, int(icon_alpha * self._alpha_filter.x)))

  def _draw_background(self, alert: Alert) -> None:
    # draw top gradient for alert text at top
    color = ALERT_COLORS.get(alert.status, ALERT_COLORS[AlertStatus.normal])
    color = rl.Color(color.r, color.g, color.b, int(255 * 0.90 * self._alpha_filter.x))
    translucent_color = rl.Color(color.r, color.g, color.b, int(0 * self._alpha_filter.x))

    small_alert_height = round(self._rect.height * 0.583) # 140px at mici height
    medium_alert_height = round(self._rect.height * 0.833) # 200px at mici height

    # alert_type format is "EventName/eventType" (e.g., "preLaneChangeLeft/warning")
    event_name = alert.alert_type.split('/')[0] if alert.alert_type else ''

    if event_name == 'preLaneChangeLeft':
      bg_height = small_alert_height
    elif event_name == 'preLaneChangeRight':
      bg_height = small_alert_height
    elif event_name == 'laneChange':
      bg_height = small_alert_height
    elif event_name == 'laneChangeBlocked':
      bg_height = medium_alert_height
    else:
      bg_height = int(self._rect.height)

    solid_height = round(bg_height * 0.2)
    rl.draw_rectangle(int(self._rect.x), int(self._rect.y), int(self._rect.width), solid_height, color)
    rl.draw_rectangle_gradient_v(int(self._rect.x), int(self._rect.y + solid_height), int(self._rect.width),
                                 int(bg_height - solid_height),
                                 color, translucent_color)

  def _draw_text(self, alert: Alert, alert_layout: AlertLayout) -> None:
    icon_side = alert_layout.icon.side if alert_layout.icon is not None else None

    # TODO: hack
    alert_text1 = alert.text1.lower().replace('calibrating: ', 'calibrating:\n')
    # TODO: there should be a common way to determine font size based on text length to maximize rect
    if len(alert_text1) <= 12:
      font_size = 92 - 10
    elif len(alert_text1) <= 16:
      font_size = 70
    else:
      font_size = 64 - 10

    if icon_side is not None:
      font_size -= 10

    # keep one-line titles on one line next to the confidence ball
    if '\n' not in alert_text1 and (' ' in alert_text1 or not alert_text1.isascii()):
      font = gui_app.font(FontWeight.DISPLAY)
      while font_size > ALERT_TITLE_MIN_FONT and \
            measure_text_cached(font, alert_text1, font_size, font_size * ALERT_TITLE_LETTER_SPACING).x > alert_layout.text_rect.width:
        font_size -= 2

    color = rl.Color(255, 255, 255, int(255 * 0.9 * self._alpha_filter.x))

    text1_y_offset = 11 if font_size >= 70 else 4
    text_rect1 = rl.Rectangle(
      alert_layout.text_rect.x,
      alert_layout.text_rect.y - text1_y_offset,
      alert_layout.text_rect.width,
      alert_layout.text_rect.height,
    )
    self._alert_text1_label.set_text(alert_text1)
    self._alert_text1_label.set_text_color(color)
    self._alert_text1_label.set_font_size(font_size)
    self._alert_text1_label.set_alignment(TextAlignment.LEFT if icon_side != 'left' else TextAlignment.RIGHT)
    self._alert_text1_label.render(text_rect1)

    alert_text2 = alert.text2.lower()

    # randomize chars and length for testing
    if DEBUG:
      if time.monotonic() - self._text_gen_time > 0.5:
        self._alert_text2_gen = ''.join(random.choices(string.ascii_lowercase + ' ', k=random.randint(0, 40)))
        self._text_gen_time = time.monotonic()
      alert_text2 = self._alert_text2_gen or alert_text2

    if alert_text2:
      last_line_h = self._alert_text1_label.rect.y + self._alert_text1_label.get_content_height(int(alert_layout.text_rect.width))
      last_line_h -= 4
      if len(alert_text2) > 24:
        small_font_size = 32
      elif len(alert_text2) > 18:
        small_font_size = 36
      else:
        small_font_size = 40
      text_rect2 = rl.Rectangle(
        alert_layout.text_rect.x,
        last_line_h,
        alert_layout.text_rect.width,
        alert_layout.text_rect.height - last_line_h
      )
      color = rl.Color(255, 255, 255, int(255 * 0.65 * self._alpha_filter.x))

      self._alert_text2_label.set_text(alert_text2)
      self._alert_text2_label.set_text_color(color)
      self._alert_text2_label.set_font_size(small_font_size)
      self._alert_text2_label.set_alignment(TextAlignment.LEFT if icon_side != 'left' else TextAlignment.RIGHT)
      self._alert_text2_label.render(text_rect2)
