"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import pyray as rl

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla_control import TeslaControlSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import NEAR_SIDE_MIN_M, NEAR_SIDE_MAX_M
from openpilot.selfdrive.ui.sunnypilot.tesla_settings import CAN_CHECK_KEYS, CAN_ROWS, CH_LONG_SAFETY_DESC, CHOICES, TITLES, option_kwargs
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr, trf, tr_noop
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.network import NavButton
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp, multiple_button_item_sp, toggle_item_sp, option_item_sp

COOP_STEERING_MIN_KMH = 23
OEM_STEERING_MIN_KMH = 48
KM_TO_MILE = 0.621371


class TeslaSection(Widget):
  def __init__(self, items, refresh):
    super().__init__()
    self.refresh = refresh
    self.back = NavButton(tr("Back"))
    self.back.set_click_callback(gui_app.pop_widget)
    self.scroller = Scroller(items, line_separator=True, spacing=0)

  def _update_state(self):
    self.refresh()

  def _render(self, rect):
    self.back.set_position(rect.x, rect.y + 20)
    self.back.render()
    top = self.back.rect.height + 40
    self.scroller.render(rl.Rectangle(rect.x, rect.y + top, rect.width, rect.height - top))

  def show_event(self):
    self.scroller.show_event()


class TeslaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.control_profile = TeslaControlSettings()
    self.coop_steering_toggle = toggle_item_sp(tr(TITLES["TeslaCoopSteering"]), "", param="TeslaCoopSteering")
    self.eap_coexist_toggle = toggle_item_sp(
      tr(TITLES["TeslaEapCoexist"]),
      tr("Allow openpilot (single pull) and stock Tesla EAP / Autopark / Summon (double pull) to coexist seamlessly."),
      param="TeslaEapCoexist",
    )
    self.mads_screen_button = multiple_button_item_sp(
      title=lambda: tr(TITLES["TeslaMadsScreenButton"]),
      description="",
      buttons=[lambda label=label: tr(label) for label, _ in CHOICES["TeslaMadsScreenButton"]],
      param="TeslaMadsScreenButton",
      inline=False,
    )
    self.blindspot_ambient_toggle = toggle_item_sp(
      tr(TITLES["TeslaBlindspotAmbientEnabled"]),
      tr("Light the affected side in steady red when a vehicle is detected in the blind spot. " +
         "Brightness follows the car's light or dark theme, with low beams as a fallback."),
      param="TeslaBlindspotAmbientEnabled",
    )
    self.blindspot_ambient_day_brightness = option_item_sp(
      param="TeslaBlindspotAmbientDayBrightness", title=lambda: tr(TITLES["TeslaBlindspotAmbientDayBrightness"]),
      description=tr("Brightness during the day, 0–100%."), **option_kwargs("TeslaBlindspotAmbientDayBrightness"), inline=True)
    self.blindspot_ambient_brightness = option_item_sp(
      param="TeslaBlindspotAmbientBrightness", title=lambda: tr(TITLES["TeslaBlindspotAmbientBrightness"]),
      description=tr("Brightness at night, 0–100%."), **option_kwargs("TeslaBlindspotAmbientBrightness"), inline=True)
    self.nav_lane_change = toggle_item_sp(
      param="NavLaneChange",
      title=lambda: tr("Nav Model Turn Signals"),
      description=lambda: tr("Signal automatically based on the navigation model, with no minimum speed. " +
                             "CH CAN checks and the lane-change delay determine whether to proceed."),
    )
    self.byd_route_signals = toggle_item_sp(
      param="BydRouteLaneSignals", title=lambda: tr("BYD Map Lane Recommendation Signals"),
      description=lambda: tr("Requires Nav Model Turn Signals, a matched map lane and fresh Tesla side clearance."),
    )
    self.nav_side_lane_change = toggle_item_sp(
      param="NavSideLaneChange", title=lambda: tr("Nav Lane Approach"),
      description=lambda: tr("Before a route turn or exit, change one lane at a time toward its side; from the outermost lane, signal the exit once. " +
                             "Requires Nav Model Turn Signals and CH CAN Frames. Driver input pauses it until the next junction."),
    )
    self.can_toggles = {
      key: toggle_item_sp(title=lambda t=title: tr(t), description=lambda d=description: tr(d), param=key)
      for key, title, description in CAN_ROWS
    }
    self.auto_overtake_min_speed = option_item_sp(
      param="TeslaAutoOvertakeMinSpeedKph", title=lambda: tr(TITLES["TeslaAutoOvertakeMinSpeedKph"]),
      description=lambda: tr("Minimum vehicle speed required before CH CAN Auto Overtake can trigger."),
      **option_kwargs("TeslaAutoOvertakeMinSpeedKph"), inline=True)
    self.near_side_distance = option_item_sp(
      title=lambda: tr("0x5D9 Front-Side Distance"), param="TeslaLaneNearSideDistance", min_value=NEAR_SIDE_MIN_M, max_value=NEAR_SIDE_MAX_M,
      label_callback=lambda value: f"{value} m")
    self.ch_long_safety = toggle_item_sp(
      title=lambda: tr(TITLES["TeslaChLongSafety"]), description=lambda: tr(CH_LONG_SAFETY_DESC), param="TeslaChLongSafety")
    self.speed_enabled = toggle_item_sp(tr("Automatic Set Speed"), param="TeslaSpeedLimitEnabled")
    self.speed_enabled.action_item.set_state(ui_state.params.get("TeslaSpeedLimitEnabled", return_default=True))
    self.step = option_item_sp(title=lambda: tr("Set Speed Step (Cluster Units)"), param="TeslaSpeedLimitStep", min_value=1, max_value=5,
                               value_change_step=4)
    self.policy = multiple_button_item_sp(
      title=lambda: tr("Speed Limit Source"), description="", param="TeslaSpeedLimitPolicy", inline=False, button_width=250,
      buttons=[lambda t=t: tr(t) for t in ("Car Only", "Map Only", "Car First", "Map First", "Combined")])
    self.offset_type = multiple_button_item_sp(
      title=lambda: tr("Speed Limit Offset"), description="", param="TeslaSpeedLimitOffsetType",
      buttons=[lambda t=t: tr(t) for t in ("None", "Fixed", "%")])
    self.offset_value = option_item_sp(
      title=lambda: tr("Offset Value"), param="TeslaSpeedLimitValueOffset", min_value=-30, max_value=30,
      label_callback=lambda value: f"{value}%" if ui_state.params.get("TeslaSpeedLimitOffsetType", return_default=True) == 2
      else f"{value} {self.speed_unit()}")
    self.offset_max = option_item_sp(
      title=lambda: tr("Disable Offset At or Above"), param="TeslaSpeedLimitOffsetMaxSpeed", min_value=0, max_value=150,
      value_change_step=5, label_callback=lambda value: f"{value} {self.speed_unit()}" if value else tr("Off"))
    c = self.control_profile
    self.sections = {
      tr_noop("Longitudinal"): [c.traffic_control_mode, c.traffic_flashing_green_stop, c.traffic_stop_reference, c.traffic_control_max_speed, c.planner_settings,
                       self.speed_enabled, self.step, self.policy, self.offset_type, self.offset_value, self.offset_max,
                       self.ch_long_safety],
      tr_noop("Lateral/CAN"): self._can_items(),
      tr_noop("Navigation"): [self.byd_route_signals, self.nav_side_lane_change],
      tr_noop("Other"): [self.nav_lane_change, self.coop_steering_toggle, self.eap_coexist_toggle, self.mads_screen_button, self.blindspot_ambient_toggle,
                self.blindspot_ambient_day_brightness, self.blindspot_ambient_brightness, c.touch_longitudinal_switch, c.ap_hybrid,
                c.dynamic_ap_longitudinal, c.dynamic_auto_stock, c.blinker_to_sp, c.curve_to_sp, c.speed_high, c.speed_low],
    }
    refresh = {"Longitudinal": self.update_longitudinal, "Lateral/CAN": self.update_can, "Navigation": self.update_navigation, "Other": self.update_other}
    self.items = [
      button_item_sp(title=lambda n=name: tr(n), button_text=lambda: tr("Customize"),
                     callback=lambda n=name: gui_app.push_widget(TeslaSection(self.sections[n], refresh[n])))
      for name in self.sections
    ]

  def _can_items(self):
    items = list(self.can_toggles.values())
    items.insert(items.index(self.can_toggles["TeslaAutoOvertake"]) + 1, self.auto_overtake_min_speed)
    return [*items, self.near_side_distance]

  @staticmethod
  def speed_unit():
    return tr("km/h") if ui_state.is_metric else tr("mph")

  def update_can(self):
    advanced = ui_state.params.get_bool("ShowAdvancedControls")
    for key in CAN_CHECK_KEYS:
      self.can_toggles[key].set_visible(advanced)
    self.near_side_distance.set_visible(advanced)
    ch_enabled = ui_state.params.get_bool("TeslaChCan")
    for item in (self.can_toggles["TeslaChTurnSignal"], self.can_toggles["TeslaLaneNearSideCheck"], self.near_side_distance):
      item.action_item.set_enabled(ch_enabled)
    overtake_allowed = ch_enabled and ui_state.params.get_bool("TeslaChTurnSignal")
    self.can_toggles["TeslaAutoOvertake"].action_item.set_enabled(overtake_allowed)
    self.auto_overtake_min_speed.action_item.set_enabled(overtake_allowed and ui_state.params.get_bool("TeslaAutoOvertake"))

  def update_navigation(self):
    for item in (self.byd_route_signals, self.nav_side_lane_change):
      item.action_item.set_enabled(ui_state.is_offroad() and ui_state.params.get_bool("NavLaneChange"))

  def update_settings(self):
    # The brand landing page contains only links; each open section refreshes its own controls.
    pass

  def update_longitudinal(self):
    self.control_profile.update_longitudinal()
    ch_enabled = ui_state.params.get_bool("TeslaChCan")
    self.ch_long_safety.action_item.set_enabled(ch_enabled)
    speed_enabled = ui_state.params.get("TeslaSpeedLimitEnabled", return_default=True)
    for item in (self.step, self.policy, self.offset_type):
      item.set_visible(speed_enabled)
    offset = ui_state.params.get("TeslaSpeedLimitOffsetType", return_default=True)
    for item in (self.offset_value, self.offset_max):
      item.set_visible(bool(speed_enabled and offset))

  def update_other(self):
    is_metric = ui_state.is_metric
    unit = "km/h" if is_metric else "mph"

    display_value_coop = COOP_STEERING_MIN_KMH if is_metric else round(COOP_STEERING_MIN_KMH * KM_TO_MILE)
    display_value_oem = OEM_STEERING_MIN_KMH if is_metric else round(OEM_STEERING_MIN_KMH * KM_TO_MILE)

    coop_steering_disabled_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to toggle.")
    coop_steering_warning = trf(
      "Warning: May experience steering oscillations below {speed} {unit} during turns, recommend disabling this feature if you experience these.",
      speed=display_value_oem, unit=unit,
    )
    coop_steering_desc = (
      f"<b>{coop_steering_warning}</b><br><br>" +
      f"{tr('Allows the driver to provide limited steering input while openpilot is engaged.')}<br>" +
      f"{trf('Only works above {speed} {unit}.', speed=display_value_coop, unit=unit)}"
    )

    if not ui_state.is_offroad():
      coop_steering_desc = f"<b>{coop_steering_disabled_msg}</b><br><br>{coop_steering_desc}"

    self.coop_steering_toggle.set_description(coop_steering_desc)
    self.coop_steering_toggle.action_item.set_enabled(ui_state.is_offroad())
    self.eap_coexist_toggle.action_item.set_enabled(ui_state.is_offroad())

    self.control_profile.update_other()
    self.blindspot_ambient_brightness.action_item.set_enabled(ui_state.params.get_bool("TeslaBlindspotAmbientEnabled"))
    self.blindspot_ambient_day_brightness.action_item.set_enabled(ui_state.params.get_bool("TeslaBlindspotAmbientEnabled"))

    has_vehicle_bus = ui_state.CP_SP is not None and bool(ui_state.CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS)
    self.mads_screen_button.set_visible(has_vehicle_bus)

    mads_screen_button_desc = (
      f"{tr('Use a multi-finger press on the infotainment screen to toggle MADS.')} " +
      f"{tr('This allows the use of full MADS functionality when enabled.')}<br><br>" +
      f"{tr('Selecting a higher finger count may reduce accidental activations.')}<br><br>" +
      f"<b>{tr('Note: Setting this to Off will reset your MADS settings to default.')}</b>"
    )
    if not ui_state.is_offroad():
      mads_screen_button_disabled_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to change.")
      mads_screen_button_desc = f"<b>{mads_screen_button_disabled_msg}</b><br><br>{mads_screen_button_desc}"
    self.mads_screen_button.set_description(mads_screen_button_desc)
    self.mads_screen_button.action_item.set_enabled(ui_state.is_offroad())
