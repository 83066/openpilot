"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import multiple_button_item_sp, option_item_sp, toggle_item_sp

class TeslaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.coop_steering_toggle = toggle_item_sp(tr("Cooperative Steering"), "", param="TeslaCoopSteering")
    self.mads_screen_button = multiple_button_item_sp(
      title=lambda: tr("MADS Screen Activation"),
      description="",
      buttons=[lambda: tr("Off"), lambda: tr("3-Finger"), lambda: tr("4-Finger"), lambda: tr("5-Finger")],
      param="TeslaMadsScreenButton",
      inline=False,
    )
    self.traffic_control_toggle = toggle_item_sp(
      tr("Traffic Light Control (Experimental)"),
      tr("Confirmed Tesla red-light observations can stop the vehicle; confirmed green observations can resume only when the path is clear."),
      param="TeslaTrafficSignalControlEnabled",
    )
    self.traffic_stop_reference = option_item_sp(
      title=tr("Traffic Light Stop Reference"),
      param="TeslaTrafficStopReference",
      min_value=20,
      max_value=120,
      value_change_step=5,
      label_callback=lambda value: f"{value / 10.0:.1f} m",
      description=tr("Higher values stop earlier before Tesla's reported traffic-control point."),
    )
    self.traffic_control_max_speed = option_item_sp(
      title=tr("Traffic Light Control Maximum Speed"),
      param="TeslaTrafficControlMaxSpeed",
      min_value=20,
      max_value=120,
      value_change_step=5,
      label_callback=lambda value: f"{value} km/h",
      description=tr("Do not establish a new traffic-light control event above this speed."),
    )
    self.auto_speed_limit_toggle = toggle_item_sp(
      tr("Automatic Speed Limit (Experimental)"),
      "",
      param="TeslaAutoSpeedLimit",
    )
    self.eap_coexist_toggle = toggle_item_sp(
      tr("OP + Stock EAP/Autopark Coexistence"),
      "",
      param="TeslaEapCoexist",
    )
    self.items = [self.coop_steering_toggle, self.mads_screen_button, self.traffic_control_toggle,
                  self.traffic_stop_reference, self.traffic_control_max_speed, self.auto_speed_limit_toggle,
                  self.eap_coexist_toggle]

  def update_settings(self):
    coop_steering_desc = (
      f"{tr('Converts light steering input into steering-wheel rotation.')}<br>" +
      f"{tr('The faster you go, the stiffer the steering gets.')}"
    )

    enable_offroad_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to toggle.")
    if not ui_state.is_offroad():
      coop_steering_desc = f"<b>{enable_offroad_msg}</b><br><br>{coop_steering_desc}"

    self.coop_steering_toggle.set_description(coop_steering_desc)

    self.coop_steering_toggle.action_item.set_enabled(ui_state.is_offroad())
    self.traffic_control_toggle.action_item.set_enabled(ui_state.is_offroad())
    self.traffic_stop_reference.action_item.set_enabled(ui_state.is_offroad())
    self.traffic_control_max_speed.action_item.set_enabled(ui_state.is_offroad())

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

    auto_speed_limit_desc = (
      f"{tr('Syncs the Tesla cruise set speed to the resolved speed limit (with offset) using the right scroll wheel.')} " +
      f"{tr('Works independently of Speed Limit mode, and stays inactive while Speed Limit Assist is selected.')}<br><br>" +
      f"{tr('Scrolling the wheel yourself pauses it. Scroll in the opposite direction within 1.5 s, or re-engage, to resume.')}"
    )
    if not ui_state.is_offroad():
      auto_speed_limit_desc = f"<b>{enable_offroad_msg}</b><br><br>{auto_speed_limit_desc}"
    self.auto_speed_limit_toggle.set_description(auto_speed_limit_desc)
    self.auto_speed_limit_toggle.set_visible(has_vehicle_bus and ui_state.has_longitudinal_control)
    self.auto_speed_limit_toggle.action_item.set_enabled(ui_state.is_offroad())

    eap_coexist_desc = (
      f"{tr('Allows openpilot and stock Tesla EAP/Autopark/Summon to coexist via atomic bus ownership.')}<br>" +
      f"{tr('Single-pull (or single right scroll press on stalkless models) engages openpilot; double-pull/press engages stock EAP.')}"
    )
    if not ui_state.is_offroad():
      eap_coexist_desc = f"<b>{enable_offroad_msg}</b><br><br>{eap_coexist_desc}"
    self.eap_coexist_toggle.set_description(eap_coexist_desc)
    self.eap_coexist_toggle.action_item.set_enabled(ui_state.is_offroad())
