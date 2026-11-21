"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla_control import TeslaControlSettingsAdapter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.tesla_settings import CHOICES, TITLES, option_kwargs
from openpilot.system.ui.lib.multilang import tr, trf
from openpilot.system.ui.sunnypilot.widgets.list_view import multiple_button_item_sp, toggle_item_sp, option_item_sp

COOP_STEERING_MIN_KMH = 23
OEM_STEERING_MIN_KMH = 48
KM_TO_MILE = 0.621371


class TeslaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.control_profile = TeslaControlSettingsAdapter()
    self.coop_steering_toggle = toggle_item_sp(tr(TITLES["TeslaCoopSteering"]), "", param="TeslaCoopSteering")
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
    self.items = [self.control_profile.radar_backend, self.coop_steering_toggle,
                  self.mads_screen_button, self.control_profile.traffic_control_mode,
                  self.control_profile.traffic_stop_reference,
                  self.control_profile.traffic_control_max_speed,
                  self.control_profile.settings_button, self.blindspot_ambient_toggle,
                  self.blindspot_ambient_day_brightness, self.blindspot_ambient_brightness]

  def update_settings(self):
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

    self.control_profile.update_settings()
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
