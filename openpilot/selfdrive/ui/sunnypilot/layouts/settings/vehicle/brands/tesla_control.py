from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.tesla_settings import TITLES, option_kwargs
from openpilot.sunnypilot.selfdrive.car.tesla.control_profile import normalize_mads_screen_button
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla_planner import TeslaPlannerSettingsLayout
from openpilot.sunnypilot.selfdrive.traffic_control import TRAFFIC_SIGNAL_CONTROL_PARAM, planner_session_is_active
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp, option_item_sp, toggle_item_sp


class TeslaControlSettings:
  def __init__(self):
    raw_screen_button = ui_state.params.get("TeslaMadsScreenButton", return_default=True)
    screen_button = normalize_mads_screen_button(raw_screen_button)
    if screen_button != raw_screen_button:
      ui_state.params.put("TeslaMadsScreenButton", screen_button, block=True)

    self.planner_settings = button_item_sp(
      title=tr("Longitudinal Planner"), button_text=tr("Customize"),
      description=tr("Select and independently tune Official, Experimental, or TN-NoDEC."),
      callback=lambda: gui_app.push_widget(TeslaPlannerSettingsLayout(gui_app.pop_widget)),
    )

    self.touch_longitudinal_switch = toggle_item_sp(
      title=tr(TITLES["TeslaTouchLongitudinalSwitch"]),
      param="TeslaTouchLongitudinalSwitch",
      description=tr("Use a 4-finger infotainment press to switch longitudinal control between sunnypilot and Tesla ACC."),
      enabled=ui_state.is_offroad,
    )
    self.ap_hybrid = toggle_item_sp(
      title=tr(TITLES["TeslaApHybrid"]),
      param="TeslaApHybrid",
      description=tr("Keep a Tesla AP session available while sunnypilot arbitrates lateral and longitudinal control."),
      enabled=ui_state.is_offroad,
    )
    self.dynamic_ap_longitudinal = toggle_item_sp(
      title=tr(TITLES["TeslaDynamicApLongitudinal"]),
      param="TeslaDynamicApLongitudinal",
      description=tr("Use speed hysteresis to select both Tesla AP control axes or sunnypilot control axes."),
      enabled=ui_state.is_offroad,
    )
    self.dynamic_auto_stock = toggle_item_sp(
      title=tr(TITLES["DynamicAutoStock"]),
      param="DynamicAutoStock",
      description=tr("Select Tesla ACC above the high-speed threshold when the stock longitudinal handoff is ready."),
      enabled=ui_state.is_offroad,
    )
    self.blinker_to_sp = toggle_item_sp(
      title=tr(TITLES["DynamicAutoStockBlinkerToSP"]),
      param="DynamicAutoStockBlinkerToSP",
      description=tr("Return Dynamic Auto Stock ACC to sunnypilot after a confirmed turn signal."),
      enabled=ui_state.is_offroad,
    )
    self.curve_to_sp = toggle_item_sp(
      title=tr(TITLES["DynamicAutoStockCurveToSP"]),
      param="DynamicAutoStockCurveToSP",
      description=tr("Return Dynamic Auto Stock ACC to sunnypilot when vision or map curve control becomes active."),
      enabled=ui_state.is_offroad,
    )
    self.speed_high = option_item_sp(
      title=tr(TITLES["DynamicAutoStockSpeedKph"]),
      param="DynamicAutoStockSpeedKph",
      **option_kwargs("DynamicAutoStockSpeedKph"),
      description=tr("Allow a configured dynamic mode to select Tesla control above this speed."),
    )
    self.speed_low = option_item_sp(
      title=tr(TITLES["DynamicAutoStockSpeedLowKph"]),
      param="DynamicAutoStockSpeedLowKph",
      **option_kwargs("DynamicAutoStockSpeedLowKph"),
      description=tr("Return a configured dynamic mode to sunnypilot below this speed."),
    )
    self.traffic_control_mode = toggle_item_sp(
      title=tr(TITLES["TeslaTrafficSignalControlEnabled"]),
      description=tr("When off, Traffic control is fully disabled; raw Tesla traffic-light data remains available for diagnostics. When on, confirmed red lights can stop the vehicle and confirmed green lights can start it when the path is clear."),  # noqa: E501
      param=TRAFFIC_SIGNAL_CONTROL_PARAM,
    )
    self.traffic_flashing_green_stop = toggle_item_sp(
      title=tr(TITLES["TeslaTrafficFlashingGreenStop"]),
      description=tr("When on, a confirmed flashing green light is treated like an early yellow and stops the vehicle if it can stop comfortably. When off, flashing green is ignored. Tip: pressing the accelerator with a turn signal on below 29 km/h within 60 m of a red or yellow light skips that light; without a turn signal, the accelerator only overrides while pressed."),  # noqa: E501
      param="TeslaTrafficFlashingGreenStop",
    )
    self.traffic_stop_reference = option_item_sp(
      title=tr(TITLES["TeslaTrafficStopReference"]),
      param="TeslaTrafficStopReference",
      **option_kwargs("TeslaTrafficStopReference"),
      description=tr("Adjust how far before Tesla's reported traffic-control point the vehicle stops. Higher values stop earlier; lower values stop closer. Changes apply to the next traffic-light event without restarting."),  # noqa: E501
    )
    self.traffic_control_max_speed = option_item_sp(
      title=tr(TITLES["TeslaTrafficControlMaxSpeed"]),
      param="TeslaTrafficControlMaxSpeed",
      **option_kwargs("TeslaTrafficControlMaxSpeed"),
      description=tr("Do not establish a new traffic-light control event above this speed. Existing braking is never cancelled abruptly, and changes apply without restarting."),  # noqa: E501
    )

  def _update_visibility(self) -> None:
    dynamic_stock = ui_state.params.get_bool("DynamicAutoStock")
    dynamic_ap = ui_state.params.get_bool("TeslaDynamicApLongitudinal")
    ap_hybrid = ui_state.params.get_bool("TeslaApHybrid")
    self.dynamic_ap_longitudinal.set_visible(ap_hybrid)
    self.blinker_to_sp.set_visible(dynamic_stock)
    self.curve_to_sp.set_visible(dynamic_stock)
    self.speed_high.set_visible(dynamic_stock or dynamic_ap)
    self.speed_low.set_visible(dynamic_stock or dynamic_ap)

  def update_longitudinal(self):
    planner_stopped = not planner_session_is_active(ui_state.sm)
    self.traffic_control_mode.action_item.set_enabled(planner_stopped and ui_state.has_longitudinal_control)
    self.traffic_flashing_green_stop.action_item.set_enabled(ui_state.has_longitudinal_control)
    self.traffic_stop_reference.action_item.set_enabled(ui_state.has_longitudinal_control)
    self.traffic_control_max_speed.action_item.set_enabled(ui_state.has_longitudinal_control)

  def update_other(self):
    offroad = ui_state.is_offroad()
    has_longitudinal = ui_state.has_longitudinal_control

    for item in (self.touch_longitudinal_switch, self.dynamic_auto_stock,
                 self.blinker_to_sp, self.curve_to_sp):
      item.action_item.set_enabled(offroad and has_longitudinal)
    self.ap_hybrid.action_item.set_enabled(offroad and has_longitudinal)
    self.dynamic_ap_longitudinal.action_item.set_enabled(offroad and has_longitudinal)
    self.speed_high.action_item.set_enabled(offroad)
    self.speed_low.action_item.set_enabled(offroad)
    self._update_visibility()
