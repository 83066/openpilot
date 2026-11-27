"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Callable
import pyray as rl

from opendbc.sunnypilot.car.interfaces import has_bsm
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp, option_item_sp, LineSeparatorSP
from openpilot.system.ui.widgets.network import NavButton
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.widgets import Widget

from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import NEAR_SIDE_MIN_M, NEAR_SIDE_MAX_M
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode

CAN_CHECK_KEYS = ("TeslaLanePermissionCheck", "TeslaLaneRequestCheck", "TeslaLaneSideCheck", "TeslaLaneFrontCheck",
                  "TeslaLaneTtcCheck", "TeslaLaneNearSideCheck")


class LaneChangeSettingsLayout(Widget):
  def __init__(self, back_btn_callback: Callable):
    super().__init__()
    self._back_button = NavButton(tr("Back"))
    self._back_button.set_click_callback(back_btn_callback)

    items = self._initialize_items()
    self._scroller = Scroller(items, line_separator=False, spacing=0)

  def _initialize_items(self):
    self._lane_change_timer = option_item_sp(
      title=lambda: tr("Auto Lane Change by Blinker"),
      param="AutoLaneChangeTimer",
      description=lambda: tr("Set a timer to delay the auto lane change operation when the blinker is used. " +
                             "No nudge on the steering wheel is required to auto lane change if a timer is set. Default is Nudge.<br>" +
                             "Please use caution when using this feature. Only use the blinker when traffic and road conditions permit."),
      min_value=-1,
      max_value=5,
      value_change_step=1,
      label_callback=(lambda x:
                      tr("Off") if x == -1 else
                      tr("Nudge") if x == 0 else
                      tr("Nudgeless") if x == 1 else
                      f"0.5 {tr('s')}" if x == 2 else
                      f"1 {tr('s')}" if x == 3 else
                      f"2 {tr('s')}" if x == 4 else
                      f"3 {tr('s')}")
    )
    self._nav_lane_change = toggle_item_sp(
      param="NavLaneChange",
      title=lambda: tr("Nav Model Turn Signals"),
      description=lambda: tr("Signal automatically based on the navigation model, with no minimum speed. " +
                             "The checks below and the lane-change delay determine whether to proceed."),
    )
    self._bsm_delay = toggle_item_sp(
      param="AutoLaneChangeBsmDelay",
      title=lambda: tr("Auto Lane Change: Delay with Blind Spot"),
      description=lambda: tr("Toggle to enable a delay timer for seamless lane changes when blind spot monitoring " +
                             "(BSM) detects a obstructing vehicle, ensuring safe maneuvering."),
    )
    self._road_edge_block = toggle_item_sp(
      param="RoadEdgeLaneChangeEnabled",
      title=lambda: tr("Block Lane Change: Road Edge Detection"),
      description=lambda: tr("Blocks the lane change if the model sees a road edge on your signaled side."),
    )

    self._feature_toggles = {"NavLaneChange": self._nav_lane_change}
    for key, title, description in (
      ("TeslaChCan", tr_noop("CH CAN Frames (Bus 1)"),
       tr_noop("Use stock Chassis CAN frames that a CAN gateway forwards to Panda bus 1: 0x24A turn intent, 0x247 lane " +
               "change availability and 0x399 obstacles. Only 8-byte frames on bus 1 are used; other lengths and buses are " +
               "ignored. Shows CH CAN debug info on the driving screen.")),
      ("TeslaChTurnSignal", tr_noop("CH CAN Turn Signals"),
       tr_noop("When 0x24A requests a lane change, send one turn-stalk pulse (0x249) while sunnypilot is engaged. " +
               "Requires CH CAN Frames. Takes effect on the next drive.")),
      ("TeslaChLongAssist", tr_noop("CH CAN Smooth Following (0x5D9)"),
       tr_noop("Uses the stock 0x5D9 lead distance and closing speed to ease off earlier and more gently when closing on a " +
               "slower car, when traffic bunches ahead, or near a close side target. It only lowers acceleration and never " +
               "weakens braking. Requires CH CAN Frames.")),
      ("TeslaAutoOvertake", tr_noop("CH CAN Auto Overtake (Trial)"),
       tr_noop("Above 60 km/h, when a slower lead stays ahead for 3 seconds and 0x239 reports a clear passing lane, send one " +
               "turn-stalk pulse to change lanes, left first. Blind spots, CH blocks, solid lines, close targets, curves, " +
               "navigation and driver input stop it; 15 s cooldown. Requires CH CAN Frames and CH CAN Turn Signals. Off by default.")),
      ("TeslaLanePermissionCheck", tr_noop("Stock Lane Change Availability"),
       tr_noop("Check CH 0x247 before starting a lane change. 8 allows left, 9 allows right, and 10 allows both. This check blocks "
               "only on fresh blocking states. It skips missing or stale data and states 0, 2 (speed), 3 (lane markings), and 4. "
               "Turn off to skip this check.")),
      ("TeslaLaneRequestCheck", tr_noop("0x247 Slow Vehicle Check"),
       tr_noop("Left 20 / right 21. On by default. When off, this check does not block the start or trigger a recheck, but the reason "
               "is shown as skipped. Takes about one second. Change while parked.")),
      ("TeslaLaneSideCheck", tr_noop("0x399 Side Obstacle Check"),
       tr_noop("0x399 left 11/15, right 12/16; 0x247 left 7/8/10, right 12/13/15. On by default. When off, this check does not "
               "block the start or trigger a recheck, but the reason is shown as skipped. Takes about one second. Change while parked.")),
      ("TeslaLaneFrontCheck", tr_noop("0x399 Front Obstacle Check"),
       tr_noop("Left 13 / right 14. On by default. When off, this check does not block the start or trigger a recheck, but the reason "
               "is shown as skipped. Takes about one second. Change while parked.")),
      ("TeslaLaneTtcCheck", tr_noop("0x399 Time-to-Collision Check"),
       tr_noop("Left 22/23 / right 24/25. On by default. When off, this check does not block the start or trigger a recheck, but the reason "
               "is shown as skipped. Takes about one second. Change while parked.")),
      ("TeslaLaneNearSideCheck", tr_noop("0x5D9 Front-Side Target Check (Trial)"),
       tr_noop("With CH CAN on, two recent same-side readings within the selected distance can delay a lane change. " +
               "Off by default. Change while parked.")),
      ("LaneChangeRecheck", tr_noop("Recheck Obstacles During Lane Change"),
       tr_noop("When on, cancel the lane-change intent if a blind spot or selected CH obstacle appears after the start. When off, "
               "check before starting only.")),
    ):
      self._feature_toggles[key] = toggle_item_sp(param=key, title=lambda t=title: tr(t), description=lambda d=description: tr(d))

    self._near_side_distance = option_item_sp(
      title=lambda: tr("0x5D9 Front-Side Distance"),
      param="TeslaLaneNearSideDistance",
      min_value=NEAR_SIDE_MIN_M,
      max_value=NEAR_SIDE_MAX_M,
      label_callback=lambda meters: f"{meters} m",
    )

    items = [self._lane_change_timer]
    self._separators = {}
    for item in (*self._feature_toggles.values(), self._near_side_distance, self._bsm_delay, self._road_edge_block):
      self._separators[item] = LineSeparatorSP(40)
      items.extend((self._separators[item], item))

    return items

  def _update_state(self):
    super()._update_state()
    self._update_toggles()

  def _render(self, rect):
    self._back_button.text = tr("Back")
    self._back_button.set_position(self._rect.x, self._rect.y + 20)
    self._back_button.render()
    # subtract button
    content_rect = rl.Rectangle(rect.x, rect.y + self._back_button.rect.height + 40, rect.width, rect.height - self._back_button.rect.height - 40)
    self._scroller.render(content_rect)

  def show_event(self):
    self._scroller.show_event()

  def _update_toggles(self):
    enable_bsm = ui_state.CP is not None and has_bsm(ui_state.CP, ui_state.CP_SP)
    if not enable_bsm and ui_state.params.get_bool("AutoLaneChangeBsmDelay"):
      ui_state.params.remove("AutoLaneChangeBsmDelay")
    self._bsm_delay.action_item.set_enabled(enable_bsm and ui_state.params.get("AutoLaneChangeTimer", return_default=True) > AutoLaneChangeMode.NUDGE)

    # Tesla-only rows; before fingerprinting (CP is None) keep the user-facing ones visible.
    is_tesla = ui_state.CP is not None and ui_state.CP.brand == "tesla"
    show_can_checks = is_tesla and ui_state.params.get_bool("ShowAdvancedControls")
    for key, item in self._feature_toggles.items():
      visible = show_can_checks if key in CAN_CHECK_KEYS else (ui_state.CP is None or is_tesla)
      item.set_visible(visible)
      self._separators[item].set_visible(visible)
    ch_enabled = ui_state.params.get_bool("TeslaChCan")
    self._feature_toggles["TeslaChTurnSignal"].action_item.set_enabled(ch_enabled)
    self._feature_toggles["TeslaLaneNearSideCheck"].action_item.set_enabled(ch_enabled)
    self._feature_toggles["TeslaChLongAssist"].action_item.set_enabled(ch_enabled)
    self._feature_toggles["TeslaAutoOvertake"].action_item.set_enabled(ch_enabled and ui_state.params.get_bool("TeslaChTurnSignal"))
    self._near_side_distance.set_visible(show_can_checks)
    self._separators[self._near_side_distance].set_visible(show_can_checks)
    self._near_side_distance.action_item.set_enabled(ch_enabled)
