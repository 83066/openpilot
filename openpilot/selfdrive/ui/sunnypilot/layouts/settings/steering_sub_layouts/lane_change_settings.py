"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Callable
import pyray as rl

from opendbc.sunnypilot.car.interfaces import has_bsm
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp, option_item_sp, LineSeparatorSP
from openpilot.system.ui.widgets.network import NavButton
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.widgets import Widget

from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode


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
      title=lambda: "导航模型自动打灯",
      description=lambda: ("按导航大模型输出自动打灯，无最低车速要求。变道是否执行由下方各检查项和自动变道延时决定。"),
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
      ("TeslaLanePermissionCheck", "原车左右变道可用检查", "开启：启动变道前读取 CH 0x247，8 允许左侧、9 允许右侧、10 允许双侧。其他状态或数据过期不允许启动；关闭：跳过此项。"),
      ("TeslaLaneRequestCheck", "0x247 目标车过慢检查", "左20/右21。默认开启；关闭后此项不再阻止启动或触发中途复查，命中原因仍显示为已跳过。约1秒生效，请停车操作。"),
      ("TeslaLaneSideCheck", "0x399 侧方障碍检查", "左11/右12。默认开启；关闭后此项不再阻止启动或触发中途复查，命中原因仍显示为已跳过。约1秒生效，请停车操作。"),
      ("TeslaLaneFrontCheck", "0x399 前方障碍检查", "左13/右14。默认开启；关闭后此项不再阻止启动或触发中途复查，命中原因仍显示为已跳过。约1秒生效，请停车操作。"),
      ("TeslaLaneTtcCheck", "0x399 碰撞时间限制检查", "左22/右24。默认开启；关闭后此项不再阻止启动或触发中途复查，命中原因仍显示为已跳过。约1秒生效，请停车操作。"),
      ("LaneChangeRecheck", "变道开始后障碍物复查", "开启：变道开始后，目标侧盲区或所选 CH 障碍物原因出现时撤回变道意图；关闭：只在开始前检查。"),
      ("SmartCruiseControlVision", "视觉转弯减速", "按模型预测曲率提前减速，无最低车速门槛。需要 SP 纵向控制生效。"),
    ):
      self._feature_toggles[key] = toggle_item_sp(param=key, title=title, description=description)

    items = [self._lane_change_timer]
    for item in (*self._feature_toggles.values(), self._bsm_delay, self._road_edge_block):
      items.extend((LineSeparatorSP(40), item))

    return items

  def _update_state(self):
    super()._update_state()
    self._update_toggles()

  def _render(self, rect):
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
