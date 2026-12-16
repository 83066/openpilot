import time

from openpilot.selfdrive.controls.lib.tesla_custom_config import (
  P4_PREHEAT_TARGET_LABELS,
  P4_PREHEAT_TARGET_VALUES,
  get_p4_enabled,
  get_p4_preheat_info,
  get_p4_preheat_target_label,
  probe_p4_peer_async,
  set_p4_enabled,
  set_p4_preheat_enabled,
  set_p4_preheat_target_c,
)
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiToggle, BigToggle
from openpilot.system.ui.widgets.scroller import NavScroller


class P4PreheatLayoutMici(NavScroller):
  """独立「电池预热」菜单（通过局域网 P4-CAN 实时同步电芯温度、车外温度与 0x082 预热控制）。"""

  def __init__(self):
    super().__init__()
    self._last_refresh_ts = 0.0
    self._last_probe_ts = 0.0

    self._p4_enabled_toggle = BigToggle(
      "P4 硬件联动",
      initial_state=get_p4_enabled(),
      toggle_callback=self._on_p4_enabled_toggle,
      description="开启后自动识别局域网 ESP32-P4（电池预热/雷达避障/底盘CAN）；未检测到 P4 时相关功能默认自动停用，无 P4 车辆也可直接关闭。",
    )
    self._preheat_toggle = BigToggle(
      "电池预热",
      initial_state=False,
      toggle_callback=self._on_toggle,
      description="通过局域网 P4-CAN 开启/关闭特斯拉电池预热（0x082）。\n达到目标温度自动停止；若 P4 未上线会自动回弹关闭。",
    )
    self._target_toggle = BigMultiToggle(
      "目标温度",
      P4_PREHEAT_TARGET_LABELS,
      select_callback=self._on_target_select,
      description="P4 电池预热自动停止目标温度（默认 50°C，支持 35 / 40 / 45 / 50°C 切换，实时写入 P4 保存）。",
    )
    self._temp_btn = BigButton(
      "电池温度",
      "检测 P4 中...",
      description="实时显示特斯拉 BMS 电芯均温（0x332）与定子加热功率（kW）。点击可立即刷新 P4 状态。",
    )
    self._temp_btn.set_click_callback(self._on_manual_refresh)

    self._link_btn = BigButton(
      "车外与连接",
      "等待连接...",
      description="实时显示车外温度（0x321）与 P4 局域网连接模式/自适应推送频率（低速 10Hz / 高速 2Hz）。点击可立即刷新。",
    )
    self._link_btn.set_click_callback(self._on_manual_refresh)

    self._scroller.add_widgets([
      self._p4_enabled_toggle,
      self._preheat_toggle,
      self._target_toggle,
      self._temp_btn,
      self._link_btn,
    ])
    self._refresh_ui()

  def show_event(self):
    super().show_event()
    if get_p4_enabled():
      probe_p4_peer_async()
    self._last_probe_ts = time.monotonic()
    self._refresh_ui()

  def _render(self, rect):
    now = time.monotonic()
    if (now - self._last_refresh_ts) >= 1.0:
      self._refresh_ui()
    if get_p4_enabled() and (now - self._last_probe_ts) >= 3.0:
      self._last_probe_ts = now
      probe_p4_peer_async()
    return super()._render(rect)

  def _refresh_ui(self):
    self._last_refresh_ts = time.monotonic()
    self._p4_enabled_toggle.set_checked(get_p4_enabled())
    info = get_p4_preheat_info()
    self._preheat_toggle.set_checked(bool(info["preheat_on"]))
    self._target_toggle.set_value(get_p4_preheat_target_label())
    self._temp_btn.set_value(info["temp_summary"])
    self._link_btn.set_value(info["link_summary"])

  def _on_p4_enabled_toggle(self, enabled: bool):
    set_p4_enabled(enabled)
    if enabled:
      probe_p4_peer_async()
      self._last_probe_ts = time.monotonic()
    self._refresh_ui()

  def _on_toggle(self, enabled: bool):
    set_p4_preheat_enabled(enabled)
    # If P4 is offline, immediately reflect rollback so UI never misleads
    info = get_p4_preheat_info()
    if not info["online"]:
      self._preheat_toggle.set_checked(False)
    self._refresh_ui()

  def _on_target_select(self, label: str):
    if label in P4_PREHEAT_TARGET_LABELS:
      idx = P4_PREHEAT_TARGET_LABELS.index(label)
      set_p4_preheat_target_c(P4_PREHEAT_TARGET_VALUES[idx])
      self._refresh_ui()

  def _on_manual_refresh(self):
    probe_p4_peer_async()
    self._last_probe_ts = time.monotonic()
    self._refresh_ui()
