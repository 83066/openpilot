from openpilot.selfdrive.controls.lib.tesla_custom_config import (
  CONTROL_MODE_LABELS,
  COOP_MODE_LABELS,
  LEAD_LAUNCH_LABELS,
  LEVEL_LABELS,
  PRESET_LABELS,
  SLA_MODE_LABELS,
  apply_preset,
  get_auto_lc_smooth_enabled,
  get_auto_personality_enabled,
  get_blinker_pause_lat_enabled,
  get_cem_enabled,
  get_coexist_enabled,
  get_cutin_assist_enabled,
  get_lc_abort_enabled,
  get_p4_enabled,
  get_side_avoid_enabled,
  get_tesla_health_text,
  get_tlssc_alert_enabled,
  get_tlssc_enabled,
  load_config,
  set_auto_lc_smooth_enabled,
  set_auto_personality_enabled,
  set_blinker_pause_lat_enabled,
  set_cem_enabled,
  set_coexist_enabled,
  set_control_mode,
  set_cutin_assist_enabled,
  set_lc_abort_enabled,
  set_level,
  set_p4_enabled,
  set_side_avoid_enabled,
  set_tlssc_alert_enabled,
  set_tlssc_enabled,
)
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiToggle, BigToggle
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.road_speed import RoadSpeedLayout
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller


class TeslaCustomLayoutMici(NavScroller):
  """特斯拉专属定制设置（中文界面 + 实时热生效）。"""

  def __init__(self):
    super().__init__()

    self._preset_toggle = BigMultiToggle(
      "一键驾驶模式",
      PRESET_LABELS,
      select_callback=self._on_preset_select,
      description="一键同步整套参数（1 秒生效）：\n城区丝滑：轻刹-1.75/强起步/标准车距/大角混控\n高速巡航：微调混控/超长滑行/高速柔变道\n拥堵防塞：最紧凑跟车/强起步",
    )
    self._control_mode_toggle = BigMultiToggle(
      "OP控制模式",
      CONTROL_MODE_LABELS,
      select_callback=self._on_control_mode_select,
      description="全控：OP 同时控制横纵向（默认）\n混控：100% 特斯拉原厂物理单踏板 + OP 控方向，踩刹车/上拨拨杆/掰方向盘即退（全控 ↔ 混控 1 秒热切换，无需重启）。",
    )
    self._tlssc_toggle = BigToggle(
      "红绿灯辅助",
      initial_state=get_tlssc_enabled(),
      toggle_callback=set_tlssc_enabled,
      description="读取特斯拉 0x25D 红绿灯与停止线距离，红灯提前柔滑停线、绿灯自动起步，高速自动拦截。\n修改后 1 秒内生效。",
    )
    self._tlssc_alert_toggle = BigToggle(
      "红绿灯提示",
      initial_state=get_tlssc_alert_enabled(),
      toggle_callback=set_tlssc_alert_enabled,
      description="红灯减速与盲区等待时在屏幕显示中文状态，绿灯起步/需点油门时发出短提示音。\n修改后 1 秒内生效。",
    )
    self._auto_pers_toggle = BigToggle(
      "按速切车距",
      initial_state=get_auto_personality_enabled(),
      toggle_callback=set_auto_personality_enabled,
      description="市区低速（<55 km/h）自动紧凑防加塞，快速路保持标准防加塞，高速（≥105 km/h）自动舒适拉开车距。\n修改后 1 秒内生效。",
    )
    self._speed_target = BigButton("智能道路限速", "巡航调速")
    self._speed_target.set_click_callback(lambda: gui_app.push_widget(RoadSpeedLayout()))
    self._sla_toggle = BigMultiToggle(
      "视觉限速",
      SLA_MODE_LABELS,
      select_callback=self._on_sla_select,
      description="基于特斯拉视觉+地图融合限速自动平滑压低巡航上限，防区间测速与骤降限速：\n关闭 / 原限速 / +5 / +10%",
    )
    self._cutin_toggle = BigToggle(
      "加塞缓刹",
      initial_state=get_cutin_assist_enabled(),
      toggle_callback=set_cutin_assist_enabled,
      description="前车突然近距离切入且相对减速时，提前 0.3~0.5 秒轻柔收速，减少急刹点头。\n修改后 1 秒内生效。",
    )
    self._lc_abort_toggle = BigToggle(
      "变道盲区中止",
      initial_state=get_lc_abort_enabled(),
      toggle_callback=set_lc_abort_enabled,
      description="变道前半段突发盲区/侧碰预警、反打转向灯/方向盘或主动关灯时，立刻中止变道拉回原车道并锁定防反复横跳。\n修改后 1 秒内生效。",
    )
    self._auto_lcs_toggle = BigToggle(
      "高速柔变道",
      initial_state=get_auto_lc_smooth_enabled(),
      toggle_callback=set_auto_lc_smooth_enabled,
      description="低速市区变道保持干脆，高速（≥75 km/h）自动切换平顺柔变道，变道更沉稳不晃。\n修改后 1 秒内生效。",
    )
    self._coop_steer_toggle = BigMultiToggle(
      "人机混控转向",
      COOP_MODE_LABELS,
      select_callback=self._on_coop_select,
      description="OP 控车时轻掰方向盘顺滑躲坑/绕电动车（42 km/h 内含 3 秒防猛拉回）：\n关闭 / 微调(1.3) / 标准(2.0) / 大角(2.8) / 自由(3.5)",
    )
    self._side_avoid_toggle = BigToggle(
      "旁车微避让",
      initial_state=get_side_avoid_enabled(),
      toggle_callback=set_side_avoid_enabled,
      description="高速（≥60 km/h）盲区旁车微偏约 18cm；城区（20~80 km/h）前方占半道慢车/障碍按沿途车道余量微偏（最大 35cm、不越线）。\n修改后 1 秒内生效。",
    )
    self._blinker_pause_toggle = BigToggle(
      "低速打灯让权",
      initial_state=get_blinker_pause_lat_enabled(),
      toggle_callback=set_blinker_pause_lat_enabled,
      description="城区极低速（<15 km/h）打转向灯拐弯/掉头时自动松开横向转向，≥15 km/h 打灯正常触发自动变道。",
    )
    self._cem_toggle = BigToggle(
      "高速CEM兜底",
      initial_state=get_cem_enabled(),
      toggle_callback=set_cem_enabled,
      description="高速畅通（≥70 km/h）时自动切回稳定 MPC 巡航防幽灵减速，进入城区/弯道/红绿灯自动恢复端到端。\n修改后 1 秒内生效。",
    )
    self._launch_toggle = BigMultiToggle(
      "红绿灯起步",
      LEVEL_LABELS,
      select_callback=lambda val: self._on_level_select("launch_level", val),
      description="绿灯起步与点油门确认起步的加速度：\n柔和：0.35→1.00 m/s²\n标准：0.50→1.35 m/s²\n积极：0.65→1.85 m/s²",
    )
    self._lead_launch_toggle = BigMultiToggle(
      "跟车起步",
      LEAD_LAUNCH_LABELS,
      select_callback=self._on_lead_launch_select,
      description="堵车跟停后前车起步的跟随速度（红灯绝不跟闯，除非点油门）：\n保守：柔和稳重\n标准：均衡跟脚\n迅捷：前车一动秒跟防加塞",
    )
    self._brake_toggle = BigMultiToggle(
      "红绿灯刹停",
      LEVEL_LABELS,
      select_callback=lambda val: self._on_level_select("brake_level", val),
      description="红灯预判距离与最大舒适减速度：\n柔和：155m / -1.75 m/s²\n标准：135m / -2.40 m/s²\n积极：120m / -2.80 m/s²",
    )
    self._follow_toggle = BigMultiToggle(
      "低速跟车",
      LEVEL_LABELS,
      select_callback=lambda val: self._on_level_select("follow_level", val),
      description="市区低速跟车防加塞起效速度：\n柔和：18~29 km/h（原厂）\n标准：9~20 km/h（平衡）\n积极：5~16 km/h（最紧凑）",
    )
    self._coast_toggle = BigMultiToggle(
      "松油门滑行",
      LEVEL_LABELS,
      select_callback=lambda val: self._on_level_select("coast_level", val),
      description="OP 下踩油门超速后松脚的滑行回速力度：\n柔和：-0.12 m/s²（超长滑行）\n标准：-0.20 m/s²（仿原厂EAP）\n积极：-0.35 m/s²（回速较快）",
    )
    self._coexist_toggle = BigToggle(
      "OP/EAP共存",
      initial_state=get_coexist_enabled(),
      toggle_callback=set_coexist_enabled,
      description=f"单拉进 OP，双拉切原厂 EAP，自动泊车与召唤自动放行。\n系统自检：{get_tesla_health_text()}",
    )
    self._p4_toggle = BigToggle(
      "P4 硬件联动",
      initial_state=get_p4_enabled(),
      toggle_callback=set_p4_enabled,
      description="开启后自动识别局域网 ESP32-P4（雷达避障/电池预热/底盘CAN）；未检测到 P4 时相关功能默认自动停用，无 P4 车辆也可直接关闭。",
    )

    self._scroller.add_widgets([
      self._preset_toggle,
      self._control_mode_toggle,
      self._tlssc_toggle,
      self._tlssc_alert_toggle,
      self._auto_pers_toggle,
      self._sla_toggle,
      self._speed_target,
      self._cutin_toggle,
      self._lc_abort_toggle,
      self._auto_lcs_toggle,
      self._coop_steer_toggle,
      self._side_avoid_toggle,
      self._blinker_pause_toggle,
      self._cem_toggle,
      self._launch_toggle,
      self._lead_launch_toggle,
      self._brake_toggle,
      self._follow_toggle,
      self._coast_toggle,
      self._coexist_toggle,
      self._p4_toggle,
    ])
    self._refresh()

  def show_event(self):
    super().show_event()
    self._refresh()

  def _refresh(self):
    cfg = load_config()
    self._preset_toggle.set_value(PRESET_LABELS[cfg["preset_mode"]])
    self._control_mode_toggle.set_value(CONTROL_MODE_LABELS[cfg["control_mode"]])
    self._tlssc_toggle.set_checked(get_tlssc_enabled())
    self._tlssc_alert_toggle.set_checked(get_tlssc_alert_enabled())
    self._auto_pers_toggle.set_checked(get_auto_personality_enabled())
    self._sla_toggle.set_value(SLA_MODE_LABELS[cfg["sla_mode"]])
    self._cutin_toggle.set_checked(get_cutin_assist_enabled())
    self._lc_abort_toggle.set_checked(get_lc_abort_enabled())
    self._auto_lcs_toggle.set_checked(get_auto_lc_smooth_enabled())
    self._coop_steer_toggle.set_value(COOP_MODE_LABELS[cfg["coop_mode"]])
    self._side_avoid_toggle.set_checked(get_side_avoid_enabled())
    self._blinker_pause_toggle.set_checked(get_blinker_pause_lat_enabled())
    self._cem_toggle.set_checked(get_cem_enabled())
    self._launch_toggle.set_value(LEVEL_LABELS[cfg["launch_level"]])
    self._lead_launch_toggle.set_value(LEAD_LAUNCH_LABELS[cfg["lead_launch_level"]])
    self._brake_toggle.set_value(LEVEL_LABELS[cfg["brake_level"]])
    self._follow_toggle.set_value(LEVEL_LABELS[cfg["follow_level"]])
    self._coast_toggle.set_value(LEVEL_LABELS[cfg["coast_level"]])
    self._coexist_toggle.set_checked(get_coexist_enabled())
    self._p4_toggle.set_checked(get_p4_enabled())

  def _on_level_select(self, key: str, label: str):
    if label in LEVEL_LABELS:
      set_level(key, LEVEL_LABELS.index(label))
      set_level("preset_mode", 3)
      self._preset_toggle.set_value(PRESET_LABELS[3])

  def _on_lead_launch_select(self, label: str):
    if label in LEAD_LAUNCH_LABELS:
      set_level("lead_launch_level", LEAD_LAUNCH_LABELS.index(label))
      set_level("preset_mode", 3)
      self._preset_toggle.set_value(PRESET_LABELS[3])

  def _on_sla_select(self, label: str):
    if label in SLA_MODE_LABELS:
      set_level("sla_mode", SLA_MODE_LABELS.index(label))

  def _on_coop_select(self, label: str):
    if label in COOP_MODE_LABELS:
      set_level("coop_mode", COOP_MODE_LABELS.index(label))
      set_level("preset_mode", 3)
      self._preset_toggle.set_value(PRESET_LABELS[3])

  def _on_preset_select(self, label: str):
    if label in PRESET_LABELS:
      apply_preset(PRESET_LABELS.index(label))
      self._refresh()

  def _on_control_mode_select(self, label: str):
    if label in CONTROL_MODE_LABELS:
      set_control_mode(CONTROL_MODE_LABELS.index(label))
