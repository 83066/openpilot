"""Tesla road speed control, independent of the existing SLA settings."""
import time

from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiToggle, BigToggle
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.hardware import driving_learning as learning
from openpilot.system.hardware import road_speed_control as road
from openpilot.system.ui.widgets.scroller import NavScroller


class RoadSpeedLayout(NavScroller):
  def __init__(self):
    super().__init__()
    self.cfg = road.config()
    self.next_refresh = 0.
    self.token = None
    self.switches = {}
    self.choices = {}

    def toggle(key, title, description):
      button = BigToggle(title, initial_state=self.cfg[key], toggle_callback=lambda value: self.save(key, value),
                         description=description)
      self.switches[key] = button
      return button

    def choice(key, title, labels, description):
      button = BigMultiToggle(title, labels, select_callback=lambda value: self.save(key, labels.index(value)),
                              description=description)
      self.choices[key] = (button, labels)
      return button

    self.target = BigButton("限速目标", "等待数据", description="未同步时受驾驶员设定速度约束。\n规划器统一采用较低的有效上限。")
    self.action = BigButton("调速状态")
    self.confirm = BigButton("确认提速", description="只确认当前限速目标。\n开启同步时可能上调原车巡航。")
    self.confirm.set_click_callback(self.accept)
    self.resume = BigButton("恢复调速", description="解除本次手动调速暂停。")
    self.resume.set_click_callback(self.accept)
    self.stock_only = BigButton("当前限速来源", description="仅原车 CAN。旧配置点击切换，前方预告仍由独立开关管理。")
    self.stock_only.set_click_callback(lambda: self.save("source", 3) if ui_state.is_offroad() else None)
    self.verify = BigToggle("自动增速确认", toggle_callback=lambda on: self.save("mode", 3 if on else 2),
                            description="开启后，提速需要确认。\n仅在两种升降速模式间切换。")
    self.sync = toggle("sync", "原车巡航同步", "需要车辆总线和匹配的 Panda 固件。停车开启，下一行程生效。可能上调原车设定速度。")
    self.ceiling = BigButton("提速上限", description="点击以 5 km/h 递增，130 后回到 30。\n只限制提速。")
    self.ceiling.set_click_callback(lambda: self.save("maximum", 30 if self.cfg["maximum"] >= 130 else self.cfg["maximum"]+5))
    self.offset = BigButton("限速偏移", description="点击在 0 / +5 / +10 km/h 间切换。\n偏移最多 10 km/h。仅限制 OP 目标，原车设定可能不同。")
    self.offset.set_click_callback(
      lambda: self.save("offset", road.OFFSETS[(road.OFFSETS.index(self.cfg["offset"]) + 1) % len(road.OFFSETS)]
                        if self.cfg["offset"] in road.OFFSETS else 0)
    )
    self.info = {k: BigButton(title) for k, title in (("stock_kph", "原车巡航设定"), ("set_kph", "OP 巡航设定"),
                                                    ("plan_kph", "规划目标"), ("reason", "限制原因"), ("limit", "当前限速"), ("source", "限速来源"), ("car", "原车 CAN"),
                                                    ("map", "地图限速"), ("data", "数据状态"), ("wheel", "滚轮反馈"),
                                                    ("sync", "原车同步状态"), ("ack", "同步反馈"), ("margin", "预告余量"),
                                                    ("ahead", "前方地图限速"), ("distance", "剩余距离"), ("raw", "原始距离"),
                                                    ("match", "路径校验"), ("age", "地图消息年龄"), ("gps", "GPS 水平精度"))}
    self._scroller.add_widgets([
      toggle("enabled", "限速辅助", "全控下实际改变巡航目标，默认关闭。"),
      self.target, self.action, self.confirm, self.resume,
      choice("mode", "控制模式", road.MODES, "仅显示、仅降速、自动升降或确认提速。"),
      choice("style", "自动提速节奏", road.STYLES, "原车滚轮每次加速同步间隔 1 / 0.75 / 0.5 秒。降速不受影响。"),
      self.stock_only,
      self.verify, self.offset, self.ceiling,
      toggle("ahead", "前方提前减速", "地图预告只用于降速。当前限速冲突或无法核实方向时不采用预告。"),
      toggle("manual", "手动调速优先", "手动降速后暂停提速，仍按道路降速。自动模式上调至限速目标并确认后恢复。\n支持原车滚轮时，1.5 秒内反向滚动并收到双向反馈也可恢复。"),
      toggle("protect", "限速异常保护", "两来源冲突时禁止提速。\n过期数据始终剔除。"),
      self.sync, *self.info.values(),
    ])
    for key in ("manual", "protect"):
      self.switches[key].set_enabled(False)
    self.refresh()

  def refresh(self):
    for key, button in self.switches.items():
      button.set_checked(self.cfg[key])
    for key, (button, labels) in self.choices.items():
      button.set_value(labels[self.cfg[key]])
    self.stock_only.set_value("仅原车 CAN" if self.cfg["source"] == 3 else "旧配置 · 点击切换")
    self.stock_only.set_enabled(self.cfg["source"] != 3 and ui_state.is_offroad())
    self.verify.set_enabled(self.cfg["mode"] >= 2)
    self.verify.set_checked(self.cfg["mode"] == 3)
    self.ceiling.set_value(f'{self.cfg["maximum"]} km/h')
    self.offset.set_value(f'+{self.cfg["offset"]} km/h' if self.cfg["offset"] else "0 km/h")
    self.next_refresh = 0.

  def save(self, key, value):
    if key == "sync" and value and not ui_state.is_offroad():
      self.refresh()
      return
    try:
      road.write(road.CONFIG, {**self.cfg, key: value})
    except OSError:
      self.action.set_value("保存失败")
    self.cfg = road.config()
    self.refresh()

  def accept(self):
    if self.token:
      try:
        road.write(road.CONFIRM, {"ns": time.monotonic_ns(), "token": self.token})
      except OSError:
        self.action.set_value("确认失败")

  def show_event(self):
    super().show_event()
    self.cfg = road.config()
    self.refresh()

  def _update_state(self):
    super()._update_state()
    if time.monotonic() < self.next_refresh:
      return
    self.next_refresh = time.monotonic() + .3
    if ui_state.is_offroad():
      updated = road.config()
      if updated != self.cfg:
        self.cfg = updated
        self.refresh()
    now = time.monotonic_ns()
    self.sync.set_enabled(ui_state.is_offroad() or self.cfg["sync"])
    data = road.status(now)
    if data.get("cfg") != self.cfg or not self.cfg["enabled"]:
      data = {}
    state = data.get("state")
    self.token = data.get("token")
    proposed = data.get("proposed")
    self.confirm.set_value(f"{proposed} km/h" if state == "waiting" and type(proposed) is int else "")
    self.confirm.set_enabled(state == "waiting" and bool(self.token))
    self.resume.set_enabled(state == "manual" and bool(self.token))
    self.action.set_value(road.STATES.get(state, "等待数据" if self.cfg["enabled"] else "已关闭"))
    reasons = {"plan_stale": "等待规划数据", "lower": "其他巡航限制", "braking": "减速中或数据无效",
               "sccVision": "视觉弯道", "sccMap": "地图弯道", "speedLimitAssist": "原有限速辅助",
               "setpoint": "巡航设定较低", "maximum": "提速上限"}
    reason = data.get("reason")
    self.info["reason"].set_value(reasons.get(reason, road.STATES.get(reason, "--")))
    for key in ("target", "car", "map", "limit", "stock_kph", "set_kph", "plan_kph"):
      button = self.target if key == "target" else self.info[key]
      value = data.get(key)
      button.set_value(f"{value:g} km/h" if type(value) in (int, float) else "--")
    self.info["source"].set_value(road.ORIGINS.get(data.get("source"), "--"))
    self.info["data"].set_value("来源冲突" if data.get("conflict") else "有效" if data.get("limit") else "无有效限速")
    sync_status = road.SYNC_STATES.get(data.get("sync_state"), "等待数据") if self.cfg["sync"] else "已关闭"
    self.info["sync"].set_value(sync_status)
    feedback = {"pending": "等待反馈", "manual": "驾驶员接管", "partial": "等待数据一致", "recovered": "反馈已恢复",
                "ok": "已确认", "timeout": "反馈超时", "interrupted": "同步中断", "mismatch": "反馈不符"}
    self.info["ack"].set_value(feedback.get(data.get("feedback_status"), "--"))
    matches = {"recovering": "定位恢复校验中", "gps_stale": "GPS 未更新", "map_stale": "地图未更新", "fix": "定位无效或过期", "accuracy": "定位精度不足",
               "missing": "缺少限速", "current": "仅当前道路", "passed": "已到限速点", "jump": "距离跳变",
               "divergent": "方向不符", "heading": "航向不可靠", "aligned": "方向一致", "distance": "距离无效",
               "unverified": "未验证方向"}
    self.info["match"].set_value(matches.get(data.get("map_status"), "--"))
    for key, field, unit in (("age", "map_age_ms", "ms"), ("gps", "gps_accuracy", "m"), ("ahead", "ahead", "km/h"),
                             ("distance", "distance", "m"), ("raw", "raw_distance", "m")):
      value = data.get(field)
      self.info[key].set_value(f"{value:.0f} {unit}" if type(value) in (int, float) else "--")
    margin = data.get("initial_margin_m")
    self.info["margin"].set_value(f"{margin:+.0f} m" if type(margin) in (float, int) else "--")
    if data.get("wheel_status"):
      labels = {"matched": "方向一致", "opposite": "方向相反", "resume": "已恢复调速",
                "wheel": "等待反馈", "unconfirmed": "未确认"}
      self.info["wheel"].set_value(labels.get(data["wheel_status"], "--"))
    else:
      self.info["wheel"].set_value("--")


class DrivingShadowLayout(NavScroller):
  def __init__(self):
    super().__init__()
    self.next_refresh = 0.
    self.error_until = 0.
    self.toggle = BigToggle("驾驶影子记录", initial_state=road.shadow_enabled(), toggle_callback=self.save,
                            description="仅停车时可设置。记录跟车、踏板、转向和限速，保存在本机，不改变控制。")
    self.status = BigButton("记录状态")
    self.last = BigButton("最近记录", "本次开机暂无记录")
    self.learn_toggle = BigToggle("个性化学习", initial_state=learning.enabled(), toggle_callback=self.save_learning,
                                  description="仅学习手动驾驶，最近 30 趟保存在本机。进度满后待仿真验证，不自动接管。")
    self.learn_status = BigButton("学习状态")
    self.habits = {k: BigButton(v + " · 习惯", description="至少两趟手动驾驶，按行程取中位数。仅供参考。") for k, v in learning.ROADS.items()}
    self.validation = {k: BigButton(v + " · 偏差", description="至少五趟，最近一趟与之前行程中位数的绝对差值。") for k, v in learning.ROADS.items()}
    self.starts = {k: BigButton(v + " · 起步", description="空车道 / 跟车。踩下踏板后首秒平均加速度（m/s²），仅统计手动起步。") for k, v in learning.ROADS.items()}
    self.progress = {k: BigButton(v + " · 估计") for k, v in learning.ROADS.items()}
    self._scroller.add_widgets([self.toggle, self.status, self.last, self.learn_toggle, self.learn_status,
                                BigButton("样本进度", "响应 / 跟车 / 收油"), *self.progress.values(),
                                BigButton("驾驶习惯", "加速响应 / 跟车时距 / 收油响应"), *self.habits.values(),
                                *self.starts.values(),
                                BigButton("最近一趟偏差", "加速响应 / 跟车时距 / 收油响应"), *self.validation.values(),
                                BigButton("个性化控制", "未启用 · 仅学习"),
                                BigButton("采集范围", "特斯拉 · D 挡 · 约 10 Hz"),
                                BigButton("本机保留", "最近 240 段 · 约 4 小时")])

  def save_learning(self, enabled):
    if ui_state.is_offroad():
      try:
        learning.set_enabled(enabled)
        self.error_until = 0.
      except OSError:
        self.error_until = time.monotonic() + 3.
    self.refresh()

  def save(self, enabled):
    if ui_state.is_offroad():
      try:
        road.set_shadow_enabled(enabled)
        self.error_until = 0.
      except OSError:
        self.error_until = time.monotonic() + 3.
    self.refresh()

  def show_event(self):
    super().show_event()
    self.refresh()

  def _update_state(self):
    super()._update_state()
    if time.monotonic() >= self.next_refresh:
      self.refresh()

  def refresh(self):
    self.next_refresh = time.monotonic() + .5
    self.toggle.set_enabled(ui_state.is_offroad())
    armed = road.shadow_enabled()
    self.toggle.set_checked(armed)
    self.learn_toggle.set_enabled(ui_state.is_offroad())
    studying = learning.enabled()
    self.learn_toggle.set_checked(studying)
    state = "已关闭"
    if studying:
      if not armed or ui_state.params.get_bool("DisableLogging"):
        state = "暂停 · 记录关闭"
      elif ui_state.is_offroad():
        state = "等待手动驾驶"
      else:
        info = road.read(road.SHADOW_STATUS)
        if not road.recent(time.monotonic_ns(), info.get("ns"), 2.5):
          state = "等待记录器"
        elif info.get("learning_error") or info.get("state") == "error":
          state = "异常 · 已暂停"
        else:
          state = "仅采集手动驾驶"
    self.learn_status.set_value(state)
    profile = road.read(learning.ROOT / "profile.json")
    for key, value in learning.display(profile).items():
      self.starts[key].set_value(learning.start_text(profile, key))
      self.habits[key].set_value(learning.habit_text(profile, key))
      self.validation[key].set_value(learning.habit_text(profile, key, "last_trip_error"))
      self.progress[key].set_value(value)
    if time.monotonic() < self.error_until:
      label = "保存失败"
    elif not armed:
      label = "已关闭"
    elif ui_state.params.get_bool("DisableLogging"):
      label = "系统日志已关闭"
    elif ui_state.is_offroad():
      label = "已开启 · 等待行程"
    else:
      now = time.monotonic_ns()
      record = road.read(road.SHADOW_STATUS)
      if not road.recent(now, record.get("ns"), 2.5):
        label = "未收到记录状态"
      elif record.get("state") == "error":
        label = "记录异常"
      elif record.get("state") == "route":
        label = "等待行程编号"
      elif road.recent(now, record.get("last"), 2.5):
        label = f"记录中 · {record.get('count', 0)} 条"
      else:
        label = "等待 D 挡数据"
    self.status.set_value(label)
    last = road.read(road.SHADOW_STATUS.with_name("speed_last.json"))
    count, route = last.get("count"), last.get("route")
    self.last.set_value(f"{route[:8]} · {count} 条" if isinstance(route, str) and type(count) is int else "本次开机暂无记录")
