"""Tesla road speed control, independent of the existing SLA settings."""
import time

from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiToggle, BigToggle
from openpilot.selfdrive.ui.ui_state import ui_state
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

    self.review = BigToggle("驾驶影子记录", initial_state=road.SHADOW_FLAG.is_file(), toggle_callback=self.toggle_review,
                            description="记录限速、跟车、踏板和转向，不改变控制。\n手动路测请另行关闭限速辅助。\n仅停车设置，本机保留约四小时。")
    self.review_status = BigButton("影子记录状态")
    self.review_last = BigButton("最近记录 · 本次开机")
    self.target = BigButton("限速目标", "等待数据", description="未同步时受驾驶员设定速度约束。\n规划器统一采用较低的有效上限。")
    self.action = BigButton("调速状态")
    self.confirm = BigButton("确认提速", description="只确认当前限速目标。\n开启同步时可能上调原车巡航。")
    self.confirm.set_click_callback(self.accept)
    self.resume = BigButton("恢复调速", description="解除本次手动调速暂停。")
    self.resume.set_click_callback(self.accept)
    self.verify = BigToggle("自动增速确认", toggle_callback=lambda on: self.save("mode", 3 if on else 2),
                            description="开启后，提速需要确认。\n仅在两种升降速模式间切换。")
    self.sync = toggle("sync", "原车巡航同步", "需要车辆总线和匹配的 Panda 固件。停车开启，下一行程生效。可能上调原车设定速度。")
    self.ceiling = BigButton("提速上限", description="点击以 5 km/h 递增，130 后回到 30。\n只限制提速。")
    self.ceiling.set_click_callback(lambda: self.save("maximum", 30 if self.cfg["maximum"] >= 130 else self.cfg["maximum"]+5))
    self.info = {k: BigButton(title) for k, title in (("limit", "当前限速"), ("source", "限速来源"), ("car", "原车 CAN"),
                                                    ("map", "地图限速"), ("data", "数据状态"), ("p4", "P4 对照"), ("wheel", "滚轮反馈"),
                                                    ("sync", "原车同步状态"), ("ack", "同步反馈"), ("margin", "预告余量"),
                                                    ("ahead", "前方地图限速"), ("distance", "剩余距离"), ("raw", "原始距离"),
                                                    ("match", "路径校验"), ("age", "地图消息年龄"), ("gps", "GPS 水平精度"))}
    self._scroller.add_widgets([
      self.review, self.review_status, self.review_last,
      toggle("enabled", "限速辅助", "全控下实际改变巡航目标，默认关闭。"),
      self.target, self.action, self.confirm, self.resume,
      choice("mode", "控制模式", road.MODES, "仅显示、仅降速、自动升降或确认提速。"),
      choice("source", "限速来源", road.SOURCES, "比较原车 CAN 与 C4 地图。\nP4 只作对照。"),
      self.verify, self.ceiling,
      toggle("ahead", "前方提前减速", "原车或地图优先时，计算前方降速距离。"),
      toggle("manual", "手动调速优先", "调速后暂停调速，可点恢复。\n支持原车滚轮时，1.5 秒内反向滚动并收到双向反馈也可恢复。"),
      toggle("protect", "限速异常保护", "两来源冲突时禁止提速。\n过期数据始终剔除。"),
      self.sync, *self.info.values(),
    ])
    for key in ("manual", "protect"):
      self.switches[key].set_enabled(False)
    self.refresh()

  def toggle_review(self, enabled):
    if ui_state.is_offroad():
      try:
        if enabled:
          road.SHADOW_FLAG.touch(mode=0o600, exist_ok=True)
        else:
          road.SHADOW_FLAG.unlink(missing_ok=True)
      except OSError:
        self.review_status.set_value("保存失败")
    self.review.set_checked(road.SHADOW_FLAG.is_file())

  def refresh(self):
    for key, button in self.switches.items():
      button.set_checked(self.cfg[key])
    for key, (button, labels) in self.choices.items():
      button.set_value(labels[self.cfg[key]])
    self.verify.set_enabled(self.cfg["mode"] >= 2)
    self.verify.set_checked(self.cfg["mode"] == 3)
    self.ceiling.set_value(f'{self.cfg["maximum"]} km/h')
    self.next_refresh = 0.

  def save(self, key, value):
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
    now = time.monotonic_ns()
    armed = road.SHADOW_FLAG.is_file()
    self.review.set_enabled(ui_state.is_offroad())
    self.review.set_checked(armed)
    record = road.read(road.SHADOW_STATUS)
    label = "已关闭"
    if armed:
      label = "等待行程" if ui_state.is_offroad() else "未收到记录状态"
      if road.recent(now, record.get("ns"), 2.5):
        if record.get("state") == "error":
          label = "记录异常"
        elif record.get("state") == "route":
          label = "等待行程编号"
        elif road.recent(now, record.get("last"), 2.5):
          label = f"记录中 · {record.get('count', 0)}"
        else:
          label = "等待 D 挡数据"
    self.review_status.set_value(label)
    last = road.read(road.SHADOW_STATUS.with_name("speed_last.json"))
    count = last.get("count")
    route = last.get("route")
    self.review_last.set_value(f"{route[:8]} · {count} 条" if isinstance(route, str) and type(count) is int else "--")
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
    for key in ("target", "car", "map", "limit"):
      button = self.target if key == "target" else self.info[key]
      value = data.get(key)
      button.set_value(f"{value} km/h" if type(value) is int else "--")
    self.info["source"].set_value(road.ORIGINS.get(data.get("source"), "--"))
    self.info["data"].set_value("来源冲突" if data.get("conflict") else "有效" if data.get("limit") else "无有效限速")
    sync_status = road.SYNC_STATES.get(data.get("sync_state"), "等待数据") if self.cfg["sync"] else "已关闭"
    self.info["sync"].set_value(sync_status)
    feedback = {"pending": "等待反馈", "manual": "驾驶员接管", "partial": "等待数据一致", "recovered": "反馈已恢复",
                "ok": "已确认", "timeout": "反馈超时", "interrupted": "同步中断", "mismatch": "反馈不符"}
    self.info["ack"].set_value(feedback.get(data.get("feedback_status"), "--"))
    matches = {"gps_stale": "GPS 未更新", "map_stale": "地图未更新", "fix": "定位无效或过期", "accuracy": "定位精度不足",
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
    match = data["p4"].get("comparison") if isinstance(data.get("p4"), dict) else None
    self.info["p4"].set_value({"agree": "一致", "disagree": "不一致", "unknown": "待核对"}.get(match, "无数据·不影响限速"))
