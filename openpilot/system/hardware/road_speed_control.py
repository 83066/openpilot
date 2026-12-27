"""Tesla speed policy shared by card, local simulation and the UI."""
import json
import math
from pathlib import Path
import time

from openpilot.common.road_limits import MapLimitReader, PREVIEW_MAX_DECEL, recent

SHADOW_DISABLED = Path("/data/road_speed_shadow.disabled")
SHADOW_STATUS = Path("/dev/shm/road_speed_shadow.json")
CONFIG = Path("/data/road_speed_control.json")
STATUS = Path("/dev/shm/road_speed_control.json")
CONFIRM = Path("/dev/shm/road_speed_confirm.json")
ROOT = Path("/data/road_speed_control")
MAX_OFFSET_KPH = 10
OFFSETS = (0, 5, 10)
DEFAULTS = {"enabled": False, "sync": True, "mode": 2, "source": 3, "offset": 0, "style": 1,
            "ahead": True, "manual": True, "protect": True, "maximum": 120}
STYLES = ["舒适", "标准", "灵敏"]
# Extra dwell only on upward steps. The original minimum interval remains in force.
UP_INTERVAL_NS = (1_000_000_000, 750_000_000, 500_000_000)
MODES = ["仅显示", "仅降速", "自动升降", "提速需确认"]
SOURCES = ["原车优先", "地图优先", "双源一致", "仅原车"]
ORIGINS = {"car": "原车 CAN", "map": "地图", "both": "双源一致", "ahead": "前方地图"}
STATES = {"tracking": "短时距离估算", "preview_hold": "预告中断 · 保持限速", "off": "已关闭", "display": "仅显示", "idle": "等待巡航", "missing": "数据不足", "stable": "确认限速中",
          "conflict": "来源冲突", "manual": "手动优先", "waiting": "等待确认", "down": "降速", "up": "提速",
          "hold": "维持目标", "ahead": "提前减速", "blocked": "禁止提速"}


class TeslaLogRoute:
  """Select only the diagnostic processes, never control or CAN publishers."""

  def __init__(self):
    self.tesla = None

  def __call__(self, started, params, CP):
    if not started:
      self.tesla = None
      return False
    # manager clears CarParams on every onroad transition. card writes it
    # synchronously before the first carState. The next bus copy may be 50 s away.
    # CP from SubMaster can still describe the previous route.
    if self.tesla is None:
      from opendbc.car.structs import CarParams
      from capnp import KjException

      try:
        raw = params.get("CarParams")
        if not raw:
          return False
        with CarParams.from_bytes(raw) as current:
          if not current.brand:
            return False
          self.tesla = current.brand == "tesla" and not current.notCar
      except (OSError, KjException, ValueError, TypeError, RuntimeError):
        return False
    return self.tesla


def shadow_enabled():
  # The previous opt-in marker is no longer required. Only an explicit opt-out persists.
  try:
    SHADOW_DISABLED.stat()
  except FileNotFoundError:
    return True
  except OSError:
    return False
  return False


def set_shadow_enabled(enabled):
  if enabled:
    SHADOW_DISABLED.unlink(missing_ok=True)
  else:
    SHADOW_DISABLED.touch(mode=0o600, exist_ok=True)


def read(path):
  try:
    obj = json.loads(path.read_text())
    return obj if isinstance(obj, dict) else {}
  except (ValueError, OSError):
    return {}


def write(path, data):
  tmp = path.with_suffix(".tmp")
  tmp.write_text(json.dumps(data, allow_nan=False, separators=(",", ":")))
  tmp.replace(path)


def config():
  raw = read(CONFIG)
  result = DEFAULTS.copy()
  for k, default in DEFAULTS.items():
    v = raw.get(k)
    if type(v) is type(default) and (
        type(v) is bool or
        (v in range(30, 131, 5) if k == "maximum" else (0 <= v <= MAX_OFFSET_KPH if k == "offset" else 0 <= v <= (2 if k == "style" else 3)))
    ):
      result[k] = v
  # Loading an incomplete legacy file must not silently opt a driver into wheel control.
  if result["enabled"] and type(raw.get("sync")) is not bool:
    result["sync"] = False
  if result["enabled"] and (type(raw.get("mode")) is not int or raw["mode"] not in range(4)):
    result["mode"] = 0
  if result["enabled"] and (type(raw.get("maximum")) is not int or raw["maximum"] not in range(30, 131, 5)):
    result["maximum"] = 80
  result["manual"] = result["protect"] = True
  return result


def status(now):
  data = read(STATUS)
  return data if recent(now, data.get("ns"), 1.) else {}


def limit(kph):
  return round(kph) if math.isfinite(kph) and 5 <= kph <= 150 else None


class TeslaCAN:
  """tesla_model3_party.dbc DI_state and DAS_status."""
  def __init__(self):
    self.units_ns = self.limit_ns = 0
    self.code = 0
    self.metric = True
    self.stock_setting = None
    self.wheel_ns = self.tick_ns = self.last_scroll_ns = self.direction = 0
    self.idle = True
    self.gesture = False
    self.template = None

  def wheel(self, frame, stamp):
    # VCLEFT_switchStatus mux 1 on Tesla Vehicle CAN.
    if stamp <= self.wheel_ns or len(frame.dat) != 8 or frame.dat[0] & 3 != 1:
      return
    self.wheel_ns = stamp
    d = frame.dat
    ticks = d[3] & 63
    self.template = None if (d[0] & 0x78 or d[1] or d[2] & 63 or ticks or d[4] & 15) else bytes(d)
    if ticks:
      self.last_scroll_ns = stamp
    if not ticks:
      self.idle = True
    elif self.idle:
      direction = -1 if ticks & 32 else 1
      self.gesture = direction == -self.direction and recent(stamp, self.tick_ns, 1.5)
      self.direction = direction
      self.tick_ns = stamp
      self.idle = False

  def observe(self, event):
    for frame in event.can:
      if event.valid and frame.src == 1 and frame.address == 0x3C2:
        self.wheel(frame, event.logMonoTime)
      elif frame.src == 0 and frame.address == 646 and event.logMonoTime > self.units_ns:
        self.units_ns = event.logMonoTime if event.valid and len(frame.dat) == 8 else 0
        if self.units_ns:
          self.metric = bool(frame.dat[3] & 1)
          self.stock_setting = frame.dat[2] if self.metric and frame.dat[1] >> 4 == 2 else None
      elif frame.src == 2 and frame.address == 923 and event.logMonoTime > self.limit_ns:
        self.limit_ns = event.logMonoTime if event.valid and len(frame.dat) == 8 else 0
        if self.limit_ns:
          self.code = frame.dat[1] & 31

  def value(self, now):
    if recent(now, self.units_ns, 1.) and recent(now, self.limit_ns, .5) and 0 < self.code < 31:
      return limit(self.code * 5 * (1 if self.metric else 1.609344))
    return None


def resolve(source, car, mapped):
  if source == 3:
    return car, "car"
  if source == 2:
    return (car, "both") if car and car == mapped else (None, None)
  if mapped and (source == 1 or not car):
    return mapped, "map"
  return car, "car" if car else None


def approach_distance(speed, ahead):
  # Reserve time for 1 Hz map updates, polling, actuator lag, jerk ramp and the cruise taper.
  # This is a planning estimate, not a command to brake.
  end = ahead / 3.6
  return max(0., speed**2 - end**2) / (2 * .95) + speed * 3.5


SYNC_STATES = {"disabled": "已关闭", "bus": "未识别车辆总线", "restart": "下一行程生效", "offline": "等待 Panda",
               "pandad_legacy": "旧版 pandad · 仅 OP 限速", "h7_legacy": "Panda 能力缺失 · 仅 OP 限速",
               "unknown": "固件能力未知·同步停用", "no_long": "固件未开放纵向", "mode": "等待 Tesla 纵向模式",
               "firmware": "固件未开放同步", "locked": "安全层未放行", "stale": "等待车辆报文", "units": "仅支持公里制",
               "idle": "等待全控", "ready": "就绪", "pending": "等待原车反馈", "manual": "驾驶员调速",
               "limited": "规划限制提速", "neutral": "等待滚轮回中", "fault": "反馈异常·本次仅降速"}


def active_preview(row):
  # Policy targets include the offset. The posted limit remains separate for display.
  return bool(row.get("source") == "ahead" and not row.get("conflict") and row.get("preview_ready", False)
          and row.get("ahead") and row.get("target") == row.get("effective_limit") and row.get("distance"))


def short_notice(row, active, cfg, elapsed=0.):
  """Warn before confirmation on a short approach. Never promote an unconfirmed limit to control."""
  pending = (row["state"] in ("stable", "manual") and row.get("set_kph") and row["ahead"] and
             row["ahead"] < row["set_kph"] and row["speed_kph"] >= 90.)
  if not (active and cfg["mode"] and cfg["ahead"] and row["source"] == "ahead" and not row["conflict"]
          and (pending or active_preview(row))):
    return False
  speed, end = row["speed_kph"] / 3.6, row.get("effective_limit", row["ahead"]) / 3.6
  # Estimate the transition back to normal cruise braking around 20-25 m/s.
  # Charge actuator and ramp delay only once per confirmed approach.
  if speed <= end + 1. or not row["distance"]:
    return False
  split = min(speed, max(23., end + 7.5))
  braking = (speed**2 - split**2) / (2 * PREVIEW_MAX_DECEL) + (split**2 - end**2) / (2 * 1.1)
  # The map period is already partially spent while waiting for confirmation.
  reserve = speed * (2.25 + max(0., 1. - elapsed) if pending else .5 + max(0., 1.75 - elapsed))
  return 0. < row["distance"] < braking + reserve


def preview_shortfall_m(row):
  """Best-case distance deficit at the preview brake limit, excluding ramp and lag.
  Diagnostic only. A zero deficit does not guarantee timely deceleration.
  """
  if not active_preview(row):
    return 0.
  speed, end = row["speed_kph"] / 3.6, row["effective_limit"] / 3.6
  return max(0., (speed**2 - end**2) / (2. * PREVIEW_MAX_DECEL) - row["distance"])


def warning_limit(data, now):
  value = data.get("ahead")
  if data.get("warning") is True and recent(now, data.get("ns"), .4) and type(value) is int and 5 <= value <= 150:
    return value
  return None


class SpeedPolicy:
  def __init__(self):
    self.cfg = self.current = self.last_set = None
    self.manual = False
    self.manual_token = self.manual_request = self.confirmed_limit = None
    self.last = self.wheel_seen = 0
    self.map_reader = MapLimitReader()
    self.disputed = False
    self.agreement = None
    self.tracked = None
    self.last_speed = 0.
    self.previous_distance = 0.
    self.feedback = self.cluster = self.last_feedback = None
    self.feedback_ns = 0
    self.before_raise = None
    self.matched_ns = 0
    self.preview = self.preview_limit = self.preview_margin = None
    self.reset_confirmation()

  def reset_confirmation(self):
    self.pending = self.token = None
    self.since = 0
    self.first = ()

  def acknowledge_setting(self, setting, direction):
    self.last_set = setting
    if direction > 0 and self.before_raise is not None:
      # Only a complete stock + cruise + OP acknowledgement commits a step.
      # Partial feedback and requests still in flight must remain reversible.
      self.before_raise = None if setting >= self.current else max(self.before_raise, setting)

  def withdraw_raise(self):
    if self.current is not None:
      self.current = min(self.current, self.last_set, self.before_raise or self.current)
    self.before_raise = None
    self.reset_confirmation()

  def observe_wheel(self, now, can, cluster):
    """A physical change pauses automation immediately. Only matching feedback can resume it."""
    event = None
    if can.tick_ns > self.wheel_seen and recent(now, can.tick_ns, .5):
      self.wheel_seen = can.tick_ns
      resume = can.gesture and self.manual and recent(can.tick_ns, self.matched_ns, 1.5)
      self.matched_ns = 0
      self.feedback = (can.tick_ns, can.direction, resume, self.cluster)
      event = "wheel"
    self.cluster = cluster
    if self.feedback is not None:
      stamp, direction, gesture, before = self.feedback
      if not recent(now, stamp, 1.2) or before is None or cluster is None:
        self.feedback = None
        return "unconfirmed"
      if cluster != before:
        self.feedback = None
        if (cluster - before) * direction <= 0:
          return "opposite"
        self.matched_ns = 0 if gesture else stamp
        return "resume" if gesture else "matched"
    return event

  def _conflict(self, cfg, car, mapped, car_ns, map_ns):
    # A missing source cannot resolve the last disagreement. Require a full
    # second of matching readings, with independent updates from both sources.
    if cfg["source"] == 3:
      return False
    if car and mapped and car != mapped:
      self.disputed = True
    if not car or car != mapped:
      self.agreement = None
    elif self.disputed:
      if not self.agreement or self.agreement[0] != car:
        self.agreement = car, car_ns, map_ns
      if min(car_ns - self.agreement[1], map_ns - self.agreement[2]) >= 1_000_000_000:
        self.disputed = False
    return self.disputed

  def step(self, now, cfg, car, mapped, speed, setting, ahead=None, distance=None, confirm=None,
           *, car_ns=None, map_ns=None, wheel=None, preview_confirmed=True, sync_pending=False, map_status="aligned"):
    # For direct simulations each step supplies a new observation unless stamps are provided.
    car_ns = now if car_ns is None else car_ns
    map_ns = now if map_ns is None else map_ns
    if not recent(now, car_ns, .5):
      car = None
    if not recent(now, map_ns, 2.):
      mapped = ahead = None
    dt = (now - self.last) * 1e-9
    if self.tracked and 0. < dt <= .6:
      self.tracked["remaining"] -= .5 * (speed + self.last_speed) * dt
    self.last_speed = speed
    if self.cfg != cfg or not recent(now, self.last, .6):
      self.agreement = None
      if not cfg["enabled"] or not cfg["mode"] or not cfg["ahead"]:
        self.tracked = None
      elif self.tracked and not 0 < dt <= .6:
        self.tracked["stamp"] = 0
      self.withdraw_raise()
      self.preview = self.preview_limit = self.preview_margin = None
      self.confirmed_limit = self.manual_request = self.manual_token = None
      self.cfg = cfg.copy()
      confirm = None
    self.last = now
    target, origin = resolve(cfg["source"], car, mapped)
    conflict = self._conflict(cfg, car, mapped, car_ns, map_ns)
    mismatch = bool(car and mapped and car != mapped)
    # A map on a different road cannot lower the cruise setting either.
    if mismatch and cfg["source"] == 1:
      target, origin = car, "car"
    if self.disputed and not car and cfg["source"] != 3:
      target = None
    if not mapped and not car:
      conflict = False  # report missing while retaining dispute memory
    tracking = False
    hold = False
    if self.tracked:
      event = self.tracked
      left = event["remaining"]
      if target and target <= event["limit"] and (not mismatch or origin == "car"):
        # Do not clear on one sample. Let a lower sign enter normal confirmation.
        ahead = distance = None
      elif (preview_confirmed and ahead and ahead < event["limit"] and not mismatch and not conflict
            and map_status == "aligned" and target and distance and distance <= approach_distance(speed, ahead)):
        # A new, stricter verified approach still needs its own confirmation below.
        pass
      elif (left <= 0 or ahead != event["limit"] or not preview_confirmed or mismatch or
            not distance or abs(distance - left) > max(12., speed * .5)):
        # Dead-reckon only a short interruption of an established approach.
        # Reject contradictory geometry immediately. A longer loss retains
        # the cap but never supplies stale distance to the cruise brake law.
        hold = True
        if (left > 0 and not mismatch and not conflict and recent(now, event["stamp"], 3.)
            and map_status in ("current", "map_stale", "gps_stale", "fix", "recovering", "aligned")
            and (not ahead or (ahead == event["limit"] and distance and abs(distance - left) <= max(12., speed * .5)))):
          ahead, distance = event["limit"], left
          tracking = True
        else:
          ahead = distance = None
    # Retain the first warning distance separately from the shrinking distance during braking.
    # A map preview is a reduction only. Car-only and dual-source modes
    # require agreement on the current road, never a map fallback for a raise.
    preview_allowed = (not conflict and not mismatch and map_status == "aligned"
                       and (cfg["source"] in (0, 1) or (car is not None and car == mapped)))
    if tracking:
      self.preview = target = ahead
      origin = "ahead"
    elif (cfg["ahead"] and preview_allowed and mapped and target and ahead and ahead < min(mapped, target)
        and distance is not None and 0 < distance < 10000):
      needed = approach_distance(speed, ahead)
      if self.preview_limit != ahead or distance > self.previous_distance + max(15., speed):
        self.preview = None
        self.preview_margin = round(distance - needed, 1)
      self.preview_limit = ahead
      self.previous_distance = distance
      if self.preview == ahead or distance <= needed:
        self.preview = ahead
        target, origin = ahead, "ahead"
    else:
      self.preview = self.preview_limit = self.preview_margin = None
    offset = max(0, min(MAX_OFFSET_KPH, int(cfg.get("offset", 0))))
    effective_target = min(130, target + offset) if target else None
    row = {"ns": now, "effective_limit": effective_target, "preview_ready": False, "initial_margin_m": self.preview_margin, "car": car, "map": mapped, "ahead": ahead, "distance": distance, "source": origin,
           "limit": target, "offset": offset, "set_kph": setting, "speed_kph": round(speed*3.6, 1), "conflict": conflict, "wheel": wheel}

    row.update(tracking=tracking, preview_hold=hold)

    def result(state):
      if state not in ("waiting", "manual"):
        self.token = None
      target = None if state in ("idle", "off", "display") else self.current
      if self.manual and target is not None:
        self.manual_token = self.manual_token or f"manual-{now}"
        return dict(row, state="manual", target=target, token=self.manual_token)
      return dict(row, state=state, target=target, token=self.token)

    if not cfg["enabled"] or cfg["mode"] == 0:
      self.current = self.last_set = self.before_raise = None
      self.manual = False
      self.confirmed_limit = self.manual_token = self.manual_request = None
      self.reset_confirmation()
      return result("off" if not cfg["enabled"] else "display")
    if setting is None:
      # Invalid samples and pedal overrides do not authorize leaving a manual hold.
      self.withdraw_raise()
      self.matched_ns = 0
      self.confirmed_limit = self.manual_request = self.manual_token = None
      self.feedback = None
      return result("idle")
    if self.current is None:
      self.current = setting
    changed = self.last_set is not None and setting != self.last_set
    if changed or wheel:
      self.before_raise = self.manual_token = self.manual_request = self.token = None
      # Scroll repeats must not keep resetting a pending reduction.
      if not effective_target or effective_target >= self.current:
        self.reset_confirmation()
      self.manual = cfg["manual"] and wheel != "resume"
      # A physical scroll can always lower the plan. A higher setting needs a
      # fresh, independently confirmed ceiling, even during a manual hold.
      previous = self.current
      self.current = min(previous, setting)
      if (self.manual and not self.tracked and car and wheel == "matched" and self.last_set is not None and setting > self.last_set
          and effective_target and not conflict and not self.preview and cfg["mode"] == 2):
        if self.confirmed_limit is not None and setting > previous:
          self.current = max(self.current, min(setting, self.confirmed_limit, effective_target, cfg["maximum"]))
        self.manual_request = (effective_target, origin)
    self.last_set = setting
    if self.manual and (not cfg["manual"] or (self.manual_token and self.manual_token == confirm)):
      self.manual = False
      self.manual_token = self.manual_request = None
      self.reset_confirmation()
      confirm = None
    if not effective_target or conflict or self.preview or hold or not car:
      self.confirmed_limit = None
    if not effective_target or conflict or self.preview or hold or not car or self.manual_request != (effective_target, origin):
      self.manual_request = None
    if hold:
      if not tracking:
        self.reset_confirmation()
      self.confirmed_limit = self.manual_request = None
      if tracking and self.current == effective_target:
        row["preview_ready"] = True
      return result("tracking" if tracking else "preview_hold")
    if not effective_target:
      self.withdraw_raise()
      return result("conflict" if conflict else "missing")
    if not car and self.before_raise is not None:
      self.withdraw_raise()
    if conflict and cfg["protect"]:
      if self.before_raise is not None:
        self.withdraw_raise()
      if effective_target >= self.current and (not car or car != mapped):
        self.reset_confirmation()
        return result("conflict")
    key = (effective_target, origin, conflict and car != mapped)
    stamps = (car_ns, map_ns) if origin == "both" else (car_ns,) if origin == "car" else (map_ns,)
    if key != self.pending:
      self.pending, self.since, self.token, self.first = key, now, None, stamps
    # Confirm signs separately from the current setting. Otherwise "hold" can
    # accept a stale limit on the very next wheel movement.
    new_span = min(stamp - initial for stamp, initial in zip(stamps, self.first, strict=True))
    elapsed = now - self.since
    persistent = elapsed >= 1_000_000_000 and new_span >= 900_000_000
    downward = elapsed >= 500_000_000 and new_span > 0
    if origin == "ahead" and not preview_confirmed:
      return result("stable")
    row["preview_ready"] = origin == "ahead" and downward
    if self.tracked and origin != "ahead" and downward and target <= self.tracked["limit"]:
      self.tracked = None
    if row["preview_ready"] and self.current >= effective_target:
      self.tracked = dict(limit=ahead, remaining=distance, stamp=map_ns)
    if effective_target > self.current and (conflict or not car or self.tracked):
      return result("conflict" if conflict else "blocked")
    if not conflict and not self.preview and ((downward and effective_target <= self.current) or persistent):
      self.confirmed_limit = effective_target
    if self.manual:
      if downward and effective_target < self.current:
        self.current = effective_target
      if persistent and self.manual_request is not None:
        # A confirmed scroll before the first stable sign can still select a
        # lower manual speed. Never replay that request against a later sign.
        self.manual_request = None
        if setting >= effective_target:
          self.manual = False
          self.manual_token = None
        elif setting > self.current:
          self.current = max(self.current, min(setting, cfg["maximum"]))
      if self.manual:
        return result("manual")
    proposed = min(effective_target, cfg["maximum"]) if effective_target > self.current else effective_target
    row["proposed"] = proposed
    if effective_target > self.current and (cfg["mode"] == 1 or proposed < self.current or self.preview):
      return result("blocked")
    if proposed == self.current:
      # A cap can rise below an already higher driver setting without any
      # wheel traffic. Retire the rollback point once the vehicle gets there.
      if persistent and not sync_pending and setting >= proposed and speed * 3.6 >= proposed - .5:
        self.before_raise = None
      return result("hold")
    if not (persistent if proposed > self.current else downward):
      return result("stable")
    if proposed > self.current and cfg["mode"] == 3:
      if not self.token or confirm != self.token:
        self.token = self.token or f"{now}-{proposed}"
        return result("waiting")
    up = proposed > self.current
    self.before_raise = (self.before_raise or self.current) if up else None
    self.current = proposed
    return result("up" if up else "ahead" if self.preview else "down")


def sample(sm, gps, now, can, policy, cfg, *, live=None, sync_pending=False):
  def fresh(name, ttl):
    return sm.valid[name] and recent(now, sm.logMonoTime[name], ttl)

  loc = sm[gps]
  if live is None:
    cs = sm["carState"]
    valid = fresh("carState", .2)
    active = fresh("carControl", .2) and sm["carControl"].longActive
    confirmation = read(CONFIRM) if policy.token else {}
  else:
    cs, valid, active, confirmation = live
  valid = valid and cs.canValid and math.isfinite(cs.vEgo) and 0 <= cs.vEgo < 100
  active = active and valid and not cs.brakePressed and not cs.gasPressed
  setting = round(cs.vCruise) if active and 0 < cs.vCruise <= 200 else None
  speed = max(0., cs.vEgo) if valid else 0.
  snapshot = policy.map_reader.read(sm, gps, speed, now)
  mapped = limit(snapshot.current * 3.6)
  ahead = limit(snapshot.ahead * 3.6)
  distance = round(snapshot.distance, 1) if ahead else None
  token = confirmation.get("token") if recent(now, confirmation.get("ns"), 2.) else None
  cluster = getattr(cs, "vCruiseCluster", 0.)
  wheel = policy.observe_wheel(now, can, round(cluster) if active and 0 < cluster <= 200 else None)
  row = policy.step(now, cfg, can.value(now) if valid else None, mapped, speed, setting, ahead, distance, token,
                   car_ns=can.limit_ns, map_ns=sm.logMonoTime["liveMapDataSP"], wheel=wheel, preview_confirmed=snapshot.confirmed,
                   sync_pending=sync_pending, map_status=snapshot.status)
  if wheel:
    policy.last_feedback, policy.feedback_ns = wheel, now
  row["wheel_status"] = policy.last_feedback if recent(now, policy.feedback_ns, 2.) else None
  row.update(raw_distance=round(sm["liveMapDataSP"].speedLimitAheadDistance, 1) if ahead else None,
             map_status=snapshot.status, preview_confirmed=snapshot.confirmed,
             map_age_ms=round((now - sm.logMonoTime["liveMapDataSP"]) / 1e6) if recent(now, sm.logMonoTime["liveMapDataSP"], 60.) else None,
             gps_accuracy=loc.horizontalAccuracy if 0 < loc.horizontalAccuracy < 1e5 else None,
             car_ns=can.limit_ns, map_ns=sm.logMonoTime["liveMapDataSP"], gps_ns=sm.logMonoTime[gps])
  return row


def segment(route):
  import re
  import shutil
  ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
  if not re.fullmatch(r"[a-zA-Z0-9_-]{1,96}", route) or shutil.disk_usage(ROOT).free < 2*1024**3:
    raise ValueError("invalid route or low space")
  for path in sorted(ROOT.glob("speed-*.jsonl"), key=lambda p: p.stat().st_mtime_ns)[:-239]:
    path.unlink()
  return (ROOT / f"speed-{route}-{time.monotonic_ns()}.jsonl").open("x")


def run():
  from openpilot.common.params import Params
  params = Params()
  route = out = None
  rotate = refresh = flush = 0.
  logging = False
  while True:
    start = time.monotonic()
    if start >= refresh:
      current = params.get("CurrentRoute")
      allow_log = config()["enabled"] and not params.get_bool("DisableLogging")
      if logging != allow_log or route != current:
        logging, route, rotate = allow_log, current, 0.
      refresh = start + 1
    row = status(time.monotonic_ns())
    try:
      if start >= rotate:
        if out:
          out.close()
          out = None
        rotate = start + 60
        if route and logging:
          out = segment(route.decode() if isinstance(route, bytes) else route)
      if out and row:
        out.write(json.dumps(row, allow_nan=False, separators=(",", ":"))+"\n")
        if start >= flush:
          out.flush()
          flush = start + 1
    except (OSError, ValueError) as exc:
      print("Road speed log paused", exc, flush=True)
      out, rotate = None, start + 10
    time.sleep(max(.01, .2 - (time.monotonic()-start)))


def main():
  while True:
    try:
      run()
    except Exception:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception("Road speed logging paused")
      time.sleep(5)


if __name__ == "__main__":
  main()
