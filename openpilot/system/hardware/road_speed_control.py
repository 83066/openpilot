"""Tesla speed policy shared by card, local simulation and the UI."""
import json
import math
from pathlib import Path
import time

from openpilot.common.road_limits import MapLimitReader, recent

SHADOW_DISABLED = Path("/data/road_speed_shadow.disabled")
SHADOW_STATUS = Path("/dev/shm/road_speed_shadow.json")
CONFIG = Path("/data/road_speed_control.json")
STATUS = Path("/dev/shm/road_speed_control.json")
CONFIRM = Path("/dev/shm/road_speed_confirm.json")
ROOT = Path("/data/road_speed_control")
DEFAULTS = {"enabled": False, "sync": False, "mode": 3, "source": 0, "ahead": True, "manual": True, "protect": True, "maximum": 80}
MODES = ["仅显示", "仅降速", "自动升降", "提速需确认"]
SOURCES = ["原车优先", "地图优先", "双源一致", "仅原车"]
ORIGINS = {"car": "原车 CAN", "map": "地图", "both": "双源一致", "ahead": "前方地图"}
STATES = {"off": "已关闭", "display": "仅显示", "idle": "等待巡航", "missing": "数据不足", "stable": "确认限速中",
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
    if type(v) is type(default) and (type(v) is bool or (v in range(30, 131, 5) if k == "maximum" else 0 <= v <= 3)):
      result[k] = v
  result["manual"] = result["protect"] = True
  return result


def status(now):
  data = read(STATUS)
  return data if recent(now, data.get("ns"), 1.) else {}


def limit(kph):
  return round(kph) if math.isfinite(kph) and 5 <= kph <= 150 else None


class TeslaCAN:
  """tesla_model3_party.dbc DI_state and DAS_status before any P4 substitution."""
  def __init__(self):
    self.units_ns = self.limit_ns = 0
    self.code = 0
    self.metric = True
    self.stock_setting = None
    self.wheel_ns = self.tick_ns = self.direction = 0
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
               "unknown": "固件能力未知·同步停用", "no_long": "固件未开放纵向", "mode": "等待 Tesla 纵向模式",
               "firmware": "固件未开放同步", "locked": "安全层未放行", "stale": "等待车辆报文", "units": "仅支持公里制",
               "idle": "等待全控", "ready": "就绪", "pending": "等待原车反馈", "manual": "驾驶员调速",
               "limited": "规划限制提速", "neutral": "等待滚轮回中", "fault": "反馈异常·本次仅降速"}


def short_notice(row, active, cfg, elapsed=0.):
  """Warn before confirmation on a short approach. Never promote an unconfirmed limit to control."""
  pending = (row["state"] == "stable" and row.get("set_kph") and row["ahead"] and
             row["ahead"] < row["set_kph"] and row["speed_kph"] >= 90.)
  if not (active and cfg["mode"] and cfg["ahead"] and row["source"] == "ahead" and not row["conflict"]
          and (pending or (row["state"] in ("ahead", "hold") and row["target"] == row["ahead"]))):
    return False
  speed, end = row["speed_kph"] / 3.6, row["ahead"] / 3.6
  # Estimate the transition back to normal cruise braking around 20-25 m/s.
  # Charge actuator and ramp delay only once per confirmed approach.
  if speed <= end + 1. or not row["distance"]:
    return False
  split = min(speed, max(23., end + 7.5))
  braking = (speed**2 - split**2) / (2 * 1.6) + (split**2 - end**2) / (2 * 1.1)
  # The map period is already partially spent while waiting for confirmation.
  reserve = speed * (2.25 + max(0., 1. - elapsed) if pending else .5 + max(0., 1.75 - elapsed))
  return 0. < row["distance"] < braking + reserve


def warning_limit(data, now):
  value = data.get("ahead")
  if data.get("warning") is True and recent(now, data.get("ns"), .4) and type(value) is int and 5 <= value <= 150:
    return value
  return None


class SpeedPolicy:
  def __init__(self):
    self.cfg = self.current = self.last_set = None
    self.manual = False
    self.last = self.wheel_seen = 0
    self.map_reader = MapLimitReader()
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

  def step(self, now, cfg, car, mapped, speed, setting, ahead=None, distance=None, confirm=None,
           *, car_ns=None, map_ns=None, wheel=None, preview_confirmed=True):
    # For direct simulations each step supplies a new observation unless stamps are provided.
    car_ns = now if car_ns is None else car_ns
    map_ns = now if map_ns is None else map_ns
    if not recent(now, car_ns, .5):
      car = None
    if not recent(now, map_ns, 2.):
      mapped = ahead = None
    if self.cfg != cfg or not recent(now, self.last, .6):
      self.withdraw_raise()
      self.preview = self.preview_limit = self.preview_margin = None
      self.cfg = cfg.copy()
      confirm = None
    self.last = now
    target, origin = resolve(cfg["source"], car, mapped)
    conflict = bool(car and mapped and car != mapped and cfg["source"] != 3)
    # Retain the first warning distance separately from the shrinking distance during braking.
    if (cfg["ahead"] and cfg["source"] in (0, 1) and mapped and target and ahead and ahead < min(mapped, target)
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
    row = {"ns": now, "initial_margin_m": self.preview_margin, "car": car, "map": mapped, "ahead": ahead, "distance": distance, "source": origin,
           "limit": target, "set_kph": setting, "speed_kph": round(speed*3.6, 1), "conflict": conflict, "wheel": wheel}

    def result(state):
      if state not in ("waiting", "manual"):
        self.token = None
      target = None if state in ("idle", "off", "display") else self.current
      return dict(row, state=state, target=target, token=self.token)

    if not cfg["enabled"] or cfg["mode"] == 0:
      self.current = self.last_set = self.before_raise = None
      self.manual = False
      self.reset_confirmation()
      return result("off" if not cfg["enabled"] else "display")
    if setting is None:
      # Invalid samples and pedal overrides do not authorize leaving a manual hold.
      self.withdraw_raise()
      self.matched_ns = 0
      self.feedback = None
      return result("idle")
    if self.current is None:
      self.current = setting
    changed = self.last_set is not None and setting != self.last_set
    if changed or wheel:
      self.before_raise = None
      self.reset_confirmation()
      if cfg["manual"] and (changed or wheel != "resume"):
        self.manual = True
      self.current = setting if self.manual else min(self.current, setting)
    self.last_set = setting
    if not cfg["manual"] or wheel == "resume":
      self.manual = False
    if self.manual:
      if not self.token or confirm != self.token:
        self.token = self.token or f"manual-{now}"
        return result("manual")
      self.manual = False
      self.token = None
      confirm = None
    if not target:
      self.withdraw_raise()
      return result("conflict" if conflict else "missing")
    if conflict and cfg["protect"]:
      if self.before_raise is not None:
        self.withdraw_raise()
      if target >= self.current:
        self.reset_confirmation()
        return result("conflict")
    key = (target, origin, conflict)
    stamps = (car_ns, map_ns) if origin == "both" else (car_ns,) if origin == "car" else (map_ns,)
    if key != self.pending:
      self.pending, self.since, self.token, self.first = key, now, None, stamps
    proposed = min(target, cfg["maximum"]) if target > self.current else target
    row["proposed"] = proposed
    if target > self.current and (cfg["mode"] == 1 or proposed < self.current or self.preview):
      return result("blocked")
    if proposed == self.current:
      return result("hold")
    # Count independent observations, never multiple polls of one cached map or CAN frame.
    min_span = 900_000_000 if proposed > self.current else 1
    new_samples = all(stamp - initial >= min_span for stamp, initial in zip(stamps, self.first, strict=True))
    if origin == "ahead" and not preview_confirmed:
      return result("stable")
    if not new_samples or now - self.since < (1_000_000_000 if proposed > self.current else 500_000_000):
      return result("stable")
    if proposed > self.current and cfg["mode"] == 3:
      if not self.token or confirm != self.token:
        self.token = self.token or f"{now}-{proposed}"
        return result("waiting")
    up = proposed > self.current
    self.before_raise = (self.before_raise or self.current) if up else None
    self.current = proposed
    return result("up" if up else "ahead" if self.preview else "down")


def sample(sm, gps, now, can, policy, cfg, *, live=None):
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
                   car_ns=can.limit_ns, map_ns=sm.logMonoTime["liveMapDataSP"], wheel=wheel, preview_confirmed=snapshot.confirmed)
  if wheel:
    policy.last_feedback, policy.feedback_ns = wheel, now
  row["wheel_status"] = policy.last_feedback if recent(now, policy.feedback_ns, 2.) else None
  row.update(raw_distance=round(sm["liveMapDataSP"].speedLimitAheadDistance, 1) if ahead else None,
             map_status=snapshot.status, preview_confirmed=snapshot.confirmed,
             map_age_ms=round((now - sm.logMonoTime["liveMapDataSP"]) / 1e6) if recent(now, sm.logMonoTime["liveMapDataSP"], 60.) else None,
             gps_accuracy=loc.horizontalAccuracy if 0 < loc.horizontalAccuracy < 1e5 else None,
             car_ns=can.limit_ns, map_ns=sm.logMonoTime["liveMapDataSP"], gps_ns=sm.logMonoTime[gps])
  return row


def p4_review(shadow, now):
  # Ages refer to C4 receipt of accepted CH frames, not the sensor clock.
  fields = {"0x238": ("UI_gpsRoadMatch", "UI_roadClass", "UI_controlledAccess"),
            "0x239": ("DAS_virtualLaneWidth", "DAS_virtualLaneC0", "DAS_virtualLaneViewRange"),
            "0x247": ("laneChangeState",), "0x24a": ("DAS_plannerState", "DAS_behaviorType", "DAS_offsetSide"),
            "0x5d9": ("leadTargetDx", "secondLeadTargetDx", "leadTargetVxRel"),
            "0x2f8": ("UI_gpsVehicleHeading", "UI_gpsVehicleSpeed", "UI_gpsNmeaMIA", "UI_mppSpeedLimit", "UI_mapSpeedLimitUnits"),
            "0x309": ("accuracy",)}
  data, ages = {}, {}
  for key, names in fields.items():
    values, age = shadow.at(key, now)
    ages[key] = age
    if values:
      data.update({name: values.get(name) for name in names})
  from opendbc.sunnypilot.car.tesla.map_speed_limit import limit_kph
  kph = limit_kph(data)
  matched = data.get("UI_gpsRoadMatch") == 1 and 0 < (data.get("accuracy") or 0) <= 20
  return {"fields": data, "rx_age_ms": ages, "matched": matched, "map_kph": kph if matched and kph else None}


P4 = Path("/dev/shm/road_speed_p4.json")


def publish_p4(shadow, stamp):
  try:
    now = time.monotonic_ns()
    if status(now).get("state") not in (None, "off") or recent(now, read(SHADOW_STATUS).get("ns"), 2.):
      write(P4, dict(p4_review(shadow, stamp), ns=now))
  except (OSError, ValueError, TypeError, KeyError):
    # Optional P4 data must never interrupt the chassis logger.
    pass


def p4_sample(now, row):
  info = read(P4)
  if not recent(now, info.get("ns"), .35):
    return None
  ref = info.get("map_kph")
  if type(ref) not in (int, float) or not 0 < ref <= 150:
    ref = None
  info["comparison"] = ("unknown" if not ref or not row["limit"] else
                        "agree" if abs(ref-row["limit"]) < 1 else "disagree")
  return info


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
