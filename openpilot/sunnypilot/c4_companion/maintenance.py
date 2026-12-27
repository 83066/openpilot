"""Companion maintenance. No writes to vehicle message buses."""
from collections import deque
import math
from pathlib import Path
import subprocess
import threading
import time

from openpilot.sunnypilot.c4_companion.care import identify

LEASE = Path("/dev/shm/c4_gnss_test_until")
BACKUP = Path("/data/c4_companion/driver-backup.json")


def gps_requested():
  try:
    return 0 < float(LEASE.read_text()) - time.monotonic() <= 6
  except (OSError, ValueError):
    return False


class Instruments:
  def __init__(self):
    self.faults = None
    self.lock = threading.RLock()
    self.until = self.start = self.last = self.sat_stamp = 0.
    self.used = self.visible = self.signal = self.accuracy = self.first = None
    self.fixed = False
    self.messages = 0
    self.reason = "idle"
    self.events = deque(maxlen=48)
    self.processes = {}
    self.last_plan = self.last_model = self.started_at = 0.
    self.route = ""
    self.process_ts = 0.

  def request(self, duration, ready):
    if type(duration) is not int or duration not in (0, 60, 300, 600):
      raise ValueError("测试时长无效")
    with self.lock:
      if not duration:
        self.stop("stopped")
      else:
        if not ready() or not Path("/dev/ttyHS0").exists() or Path("/persist/comma/use-quectel-gps").exists():
          raise ValueError("请结束行程并确认 u-blox 可用")
        if self.until:
          raise ValueError("GPS 测试进行中")
        self.start = time.monotonic()
        self.until = self.start + duration
        self.last = self.sat_stamp = self.messages = 0
        self.used = self.visible = self.signal = self.accuracy = self.first = None
        self.fixed = False
        self.reason = "running"
        self.renew(self.start)
      return self.gps()

  def renew(self, now):
    tmp = LEASE.with_suffix(".tmp")
    tmp.write_text(str(now + 5))
    tmp.replace(LEASE)

  def stop(self, reason):
    self.until = 0.
    self.reason = reason
    LEASE.unlink(missing_ok=True)

  def gps(self):
    with self.lock:
      now = time.monotonic()
      fresh = 0 < self.last and 0 <= now - self.last < 2.
      sats = 0 < self.sat_stamp and 0 <= now - self.sat_stamp < 2.
      return dict(state=self.reason, remaining=max(0, math.ceil(self.until-now)), messages=self.messages,
                  available=Path("/dev/ttyHS0").exists() and not Path("/persist/comma/use-quectel-gps").exists(),
                  fresh=fresh, fix=fresh and self.fixed, used=self.used if fresh else None, visible=self.visible if sats else None,
                  signal=self.signal if sats else None, accuracy=self.accuracy if fresh and self.fixed else None,
                  first=self.first, lastUsed=self.used, lastVisible=self.visible, lastSignal=self.signal)

  def event(self, kind, detail=""):
    if kind:
      with self.lock:
        now = time.monotonic()
        if not any(r["kind"] == kind and 0 <= now-r["mono"] < 30 for r in self.events):
          self.events.append(dict(kind=kind, ts=time.time(), mono=now, route=self.route))
          if self.faults and not detail:
            self.faults.add(kind, "", self.route)
        if self.faults and detail:
          self.faults.add(kind, detail, self.route)

  def observe(self, msg):
    hit = identify(msg)
    if hit:
      self.event(*hit)

  def watch(self, messaging, ready, params, log):
    sm = messaging.SubMaster(["gpsLocationExternal", "managerState", "modelV2", "longitudinalPlan", "deviceState"])
    next_renew = 0.
    sat_sock = None
    while True:
      try:
        sm.update(0)
        now = time.monotonic()
        started = sm.valid["deviceState"] and sm["deviceState"].started
        with self.lock:
          if self.until:
            if started or not ready():
              self.stop("interrupted")
            elif now >= self.until:
              self.stop("finished")
            elif now >= next_renew:
              self.renew(now)
              next_renew = now + 1
          if started and not self.started_at:
            self.started_at = now
          if started and not self.route:
            route = params.get("CurrentRoute")
            self.route = route.decode() if isinstance(route, bytes) else (route or "")
          if not started:
            self.started_at = 0.
            self.route = ""
          if sm.updated["managerState"] and sm.valid["managerState"]:
            self.process_ts = now
            self.processes = {p.name: ("running" if p.running else "failed" if p.shouldBeRunning else "idle")
                              for p in sm["managerState"].processes if p.name in ("plannerd","modeld","ubloxd","pigeond","timed","loggerd","ui","controlsd","card","radard","pandad","hardwared")}
            for name, state in self.processes.items():
              if state == "failed":
                self.event(name + " 未运行")
          for name, attr in (("modelV2","last_model"), ("longitudinalPlan","last_plan")):
            if sm.updated[name] and sm.valid[name]:
              setattr(self, attr, now)
            if started and now-self.started_at > 6 and now-getattr(self, attr) > 2:
              self.event(name + " 等待数据")
          if sm.updated["gpsLocationExternal"] and sm.valid["gpsLocationExternal"]:
            g = sm["gpsLocationExternal"]
            if 0 <= now - sm.logMonoTime["gpsLocationExternal"]*1e-9 < 2:
              self.last, self.used, self.fixed = now, g.satelliteCount, g.hasFix
              self.accuracy = round(g.horizontalAccuracy, 1) if math.isfinite(g.horizontalAccuracy) else None
              if self.until:
                self.messages += 1
                if g.hasFix and self.first is None:
                  self.first = round(now-self.start, 1)
          if self.until:
            if sat_sock is None:
              sat_sock = messaging.sub_sock("ubloxGnss", conflate=False)
            for msg in messaging.drain_sock(sat_sock):
              if msg.valid and msg.ubloxGnss.which() == "satReport" and 0 <= now-msg.logMonoTime*1e-9 < 2:
                svs = msg.ubloxGnss.satReport.svs
                self.visible, self.signal, self.sat_stamp = len(svs), max((s.cno for s in svs), default=0), now
          else:
            sat_sock = None
          if started and now-self.started_at > 60 and (not self.fixed or now-self.last > 2):
            self.event("GPS 无定位")
      except Exception:
        log.exception("companion health sample")
      time.sleep(.2 if self.until or self.started_at else .5)


def system_info(params, instruments):
  from openpilot.system import clock_guard
  def get(k):
    value = params.get(k)
    return value.decode(errors="replace") if isinstance(value, bytes) else value
  def interface(name):
    try:
      return (Path("/sys/class/net") / name / "operstate").read_text().strip()
    except OSError:
      return "unknown"
  with instruments.lock:
    return dict(branch=get("GitBranch"), commit=get("GitCommit"), version=get("Version"), update=get("UpdaterState"),
                available=params.get_bool("UpdaterFetchAvailable"), clock=clock_guard.trusted(), ntp=clock_guard.NTP.exists(),
                wlan0=interface("wlan0"), wlan1=interface("wlan1"), processes=instruments.processes if time.monotonic()-instruments.process_ts < 5 else {},
                incidents=list(instruments.events)[::-1], gps=instruments.gps(), backup=BACKUP.is_file())


def settings():
  from openpilot.system.hardware import driving_learning as learning, road_speed_control as road
  profile = road.read(learning.ROOT / "profile.json")
  speed = road.status(time.monotonic_ns())
  return dict(speed=road.config(), shadow=road.shadow_enabled(), learning=learning.enabled(),
              progress=profile.get("progress", {}), habits=profile.get("habits", {}), live={k: speed.get(k) for k in
              ("car","stock_kph","effective_limit","target","plan_kph","sync_state","state")})


def apply_settings(body):
  from openpilot.system.hardware import driving_learning as learning, road_speed_control as road
  if set(body) != {"speed", "learning", "shadow"} or any(type(body[k]) is not bool for k in ("learning", "shadow")):
    raise ValueError("配置格式错误")
  cfg = body["speed"]
  if not isinstance(cfg, dict) or set(cfg) != set(road.DEFAULTS) or any(type(cfg[k]) != type(v) for k,v in road.DEFAULTS.items()):
    raise ValueError("限速参数不完整")
  if (cfg["source"] != 3 or cfg["mode"] not in range(4) or cfg["offset"] not in range(11) or cfg["style"] not in range(3)
      or cfg["maximum"] not in range(30,131,5) or not cfg["manual"] or not cfg["protect"]):
    raise ValueError("仅支持原车限速，请核对参数范围")
  road.write(road.CONFIG, cfg)
  road.set_shadow_enabled(body["shadow"])
  learning.set_enabled(body["learning"])
  return settings()


def update(params, action):
  if action not in ("check", "download") or params.get("UpdaterState") not in (b"idle", "idle"):
    raise ValueError("更新服务不可用或正在工作")
  if action == "download" and not params.get_bool("UpdaterFetchAvailable"):
    raise ValueError("没有可下载更新")
  signal = "-SIGUSR1" if action == "check" else "-SIGHUP"
  subprocess.run(["pkill", signal, "-f", r"^openpilot\.system\.updated\.updated$"], timeout=3, check=True)
  return {"ok": True}
