"""Parked-only, bounded companion exports. Never archive unfiltered log records."""
from collections import Counter
from bisect import bisect_right
import hashlib
import json
import math
from pathlib import Path
import re
import secrets
import shutil
import struct
import threading
import time
import zipfile

ROUTE = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}")
DATA = Path("/data")
SOURCES = {"speed": ("road_speed_control", "speed"), "shadow": ("road_speed_shadow", "review"),
           "light": ("tl_shadow", "light"), "p4": ("p4_ch_logs", "ch")}
SAFE = {"carState", "carControl", "controlsState", "radarState", "longitudinalPlan", "longitudinalPlanSP",
        "carStateSP", "drivingModelData", "modelV2", "carOutput", "onroadEvents"}
FIELDS = set("ns at_ns rx_ns can_ts raw_color ctype v a action_conflict send_hz gap_runs interval_ms missing_total model_ns event state target set_kph speed_kph stock_kph car effective_limit plan_kph sync_state offset "
             "reason conflict wheel source speed kph v_ego vEgo aEgo accel manual long_active lat_active lead gap "
             "op_enabled mode pedal_pct op_accel signal stopped gps_state satellites road_class steer hands blind_l blind_r cruise stock sign model_a front_raw rear_raw front_valid rear_valid front_age_ms rear_age_ms seq lost light red green loss "
             "distance stop held brake gas model_stop active".split())
MODES = {"quick": [], "drive": ["qlog", *SOURCES], "full": ["rlog", "qlog", *SOURCES]}


def encode(obj):
  return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()


def digest(path, guard):
  h = hashlib.sha256()
  with path.open("rb") as f:
    while chunk := f.read(256 * 1024):
      guard()
      h.update(chunk)
  return h.hexdigest()


def safe_file(p):
  return not p.is_symlink() and p.is_file()


def segments(root, current, route=None):
  if route is not None and (not isinstance(route, str) or not ROUTE.fullmatch(route) or current == route):
    raise ValueError("行程不存在或正在记录")
  rows = {}
  blocked = {current}
  for p in root.glob((route or "*") + "--*"):
    key, _, part = p.name.rpartition("--")
    if str(part).startswith("0") and len(part) > 1:
      continue
    if not ROUTE.fullmatch(key) or not re.fullmatch("[0-9]{1,6}", part) or p.is_symlink() or not p.is_dir():
      continue
    if (p / "rlog.lock").exists() or (p / "qlog.lock").exists():
      blocked.add(key)
      continue
    sizes = {name: (p / name).stat().st_size for name in ("qlog.zst", "rlog.zst") if safe_file(p / name)}
    if sizes:
      rows.setdefault(key, []).append(dict(index=int(part), size=sum(sizes.values()), q="qlog.zst" in sizes,
                                          r="rlog.zst" in sizes, mtime=int(p.stat().st_mtime)))
  return {k: sorted(v, key=lambda x: x["index"]) for k, v in rows.items() if k not in blocked}


def events(path, guard):
  import zstandard
  from openpilot.cereal import log
  with path.open("rb") as f, zstandard.ZstdDecompressor(max_window_size=32 * 1024**2).stream_reader(f) as reader:
    while first := reader.read(4):
      guard()
      n = struct.unpack("<I", first)[0] + 1
      if n > 512:
        raise ValueError("invalid event")
      sizes = reader.read(4*n)
      length = sum(struct.unpack(f"<{n}I", sizes))*8 + (4 if n%2 == 0 else 0)
      if not 0 < length <= 8*1024**2:
        raise ValueError("oversize")
      raw = first + sizes + reader.read(length)
      if len(raw) != length + 4*n + 4:
        raise ValueError("truncated")
      with log.Event.from_bytes(raw) as e:
        yield e, raw


def classify(text):
  t = text.lower()
  for label, words in (("USB 通信异常", ("usb error", "libusb", "error -71")), ("GPU 回退", ("big model failed",)),
                       ("GPU 加载失败", ("chestnut load failed",)), ("规划输入等待", ("planner waiting",)),
                       ("GPS 恢复", ("u-blox wedged", "missing u-blox")), ("程序异常", ("traceback",))):
    if any(w in t for w in words):
      return label
  return None


def inspect_segment(path, guard):
  counts, timeline, series = Counter(), [], []
  first = last = previous = None
  distance = peak = 0.
  active = None
  op_seconds = manual_seconds = 0.
  last_control = None
  limited = False
  closed = False
  def note(label):
    counts[label] += 1
    if len(timeline) < 100 and (not timeline or timeline[-1]["kind"] != label or sec - timeline[-1]["second"] >= 10):
      timeline.append({"second": sec, "kind": label})
  if safe_file(path):
    try:
      for e, _ in events(path, guard):
        t = e.logMonoTime * 1e-9
        if first is None:
          first = t
        last, sec = t, max(0, int(t - first))
        k = e.which()
        if k == "sentinel":
          closed |= str(e.sentinel.type) in ("endOfSegment", "endOfRoute")
        elif k == "carControl" and e.valid:
          if last_control is not None and 0 < t-last_control <= 1.5:
            if active:
              op_seconds += t-last_control
            else:
              manual_seconds += t-last_control
          active, last_control = e.carControl.longActive or e.carControl.latActive, t
        elif k == "carStateSP" and e.valid:
          cs = e.carStateSP
          limited = cs.roadSpeedCapKph > 0
        elif k == "carState" and e.valid:
          v = e.carState.vEgo
          if not 0 <= v < 100:
            continue
          if previous and 0 < t - previous[0] <= 1:
            distance += (v + previous[1]) * .5 * (t - previous[0])
          previous = t, v
          peak = max(peak, v)
          if len(series) < 90 and (not series or series[-1]["second"] != sec):
            series.append(dict(second=sec, speed=round(v*3.6, 1), active=active, limited=limited))
          if e.carState.brakePressed and active:
            note("制动踏板介入")
          if e.carState.aEgo < -3:
            note("较强减速")
        elif k in ("gpsLocationExternal", "gpsLocation") and e.valid and not getattr(e, k).hasFix:
          note("GPS 无定位")
        elif k == "managerState":
          if any(p.name == "plannerd" and p.shouldBeRunning and not p.running for p in e.managerState.processes):
            note("规划进程未运行")
        elif k == "logMessage":
          label = classify(str(e.logMessage))
          if label:
            note(label)
    except (PermissionError, InterruptedError):
      raise
    except Exception:
      closed = False
  return dict(opSeconds=round(op_seconds,1) if last_control else None, manualSeconds=round(manual_seconds,1) if last_control else None, begin=int((first or 0)*1e9), finish=int((last or 0)*1e9), complete=closed, seconds=round(last-first, 1) if first is not None else None, events=timeline,
              series=series, counts=dict(counts), meters=round(distance) if previous else None, peak=round(peak*3.6, 1) if previous else None)


def clean(row):
  result = {}
  if isinstance(row, dict):
    for k, v in row.items():
      if k == "radar":
        result.update(clean(v))
      elif k in FIELDS:
        if isinstance(v, (bool, int, float)) and math.isfinite(v):
          result[k] = v
        elif isinstance(v, str) and re.fullmatch(r"[A-Za-z_0-9-]{1,40}", v):
          result[k] = v
        elif isinstance(v, list) and len(v) == 6 and all(type(i) in (bool, int) for i in v):
          result[k] = v
  return result


class Reports:
  def __init__(self, cache=Path("/data/tmp/companion_reports")):
    self.cache = cache
    self.lock = threading.Lock()
    self.job = {}
    self.expiry = self.index_time = 0.
    self.rows = {}
    self._startup = True

  def expire(self):
    with self.lock:
      if self.job.get("state") == "working":
        return
      if self._startup:
        for path in self.cache.glob("*.zip"):
          if re.fullmatch(r"[a-f0-9]{32}\.zip", path.name) and path.stem != self.job.get("id"):
            path.unlink(missing_ok=True)
        self._startup = False
      if self.job and (self.job.get("cancel") or time.monotonic() >= self.expiry):
        (self.cache / (self.job["id"] + ".zip")).unlink(missing_ok=True)
        self.job.clear()

  def listing(self, root, current, offset):
    if not 0 <= offset <= 100000:
      raise ValueError("页码无效")
    with self.lock:
      if time.monotonic() >= self.index_time:
        self.rows = segments(root, current)
        self.index_time = time.monotonic() + 10
      keys = sorted((k for k in self.rows if k != current), reverse=True)
      rows = []
      for key in keys[offset:offset+25]:
        items = self.rows[key]
        rows.append(dict(route=key, start=items[0]["index"], end=items[-1]["index"], count=len(items),
                         mtime=items[0]["mtime"], size=sum(s["size"] for s in items),
                         gaps=len(items) != items[-1]["index"]+1 or any(not (s["q"] and s["r"]) for s in items)))
      return dict(rows=rows, more=offset+len(rows)<len(keys))

  def start(self, root, current, body, allowed, snapshot):
    route, mode = body.get("route"), body.get("mode")
    if not isinstance(route, str) or not isinstance(mode, str):
      raise ValueError("选择行程与导出类型")
    items = segments(root, current, route).get(route)
    start, end = body.get("start"), body.get("end")
    if not items or type(start) != int or type(end) != int or not 0 <= start <= end <= 999999:
      raise ValueError("选择有效行程分段")
    if mode == "custom":
      sources = body.get("sources")
      if not isinstance(sources, list) or not sources or any(s not in MODES["full"] for s in sources):
        raise ValueError("导出类型无效")
      sources = sorted(set(sources))
    else:
      sources = MODES[mode] if mode in MODES else None
    items = [s for s in items if start <= s["index"] <= end]
    if sources is None or not items or end-start >= 240:
      raise ValueError("每次最多导出 240 段")
    with self.lock:
      if self.job.get("state") == "working":
        raise ValueError("已有导出任务")
      self.cache.mkdir(mode=0o700, parents=True, exist_ok=True)
      key = secrets.token_hex(16)
      self.job = dict(id=key, state="working", done=0, total=len(items), route=route)
      self.expiry = time.monotonic()+1800
      threading.Thread(target=self._build, args=(key, root, route, items, sources, allowed, snapshot, start, end), daemon=True).start()
      return self.job.copy()

  def status(self, key, cancel=False):
    with self.lock:
      if not key or key != self.job.get("id") or time.monotonic() >= self.expiry:
        raise ValueError("任务已过期")
      if cancel:
        self.job["cancel"] = True
      return self.job.copy()

  def _build(self, key, root, route, items, sources, allowed, snapshot, start, end):
    path = self.cache / (key + ".zip")
    next_check = 0.
    def guard():
      nonlocal next_check
      now = time.monotonic()
      if now >= next_check:
        next_check = now + .15
        if self.job.get("cancel") or not allowed() or now > self.expiry:
          raise InterruptedError
        if shutil.disk_usage(self.cache).free < 1024**3 or (path.exists() and path.stat().st_size > 2*1024**3):
          raise OSError("space")
    results = {}
    missing = [str(i) for i in sorted(set(range(start, end+1)) - {x["index"] for x in items})]
    try:
      guard()
      for old in self.cache.glob("*.zip"):
        if re.fullmatch("[a-f0-9]{32}.zip", old.name):
          old.unlink(missing_ok=True)
      with zipfile.ZipFile(path, "x", allowZip64=True) as z:
        for idx, item in enumerate(items):
          guard()
          i = item["index"]
          seg = root / f"{route}--{i}"
          if seg.is_symlink() or any(seg.glob("*.lock")):
            raise InterruptedError
          report = inspect_segment(seg / "qlog.zst", guard)
          results[i] = report
          if not report["complete"]:
            missing.append(f"{i}/qlog incomplete")
          for name in ("qlog", "rlog"):
            if name not in sources:
              continue
            src = seg / (name+".zst")
            if not safe_file(src):
              missing.append(f"{i}/{name}")
              continue
            import zstandard
            closed = False
            with z.open(f"segments/{i:03}/{name}.zst", "w", force_zip64=True) as f, zstandard.ZstdCompressor(level=1).stream_writer(f, closefd=False) as writer:
              for e, raw in events(src, guard):
                k = e.which()
                if k == "sentinel":
                  closed |= str(e.sentinel.type) in ("endOfSegment", "endOfRoute")
                if k in SAFE:
                  writer.write(raw)
            if not closed:
              missing.append(f"{i}/{name} incomplete")
          self.job["done"] = idx+1
        spans = sorted((r["begin"], r["finish"]) for r in results.values() if r["begin"])
        starts = [a for a, _ in spans]
        for name, (folder, prefix) in SOURCES.items():
          if name not in sources:
            continue
          files = sorted(p for p in (DATA / folder).glob(f"{prefix}-{route}-*.jsonl") if safe_file(p))
          if not files:
            missing.append(name)
            continue
          written = 0
          with z.open(f"driving/{name}.jsonl", "w", force_zip64=True) as out:
            for p in files:
              with p.open("rb") as stream:
                for line in iter(lambda: stream.readline(1048577), b""):
                  guard()
                  if len(line) > 1048576:
                    raise ValueError("invalid row")
                  try:
                    obj = clean(json.loads(line))
                  except (ValueError, OverflowError):
                    if name+" incomplete" not in missing:
                      missing.append(name+" incomplete")
                    continue
                  stamp = obj.get("ns") or obj.get("at_ns") or obj.get("rx_ns") or obj.get("model_ns") or (obj.get("can_ts") or 0)*1e9
                  n = bisect_right(starts, stamp)-1
                  if n >= 0 and stamp <= spans[n][1]:
                    out.write(encode(obj)+b"\n")
                    written += 1
          if not written:
            missing.append(name+" no samples")
        z.writestr("manifest.json", encode(dict(route=route, segments=list(results), filtered=True, sources=sources, missing=missing)))
        z.writestr("summary.json", encode(results))
        z.writestr("errors.json", encode({str(i): row["events"] for i,row in results.items() if row["events"]}))
        z.writestr("overview.json", encode(dict(segments=len(items),
            **{name: round(sum(v),1) if (v := [row[name] for row in results.values() if row[name] is not None]) else None
               for name in ("seconds","meters","opSeconds","manualSeconds")})))
        z.writestr("device-at-export.json", encode(snapshot))
      checksum = digest(path, guard)
      if not allowed() or self.job.get("cancel"):
        raise InterruptedError
      with self.lock:
        self.job.update(state="ready", size=path.stat().st_size, sha256=checksum, missing=missing)
    except Exception as e:
      path.unlink(missing_ok=True)
      with self.lock:
        self.job.update(state="failed", error="已取消或停车状态改变" if isinstance(e, InterruptedError) else "日志损坏、空间不足或导出失败")
