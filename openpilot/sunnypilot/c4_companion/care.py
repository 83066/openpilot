"""Local, bounded fault history and explicit parked-only video cleanup."""
from collections import deque
import errno
import json
import os
from pathlib import Path
import re
import secrets
import stat
import threading
import time

from openpilot.sunnypilot.c4_companion.reports import classify

VIDEO = ("fcamera.hevc", "ecamera.hevc", "dcamera.hevc", "qcamera.ts")
SEGMENT = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}--[0-9]{1,6}")
CACHE = re.compile(r"[a-zA-Z0-9_.-]{1,160}\.mp4")


def protected(directory):
  if directory.is_symlink() or any(directory.glob("*.lock")):
    return True
  if hasattr(os, "getxattr"):
    try:
      return os.getxattr(directory, "user.preserve") == b"1"
    except OSError as exc:
      return exc.errno != errno.ENODATA
  return False


class Storage:
  def __init__(self):
    self.lock = threading.Lock()
    self.plan = {}
    self.until = 0.
    self.token = ""

  def run(self, root, cache, current, guard, body=None):
    if not self.lock.acquire(False):
      raise ValueError("存储管理正在处理，请稍后重试")
    try:
      guard()
      if body is None:
        if time.monotonic() < self.until - 50:
          return self.summary()
        active = current()
        groups = {}
        blocked = set()
        for index, entry in enumerate(root.iterdir()):
          if index % 32 == 0:
            guard()
            time.sleep(.003)
          if not SEGMENT.fullmatch(entry.name) or entry.is_symlink() or not entry.is_dir():
            continue
          route = entry.name.rsplit("--", 1)[0]
          if route in active or protected(entry):
            blocked.add(route)
          groups.setdefault(route, []).append(entry)

        plan = {"video": [], "cache": []}
        def add(path, group):
          try:
            s = path.lstat()
          except FileNotFoundError:
            return
          if stat.S_ISREG(s.st_mode) and s.st_nlink == 1 and time.time() - s.st_mtime > 120:
            plan[group].append((path, s.st_ino, s.st_mtime_ns, s.st_size))
        for route, dirs in groups.items():
          if route not in blocked:
            for directory in dirs:
              if len(plan["video"]) % 64 == 0:
                guard()
              for name in VIDEO:
                add(directory / name, "video")
        if not cache.is_symlink():
          for path in cache.glob("*.mp4"):
            if CACHE.fullmatch(path.name):
              add(path, "cache")
        guard()
        self.token = secrets.token_hex(16)
        self.until = time.monotonic() + 60
        self.plan = plan
        return self.summary()
      group = body.get("group")
      if (group not in ("video", "cache") or not self.token or body.get("token") != self.token or
          time.monotonic() >= self.until):
        raise ValueError("清理预览已失效，请刷新后重试")
      items = self.plan[group]
      self.token, self.until, self.plan = "", 0., {}
      removed = freed = 0
      blocked = set()
      if group == "video":
        for d in root.iterdir():
          if SEGMENT.fullmatch(d.name) and protected(d):
            blocked.add(d.name.rsplit("--", 1)[0])
      for index, (path, inode, modified, size) in enumerate(items):
        if index % 8 == 0:
          time.sleep(.01)
        guard()
        directory = path.parent
        route = directory.name.rsplit("--", 1)[0]
        if directory.is_symlink() or (group == "video" and (route in blocked or route in current() or protected(directory))):
          continue
        try:
          fd = os.open(directory, os.O_DIRECTORY | os.O_NOFOLLOW | os.O_RDONLY)
          try:
            s = os.stat(path.name, dir_fd=fd, follow_symlinks=False)
            if stat.S_ISREG(s.st_mode) and s.st_nlink == 1 and (s.st_ino, s.st_mtime_ns, s.st_size) == (inode, modified, size):
              guard()
              os.unlink(path.name, dir_fd=fd)
              removed += 1
              freed += size
          finally:
            os.close(fd)
        except FileNotFoundError:
          continue
      return dict(removed=removed, freed=freed, skipped=len(items)-removed)
    finally:
      self.lock.release()

  def summary(self):
    return dict(token=self.token, **{k: dict(count=len(v), size=sum(item[3] for item in v)) for k,v in self.plan.items()})


class LogCleanup:
  """One short-lived preview, consumed once. Caller serializes with export and video writes."""
  def __init__(self):
    self.plan = None

  @staticmethod
  def scan(root, selected, current, guard):
    groups, blocked = {}, set()
    for index, directory in enumerate(root.iterdir()):
      if index % 32 == 0:
        guard()
        time.sleep(.002)
      if not SEGMENT.fullmatch(directory.name):
        continue
      route = directory.name.rsplit("--", 1)[0]
      if selected is not None and route not in selected:
        continue
      if directory.is_symlink() or not directory.is_dir():
        blocked.add(route)
        continue
      if route in current or protected(directory):
        blocked.add(route)
      for name in ("rlog.zst", "qlog.zst"):
        path = directory / name
        try:
          s = path.lstat()
        except FileNotFoundError:
          continue
        if not stat.S_ISREG(s.st_mode) or s.st_nlink != 1 or time.time()-s.st_mtime < 120:
          blocked.add(route)
        groups.setdefault(route, {})[path] = (s.st_dev, s.st_ino, s.st_mtime_ns, s.st_size)
    guard()
    return {r: files for r, files in groups.items() if r not in blocked}, blocked & groups.keys()

  def preview(self, root, body, current, guard):
    routes = body.get("routes")
    if body == {"scope": "all"}:
      selected = None
    elif (set(body) == {"scope", "routes"} and body["scope"] == "selected" and isinstance(routes, list) and routes
          and all(isinstance(r, str) and re.fullmatch(r"[0-9a-f]{8}--[0-9a-f]{10}", r) for r in routes)):
      selected = set(routes)
    else:
      raise ValueError("请选择行程或明确选择全部")
    groups, blocked = self.scan(root, selected, current(), guard)
    token = secrets.token_hex(16)
    self.plan = (token, time.monotonic()+60, groups)
    return dict(token=token, routes=len(groups), skipped=len(blocked) if selected is None else len(selected)-len(groups),
                files=sum(map(len, groups.values())), size=sum(s[3] for files in groups.values() for s in files.values()))

  def execute(self, root, body, current, guard):
    if (not self.plan or set(body) != {"token", "confirm"} or body["confirm"] is not True or
        body["token"] != self.plan[0] or time.monotonic() >= self.plan[1]):
      raise ValueError("预览已失效，请重新确认")
    _, _, groups = self.plan
    self.plan = None
    valid, _ = self.scan(root, groups, current(), guard)
    removed = freed = done = 0
    for route, files in groups.items():
      if valid.get(route) != files:
        continue
      for path, identity in files.items():
        if removed % 16 == 0:
          time.sleep(.005)
        guard()
        if route in current() or protected(path.parent):
          break
        try:
          fd = os.open(path.parent, os.O_DIRECTORY | os.O_NOFOLLOW | os.O_RDONLY)
          try:
            s = os.stat(path.name, dir_fd=fd, follow_symlinks=False)
            if not stat.S_ISREG(s.st_mode) or s.st_nlink != 1 or identity != (s.st_dev, s.st_ino, s.st_mtime_ns, s.st_size):
              break
            guard()
            os.unlink(path.name, dir_fd=fd)
            removed += 1
            freed += s.st_size
          finally:
            os.close(fd)
        except FileNotFoundError:
          break
      else:
        done += 1
    return dict(routes=done, removed=removed, freed=freed, skipped=len(groups)-done)


def category(kind, detail):
  if "WebSocketConnectionClosedException" in detail:
    return "WebSocket 连接关闭"
  if "NameResolutionError" in detail:
    return "网络域名解析失败"
  if "WebSocketAddressException" in detail:
    return "WebSocket 地址解析失败"
  return kind


def identify(text):
  # Retain structured identifiers only. Raw log messages can contain location, tokens and user data.
  msg = text[:8192]
  if "STATUS_PACKET" in msg:
    return
  kind = classify(msg)
  if "libusb" in msg.lower() and not re.search(r"error|failed|timeout|-[0-9]", msg, re.I):
    kind = None
  if "libusb" in msg.lower() and re.search(r"(?<!\d)-7\b|timeout", msg, re.I):
    kind = "USB 传输超时"
  if not kind and not any(w in msg.lower() for w in ("error", "exception", "failed", "critical", "timeout")) and not re.search(r'"level(?:num|no)"\s*:\s*[45]\d', msg):
    return
  try:
    obj = json.loads(msg)
  except ValueError:
    obj = {}
  if not isinstance(obj, dict):
    obj = {}
  level = obj.get("levelnum", obj.get("levelno", 0))
  detail = str(obj.get("msg", msg)) + "\n" + str(obj.get("exc_info", ""))
  if not kind and not (isinstance(level, int) and level >= 40 or str(obj.get("level", "")).upper() in ("ERROR","CRITICAL")
                       or re.search(r"\b(?:ERROR|CRITICAL|[A-Z][A-Za-z]*Error|[A-Z][A-Za-z]*Exception)\b", detail)):
    return
  source = str(obj.get("filename", "")).split("/")[-1]
  if not re.fullmatch(r"[\w.-]{1,58}", source):
    source = ""
  frames = re.findall(r'File "(?:[^"\n]*/)?([\w.-]{1,58})", line (\d{1,6})', detail)
  codes = re.findall(r'\b[A-Za-z_]{1,45}(?:Error|Exception)\b|(?<!\d)-(?:71|7|110|19)\b', detail)
  line = str(obj.get("lineno", ""))
  where = ":".join(frames[-1]) if frames else source + (":"+line if source and line.isdigit() else "")
  description = " · ".join(filter(None, (where, codes[-1] if codes else "")))
  if "Failed to fetch prime" in detail:
    description = "Prime · " + description
  elif "Failed to fetch pairing provider" in detail:
    description = "配对服务 · " + description
  if "Read timed out" in detail:
    kind = "云端读取超时"
  daemon = obj.get("ctx", {})
  if isinstance(daemon, dict) and daemon.get("daemon") in ("sunnylinkd", "athenad", "models_manager"):
    description = daemon["daemon"] + " · " + description
  return category(kind or "程序报错", description), description


class Faults:
  def __init__(self, path=Path("/data/c4_companion/faults.json")):
    self.path = path
    try:
      self.boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()[:12]
    except OSError:
      self.boot = secrets.token_hex(6)
    self.lock = threading.Lock()
    self.rows = deque(maxlen=80)
    self.dirty = False
    self.next_save = 0.
    try:
      if path.stat().st_size <= 65536:
        rows = json.loads(path.read_bytes())
        if isinstance(rows, list) and all(isinstance(r, dict) and {"kind","detail","ts","count","last","route"} <= r.keys() for r in rows):
          for row in rows[:80]:
            if not isinstance(row["detail"], str) or row["detail"].endswith(" · noError"):
              self.dirty = True
              continue
            label = category(row["kind"], row["detail"])
            self.dirty |= label != row["kind"]
            self.rows.append(dict(row, kind=label))
    except (OSError, ValueError):
      pass

  def add(self, kind, detail="", route=""):
    now, mono = time.time(), time.monotonic()
    with self.lock:
      for row in self.rows:
        if (row["kind"], row["detail"], row["route"]) == (kind, detail, route) and row.get("boot") == self.boot and 0 <= mono-row["mono"] < 120:
          row["count"] += 1
          row["last"] = now
          row["mono"] = mono
          self.rows.remove(row)
          self.rows.appendleft(row)
          self.dirty = True
          return
      self.rows.appendleft(dict(kind=kind[:64], detail=detail[:128], route=route[:48], boot=self.boot, mono=mono, ts=now, last=now, count=1))
      self.dirty = True

  def snapshot(self):
    with self.lock:
      return [r.copy() for r in self.rows]

  def flush(self):
    with self.lock:
      if not self.dirty or time.monotonic() < self.next_save:
        return
      self.next_save = time.monotonic()+15
      data = json.dumps(list(self.rows), ensure_ascii=False, separators=(",", ":")).encode()
      while len(data) > 65536 and self.rows:
        self.rows.pop()
        data = json.dumps(list(self.rows), ensure_ascii=False, separators=(",", ":")).encode()
      self.dirty = False
    try:
      self.path.parent.mkdir(exist_ok=True, parents=True)
      tmp = self.path.with_suffix(".tmp")
      tmp.write_bytes(data)
      tmp.replace(self.path)
    except OSError:
      with self.lock:
        self.dirty = True
