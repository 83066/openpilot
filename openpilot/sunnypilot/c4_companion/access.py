"""Local companion policy. Unknown vehicle state is never treated as parked."""
import hashlib
import json
import os
import secrets
import tempfile
import threading
import time
from pathlib import Path


PIN_FILE = Path("/dev/shm/c4_pair")
PIN_SECONDS = 90


class PairingDisplay:
  """Poll from the device update loop, which runs even when rendering is asleep."""
  def __init__(self, pin_file=PIN_FILE):
    self.path = pin_file
    self.next_check = 0.
    self.request = None

  def poll(self, now, offroad):
    if not offroad:
      self.request = None
      return
    if now < self.next_check:
      return
    self.next_check = now + .25
    self.request = None
    try:
      with self.path.open() as f:
        code, until = f.read(80).split()
        revision = os.fstat(f.fileno()).st_mtime_ns
      if len(code) == 6 and code.isascii() and code.isdigit() and 0 < float(until) - now <= PIN_SECONDS:
        self.request = (code, revision)
    except (OSError, ValueError):
      pass


class Access:
  def __init__(self, root=Path("/data/c4_companion"), pin_file=PIN_FILE):
    self.root, self.pin_file = root, pin_file
    self.lock = threading.RLock()
    self.until = self.retry = self.last_display = 0.
    self.pin = None
    self.devices = []
    self.sync = False
    try:
      data = json.loads((root / "devices.json").read_text())
      self.devices = [key for key in data["devices"] if isinstance(key, str)]
      self.sync = data.get("drive_sync") is True
    except (OSError, ValueError, KeyError, TypeError):
      pass

  def save(self, devices, sync):
    self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
    tmp = self.root / "devices.tmp"
    with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_TRUNC | os.O_CREAT, 0o600), "w") as f:
      json.dump({"devices": devices, "drive_sync": sync}, f)
    tmp.replace(self.root / "devices.json")
    self.devices, self.sync = devices, sync

  def valid(self, token):
    return bool(token) and hashlib.sha256(token.encode()).hexdigest() in self.devices

  def cancel(self):
    with self.lock:
      self.pin = None
      self.pin_file.unlink(missing_ok=True)

  def issue(self):
    with self.lock:
      now = time.monotonic()
      if now < self.retry:
        raise PermissionError("pairing cooldown")
      # A repeated request reopens the prompt without refreshing guesses or expiry.
      fresh = not self.pin or now >= self.until
      if not fresh and now - self.last_display < 3 and self.pin_file.exists():
        return
      pin = f"{secrets.randbelow(1000000):06}" if fresh else self.pin
      until = now + PIN_SECONDS if fresh else self.until
      with tempfile.NamedTemporaryFile(mode="w", dir=self.pin_file.parent, delete=False) as f:
        tmp = Path(f.name)
        try:
          f.write(f"{pin} {until}")
          f.flush()
          tmp.replace(self.pin_file)
        finally:
          tmp.unlink(missing_ok=True)
      self.last_display = now
      if fresh:
        self.pin, self.until, self.attempts = pin, until, 5

  def pair(self, code):
    with self.lock:
      if not self.pin or time.monotonic() >= self.until:
        raise PermissionError("expired")
      if not isinstance(code, str) or not code.isascii() or not secrets.compare_digest(code, self.pin):
        self.attempts -= 1
        if not self.attempts:
          self.retry = time.monotonic() + 60
          self.cancel()
        raise PermissionError("invalid code")
      self.cancel()
      token = secrets.token_urlsafe(32)
      self.save(self.devices[-7:] + [hashlib.sha256(token.encode()).hexdigest()], self.sync)
      return token


def parked(params, state, now):
  ts, started = state
  return started is False and 0 <= now - ts < 2. and params.get_bool("IsOffroad")


def byte_range(header, size):
  if not header:
    return 0, size - 1
  import re
  match = re.fullmatch(r"bytes=([0-9]*)-([0-9]*)", header.strip())
  if not match or not any(match.groups()) or size <= 0:
    raise ValueError("invalid range")
  a, b = match.groups()
  start = int(a) if a else max(0, size - int(b))
  end = min(size - 1, int(b)) if a and b else size - 1
  if start > end:
    raise ValueError("unsatisfiable range")
  return start, end
