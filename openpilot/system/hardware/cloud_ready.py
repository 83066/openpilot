"""Shared cloud readiness for AGNOS. No network work in readers or in the AP loop."""
import json
import os
from pathlib import Path
import subprocess
import time

STATE = Path("/dev/shm/opc4-cloud.json")
SWITCH = Path("/dev/shm/opc4-sta-switch")
AGNOS = Path("/AGNOS").exists()
HOSTS = {"comma": "api.commadotai.com", "athena": "athena.comma.ai", "sunny": "athena.sunnylink.ai",
         "models": "raw.githubusercontent.com", "mirror": "cdn.jsdelivr.net"}


def route():
  try:
    for line in Path("/proc/net/route").read_text().splitlines()[1:]:
      fields = line.split()
      if len(fields) >= 8 and fields[0] not in ("lo", "wlan1") and fields[1] == fields[7] == "00000000" and int(fields[3], 16) & 1:
        return fields[0]
  except (ValueError, OSError):
    pass
  return ""


def switching():
  try:
    return 0 <= time.monotonic() - float(SWITCH.read_text()) < 8
  except (ValueError, OSError):
    return False


def read():
  try:
    data = json.loads(STATE.read_bytes())
    if isinstance(data, dict) and 0 <= time.monotonic() - data["stamp"] < 45:
      return data
  except (OSError, ValueError, TypeError, KeyError):
    pass
  return {}


def ready(service):
  if not AGNOS:
    return True
  state = read()
  if not state:
    # A missing monitor must not permanently disable cloud services.
    return time.monotonic() > 60 and bool(route()) and not switching()
  dns = state.get("dns", {})
  available = (dns.get("models") or dns.get("mirror")) if service == "catalog" else dns.get(service)
  return bool(available) and not switching() and route() == state.get("interface")


def probe(host):
  try:
    return subprocess.run(["getent", "ahostsv4", host], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2).returncode == 0
  except (OSError, subprocess.TimeoutExpired):
    return False


class Monitor:
  def __init__(self):
    self.interface = None
    self.since = self.next_probe = self.failures = 0
    self.dns = {}
    self.events = []
    self.previous = None

  def step(self):
    now = time.monotonic()
    iface = route()
    moving = switching()
    if moving or iface != self.interface:
      self.interface, self.since, self.next_probe, self.failures = iface, now, now+2, 0
      self.dns = {}
    if iface and now >= self.next_probe and not moving:
      checks = {key: probe(host) for key, host in HOSTS.items()}
      if switching() or route() != iface:
        self.interface = None
        self.dns = {}
        return
      self.dns = checks
      self.failures = 0 if all(checks.values()) else min(5, self.failures+1)
      self.next_probe = now + (30 if not self.failures else 2**self.failures)
    stage = ("切换频段" if moving else "等待默认路由" if not iface else "等待网络稳定" if not self.dns else
             "域名解析正常" if all(self.dns.values()) else "部分域名解析失败" if any(self.dns.values()) else "等待 DNS")
    signature = (stage, iface, tuple(self.dns.items()))
    if signature != self.previous:
      self.events.append(dict(seconds=round(now, 1), label=stage, interface=iface))
      self.events = self.events[:5] + self.events[5:][-19:]
      self.previous = signature
    payload = dict(stamp=now, interface=iface, stage=stage, dns=self.dns, events=self.events)
    tmp = STATE.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload))
    tmp.replace(STATE)

  def run(self):
    while True:
      try:
        self.step()
      except OSError:
        pass
      time.sleep(3 if self.dns else 1)


def diagnostics(params):
  data = read()
  now = time.monotonic()
  data["uptime"] = round(now, 1)
  data["heartbeats"] = {}
  for service, key in (("athena","LastAthenaPingTime"), ("sunny","LastSunnylinkPingTime")):
    try:
      value = int(params.get(key) or 0)
      age = now - value / 1e9
      if value > 0 and age >= 0:
        data["heartbeats"][service] = round(age, 1)
    except (TypeError, ValueError):
      pass
  return data
