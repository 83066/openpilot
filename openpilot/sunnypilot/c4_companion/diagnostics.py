"""Bounded, local GPU telemetry. Log counters describe observations since process start."""
import json
import re
import threading
import time
from collections import Counter, deque
from pathlib import Path


class Diagnostics:
  def __init__(self, root=Path("/data/c4_companion/incidents")):
    self.root = root
    self.lock = threading.Lock()
    self.counts = Counter()
    self.history = deque(maxlen=360)
    self.recent = deque(maxlen=64)
    self.events = deque(maxlen=64)
    self.pending = None
    self.present = self.online = self.last_drop = None
    self.usb = {}

  def _event(self, kind):
    now = time.time()
    self.counts[kind] += 1
    self.events.append({"ts": now, "kind": kind})
    if self.pending is None:
      self.pending = now

  def observe(self, text):
    text = text.lower()
    if not any(k in text for k in ("chestnut", "big model failed", "libusb", "asm2464", "usb error")):
      return
    with self.lock:
      if "chestnut load failed" in text:
        self._event("load_failed")
      if "big model failed, fall back" in text:
        self._event("fallback")
      if re.search(r"(?<!\d)-71\b", text):
        self._event("usb_error")
      if re.search(r"(?<!\d)-7\b|timed? ?out", text):
        self._event("timeout")

  def link(self, usb):
    with self.lock:
      if self.present and usb.get("present") is False:
        self.last_drop = time.time()
        self._event("disconnect")
      self.usb, self.present = usb, usb.get("present")

  def sample(self, status, usb):
    g, now = status["gpu"], status["ts"]
    report = None
    with self.lock:
      if self.present and self.online and not g["online"] and status["chestnut_active_raw"]:
        self._event("telemetry_lost")
      self.online = g["online"]
      if not self.history or now - self.history[-1]["ts"] >= 5:
        self.history.append({"ts": now, "temp": g["temp_c"], "power": g["power_w"], "ms": g["model_exec_ms"]})
      self.recent.append({"ts": now, "gpu": g, "usb": usb, "model": status["active_big_model"],
                          "active": status["chestnut_active_raw"]})
      if self.pending is not None and now >= self.pending + 30:
        start = self.pending - 30
        report = {"samples": [r for r in self.recent if r["ts"] >= start],
                  "events": [r for r in self.events if r["ts"] >= start]}
        self.pending = None
    if report:
      try:
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        (self.root / f"gpu-{int(now)}.json").write_text(json.dumps(report))
        for old in sorted(self.root.glob("gpu-*.json"))[:-20]:
          old.unlink(missing_ok=True)
      except OSError:
        pass

  def details(self):
    with self.lock:
      return {"usb": self.usb, "counts": dict(self.counts), "last_drop": self.last_drop,
              "events": list(self.events)[-8:], "history": list(self.history)}
