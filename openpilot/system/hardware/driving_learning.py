"""Local manual-driving statistics. No control outputs, uploads or live inference."""

from collections import defaultdict, deque
import json
import math
from pathlib import Path
from statistics import median

from openpilot.system.hardware import road_speed_control as road

ROOT = Path("/data/driving_learning")
ROADS = {"city": "城区普通路", "express": "快速路", "highway": "高速路"}
GOALS = {"response": 300, "following": 90, "lift": 30}
SECOND = 1_000_000_000


def enabled():
  try:
    value = json.loads((ROOT / "config.json").read_text())
  except FileNotFoundError:
    return True
  except (OSError, ValueError):
    return False
  return isinstance(value, dict) and value.get("enabled") is True


def set_enabled(value):
  ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
  road.write(ROOT / "config.json", {"enabled": bool(value)})


def classify(r):
  # Estimates only. Never infer highway status from ego speed or use P4.
  now = r["read_ns"]
  if r["road_source"] != "vehicle" or r["road_class"] not in range(1, 7) or r.get("conflict"):
    return None
  if not r.get("access_ns") or not 0 <= now - r["access_ns"] <= SECOND:
    return None
  if not r.get("sign_ns") or not 0 <= now - r["sign_ns"] <= 2 * SECOND:
    return None
  limit = r["sign"]
  if not limit or not 20 <= limit <= 130:
    return None
  if r["access"] == 0 and limit <= 70 and r["road_class"] >= 3:
    return "city"
  if r["access"] == 1:
    if limit >= 100 and r["road_class"] <= 2:
      return "highway"
    if limit <= 90 and r["road_class"] in (2, 3):
      return "express"
  return None


def bucket(v, demand, closing):
  band = "slow" if v < 30 / 3.6 else "medium" if v < 80 / 3.6 else "fast"
  action = "decel" if demand < -0.1 else "neutral" if demand < 0.25 else "accel"
  return f"{band}/{action}/{'closing' if closing else 'other'}"


def manual(r):
  return (
    r["mode"] == "manual"
    and r.get("lat_active") is False
    and r.get("op_enabled") is False
    and r["leads"] is not None and len(r["leads"]) == 2
    and r["model_stop"] is not None
    and all(r[k] is not None and math.isfinite(r[k]) for k in ("kph", "accel", "model_a"))
    and all(not l or (all(l[k] is not None and math.isfinite(l[k]) for k in ("m", "v_ms", "rel_ms")) and l["m"] > 0) for l in r["leads"])
  )


def steady(w):
  leads = [r["leads"][0] for r in w]
  if not all(leads) or len({l["id"] for l in leads}) != 1:
    return None
  gaps = []
  for i, (r, l) in enumerate(zip(w, leads, strict=True)):
    v = r["kph"] / 3.6
    if v < 5 or abs(r["accel"]) >= 0.5 or abs(l["rel_ms"]) > 1 or not 0.3 <= l["m"] / v <= 4:
      return None
    if l["id"] < 0 and ((l["prob"] or 0) < 0.8 or l["y"] is None):
      return None
    if i:
      last = leads[i - 1]
      dt = (r["ns"] - w[i - 1]["ns"]) / SECOND
      if (
        r["stamps"]["radarState"] <= w[i - 1]["stamps"]["radarState"]
        or abs(l["m"] - last["m"] - last["rel_ms"] * dt) >= 0.8
        or abs(l["rel_ms"] - last["rel_ms"]) >= 1.5
        or (l["id"] < 0 and abs(l["y"] - last["y"]) >= 0.5)
      ):
        return None
    gaps.append(l["m"] / v)
  return median(gaps)


class Trip:
  def __init__(self, data=None):
    self.data = data or {"last": 0, "cells": {}}
    self.window = []
    self.history = deque(maxlen=36)
    self.kind = None
    self.since = 0
    self.last_lift = 0
    self.starts = deque(maxlen=40)

  def add(self, key, value):
    # Cap one trip's contribution and memory, regardless of how long the journey is.
    values = self.data["cells"].setdefault(key, [])
    if len(values) < 120:
      values.append(round(value, 4))

  def observe_start(self, r, kind):
    # Only learn measured motion after a deliberate pedal input from rest.
    # A shift in lead identity or a missing stream invalidates the entire window.
    lead, second = r["leads"]
    pct = r.get("pedal_pct")
    if (r["brake"] or r["blinker"] or second or pct is None or not 0 <= pct <= 100
        or not r.get("pedal_ns") or not 0 <= r["read_ns"] - r["pedal_ns"] <= .2 * SECOND
        or (lead and (lead["m"] < 4 or lead["m"] > 35 or (lead["id"] < 0 and (lead.get("prob") or 0) < .85)))):
      self.starts.clear()
      return
    if self.starts:
      prev = self.starts[-1]
      old = prev["leads"][0]
      if (r["pedal_ns"] <= prev["pedal_ns"] or bool(old) != bool(lead)
          or any(r["stamps"].get(k, 0) <= prev["stamps"].get(k, 0) for k in ("carState", "radarState"))
          or (lead and (lead["id"] != old["id"] or abs(lead["m"] - old["m"] - old["rel_ms"] * (r["ns"] - prev["ns"]) / SECOND) > .6))):
        self.starts.clear()
    if not self.starts and (not r.get("stopped") or pct > 1. or abs(r["kph"]) > .3):
      return
    self.starts.append(r)
    first = next((x for x in self.starts if x["pedal_pct"] >= 3.), None)
    if first is None:
      return
    if (first["ns"] - self.starts[0]["ns"] < .5 * SECOND or abs(first["kph"]) > .5
        or (lead and lead["rel_ms"] < 0.) or pct < 1.):
      self.starts.clear()
      return
    dt = (r["ns"] - first["ns"]) / SECOND
    if dt >= 1.:
      a = (r["kph"] - first["kph"]) / (3.6 * dt)
      if .15 <= a <= 2.5 and not r.get("stopped") and not r["model_stop"]:
        self.add(f"{kind}/start/{'queue' if lead else 'clear'}", a)
      self.starts.clear()

  def feed(self, r):
    t = r["ns"]
    last = self.data["last"]
    if t <= last:
      return
    self.data["last"] = t
    kind = classify(r) if manual(r) else None
    if kind != self.kind or r.get("interrupted") or not 0.05 <= (t - last) / SECOND <= 0.2:
      self.starts.clear()
      self.since = t
      self.kind = kind
      self.window.clear()
      self.history.clear()
    if kind:
      self.observe_start(r, kind)
    if not kind or t - self.since < 2 * SECOND or r["brake"] or r["blinker"] or r["model_stop"] or r["kph"] < 10:
      self.window.clear()
      self.history.clear()
      return
    if self.window and any(r["stamps"].get(k, t) <= self.window[-1]["stamps"].get(k, last) for k in ("carState", "modelV2")):
      self.window.clear()
      self.history.clear()
      return
    self.window.append(r)
    self.history.append(r)
    if t - self.window[0]["ns"] >= SECOND:
      f = self.window[0]
      lead = f["leads"][0]
      key = bucket(f["kph"] / 3.6, f["model_a"], lead and lead["rel_ms"] < -0.5)
      a = (r["kph"] - f["kph"]) / 3.6 * SECOND / (t - f["ns"])
      if abs(a) <= 3:
        self.add(f"{kind}/response/{key}", a)
      gap = steady(self.window)
      if gap is not None:
        self.add(f"{kind}/following/{key.split('/')[0]}", gap)
      self.window = [r]
    if t - self.last_lift >= 3 * SECOND and t - self.history[0]["ns"] >= 1.5 * SECOND:
      tail = [x for x in self.history if t - x["ns"] <= 1.5 * SECOND]
      mid = next((x for x in tail if t - x["ns"] <= SECOND), None)
      if (
        mid
        and t - mid["ns"] >= 0.8 * SECOND
        and all(x["pedal_pct"] is not None and x.get("pedal_ns") and 0 <= x["read_ns"] - x["pedal_ns"] <= 0.2 * SECOND for x in tail)
        and all(a["pedal_ns"] < b["pedal_ns"] for a, b in zip(tail, tail[1:], strict=False))
        and tail[0]["pedal_pct"] - mid["pedal_pct"] >= 5
        and max(x["pedal_pct"] for x in tail if x["ns"] >= mid["ns"]) <= tail[0]["pedal_pct"] - 3
      ):
        band = bucket(mid["kph"] / 3.6, 0, False).split("/")[0]
        self.add(f"{kind}/lift/{band}", (r["kph"] - mid["kph"]) / 3.6 * SECOND / (t - mid["ns"]))
        self.last_lift = t


def driving_summary(trips):
  """Use one median per trip and compare the newest trip with prior trips only.
  Report observed response on acceleration requests, following gap and lift-off.
  Never feed the estimates back to the planner.
  """
  report = {}
  for kind in ROADS:
    report[kind] = {}
    for task in GOALS:
      values = []
      for trip in trips.values():
        samples = [x for key, data in trip["cells"].items() if key.startswith(f"{kind}/{task}/")
                   and (task != "response" or key.endswith("/accel/other")) for x in data if math.isfinite(x)]
        if samples:
          values.append(median(samples))
      if values:
        item = {"median": round(median(values), 3), "trips": len(values)}
        if len(values) >= 5:
          item["last_trip_error"] = round(abs(values[-1] - median(values[:-1])), 3)
        report[kind][task] = item
  return report


def habit_text(report, kind, field="median"):
  try:
    stats = report["habits"][kind]
    parts = []
    for task, unit in (("response", "m/s²"), ("following", "s"), ("lift", "m/s²")):
      item = stats.get(task)
      value = item.get(field) if item and item["trips"] >= 2 else None
      parts.append(f"{value:.2f}{unit}" if type(value) in (float, int) and math.isfinite(value) else "--")
    return " / ".join(parts)
  except (KeyError, TypeError, ValueError, AttributeError):
    return "等待样本"


def start_text(report, kind):
  parts = []
  for scene in ("clear", "queue"):
    try:
      cell = report["cells"][f"{kind}/start/{scene}"]
      value = cell["median"]
      if not math.isfinite(value) or not .15 <= value <= 2.5:
        raise ValueError
      parts.append(f"{value:.2f}" if cell["trips"] >= 5 and cell["windows"] >= 20 else f'{cell["windows"]}/20次 {cell["trips"]}/5趟')
    except (KeyError, TypeError, ValueError):
      parts.append("--")
  return " / ".join(parts)


def aggregate(trips):
  cells = defaultdict(list)
  counts = defaultdict(int)
  routes = defaultdict(set)
  for route, trip in trips.items():
    for key, values in trip["cells"].items():
      kind, task, _ = key.split("/", 2)
      cells[key].append(median(values))
      counts[key] += len(values)
      routes[kind, task].add(route)
  progress = {}
  for kind in ROADS:
    progress[kind] = {}
    for task, goal in GOALS.items():
      n = sum(v for k, v in counts.items() if k.startswith(f"{kind}/{task}/"))
      trips_n = len(routes[kind, task])
      progress[kind][task] = {"samples": n, "trips": trips_n, "percent": min(100, 100 * n // goal, 100 * trips_n // 5)}
  return {"progress": progress, "habits": driving_summary(trips), "cells": {k: {"windows": counts[k], "trips": len(v), "median": median(v)} for k, v in cells.items()}, "deployable": False}


class Recorder:
  def __init__(self, route):
    self.route = route
    path = ROOT / "trips.json"
    self.trips = json.loads(path.read_text()) if path.exists() else {}
    self.trip = Trip(self.trips.pop(route, None))
    self.trips[route] = self.trip.data
    while len(self.trips) > 30:
      del self.trips[next(iter(self.trips))]
    self.next_save = 0

  def save(self):
    if not self.trip.data["cells"]:
      return
    report = aggregate(self.trips)
    ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
    road.write(ROOT / "trips.json", self.trips)
    road.write(ROOT / "profile.json", report)

  def feed(self, row):
    self.trip.feed(row)
    if row["ns"] >= self.next_save:
      self.save()
      self.next_save = row["ns"] + 30 * SECOND


class Session:
  """A corrupt archive or storage error must never interrupt shadow logging."""

  def __init__(self):
    self.recorder = None
    self.error = False
    self.active = None

  def update(self, route=None, row=None):
    if self.error:
      return
    try:
      if self.recorder and self.recorder.route != route:
        self.recorder.save()
        self.recorder = None
      if not route:
        self.active = None
      if row and route:
        if self.active is None:
          self.active = enabled()
        if not self.recorder and self.active:
          self.recorder = Recorder(route)
        if self.recorder:
          self.recorder.feed(row)
    except Exception:
      self.error = True
      from openpilot.common.swaglog import cloudlog

      cloudlog.exception("Driving learning paused")


def display(obj=None):
  path = ROOT / "profile.json"
  if obj is None:
    obj = road.read(path)
  try:
    if not obj and not path.exists():
      return dict.fromkeys(ROADS, "等待样本")
    result = {}
    for kind in ROADS:
      values = [obj["progress"][kind][task]["percent"] for task in GOALS]
      if not all(type(v) is int and 0 <= v <= 100 for v in values):
        raise ValueError
      result[kind] = "待验证" if min(values) == 100 else " / ".join(f"{v}%" for v in values)
    return result
  except (OSError, ValueError, KeyError, TypeError):
    return dict.fromkeys(ROADS, "档案异常")
