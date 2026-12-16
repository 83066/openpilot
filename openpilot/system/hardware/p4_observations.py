"""Read-only observations. No control or CAN publishing imports."""
from collections import deque
from statistics import median

MS = 1_000_000


class Pedal:
  """DI_systemStatus, Tesla PARTY. Preserve SNA as raw data but never as a percentage."""
  def __init__(self):
    self.samples = deque(maxlen=128)

  def add(self, stamp, raw):
    if not self.samples or stamp > self.samples[-1][0]:
      self.samples.append((stamp, raw, False))
    elif stamp == self.samples[-1][0]:
      _, old, conflict = self.samples.pop()
      self.samples.append((stamp, raw, conflict or old != raw))

  def receive(self, read):
    for _ in range(16):  # bound work on a busy logger iteration
      msg = read()
      if msg is None:
        break
      for f in msg.can:
        if f.src == 0 and f.address == 0x118:
          data = f.dat
          self.add(msg.logMonoTime, data[4] if msg.valid and len(data) == 8 else None)

  def at(self, t):
    for stamp, raw, conflict in reversed(self.samples):
      if stamp <= t:
        if t-stamp > 100*MS:
          break
        pct = round(raw*.4, 1) if type(raw) is int and 0 <= raw <= 250 else None
        return {"ns": stamp, "raw": raw, "pct": pct, "batch_change": conflict}
    return None


class SecondTrend:
  """Process a mux-4 observation once, regardless of how many 19200 packets arrive."""
  def __init__(self):
    self.points = deque(maxlen=3)

  def observe(self, t, values):
    if self.points and t <= self.points[-1][0]:
      return
    one, two = values.get("leadTargetDx"), values.get("secondLeadTargetDx")
    if not one or not two or two <= one:
      self.points.clear()
      return
    if self.points:
      stamp, a, b = self.points[-1]
      dt = (t-stamp)/1e9
      if not .25 <= dt <= 1.5 or abs(one-a) > 12*dt or abs(two-b) > 15*dt:
        self.points.clear()
    self.points.append((t, one, two))

  def at(self, t, first_delta):
    if len(self.points) != 3 or first_delta is None or abs(first_delta) > 3:
      return None
    if not 0 <= t-self.points[-1][0] <= 1000*MS:
      return None
    p, q, r = self.points
    changes = [(y[2]-x[2])/((y[0]-x[0])/1e9) for x, y in ((p,q), (q,r))]
    return {"ns": r[0], "range_rate": round(median(changes), 2),
            "closing": max(changes) < -1, "id_verified": False}


def proximity(front, rear, previous, continuous):
  """Indices are zero-based. Multiple probes need not be observing the same object."""
  if front is None:
    return {"center": None, "same": None}
  hits = [i for i in range(1, 5) if front[i] <= 80]
  same = [i for i in hits if previous[i] <= 80] if continuous and previous else None
  result = {"center": hits, "same": same, "front_min_cm": min(front)}
  if hits:
    result["adjacent"] = any(i+1 in hits for i in hits)
    result["jump"] = bool(continuous and previous and any(previous[i] > 150 for i in hits))
  if rear:
    result["rear_min_cm"] = min(rear)
    result["rear_near"] = [i for i, cm in enumerate(rear) if cm <= 100]
  return result


class DriverProfile:
  """Within-route, past-only estimates. Never writes params or produces actuation."""
  def __init__(self):
    self.headways = {}
    self.lifts = {}
    self.by_motion = {}
    self.launches = {}
    self.last = None
    self.reset_window()

  def reset_window(self):
    self.pending = deque(maxlen=12)
    self.pedal_history = deque(maxlen=10)
    self.stopped = self.start = None
    self.bins = [[], [], [], []]

  def update(self, row, lead, signal=False):
    t, d, sh = row["rx_ns"], row["driver"], row["shadow"]
    if self.last is not None and t <= self.last:
      return {}
    if self.last is None or t-self.last > 220*MS or row["gap"]:
      self.reset_window()
    self.last = t
    if (d["mode"] not in ("manual", "stopped") or sh.get("status") != "shadow"
        or row["duplicate_or_late"] or signal or not lead or len(lead) < 4
        or not lead[0] or not 1 < lead[0] < 100 or abs(lead[3]) > 1.8):
      self.reset_window()
      return {}
    distance, _, rel, _ = lead
    v, a = d["v"], d["a"]
    road = sh["road_type"]
    scene = "expressway" if road == "controlled_access" else "surface" if road.startswith("class_") else "unknown"
    out = {"scene": scene, "d_m": round(distance, 2), "v_rel": round(rel, 2)}
    if d["mode"] == "stopped":
      self.start = None
      self.bins = [[], [], [], []]
      if distance <= 12:
        self.stopped = self.stopped or t
      else:
        self.stopped = None
    elif self.stopped is not None:
      if t-self.stopped >= 1000*MS and rel > .2 and v < 2 and distance <= 12:
        self.start = t
      self.stopped = None
    if self.start is not None:
      i = (t-self.start)//(500*MS)
      if d["brake"] or rel < -1 or sh.get("space") in ("front_only", "both") or d.get("p4") in ("center", "corner"):
        self.start = None
      elif i < 4:
        self.bins[i].append(a)
        prior = self.launches.get(i, [])
        out.update(launch_bin=i, prior_starts=len(prior),
                   personal_a=round(median(prior), 3) if len(prior) >= 2 else None)
      else:
        if all(len(part) >= 3 for part in self.bins):
          for j, part in enumerate(self.bins):
            self.launches.setdefault(j, deque(maxlen=30)).append(median(part))
        self.start = None
    pedal = (row.get("pedal") or {}).get("pct")
    if v < 5 or scene == "unknown" or distance > 4*v or d["brake"]:
      self.pending.clear()
      self.pedal_history.clear()
      return out
    headway = distance/v
    band = (scene, int(v >= 60/3.6))
    prior = self.headways.setdefault(band, deque(maxlen=600))
    out.update(headway_s=round(headway, 3), samples=len(prior),
               personal_headway_s=round(median(prior), 3) if len(prior) >= 50 else None)
    if abs(rel) < 1 and abs(a) < .5:
      prior.append(headway)
    # A lift is a drop of at least 4 percentage points in about half a second.
    # Learn the outcome only after the corresponding future observation has arrived.
    if pedal is None:
      self.pending.clear()
      self.pedal_history.clear()
      return out
    while self.pending and t-self.pending[0][0] >= 450*MS:
      stamp, key, motion, initial = self.pending.popleft()
      if t-stamp <= 600*MS:
        lifted = initial-pedal >= 4
        self.lifts.setdefault(key, deque(maxlen=500)).append(lifted)
        if motion is not None:
          self.by_motion.setdefault(motion, deque(maxlen=500)).append(lifted)
    prev = next((v for stamp, v in reversed(self.pedal_history) if 250*MS <= t-stamp <= 400*MS), None)
    self.pedal_history.append((t, pedal))
    if pedal >= 4:
      key = (*band, headway < 2, rel < -1)
      motion = None
      if prev is not None:
        motion = (pedal-prev <= -2, pedal >= 15, d.get("model_a", 0) < -.2)
        out["pedal_delta_pp"] = round(pedal-prev, 1)
      outcomes = self.lifts.get(key, [])
      out["lift_samples"] = len(outcomes)
      if len(outcomes) >= 50:
        base = sum(outcomes)/len(outcomes)
        curve = self.by_motion.get(motion, ())
        out["lift_context_only"] = round(base, 3)
        out["lift_frequency"] = round((sum(curve)+30*base)/(len(curve)+30), 3)
      self.pending.append((t, key, motion, pedal))
    return out
