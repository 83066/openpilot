"""Passive comparison of driver observations with model intent. No command publisher."""
from collections import deque
import math

SERVICES = ("modelV2", "carState", "radarState", "controlsState", "carControl", "selfdriveState")
MS = 1_000_000


def fields(key, m):
  if key == "carState":
    return (m.vEgo, m.aEgo, m.steeringAngleDeg, m.steeringRateDeg, m.steeringPressed, m.gasPressed,
            m.brakePressed, str(m.gearShifter), m.cruiseState.enabled, m.stockLkas, m.stockAeb, m.canValid)
  if key == "modelV2":
    return m.action.desiredAcceleration, m.action.desiredCurvature
  if key == "controlsState":
    return (m.curvature,)
  if key == "carControl":
    return (m.enabled or m.latActive or m.longActive,)
  if key == "selfdriveState":
    return (m.active or m.enabled,)


class DriverLog:
  def __init__(self):
    self.history = {key: deque(maxlen=16) for key in SERVICES if key != "radarState"}
    self.previous = None

  def ingest(self, sm):
    for key, q in self.history.items():
      if sm.updated[key]:
        t = sm.logMonoTime[key]
        if not q or t > q[-1][0]:
          v = fields(key, sm[key]) if sm.valid[key] else None
          if v and any(isinstance(x, float) and not math.isfinite(x) for x in v):
            v = None
          q.append((t, v))

  def snapshot(self, t):
    values, times = {}, {}
    for key, q in self.history.items():
      for stamp, value in reversed(q):
        if stamp <= t:
          if value is not None and t-stamp <= (150 if key == "modelV2" else 100)*MS:
            times[key], values[key] = stamp, value
          break
    row = {"times_ns": times, "mode": "unknown"}
    cs = values.get("carState")
    if not cs or not cs[11]:
      return row
    v, a, angle, rate, steer, gas, brake, gear, cruise, lkas, aeb, _ = cs
    row.update(v=v, a=a, angle=angle, rate=rate, steer=steer, gas=gas, brake=brake, gear=gear)
    if gear != "drive":
      row["mode"] = "not_drive"
    elif cruise or lkas or aeb or any(values.get(k, (False,))[0] for k in ("carControl", "selfdriveState")):
      row["mode"] = "assisted"
    elif "carControl" in values and "selfdriveState" in values:
      row["mode"] = "manual" if v >= .3 else "stopped"
    if "controlsState" in values:
      row["curvature"] = values["controlsState"][0]
    if "modelV2" in values:
      row["model_a"], row["model_curvature"] = values["modelV2"]
    return row

  def compare(self, row):
    t, radar = row["rx_ns"], row["radar"]
    result = self.snapshot(t)
    if row["duplicate_or_late"]:
      result["p4"] = "late"
      return result
    raw = radar.get("front_raw", [])
    if (not row["fresh"].get("front") or not row["fresh"].get("udp") or len(raw) != 6
        or not all(radar["front_valid"])):
      result["p4"] = "unknown"
      self.previous = None
      return result
    center = min(raw[1:5]) <= 80
    frame = radar["front_frames"]
    identity = (row["ip"], radar.get("boot"))
    confirmed = False
    if self.previous:
      last, prior, old, close = self.previous
      delta = (frame-prior) & 0xffffffff
      if identity == old and (not delta or delta >= 2**31):
        result["p4"] = "repeat_or_old"
        return result
      confirmed = center and close and identity == old and not row["gap"] and 0 < t-last <= 220*MS
    self.previous = (t, frame, identity, center)
    # Hypothetical proximity criteria only. Do not use the driver's pedals to suppress the comparison.
    v = result.get("v")
    if v is None or result["gear"] != "drive":
      result["p4"] = "unknown"
    elif .3 <= v < 25/3.6 and confirmed:
      result["p4"] = "center"
    elif .3 <= v < 12/3.6 and min(raw[0], raw[5]) <= 60:
      result["p4"] = "corner"
    else:
      result["p4"] = "none"
    return result
