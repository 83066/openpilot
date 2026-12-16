"""Tesla navigation map speed limit (UI_gpsVehicleSpeed 0x2F8, UI_mppSpeedLimit), relayed from the P4 chassis stream.

DAS_fusedSpeedLimit stayed at 50 km/h for a whole drive across 30/50/60 km/h roads, while UI_mppSpeedLimit
followed each road change. 0x2F8 only exists on the chassis bus the P4 taps, so p4_ch_logger publishes it here.
File format: "<limit_kph> <CLOCK_BOOTTIME ns>". A limit of 0 means the map has no valid limit now.
"""
import os
import time

PATH = "/dev/shm/p4_map_speed_limit_v2"
MAX_AGE_NS = 1_500_000_000  # 0x2F8 arrives at ~1 Hz
MIN_KPH, MAX_KPH = 5.0, 150.0
MPH_TO_KPH = 1.609344


def clock_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME") else time.monotonic_ns()


def select_kph(fused: float, mapped: float) -> float:
  # A P4 observation must not raise an existing fused speed cap.
  if fused > 0 and mapped > 0:
    return min(fused, mapped)
  return mapped if mapped > 0 else fused


def limit_kph(values: dict) -> float:
  """Physical limit from decoded 0x2F8 values; 0 when missing, SNA or out of range."""
  if values.get("UI_gpsNmeaMIA") != 0 or values.get("UI_mapSpeedLimitUnits") not in (0, 1):
    return 0.0
  raw = values.get("UI_mppSpeedLimit", 0.0)
  kph = raw if values["UI_mapSpeedLimitUnits"] == 1 else raw * MPH_TO_KPH
  return round(kph, 1) if MIN_KPH <= kph <= MAX_KPH else 0.0


# Both map packets arrive in P4 clock order, projected to C4 boottime by the decoder.
ROAD_TTL_NS = MAX_AGE_NS


class MatchedLimit:
  def __init__(self):
    self.road = self.candidate = None
    self.road_ns = self.speed_ns = 0
    self.confirmed = False
    self.bridge = None

  def _transition(self, stamp, now, *, new_speed=None):
    # A matched transition may retain the previous cap for one confirmation window.
    # Neither road heartbeats nor alternating candidates can extend this window.
    if self.confirmed and 0 <= now - self.speed_ns <= MAX_AGE_NS:
      self.bridge = (self.candidate, stamp)
    self.confirmed = False
    if new_speed is not None:
      self.candidate, self.speed_ns = new_speed, stamp
    if self.bridge is not None and 0 <= now - self.bridge[1] <= MAX_AGE_NS:
      return self.bridge[0], min(self.road_ns, self.speed_ns, self.bridge[1])
    self.bridge = None
    return 0, now

  def observe(self, frame, now):
    """Return (limit, source_ns), or None if no publication is needed."""
    msg = frame.get("id")
    if "boot" in frame:
      self.__init__()
      return 0, now
    if msg not in ("0x238", "0x2f8") or frame.get("error") == "duplicate_or_old":
      return None
    v = frame.get("values", {})
    stamp = frame.get("stamp_ns", 0)
    if "error" in frame or not 0 < stamp <= now <= stamp + ROAD_TTL_NS:
      self.__init__()
      return 0, now
    if msg == "0x238":
      road = (v.get("UI_roadClass"), v.get("UI_controlledAccess"))
      if v.get("UI_gpsRoadMatch") != 1 or None in road:
        self.__init__()
        return 0, now
      if stamp <= self.road_ns:
        return None
      if stamp - self.road_ns > ROAD_TTL_NS:
        self.__init__()
      changed = road != self.road
      self.road, self.road_ns = road, stamp
      if changed:
        result = self._transition(stamp, now)
        self.candidate = None
        return result
      if self.confirmed and 0 <= now-self.speed_ns <= MAX_AGE_NS:
        return self.candidate, min(stamp, self.speed_ns)
      if self.bridge is not None:
        return self._transition(stamp, now)
      return None
    limit = limit_kph(v)
    if not limit or self.road is None or not 0 <= now-self.road_ns <= ROAD_TTL_NS:
      self.bridge = self.candidate = None
      self.confirmed = False
      return 0, now
    if stamp <= self.speed_ns:
      return None
    if stamp - self.speed_ns > MAX_AGE_NS:
      self.bridge = self.candidate = None
      self.confirmed = False
    if limit == self.candidate and stamp-self.speed_ns < 500_000_000:
      return None
    if limit == self.candidate:
      self.confirmed = True
      self.bridge = None
      self.speed_ns = stamp
      return limit, min(self.road_ns, stamp)
    return self._transition(stamp, now, new_speed=limit)


class Writer:
  def __init__(self, path: str = PATH, period_ns: int = 600_000_000):
    self.path, self.period_ns = path, period_ns
    self.last = None
    self.match = MatchedLimit()

  def observe(self, frames, now_ns):
    for frame in frames:
      result = self.match.observe(frame, now_ns)
      if result is not None:
        self.update(*result, force=result[0] > 0 and self.last != result)

  def update(self, kph: float, now_ns: int | None = None, *, force=False) -> None:
    now_ns = clock_ns() if now_ns is None else now_ns
    if not force and self.last and self.last[0] == kph and now_ns - self.last[1] < self.period_ns:
      return
    tmp = self.path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
      f.write(f"{kph:g} {now_ns}\n")
    os.replace(tmp, self.path)
    self.last = (kph, now_ns)


class Reader:
  """Cheap to call at 100 Hz: the file is re-read at most every poll_ns."""
  def __init__(self, path: str = PATH, poll_ns: int = 250_000_000):
    self.path, self.poll_ns = path, poll_ns
    self.next_poll = 0
    self.kph, self.stamp = 0.0, 0

  def get(self, now_ns: int | None = None) -> float:
    """Fresh, valid map limit in km/h, or 0."""
    now_ns = clock_ns() if now_ns is None else now_ns
    if now_ns >= self.next_poll:
      self.next_poll = now_ns + self.poll_ns
      try:
        with open(self.path, encoding="utf-8") as f:
          kph, stamp = f.read().split()
        self.kph, self.stamp = float(kph), int(stamp)
      except (OSError, ValueError):
        self.kph, self.stamp = 0.0, 0
    if not MIN_KPH <= self.kph <= MAX_KPH or not 0 <= now_ns - self.stamp <= MAX_AGE_NS:
      return 0.0
    return self.kph
