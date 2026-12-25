"""Shared map speed inputs. Message times are monotonic, GPS fixes are UTC."""
import math
import time
from typing import NamedTuple


PREVIEW_MAX_DECEL = 1.6  # m/s², magnitude of the motorway preview contribution only


class MapLimits(NamedTuple):
  status: str
  current: float = 0.  # m/s
  ahead: float = 0.
  distance: float = 0.
  confirmed: bool = False


def recent(now, stamp, ttl):
  return type(stamp) is int and 0 < stamp <= now <= stamp + int(ttl * 1e9)


class MapLimitReader:
  def __init__(self):
    self.previous = None
    self.confirmed = False
    self.rejected = None
    self.recovering = False
    self.fix_sample = None

  def read(self, sm, gps, speed, now):
    result = self._read(sm, gps, speed, now)
    if result.status in ("gps_stale", "fix", "accuracy"):
      self.recovering = True
      self.fix_sample = None
    elif self.recovering and result.current:
      # A cached fix or a map published before reacquisition is insufficient.
      stamp = sm.logMonoTime[gps]
      utc = sm[gps].unixTimestampMillis
      if self.fix_sample is None:
        self.fix_sample = stamp, utc
      first, first_utc = self.fix_sample
      if stamp - first >= 500_000_000 and utc > first_utc and sm.logMonoTime["liveMapDataSP"] > first:
        self.recovering = False
      else:
        result = MapLimits("recovering")
    if not result.ahead or result.status != "aligned":
      self.previous = None
      self.confirmed = False
    return result

  def _read(self, sm, gps, speed, now):
    stamps = getattr(sm, "logMonoTime", {})
    valid = getattr(sm, "valid", {})
    if not recent(now, stamps.get(gps), 2.) or not valid.get(gps):
      return MapLimits("gps_stale")
    stamp = stamps.get("liveMapDataSP")
    if not recent(now, stamp, 2.) or not valid.get("liveMapDataSP"):
      return MapLimits("map_stale")
    loc, road = sm[gps], sm["liveMapDataSP"]
    if not loc.hasFix or not 0 <= time.time() - loc.unixTimestampMillis * .001 <= 3.:  # noqa: TID251
      return MapLimits("fix")
    # Internal qcomgpsd does not always provide horizontal accuracy.
    accuracy = loc.horizontalAccuracy
    if not (0 < accuracy <= 20 or (gps == "gpsLocation" and accuracy == 0)):
      return MapLimits("accuracy")
    if not road.speedLimitValid or not 5 <= road.speedLimit * 3.6 <= 150:
      return MapLimits("missing")
    current = road.speedLimit
    if not road.speedLimitAheadValid or not 5 <= road.speedLimitAhead * 3.6 <= 150:
      return MapLimits("current", current)
    raw = road.speedLimitAheadDistance
    if not 0 < raw < 10000 or not 0 <= speed < 100:
      return MapLimits("distance", current)
    distance = raw - speed * (now - stamp) * 1e-9
    if distance <= 0:
      return MapLimits("passed", current)
    status = "unverified"
    if getattr(road, "previewBearingValid", False) is True and speed >= 5.:
      bearing = getattr(loc, "bearingDeg", math.nan)
      error = getattr(loc, "bearingAccuracyDeg", 0.)
      if not (0 < error <= 20 and math.isfinite(bearing) and 0 <= road.previewBearingDeg <= 360):
        return MapLimits("heading", current)
      delta = abs((road.previewBearingDeg - bearing + 180.) % 360. - 180.)
      # Reject lateral displacement even at modest angular errors on a long approach.
      if not 0 < accuracy <= 12 or error > 10:
        return MapLimits("heading", current)
      # A rejected branch must not become valid just because the distance
      # shrank. Require actual realignment before beginning confirmation again.
      if self.rejected and (self.rejected[0] != road.speedLimitAhead or raw > self.rejected[1] + 20.):
        self.rejected = None
      if (delta > 8. or distance * math.sin(math.radians(delta)) > 5. + min(5., accuracy) + distance * .025
          or (self.rejected and delta > 3.)):
        self.rejected = road.speedLimitAhead, raw
        return MapLimits("divergent", current)
      self.rejected = None
      status = "aligned"
    ahead = road.speedLimitAhead
    if self.previous is not None:
      prev_stamp, prev_ahead, prev_dist, prev_speed, first = self.previous
      dt = (stamp - prev_stamp) * 1e-9
      if dt == 0 and (ahead != prev_ahead or raw != prev_dist):
        return MapLimits("jump", current)
      if 0 < dt <= 2 and ahead == prev_ahead:
        travel = .5 * (speed + prev_speed) * dt
        if abs(prev_dist - raw - travel) > max(15., travel * .6):
          return MapLimits("jump", current)
        self.previous = stamp, ahead, raw, speed, first
      elif dt != 0:
        self.previous = None
    if self.previous is None:
      self.previous = stamp, ahead, raw, speed, stamp
      self.confirmed = False
    # Two independent observations plus 0.5 s of stability. Count the waiting interval only once.
    first = self.previous[4]
    self.confirmed = status == "aligned" and stamp > first and now - first >= 500_000_000
    return MapLimits(status, current, ahead, distance, self.confirmed)
