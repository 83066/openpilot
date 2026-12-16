"""In-memory head-of-queue stop comparison. Never serialize positions or infer lamp colour."""
from collections import deque
import math

from openpilot.system.hardware.p4_ch import ROAD_ADDRESS, GPS_MOTION_ADDRESS, GPS_POSITION_ADDRESS


class StopHistory:
  def __init__(self):
    self.stops = deque(maxlen=128)
    self.latest = {}

  def observe(self, frame):
    if frame.key in (GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, ROAD_ADDRESS):
      self.latest[frame.key] = frame

  def compare(self, event, now):
    if event["event"] != "stop" or event["kind"] != "first_candidate":
      return
    frames = [self.latest.get(k) for k in (GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, ROAD_ADDRESS)]
    if any(f is None or not 0 <= now-f.stamp_ns <= 1_500_000_000 for f in frames):
      return "unknown"
    pos, motion, road = (f.values for f in frames)
    lat, lon, heading = pos["latitude"], pos["longitude"], motion["UI_gpsVehicleHeading"]
    if (not road["UI_gpsRoadMatch"] or motion["UI_gpsNmeaMIA"] or not 0 < motion["UI_gpsHDOP"] <= 2.
        or not 0 < pos["accuracy"] <= 5 or not 0 <= heading < 360 or not -90 < lat < 90
        or not -180 <= lon <= 180 or (lat == 0 and lon == 0)):
      return "unknown"
    same = False
    for stamp, y, x, angle in self.stops:
      if abs((heading-angle+180) % 360-180) > 25:
        continue
      meters = 111195 * math.hypot(lat-y, ((lon-x+180) % 360-180)*math.cos(math.radians(lat)))
      if meters <= 10:
        if now-stamp < 120_000_000_000:
          return "recent"
        same = True
    self.stops.append((now, lat, lon, heading))
    return "near_previous_stop" if same else "new"
