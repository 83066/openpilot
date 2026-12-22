"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import math
import platform

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.sunnypilot.mapd.live_map_data.base_map_data import BaseMapData
from openpilot.sunnypilot.navd.helpers import Coordinate


class OsmMapData(BaseMapData):
  def __init__(self):
    super().__init__()
    self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params

  def update_location(self) -> None:
    location = self.sm['liveLocationKalman']
    self.localizer_valid = (location.status == log.LiveLocationKalman.Status.valid) and location.positionGeodetic.valid

    if self.localizer_valid:
      self.last_bearing = math.degrees(location.calibratedOrientationNED.value[2])
      self.last_position = Coordinate(location.positionGeodetic.value[0], location.positionGeodetic.value[1])

    if self.last_position is None:
      return

    params = {
      "latitude": self.last_position.latitude,
      "longitude": self.last_position.longitude,
    }

    if self.last_bearing is not None:
      params['bearing'] = self.last_bearing

    # mapd reads its position from the memory params as JSON, so write it for the mapd binary.
    # LastGPSPosition is registered as BYTES (ubloxd owns the persistent copy for pigeond),
    # so the JSON payload has to be encoded here.
    self.mem_params.put("LastGPSPosition", json.dumps(params).encode(), block=True)

  def get_current_speed_limit(self) -> float:
    return float(self.mem_params.get("MapSpeedLimit") or 0.0)

  def get_current_road_name(self) -> str:
    return str(self.mem_params.get("RoadName") or "")

  def get_next_speed_limit_and_distance(self) -> tuple[float, float]:
    self.preview_bearing = None
    section = self.mem_params.get("NextMapSpeedLimit")
    if not isinstance(section, dict) or not self.localizer_valid or self.last_position is None:
      return 0., 0.
    lat, lon, limit = (section.get(key) for key in ("latitude", "longitude", "speedlimit"))
    if not all(type(v) in (int, float) and math.isfinite(v) for v in (lat, lon, limit)):
      return 0., 0.
    if not (-90 <= lat <= 90 and -180 <= lon <= 180 and 0 < limit < 80):
      return 0., 0.
    distance = self.last_position.distance_to(Coordinate(lat, lon))
    if not 0. < distance < 10000.:
      return 0., 0.
    lat1, lat2 = math.radians(self.last_position.latitude), math.radians(lat)
    delta = math.radians(lon - self.last_position.longitude)
    east = math.sin(delta) * math.cos(lat2)
    north = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(delta)
    self.preview_bearing = math.degrees(math.atan2(east, north)) % 360.
    return limit, distance
