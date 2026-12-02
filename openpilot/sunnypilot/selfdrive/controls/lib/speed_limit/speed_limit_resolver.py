"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE, LIMIT_ADAPT_ACC
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())
NAV_STATE_MAX_AGE = 3.0  # s since navStateSP was received
NAV_ROAD_MAX_AGE_MS = 3000  # roadAttributes.ageMs


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self, param_prefix: str = ""):
    self.param_prefix = param_prefix
    self.params = Params()
    self.frame = -1

    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      Policy.combined: [SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.source = SpeedLimitSource.none
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.policy, self.is_metric, self.offset_type, self.offset_value, self.offset_max_speed = self._read_settings()

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    if self.speed_limit > 0.:
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def _read_settings(self):
    return (
      get_sanitize_int_param(self.param_prefix + "SpeedLimitPolicy", Policy.min().value, Policy.max().value, self.params),
      self.params.get_bool("IsMetric"),
      get_sanitize_int_param(self.param_prefix + "SpeedLimitOffsetType", OffsetType.min().value, OffsetType.max().value, self.params),
      self.params.get(self.param_prefix + "SpeedLimitValueOffset", return_default=True),
      self.params.get(self.param_prefix + "SpeedLimitOffsetMaxSpeed", return_default=True),
    )

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      settings = self._read_settings()
      if self.param_prefix and settings != (self.policy, self.is_metric, self.offset_type, self.offset_value, self.offset_max_speed):
        # A cached wheel target belongs to the source policy and offsets that produced it.
        self.speed_limit_last = self.speed_limit_final_last = 0.
      self.policy, self.is_metric, self.offset_type, self.offset_value, self.offset_max_speed = settings

  def _get_speed_limit_offset(self) -> float:
    if self.offset_type == OffsetType.off:
      offset = 0.
    elif self.offset_type == OffsetType.fixed:
      offset = float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      offset = float(self.offset_value * 0.01 * self.speed_limit)
    else:
      raise NotImplementedError("Offset not supported")

    offset_max_speed = self.offset_max_speed * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS)
    return 0. if offset_max_speed > 0. and self.speed_limit + offset >= offset_max_speed else offset

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    self.limit_solutions[SpeedLimitSource.car] = sm['carStateSP'].speedLimit
    self.distance_solutions[SpeedLimitSource.car] = 0.

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    if not self._process_nav_state(sm):
      self._process_map_data(sm)

  def _process_nav_state(self, sm: messaging.SubMaster) -> bool:
    """Phone navStateSP road attributes; False (no limit) falls back to liveMapDataSP."""
    valid = getattr(sm, 'valid', None)
    if not isinstance(valid, dict) or not valid.get('navStateSP', False):
      return False
    elapsed = time.monotonic() - sm.recv_time.get('navStateSP', 0.)
    nav = sm['navStateSP']
    if not (0. <= elapsed <= NAV_STATE_MAX_AGE and nav.phoneLocationOk and nav.hasRoadAttributes):
      return False
    road = nav.roadAttributes
    # An untrusted map match may be a parallel or frontage road: its limit would replace liveMapDataSP.
    if road.ageMs > NAV_ROAD_MAX_AGE_MS or not road.matchTrusted:
      return False
    # 0 is unknown, 254 is no limit.
    speed_limit = road.speedLimitKph * CV.KPH_TO_MS if 1 <= road.speedLimitKph <= 250 else 0.
    # The ahead limit is along the phone route.
    ahead_valid = nav.routeOk and 1 <= road.speedLimitAheadKph <= 250 and road.speedLimitAheadDistanceM < 0xFFFF
    next_speed_limit = road.speedLimitAheadKph * CV.KPH_TO_MS if ahead_valid else 0.
    if not speed_limit and not next_speed_limit:
      return False
    if not speed_limit:
      speed_limit = self._map_data_speed_limit(sm)  # the phone only knows the next limit: keep the current one
    distance = road.speedLimitAheadDistanceM - self.v_ego * (road.ageMs * 1e-3 + elapsed)
    self._set_map_limits(speed_limit, next_speed_limit, max(0., distance))
    return True

  @staticmethod
  def _map_data_age(sm: messaging.SubMaster) -> float:
    """Seconds since liveMapDataSP arrived: mapd measures its distances from the position at publish time.
    (gps unixTimestampMillis is wall time and never comparable with time.monotonic().)"""
    return time.monotonic() - sm.recv_time.get('liveMapDataSP', 0.)

  def _map_data_fresh(self, sm: messaging.SubMaster) -> bool:
    valid = getattr(sm, 'valid', None)  # mapd publishes valid = gpsOK
    return isinstance(valid, dict) and valid.get('liveMapDataSP', False) and self._map_data_age(sm) <= LIMIT_MAX_MAP_DATA_AGE

  def _map_data_speed_limit(self, sm: messaging.SubMaster) -> float:
    map_data = sm['liveMapDataSP']
    return map_data.speedLimit if map_data.speedLimitValid and self._map_data_fresh(sm) else 0.

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    map_data = sm['liveMapDataSP']
    if not self._map_data_fresh(sm):
      return

    speed_limit = self._map_data_speed_limit(sm)
    next_speed_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.

    self._calculate_map_data_limits(sm, speed_limit, next_speed_limit)

  def _calculate_map_data_limits(self, sm: messaging.SubMaster, speed_limit: float, next_speed_limit: float) -> None:
    map_data = sm['liveMapDataSP']

    distance_since_fix = self.v_ego * self._map_data_age(sm)
    distance_to_speed_limit_ahead = max(0., map_data.speedLimitAheadDistance - distance_since_fix)
    self._set_map_limits(speed_limit, next_speed_limit, distance_to_speed_limit_ahead)

  def _set_map_limits(self, speed_limit: float, next_speed_limit: float, distance_to_speed_limit_ahead: float) -> None:
    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    # FIXME-SP: this is not working as expected
    if 0. < next_speed_limit < self.v_ego:
      adapt_time = (next_speed_limit - self.v_ego) / LIMIT_ADAPT_ACC
      adapt_distance = self.v_ego * adapt_time + 0.5 * LIMIT_ADAPT_ACC * adapt_time ** 2

      if distance_to_speed_limit_ahead <= adapt_distance:
        self.limit_solutions[SpeedLimitSource.map] = next_speed_limit
        self.distance_solutions[SpeedLimitSource.map] = distance_to_speed_limit_ahead

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    sources_for_policy = self._policy_to_sources_map[Policy(self.policy)]

    if Policy(self.policy) != Policy.combined:
      # They are ordered in the order of preference, so we pick the first that's non-zero
      for source in sources_for_policy:
        if self.limit_solutions[source] > 0.:
          return source
      return SpeedLimitSource.none

    sources_with_limits = [(s, limit) for s, limit in [(s, self.limit_solutions[s]) for s in sources_for_policy] if limit > 0.]
    if sources_with_limits:
      return min(sources_with_limits, key=lambda x: x[1])[0]

    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)

    source = self._get_source_solution_according_to_policy()
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster) -> None:
    self.v_ego = v_ego
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset()

    self.update_speed_limit_states()

    self.frame += 1
