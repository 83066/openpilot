"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import random
import time

import pytest

from openpilot.common.parameterized import parameterized

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE

from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, ALL_SOURCES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source


def create_mock(properties, mocker):
  mock = mocker.MagicMock()
  for _property, value in properties.items():
    setattr(mock, _property, value)
  return mock


def setup_sm_mock(mocker):
  cruise_speed_limit = random.uniform(0, 120)
  live_map_data_limit = random.uniform(0, 120)

  car_state = create_mock({
    'gasPressed': False,
    'brakePressed': False,
    'standstill': False,
  }, mocker)
  car_state_sp = create_mock({
    'speedLimit': cruise_speed_limit,
  }, mocker)
  live_map_data = create_mock({
    'speedLimit': live_map_data_limit,
    'speedLimitValid': True,
    'speedLimitAhead': 0.,
    'speedLimitAheadValid': 0.,
    'speedLimitAheadDistance': 0.,
  }, mocker)
  gps_data = create_mock({
    'unixTimestampMillis': time.monotonic() * 1e3,
  }, mocker)
  sm_mock = mocker.MagicMock()
  sm_mock.__getitem__.side_effect = lambda key: {
    'carState': car_state,
    'liveMapDataSP': live_map_data,
    'carStateSP': car_state_sp,
    'gpsLocation': gps_data,
  }[key]
  return sm_mock


parametrized_policies = parameterized.expand(
  [
    (Policy.car_state_only, 'carStateSP', SpeedLimitSource.car),
    (Policy.car_state_priority, 'carStateSP', SpeedLimitSource.car),
    (Policy.map_data_only, 'liveMapDataSP', SpeedLimitSource.map),
    (Policy.map_data_priority, 'liveMapDataSP', SpeedLimitSource.map),
  ],
  names=["policy", "sm_key", "function_key"]
)


def resolver_class():
  return SpeedLimitResolver


class TestSpeedLimitResolverValidation(OpenpilotTestCase):

  def test_tesla_target_is_independent_of_sp_assist(self, mocker):
    from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import speed_limit_context
    from opendbc.car import structs
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

    params = Params()
    for key, value in (("SpeedLimitMode", 0), ("SpeedLimitPolicy", 1), ("SpeedLimitOffsetType", 0),
                       ("TeslaSpeedLimitPolicy", 0), ("TeslaSpeedLimitOffsetType", 2), ("TeslaSpeedLimitValueOffset", 10)):
      params.put(key, value, block=True)
    sm = setup_sm_mock(mocker)
    sm["carStateSP"].speedLimit = 20.
    sm["liveMapDataSP"].speedLimit = 10.
    planner = LongitudinalPlannerSP(structs.CarParams(brand="tesla"), structs.CarParamsSP(), None)
    for resolver in (planner.resolver, planner.tesla_resolver):
      resolver.update(20., sm)
    pm = mocker.Mock()
    sm.all_checks.return_value = True
    planner.publish_longitudinal_plan_sp(sm, pm)
    plan = pm.send.call_args.args[1].longitudinalPlanSP
    assert plan.speedLimit.resolver.speedLimitFinalLast == 10.
    assert not plan.speedLimit.assist.enabled
    sm.__getitem__.side_effect = {"longitudinalPlanSP": plan}.__getitem__
    sm.seen = sm.valid = {"longitudinalPlanSP": True}
    sm.recv_time = {"longitudinalPlanSP": 10.}
    assert speed_limit_context(sm, 10., True) == (22., True)
    assert speed_limit_context(sm, 10., False) == (0., False)
    assert speed_limit_context(sm, 20., True) == (0., False)

  def test_tesla_drops_old_target_when_source_changes(self, mocker):
    params = Params()
    params.put("TeslaSpeedLimitPolicy", int(Policy.car_state_only), block=True)
    resolver = SpeedLimitResolver("Tesla")
    sm = setup_sm_mock(mocker)
    sm["carStateSP"].speedLimit = 20.
    sm["liveMapDataSP"].speedLimitValid = False
    resolver.update(20., sm)
    assert resolver.speed_limit_final_last == 20.
    params.put("TeslaSpeedLimitPolicy", int(Policy.map_data_only), block=True)
    resolver.update(20., sm)
    assert not resolver.speed_limit_last_valid
    assert resolver.speed_limit_final_last == 0.

  @parameterized.expand(list(Policy), names=["policy"])
  def test_initial_state(self, resolver_class, policy):
    resolver = resolver_class()
    resolver.policy = policy
    for source in ALL_SOURCES:
      if source in resolver.limit_solutions:
        assert resolver.limit_solutions[source] == 0.
        assert resolver.distance_solutions[source] == 0.

  @parametrized_policies
  def test_resolver(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the resolver
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.speed_limit == source_speed_limit
    assert resolver.source == ALL_SOURCES[function_key]

  def test_resolver_combined(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.combined
    sm_mock = setup_sm_mock(mocker)
    socket_to_source = {'carStateSP': SpeedLimitSource.car, 'liveMapDataSP': SpeedLimitSource.map}
    minimum_key, minimum_speed_limit = min(
      ((key, sm_mock[key].speedLimit) for key in
       socket_to_source.keys()), key=lambda x: x[1])

    # Assert the resolver
    resolver.update(minimum_speed_limit, sm_mock)
    assert resolver.speed_limit == minimum_speed_limit
    assert resolver.source == socket_to_source[minimum_key]

  @parametrized_policies
  def test_parser(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the parsing
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.limit_solutions[ALL_SOURCES[function_key]] == source_speed_limit
    assert resolver.distance_solutions[ALL_SOURCES[function_key]] == 0.

  @parameterized.expand(list(Policy), names=["policy"])
  def test_resolve_interaction_in_update(self, resolver_class, policy, mocker):
    v_ego = 50
    resolver = resolver_class()
    resolver.policy = policy

    sm_mock = setup_sm_mock(mocker)
    resolver.update(v_ego, sm_mock)

    # After resolution
    assert resolver.speed_limit is not None
    assert resolver.distance is not None
    assert resolver.source is not None

  @parameterized.expand(list(Policy), names=["policy"])
  def test_old_map_data_ignored(self, resolver_class, policy, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = mocker.MagicMock()
    sm_mock['gpsLocation'].unixTimestampMillis = (time.monotonic() - 2 * LIMIT_MAX_MAP_DATA_AGE) * 1e3
    resolver._get_from_map_data(sm_mock)
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    assert resolver.distance_solutions[SpeedLimitSource.map] == 0.


class NavSM(dict):
  """navStateSP road attributes from the phone, plus a liveMapDataSP fallback of 80 km/h."""
  def __init__(self, kph=60, ahead_kph=0, ahead_m=0xFFFF, age_ms=200, recv_age_s=0.1, **flags):
    from types import SimpleNamespace
    super().__init__()
    road = SimpleNamespace(speedLimitKph=kph, speedLimitAheadKph=ahead_kph, speedLimitAheadDistanceM=ahead_m, ageMs=age_ms)
    self["navStateSP"] = SimpleNamespace(phoneLocationOk=True, routeOk=True, hasRoadAttributes=True, roadAttributes=road)
    for k, v in flags.items():
      setattr(self["navStateSP"], k, v)
    self["liveMapDataSP"] = SimpleNamespace(speedLimit=80 / 3.6, speedLimitValid=True, speedLimitAhead=0., speedLimitAheadValid=False,
                                            speedLimitAheadDistance=0.)
    self["gpsLocation"] = self["gpsLocationExternal"] = SimpleNamespace(unixTimestampMillis=time.monotonic() * 1e3)
    self["carStateSP"] = SimpleNamespace(speedLimit=0.)
    self.valid = {"navStateSP": True}
    self.recv_time = {"navStateSP": time.monotonic() - recv_age_s}


def map_limit(sm, v_ego=20.):
  resolver = SpeedLimitResolver()
  resolver.policy = Policy.map_data_only
  resolver.update(v_ego, sm)
  return resolver


def test_nav_state_current_limit_wins_over_live_map_data():
  resolver = map_limit(NavSM(60))
  assert resolver.speed_limit == 60 * CV.KPH_TO_MS and resolver.source == SpeedLimitSource.map


@pytest.mark.parametrize("sm", [NavSM(0), NavSM(254), NavSM(251), NavSM(60, recv_age_s=3.5), NavSM(60, age_ms=3001),
                                NavSM(60, hasRoadAttributes=False), NavSM(60, phoneLocationOk=False), NavSM(0, ahead_kph=40)],
                         ids=["unknown", "no_limit", "out_of_range", "stale", "old_attributes", "no_attributes", "no_location",
                              "ahead_without_distance"])
def test_nav_state_falls_back_to_live_map_data(sm):
  assert map_limit(sm).speed_limit == pytest.approx(80 / 3.6)


def test_nav_state_absent_or_invalid_falls_back():
  sm = NavSM(60)
  sm.valid["navStateSP"] = False
  assert map_limit(sm).speed_limit == pytest.approx(80 / 3.6)
  sm.valid = {}
  assert map_limit(sm).speed_limit == pytest.approx(80 / 3.6)


def test_nav_state_limit_ahead_dead_reckoned():
  # 20 m/s toward 40 km/h at 50 m: inside the 1 m/s^2 adapt distance; 0.2 s + 0.1 s old -> ~6 m travelled.
  resolver = map_limit(NavSM(60, ahead_kph=40, ahead_m=50))
  assert resolver.speed_limit == pytest.approx(40 * CV.KPH_TO_MS)
  assert resolver.distance == pytest.approx(44., abs=0.5)
  # Far ahead: keep the current limit.
  assert map_limit(NavSM(60, ahead_kph=40, ahead_m=1000)).speed_limit == pytest.approx(60 * CV.KPH_TO_MS)


def test_nav_state_ahead_only_keeps_live_map_current_limit():
  # The phone knows only the next limit: the current one still comes from liveMapDataSP.
  assert map_limit(NavSM(0, ahead_kph=40, ahead_m=1000)).speed_limit == pytest.approx(80 / 3.6)
  resolver = map_limit(NavSM(0, ahead_kph=40, ahead_m=50))
  assert resolver.speed_limit == pytest.approx(40 * CV.KPH_TO_MS) and resolver.distance == pytest.approx(44., abs=0.5)


def test_nav_state_limit_ahead_needs_a_route():
  assert map_limit(NavSM(60, ahead_kph=40, ahead_m=50, routeOk=False)).speed_limit == pytest.approx(60 * CV.KPH_TO_MS)
  assert map_limit(NavSM(0, ahead_kph=40, ahead_m=50, routeOk=False)).speed_limit == pytest.approx(80 / 3.6)
