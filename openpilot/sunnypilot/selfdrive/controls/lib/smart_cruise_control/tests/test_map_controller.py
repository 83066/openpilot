"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import platform
from pathlib import Path
from unittest.mock import Mock

import pytest

from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_controller import SmartCruiseControlMap
from openpilot.common.test import OpenpilotTestCase

MAP_TARGET_EIGHT_POINTS_FIXTURE = Path(__file__).parents[6] / "selfdrive/bigmodeld/tests/fixtures/map_target_eight_points.json"
MAP_TARGET_PROFILE_FIXTURE = Path(__file__).parents[6] / "selfdrive/bigmodeld/tests/fixtures/map_target_profile.json"

MapState = VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.MapState


class TestSmartCruiseControlMap(OpenpilotTestCase):

  def setup_method(self):
    self.params = Params()
    self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params
    self.reset_params()
    self.now_ns = 10_000_000_000
    self.scc_m = SmartCruiseControlMap(clock=lambda: self.now_ns)

  def reset_params(self):
    self.params.put_bool("SmartCruiseControlMap", True, block=True)

    self.mem_params.put("NavMapTargetVelocities", "[]", block=True)
    self.mem_params.put("MapTargetVelocities", "[]", block=True)

  def test_initial_state(self):
    assert self.scc_m.state == VisionState.disabled
    assert not self.scc_m.is_active
    assert self.scc_m.output_v_target == V_CRUISE_UNSET
    assert self.scc_m.output_a_target == 0.

  def test_system_disabled(self):
    self.params.put_bool("SmartCruiseControlMap", False, block=True)
    self.scc_m.enabled = self.params.get_bool("SmartCruiseControlMap")

    for _ in range(int(10. / DT_MDL)):
      self.scc_m.update(True, False, 0., 0., 0.)
    assert self.scc_m.state == VisionState.disabled
    assert not self.scc_m.is_active

  def test_disabled(self):
    for _ in range(int(10. / DT_MDL)):
      self.scc_m.update(False, False, 0., 0., 0.)
    assert self.scc_m.state == VisionState.disabled

  def test_transition_disabled_to_enabled(self):
    for _ in range(int(10. / DT_MDL)):
      self.scc_m.update(True, False, 0., 0., 0.)
    assert self.scc_m.state == VisionState.enabled

  def test_moderate_curve(self):
    # Regression: `... / 2 * a` parsed as `(.../2)*a` instead of `.../(2*a)`,
    # making max_d ~11x too small so the moderate-curve branch never tripped.
    # v_ego=25, a_ego=0, tv=24: fixed max_d≈45m vs buggy ≈4m at a 40m waypoint.
    self.mem_params.put("NavMapTargetVelocities", json.dumps({
      "sample_time_ns": self.now_ns, "valid_until_ns": self.now_ns + 2_000_000_000,
      "points": [{"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 24.0}]}), block=True)

    self.scc_m.update(True, False, 25.0, 0.0, 30.0)

    self.assertAlmostEqual(self.scc_m.v_target, 24.0, delta=24.0 * 1e-6)

  def test_bigmodeld_map_target_writer_payload(self):
    # AU-8：读 C++ MapTargetWriter 的输出样例（test_bigmodeld.cc 的 test_map_target_eight_points_json
    # 断言 writer 输出与该文件逐字节相等）：velocity 是 m/s（target_speed_kph / 3.6），
    # 新 envelope 的距离为沿路线距离，时间为 C4 BOOTTIME。
    payload = MAP_TARGET_EIGHT_POINTS_FIXTURE.read_text()
    self.mem_params.put("NavMapTargetVelocities", payload, block=True)

    self.scc_m.update(True, False, 25.0, 0.0, 30.0)

    # 第 0 点是沿路线 0 m，目标速度最小 → 11.111 m/s
    self.assertAlmostEqual(self.scc_m.v_target, 11.111, delta=1e-3)
    # 状态机下一拍（v_cruise > v_target）才从 enabled 进 turning
    self.scc_m.update(True, False, 25.0, 0.0, 30.0)
    self.assertTrue(self.scc_m.is_active)

  def test_bigmodeld_curvature_profile_payload(self):
    # BGM1 v5: 10 m signed curvature profile produced by C++ MapTargetWriter (test_nav_outputs.cc)
    payload = MAP_TARGET_PROFILE_FIXTURE.read_text()
    self.mem_params.put("NavMapTargetVelocities", payload, block=True)
    self.scc_m.update(True, False, 25.0, 0.0, 30.0)
    # Peak |k| = 0.0125 /m -> sqrt(2.0 / 0.0125) = 12.649 m/s within braking horizon
    self.assertAlmostEqual(self.scc_m.v_target, (2.0 / 0.0125) ** 0.5, delta=1e-3)
    self.scc_m.update(True, False, 25.0, 0.0, 30.0)
    self.assertTrue(self.scc_m.is_active)

  def test_bigmodeld_empty_map_target_velocities(self):
    # 无效 CURVE / 断链时 bigmodeld 写 "[]"：SCC-map 没有候选，不会保持旧目标
    self.mem_params.put("NavMapTargetVelocities", "[]", block=True)

    self.scc_m.update(True, False, 25.0, 0.0, 30.0)

    self.assertFalse(self.scc_m.is_active)
    self.assertEqual(self.scc_m.v_target, 0.0)  # 无目标立即清零

  def test_bigmodeld_missing_map_params(self):
    # 缺 key（首次上路 / mem Params 被清）：目标清零，不抛异常
    self.mem_params.remove("NavMapTargetVelocities")

    self.scc_m.update(True, False, 25.0, 0.0, 30.0)

    self.assertFalse(self.scc_m.is_active)
    self.assertEqual(self.scc_m.v_target, 0.0)


def test_phone_distance_without_car_gps(distance_env):
  controller, params, _ = distance_env
  write_snapshot(params)
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 24.


def test_distance_decreases_between_two_hz_snapshots(distance_env):
  controller, params, now = distance_env
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 80, "velocity": 24}])
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 100.
  now[0] += 500_000_000
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 24.


@pytest.fixture
def distance_env(tmp_path, monkeypatch):
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import map_controller as module
  params = Params(str(tmp_path / "params"))
  params.put_bool("SmartCruiseControlMap", True, block=True)
  monkeypatch.setattr(module, "Params", lambda *args: params)
  now = [10_000_000_000]
  controller = SmartCruiseControlMap(clock=lambda: now[0])
  return controller, params, now


def write_snapshot(params, sample_ns=10_000_000_000, valid_until_ns=12_000_000_000, points=None):
  params.put("NavMapTargetVelocities", json.dumps({"sample_time_ns": sample_ns, "valid_until_ns": valid_until_ns,
    "points": points if points is not None else [
      {"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 24}]}), block=True)


def test_transmission_delay_compensates_along_route_distance(distance_env):
  controller, params, now = distance_env
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 80, "velocity": 24}])
  now[0] += 500_000_000
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 24.


def test_front_curve_is_not_truncated_by_geographic_nearest_point(distance_env):
  controller, params, _ = distance_env
  write_snapshot(params, points=[
    {"latitude": 38., "longitude": -122., "distance_m": 40, "velocity": 24},
    {"latitude": 37.422, "longitude": -122.084, "distance_m": 300, "velocity": 10}])
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 24.


@pytest.mark.parametrize("v_ego,motion_valid", [(float("nan"), True), (float("inf"), True), (-1., True), (25., False)])
def test_invalid_motion_clears_held_target(distance_env, v_ego, motion_valid):
  controller, params, now = distance_env
  write_snapshot(params)
  for _ in range(2):
    controller.update(True, False, 25., 0., 30.)
  assert controller.is_active
  now[0] += 50_000_000
  controller.update(True, False, v_ego, 0., 30., motion_valid=motion_valid)
  assert controller.v_target == 0 and not controller.is_active
  assert controller.output_v_target == V_CRUISE_UNSET


def test_expiry_clears_target_without_stickiness(distance_env):
  controller, params, now = distance_env
  write_snapshot(params)
  controller.update(True, False, 25., 0., 30.)
  now[0] = 12_000_000_001
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0 and controller.target_lat == 0 and not controller.is_active


def test_duplicate_snapshot_cannot_extend_original_deadline(distance_env):
  controller, params, now = distance_env
  write_snapshot(params, valid_until_ns=10_500_000_000)
  controller.update(True, False, 25., 0., 30.)
  now[0] += 600_000_000
  write_snapshot(params, valid_until_ns=12_000_000_000)
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0


def test_cached_snapshot_keeps_original_payload_and_enforces_expiry(distance_env, monkeypatch):
  controller, params, now = distance_env
  loads = Mock(wraps=json.loads)
  monkeypatch.setattr(json, "loads", loads)
  write_snapshot(params, valid_until_ns=10_500_000_000)
  controller.update(True, False, 25., 0., 30.)

  write_snapshot(params, valid_until_ns=12_000_000_000)
  for _ in range(2):
    now[0] += 50_000_000
    controller.update(True, False, 25., 0., 30.)
  assert controller.travelled_m == 2.5 and controller.v_target == 24.
  assert controller.read_targets(now[0])["valid_until_ns"] == 12_000_000_000
  assert loads.call_count == 2

  now[0] = 10_500_000_001
  controller.update(True, False, 25., 0., 30.)
  assert controller.snapshot is None and controller.v_target == 0
  assert controller.read_targets(now[0])["valid_until_ns"] == 12_000_000_000
  now[0] = 12_000_000_001
  assert controller.read_targets(now[0]) is None


def test_out_of_order_snapshot_clears_target(distance_env):
  controller, params, now = distance_env
  write_snapshot(params)
  controller.update(True, False, 25., 0., 30.)
  now[0] += 50_000_000
  write_snapshot(params, sample_ns=9_900_000_000, valid_until_ns=11_900_000_000)
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0


def test_clock_backwards_clears_target(distance_env):
  controller, params, now = distance_env
  write_snapshot(params)
  now[0] += 100_000_000
  controller.update(True, False, 25., 0., 30.)
  now[0] -= 50_000_000
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0


@pytest.mark.parametrize("payload", ["{", "null", "true", "[{}]", "{}", '"oops"',
  '{"sample_time_ns":0,"valid_until_ns":12000000000,"points":[]}',
  '{"sample_time_ns":true,"valid_until_ns":12000000000,"points":[]}',
  '{"sample_time_ns":10000000001,"valid_until_ns":12000000000,"points":[]}',
  '{"sample_time_ns":10000000000,"valid_until_ns":12000000001,"points":[]}'])
def test_malformed_envelope_clears_without_throwing(distance_env, payload):
  controller, params, _ = distance_env
  write_snapshot(params)
  controller.update(True, False, 25., 0., 30.)
  params.put("NavMapTargetVelocities", payload, block=True)
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0


@pytest.mark.parametrize("field,value", [("latitude", 91), ("longitude", -181), ("distance_m", -1),
  ("distance_m", 601), ("velocity", 0), ("velocity", -1), ("velocity", "24"),
  ("velocity", float("nan")), ("distance_m", True), ("latitude", None)])
def test_invalid_point_clears_without_throwing(distance_env, field, value):
  controller, params, _ = distance_env
  point = {"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 24}
  point[field] = value
  write_snapshot(params, points=[point])
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0


@pytest.mark.parametrize("distances", [[50, 40], list(range(9))])
def test_unsorted_or_too_many_points_rejected(distance_env, distances):
  controller, params, _ = distance_env
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": d, "velocity": 24}
                                 for d in distances])
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0


def test_same_target_hold_speed_reduction_deletion_and_override(distance_env):
  controller, params, now = distance_env
  point = {"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 24}
  write_snapshot(params, points=[point])
  for _ in range(2):
    controller.update(True, False, 25., 0., 30.)
  assert controller.is_active
  now[0] += 100_000_000
  point["distance_m"] = 300
  write_snapshot(params, sample_ns=now[0], points=[point])
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 24  # 同坐标同速度仍在列表中，保持已有减速目标。
  controller.update(True, True, 25., 0., 30.)
  assert controller.state == MapState.overriding and not controller.is_active
  now[0] += 100_000_000
  point.update(distance_m=40, velocity=23)
  write_snapshot(params, sample_ns=now[0], points=[point])
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 23 and controller.is_active
  params.put("NavMapTargetVelocities", "[]", block=True)
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0 and not controller.is_active


@pytest.mark.parametrize("car_valid,gear,expected", [(False, "drive", 0), (True, "reverse", 0), (True, "drive", 24)])
def test_control_adapter_rejects_invalid_or_reverse_car_state(distance_env, monkeypatch, car_valid, gear, expected):
  from types import SimpleNamespace
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import map_controller as module
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl

  _, params, now = distance_env
  monkeypatch.setattr(module.time, "monotonic_ns", lambda: now[0])
  monkeypatch.setattr(module.time, "CLOCK_BOOTTIME", 7, raising=False)
  monkeypatch.setattr(module.time, "clock_gettime_ns", lambda clock_id: now[0])
  write_snapshot(params)

  class VehicleFeed(dict):
    def all_checks(self, service_list):
      assert service_list == ['carState']
      return car_valid

  feed = VehicleFeed(carState=SimpleNamespace(gearShifter=gear),
                     modelV2=SimpleNamespace(orientationRate=SimpleNamespace(z=[0.01]), velocity=SimpleNamespace(x=[25.])),
                     controlsState=SimpleNamespace(curvature=0.))
  control = SmartCruiseControl()
  control.update(feed, True, False, 25., 0., 30.)
  assert control.map.v_target == expected


def test_deeply_nested_json_does_not_escape_control_loop(distance_env):
  controller, params, _ = distance_env
  params.put("NavMapTargetVelocities", "[" * 10000 + "]" * 10000, block=True)
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 0


def test_new_snapshot_resets_travelled_distance(distance_env):
  controller, params, now = distance_env
  write_snapshot(params)
  controller.update(True, False, 25., 0., 30.)
  now[0] += 500_000_000
  controller.update(True, False, 25., 0., 30.)
  write_snapshot(params, sample_ns=now[0], points=[
    {"latitude": 37.423, "longitude": -122.084, "distance_m": 75, "velocity": 24}])
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 100.


def test_stopped_interval_does_not_accumulate_forward_distance(distance_env):
  controller, params, now = distance_env
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 90, "velocity": 24}])
  controller.update(True, False, 25., 0., 30.)
  now[0] += 500_000_000
  controller.update(True, False, 0., 0., 30.)
  now[0] += 500_000_000
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 100.  # 只前进 12.5 m，不能按最后车速将整个 1 s 都算成 25 m。


def test_linux_consumer_uses_boottime(distance_env, monkeypatch):
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import map_controller as module
  _, params, now = distance_env
  calls = []
  monkeypatch.setattr(module.platform, "system", lambda: "Linux")
  monkeypatch.setattr(module.time, "CLOCK_BOOTTIME", 7, raising=False)

  def boottime_ns(clock_id):
    calls.append(clock_id)
    return now[0]

  monkeypatch.setattr(module.time, "clock_gettime_ns", boottime_ns)
  controller = SmartCruiseControlMap()
  write_snapshot(params)
  controller.update(True, False, 25., 0., 30.)
  assert controller.v_target == 24. and calls == [7]


# ---- source priority: phone nav (NavMapTargetVelocities) first, OSM/mapd (MapTargetVelocities + GPS) fallback ----
CAR = (37.4000, -122.1000)
OSM_NEAR = 0.00036  # ≈40 m north of CAR: inside the braking distance for 25 -> 24 m/s
OSM_FAR = 0.002     # ≈222 m: not yet


def gps_feed(lat=CAR[0], lon=CAR[1], has_fix=True):
  from types import SimpleNamespace
  return {"gpsLocation": SimpleNamespace(hasFix=has_fix, latitude=lat, longitude=lon)}


def write_osm(params, points):
  params.put("MapTargetVelocities", json.dumps([{"latitude": lat, "longitude": lon, "velocity": v} for lat, lon, v in points]),
             block=True)


def test_phone_nav_takes_priority_over_osm(distance_env):
  controller, params, _ = distance_env
  write_snapshot(params)                                          # phone: 24 m/s at 40 m
  write_osm(params, [(CAR[0] + OSM_NEAR, CAR[1], 10.)])            # OSM: 10 m/s at ~40 m
  controller.update(gps_feed(), True, False, 25., 0., 30.)
  assert controller.v_target == 24.


@pytest.mark.parametrize("nav", ["absent", "empty", "expired"])
def test_osm_fallback_when_phone_nav_unavailable(distance_env, nav):
  controller, params, now = distance_env
  if nav == "empty":
    params.put("NavMapTargetVelocities", "[]", block=True)
  elif nav == "expired":
    write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 10}])
    now[0] = 12_000_000_001
  write_osm(params, [(CAR[0] - OSM_NEAR, CAR[1], 5.), (CAR[0], CAR[1], 30.), (CAR[0] + OSM_NEAR, CAR[1], 24.)])
  for _ in range(2):
    controller.update(gps_feed(), True, False, 25., 0., 30.)
  assert controller.v_target == 24.  # the 5 m/s point is behind the nearest point: ignored
  assert controller.is_active and controller.output_v_target == 24.
  # mapd clears its targets -> no stale hold
  params.put("MapTargetVelocities", "[]", block=True)
  controller.update(gps_feed(), True, False, 25., 0., 30.)
  assert controller.v_target == 0 and not controller.is_active


def test_osm_far_point_waits_until_in_range(distance_env):
  controller, params, _ = distance_env
  write_osm(params, [(CAR[0], CAR[1], 30.), (CAR[0] + OSM_FAR, CAR[1], 24.)])
  controller.update(gps_feed(), True, False, 25., 0., 30.)
  assert controller.v_target == 100.
  controller.update(gps_feed(lat=CAR[0] + OSM_FAR - OSM_NEAR), True, False, 25., 0., 30.)
  assert controller.v_target == 24.


def test_osm_gps_sources(distance_env):
  controller, params, _ = distance_env
  write_osm(params, [(CAR[0], CAR[1], 30.), (CAR[0] + OSM_NEAR, CAR[1], 24.)])
  controller.update(True, False, 25., 0., 30.)                    # legacy call, no GPS anywhere
  assert controller.v_target == 0
  controller.update(gps_feed(has_fix=False), True, False, 25., 0., 30.)
  assert controller.v_target == 0                                 # no fix and no LastGPSPosition
  controller.update(True, False, 25., 0., 30., sm=gps_feed())     # keyword sm
  assert controller.v_target == 24.
  controller.update({}, True, False, 25., 0., 30.)                # sm without the GPS service, no LastGPSPosition
  assert controller.v_target == 0
  params.put("LastGPSPosition", json.dumps({"latitude": CAR[0], "longitude": CAR[1]}).encode(), block=True)
  controller.update(True, False, 25., 0., 30.)                    # mapd's LastGPSPosition when sm is absent
  assert controller.v_target == 24.
  controller.update({}, True, False, 25., 0., 30.)                # ... or lacks the GPS service
  assert controller.v_target == 24.


@pytest.mark.parametrize("payload", ["{", "{}", "[{}]", '[{"latitude": 37.4, "longitude": -122.1, "velocity": 0}]',
                                     '[{"latitude": 91, "longitude": -122.1, "velocity": 20}]', "[" * 10000 + "]" * 10000])
def test_malformed_osm_targets_clear_without_throwing(distance_env, payload):
  controller, params, _ = distance_env
  params.put("MapTargetVelocities", payload, block=True)
  controller.update(gps_feed(), True, False, 25., 0., 30.)
  assert controller.v_target == 0


def write_profile(params, curvatures, sample_ns=10_000_000_000, offset=0.):
  params.put("NavMapTargetVelocities", json.dumps({"sample_time_ns": sample_ns, "valid_until_ns": sample_ns + 2_000_000_000,
                                                   "spacing_m": 10, "first_offset_m": offset, "curvatures": curvatures}), block=True)


def test_short_intersection_curvature_peak_is_kept(distance_env):
  # xlink's 20-30 m heading-change curvature spans two or three 10 m samples at a real 90 degree junction.
  controller, params, _ = distance_env
  write_profile(params, [0, 0, 0, 0.05, 0.05, 0, 0, 0])
  controller.update(True, False, 15., 0., 30.)
  assert controller.v_target == pytest.approx((2 / 0.05) ** 0.5)


@pytest.mark.parametrize("profile", [[0, 0, 0, 0.05, 0, 0, 0, 0], [0.05, 0, 0, 0], [0, 0, 0, -0.05], [0, 0.05, 0, -0.05, 0]])
def test_isolated_curvature_sample_is_a_polyline_artifact(distance_env, profile):
  controller, params, _ = distance_env
  write_profile(params, profile)
  controller.update(True, False, 15., 0., 30.)
  assert controller.v_target == 0


def test_curvature_target_held_until_passed(distance_env):
  # Curvature points have no coordinates; slowing below tv before the curve must not release the target.
  controller, params, now = distance_env
  write_profile(params, [0, 0, 0, 0, 0.05, 0.05, 0, 0])
  tv = (2 / 0.05) ** 0.5
  controller.update(True, False, 15., 0., 30.)
  assert controller.v_target == pytest.approx(tv)
  for _ in range(5):  # 6 m/s, 0.5 s per step: 15 m of the 40 m
    now[0] += 500_000_000
    write_profile(params, [0, 0, 0, 0, 0.05, 0.05, 0, 0], sample_ns=now[0], offset=-6. * (now[0] - 10_000_000_000) / 1e9)
    controller.update(True, False, 6., 0., 30.)
    assert controller.v_target == pytest.approx(tv)
  for _ in range(6):  # past the curve point
    now[0] += 1_000_000_000
    write_profile(params, [0, 0, 0, 0, 0.05, 0.05, 0, 0], sample_ns=now[0], offset=-6. * (now[0] - 10_000_000_000) / 1e9)
    controller.update(True, False, 6., 0., 30.)
  assert controller.v_target == 0  # nothing curved left ahead


class NavSM(dict):
  def __init__(self, maneuver=15, distance=100, **flags):
    from types import SimpleNamespace
    super().__init__()
    self.valid, self.logMonoTime, self.frame = {"navStateSP": True}, {"navStateSP": 0}, 0
    self["navStateSP"] = SimpleNamespace(frameIndex=0, phoneLocationOk=True, routeOk=True, rerouting=False, hasNavState=True,
                                         navState=SimpleNamespace(onRoute=True, maneuverType=maneuver, distanceToManeuverM=distance,
                                                                  ageMs=0),
                                         hasRoadAttributes=False, roadAttributes=SimpleNamespace(roadClass=255, ramp=False))
    for k, v in flags.items():
      setattr(self["navStateSP"], k, v)

  def tick(self, distance=None):
    self.frame += 1
    self.logMonoTime["navStateSP"] = self.frame
    self["navStateSP"].frameIndex = self.frame
    if distance is not None:
      self["navStateSP"].navState.distanceToManeuverM = distance
    return self


@pytest.mark.parametrize("maneuver,kph", [(15, 20), (10, 16), (14, 13), (11, 13), (12, 13), (13, 13)])
def test_nav_junction_turn_slowdown(distance_env, maneuver, kph):
  controller, _, _ = distance_env
  controller.update(NavSM(maneuver, 100).tick(), True, False, 15., 0., 30.)
  assert controller.v_target == pytest.approx(kph / 3.6)


@pytest.mark.parametrize("case", ["far", "straight", "past", "offroute", "rerouting", "no_location", "invalid"])
def test_nav_junction_ignored(distance_env, case):
  controller, _, _ = distance_env
  sm = {"far": NavSM(15, 181), "straight": NavSM(8, 100), "past": NavSM(15, 0), "offroute": NavSM(15, 100),
        "rerouting": NavSM(15, 100, rerouting=True), "no_location": NavSM(15, 100, phoneLocationOk=False),
        "invalid": NavSM(15, 100)}[case]
  if case == "offroute":
    sm["navStateSP"].navState.onRoute = False
  if case == "invalid":
    sm.valid["navStateSP"] = False
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  assert controller.v_target == 0


def test_nav_junction_dead_reckons_through_dropout(distance_env):
  controller, _, now = distance_env
  sm = NavSM(15, 100)
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  assert controller.v_target == pytest.approx(20 / 3.6)
  for _ in range(25):  # 2.5 s without a new navStateSP sample, slowing below the turn speed
    now[0] += 100_000_000
    controller.update(sm, True, False, 5., 0., 30.)
    assert controller.v_target == pytest.approx(20 / 3.6)
  for _ in range(6):  # 3 s without nav: released
    now[0] += 100_000_000
    controller.update(sm, True, False, 5., 0., 30.)
  assert controller.v_target == 0


def test_nav_junction_released_past_the_junction(distance_env):
  controller, _, now = distance_env
  sm = NavSM(15, 20)
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  assert controller.v_target == pytest.approx(20 / 3.6)
  for _ in range(4):  # 15 m/s, nav dropped: still turning 10 m past the junction after 2 s
    now[0] += 500_000_000
    controller.update(sm, True, False, 15., 0., 30.)
  assert controller.v_target == pytest.approx(20 / 3.6)
  now[0] += 500_000_000  # 17.5 m past it
  controller.update(sm, True, False, 15., 0., 30.)
  assert controller.v_target == 0


def test_nav_junction_merges_with_curve_targets(distance_env):
  controller, params, _ = distance_env
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 4}])
  controller.update(NavSM(15, 100).tick(), True, False, 15., 0., 30.)
  assert controller.v_target == 4  # the stricter curve wins
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 12}])
  controller.update(NavSM(15, 60).tick(), True, False, 15., 0., 30.)
  assert controller.v_target == pytest.approx(20 / 3.6)


def test_nav_junction_dead_reckons_between_repeated_phone_distances(distance_env):
  # navStateSP repeats each ~1 Hz phone distance at 20 Hz with a new frameIndex: that must not undo the dead reckoning.
  controller, _, now = distance_env
  sm = NavSM(15, 100)
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  for _ in range(20):
    now[0] += 50_000_000
    controller.update(sm.tick(), True, False, 15., 0., 30.)
  assert controller.junction[0] == pytest.approx(85.)
  now[0] += 50_000_000
  controller.update(sm.tick(distance=86), True, False, 15., 0., 30.)  # a new phone distance re-latches
  assert controller.junction[0] == pytest.approx(86.)


def test_nav_junction_hold_refreshed_by_repeated_samples(distance_env):
  # Stopped at the junction the phone distance stays put: fresh samples keep the latch, the distance is not re-read.
  controller, _, now = distance_env
  sm = NavSM(15, 30)
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  for _ in range(80):  # 4 s at 0 m/s
    now[0] += 50_000_000
    controller.update(sm.tick(), True, False, 0., 0., 30.)
  assert controller.junction is not None and controller.junction[0] == pytest.approx(30.)


@pytest.mark.parametrize("age_ms,expected", [(0, 100.), (1000, 85.), (1999, 70.015)])
def test_nav_junction_latch_compensates_phone_age(distance_env, age_ms, expected):
  controller, _, _ = distance_env
  sm = NavSM(15, 100)
  sm["navStateSP"].navState.ageMs = age_ms
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  assert controller.junction[0] == pytest.approx(expected)


@pytest.mark.parametrize("age_ms", [2000, 20_000, 0xFFFE, 0xFFFF])
def test_nav_junction_ignores_stale_or_unknown_phone_age(distance_env, age_ms):
  # A stale sample would dead-reckon a 100 m junction to 0 m (an instant 20 km/h target); 0xFFFF is unknown, not fresh.
  controller, _, _ = distance_env
  sm = NavSM(15, 100)
  sm["navStateSP"].navState.ageMs = age_ms
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  assert controller.junction is None and controller.v_target == 0


def test_nav_junction_stale_sample_does_not_refresh_the_hold(distance_env):
  controller, _, now = distance_env
  sm = NavSM(15, 100)
  controller.update(sm.tick(), True, False, 15., 0., 30.)
  sm["navStateSP"].navState.ageMs = 0xFFFF
  for _ in range(31):  # 3.1 s of repeated samples with an unknown age: the latch expires like a dropout
    now[0] += 100_000_000
    controller.update(sm.tick(), True, False, 5., 0., 30.)
  assert controller.junction is None


@pytest.mark.parametrize("road_class,ramp,slows", [(0, False, False), (0, True, True), (1, False, True), (255, False, True)])
def test_nav_junction_suppressed_on_motorway_mainline(distance_env, road_class, ramp, slows):
  controller, _, _ = distance_env
  sm = NavSM(10, 100, hasRoadAttributes=True)
  sm["navStateSP"].roadAttributes.roadClass, sm["navStateSP"].roadAttributes.ramp = road_class, ramp
  controller.update(sm.tick(), True, False, 28., 0., 33.)
  assert controller.v_target == (pytest.approx(16 / 3.6) if slows else 0)


def r21_post_turn(distance_env, travel_s):
  """C3 R21 seg 7: a latched left junction 20 m ahead, crawled through at 5.626 m/s with a repeated phone distance."""
  controller, _, now = distance_env
  sm = NavSM(15, 20)
  controller.update(sm.tick(), True, False, 5.626, 0., 49.5 / 3.6)
  for _ in range(int(travel_s / 0.05)):
    now[0] += 50_000_000
    controller.update(sm.tick(), True, False, 5.626, 0., 49.5 / 3.6)
  return controller, sm, now


def test_nav_junction_released_when_nav_moves_on_after_the_turn(distance_env):
  # Out of the turn (~7 m past it) navStateSP switches to the next maneuver 1018 m away: release at once, not at -15 m.
  controller, sm, now = r21_post_turn(distance_env, 4.8)
  assert -15. < controller.junction[0] < 0. and controller.v_target == pytest.approx(20 / 3.6)
  sm["navStateSP"].navState.maneuverType = 10
  now[0] += 50_000_000
  controller.update(sm.tick(distance=1018), True, False, 5.626, 0., 49.5 / 3.6)
  assert controller.junction is None and controller.v_target == 0


@pytest.mark.parametrize("case", ["before", "dropout", "rerouting", "offroute", "same_turn_at_zero"])
def test_nav_junction_held_until_nav_confirms_the_turn_is_over(distance_env, case):
  # Still before the junction, or past it without a fresh valid on-route sample showing another maneuver: keep the turn speed.
  controller, sm, now = r21_post_turn(distance_env, 2.0 if case == "before" else 4.8)
  nav = sm["navStateSP"]
  if case == "same_turn_at_zero":
    nav.navState.distanceToManeuverM = 0
  else:
    nav.navState.maneuverType, nav.navState.distanceToManeuverM = 10, 1018
  nav.rerouting = case == "rerouting"
  nav.navState.onRoute = case != "offroute"
  now[0] += 50_000_000
  controller.update(sm if case == "dropout" else sm.tick(), True, False, 5.626, 0., 49.5 / 3.6)
  assert controller.junction is not None
  if case != "before":
    assert controller.v_target == pytest.approx(20 / 3.6)


@pytest.mark.parametrize("scc_map,nav_lane_change", [(False, True), (False, False), (True, True)])
def test_nav_lane_change_alone_runs_the_junction_slowdown_only(distance_env, scc_map, nav_lane_change):
  # sp-npu: nav-junction. SmartCruiseControlMap off + NavLaneChange on: navStateSP junction turns slow to 13-20 km/h, phone
  # and OSM curve speeds stay off (both off: disabled as before). The output keeps upstream's MIN_V floor.
  controller, params, _ = distance_env
  params.put_bool("SmartCruiseControlMap", scc_map, block=True)
  params.put_bool("NavLaneChange", nav_lane_change, block=True)
  controller.enabled = scc_map  # read at construction
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 3.}])  # a tight curve
  write_osm(params, [(CAR[0] + OSM_NEAR, CAR[1], 3.)])
  sm = NavSM(10, 100)
  for _ in range(3):  # the second update reads the params, the third turns
    controller.update(sm.tick(), True, False, 15., 0., 30.)
  if scc_map:
    assert controller.is_active and controller.v_target == 3.  # the curve still wins with SCC-map on
  elif nav_lane_change:
    assert controller.is_active and controller.v_target == pytest.approx(16 / 3.6)  # junction only, curves ignored
  else:
    assert controller.state == VisionState.disabled and not controller.is_active and controller.output_v_target == V_CRUISE_UNSET


def test_nav_lane_change_alone_ignores_curves_without_a_junction(distance_env):
  controller, params, _ = distance_env
  params.put_bool("SmartCruiseControlMap", False, block=True)
  params.put_bool("NavLaneChange", True, block=True)
  controller.enabled = False
  write_snapshot(params, points=[{"latitude": 37.422, "longitude": -122.084, "distance_m": 40, "velocity": 3.}])
  write_osm(params, [(CAR[0] + OSM_NEAR, CAR[1], 3.)])
  for _ in range(3):
    controller.update(gps_feed(), True, False, 15., 0., 30.)
  assert controller.state == VisionState.enabled and not controller.is_active and controller.v_target == 0
