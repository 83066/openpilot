import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.common.road_limits import MapLimitReader


class Inputs(dict):
  pass


class TestMapLimits(unittest.TestCase):
  def setUp(self):
    self.now = 80_000_000_000
    self.gps = NS(hasFix=True, horizontalAccuracy=4., unixTimestampMillis=1700000000000, bearingDeg=359., bearingAccuracyDeg=3.)
    self.map = NS(speedLimitValid=True, speedLimit=130/3.6, speedLimitAheadValid=True, speedLimitAhead=30/3.6,
                  speedLimitAheadDistance=500., previewBearingValid=True, previewBearingDeg=1.)
    self.sm = Inputs(gpsLocation=self.gps, liveMapDataSP=self.map)
    self.sm.logMonoTime = dict.fromkeys(self.sm, self.now)
    self.sm.valid = dict.fromkeys(self.sm, True)
    self.reader = MapLimitReader()

  def read(self):
    with patch("time.time", return_value=1700000000.):
      return self.reader.read(self.sm, "gpsLocation", 30., self.now)

  def test_fix_and_transport_age_separate(self):
    self.gps.unixTimestampMillis -= 2000
    self.sm.logMonoTime["liveMapDataSP"] -= 1_000_000_000
    self.assertEqual(self.read().distance, 470.)
    self.gps.unixTimestampMillis -= 2000
    self.assertEqual(self.read().status, "fix")
    self.gps.unixTimestampMillis += 5000
    self.assertEqual(self.read().status, "fix")
    self.gps.unixTimestampMillis -= 1000
    self.sm.logMonoTime["liveMapDataSP"] -= 1_000_000_001
    self.assertEqual(self.read().status, "map_stale")

  def test_geometry_and_jump(self):
    self.assertEqual(self.read().status, "aligned")
    self.now += 1_000_000_000
    self.assertFalse(self.read().confirmed)
    self.sm.logMonoTime["liveMapDataSP"] = self.now
    self.map.speedLimitAheadDistance = 470.
    self.assertTrue(self.read().confirmed)
    self.now += 1_000_000_000
    self.sm.logMonoTime["liveMapDataSP"] = self.now
    self.map.speedLimitAheadDistance = 220.
    self.assertEqual(self.read().status, "jump")
    for angle in (25., 90., 180.):
      self.map.previewBearingDeg = angle
      result = self.read()
      self.assertEqual(result.status, "divergent")
      self.assertEqual(result.ahead, 0.)
      self.assertEqual(result.current, self.map.speedLimit)
    self.gps.bearingAccuracyDeg = 180.
    self.assertEqual(self.read().status, "heading")

  def test_missing_invalid_fields(self):
    for obj, key, value in ((self.gps, "hasFix", False), (self.gps, "horizontalAccuracy", 25.),
                            (self.map, "speedLimit", float("nan")), (self.map, "speedLimitAheadDistance", float("inf"))):
      with patch.object(obj, key, value):
        self.assertFalse(self.read().ahead)

  def test_two_fixes_do_not_wait_a_third_map_period(self):
    self.assertFalse(self.read().confirmed)
    self.now += 200_000_000
    self.sm.logMonoTime["liveMapDataSP"] = self.now
    self.map.speedLimitAheadDistance -= 6.
    self.assertFalse(self.read().confirmed)
    self.now += 300_000_000
    self.assertTrue(self.read().confirmed)

  def test_both_consumers_share_distance_and_expiry(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy
    from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, SpeedLimitSource
    from openpilot.system.hardware import road_speed_control as road

    legacy = SpeedLimitResolver()
    legacy._gps_location_service = "gpsLocation"
    legacy.frame = 1
    legacy.policy = Policy.map_data_only
    self.sm["carStateSP"] = NS(speedLimit=0.)
    cs = NS(canValid=True, vCruise=130., vEgo=130 / 3.6, gasPressed=False, brakePressed=False)
    policy = road.SpeedPolicy()
    cfg = dict(road.DEFAULTS, enabled=True, mode=2, source=1)
    def frame():
      with patch("time.time", return_value=1700000000.), patch("time.monotonic_ns", return_value=self.now):
        legacy.update(cs.vEgo, self.sm)
        return road.sample(self.sm, "gpsLocation", self.now, road.TeslaCAN(), policy, cfg, live=(cs, True, True, {}))

    self.assertEqual(frame()["target"], 130)
    self.assertEqual(legacy.distance, 0.)
    # Run both controllers continuously while the map publishes at 1 Hz.
    for _ in range(9):
      self.now += 100_000_000
      self.assertEqual(frame()["target"], 130)
    self.now += 100_000_000
    self.sm.logMonoTime["liveMapDataSP"] = self.now
    self.map.speedLimitAheadDistance -= cs.vEgo
    self.now += 200_000_000
    row = frame()
    self.assertEqual(row["target"], 30)
    self.assertEqual(legacy.source, SpeedLimitSource.map)
    self.assertAlmostEqual(legacy.speed_limit * 3.6, 30.)
    self.assertAlmostEqual(legacy.distance, row["distance"], delta=.051)
    self.gps.unixTimestampMillis -= 30000
    self.assertIsNone(frame()["map"])
    self.assertFalse(legacy.speed_limit_valid or legacy.speed_limit_last_valid)


def test_reacquisition_rejects_repeated_fix_and_pre_outage_map():
  t = TestMapLimits()
  t.setUp()
  t.gps.hasFix = False
  assert t.read().status == "fix"
  t.gps.hasFix = True
  assert t.read().status == "recovering"
  t.now += 700_000_000
  t.sm.logMonoTime["gpsLocation"] = t.now
  assert t.read().status == "recovering"
  t.gps.unixTimestampMillis -= 1000
  assert t.read().status == "recovering"
  t.sm.logMonoTime["liveMapDataSP"] = t.now
  assert t.read().status == "recovering"
  t.gps.unixTimestampMillis += 1100
  with patch("time.time", return_value=1700000000.2):
    result = t.reader.read(t.sm, "gpsLocation", 30., t.now)
  assert result.status == "aligned" and not result.confirmed
