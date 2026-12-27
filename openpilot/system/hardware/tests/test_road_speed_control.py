import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.selfdrive.car.tesla_road_speed import RoadSpeed
from openpilot.system.hardware import road_speed_control as road


class Inputs(dict):
  def all_checks(self, services):
    return all(self.valid[s] for s in services)

  def update(self, timeout):
    pass


class TestRoadControl(unittest.TestCase):
  def setUp(self):
    self.now = 10**10
    self.cfg = dict(road.DEFAULTS, enabled=True, sync=True, mode=2, source=0, maximum=80, style=2)
    self.cs = NS(vEgo=14., canValid=True, brakePressed=False, gasPressed=False, cruiseState=NS(enabled=True))
    self.cc = NS(enabled=True, longActive=True, cruiseControl=NS(cancel=False), actuators=NS(accel=0.))
    self.sm = Inputs(carControl=self.cc, gpsLocation=NS(hasFix=False, horizontalAccuracy=0.), liveMapDataSP=NS())
    self.sm["pandaStates"] = [NS(safetyModel="tesla", safetyParam=1, teslaWheelConfigured=True, safetyTxBlocked=0,
                                 teslaCapabilitiesKnown=True, teslaLongConfigured=True, powerSaveEnabled=False,
                                 faultStatus="none", hardfaultReset=False, nmiReset=False,
                                 controlsAllowedLongitudinal=True, safetyRxChecksInvalid=False, heartbeatLost=False)]
    self.sm["longitudinalPlanSP"] = NS(roadSpeedCeilingKph=130., aTarget=0., vTarget=50./3.6)
    self.sm.valid = dict.fromkeys(self.sm, True)
    self.ctrl = RoadSpeed.__new__(RoadSpeed)
    self.ctrl.has_bus = True
    self.ctrl.maps, self.ctrl.gps, self.ctrl.sync = self.sm, "gpsLocation", True
    self.ctrl.next_map = self.ctrl.last_tx = 0
    self.ctrl.reset()

  def tick(self, limit=80, speed=50, tick=0, lateral=False, control=True, confirm=None, stock=None):
    self.now += 100_000_000
    self.sm.logMonoTime = dict.fromkeys(self.sm, self.now)
    if getattr(self, "follow_planner", True):
      self.sm["longitudinalPlanSP"].vTarget = speed / 3.6
    self.cs.vCruise = self.cs.vCruiseCluster = speed
    self.cs.cruiseState.speed = speed / 3.6
    self.ctrl.settings = self.cfg, {"ns": self.now, "token": confirm}, self.now
    frames = [(646, bytes([0, 32, speed if stock is None else stock, 1, 0, 0, 0, 0]), 0), (923, bytes([0, limit//5, 0, 0, 0, 0, 0, 0]), 2),
              (962, bytes([1, 0, 0, tick, 0, 0, 0, 0]), 1)]
    sends = [(0x2B9, bytes([0, 64, 0, 0, 0, 0, 0, 0]), 0)] if control else []
    with patch("time.monotonic_ns", return_value=self.now):
      cap = self.ctrl.update([(self.now, frames)], self.cs, self.sm, lateral)
      self.ctrl.append_tick(sends, self.cs, self.cc)
    return cap, [d[3] for a, d, b in sends if a == 962 and b == 1]

  def test_status_without_chassis_speed(self):
    self.tick()
    with (patch.object(road, "config", return_value=self.cfg),
          patch.object(road, "write") as write):
      for i in range(12):
        with patch("time.monotonic_ns", return_value=self.now + i * 100_000_000):
          self.ctrl.refresh()
      self.assertEqual(write.call_count, 12)
      self.assertTrue(all("p4" not in call.args[1] for call in write.call_args_list))

  def test_feedback_and_timeout(self):
    for _ in range(10):
      self.assertEqual(self.tick(100), (50, []))
    self.assertEqual(self.tick(100), (80, [1]))
    for _ in range(4):
      self.assertEqual(self.tick(100, 51), (80, []))
    self.assertEqual(self.tick(100, 51), (80, [1]))
    for _ in range(18):
      self.assertEqual(self.tick(100, 51)[1], [])
    self.assertTrue(self.ctrl.sync_fault)
    self.assertEqual(self.ctrl.row["state"], "blocked")
    self.assertEqual(self.ctrl.cap, 51.)  # first step acknowledged, second timed out

  def test_timeout_and_late_feedback_preserve_lower_caps(self):
    for i in range(20):
      cap, ticks = self.tick(40, 80)
      self.assertEqual(ticks, [63] if i == 5 else [])
    self.assertTrue(self.ctrl.sync_fault)
    self.assertEqual(self.tick(40, 79), (40., []))
    for _ in range(8):
      cap, ticks = self.tick(30, 79)
      self.assertFalse(ticks)
    self.assertEqual(cap, 30.)
    for _ in range(15):
      self.assertEqual(self.tick(70, 79), (30., []))
    self.assertEqual(self.tick(70, 78, 63), (30., []))
    self.assertEqual(self.ctrl.row["state"], "manual")
    self.cc.enabled = False
    self.tick()
    self.assertFalse(self.ctrl.sync_fault)

  def test_wrong_direction_feedback_cannot_lift_limit(self):
    for _ in range(6):
      self.tick(40, 80)
    self.assertEqual(self.tick(40, 81), (40., []))
    self.assertTrue(self.ctrl.sync_fault)

  def test_down_and_manual(self):
    self.cfg["mode"] = 1
    for _ in range(5):
      self.tick(40)
    self.assertEqual(self.tick(40), (40, [63]))
    self.assertEqual(self.tick(40, 51, 1), (40, []))
    self.assertEqual(self.ctrl.row["state"], "manual")

  def test_confirm(self):
    self.cfg["mode"] = 3
    for _ in range(15):
      self.assertEqual(self.tick(confirm="old"), (50, []))
    self.assertEqual(self.tick(confirm=self.ctrl.row["token"]), (80, [1]))

  def test_guards(self):
    for guard in ("lateral", "gas", "brake", "cancel", "sync", "inactive", "stock", "stale", "decel"):
      with self.subTest(guard=guard):
        self.ctrl.reset()
        self.cs.gasPressed, self.cs.brakePressed = guard == "gas", guard == "brake"
        self.cc.cruiseControl.cancel = guard == "cancel"
        self.cc.longActive = guard != "inactive"
        self.cc.actuators.accel = -1 if guard == "decel" else 0
        self.sm.valid["carControl"] = guard != "stale"
        self.cfg["sync"] = guard != "sync"
        for _ in range(20):
          self.assertFalse(self.tick(lateral=guard == "lateral", control=guard != "stock")[1])

  def test_no_panda_no_wheel_still_limits(self):
    ps = self.sm["pandaStates"][0]
    for state in ("bus", "firmware", "offline", "locked"):
      with self.subTest(state=state):
        self.ctrl.reset()
        self.ctrl.has_bus = state != "bus"
        ps.teslaWheelConfigured = state != "firmware"
        self.sm.valid["pandaStates"] = state != "offline"
        ps.controlsAllowedLongitudinal = state != "locked"
        for _ in range(12):
          cap, ticks = self.tick(40, 80)
          self.assertFalse(ticks)
        self.assertEqual(cap, 40)
        self.assertEqual(self.ctrl.row["sync_state"], state)

  def test_up_requires_fresh_planner_and_panda(self):
    for ceiling in (40., float("nan"), 130.):
      self.sm["longitudinalPlanSP"].roadSpeedCeilingKph = ceiling
      self.sm.valid["longitudinalPlanSP"] = ceiling != 130.
      for _ in range(15):
        self.assertFalse(self.tick()[1])
      self.assertEqual(self.ctrl.row["sync_state"], "limited")
    self.sm.valid["longitudinalPlanSP"] = True
    self.assertEqual(self.tick()[1], [1])
    self.tick()
    self.assertEqual(self.ctrl.row["sync_state"], "pending")
    self.sm["pandaStates"][0].safetyTxBlocked += 1
    self.assertEqual(self.tick(), (50., []))
    self.assertEqual(self.ctrl.row["sync_state"], "fault")

  def test_short_notice(self):
    row = {"preview_ready": True, "effective_limit": 30, "state": "ahead", "source": "ahead", "conflict": False, "ahead": 30, "target": 30, "speed_kph": 130., "distance": 450.}
    self.assertTrue(road.short_notice(row, True, self.cfg))
    for change in ({"distance": 900.}, {"conflict": True}, {"preview_ready": False}, {"speed_kph": 30.}):
      self.assertFalse(road.short_notice(row | change, True, self.cfg))
    msg = dict(row, ns=self.now, warning=True)
    self.assertEqual(road.warning_limit(msg, self.now), 30)
    self.assertIsNone(road.warning_limit(msg, self.now + 400_000_001))

  def test_p4_disconnect_and_reconnect_do_not_change_control(self):
    def replay(connected):
      ctrl = TestRoadControl()
      ctrl.setUp()
      ctrl.ctrl.settings = ctrl.cfg, {}, ctrl.now
      seen, trace = [], []
      with (patch.object(road, "config", return_value=ctrl.cfg), patch.object(road, "write") as write,
            patch.object(road, "read") as read):
        for i in range(60):
          sample = {"ns": ctrl.now, "map_kph": 120} if connected and (i < 10 or i >= 35) else {}
          read.return_value = sample
          with patch("time.monotonic_ns", return_value=ctrl.now):
            ctrl.ctrl.refresh()
          if write.called:
            seen.append("p4" in write.call_args.args[1])
          cap, ticks = ctrl.tick(40 if i < 25 else 80, speed=50 if i <= 5 else 49)
          trace.append((cap, ticks, ctrl.ctrl.row["sync_state"]))
      return trace, seen

    without, absent = replay(False)
    reconnect, seen = replay(True)
    self.assertFalse(any(absent))
    self.assertTrue(seen and not any(seen))
    self.assertEqual(without, reconnect)
    self.assertEqual(without[5][:2], (40, [63]))

  def test_panda_firmware_matrix(self):
    for field, value, state in (("teslaCapabilitiesKnown", False, "unknown"), ("teslaLongConfigured", False, "no_long"),
                                ("safetyParam", 0, "mode"), ("safetyModel", "noOutput", "mode"),
                                ("faultStatus", "faultTemp", "locked"), ("powerSaveEnabled", True, "locked"),
                                ("nmiReset", True, "locked"), ("hardfaultReset", True, "locked")):
      with self.subTest(field=field), patch.object(self.sm["pandaStates"][0], field, value):
        self.ctrl.reset()
        for _ in range(15):
          self.assertFalse(self.tick()[1])
        self.assertEqual(self.ctrl.row["sync_state"], state)

  def test_losing_capability_with_pending_tick_blocks_retry(self):
    for _ in range(11):
      self.tick()
    self.assertIsNotNone(self.ctrl.pending)
    self.sm["pandaStates"][0].teslaCapabilitiesKnown = False
    self.tick()
    self.sm["pandaStates"][0].teslaCapabilitiesKnown = True
    for _ in range(15):
      self.assertFalse(self.tick()[1])
    self.assertTrue(self.ctrl.sync_fault)

  def test_hold_across_temporary_inhibits(self):
    self.tick()
    self.tick(speed=51, tick=1)
    for latch in ("brake", "lateral", "standby", "cancel", "lost"):
      self.cs.brakePressed = latch == "brake"
      self.cc.longActive = latch != "standby"
      self.cc.cruiseControl.cancel = latch == "cancel"
      self.tick(limit=0 if latch == "lost" else 80, speed=51, lateral=latch == "lateral")
      self.assertTrue(self.ctrl.policy.manual)
    for _ in range(20):
      self.assertEqual(self.tick(speed=51), (50., []))
    self.assertEqual(self.ctrl.row["state"], "manual")

  def test_split_feedback_recovers_without_retry(self):
    for _ in range(11):
      self.tick()
    for _ in range(3):
      self.assertFalse(self.tick(speed=51, stock=50)[1])
      self.assertEqual(self.ctrl.feedback_status, "partial")
    self.assertFalse(self.tick(speed=51)[1])
    self.assertEqual(self.ctrl.feedback_status, "recovered")
    self.assertFalse(self.ctrl.sync_fault or self.ctrl.policy.manual)

  def test_split_feedback_timeout_never_retransmits(self):
    for _ in range(11):
      self.tick()
    for _ in range(15):
      self.assertFalse(self.tick(speed=51, stock=50)[1])
    self.assertEqual(self.ctrl.feedback_status, "timeout")
    for _ in range(30):
      self.assertFalse(self.tick(speed=51)[1])
    self.assertTrue(self.ctrl.sync_fault)

  def test_engage_sync_waits_for_braking_to_end(self):
    self.cfg = dict(road.DEFAULTS, enabled=True, offset=5)
    self.ctrl.reset()
    self.cc.actuators.accel = -0.1
    for _ in range(11):
      self.assertFalse(self.tick(limit=80, speed=50)[1])
    self.cc.actuators.accel = 0.
    self.assertEqual(self.tick(limit=80, speed=50), (85, [1]))

  def test_no_persistent_sla_override(self):
    from unittest.mock import MagicMock
    params = MagicMock()
    with patch("openpilot.cereal.messaging.SubMaster"), patch.object(road, "config", return_value=self.cfg), \
         patch("openpilot.selfdrive.controls.lib.tesla_custom_config.set_level") as set_level:
      for mode in (0, 1, 2, 3):
        params.get.return_value = mode
        RoadSpeed(NS(flags=0), params)
    set_level.assert_not_called()
    params.put.assert_not_called()

  def test_manual_ceiling_without_p4(self):
    self.cfg.update(source=3, maximum=130, offset=10)
    for _ in range(20):
      self.tick(40, 50)
    for speed in range(55, 91, 5):
      self.assertEqual(self.tick(40, speed, 1), (50, []))
    for _ in range(5):
      self.assertEqual(self.tick(40, 90), (50, []))
    speed = 90
    for _ in range(230):
      cap, ticks = self.tick(40, speed)
      self.assertEqual(cap, 50.)
      if ticks:
        self.assertEqual(ticks, [63])
        speed -= 1
      self.assertGreaterEqual(speed, 50)
    self.assertEqual(speed, 50)
    for _ in range(20):
      self.assertEqual(self.tick(40, 45, 63), (45., []))

  def test_manual_ceiling_unknown_panda_without_p4(self):
    self.cfg.update(source=3, maximum=130, offset=10)
    self.sm['pandaStates'][0].teslaCapabilitiesKnown = False
    for i in range(40):
      self.tick(40, 50)
    for i in range(40):
      self.assertEqual(self.tick(40, 90, int(i == 0)), (50., []))
