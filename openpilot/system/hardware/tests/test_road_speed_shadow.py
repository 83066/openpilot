import importlib.util
import json
import sys
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace as NS

from openpilot.cereal import messaging
from openpilot.system.hardware import road_speed_shadow as shadow
from openpilot.tools.road_speed_review import review, summarize


class Feeds(dict):
  pass


class TestRoadShadow(unittest.TestCase):
  def setUp(self):
    self.t = 100_000_000_000
    self.gps = "gpsLocation"
    self.sm = Feeds({s: getattr(messaging.new_message(s), s) for s in (*shadow.SERVICES, self.gps)})
    self.sm.valid = dict.fromkeys(self.sm, True)
    self.cs = self.sm["carState"]
    self.cs.gearShifter, self.cs.canValid, self.cs.vEgo = "drive", True, 30.
    gps = self.sm[self.gps]
    gps.hasFix, gps.unixTimestampMillis, gps.horizontalAccuracy = True, 1700000000000, 4.
    gps.bearingDeg, gps.bearingAccuracyDeg = 89., 2.
    data = self.sm["liveMapDataSP"]
    data.speedLimitValid, data.speedLimitAheadValid = True, True
    data.speedLimit, data.speedLimitAhead = 120/3.6, 60/3.6
    data.previewBearingValid, data.previewBearingDeg = True, 90.
    self.cam = shadow.Review(self.gps)
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch("time.time", return_value=1700000000.))
    self.enterContext(patch("time.time_ns", return_value=1700000000000000000))
    for name in ("CONFIG", "CONFIRM", "STATUS", "P4", "SHADOW_DISABLED", "SHADOW_STATUS"):
      self.enterContext(patch.object(shadow.road, name, self.root / name))
    self.enterContext(patch.object(shadow, "ROOT", self.root))

  def tick(self, i):
    now = self.t + 100_000_000 * i
    self.sm.logMonoTime = dict.fromkeys(self.sm, now)
    self.sm.logMonoTime["liveMapDataSP"] = self.t + i//10 * 10**9
    self.sm["liveMapDataSP"].speedLimitAheadDistance = 310 - 30 * (i//10)
    return self.cam.sample(self.sm, now)

  def test_manual_and_no_p4(self):
    rows = []
    for i in range(30):
      self.cs.aEgo = -.6 if i >= 15 else 0.
      rows.append(self.tick(i))
    self.assertEqual(rows[0]["shadow"], "waiting")
    self.assertEqual(rows[10]["shadow"], "slow")
    self.assertIsNone(rows[10]["p4_match"])
    self.assertIsNone(self.tick(29))
    report = summarize(rows)
    self.assertEqual(report["control_modes"], {"manual": 30})
    self.assertEqual(report["events"][0]["delta_s"], .5)
    self.assertEqual(list(self.root.iterdir()), [])
    self.assertNotIn("latitude", json.dumps(rows, allow_nan=False))

  def test_mixed_invalid_and_rejected(self):
    first = self.tick(0)
    self.sm["carControl"].longActive = True
    self.sm.valid["radarState"] = False
    row = self.tick(1)
    self.assertIsNone(row["leads"])
    self.assertEqual(summarize([first, row])["events"][0]["mode"], "mixed")
    self.sm[self.gps].bearingDeg = 270.
    self.assertEqual(self.tick(2)["map_status"], "divergent")
    self.sm.valid["carControl"] = False
    self.assertEqual(self.tick(3)["mode"], "unknown")
    self.cs.gearShifter = "park"
    self.assertIsNone(self.tick(4))

  def test_segments_and_loss(self):
    for i in (0, 10):
      with shadow.segment(self.root, "000000d1--0123456789", self.t + i) as f:
        f.write(json.dumps(self.tick(i)) + "\n")
        f.write('{"truncated":')
    report, = review(self.root)
    self.assertEqual((report["segments"], report["samples"], report["gaps_over_500ms"], report["bad_lines"]), (2, 2, 1, 2))
    with self.assertRaises(ValueError):
      shadow.segment(self.root, "../escape", self.t)
    with patch.object(shadow.shutil, "disk_usage", return_value=NS(free=0)), self.assertRaises(OSError):
      shadow.segment(self.root, "valid", self.t)

  def test_access_signal_not_speed(self):
    frame = NS(address=0x238, src=1, dat=bytes([16, 0, 0, 0, 32, 0, 0, 0]))
    self.cam.observe(NS(valid=True, logMonoTime=self.t, can=[frame]))
    self.cs.vEgo = 3.
    row = self.tick(0)
    self.assertEqual((row["access"], row["road_class"], row["road_source"]), (1, 2, "vehicle"))
    self.assertIsNone(self.tick(11)["access"])
    frame.dat = bytes(8)
    self.cam.observe(NS(valid=True, logMonoTime=self.t + 1200000000, can=[frame]))
    self.assertEqual(self.tick(12)["access"], 0)

  def test_menu_offroad_logging_and_stale_status(self):
    class Panel:
      def __init__(self):
        self._scroller = Mock()

    state = Mock()
    state.is_offroad.return_value = True
    state.params.get_bool.return_value = False
    def widget(*args, **kwargs):
      return Mock()

    modules = {
      "openpilot.selfdrive.ui.ui_state": NS(ui_state=state),
      "openpilot.system.ui.widgets.scroller": NS(NavScroller=Panel),
      "openpilot.selfdrive.ui.mici.widgets.button": NS(BigButton=widget, BigToggle=widget, BigMultiToggle=widget),
    }
    path = Path(__file__).resolve().parents[3] / "selfdrive/ui/sunnypilot/mici/layouts/road_speed.py"
    spec = importlib.util.spec_from_file_location("shadow_ui_test", path)
    layout = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
      spec.loader.exec_module(layout)
    self.enterContext(patch.object(layout.learning, "ROOT", self.root / "learning"))
    panel = layout.DrivingShadowLayout()
    panel.refresh()
    panel.learn_toggle.set_checked.assert_called_with(True)
    panel.save_learning(False)
    panel.refresh()
    panel.learn_toggle.set_checked.assert_called_with(False)
    panel.save_learning(True)
    panel.learn_toggle.set_checked.assert_called_with(True)
    panel.progress["city"].set_value.assert_called_with("等待样本")
    panel.toggle.set_checked.assert_called_with(True)
    panel.status.set_value.assert_called_with("已开启 · 等待行程")
    panel.save(False)
    panel = layout.DrivingShadowLayout()
    panel.refresh()
    panel.toggle.set_checked.assert_called_with(False)
    panel.save(True)
    state.params.get_bool.return_value = True
    panel.refresh()
    panel.status.set_value.assert_called_with("系统日志已关闭")
    state.params.get_bool.return_value = False
    state.is_offroad.return_value = False
    panel.save(False)
    panel.toggle.set_enabled.assert_called_with(False)
    panel.save_learning(False)
    panel.learn_toggle.set_enabled.assert_called_with(False)
    self.assertTrue(layout.learning.enabled())
    self.assertTrue(shadow.road.shadow_enabled())
    shadow.road.write(shadow.road.SHADOW_STATUS, {"ns": self.t, "last": self.t, "count": 23})
    with patch("time.monotonic_ns", return_value=self.t):
      panel.refresh()
      panel.status.set_value.assert_called_with("记录中 · 23 条")
    with patch("time.monotonic_ns", return_value=self.t + 3000000000):
      panel.refresh()
      panel.status.set_value.assert_called_with("未收到记录状态")

  def test_route_before_second_carparams_message(self):
    from opendbc.car.structs import CarParams

    gate = shadow.road.TeslaLogRoute()
    stale = NS(brand="tesla")
    params = Mock()
    for raw in (None, b"bad", CarParams.new_message().to_bytes()):
      params.get.return_value = raw
      self.assertFalse(gate(True, params, stale))
    params.get.return_value = CarParams.new_message(brand="tesla").to_bytes()
    params.get.reset_mock()
    for _ in range(100):
      self.assertTrue(gate(True, params, NS(brand="")))
    params.get.assert_called_once_with("CarParams")
    for brand, not_car in (("toyota", False), ("tesla", True)):
      self.assertFalse(gate(False, params, stale))
      params.get.return_value = CarParams.new_message(brand=brand, notCar=not_car).to_bytes()
      self.assertFalse(gate(True, params, stale))

  def test_default_on_and_persistent_opt_out(self):
    self.assertTrue(shadow.road.shadow_enabled())
    shadow.road.set_shadow_enabled(False)
    self.assertTrue(shadow.road.SHADOW_DISABLED.is_file())
    self.assertFalse(shadow.road.shadow_enabled())
    params = NS(get_bool=lambda _: False)
    bus = NS(SubMaster=lambda _: None, sub_sock=lambda _: None)
    shadow.run(params, bus, self.gps)
    self.assertFalse(shadow.road.SHADOW_STATUS.exists())
    shadow.road.set_shadow_enabled(True)
    self.assertTrue(shadow.road.shadow_enabled())
    self.assertFalse(shadow.road.CONFIG.exists())

  def test_record_route_rotation_and_stop(self):
    self.assertTrue(shadow.road.shadow_enabled())
    clock = [self.t]
    def update(_):
      self.sm.logMonoTime = dict.fromkeys(self.sm, clock[0])

    self.sm.update = update
    bus = NS(SubMaster=lambda _: self.sm, sub_sock=lambda topic: topic, recv_one_or_none=lambda _: None)
    params = NS(get=lambda _: b"city" if clock[0] < self.t + 61_000_000_000 else b"express",
                get_bool=lambda _: clock[0] >= self.t + 65_000_000_000)
    def step(_):
      clock[0] += 100_000_000

    with patch("time.monotonic_ns", side_effect=lambda: clock[0]), patch("time.sleep", side_effect=step):
      shadow.run(params, bus, self.gps)
    last = shadow.road.read(self.root / "speed_last.json")
    self.assertEqual((last["route"], last["count"]), ("express", 40))
    reports = list(review(self.root))
    self.assertEqual([(r["route"], r["samples"], r["segments"]) for r in reports], [("city", 610, 2), ("express", 40, 1)])
    self.assertFalse(shadow.road.CONFIG.exists() or shadow.road.STATUS.exists() or shadow.road.CONFIRM.exists())

  def test_pedal_and_signal_expiry(self):
    def observe(i, raw):
      frames = [NS(src=0, address=0x118, dat=bytes([0, 0, 0, 0, raw, 0, 0, 0])),
                NS(src=2, address=0x25D, dat=bytes([0, 0, 41, 1, 0, 0]))]
      self.cam.observe(NS(valid=True, logMonoTime=self.t+i*100000000, can=frames))
    observe(0, 125)
    row = self.tick(0)
    self.assertEqual((row["pedal_raw"], row["pedal_pct"]), (125, 50))
    row = self.tick(3)
    self.assertIsNone(row["pedal_pct"])
    self.assertIsNotNone(row["signal"])
    self.assertIsNone(self.tick(12)["signal"])
    observe(13, 255)
    self.assertIsNone(self.tick(13)["pedal_raw"])

  def test_follow_start_continuity(self):
    lead = self.sm["radarState"].leadOne
    lead.present, lead.radarTrackId, lead.dRel = True, 42, 6.
    rows = []
    for i in range(13):
      self.cs.vEgo = float(i >= 12)
      lead.vLead = float(i >= 7)
      rows.append(self.tick(i))
    def delay():
      return next(e["lead_start_delay_s"] for e in summarize(rows)["driving_events"] if e["kind"] == "start")
    self.assertEqual(delay(), .5)
    rows[9]["leads"][0]["id"] = 43
    self.assertIsNone(delay())
    del rows[8:11]
    self.assertFalse(any(e["kind"] == "start" for e in summarize(rows)["driving_events"]))

  def test_mixed_driving(self):
    cc = self.sm["carControl"]
    cc.latActive = cc.enabled = True
    self.cs.vEgo = 10.
    motion = self.sm["deviceMotion"]
    motion.sensorsOK = motion.angularVelocityDevice.valid = True
    motion.angularVelocityDevice.z = .12
    lead = self.sm["radarState"].leadOne
    lead.present, lead.radarTrackId, lead.dRel, lead.vLead = True, 2, 15., 10.
    rows = []
    for i in range(7):
      self.cs.gasPressed, self.cs.steeringPressed, self.cs.brakePressed = i == 0, i >= 1, i >= 5
      rows.append(self.tick(i))
    report = summarize(rows)
    self.assertEqual(report["driving"]["unknown/30-80/lat/op"]["curve_abs_ay_ms2"]["p50"], 1.2)
    self.assertEqual(report["driving"]["unknown/30-80/long/manual"]["steady_gap_s"]["p50"], 1.5)
    events = {e["kind"]: e for e in report["driving_events"]}
    self.assertIn("steering_input", events)
    self.assertEqual(events["brake"]["lift_to_brake_s"], .4)
    motion.sensorsOK = False
    self.assertIsNone(self.tick(7)["yaw"])
    for row in rows:
      row["leads"][0].update(id=-1, prob=.95)
    group = summarize(rows)["driving"]["unknown/30-80/long/manual"]
    self.assertNotIn("steady_gap_s", group)
    self.assertEqual(group["vision_gap_s"]["p50"], 1.5)
