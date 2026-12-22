import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.system.hardware import road_speed_control as r
from openpilot.system.hardware.p4_shadow import Shadow


class TestSpeedPolicy(unittest.TestCase):
  def setUp(self):
    self.now = 10**10
    self.cfg = dict(r.DEFAULTS, enabled=True)
    self.target = r.SpeedPolicy()

  def tick(self, car=80, mapped=80, setting=50, n=1, **kw):
    for _ in range(n):
      self.now += 200_000_000
      result = self.target.step(self.now, self.cfg, car, mapped, 20., setting, **kw)
    return result

  def test_sources(self):
    self.assertEqual([r.resolve(i, 60, 40)[0] for i in range(4)], [60, 40, None, 60])
    self.assertEqual([r.resolve(i, None, 40)[0] for i in range(4)], [40, 40, None, None])
    self.assertEqual(r.resolve(2, 60, 60), (60, "both"))

  def test_confirm_is_target_bound(self):
    self.assertEqual(self.tick(n=5)["target"], 50)
    token = self.tick()["token"]
    self.assertTrue(token)
    self.assertEqual(self.tick(70, 70, n=6, confirm=token)["state"], "waiting")
    self.assertEqual(self.tick(confirm=self.tick(70, 70)["token"], car=70, mapped=70)["target"], 70)

  def test_mode_and_ceiling(self):
    self.cfg["mode"] = 2
    self.assertEqual(self.tick(120, 120, n=6)["target"], 80)
    self.assertEqual(self.tick(40, 40, n=4)["target"], 40)
    self.cfg["mode"] = 1
    self.assertEqual(self.tick(n=8)["target"], 40)  # switching to down-only cannot raise the previous cap
    self.target = r.SpeedPolicy()
    self.assertEqual(self.tick(n=8)["target"], 50)
    self.assertEqual(self.tick(30, 30, n=4)["target"], 30)
    self.cfg["mode"] = 0
    self.assertIsNone(self.tick()["target"])
    self.cfg["enabled"] = False
    self.assertEqual(self.tick()["state"], "off")

  def test_invalid_and_conflicting(self):
    self.cfg["mode"] = 2
    self.assertEqual(self.tick(80, 40, n=10)["state"], "conflict")
    self.assertEqual(self.tick(None, None)["state"], "missing")
    self.assertEqual(self.tick(n=5)["target"], 50)
    self.assertEqual(self.tick(None, None)["target"], 50)
    self.assertEqual(self.tick(n=5)["target"], 50)
    self.assertIsNone(self.tick(setting=None)["target"])

  def test_confirm_lost_after_gap(self):
    token = self.tick(n=6)["token"]
    self.now += 10**9
    self.assertEqual(self.tick(n=6, confirm=token)["state"], "waiting")

  def test_manual(self):
    self.tick()
    paused = self.tick(setting=45)
    self.assertEqual(paused["state"], "manual")
    self.assertEqual(self.tick(setting=45, n=8)["target"], 45)
    self.assertEqual(self.tick(setting=45, confirm=paused["token"])["state"], "stable")
    self.assertEqual(self.tick(setting=45, n=6)["state"], "waiting")

  def test_approach(self):
    self.assertEqual(self.tick(setting=80, ahead=40, distance=200)["target"], 80)
    self.assertEqual(self.tick(setting=80, n=4, ahead=40, distance=90)["target"], 40)
    self.assertEqual(self.tick(setting=80, n=6)["state"], "waiting")
    self.cfg["source"] = 3
    row = self.tick(setting=80, ahead=40, distance=20, n=8)
    self.assertEqual((row["target"], row["state"]), (40, "waiting"))
    self.target = r.SpeedPolicy()
    self.assertEqual(self.tick(setting=80, ahead=40, distance=20, n=8)["target"], 80)

  def test_can(self):
    can = r.TeslaCAN()
    def observe(code, units=1):
      self.now += 100_000_000
      frames = [NS(src=0, address=646, dat=bytes([0, 0, 0, units, 0, 0, 0, 0])),
                NS(src=2, address=923, dat=bytes([0, code, 0, 0, 0, 0, 0, 0]))]
      can.observe(NS(can=frames, valid=True, logMonoTime=self.now))
      return can.value(self.now)
    self.assertEqual(observe(12), 60)
    self.assertIsNone(can.value(self.now+500_000_001))
    self.assertIsNone(observe(31))
    self.assertEqual(observe(10, 0), 80)

  def test_map_clock(self):
    class Messages(dict):
      pass
    sm = Messages(carState=NS(canValid=True, vEgo=20., brakePressed=False, gasPressed=False, vCruise=50),
                  carControl=NS(longActive=True), gpsLocation=NS(horizontalAccuracy=0, hasFix=True, unixTimestampMillis=100000),
                  liveMapDataSP=NS(speedLimitValid=True, speedLimit=20., speedLimitAheadValid=True,
                                   speedLimitAhead=10., speedLimitAheadDistance=80.))
    sm.valid = dict.fromkeys(sm, True)
    sm.logMonoTime = dict.fromkeys(sm, self.now)
    sm.logMonoTime["liveMapDataSP"] -= 10**9
    with patch.object(r.time, "time", return_value=100):
      def sample():
        return r.sample(sm, "gpsLocation", self.now, r.TeslaCAN(), self.target, self.cfg)
      self.assertEqual(sample()["distance"], 60)
      self.assertEqual(sample()["map"], 72)
      sm["gpsLocation"].unixTimestampMillis = 90000
      self.assertIsNone(sample()["map"])
      sm["gpsLocation"].unixTimestampMillis = 100000
      sm.logMonoTime["liveMapDataSP"] -= 2*10**9
      self.assertIsNone(sample()["map"])

  def test_chassis(self):
    shadow = Shadow()
    self.assertIsNone(r.p4_review(shadow, self.now)["map_kph"])
    frames = [{"id":"0x238", "values":{"UI_gpsRoadMatch":1}}, {"id":"0x309", "values":{"accuracy":2}},
              {"id":"0x2f8", "values":{"UI_gpsNmeaMIA":0, "UI_mapSpeedLimitUnits":1, "UI_mppSpeedLimit":60}},
              {"id":"0x5d9", "mux":4, "values":{"leadTargetDx":12, "secondLeadTargetDx":25}}]
    shadow.chassis(self.now, frames)
    row = r.p4_review(shadow, self.now)
    self.assertEqual(row["map_kph"], 60)
    self.assertEqual(row["fields"]["secondLeadTargetDx"], 25)
    self.assertIsNone(r.p4_review(shadow, self.now+2*10**9)["map_kph"])
    shadow.reset_ch()
    self.assertFalse(r.p4_review(shadow, self.now)["fields"])

  def test_files(self):
    with tempfile.TemporaryDirectory() as d, patch.object(r, "CONFIG", Path(d)/"cfg.json"), patch.object(r, "STATUS", Path(d)/"data.json"):
      r.write(r.CONFIG, {"mode": 90, "enabled": "true", "maximum": 90})
      self.assertEqual(r.config(), dict(r.DEFAULTS, maximum=90))
      r.write(r.STATUS, {"ns": self.now})
      self.assertTrue(r.status(self.now))
      self.assertFalse(r.status(self.now+2*10**9))

  def test_p4_is_diagnostic_only(self):
    with (tempfile.TemporaryDirectory() as d, patch.object(r, "STATUS", Path(d)/"data.json"),
          patch.object(r, "SHADOW_STATUS", Path(d)/"shadow.json"), patch.object(r, "P4", Path(d)/"ch.json")):
      now = r.time.monotonic_ns()
      shadow = Shadow()
      signals = {"0x238": {"UI_gpsRoadMatch": 1, "UI_roadClass": 2}, "0x239": {"DAS_virtualLaneWidth": 3.5},
                 "0x247": {"laneChangeState": 3}, "0x24a": {"DAS_plannerState": 1}, "0x309": {"accuracy": 3},
                 "0x2f8": {"UI_gpsNmeaMIA": 0, "UI_mapSpeedLimitUnits": 1, "UI_mppSpeedLimit": 40},
                 "0x5d9": {"mux": 4, "leadTargetDx": 12, "secondLeadTargetDx": 24}}
      shadow.chassis(now, [{"id": k, "values": v} for k, v in signals.items()])
      row = self.tick(n=6)
      r.write(r.STATUS, {"ns": now, "state": "off"})
      r.publish_p4(shadow, now)
      self.assertFalse(r.P4.exists())
      r.write(r.SHADOW_STATUS, {"ns": now, "state": "running"})
      r.publish_p4(shadow, now)
      self.assertTrue(r.P4.exists())
      r.P4.unlink()
      r.SHADOW_STATUS.unlink()
      r.write(r.STATUS, {"ns": now, "state": "waiting"})
      r.publish_p4(shadow, now)
      now = r.time.monotonic_ns()
      data = r.p4_sample(now, row)
      self.assertEqual(data["comparison"], "disagree")
      self.assertEqual(set(data["rx_age_ms"]), set(signals))
      self.assertEqual(row["proposed"], 80)
      self.assertEqual(row["target"], 50)
      self.assertIsNone(r.p4_sample(now+400_000_000, row))

  def test_ignores_bad_can_and_unrelated_bus(self):
    can = r.TeslaCAN()
    for valid, bus, dat in [(False, 2, bytes(8)), (True, 1, bytes(8)), (True, 2, bytes(2))]:
      can.observe(NS(can=[NS(src=bus, address=923, dat=dat)], valid=valid, logMonoTime=self.now))
      self.assertEqual(can.limit_ns, 0)

  def test_log_paths(self):
    with tempfile.TemporaryDirectory() as d, patch.object(r, "ROOT", Path(d)):
      with self.assertRaises(ValueError):
        r.segment("../invalid")
      with patch("shutil.disk_usage", return_value=NS(free=3*1024**3)):
        with r.segment("0001--abc") as out:
          out.write("test")
        self.assertEqual(Path(out.name).read_text(), "test")

  def test_frozen_source_cannot_confirm(self):
    self.cfg["mode"] = 2
    self.assertEqual(self.tick(None, 80, setting=45, map_ns=self.now, n=9)["target"], 45)
    self.assertEqual(self.tick(None, 80, setting=45)["target"], 80)
    self.assertEqual(self.tick(None, None, setting=45)["target"], 45)
    self.cfg["source"] = 2
    self.assertEqual(self.tick(setting=45, map_ns=self.now, n=8)["target"], 45)
    self.assertEqual(self.tick(setting=45)["target"], 80)
    self.assertEqual(self.tick(80, 60, setting=45)["target"], 45)

  def test_stale_confirmation_and_manual_override(self):
    token = self.tick(n=6)["token"]
    self.tick(setting=None)
    self.assertEqual(self.tick(confirm=token)["state"], "stable")
    self.cfg["mode"] = 2
    self.assertEqual(self.tick(setting=45)["state"], "manual")
    self.tick(setting=None)
    self.now += 2_000_000_000
    row = self.tick(setting=45, n=12)
    self.assertEqual((row["state"], row["target"]), ("manual", 45))

  def test_gap_and_source_loss_do_not_remove_a_lower_cap(self):
    self.assertEqual(self.tick(40, 40, 80, 5)["target"], 40)
    self.now += 800_000_000
    self.assertEqual(self.tick(40, 40, 80)["target"], 40)
    self.assertEqual(self.tick(None, None, 80)["target"], 40)
    self.tick(setting=None)
    self.assertEqual(self.tick(80, 80, 80, 6)["state"], "waiting")

  def test_conflict_allows_lowering_but_not_raising(self):
    self.cfg["mode"] = 2
    self.assertEqual(self.tick(40, 80, 60, 6)["target"], 40)
    self.assertEqual(self.tick(80, 40, 60, 8)["target"], 40)
    self.assertEqual(self.tick(80, 80, 60, 6)["target"], 80)
    self.assertEqual(self.tick(80, 40, 60)["target"], 40)

  def test_wheel_requires_idle_and_matching_cluster_feedback(self):
    can = r.TeslaCAN()
    def scroll(tick, cluster, bus=1):
      stamp = self.now + 200_000_000
      frame = NS(src=bus, address=0x3c2, dat=bytes([1, 0, 0, tick & 63, 0, 0, 0, 0]))
      can.observe(NS(logMonoTime=stamp, can=[frame], valid=True))
      return self.tick(setting=cluster, wheel=self.target.observe_wheel(stamp, can, cluster))
    scroll(0, 50)
    self.assertIsNone(scroll(1, 50, 2)["wheel"])
    self.assertEqual(scroll(1, 51)["state"], "manual")
    self.assertIsNone(scroll(1, 51)["wheel"])
    scroll(0, 51)
    self.assertEqual(scroll(-1, 50)["wheel"], "resume")
    scroll(0, 50)
    scroll(1, 51)
    scroll(0, 51)
    row = scroll(-1, 52)
    self.assertEqual((row["state"], row["wheel"]), ("manual", "opposite"))
    scroll(0, 52)
    scroll(1, 52)
    self.now += 1_300_000_000
    row = scroll(0, 52)
    self.assertEqual((row["state"], row["wheel"]), ("manual", "unconfirmed"))

  def test_preview_stays_applied_during_deceleration(self):
    self.cfg["mode"] = 2
    self.assertEqual(self.tick(80, 80, 80, 6, ahead=40, distance=155)["target"], 40)
    for _ in range(10):
      self.now += 200_000_000
      row = self.target.step(self.now, self.cfg, 80, 80, 12., 80, 40, 90)
      self.assertEqual(row["target"], 40)

  def test_lost_limit_withdraws_increase_even_below_set_speed(self):
    self.cfg["mode"] = 2
    self.assertEqual(self.tick(40, 40, 90, 6)["target"], 40)
    self.assertEqual(self.tick(60, 60, 90, 6)["target"], 60)
    self.assertEqual(self.tick(None, None, 90)["target"], 40)

  def test_two_close_map_frames_do_not_prove_persistence(self):
    self.cfg["mode"] = 2
    self.tick(None, 80, 45)
    self.assertEqual(self.tick(None, 80, 45, 7, map_ns=self.now+100_000_000)["target"], 45)
    self.assertEqual(self.tick(None, 80, 45)["target"], 80)

  def test_late_notice_distinguished_from_normal_approach(self):
    for initial, late in [(600, True), (900, False)]:
      t = r.SpeedPolicy()
      for i, distance in enumerate([initial, initial-8, 200]):
        row = t.step(self.now+i*200_000_000, self.cfg, 130, 130, 130/3.6, 130, 30, distance)
        self.assertEqual(row["initial_margin_m"] < 0, late)

  def test_one_preview_warns_but_cannot_change_speed(self):
    for i in range(10):
      now = self.now + i * 100_000_000
      row = self.target.step(now, self.cfg, 130, 130, 130 / 3.6, 130, 30, 450 - 3.6 * i, map_ns=self.now)
      self.assertTrue(r.short_notice(row, True, self.cfg, i * .1))
      self.assertEqual(row["target"], 130)
      self.assertEqual(row["state"], "stable")
    self.assertFalse(r.short_notice(row, False, self.cfg))
    self.assertFalse(r.short_notice(row | {"conflict": True}, True, self.cfg))
