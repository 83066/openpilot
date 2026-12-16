import os
import tempfile
import unittest

from opendbc.sunnypilot.car.tesla import map_speed_limit as msl
from openpilot.system.hardware.p4_ch import GPS_MOTION_ADDRESS, decode
from openpilot.system.hardware.p4_ch_logger import publish_map_limit

S = 1_000_000_000


class TestMapLimit(unittest.TestCase):
  def test_decode_drive_frames(self):
    # 0x2F8 frames from the 2026-12-14 drive, one per road segment
    for hexdata, kph in (("07a42a0000de0a1f", 50), ("0694026206de061f", 30), ("05e1368923de0c1f", 60)):
      values = decode(GPS_MOTION_ADDRESS, bytes.fromhex(hexdata)).values
      self.assertEqual(msl.limit_kph(values), kph)

  def test_invalid(self):
    for values in ({"UI_mppSpeedLimit": 0}, {"UI_mppSpeedLimit": 155}, {"UI_mppSpeedLimit": 50, "UI_gpsNmeaMIA": 1}, {}):
      self.assertEqual(msl.limit_kph(values), 0)
    self.assertAlmostEqual(msl.limit_kph({"UI_mppSpeedLimit": 45, "UI_mapSpeedLimitUnits": 0, "UI_gpsNmeaMIA": 0}), 72.4)

  def test_writer_reader(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "lim")
      w, r = msl.Writer(path), msl.Reader(path, poll_ns=0)
      self.assertEqual(r.get(10*S), 0)  # no file: fall back
      w.update(60, 10*S)
      self.assertEqual(r.get(11*S), 60)
      self.assertEqual(r.get(10*S + msl.MAX_AGE_NS + 1), 0)  # expire by source age
      w.update(0, 14*S)  # map says no limit: fall back at once
      self.assertEqual(r.get(14*S), 0)
      w.update(30, 15*S)
      self.assertEqual(r.get(15*S), 30)
      with open(path, "w") as f:
        f.write("garbage")
      self.assertEqual(r.get(15*S), 0)

  def test_reader_polls_lazily(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "lim")
      w, r = msl.Writer(path), msl.Reader(path, poll_ns=S)
      w.update(50, 0)
      self.assertEqual(r.get(0), 50)
      w.update(60, S//2)
      self.assertEqual(r.get(S//2), 50)  # cached until the next poll
      self.assertEqual(r.get(S), 60)

  def test_writer_throttles(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "lim")
      w = msl.Writer(path)
      w.update(50, 0)
      os.remove(path)
      w.update(50, S//2)  # same value within 1 s: no write
      self.assertFalse(os.path.exists(path))
      w.update(60, S//2)  # change: written at once
      self.assertTrue(os.path.exists(path))

  def test_mia_bit_and_fused_conflict(self):
    for bit, expected in ((54, 50), (53, 0)):
      d = (int.from_bytes(bytes.fromhex("07a42a0000de0a1f"), "little") | (1 << bit)).to_bytes(8, "little")
      self.assertEqual(msl.limit_kph(decode(GPS_MOTION_ADDRESS, d).values), expected)
    for fused, mapped, selected in [(50, 60, 50), (50, 30, 30), (0, 60, 60), (50, 0, 50)]:
      self.assertEqual(msl.select_kph(fused, mapped), selected)

  def road(self, t, match=1, road=1):
    return dict(id="0x238", stamp_ns=t, values=dict(UI_gpsRoadMatch=match, UI_roadClass=road, UI_controlledAccess=0))

  def speed(self, t, value=60):
    return dict(id="0x2f8", stamp_ns=t, values=dict(UI_mppSpeedLimit=value, UI_mapSpeedLimitUnits=1, UI_gpsNmeaMIA=0))

  def test_logger_requires_two_matched_observations(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "lim")
      w, r = msl.Writer(path), msl.Reader(path, poll_ns=0)
      for t, frames, expected in [
        (S, [self.speed(S)], 0),
        (2*S, [self.road(2*S), self.speed(2*S), self.speed(2*S)], 0),
        (3*S, [self.road(3*S), self.speed(3*S)], 60),
        (4*S, [self.road(4*S), self.speed(4*S, 30)], 60),
        (5*S, [self.road(5*S), self.speed(5*S, 30)], 30),
        (6*S, [self.road(6*S, 0)], 0),
      ]:
        publish_map_limit(w, frames, t)
        self.assertEqual(r.get(t), expected)

  def test_source_expiry_reset_and_road_change(self):
    for invalid in (dict(boot=8), self.road(4*S, road=2), self.speed(S), dict(id="0x238", error="checksum")):
      m = msl.MatchedLimit()
      for f in (self.road(S), self.speed(S), self.road(2*S), self.speed(2*S)):
        value = m.observe(f, f["stamp_ns"])
      self.assertEqual(value, (60, 2*S))
      self.assertEqual(m.observe(self.road(3*S), 3*S), (60, 2*S))
      self.assertEqual(m.observe(invalid, 4*S)[0], 0)
      self.assertEqual(m.observe(self.speed(4*S), 4*S)[0], 0)

  def test_no_spike_between_lower_limits(self):
    m = msl.MatchedLimit()
    selected = []
    for i, kph in enumerate((30, 30, 20, 20, 60, 60), 1):
      m.observe(self.road(i*S), i*S)
      value, _ = m.observe(self.speed(i*S, kph), i*S)
      selected.append(msl.select_kph(50, value))
    self.assertEqual(selected, [50, 30, 30, 20, 20, 50])

  def test_transition_is_bounded_and_cannot_survive_loss_of_match(self):
    for lost in (False, True):
      m = msl.MatchedLimit()
      for t in (S, 2*S):
        m.observe(self.road(t), t)
        m.observe(self.speed(t, 30), t)
      self.assertEqual(m.observe(self.road(3*S, road=2), 3*S)[0], 30)
      self.assertEqual(m.observe(self.speed(3*S, 20), 3*S)[0], 30)
      if lost:
        self.assertEqual(m.observe(self.road(4*S, match=0), 4*S)[0], 0)
      else:
        m.observe(self.road(4*S, road=2), 4*S)
        m.observe(self.speed(4*S, 40), 4*S)
        self.assertEqual(m.observe(self.road(5*S, road=2), 5*S)[0], 0)
