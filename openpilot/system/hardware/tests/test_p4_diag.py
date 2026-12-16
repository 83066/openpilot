import json
import unittest
from openpilot.system.hardware.p4_diag import HEADER, Tracker


class TestDiagnostics(unittest.TestCase):
  def setUp(self):
    self.t = Tracker()

  def pkt(self, seq, ms, frame=1, boot=1):
    d = dict(ok=True, ms=ms, seq=seq, boot=boot, tx_ms=ms)
    for side in ("front", "rear"):
      d.update({side+"_frames": frame, side+"_age_ms": 0, side+"_raw": [0,1,45,500,501,511]})
    return self.t.packet(HEADER.pack((ms+1)*1000000, 0, bytes(4)) + json.dumps(d).encode())

  def test_gap(self):
    self.pkt(0xffffffff, 0)
    self.assertEqual(self.pkt(0, 100)[-1]["gap"], 0)
    row = self.pkt(3, 400)[-1]
    self.assertEqual((row["gap"], row["gap_runs"], row["send_hz"]), (2, 1, 10))
    self.assertEqual(row["radar"]["front_valid"], [False,True,True,True,False,False])
    self.assertTrue(self.pkt(2, 410)[-1]["duplicate_or_late"])
    self.assertEqual(self.pkt(1, 500, boot=2)[-1]["gap"], 0)

  def test_expiration(self):
    self.pkt(1, 0)
    self.pkt(2, 400)
    self.assertFalse(self.pkt(3, 610)[-1]["fresh"]["front"])
    self.assertEqual(self.pkt(4, 700, 2)[0]["event"], "front_recovered")
    self.assertEqual(len(self.t.expire(1500000000)), 3)
    self.assertFalse(self.t.expire(1600000000))

  def test_invalid(self):
    with self.assertRaises(ValueError):
      self.t.packet(bytes(HEADER.size)+b'{}')
