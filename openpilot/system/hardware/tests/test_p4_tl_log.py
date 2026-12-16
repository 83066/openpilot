import json
import os
import unittest
from types import SimpleNamespace

from openpilot.system.hardware.p4_tl_log import MOTION_GAP_S, TrafficLog

FIXTURE = os.path.join(os.path.dirname(__file__), "..", "..", "..", "selfdrive", "controls", "tests", "fixtures",
                       "tesla_tl_real_windows.json")


def can_msg(t, frames, valid=True):
  return SimpleNamespace(logMonoTime=int(t * 1e9), valid=valid,
                         can=[SimpleNamespace(address=a, src=s, dat=d) for a, s, d in frames])


class TestTrafficLog(unittest.TestCase):
  def test_tap_copies_only_bus2_0x25d_and_passes_message_through(self):
    log = TrafficLog()
    msgs = [can_msg(1.0, [(0x25D, 2, b"\x01" * 6), (0x25D, 0, b"\x02" * 6), (0x118, 0, b"\x00" * 8)]), None]
    read = log.tap(lambda: msgs.pop(0))
    self.assertIs(read().can[2].address, 0x118)  # caller still gets the whole message
    self.assertIsNone(read())
    self.assertEqual(list(log.pending), [(1.0, b"\x01" * 6)])

  def test_real_queue_stop_produces_one_session_summary(self):
    with open(FIXTURE) as f:
      rows = json.load(f)["windows"]["d2_queue_red_far_green_jump"]
    log, queue, out = TrafficLog(), [], []
    read = log.tap(lambda: queue.pop(0) if queue else None)
    for r in rows:
      if "tl" in r:
        queue.append(can_msg(r["t"], [(0x25D, 2, bytes.fromhex(r["tl"]))]))
        read()
      out += log.step((r["t"], r["v"], r["a"]))
    out += log.close()
    sessions = [r["tl_session"] for r in out if "tl_session" in r]
    frames = [r for r in out if "tl" in r]
    self.assertEqual(len(frames), sum(1 for r in rows if "tl" in r))
    self.assertEqual([s["id"] for s in sessions], [1, 2])  # each session written exactly once
    stop = [s for s in sessions if s["end"] == "green_go"]
    self.assertEqual(len(stop), 1)
    self.assertAlmostEqual(stop[0]["wait_s"], 42.9, delta=1.0)
    self.assertAlmostEqual(stop[0]["launch_delay_s"], 1.4, delta=0.3)
    json.dumps(out)  # every row is serialisable for the JSONL log

  def test_motion_gap_flushes_session_and_restarts(self):
    log = TrafficLog()
    read = log.tap(lambda: can_msg(0.3, [(0x25D, 2, bytes.fromhex("0818100100" + "00"))]))  # RED 16 m
    out = []
    for i in range(8):
      if i % 2 == 0:
        read()
      out += log.step((i * 0.1, 3.0, -1.0))
    self.assertTrue(log.shadow.session is not None)
    out += log.step((0.7 + MOTION_GAP_S + 0.5, 0.0, 0.0))
    self.assertEqual(len([r for r in out if "tl_session" in r]), 1)
    self.assertIsNone(log.shadow.session)

  def test_no_motion_drops_frames(self):
    log = TrafficLog()
    log.pending.append((1.0, b"\x00" * 6))
    self.assertEqual(log.step(None), [])
    self.assertFalse(log.pending)


if __name__ == "__main__":
  unittest.main()
