import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from openpilot.system.hardware import p4_ch as ch, p4_ch_logger as log


def frame(addr, src, data=bytes(8)):
  return ch.RECORD.pack(addr, 8, 0, data, 0, 0, src)


def lane(count, src):
  body = (count << 52).to_bytes(7, "little")
  return frame(0x399, src, body + bytes([(sum(body) + 0x99 + 3) & 255]))


class TestCH(unittest.TestCase):
  def setUp(self):
    self.d = ch.Decoder()

  def test_schema(self):
    self.assertEqual(len(ch.IDS), 9)
    self.assertNotIn(0x39b, ch.IDS)
    pkt = frame(0x239, 9) + frame(0x309, 9, bytes([255]*8))
    rows = self.d.batch(pkt, 20 * ch.MS)
    self.assertEqual(rows[0]["values"]["DAS_virtualLaneWidth"], 2.)
    self.assertNotIn("hex", rows[1])
    self.assertEqual(set(rows[1]["values"]), {"accuracy"})

  def test_checksums(self):
    for addr in [0x238, 0x399]:
      self.assertEqual(self.d.batch(frame(addr, 0), 1)[0]["error"], "checksum")

  def test_counter(self):
    for t, n, accepted in [(0,15,True),(500,0,True),(700,0,False),(800,15,False),(900,2,True),(2500,2,True)]:
      r = self.d.batch(lane(n, t), (t+1)*ch.MS)[0]
      self.assertEqual("values" in r, accepted)

  def test_batch_atomicity(self):
    for bad in [b"x", frame(0x20e,1), frame(0x239,1)*26]:
      self.assertIn("error",self.d.batch(frame(0x239,1)+bad,1)[0])
      self.assertFalse(self.d.stamps)

  def test_mux_and_order(self):
    for mux in (0,4,2):
      row = self.d.batch(frame(0x5d9,100,bytes([mux])+bytes(7)),100*ch.MS)[0]
      self.assertEqual("values" in row, mux != 2)
    self.assertIn("error", self.d.batch(frame(0x5d9,99),110*ch.MS)[0])

  def test_rollover_boot_and_delay(self):
    self.d.batch(frame(0x239,0xffffffff),100*ch.MS)
    self.assertIn("values",self.d.batch(frame(0x239,1),102*ch.MS)[0])
    self.assertEqual(self.d.batch(frame(0x239,2),1400*ch.MS)[0]["error"],"stale")
    boot = ch.RECORD.pack(0,0,0,bytes(8),2,0,0)
    self.assertIn("values",self.d.batch(boot+frame(0x239,0),1600*ch.MS)[1])

  def test_storage(self):
    with tempfile.TemporaryDirectory() as td:
      root = Path(td)
      with patch.object(log, 'RESERVE', 0):
        with log.open_segment(root,'0001--abc',1) as f:
          f.write("test")
        with self.assertRaises(ValueError):
          log.open_segment(root,'../oops',2)
      with patch.object(log, 'RESERVE', 10**20), self.assertRaises(OSError):
        log.open_segment(root,'0001--abc',2)

  def test_subscription(self):
    sock=Mock()
    with patch.object(log.socket,'if_nametoindex',return_value=3):
      log.renew(sock,"192.168.43.131")
    args = sock.sendmsg.call_args.args
    self.assertEqual(args[0],[b"C4_CH_V1!"])
    self.assertEqual(args[3],("192.168.43.131",19200))
