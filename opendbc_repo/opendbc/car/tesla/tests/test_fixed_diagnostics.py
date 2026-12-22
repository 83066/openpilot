import os
import unittest
from unittest.mock import patch

from opendbc.car import car_helpers as ch
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.vin import VIN_UNKNOWN

PLATFORM = "TESLA_MODEL_Y"
VIN = "LRWYGCEK0NA123456"
VERSION = b"TeMYG4_Main_0.0.0 (87),Y4003.09.3"


class TestFixedDiagnostics(unittest.TestCase):
  @patch.dict(os.environ, {}, clear=True)
  @patch.object(ch, "can_fingerprint", return_value=(None, {}))
  def test_recorded_eps(self, _):
    pending, sent, mux = [], [], []
    # Recorded tester-present, supplier software version and ISO-TP continuation frames.
    frames = ["027e000000000000", "102462f19554654d", "215947345f4d6169", "226e5f302e302e30",
              "2320283837292c59", "24343030332e3039", "252e330000000000"]

    def send(msgs):
      for msg in msgs:
        sent.append((msg.address, msg.src))
        if msg.address == 0x730:
          data = frames[2:] if msg.dat[0] == 0x30 else frames[:1] if msg.dat[1] == 0x3e else frames[1:2]
          pending.extend(CanData(0x738, bytes.fromhex(d), 0) for d in data)
        else:
          pending.extend(CanData(a, bytes.fromhex("ff00000000000000"), 0) for a in (0x745, 0x74d, 0x7b8))

    def recv(wait_for_one=False):
      packet = pending.copy()
      pending.clear()
      return [packet]

    with patch("opendbc.car.isotp_parallel_query.carlog.exception") as errors:
      result = ch.fingerprint(recv, send, mux.append, None, PLATFORM)
      errors.assert_not_called()
    self.assertEqual(result[2], VIN_UNKNOWN)
    self.assertEqual([f.fwVersion for f in result[3]], [VERSION])
    self.assertTrue(all(b == 0 and a in (0x730, 0x7df, 0x18db33f1) for a, b in sent))
    self.assertNotIn(True, mux)
    cp = CarParams.new_message(brand="tesla", carFingerprint=PLATFORM, carVin=VIN, carFw=result[3])
    self.assertTrue(ch._tesla_cache_matches(cp, PLATFORM, VIN))
    for vin in (VIN_UNKNOWN, VIN[:-1] + "7", "bad"):
      self.assertFalse(ch._tesla_cache_matches(cp, PLATFORM, vin))
    self.assertFalse(ch._tesla_cache_matches(cp, "TESLA_MODEL_3", VIN))
    with patch.object(ch, "get_vin", return_value=(0x7e8, 0, VIN)), patch.object(ch, "get_fw_versions", return_value=[]) as query:
      self.assertEqual(ch.fingerprint(recv, send, mux.append, cp, PLATFORM)[3][0].fwVersion, VERSION)
      query.assert_not_called()
      os.environ["DISABLE_FW_CACHE"] = "1"
      self.assertEqual(ch.fingerprint(recv, send, mux.append, cp, PLATFORM)[3], [])
      self.assertEqual(query.call_count, 2)
    cp.carFw[0].responseAddress = 0x745
    self.assertFalse(ch._tesla_cache_matches(cp, PLATFORM, VIN))
