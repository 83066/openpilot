import unittest

from opendbc.sunnypilot.car.tesla import map_speed_limit as msl
from openpilot.system.hardware.p4_ch import GPS_MOTION_ADDRESS, decode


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

  def test_mia_bit(self):
    for bit, expected in ((54, 50), (53, 0)):
      d = (int.from_bytes(bytes.fromhex("07a42a0000de0a1f"), "little") | (1 << bit)).to_bytes(8, "little")
      self.assertEqual(msl.limit_kph(decode(GPS_MOTION_ADDRESS, d).values), expected)
