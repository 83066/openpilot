import struct
from unittest import TestCase
from unittest.mock import patch

from openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent import decode_notification, receive


def packet(address=0x24A, data=b"\0"*7+b"\2", flags=0, record=0, status=0, source_ms=1000):
  return struct.pack("<IBB8sBBI", address, len(data), flags, data, record, status, source_ms)


class TestBleTurnIntent(TestCase):
  def test_current_twenty_byte_record(self):
    frame = decode_notification(packet(source_ms=0x12345678))
    self.assertEqual(frame, {"id":0x24A,"dlc":8,"flags":0,"data":"0000000000000002",
                             "record_type":0,"status":0,"source_ms":0x12345678,"turn_intent":"left"})
    for behavior, direction in ((0,"none"),(1,"none"),(2,"left"),(3,"right")):
      self.assertEqual(decode_notification(packet(data=b"\0"*7+bytes([behavior])))["turn_intent"], direction)

  def test_diagnostic_records_never_create_turn_intent(self):
    for kind in (1,2,3):
      self.assertNotIn("turn_intent", decode_notification(packet(record=kind)))
    for flags in (1,2,3):
      self.assertNotIn("turn_intent", decode_notification(packet(flags=flags)))
    self.assertNotIn("turn_intent", decode_notification(packet(data=b"\0"*4)))
    self.assertNotIn("turn_intent", decode_notification(packet(address=0x399)))

  def test_malformed_records(self):
    good=packet()
    bad=[good[:-1],good+b"\0",b"",packet(record=4),packet(flags=4),packet(address=0x800),packet(status=1)]
    dlc=bytearray(good);dlc[4]=9;bad.append(dlc)
    bad.append(packet(address=0x20000000,flags=1))
    for value in bad:
      with self.subTest(value=bytes(value).hex()), self.assertRaises(ValueError):decode_notification(value)

  def test_source_clock_preserves_transport_staleness_and_wrap(self):
    frames=[packet(source_ms=0xFFFFFFF0),packet(source_ms=4),packet(source_ms=14)]
    with patch("openpilot.system.ui.lib.bluetooth_manager.BluetoothManager") as manager, \
         patch("openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent.time.monotonic_ns",side_effect=[1_000_000_000,1_020_000_000,1_500_000_000]):
      manager.return_value.notifications.return_value=iter(frames)
      decoded=list(receive("11:22:33:44:55:66"))
    self.assertEqual([v["received_ns"] for v in decoded],[1_000_000_000,1_020_000_000,1_039_600_000])

  def test_corrupt_notification_is_skipped(self):
    frames=[packet(), b"\0"*18, packet(source_ms=1010)]
    with patch("openpilot.system.ui.lib.bluetooth_manager.BluetoothManager") as manager, \
         patch("openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent.time.monotonic_ns",side_effect=[1_000_000_000,1_010_000_000]):
      manager.return_value.notifications.return_value=iter(frames)
      decoded=list(receive("11:22:33:44:55:66"))
    self.assertEqual([v["source_ms"] for v in decoded],[1000,1010])
