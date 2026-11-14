from unittest import TestCase

from openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent import decode_notification


class TestBleTurnIntent(TestCase):
  def test_kimi_golden_packets(self):
    packet = bytes.fromhex("4a020000080000000000000000020000")
    frame = decode_notification(packet)
    self.assertEqual(frame, {"id": 0x24A, "dlc": 8, "flags": 0,
                             "data": "0000000000000002", "turn_intent": "left"})
    for behavior, direction in ((0, "none"), (1, "none"), (2, "left"), (3, "right")):
      changed = bytearray(packet)
      changed[13] = 0xFC | behavior
      self.assertEqual(decode_notification(changed)["turn_intent"], direction)

  def test_only_standard_full_length_intent_is_decoded(self):
    packet = bytearray.fromhex("4a020000080000000000000000020000")
    for flags in (1, 2, 3):
      packet[5] = flags
      self.assertNotIn("turn_intent", decode_notification(packet))
    packet[5] = 0
    packet[4] = 4
    self.assertNotIn("turn_intent", decode_notification(packet))
    packet[4] = 8
    packet[:4] = (0x399).to_bytes(4, "little")
    self.assertNotIn("turn_intent", decode_notification(packet))

  def test_malformed_packets_are_rejected(self):
    packet = bytes.fromhex("4a020000080000000000000000020000")
    bad = [packet[:-1], packet + b"\0", b""]
    for index, value in ((4, 9), (5, 4), (14, 1), (15, 1)):
      changed = bytearray(packet)
      changed[index] = value
      bad.append(changed)
    changed = bytearray(packet)
    changed[:4] = (0x800).to_bytes(4, "little")
    bad.append(changed)
    changed = bytearray(packet)
    changed[5] = 1
    changed[:4] = (0x20000000).to_bytes(4, "little")
    bad.append(changed)
    for data in bad:
      with self.subTest(data=bytes(data).hex()), self.assertRaises(ValueError):
        decode_notification(data)
