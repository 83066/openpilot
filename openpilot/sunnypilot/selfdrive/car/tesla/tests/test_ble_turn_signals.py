from types import SimpleNamespace
from unittest import TestCase

from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import stalk_checksum, create_stalk_frame
from opendbc.car.tesla.teslacan import tesla_checksum
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import TeslaBleTurnSignals

PEER = "11:22:33:44:55:66"
BASE = 10_000_000_000


def stock(counter=5, turn=0):
  data = bytearray((0, 0xA0 | counter, 0xB0 | turn, 0xC7))
  data[0] = stalk_checksum(data)
  return bytes(data)


def warning(bits=0):
  data = bytearray(7)
  data[3] = bits
  data[0] = tesla_checksum(0x311, SimpleNamespace(start_bit=0), data)
  return bytes(data)


def controller(direction="left", now=BASE, stalk=None):
  obj = TeslaBleTurnSignals(True, PEER, stalk)
  obj.observe_intent("none", now - 200_000_000, PEER, True)
  obj.observe_intent(direction, now - 10_000_000, PEER, True)
  obj.observe_frame(now, 0x249, stock(), 1)
  obj.observe_frame(now, 0x311, warning(), 0)
  return obj


class TestBleTurnSignals(TestCase):
  def test_ble_repeated_sample_does_not_cancel_or_extend(self):
    signals = SimpleNamespace(TeslaBleTurnSignals=TeslaBleTurnSignals)
    for direction in ('left', 'right'):
      obj = signals.TeslaBleTurnSignals(True, 'peer')
      obj.observe_intent('none', 1_000_000_000, 'peer', True)
      obj.observe_intent('none', 1_000_000_000, 'peer', True)
      obj.observe_intent(direction, 1_100_000_000, 'peer', True)
      self.assertEqual(obj.pending, direction)
      obj.observe_intent(direction, 1_100_000_000, 'peer', True)
      self.assertEqual(obj.pending, direction)
      self.assertEqual(obj.received_ns, 1_100_000_000)
      obj.observe_intent(direction, 1_099_000_000, 'peer', True)
      self.assertEqual(obj.pending, 'none')
      obj.observe_intent('none', 1_200_000_000, 'peer', True)
      obj.observe_intent(direction, 1_300_000_000, 'peer', True)
      obj.observe_intent(direction, 1_300_000_000, 'peer', False)
      self.assertEqual(obj.pending, 'none')

  def setUp(self):
    self.cs = SimpleNamespace(canValid=True, leftBlinker=False, rightBlinker=False,
                              leftBlindspot=False, rightBlindspot=False)

  def test_template_counter_and_direction(self):
    for direction, nibble in (("left", 6), ("right", 2)):
      original = stock(15)
      data = create_stalk_frame(original, direction)
      self.assertEqual(data[1] & 15, 0)
      self.assertEqual(data[2] & 15, nibble)
      self.assertEqual((data[1] & 240, data[2] & 240, data[3]), (160, 176, 199))
      self.assertEqual(data[0], stalk_checksum(data))
    for data in (b"", bytes(4), stock(turn=6)):
      with self.assertRaises(ValueError):
        create_stalk_frame(data, "left")

  def test_single_stock_synchronised_pulse_per_intent(self):
    obj = controller()
    first = obj.update(self.cs, True, BASE)
    self.assertEqual([(p.address, p.src, p.dat[2] & 15) for p in first], [(0x249, 1, 6)])
    self.assertEqual(obj.update(self.cs, True, BASE + 10_000_000), [])
    obj.observe_frame(BASE + 50_000_000, 0x249, stock(6), 1)
    self.assertEqual(len(obj.update(self.cs, True, BASE + 50_000_000)), 1)
    obj.observe_frame(BASE + 400_000_000, 0x249, stock(7), 1)
    self.assertEqual(obj.update(self.cs, True, BASE + 400_000_000), [])
    obj.observe_intent("left", BASE + 500_000_000, PEER, True)
    self.assertEqual(obj.update(self.cs, True, BASE + 500_000_000), [])

  def test_connect_stale_and_manual_fail_closed(self):
    obj = TeslaBleTurnSignals(True, PEER)
    obj.observe_intent("left", BASE, PEER, True)
    obj.observe_frame(BASE, 0x249, stock(), 1)
    obj.observe_frame(BASE, 0x311, warning(), 0)
    self.assertEqual(obj.update(self.cs, True, BASE), [])
    for condition in ("off", "invalid", "old", "manual", "hazards", "bad_crc", "wrong_bus", "peer"):
      with self.subTest(condition=condition):
        obj = controller()
        cs = SimpleNamespace(**vars(self.cs))
        enabled = True
        now = BASE
        if condition == "off":
          enabled = False
        if condition == "invalid":
          cs.canValid = False
        if condition == "old":
          now += 3_000_000_000
        if condition == "manual":
          obj.observe_frame(BASE, 0x249, stock(turn=6), 1)
        if condition == "hazards":
          cs.leftBlinker = cs.rightBlinker = True
        if condition == "bad_crc":
          obj.observe_frame(BASE, 0x249, bytes(4), 1)
        if condition == "wrong_bus":
          obj = TeslaBleTurnSignals(True, PEER)
        if condition == "peer":
          obj.observe_intent("left", BASE, "00:00:00:00:00:00", True)
        self.assertEqual(obj.update(cs, enabled, now), [])
    obj = controller()
    self.assertEqual(len(obj.update(self.cs, True, BASE)), 1)
    obj.observe_intent("none", BASE + 50_000_000, PEER, False)
    obj.observe_frame(BASE + 60_000_000, 0x249, stock(6), 1)
    self.assertEqual(obj.update(self.cs, True, BASE + 60_000_000), [])

  def test_repeat_counter_and_pulse_gap(self):
    obj = controller()
    self.assertEqual(len(obj.update(self.cs, True, BASE)), 1)
    obj.observe_frame(BASE + 50_000_000, 0x249, stock(), 1)
    self.assertEqual(obj.update(self.cs, True, BASE + 50_000_000), [])
    obj.observe_intent("none", BASE + 500_000_000, PEER, True)
    obj.observe_intent("right", BASE + 600_000_000, PEER, True)
    obj.observe_frame(BASE + 600_000_000, 0x249, stock(6), 1)
    self.assertEqual(obj.update(self.cs, True, BASE + 600_000_000), [])

  def test_manual_override_does_not_replay_and_opposite_blinker_blocks(self):
    obj = controller()
    obj.observe_frame(BASE, 0x249, stock(turn=2), 1)
    self.assertEqual(obj.update(self.cs, True, BASE), [])
    obj.observe_frame(BASE + 50_000_000, 0x249, stock(6), 1)
    obj.observe_intent("left", BASE + 50_000_000, PEER, True)
    self.assertEqual(obj.update(self.cs, True, BASE + 50_000_000), [])
    obj = controller()
    obj.observe_frame(BASE, 0x311, warning(4), 0)
    self.assertEqual(obj.update(self.cs, True, BASE), [])

  def test_current_intent_can_wait_for_stock_but_future_timestamp_is_rejected(self):
    obj = controller()
    obj.observe_intent("none", BASE + 3_000_000_000, PEER, True)
    obj.observe_intent("right", BASE + 3_050_000_000, PEER, True)
    self.assertEqual(obj.update(self.cs, True, BASE + 3_050_000_000), [])
    obj.observe_frame(BASE + 3_100_000_000, 0x249, stock(6), 1)
    obj.observe_frame(BASE + 3_100_000_000, 0x311, warning(), 0)
    self.assertEqual(len(obj.update(self.cs, True, BASE + 3_100_000_000)), 1)
    obj = controller(now=BASE + 100_000_000)
    self.assertEqual(obj.update(self.cs, True, BASE), [])
