from types import SimpleNamespace
from unittest import TestCase

from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import stalk_checksum, create_stalk_frame
from opendbc.car.tesla.teslacan import tesla_checksum
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import TeslaChTurnSignals, decode_intent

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
  obj = TeslaChTurnSignals(True, stalk)
  obj.observe_intent("none", now - 200_000_000)
  obj.observe_intent(direction, now - 10_000_000)
  obj.observe_frame(now, 0x249, stock(), 1)
  obj.observe_frame(now, 0x311, warning(), 0)
  return obj


class TestChTurnSignals(TestCase):
  def test_decode_intent_bits(self):
    for raw, direction in ((0, "invalid"), (1, "none"), (2, "left"), (3, "right")):
      for upper in (0x00, 0xFC):
        self.assertEqual(decode_intent(bytes(7) + bytes((upper | raw,))), direction)

  def test_each_can_sample_is_observed_and_older_or_rejected_frames_disarm(self):
    for direction in ('left', 'right'):
      obj = TeslaChTurnSignals(True)
      # One CAN batch shares mono_time: a neutral then a request in the same batch still arms and requests.
      obj.observe_intent('none', 1_000_000_000)
      obj.observe_intent(direction, 1_000_000_000)
      self.assertEqual((obj.pending, obj.direction), (direction, direction))
      obj.observe_intent(direction, 1_100_000_000)  # a held request neither cancels nor re-requests
      self.assertEqual(obj.pending, direction)
      self.assertEqual(obj.received_ns, 1_100_000_000)
      obj.observe_intent(direction, 1_099_000_000)  # older than the last sample
      self.assertEqual(obj.pending, 'none')
      obj.observe_intent('none', 1_200_000_000)
      obj.observe_intent(direction, 1_300_000_000)
      self.assertEqual(obj.pending, direction)
      obj.reject()  # a same-ID frame that is not a valid CH frame
      self.assertEqual((obj.pending, obj.armed), ('none', False))
      obj.observe_intent(direction, 1_400_000_000)
      self.assertEqual(obj.pending, 'none')  # needs a new neutral first
      obj.observe_intent('none', 4_000_000_000)  # gap above INTENT_FRESH_NS: disarm, then neutral re-arms
      self.assertTrue(obj.armed)
      obj.reset()
      self.assertEqual((obj.received_ns, obj.direction, obj.armed), (0, 'none', False))

  def test_invalid_intent_never_arms_and_reversal_while_pending_needs_new_neutral(self):
    for first, second in (("left", "right"), ("right", "left")):
      obj = TeslaChTurnSignals(True)
      obj.observe_intent("invalid", BASE)  # raw 0: unavailable, not the in-lane neutral
      obj.observe_intent(first, BASE + 10_000_000)
      self.assertEqual((obj.armed, obj.pending, obj.direction), (False, "none", first))
      obj.observe_intent("none", BASE + 20_000_000)
      obj.observe_intent(first, BASE + 30_000_000)
      self.assertEqual(obj.pending, first)
      obj.observe_intent("invalid", BASE + 40_000_000)  # invalid while pending cancels and disarms
      self.assertEqual((obj.armed, obj.pending), (False, "none"))
      obj.observe_intent("none", BASE + 50_000_000)
      obj.observe_intent(first, BASE + 60_000_000)
      obj.observe_intent(second, BASE + 70_000_000)  # reversal while waiting for a fresh 0x249 template
      self.assertEqual((obj.armed, obj.pending, obj.direction), (False, "none", second))
      obj.observe_intent(first, BASE + 80_000_000)  # back again without a neutral: still nothing pending
      self.assertEqual(obj.pending, "none")
      obj.observe_frame(BASE + 90_000_000, 0x249, stock(), 1)
      obj.observe_frame(BASE + 90_000_000, 0x311, warning(), 0)
      self.assertEqual(obj.update(self.cs, True, BASE + 90_000_000), [])
      obj.observe_intent("none", BASE + 100_000_000)
      obj.observe_intent(second, BASE + 110_000_000)
      self.assertEqual((obj.armed, obj.pending), (False, second))

  def test_pulse_survives_concurrent_reset_between_check_and_send(self):
    obj = controller()

    class ResettingState(SimpleNamespace):
      @property
      def leftBlinker(self):
        obj.reset()  # a reset racing update() after the pending direction was read
        return False
    cs = ResettingState(canValid=True, rightBlinker=False)
    self.assertEqual([p.dat[2] & 15 for p in obj.update(cs, True, BASE)], [6])  # never create_stalk_frame("none")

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
    obj.observe_intent("left", BASE + 500_000_000)
    self.assertEqual(obj.update(self.cs, True, BASE + 500_000_000), [])

  def test_connect_stale_and_manual_fail_closed(self):
    obj = TeslaChTurnSignals(True)
    obj.observe_intent("left", BASE)
    obj.observe_frame(BASE, 0x249, stock(), 1)
    obj.observe_frame(BASE, 0x311, warning(), 0)
    self.assertEqual(obj.update(self.cs, True, BASE), [])
    for condition in ("off", "disabled", "invalid", "old", "manual", "hazards", "bad_crc", "wrong_bus", "rejected"):
      with self.subTest(condition=condition):
        obj = controller()
        cs = SimpleNamespace(**vars(self.cs))
        enabled = True
        now = BASE
        if condition == "off":
          enabled = False
        if condition == "disabled":
          obj.enabled = False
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
          obj = TeslaChTurnSignals(True)
        if condition == "rejected":
          obj.reject()
        self.assertEqual(obj.update(cs, enabled, now), [])
    obj = controller()
    self.assertEqual(len(obj.update(self.cs, True, BASE)), 1)
    obj.reject()
    obj.observe_frame(BASE + 60_000_000, 0x249, stock(6), 1)
    self.assertEqual(obj.update(self.cs, True, BASE + 60_000_000), [])

  def test_repeat_counter_and_pulse_gap(self):
    obj = controller()
    self.assertEqual(len(obj.update(self.cs, True, BASE)), 1)
    obj.observe_frame(BASE + 50_000_000, 0x249, stock(), 1)
    self.assertEqual(obj.update(self.cs, True, BASE + 50_000_000), [])
    obj.observe_intent("none", BASE + 500_000_000)
    obj.observe_intent("right", BASE + 600_000_000)
    obj.observe_frame(BASE + 600_000_000, 0x249, stock(6), 1)
    self.assertEqual(obj.update(self.cs, True, BASE + 600_000_000), [])

  def test_manual_override_does_not_replay_and_opposite_blinker_blocks(self):
    obj = controller()
    obj.observe_frame(BASE, 0x249, stock(turn=2), 1)
    self.assertEqual(obj.update(self.cs, True, BASE), [])
    obj.observe_frame(BASE + 50_000_000, 0x249, stock(6), 1)
    obj.observe_intent("left", BASE + 50_000_000)
    self.assertEqual(obj.update(self.cs, True, BASE + 50_000_000), [])
    obj = controller()
    obj.observe_frame(BASE, 0x311, warning(4), 0)
    self.assertEqual(obj.update(self.cs, True, BASE), [])

  def test_current_intent_can_wait_for_stock_but_future_timestamp_is_rejected(self):
    obj = controller()
    obj.observe_intent("none", BASE + 3_000_000_000)
    obj.observe_intent("right", BASE + 3_050_000_000)
    self.assertEqual(obj.update(self.cs, True, BASE + 3_050_000_000), [])
    obj.observe_frame(BASE + 3_100_000_000, 0x249, stock(6), 1)
    obj.observe_frame(BASE + 3_100_000_000, 0x311, warning(), 0)
    self.assertEqual(len(obj.update(self.cs, True, BASE + 3_100_000_000)), 1)
    obj = controller(now=BASE + 100_000_000)
    self.assertEqual(obj.update(self.cs, True, BASE), [])
