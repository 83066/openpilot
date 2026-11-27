from types import SimpleNamespace
from unittest import TestCase

from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import stalk_checksum, create_stalk_frame
from opendbc.car.tesla.teslacan import tesla_checksum
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_CONFIRM_NS, TeslaChTurnSignals, decode_intent

BASE = 10_000_000_000
MS = 1_000_000
STEP = 100 * MS  # 0x24A runs at 10 Hz


def sustain(obj, direction, start_ns, duration_ns=INTENT_CONFIRM_NS, step_ns=STEP):
  """Feed 10 Hz same-direction 0x24A samples from start_ns to start_ns + duration_ns inclusive; returns the last stamp."""
  stamp = start_ns
  while stamp <= start_ns + duration_ns:
    obj.observe_intent(direction, stamp)
    stamp += step_ns
  return stamp - step_ns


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
  """A request confirmed 10 ms before now (0.6 s of 10 Hz intent after a neutral), with fresh 0x249 / 0x311."""
  obj = TeslaChTurnSignals(True, stalk)
  obj.observe_intent("none", now - 800 * MS)
  sustain(obj, direction, now - 10 * MS - INTENT_CONFIRM_NS)
  assert (obj.pending, obj.pending_ns) == (direction, now - 10 * MS)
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
      # One CAN batch shares mono_time: a neutral then a request in the same batch starts the confirmation window.
      obj.observe_intent('none', 1_000_000_000)
      self.assertEqual(sustain(obj, direction, 1_000_000_000), 1_600_000_000)
      self.assertEqual((obj.pending, obj.pending_ns, obj.direction), (direction, 1_600_000_000, direction))
      obj.observe_intent(direction, 1_700_000_000)  # a held request neither cancels nor re-requests
      self.assertEqual((obj.pending, obj.pending_ns), (direction, 1_600_000_000))
      self.assertEqual(obj.received_ns, 1_700_000_000)
      obj.observe_intent(direction, 1_699_000_000)  # older than the last sample
      self.assertEqual(obj.pending, 'none')
      obj.observe_intent('none', 1_800_000_000)
      sustain(obj, direction, 1_900_000_000)
      self.assertEqual(obj.pending, direction)
      obj.reject()  # a same-ID frame that is not a valid CH frame
      self.assertEqual((obj.pending, obj.armed, obj.candidate_dir), ('none', False, 'none'))
      sustain(obj, direction, 2_600_000_000)
      self.assertEqual(obj.pending, 'none')  # needs a new neutral first
      obj.observe_intent('none', 5_300_000_000)  # gap above INTENT_FRESH_NS: disarm, then neutral re-arms
      self.assertTrue(obj.armed)
      obj.reset()
      self.assertEqual((obj.received_ns, obj.direction, obj.armed), (0, 'none', False))

  def test_confirmation_needs_continuous_0p6s(self):
    for direction in ("left", "right"):
      with self.subTest(direction=direction):
        obj = TeslaChTurnSignals(True)
        self.assertEqual(obj.confirm_ns, 600 * MS)
        obj.observe_intent("none", BASE)
        obj.observe_intent(direction, BASE + STEP)  # one frame
        self.assertEqual((obj.pending, obj.armed, obj.candidate_dir), ("none", True, direction))
        sustain(obj, direction, BASE + 2 * STEP, 400 * MS)  # +200..+600 ms: 0.5 s since the window opened at +100 ms
        self.assertEqual((obj.pending, obj.candidate_start_ns), ("none", BASE + STEP))
        obj.observe_intent(direction, BASE + 699 * MS)  # 599 ms after the window opened
        self.assertEqual(obj.pending, "none")
        obj.observe_intent(direction, BASE + 700 * MS)  # exactly 0.6 s
        self.assertEqual((obj.pending, obj.pending_ns, obj.armed, obj.candidate_dir), (direction, BASE + 700 * MS, False, "none"))

  def test_short_bursts_never_confirm(self):
    for duration in (0, 300 * MS, 400 * MS, 500 * MS, 599 * MS):
      with self.subTest(duration=duration):
        obj = TeslaChTurnSignals(True)
        obj.observe_intent("none", BASE)
        last = sustain(obj, "left", BASE + STEP, duration)
        if duration == 599 * MS:
          obj.observe_intent("left", BASE + STEP + duration)  # 10 Hz samples plus one at 599 ms
          last = BASE + STEP + duration
        obj.observe_intent("none", last + STEP)
        self.assertEqual(obj.pending, "none")

  def test_interruptions_restart_the_window(self):
    # none / gap > 350 ms / flip restart the window; invalid disarms until a new neutral.
    for name in ("none", "gap", "flip", "invalid"):
      with self.subTest(interrupt=name):
        obj = TeslaChTurnSignals(True)
        obj.observe_intent("none", BASE)
        sustain(obj, "left", BASE + STEP, 300 * MS)  # +100..+400 ms
        second = "right" if name == "flip" else "left"
        if name == "none":
          obj.observe_intent("none", BASE + 500 * MS)
        if name == "invalid":
          obj.observe_intent("invalid", BASE + 500 * MS)
        start = BASE + (800 * MS if name == "gap" else 600 * MS)  # gap: 400 ms since the last sample
        last = sustain(obj, second, start, 300 * MS)
        self.assertEqual(obj.pending, "none")
        sustain(obj, second, last + STEP, 200 * MS)  # 0.6 s since the restart
        self.assertEqual(obj.pending, "none" if name == "invalid" else second)
        if name != "invalid":
          self.assertEqual(obj.pending_ns, start + 600 * MS)

  def test_gap_boundary(self):
    for gap, confirmed in ((350 * MS, True), (351 * MS, False)):
      with self.subTest(gap=gap):
        obj = TeslaChTurnSignals(True)
        obj.observe_intent("none", BASE)
        for k in range(3):
          obj.observe_intent("left", BASE + STEP + k * gap)
        self.assertEqual(obj.pending, "left" if confirmed else "none")

  def test_confirm_ns_is_configurable(self):
    obj = TeslaChTurnSignals(True, confirm_ns=0)
    obj.observe_intent("none", BASE)
    obj.observe_intent("left", BASE)
    self.assertEqual((obj.pending, obj.pending_ns), ("left", BASE))
    obj = TeslaChTurnSignals(True, confirm_ns=1_000 * MS)
    obj.observe_intent("none", BASE)
    sustain(obj, "left", BASE, 900 * MS)
    self.assertEqual(obj.pending, "none")
    obj.observe_intent("left", BASE + 1_000 * MS)
    self.assertEqual(obj.pending, "left")

  def test_short_burst_never_sends_but_0p6s_does(self):
    for duration, sends in ((500 * MS, 0), (600 * MS, 1)):
      with self.subTest(duration=duration):
        obj = TeslaChTurnSignals(True)
        obj.observe_intent("none", BASE - 800 * MS)
        last = sustain(obj, "left", BASE - 700 * MS, duration)
        obj.observe_frame(last + 10 * MS, 0x249, stock(), 1)
        obj.observe_frame(last + 10 * MS, 0x311, warning(), 0)
        self.assertEqual(len(obj.update(self.cs, True, last + 10 * MS)), sends)

  def test_blocked_start_holds_without_sending_and_reconfirms(self):
    obj = controller()
    self.assertEqual(obj.update(self.cs, True, BASE, lambda direction: direction != "left"), [])
    self.assertEqual((obj.pending, obj.pulse, obj.armed), ("none", "none", True))
    sustain(obj, "left", BASE + STEP, 500 * MS)  # 0.5 s after the block: not confirmed again yet
    self.assertEqual(obj.pending, "none")
    obj.observe_intent("left", BASE + 700 * MS)
    obj.observe_frame(BASE + 700 * MS, 0x249, stock(6), 1)
    obj.observe_frame(BASE + 700 * MS, 0x311, warning(), 0)
    self.assertEqual([p.dat[2] & 15 for p in obj.update(self.cs, True, BASE + 700 * MS, lambda direction: True)], [6])

  def test_invalid_intent_never_arms_and_reversal_while_pending_needs_new_neutral(self):
    for first, second in (("left", "right"), ("right", "left")):
      obj = TeslaChTurnSignals(True)
      obj.observe_intent("invalid", BASE)  # raw 0: unavailable, not the in-lane neutral
      sustain(obj, first, BASE + STEP)
      self.assertEqual((obj.armed, obj.pending, obj.direction), (False, "none", first))
      obj.observe_intent("none", BASE + 800 * MS)
      last = sustain(obj, first, BASE + 900 * MS)
      self.assertEqual(obj.pending, first)
      obj.observe_intent("invalid", last + STEP)  # invalid while pending cancels and disarms
      self.assertEqual((obj.armed, obj.pending), (False, "none"))
      obj.observe_intent("none", last + 2 * STEP)
      last = sustain(obj, first, last + 3 * STEP)
      obj.observe_intent(second, last + STEP)  # reversal while waiting for a fresh 0x249 template
      self.assertEqual((obj.armed, obj.pending, obj.direction), (False, "none", second))
      last = sustain(obj, first, last + 2 * STEP)  # back again without a neutral: still nothing pending
      self.assertEqual(obj.pending, "none")
      obj.observe_frame(last + STEP, 0x249, stock(), 1)
      obj.observe_frame(last + STEP, 0x311, warning(), 0)
      self.assertEqual(obj.update(self.cs, True, last + STEP), [])
      obj.observe_intent("none", last + 2 * STEP)
      sustain(obj, second, last + 3 * STEP)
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
    last = sustain(obj, "right", BASE + 600_000_000)
    self.assertEqual(obj.pending, "right")
    obj.observe_frame(last, 0x249, stock(6), 1)
    self.assertEqual(obj.update(self.cs, True, last), [])  # within MIN_GAP_NS of the last pulse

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
    last = sustain(obj, "right", BASE + 3_050_000_000)
    self.assertEqual(obj.update(self.cs, True, last), [])
    obj.observe_frame(last + 50 * MS, 0x249, stock(6), 1)
    obj.observe_frame(last + 50 * MS, 0x311, warning(), 0)
    self.assertEqual(len(obj.update(self.cs, True, last + 50 * MS)), 1)
    obj = controller(now=BASE + 100_000_000)
    self.assertEqual(obj.update(self.cs, True, BASE), [])
