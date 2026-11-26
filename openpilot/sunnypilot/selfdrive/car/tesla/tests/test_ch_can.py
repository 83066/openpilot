"""Bus 1 CH CAN (0x24A / 0x247 / 0x399) -> TeslaCardAdapter -> 0x249 and the lane gate."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from openpilot.cereal import messaging
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_turn_signals import BASE, stock, warning

MS = 1_000_000
INTENT_RAW = {"none": 0, "left": 2, "right": 3}
LANE_FIELDS = (0x1F << 40) | (0x3F << 50)
AUTO_FIELD = 0x1F << 46
ALL_BITS = (1 << 64) - 1


def intent_frame(direction, src=1, dlc=8, noise=0xFC):
  # Only data[7] & 3 carries the intent; the other bits must not change it.
  data = bytes((0xA5,) * 7) + bytes(((noise & 0xFC) | INTENT_RAW[direction],))
  return (0x24A, data[8 - dlc:] if dlc else b"", src)


def lane_frame(lane, request=0, src=1, dlc=8, noise=True):
  value = (lane << 50) | (request << 40) | ((ALL_BITS & ~LANE_FIELDS) if noise else 0)
  return (0x247, value.to_bytes(8, "little")[:dlc], src)


def auto_frame(auto, src=1, dlc=8, noise=True):
  value = (auto << 46) | ((ALL_BITS & ~AUTO_FIELD) if noise else 0)
  return (0x399, value.to_bytes(8, "little")[:dlc], src)


def stalk_frames():
  return [(0x249, stock(), 1), (0x311, warning(), 0)]


class SM(dict):
  pass


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    return self.values.get(key, True if key.startswith("TeslaLane") else None)


def make_adapter(ch=True, turn_signal=True, flags=0):
  sm = SM(modelDataV2SP=SimpleNamespace(navLaneChange=0, navigationActive=False, navigationModel=False),
          modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState="off")))
  sm.valid = {"modelDataV2SP": True, "navStateSP": False}
  sm.updated = {"modelDataV2SP": False}
  sm.logMonoTime = {"modelDataV2SP": BASE}
  adapter = TeslaCardAdapter("tesla", SimpleNamespace(CS=None, CP_SP=SimpleNamespace(flags=flags)), sm)
  adapter.ambient = Mock()
  adapter.ambient.take_can_sends.side_effect = lambda _: []
  adapter.configure_ch(ch, turn_signal)
  return adapter


class TestChCan(TestCase):
  def setUp(self):
    self.cs = SimpleNamespace(canValid=True, vEgo=25., leftBlinker=False, rightBlinker=False, leftBlindspot=False,
                              rightBlindspot=False, steeringPressed=False, gasPressed=False, brakePressed=False)
    self.cc = SimpleNamespace(enabled=True, latActive=True)

  def turns(self, adapter, now=BASE):
    return [send.dat[2] & 15 for send in adapter.control_sends(self.cs, self.cc, now) if send.address == 0x249]

  def published(self, adapter, now):
    state = messaging.new_message("carStateSP").carStateSP
    adapter.publish_state(state, now)
    return state

  def test_bus1_intent_triggers_one_pulse_each_direction(self):
    for direction, turn in (("left", 6), ("right", 2)):
      with self.subTest(direction=direction):
        adapter = make_adapter()
        adapter.observe_can([(BASE - 200 * MS, [intent_frame("none")]), (BASE - 10 * MS, [intent_frame(direction)]),
                             (BASE, stalk_frames())])
        self.assertEqual(self.turns(adapter), [turn])
        self.assertEqual(self.turns(adapter, BASE + 10 * MS), [])  # one frame per fresh stock counter

  def test_intent_needs_neutral_first_and_same_batch_edge_counts(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE - 10 * MS, [intent_frame("left")]), (BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [])
    adapter = make_adapter()
    adapter.observe_can([(BASE - 10 * MS, [intent_frame("none"), intent_frame("left")]), (BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [6])

  def test_turn_signal_switch_off_tracks_intent_but_never_sends(self):
    adapter = make_adapter(turn_signal=False)
    adapter.observe_can([(BASE - 200 * MS, [intent_frame("none")]), (BASE - 10 * MS, [intent_frame("left")]),
                         (BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [])
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.chEnabled, gate.turnSignalEnabled, gate.turnIntent, gate.turnIntentFresh), (True, False, 1, True))

  def test_ch_switch_off_ignores_and_clears_frames(self):
    adapter = make_adapter(ch=False)
    adapter.observe_can([(BASE - 200 * MS, [intent_frame("none"), lane_frame(1), auto_frame(12)]),
                         (BASE - 10 * MS, [intent_frame("left")]), (BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [])
    state = self.published(adapter, BASE)
    self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    self.assertEqual(describe_lane_gate(state.teslaLaneGate, "Left"), ([], ["0x247 no valid data received"]))
    self.assertFalse(state.teslaLaneGate.chEnabled)

    adapter = make_adapter()
    adapter.observe_can([(BASE, [intent_frame("none"), lane_frame(1), auto_frame(12)])])
    self.assertFalse(self.published(adapter, BASE).laneChangeLeftAllowed)
    adapter.configure_ch(False, True)
    state = self.published(adapter, BASE)
    self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    self.assertFalse(state.teslaLaneGate.laneStatusSeen or state.teslaLaneGate.autoLaneStatusFresh)
    self.assertEqual((adapter.turn_signals.ch.received_ns, adapter.turn_signals.ch.armed), (0, False))

  def test_gate_decodes_fields_from_noisy_frames(self):
    for lane, request, auto, left_allowed, right_allowed in (
      (10, 0, 0, True, True), (1, 0, 0, False, False), (8, 0, 0, True, False), (9, 0, 0, False, True),
      (10, 20, 0, False, True), (10, 21, 0, True, False), (10, 0, 11, False, True), (10, 0, 14, True, False),
      (10, 0, 22, False, True), (10, 0, 24, True, False), (63, 31, 31, False, False), (0, 0, 0, True, True),
    ):
      with self.subTest(lane=lane, request=request, auto=auto):
        adapter = make_adapter()
        adapter.observe_can([(BASE, [lane_frame(lane, request), auto_frame(auto)])])
        state = self.published(adapter, BASE + 1)
        gate = state.teslaLaneGate
        self.assertEqual((gate.laneStatus, gate.requestStatus, gate.autoLaneStatus), (lane, request, auto))
        self.assertEqual((state.laneChangeLeftAllowed, state.laneChangeRightAllowed), (left_allowed, right_allowed))

  def test_independent_timestamps_and_expiry(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(1), intent_frame("none")]), (BASE + 500 * MS, [auto_frame(12)])])
    # Unrelated and other-CH frames do not renew 0x247.
    adapter.observe_can([(BASE + 700 * MS, [(0x331, bytes(8), 1), (0x24A, bytes(8), 1), (0x399, bytes(8), 1)])])
    gate = self.published(adapter, BASE + 760 * MS).teslaLaneGate
    self.assertEqual((gate.laneStatusFresh, gate.laneStatusSeen, gate.autoLaneStatusFresh), (False, True, True))
    self.assertEqual(gate.autoLaneStatus, 0)  # the 0x399 at +700 ms replaced the +500 ms sample
    gate = self.published(adapter, BASE + 1_451 * MS).teslaLaneGate
    self.assertFalse(gate.autoLaneStatusFresh)
    self.assertTrue(self.published(adapter, BASE + 2_699 * MS).teslaLaneGate.turnIntentFresh)
    self.assertFalse(self.published(adapter, BASE + 2_701 * MS).teslaLaneGate.turnIntentFresh)

  def test_wrong_length_or_bus_never_parses(self):
    for name, frame in (("1B 0x24A", intent_frame("left", dlc=1)), ("0B 0x24A", intent_frame("left", dlc=0)),
                        ("bus0 0x24A", intent_frame("left", src=0)), ("bus2 0x24A", intent_frame("left", src=2))):
      with self.subTest(name=name):
        adapter = make_adapter()
        adapter.observe_can([(BASE - 200 * MS, [intent_frame("none")]), (BASE - 10 * MS, [frame]), (BASE, stalk_frames())])
        self.assertEqual(self.turns(adapter), [])
        ch = adapter.turn_signals.ch
        self.assertEqual((ch.direction, ch.received_ns), ("none", BASE - 200 * MS))  # neither renewed nor parsed
        # A wrong-length same-ID frame on bus 1 disarms, so the next request needs a new neutral.
        self.assertEqual(ch.armed, frame[2] != 1)

    for name, frame in (("3B 0x399", auto_frame(14, dlc=3)), ("7B 0x399", auto_frame(14, dlc=7)),
                        ("7B 0x247", lane_frame(1, 21, dlc=7)), ("1B 0x247", lane_frame(1, 21, dlc=1)),
                        ("bus0 0x399", auto_frame(14, src=0)), ("bus2 0x399", auto_frame(14, src=2)),
                        ("bus0 0x247", lane_frame(1, 21, src=0)), ("bus2 0x247", lane_frame(1, 21, src=2))):
      with self.subTest(name=name):
        adapter = make_adapter()
        adapter.observe_can([(BASE, [lane_frame(10), auto_frame(0)]), (BASE + 100 * MS, [frame])])
        state = self.published(adapter, BASE + 100 * MS)
        gate = state.teslaLaneGate
        self.assertEqual((gate.laneStatus, gate.requestStatus, gate.autoLaneStatus), (10, 0, 0))
        self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
        self.assertEqual((adapter.lane_gate.lane_status_ns, adapter.lane_gate.auto_lane_status_ns), (BASE, BASE))  # not revoked
        self.assertEqual(gate.rejectedFrames, 1 if frame[2] == 1 else 0)

    adapter = make_adapter()  # vehicle-bus-only car: no 8-byte CH frames at all
    adapter.observe_can([(BASE, [intent_frame("left", dlc=1), auto_frame(14, dlc=3), stalk_frames()[0]])])
    state = self.published(adapter, BASE)
    self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    self.assertEqual(describe_lane_gate(state.teslaLaneGate, "Right"), ([], ["0x247 no valid data received"]))
    self.assertEqual((state.teslaLaneGate.turnIntentFresh, state.teslaLaneGate.rejectedFrames), (False, 2))

  def test_publishes_debug_fields(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE - 200 * MS, [intent_frame("none")]), (BASE - 10 * MS, [intent_frame("right")])])
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.chEnabled, gate.turnSignalEnabled, gate.turnIntent, gate.turnIntentFresh, gate.turnArmed,
                      gate.turnPending, gate.rejectedFrames), (True, True, 2, True, False, 2, 0))

  def test_service_params_select_ch_and_turn_signal(self):
    for ch, flag, ch_enabled, tx_enabled in ((True, True, True, True), (True, False, True, False),
                                             (False, True, False, False), (False, False, False, False)):
      with self.subTest(ch=ch, flag=flag):
        adapter = make_adapter(ch=not ch_enabled, turn_signal=False,
                               flags=TeslaFlagsSP.CH_TURN_SIGNAL if flag else TeslaFlagsSP.HAS_VEHICLE_BUS)
        adapter.service_params(FakeParams(TeslaChCan=ch))
        self.assertEqual((adapter.lane_gate.enabled, adapter.turn_signals.ch.enabled), (ch_enabled, tx_enabled))
