"""Wired bus 1 / BLE CH CAN (0x24A / 0x247 / 0x399 / 0x5D9 / 0x389) -> TeslaCardAdapter -> 0x249 and the lane gate."""
import itertools
import struct
import time
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from openpilot.cereal import messaging
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.sunnypilot.selfdrive.car.tesla import card_adapter
from openpilot.sunnypilot.selfdrive.car.tesla import ch_can_bled
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import CH_BLE_SOURCE as CH, CH_WIRED_PRIORITY_NS, TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import (CH_BUS1_REMAP, Action, Level, TurnNav, Verdict, describe_lane_gate, is_allowed,
                                                                    overtake_side_blocks, sm_fresh, valid_tesla_checksum)
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_turn_signals import BASE, MS, STEP, stock, warning
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signal_arbiter import Owner
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_CONFIRM_NS
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import read_maneuver

INTENT_RAW = {"invalid": 0, "none": 1, "left": 2, "right": 3}  # 1 = valid in-lane neutral, 0 = unavailable
LANE_FIELDS = (0x1F << 40) | (0x3F << 50) | (0xF << 12) | (0x7F << 16)
AUTO_FIELD = 0x1F << 46
AUTO_COUNTER_CHECKSUM = (0xF << 52) | (0xFF << 56)  # data[6] >> 4 rolling counter, data[7] checksum
AUTO_COUNTER = itertools.count()
ALL_BITS = (1 << 64) - 1


def test_ble_main_retries_in_process_with_backoff():
  # Bluetooth off or the ESP32 unpowered: notifications() raises. main() retries with a bounded backoff (a crash would
  # restart Python every 5 s and rescan for 10 s), re-reads the peer, and disarms card after every attempt.
  packet = struct.pack("<IBB8sBBI", 0x399, 8, 0, bytes(8), ch_can_bled.RX, 0, 1000)
  attempts = [TimeoutError("peer not found"), ConnectionError("Bluetooth is not powered"), [packet], TimeoutError("peer not found")]
  peers = []

  class Manager:
    def notifications(self, address, service, characteristic):
      peers.append(address)
      outcome = attempts.pop(0)
      if isinstance(outcome, Exception):
        raise outcome
      return iter(outcome)

  sent, sleeps = [], []

  def sleep(seconds):
    sleeps.append(seconds)
    if not attempts:
      raise KeyboardInterrupt

  pm = SimpleNamespace(send=lambda name, msg: sent.append(msg.valid))
  with (patch("openpilot.system.ui.lib.bluetooth_manager.BluetoothManager", Manager),
        patch.object(ch_can_bled, "Params", return_value=SimpleNamespace(get=lambda key, return_default=False: "AA:BB:CC:DD:EE:FF")),
        patch.object(ch_can_bled.messaging, "PubMaster", return_value=pm),
        patch.object(ch_can_bled.time, "sleep", side_effect=sleep)):
    try:
      ch_can_bled.main()
      raise AssertionError("main() returned")
    except KeyboardInterrupt:
      pass
  assert peers == ["AA:BB:CC:DD:EE:FF"] * 4
  assert sleeps == [1.0, 2.0, 1.0, 2.0]  # a link that delivered frames restarts the backoff
  assert sent == [False, False, True, False, False]


def test_ble_clock_regression_disarms_and_relay_recovers():
  def packet(source_ms, counter):
    address, data, _ = auto_frame(8, counter=counter, blindspot=(0, 0))
    return struct.pack("<IBB8sBBI", address, len(data), 0, data, ch_can_bled.RX, 0, source_ms)

  published = []
  packets = [packet(0xFFFFFFFF, 12), packet(0, 13), packet(100, 14), packet(10, 0), packet(11, 1)]
  with patch.object(ch_can_bled, "boottime_ns", side_effect=[BASE + t * MS for t in (0, 1, 101, 102, 103)]):
    ch_can_bled.relay(packets, lambda frame, stamp: published.append((frame["source_ms"] if frame else None, stamp)))
  assert published == [(0xFFFFFFFF, BASE), (0, BASE + MS), (100, BASE + 101 * MS), (None, 0), (11, BASE + 103 * MS)]


def intent_frame(direction, src=CH, dlc=8, noise=0xFC):
  # Only data[7] & 3 carries the intent; the other bits must not change it.
  data = bytes((0xA5,) * 7) + bytes(((noise & 0xFC) | INTENT_RAW[direction],))
  return (0x24A, data[8 - dlc:] if dlc else b"", src)


def lane_frame(lane, request=0, src=CH, dlc=8, noise=True, alc=0, report=0):
  value = (lane << 50) | (request << 40) | (alc << 12) | (report << 16) | ((ALL_BITS & ~LANE_FIELDS) if noise else 0)
  return (0x247, value.to_bytes(8, "little")[:dlc], src)


def visual_frame(direction="none", planner=0, offset=0, src=CH, dlc=8):
  value = (planner << 28) | (offset << 14) | (INTENT_RAW[direction] << 56)
  value |= ALL_BITS & ~((0xF << 28) | (0x3 << 14) | (0xFF << 56))  # noise outside the decoded fields
  return (0x24A, value.to_bytes(8, "little")[:dlc], src)


def car_log_frame(mux, left_raw=0, right_raw=0, alc=0, abort=0, src=CH, dlc=8):
  if mux == 4:
    value = 4 | (left_raw << 28) | (right_raw << 40) | (0x5A5 << 4) | (0x3FF << 52)  # in-lane fields as noise
  elif mux == 0:
    value = (abort << 11) | (alc << 15)
  else:
    value = mux | (0xFFF << 28) | (0xFFF << 40) | (0xF << 11) | (0x7 << 15)  # other muxes reuse these bits
  return (0x5D9, value.to_bytes(8, "little")[:dlc], src)


def status2_frame(raw, src=CH, dlc=8):
  value = (raw << 40) | (ALL_BITS & ~(0xFF << 40))
  return (0x389, value.to_bytes(8, "little")[:dlc], src)


def auto_frame(auto, src=CH, dlc=8, noise=True, counter=None, checksum_delta=0, blindspot=None):
  """A 0x399 with a valid checksum and the next rolling counter unless counter / checksum_delta say otherwise.
  blindspot: raw (left, right) DAS_blindSpotRear levels (bits 4..5 / 6..7); noise alone sets both to 3 (SNA)."""
  counter = next(AUTO_COUNTER) & 0xF if counter is None else counter
  value = (auto << 46) | (counter << 52) | ((ALL_BITS & ~(AUTO_FIELD | AUTO_COUNTER_CHECKSUM)) if noise else 0)
  if blindspot is not None:
    value = (value & ~(0xF << 4)) | blindspot[0] << 4 | blindspot[1] << 6
  data = bytearray(value.to_bytes(8, "little"))
  data[7] = (0x99 + 0x03 + sum(data[:7]) + checksum_delta) & 0xFF
  return (0x399, bytes(data[:dlc]), src)


def das_status_frame(left, right, src=2, dlc=8, counter=0, checksum_delta=0):
  """Native Panda bus 2 0x39B DAS_status: raw DAS_blindSpotRear{Left,Right} (bits 4..5 / 6..7), counter bits 52..55,
  Tesla additive checksum in data[7]. Other bits carry noise."""
  value = 0x0F | left << 4 | right << 6 | 0xA5 << 8 | counter << 52
  data = bytearray(value.to_bytes(8, "little"))
  data[7] = (0x9B + 0x03 + sum(data[:7]) + checksum_delta) & 0xFF
  return (0x39B, bytes(data[:dlc]), src)


def intent_burst(direction, end_ns, duration_ns=INTENT_CONFIRM_NS, extra=(), neutral=True):
  """CAN batches: a neutral 0.2 s before the window, then 10 Hz 0x24A intent for duration_ns ending at end_ns.
  extra frames ride in the last batch."""
  batches = [(end_ns - duration_ns - 200 * MS, [intent_frame("none")])] if neutral else []
  stamps = range(end_ns - duration_ns, end_ns + 1, STEP)
  return batches + [(stamp, [intent_frame(direction)] + (list(extra) if stamp == end_ns else [])) for stamp in stamps]


def stalk_frames():
  return [(0x249, stock(), 1), (0x311, warning(), 0)]


class SM(dict):
  pass


def no_nav_sm():
  """A SubMaster stand-in with no navStateSP data: manual-turn nav rules never block on it."""
  sm = SM()
  sm.valid = {"navStateSP": False}
  return sm


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    if key == "TeslaLaneNearSideDistance":
      return self.values.get(key, 3)
    return self.values.get(key, True if key.startswith("TeslaLane") else None)


def make_adapter(ch=True, turn_signal=True, flags=0):
  sm = SM(modelDataV2SP=SimpleNamespace(navLaneChange=0, navigationActive=False, navigationModel=False),
          modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState="off")))
  sm.valid = {"modelDataV2SP": True, "navStateSP": False, "modelV2": True}
  sm.updated = {"modelDataV2SP": False}
  sm.logMonoTime = {"modelDataV2SP": BASE, "modelV2": BASE}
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
        adapter.observe_can(intent_burst(direction, BASE - 10 * MS) + [(BASE, stalk_frames())])
        self.assertEqual(self.turns(adapter), [turn])
        self.assertEqual(self.turns(adapter, BASE + 10 * MS), [])  # one frame per fresh stock counter

  def test_intent_needs_neutral_first_and_same_batch_edge_counts(self):
    adapter = make_adapter()
    adapter.observe_can(intent_burst("left", BASE - 10 * MS, neutral=False) + [(BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [])
    adapter = make_adapter()
    burst = intent_burst("left", BASE - 10 * MS, neutral=False)
    burst[0][1].insert(0, intent_frame("none"))  # the neutral shares the first sample's batch
    adapter.observe_can(burst + [(BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [6])

  def test_short_or_interrupted_intent_never_pulses(self):
    cases = {"single": intent_burst("left", BASE - 10 * MS, 0), "0.4 s": intent_burst("left", BASE - 10 * MS, 400 * MS),
             "0.5 s": intent_burst("left", BASE - 10 * MS, 500 * MS),
             "none": intent_burst("left", BASE - 410 * MS, 300 * MS) + [(BASE - 360 * MS, [intent_frame("none")])] +
                     intent_burst("left", BASE - 10 * MS, 300 * MS, neutral=False),
             "invalid": intent_burst("left", BASE - 410 * MS, 300 * MS) + [(BASE - 310 * MS, [intent_frame("invalid")])] +
                        intent_burst("left", BASE - 10 * MS, 300 * MS, neutral=False),
             "gap": intent_burst("left", BASE - 710 * MS, 300 * MS) + intent_burst("left", BASE - 10 * MS, 300 * MS, neutral=False),
             "flip": intent_burst("right", BASE - 410 * MS, 300 * MS) +
                     intent_burst("left", BASE - 10 * MS, 300 * MS, neutral=False)}
    for name, batches in cases.items():
      with self.subTest(name=name):
        adapter = make_adapter()
        adapter.observe_can(batches + [(BASE, stalk_frames())])
        self.assertEqual(self.turns(adapter), [])
        ch = adapter.turn_signals.ch
        self.assertEqual(ch.pending, "none")
        self.assertEqual(ch.armed, name != "invalid")  # every sample was in order; only invalid needs a new neutral

  def test_turn_signal_switch_off_tracks_intent_but_never_sends(self):
    adapter = make_adapter(turn_signal=False)
    adapter.observe_can(intent_burst("left", BASE - 10 * MS) + [(BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [])
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.chEnabled, gate.turnSignalEnabled, gate.turnIntent, gate.turnIntentFresh), (True, False, 1, True))

  def test_ch_switch_off_ignores_and_clears_frames(self):
    adapter = make_adapter(ch=False)
    adapter.observe_can([(BASE - 800 * MS, [lane_frame(29), auto_frame(12)])] + intent_burst("left", BASE - 10 * MS) +
                        [(BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [])
    state = self.published(adapter, BASE)
    self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    self.assertEqual(describe_lane_gate(state.teslaLaneGate, "Left"), ([], ["0x247 no valid data received"]))
    self.assertFalse(state.teslaLaneGate.chEnabled)

    adapter = make_adapter()
    adapter.observe_can([(BASE, [intent_frame("none"), lane_frame(29), auto_frame(12)])])
    self.assertFalse(self.published(adapter, BASE).laneChangeLeftAllowed)
    adapter.configure_ch(False, True)
    state = self.published(adapter, BASE)
    self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    self.assertFalse(state.teslaLaneGate.laneStatusSeen or state.teslaLaneGate.autoLaneStatusFresh)
    self.assertEqual((adapter.turn_signals.ch.received_ns, adapter.turn_signals.ch.armed), (0, False))

    adapter = make_adapter()  # turning TeslaChCan off also forgets every diagnostic timestamp
    adapter.observe_can([(BASE, [visual_frame(planner=5), car_log_frame(4, 16), car_log_frame(0, alc=6), status2_frame(150)])])
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertTrue(gate.visualDebugFresh and gate.carLogMux4Fresh and gate.carLogMux0Fresh and gate.status2Fresh)
    adapter.configure_ch(False, True)
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertFalse(gate.visualDebugFresh or gate.carLogMux4Fresh or gate.carLogMux0Fresh or gate.status2Fresh)
    self.assertEqual((gate.leftLaneTargetDx, gate.ppOffsetDesiredM), (0.0, 0.0))

  def test_gate_decodes_fields_from_noisy_frames(self):
    for lane, request, auto, left_allowed, right_allowed in (
      (10, 0, 0, True, True), (1, 0, 0, True, True), (8, 0, 0, True, False), (9, 0, 0, False, True),
      (16, 0, 0, False, False), (14, 0, 0, False, False), (29, 0, 0, False, True), (30, 0, 0, True, False), (36, 0, 0, False, False),
      (10, 20, 0, False, True), (10, 21, 0, True, False), (10, 0, 11, False, True), (10, 0, 14, True, False),
      (10, 0, 22, False, True), (10, 0, 24, True, False), (63, 31, 31, True, True), (0, 0, 0, True, True),
    ):
      with self.subTest(lane=lane, request=request, auto=auto):
        adapter = make_adapter()
        adapter.observe_can([(BASE, [lane_frame(lane, request), auto_frame(auto)])])
        state = self.published(adapter, BASE + 1)
        gate = state.teslaLaneGate
        self.assertEqual((gate.laneStatus, gate.requestStatus, gate.autoLaneStatus), (lane, request, auto))
        self.assertEqual((state.laneChangeLeftAllowed, state.laneChangeRightAllowed), (left_allowed, right_allowed))

  def test_directional_availability_and_lane_marking_blocks(self):
    for lane, auto, expected in (
      (8, 8, (True, False)), (9, 8, (False, True)), (16, 8, (False, False)),
      (29, 8, (False, True)), (30, 8, (True, False)),
      # Fresh 10 Hz 0x247 permission outranks 2 Hz 0x399 NO_LANES / opposite-only; solid lines still block.
      (10, 6, (True, True)), (10, 7, (True, True)), (10, 8, (True, True)),
      (4, 6, (True, False)), (4, 7, (False, True)), (4, 1, (False, False)),
      (10, 21, (False, False)), (10, 26, (False, True)), (10, 27, (True, False)),
      (10, 1, (True, True)), (10, 5, (True, True)), (10, 31, (True, True)),
      (3, 8, (False, False)),
      (29, 6, (False, False)),
    ):
      with self.subTest(lane=lane, auto=auto):
        adapter = make_adapter()
        state = self.gate_state(adapter, [lane_frame(lane), auto_frame(auto), visual_frame("left", planner=5)])
        gate = state.teslaLaneGate
        self.assertEqual((gate.turnIntent, gate.plannerState), (1, 5))
        self.assertEqual((state.laneChangeLeftAllowed, state.laneChangeRightAllowed), expected)
        self.assertEqual(tuple(adapter.lane_gate.allows(Action.CH_0X24A, d, BASE + 1) for d in (-1, 1)), expected)
        if lane in (8, 9, 10, 16):
          self.assertFalse(state.laneChangeLeftObstacle or state.laneChangeRightObstacle)
          # No nav: CH lane-change blocks (no lane, solid line, one side only) never block a manual junction turn.
          self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
        if lane == 10:
          for side, allowed in zip(("Left", "Right"), expected, strict=True):
            blocks, _ = describe_lane_gate(gate, side)
            if allowed:
              self.assertEqual(blocks, [])
            else:
              self.assertTrue(blocks[0].startswith(f"0x399 lane change status={auto}: "))

        adapter.lane_gate.checks["TeslaLanePermissionCheck"] = False
        skipped = self.published(adapter, BASE + 1)
        self.assertTrue(skipped.laneChangeLeftAllowed and skipped.laneChangeRightAllowed)
        adapter.lane_gate.checks["TeslaLanePermissionCheck"] = True
        adapter.observe_can([(BASE + 1_000 * MS, [intent_frame("right")])])
        expired = self.published(adapter, BASE + 1_000 * MS + 1)
        self.assertTrue(expired.laneChangeLeftAllowed and expired.laneChangeRightAllowed)

  def test_independent_timestamps_and_expiry(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(1), intent_frame("none")]), (BASE + 500 * MS, [auto_frame(12)])])
    # Unrelated and other-CH frames do not renew 0x247.
    adapter.observe_can([(BASE + 700 * MS, [(0x331, bytes(8), 1), (0x24A, bytes(8), CH), auto_frame(0)])])
    gate = self.published(adapter, BASE + 760 * MS).teslaLaneGate
    self.assertEqual((gate.laneStatusFresh, gate.laneStatusSeen, gate.autoLaneStatusFresh), (False, True, True))
    self.assertEqual(gate.autoLaneStatus, 0)  # the 0x399 at +700 ms replaced the +500 ms sample
    gate = self.published(adapter, BASE + 1_701 * MS).teslaLaneGate
    self.assertFalse(gate.autoLaneStatusFresh)
    self.assertTrue(self.published(adapter, BASE + 2_699 * MS).teslaLaneGate.turnIntentFresh)
    self.assertFalse(self.published(adapter, BASE + 2_701 * MS).teslaLaneGate.turnIntentFresh)

  def test_wrong_length_or_bus_never_parses(self):
    for name, frame in (("1B 0x24A", intent_frame("left", dlc=1)), ("0B 0x24A", intent_frame("left", dlc=0)),
                        ("bus0 0x24A", intent_frame("left", src=0)), ("bus1 0x24A", intent_frame("left", src=1)),
                        ("bus2 0x24A", intent_frame("left", src=2))):
      with self.subTest(name=name):
        adapter = make_adapter()
        adapter.observe_can([(BASE - 200 * MS, [intent_frame("none")]), (BASE - 10 * MS, [frame]), (BASE, stalk_frames())])
        self.assertEqual(self.turns(adapter), [])
        ch = adapter.turn_signals.ch
        self.assertEqual((ch.direction, ch.received_ns), ("none", BASE - 200 * MS))  # neither renewed nor parsed
        # A wrong-length same-ID frame from the BLE source disarms, so the next request needs a new neutral.
        self.assertEqual(ch.armed, frame[2] != CH)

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
        self.assertEqual(gate.rejectedFrames, 1 if frame[2] == CH else 0)

    adapter = make_adapter()  # vehicle-bus-only car: no 8-byte CH frames at all
    adapter.observe_can([(BASE, [intent_frame("left", src=1, dlc=1), auto_frame(14, src=1, dlc=3), stalk_frames()[0]])])
    state = self.published(adapter, BASE)
    self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    self.assertEqual(describe_lane_gate(state.teslaLaneGate, "Right"), ([], ["0x247 no valid data received"]))
    self.assertEqual((state.teslaLaneGate.turnIntentFresh, state.teslaLaneGate.rejectedFrames), (False, 0))

  def test_publishes_debug_fields(self):
    adapter = make_adapter()
    adapter.observe_can(intent_burst("right", BASE - 10 * MS))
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
        # The params thread only snapshots; live state changes on the next card-thread entry point.
        self.assertEqual((adapter.lane_gate.enabled, adapter.turn_signals.ch.enabled), (not ch_enabled, False))
        adapter.observe_can([])
        self.assertEqual((adapter.lane_gate.enabled, adapter.turn_signals.ch.enabled), (ch_enabled, tx_enabled))

  def test_params_thread_never_mutates_live_ch_state(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE - 200 * MS, [lane_frame(9), car_log_frame(4, 16)])] + intent_burst("left", BASE - 10 * MS))
    adapter.service_params(FakeParams(TeslaChCan=False, TeslaLaneSideCheck=False, TeslaLaneNearSideDistance=5))
    gate, ch = adapter.lane_gate, adapter.turn_signals.ch
    self.assertEqual((gate.enabled, gate.lane_status_ns, ch.pending, gate.checks["TeslaLaneSideCheck"],
                      gate.near_side_distance_raw), (True, BASE - 200 * MS, "left", True, 48))
    entry_points = {"publish_state": lambda a: a.publish_state(messaging.new_message("carStateSP").carStateSP, BASE),
                    "control_sends": lambda a: a.control_sends(self.cs, self.cc, BASE),
                    "observe_can": lambda a: a.observe_can([])}
    for name, apply in entry_points.items():
      with self.subTest(entry_point=name):
        adapter = make_adapter()
        adapter.observe_can([(BASE - 200 * MS, [lane_frame(9)])] + intent_burst("left", BASE - 10 * MS))
        adapter.service_params(FakeParams(TeslaChCan=False, TeslaLaneSideCheck=False, TeslaLaneNearSideDistance=5))
        apply(adapter)
        gate, ch = adapter.lane_gate, adapter.turn_signals.ch
        self.assertEqual((gate.enabled, gate.lane_status_ns, ch.pending, gate.checks["TeslaLaneSideCheck"],
                          gate.near_side_distance_raw), (False, 0, "none", False, 80))
        gate.enabled = True  # a direct configure stays put: the same snapshot is applied only once
        adapter.observe_can([])
        self.assertTrue(gate.enabled)

  def test_invalid_intent_publishes_no_request_and_never_arms(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE - 200 * MS, [intent_frame("invalid")]), (BASE - 10 * MS, [intent_frame("left")]),
                         (BASE, stalk_frames())])
    self.assertEqual(self.turns(adapter), [])
    adapter.observe_can([(BASE + 10 * MS, [intent_frame("invalid")])])
    gate = self.published(adapter, BASE + 10 * MS).teslaLaneGate
    self.assertEqual((gate.turnIntent, gate.turnIntentFresh, gate.turnArmed, gate.turnPending), (0, True, False, 0))

  def test_can_now_ns_is_the_pandad_can_clock(self):
    if hasattr(time, "CLOCK_BOOTTIME"):
      self.assertLess(abs(card_adapter.can_now_ns() - time.clock_gettime_ns(time.CLOCK_BOOTTIME)), 50 * MS)

  def test_suspend_offset_can_clock_ahead_of_submaster_clock(self):
    # pandad stamps can with CLOCK_BOOTTIME; after a 10 s suspend it runs 10 s ahead of CLOCK_MONOTONIC (SubMaster).
    mono = time.monotonic_ns()
    boot = mono + 10_000 * MS
    adapter = make_adapter()
    adapter.observe_can(intent_burst("left", boot - 10 * MS, extra=(lane_frame(30), auto_frame(0), status2_frame(150))) +
                        [(boot, stalk_frames())])
    with patch.object(card_adapter, "can_now_ns", return_value=boot + 5 * MS):
      state = self.published(adapter, None)
      gate = state.teslaLaneGate
      self.assertEqual((gate.laneStatusFresh, gate.autoLaneStatusFresh, gate.status2Fresh, gate.turnIntentFresh),
                       (True, True, True, True))
      self.assertTrue(state.laneChangeLeftAllowed and not state.laneChangeRightAllowed)
      sends = adapter.control_sends(self.cs, self.cc)
    self.assertEqual([s.dat[2] & 15 for s in sends if s.address == 0x249], [6])

    # Navigation lane change: model freshness uses the SubMaster clock, CAN freshness the CAN clock.
    for sm_now, expected in ((mono + 50 * MS, [2]), (None, [])):
      with self.subTest(sm_now=sm_now):
        adapter = make_adapter()
        adapter.turn_signals.nav_enabled = True
        sm = adapter.sm
        sm["modelDataV2SP"] = SimpleNamespace(navLaneChange=1, navigationActive=True, navigationModel=True)
        sm.updated["modelDataV2SP"], sm.logMonoTime["modelDataV2SP"] = True, mono
        adapter.observe_can([(boot, [lane_frame(10)] + stalk_frames())])
        sends = adapter.control_sends(self.cs, self.cc, boot + 5 * MS, sm_now_ns=sm_now)
        self.assertEqual([s.dat[2] & 15 for s in sends if s.address == 0x249], expected)

  def gate_state(self, adapter, frames, now=BASE + 1, **checks):
    adapter.lane_gate.checks.update(checks)
    adapter.observe_can([(BASE, frames)])
    return self.published(adapter, now)

  def test_0x247_side_obstacle_request_codes(self):
    # 7/8/10 left and 12/13/15 right: ultrasound / blind-spot camera / both blocked. TeslaLaneSideCheck owns them.
    for request, side in ((7, "Left"), (8, "Left"), (10, "Left"), (12, "Right"), (13, "Right"), (15, "Right")):
      other = "Right" if side == "Left" else "Left"
      with self.subTest(request=request):
        adapter = make_adapter()
        state = self.gate_state(adapter, [lane_frame(10, request), auto_frame(0)])
        self.assertFalse(getattr(state, f"laneChange{side}Allowed"))
        self.assertTrue(getattr(state, f"laneChange{other}Allowed"))
        self.assertTrue(getattr(state, f"laneChange{side}Obstacle"))
        self.assertFalse(getattr(state, f"laneChange{other}Obstacle"))
        self.assertTrue(getattr(state, f"laneTurn{side}Blocked"))
        self.assertFalse(getattr(state, f"laneTurn{other}Blocked"))
        direction = -1 if side == "Left" else 1
        self.assertFalse(adapter.lane_gate.allows(Action.CH_0X24A, direction, BASE + 1))
        self.assertTrue(adapter.lane_gate.allows(Action.CH_0X24A, -direction, BASE + 1))
        blocks, _ = describe_lane_gate(state.teslaLaneGate, side)
        self.assertEqual(len(blocks), 1)
        self.assertTrue(blocks[0].startswith(f"0x247 request status={request}: {side} "), blocks)

        # The slow-target switch does not own side obstacles; the side switch does.
        state = self.gate_state(make_adapter(), [lane_frame(10, request)], TeslaLaneRequestCheck=False)
        self.assertFalse(getattr(state, f"laneChange{side}Allowed"))
        adapter = make_adapter()
        state = self.gate_state(adapter, [lane_frame(10, request)], TeslaLaneSideCheck=False)
        self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
        self.assertFalse(state.laneChangeLeftObstacle or state.laneChangeRightObstacle)
        self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
        self.assertTrue(adapter.lane_gate.allows(Action.CH_0X24A, direction, BASE + 1))
        _, ignored = describe_lane_gate(state.teslaLaneGate, side)
        self.assertTrue(any(reason.startswith(f"0x247 request status={request}: ") for reason in ignored), ignored)

  def test_0x247_camera_invalid_and_lane_type_are_not_side_obstacles(self):
    for request in (9, 14):
      with self.subTest(request=request):
        adapter = make_adapter()
        state = self.gate_state(adapter, [lane_frame(10, request), auto_frame(0)])
        self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
        self.assertFalse(state.laneChangeLeftObstacle or state.laneChangeRightObstacle)
        self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
        self.assertTrue(adapter.lane_gate.allows(Action.CH_0X24A, -1, BASE + 1) and adapter.lane_gate.allows(Action.CH_0X24A, 1, BASE + 1))
        for side in ("Left", "Right"):
          self.assertEqual(describe_lane_gate(state.teslaLaneGate, side), ([], []))
    # 11/16 (lane marking type) block that side's lane-change start under TeslaLanePermissionCheck without flagging a side obstacle;
    # they never block a manual junction turn.
    for request, blocked_side, expected in ((11, "Left", (False, True)), (16, "Right", (True, False))):
      with self.subTest(request=request):
        adapter = make_adapter()
        state = self.gate_state(adapter, [lane_frame(10, request), auto_frame(0)])
        self.assertEqual((state.laneChangeLeftAllowed, state.laneChangeRightAllowed), expected)
        self.assertFalse(state.laneChangeLeftObstacle or state.laneChangeRightObstacle)
        self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
        blocks, _ = describe_lane_gate(state.teslaLaneGate, blocked_side)
        self.assertTrue(blocks and blocks[0].startswith(f"0x247 request status={request}: "), blocks)
        adapter.lane_gate.checks["TeslaLanePermissionCheck"] = False
        skipped = self.published(adapter, BASE + 1)
        self.assertTrue(skipped.laneChangeLeftAllowed and skipped.laneChangeRightAllowed)

  def test_0x247_slow_target_keeps_request_switch_and_is_not_an_obstacle(self):
    for request, side in ((20, "Left"), (21, "Right")):
      with self.subTest(request=request):
        state = self.gate_state(make_adapter(), [lane_frame(10, request)])
        self.assertFalse(getattr(state, f"laneChange{side}Allowed"))
        # A slow target blocks the start only; it is not a physical obstacle, so it never aborts a lane change mid-way.
        self.assertFalse(state.laneChangeLeftObstacle or state.laneChangeRightObstacle)
        self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
        self.assertEqual(describe_lane_gate(state.teslaLaneGate, side)[0],
                         [f"0x247 request status={request}: {side} target vehicle too slow"])
        state = self.gate_state(make_adapter(), [lane_frame(10, request)], TeslaLaneSideCheck=False)
        self.assertFalse(getattr(state, f"laneChange{side}Allowed"))
        state = self.gate_state(make_adapter(), [lane_frame(10, request)], TeslaLaneRequestCheck=False)
        self.assertTrue(getattr(state, f"laneChange{side}Allowed"))

  def test_0x399_checksum_and_rolling_counter(self):
    capture = bytes.fromhex("0108ff80b0443149")  # real HW4 bus 1 0x399: checksum 0x49, counter 3
    self.assertTrue(valid_tesla_checksum(0x399, capture))
    self.assertEqual((capture[6] >> 4, (int.from_bytes(capture, "little") >> 46) & 0x1F), (3, 5))
    for k in range(8):
      self.assertFalse(valid_tesla_checksum(0x399, capture[:k] + bytes((capture[k] ^ 0x10,)) + capture[k + 1:]))
    self.assertFalse(valid_tesla_checksum(0x399, capture[:7]))
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10), (0x399, capture, CH)])])
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.autoLaneStatus, gate.autoLaneStatusFresh, gate.rejectedFrames), (5, True, 0))

    # A fresh left obstacle veto survives a corrupt or replayed clear.
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10), auto_frame(11, counter=5)])])
    for k, frame in enumerate((auto_frame(0, counter=6, checksum_delta=1), auto_frame(0, counter=5), auto_frame(0, counter=5, noise=False))):
      with self.subTest(frame=frame[1].hex()):
        now = BASE + (k + 1) * 100 * MS
        adapter.observe_can([(now, [lane_frame(10), frame])])
        state = self.published(adapter, now)
        self.assertEqual((state.teslaLaneGate.autoLaneStatus, state.teslaLaneGate.rejectedFrames), (11, k + 1))
        self.assertFalse(state.laneChangeLeftAllowed or adapter.lane_gate.allows(Action.CH_0X24A, -1, now))
        self.assertEqual(adapter.lane_gate.auto_lane_status_ns, BASE)  # not renewed
    self.assertFalse(self.published(adapter, BASE + 1_001 * MS).teslaLaneGate.autoLaneStatusFresh)
    adapter.observe_can([(BASE + 1_050 * MS, [lane_frame(10), auto_frame(11, counter=5)])])  # stale: same counter is a new frame
    state = self.published(adapter, BASE + 1_050 * MS)
    self.assertEqual((state.teslaLaneGate.autoLaneStatusFresh, state.laneChangeLeftAllowed, state.teslaLaneGate.rejectedFrames),
                     (True, False, 3))
    adapter.observe_can([(BASE + 1_150 * MS, [lane_frame(10), auto_frame(0, counter=6)])])
    state = self.published(adapter, BASE + 1_150 * MS)
    self.assertEqual((state.teslaLaneGate.autoLaneStatus, state.laneChangeLeftAllowed, adapter.ch_intake.auto_lane_counter), (0, True, 6))
    adapter.configure_ch(False, True)
    self.assertIsNone(adapter.ch_intake.auto_lane_counter)

  def test_replay_freshness_uses_log_time(self):
    # Replay: recv_time is host time, sm_now_ns is recorded log time; live keeps recv_time (immune to BOOTTIME skew).
    sm = SimpleNamespace(valid={'navStateSP': True}, logMonoTime={'navStateSP': BASE}, recv_time={'navStateSP': 1.0})
    self.assertFalse(sm_fresh(sm, 'navStateSP', BASE + 100 * MS, 500 * MS))
    self.assertTrue(sm_fresh(sm, 'navStateSP', BASE + 100 * MS, 500 * MS, prefer_log_time=True))
    self.assertFalse(sm_fresh(sm, 'navStateSP', BASE + 600 * MS, 500 * MS, prefer_log_time=True))
    adapter = TeslaCardAdapter("tesla", SimpleNamespace(CS=None), sm, prefer_log_time=True)
    self.assertTrue(adapter.lane_gate.prefer_log_time and adapter.turn_signals.prefer_log_time)
    self.assertFalse(make_adapter().lane_gate.prefer_log_time or make_adapter().turn_signals.prefer_log_time)

  def test_0x399_counter_must_move_forward_modulo_16(self):
    # 4 (clear) -> 5 (left obstacle) -> 4 (a delayed clear, step 15): the obstacle veto stays.
    adapter = make_adapter()
    for k, (auto, counter) in enumerate(((0, 4), (11, 5), (0, 4))):
      adapter.observe_can([(BASE + k * 100 * MS, [lane_frame(10), auto_frame(auto, counter=counter)])])
    state = self.published(adapter, BASE + 200 * MS)
    self.assertEqual((state.teslaLaneGate.autoLaneStatus, state.teslaLaneGate.rejectedFrames), (11, 1))
    self.assertFalse(state.laneChangeLeftAllowed or adapter.lane_gate.allows(Action.CH_0X24A, -1, BASE + 200 * MS))
    self.assertEqual((adapter.ch_intake.auto_lane_counter, adapter.lane_gate.auto_lane_status_ns), (5, BASE + 100 * MS))

    # Forward steps 1..7 are accepted (the 15 -> 0 wrap, up to 6 lost frames); 0 and 8..15 are rejected while fresh.
    for previous, counter, accepted in ((15, 0, True), (14, 1, True), (3, 10, True), (3, 11, False), (9, 9, False), (0, 15, False)):
      with self.subTest(previous=previous, counter=counter):
        adapter = make_adapter()
        adapter.observe_can([(BASE, [lane_frame(10), auto_frame(11, counter=previous)])])
        adapter.observe_can([(BASE + 50 * MS, [lane_frame(10), auto_frame(0, counter=counter)])])
        gate = self.published(adapter, BASE + 50 * MS).teslaLaneGate
        self.assertEqual((gate.autoLaneStatus, gate.rejectedFrames), (0, 0) if accepted else (11, 1))

    # Once stale, any valid-checksum frame resyncs, even one that would read as a step back.
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10), auto_frame(11, counter=5)])])
    adapter.observe_can([(BASE + 1_050 * MS, [lane_frame(10), auto_frame(0, counter=4)])])
    gate = self.published(adapter, BASE + 1_050 * MS).teslaLaneGate
    self.assertEqual((gate.autoLaneStatus, gate.autoLaneStatusFresh, gate.rejectedFrames, adapter.ch_intake.auto_lane_counter),
                     (0, True, 0, 4))

  def test_0x399_new_side_and_ttc_codes(self):
    for auto, side, key, reason in ((15, "Left", "TeslaLaneSideCheck", "Aborted: left-side obstacle present"),
                                    (16, "Right", "TeslaLaneSideCheck", "Aborted: right-side obstacle present"),
                                    (23, "Left", "TeslaLaneTtcCheck", "Left-side TTC and ultrasonic restriction"),
                                    (25, "Right", "TeslaLaneTtcCheck", "Right-side TTC and ultrasonic restriction")):
      other = "Right" if side == "Left" else "Left"
      with self.subTest(auto=auto):
        adapter = make_adapter()
        state = self.gate_state(adapter, [lane_frame(10), auto_frame(auto)])
        self.assertFalse(getattr(state, f"laneChange{side}Allowed"))
        self.assertTrue(getattr(state, f"laneChange{other}Allowed"))
        self.assertTrue(getattr(state, f"laneChange{side}Obstacle") and getattr(state, f"laneTurn{side}Blocked"))
        self.assertFalse(getattr(state, f"laneChange{other}Obstacle") or getattr(state, f"laneTurn{other}Blocked"))
        self.assertFalse(adapter.lane_gate.allows(Action.CH_0X24A, -1 if side == "Left" else 1, BASE + 1))
        self.assertEqual(describe_lane_gate(state.teslaLaneGate, side)[0], [f"0x399 lane change status={auto}: {reason}"])
        for wrong in {"TeslaLaneSideCheck", "TeslaLaneFrontCheck", "TeslaLaneTtcCheck", "TeslaLaneRequestCheck"} - {key}:
          state = self.gate_state(make_adapter(), [lane_frame(10), auto_frame(auto)], **{wrong: False})
          self.assertFalse(getattr(state, f"laneChange{side}Allowed"), wrong)
        state = self.gate_state(make_adapter(), [lane_frame(10), auto_frame(auto)], **{key: False})
        self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
        self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
        self.assertEqual(describe_lane_gate(state.teslaLaneGate, side)[1], [f"0x399 lane change status={auto}: {reason}"])

  def test_diagnostic_fields_decode_without_gating(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE - 200 * MS, [visual_frame("none")]),
                         (BASE, [visual_frame("left", planner=5, offset=2), lane_frame(10, alc=6, report=8),
                                 car_log_frame(4, left_raw=20, right_raw=0),
                                 (0x5D9, bytes.fromhex("1003030000000000"), CH),  # real HW4 mux 0 capture
                                 status2_frame(128 + 25)])])
    state = self.published(adapter, BASE + 1)
    gate = state.teslaLaneGate
    self.assertEqual((gate.plannerState, gate.offsetSide, gate.visualDebugFresh), (5, 2, True))
    self.assertEqual((gate.alcInternalState, gate.behaviorReport), (6, 8))
    self.assertEqual((gate.leftLaneTargetDx, gate.rightLaneTargetDx, gate.carLogMux4Fresh), (1.25, 0.0, True))
    self.assertEqual((gate.carLogAlcState, gate.carLogAlcAbortReason, gate.carLogMux0Fresh), (6, 0, True))
    self.assertAlmostEqual(gate.ppOffsetDesiredM, 0.25, places=5)
    self.assertTrue(gate.status2Fresh)
    self.assertEqual(gate.rejectedFrames, 0)
    # The 8-byte 0x24A still drives turn intent. Only the 1.25 m mux 4 target blocks (left, 3 m default); other diagnostics never do.
    self.assertEqual((adapter.turn_signals.ch.direction, gate.turnIntentFresh), ("left", True))
    self.assertTrue(not state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    # The 1.25 m left near-side target holds the lane-change start only, never a junction / manual turn.
    self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)

    adapter.observe_can([(BASE + 10 * MS, [car_log_frame(0, alc=3, abort=9), car_log_frame(4, 4095, 3), status2_frame(100)])])
    gate = self.published(adapter, BASE + 11 * MS).teslaLaneGate
    self.assertEqual((gate.carLogAlcState, gate.carLogAlcAbortReason), (3, 9))
    self.assertEqual((gate.leftLaneTargetDx, gate.rightLaneTargetDx), (4095 * 0.0625, 3 * 0.0625))
    self.assertAlmostEqual(gate.ppOffsetDesiredM, -0.28, places=5)

  def test_diagnostic_freshness_windows_are_independent(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE, [car_log_frame(4, 16, 32), visual_frame(planner=6), status2_frame(128)]),
                         (BASE + 1_000 * MS, [car_log_frame(0, alc=2, abort=1)])])
    # Muxes 1/2/3 are valid frames that refresh neither mux 0 nor mux 4 and are not rejected.
    adapter.observe_can([(BASE + 2_000 * MS, [car_log_frame(1), car_log_frame(2), car_log_frame(3)])])
    gate = self.published(adapter, BASE + 2_500 * MS).teslaLaneGate
    self.assertEqual((gate.carLogMux4Fresh, gate.carLogMux0Fresh, gate.rejectedFrames), (True, True, 0))
    self.assertEqual((gate.leftLaneTargetDx, gate.rightLaneTargetDx, gate.carLogAlcState, gate.carLogAlcAbortReason),
                     (1.0, 2.0, 2, 1))  # mux 1/2/3 payloads did not overwrite the decoded values
    self.assertFalse(gate.visualDebugFresh or gate.status2Fresh)  # 750 ms windows
    self.assertEqual((gate.plannerState, gate.ppOffsetDesiredM), (6, 0.0))  # stale values stay readable
    gate = self.published(adapter, BASE + 2_501 * MS).teslaLaneGate
    self.assertEqual((gate.carLogMux4Fresh, gate.carLogMux0Fresh), (False, True))
    self.assertFalse(self.published(adapter, BASE + 3_501 * MS).teslaLaneGate.carLogMux0Fresh)

    adapter = make_adapter()
    adapter.observe_can([(BASE, [visual_frame(planner=5), status2_frame(140)])])
    gate = self.published(adapter, BASE + 750 * MS).teslaLaneGate
    self.assertTrue(gate.visualDebugFresh and gate.status2Fresh)
    gate = self.published(adapter, BASE + 751 * MS).teslaLaneGate
    self.assertFalse(gate.visualDebugFresh or gate.status2Fresh)

  def test_diagnostic_wrong_length_or_bus_never_parses(self):
    for name, frame in (("7B 0x5D9", car_log_frame(4, 99, 99, dlc=7)), ("3B 0x389", status2_frame(200, dlc=3)),
                        ("1B 0x24A", visual_frame("left", planner=7, offset=3, dlc=1)),
                        ("bus0 0x5D9", car_log_frame(4, 99, 99, src=0)), ("bus2 0x389", status2_frame(200, src=2)),
                        ("bus0 0x24A", visual_frame("left", planner=7, offset=3, src=0))):
      with self.subTest(name=name):
        adapter = make_adapter()
        adapter.observe_can([(BASE, [visual_frame(planner=5, offset=1), car_log_frame(4, 16, 32), status2_frame(150)]),
                             (BASE + 100 * MS, [frame])])
        gate = self.published(adapter, BASE + 100 * MS).teslaLaneGate
        self.assertEqual((gate.plannerState, gate.offsetSide, gate.leftLaneTargetDx, gate.rightLaneTargetDx),
                         (5, 1, 1.0, 2.0))
        self.assertAlmostEqual(gate.ppOffsetDesiredM, 0.22, places=5)
        self.assertTrue(gate.visualDebugFresh and gate.carLogMux4Fresh and gate.status2Fresh)  # not revoked
        self.assertEqual(gate.rejectedFrames, 1 if frame[2] == CH else 0)
        # Neither renewed: the 750 ms window still runs from BASE.
        self.assertFalse(self.published(adapter, BASE + 751 * MS).teslaLaneGate.visualDebugFresh)

  def test_0x239_lanes_real_hw4_captures(self):
    adapter = make_adapter()
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.lanesFresh, gate.virtualLaneWidth, gate.virtualLaneC0), (False, 0.0, 0.0))  # never seen: zero
    for k, (payload, expected) in enumerate((
      ("0000647d7d7df080", (False, False, 2.0, 0, 0.0, 0, 0, 3, 3)),
      ("52225b7e7b7dfab0", (False, True, 3.5625, 34, -0.315, 2, 2, 3, 3)),
      ("0127898b5c7df0d0", (True, False, 2.0, 39, 1.295, 0, 0, 3, 3)),
    )):
      with self.subTest(payload=payload):
        now = BASE + k * 100 * MS
        adapter.observe_can([(now, [(0x239, bytes.fromhex(payload), CH)])])
        gate = self.published(adapter, now + 750 * MS).teslaLaneGate
        decoded = (gate.leftLaneExists, gate.rightLaneExists, gate.virtualLaneWidth, gate.virtualLaneViewRange,
                   gate.virtualLaneC0, gate.leftLineUsage, gate.rightLineUsage, gate.leftFork, gate.rightFork)
        self.assertTrue(gate.lanesFresh)
        self.assertEqual(decoded[:2] + decoded[3:4] + decoded[5:], expected[:2] + expected[3:4] + expected[5:])
        self.assertAlmostEqual(decoded[2], expected[2], places=5)
        self.assertAlmostEqual(decoded[4], expected[4], places=5)
    gate = self.published(adapter, BASE + 951 * MS).teslaLaneGate
    self.assertFalse(gate.lanesFresh)
    self.assertEqual(gate.virtualLaneViewRange, 39)  # stale values stay readable
    adapter.observe_can([(BASE + 1_000 * MS, [(0x239, bytes(7), CH), (0x239, bytes(8), 0)])])  # short / foreign: never parsed
    gate = self.published(adapter, BASE + 1_000 * MS).teslaLaneGate
    self.assertEqual((gate.lanesFresh, gate.virtualLaneViewRange, gate.rejectedFrames), (False, 39, 1))

  def test_0x5d9_mux4_in_lane_targets_real_hw4_captures(self):
    for payload, lead, second, left, right, vx in (("84101c2126006021", 16.5, 17.75, 38.125, 0.0, 2.3),
                                                   ("842843832e00201f", 40.5, 52.1875, 46.5, 0.0, -1.3)):
      with self.subTest(payload=payload):
        adapter = make_adapter()
        adapter.observe_can([(BASE, [(0x5D9, bytes.fromhex(payload), CH)])])
        gate = self.published(adapter, BASE).teslaLaneGate
        self.assertEqual((gate.carLogMux4Fresh, gate.leadTargetDx, gate.secondLeadTargetDx, gate.leftLaneTargetDx,
                          gate.rightLaneTargetDx, gate.leadTargetVxRelValid), (True, lead, second, left, right, True))
        self.assertAlmostEqual(gate.leadTargetVxRel, vx, places=4)
    for value, valid in ((4 | (0x3FF << 52), False), (4 | (16 << 4), False)):  # no lead or vx raw 0: invalid, 0 m/s
      adapter = make_adapter()
      adapter.observe_can([(BASE, [(0x5D9, value.to_bytes(8, "little"), CH)])])
      gate = self.published(adapter, BASE).teslaLaneGate
      self.assertEqual((gate.leadTargetVxRelValid, gate.leadTargetVxRel), (valid, 0.0))

  def test_gps_sample_ages(self):
    adapter = make_adapter()
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.gpsPositionAgeMs, gate.gpsMotionAgeMs), (0, 0))  # never seen
    adapter.observe_can([(BASE, [(0x309, bytes(8), CH)]), (BASE + 300 * MS, [(0x2F8, bytes(8), CH)])])
    gate = self.published(adapter, BASE + 1_234 * MS + 999).teslaLaneGate
    self.assertEqual((gate.gpsPositionAgeMs, gate.gpsMotionAgeMs), (1_234, 934))
    gate = self.published(adapter, BASE - 1).teslaLaneGate  # publish clock behind the frame: clamped to 0
    self.assertEqual(gate.gpsPositionAgeMs, 0)
    gate = self.published(adapter, BASE + 10_000_000 * 1_000 * MS).teslaLaneGate
    self.assertEqual(gate.gpsPositionAgeMs, 0xFFFFFFFF)  # saturates instead of wrapping


class TestNativeBlindSpot(TestCase):
  """Blind spot comes only from native Panda bus 2 0x39B DAS_status; BLE 0x399 blind-spot bits are ignored."""

  def published(self, adapter, now):
    state = messaging.new_message("carStateSP").carStateSP
    adapter.publish_state(state, now)
    return state

  def test_bus2_0x39b_levels_drive_verdicts(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10), auto_frame(8, blindspot=(0, 0)), das_status_frame(2, 1)])])
    state = self.published(adapter, BASE)
    gate = state.teslaLaneGate
    self.assertEqual((gate.blindSpotLevelLeft, gate.blindSpotLevelRight), (2, 1))
    self.assertEqual((gate.blindSpotClearLeft, gate.blindSpotClearRight), (False, False))
    self.assertEqual((state.laneChangeLeftAllowed, state.laneChangeRightAllowed), (False, False))
    self.assertEqual((state.laneChangeLeftObstacle, state.laneChangeRightObstacle), (True, True))
    self.assertEqual((state.laneTurnLeftBlocked, state.laneTurnRightBlocked), (True, True))
    snap = adapter.lane_gate.snapshot(BASE)
    self.assertEqual((snap.blindSpotWarnLeft, snap.blindSpotWarnRight, snap.blindSpotLevelLeft, snap.blindSpotLevelRight),
                     (True, True, 2, 1))

  def test_ble_0x399_blindspot_bits_never_warn_or_clear(self):
    # 0x399 says warning level 2 on both sides; native 0x39B says clear: native wins, the BLE bits are ignored.
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10), auto_frame(8, blindspot=(2, 2)), das_status_frame(0, 0)])])
    state = self.published(adapter, BASE)
    gate = state.teslaLaneGate
    self.assertEqual((gate.blindSpotLevelLeft, gate.blindSpotLevelRight), (0, 0))
    self.assertEqual((gate.blindSpotClearLeft, gate.blindSpotClearRight), (True, True))
    self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)
    self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
    # 0x399 clear without any native 0x39B: never an affirmative clear.
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10), auto_frame(8, blindspot=(0, 0))])])
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.blindSpotClearLeft, gate.blindSpotClearRight), (False, False))
    snap = adapter.lane_gate.snapshot(BASE)
    self.assertIn("blindspot_stale", overtake_side_blocks(snap, "Left"))  # fresh 0x399 does not stand in for 0x39B

  def test_invalid_or_wrong_bus_0x39b_is_ignored(self):
    for name, frame in (("bad checksum", das_status_frame(2, 2, checksum_delta=1)), ("7 bytes", das_status_frame(2, 2, dlc=7)),
                        ("bus 0", das_status_frame(2, 2, src=0)), ("bus 1", das_status_frame(2, 2, src=1)),
                        ("BLE", das_status_frame(2, 2, src=CH)), ("bus 2 + 128", das_status_frame(2, 2, src=130))):
      with self.subTest(name=name):
        adapter = make_adapter()
        adapter.observe_can([(BASE, [lane_frame(10), frame])])
        state = self.published(adapter, BASE)
        gate = state.teslaLaneGate
        self.assertEqual((gate.blindSpotLevelLeft, gate.blindSpotLevelRight, gate.blindSpotClearLeft), (0, 0, False))
        self.assertTrue(state.laneChangeLeftAllowed and state.laneChangeRightAllowed)

  def test_sna_and_freshness(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10), das_status_frame(3, 0)])])
    gate = self.published(adapter, BASE).teslaLaneGate
    self.assertEqual((gate.blindSpotLevelLeft, gate.blindSpotClearLeft, gate.blindSpotClearRight), (0, False, True))
    snap = adapter.lane_gate.snapshot(BASE)
    self.assertEqual(overtake_side_blocks(snap, "Left"), ("blindspot_unconfirmed",))
    self.assertEqual(overtake_side_blocks(snap, "Right"), ())  # fresh 0x247 10 and native clear; 0x399 never seen
    adapter.observe_can([(BASE + 100 * MS, [das_status_frame(2, 0)])])
    adapter.observe_can([(BASE + 50 * MS, [das_status_frame(0, 0)])])  # older frame never replaces the newer one
    self.assertEqual(self.published(adapter, BASE + 100 * MS).teslaLaneGate.blindSpotLevelLeft, 2)
    gate = self.published(adapter, BASE + 1_100 * MS).teslaLaneGate
    self.assertEqual(gate.blindSpotLevelLeft, 2)  # exactly 1 s old: still fresh
    gate = self.published(adapter, BASE + 1_101 * MS).teslaLaneGate
    self.assertEqual((gate.blindSpotLevelLeft, gate.blindSpotClearLeft, gate.blindSpotClearRight), (0, False, False))
    self.assertEqual(overtake_side_blocks(adapter.lane_gate.snapshot(BASE + 1_101 * MS), "Right"), ("blindspot_stale",))


class TestBleCoalescedPackets(TestCase):
  """ESP32 may coalesce N 20-byte records into one notification; legacy 16 / 20-byte single records still decode."""

  @staticmethod
  def record(address, source_ms, record_type=ch_can_bled.RX, status=0, data=bytes(8)):
    return struct.pack("<IBB8sBBI", address, len(data), 0, data, record_type, status, source_ms)

  def test_decode_notifications_lengths(self):
    legacy = struct.pack("<IBB8sH", 0x247, 8, 0, bytes(8), 0)
    self.assertEqual([f["id"] for f in ch_can_bled.decode_notifications(legacy)], [0x247])
    self.assertEqual(ch_can_bled.decode_notification(legacy)["id"], 0x247)  # single-record API kept
    for n in range(1, 13):
      with self.subTest(n=n):
        packet = b"".join(self.record(0x247 + i, 1000 + i) for i in range(n))
        self.assertEqual(len(packet), 20 * n)
        frames = ch_can_bled.decode_notifications(packet)
        self.assertEqual([(f["id"], f["source_ms"]) for f in frames], [(0x247 + i, 1000 + i) for i in range(n)])
    for size in (0, 15, 17, 19, 21, 32, 36, 39, 41):
      with self.subTest(size=size), self.assertRaises(ValueError):
        ch_can_bled.decode_notifications(bytes(size))
    with self.assertRaises(ValueError):  # one invalid record rejects the whole packet
      ch_can_bled.decode_notifications(self.record(0x247, 1) + self.record(0x247, 2, status=1))
    with self.assertRaises(ValueError):  # 16-byte legacy records are never coalesced
      ch_can_bled.decode_notification(self.record(0x247, 1) * 2)

  def test_relay_publishes_every_record_in_order(self):
    published = []
    packets = [self.record(0x247, 100) + self.record(0x399, 101) + self.record(0x123, 102) + self.record(0x24A, 103),
               bytes(30),  # corrupt notification: dropped, the stream continues
               self.record(0x5D9, 104) + self.record(0, 0, record_type=ch_can_bled.BOOT) + self.record(0x247, 5)]
    stamps = iter(BASE + i * MS for i in range(100))
    with patch.object(ch_can_bled, "boottime_ns", side_effect=lambda: next(stamps)):
      ch_can_bled.relay(packets, lambda frame, stamp: published.append(frame["id"] if frame else None))
    self.assertEqual(published, [0x247, 0x399, 0x24A, 0x5D9, None, 0x247])  # 0x123 is not a CH address


EXPECTED_BUS1_REMAP = {
  0x560: 0x238, 0x561: 0x239, 0x562: 0x247, 0x563: 0x24A, 0x564: 0x2F8,
  0x565: 0x309, 0x566: 0x389, 0x567: 0x399, 0x568: 0x5D9,
}
WIRED_ID = {original: wired for wired, original in EXPECTED_BUS1_REMAP.items()}
ORDINARY_ROAD = bytes.fromhex("100000100000005a")  # 0x238: gpsRoadMatch=1, roadClass=2, controlledAccess=0


def wired(frame, dlc=None):
  """The ESP32's wired copy of a CH frame: Panda bus 1 under its 0x560-0x568 ID, raw payload untouched."""
  address, data, _ = frame
  return (WIRED_ID[address], data if dlc is None else data[:dlc], 1)


def with_checksum(data, address):
  """data with its Tesla additive checksum (data[7]) computed for address."""
  return data[:7] + bytes((((address & 0xFF) + (address >> 8) + sum(data[:7])) & 0xFF,))


def ble_disconnect():
  return SimpleNamespace(valid=False, bleTurnIntent=None)  # ch_can_bled's invalid bleTurnIntent (BOOT / BUS_OFF / disconnect)


class TestRoadContextOrder(TestCase):
  def test_delayed_corrupt_0x238_keeps_newer_road_context(self):
    adapter = make_adapter()
    corrupt = ORDINARY_ROAD[:7] + bytes(((ORDINARY_ROAD[7] + 1) & 0xFF,))
    adapter.observe_can([(BASE + 100 * MS, [(0x238, ORDINARY_ROAD, CH)])], now_ns=BASE + 100 * MS)
    adapter.observe_can([(BASE, [(0x238, corrupt, CH)])], now_ns=BASE + 100 * MS)  # older corrupt frame arrives late
    self.assertEqual(adapter.lane_gate.snapshot(BASE + 100 * MS).ordinaryRoad, True)
    adapter.observe_can([(BASE + 200 * MS, [(0x238, corrupt, CH)])], now_ns=BASE + 200 * MS)  # a newer one still drops it
    self.assertIsNone(adapter.lane_gate.snapshot(BASE + 200 * MS).ordinaryRoad)

  def test_corrupt_0x238_keeps_the_order_floor(self):
    adapter = make_adapter()
    corrupt = ORDINARY_ROAD[:7] + bytes(((ORDINARY_ROAD[7] + 1) & 0xFF,))
    adapter.observe_can([(BASE + 100 * MS, [(0x238, ORDINARY_ROAD, CH)])], now_ns=BASE + 100 * MS)
    adapter.observe_can([(BASE + 200 * MS, [(0x238, corrupt, CH)])], now_ns=BASE + 200 * MS)  # drops the road context
    adapter.observe_can([(BASE + 150 * MS, [(0x238, ORDINARY_ROAD, CH)])], now_ns=BASE + 210 * MS)  # an older valid one arrives late
    self.assertIsNone(adapter.lane_gate.snapshot(BASE + 210 * MS).ordinaryRoad)
    adapter.observe_can([(BASE + 300 * MS, [(0x238, ORDINARY_ROAD, CH)])], now_ns=BASE + 300 * MS)  # a newer valid one is used
    self.assertTrue(adapter.lane_gate.snapshot(BASE + 300 * MS).ordinaryRoad)


class TestManualTurnNearSide(TestCase):
  def test_near_side_target_never_blocks_manual_turn(self):
    # A 3 m front-side target holds a lane-change start but, as for JUNCTION_TURN, never sets laneTurn*Blocked.
    no_nav = TurnNav(pulse=False, same_turn=False, opposite_turn_near=False)
    near = Verdict(Level.OBSTACLE, codes=(("near_side",),), physical=(("near_side",),), permission_check=True)
    self.assertTrue(is_allowed(Action.JUNCTION_TURN, near))
    self.assertTrue(is_allowed(Action.MANUAL_TURN, near, no_nav))
    blocked = Verdict(Level.OBSTACLE, codes=(("near_side",), ("auto", 11)), physical=(("near_side",), ("auto", 11)), permission_check=True)
    self.assertFalse(is_allowed(Action.MANUAL_TURN, blocked, no_nav))

  def test_ch_lane_change_codes_never_block_manual_turn(self):
    # Outer-lane turn: 0x239 no lane, solid line, lane type, one-side-only and slow-target codes restrict lane changes, not turns.
    no_nav = TurnNav(pulse=False, same_turn=False, opposite_turn_near=False)
    for codes in ((("no_lane_exists",),), (("availability", 16),), (("availability", 9),), (("request_line_type", 11),),
                  (("auto_permission", 21),), (("request", 20),)):
      self.assertTrue(is_allowed(Action.MANUAL_TURN, Verdict(Level.FORBIDDEN, codes=codes, permission_check=True), no_nav), codes)
    # Blind spot and side obstacles still block.
    for code in (("blindspot",), ("request", 7), ("auto", 11), ("availability", 29)):
      v = Verdict(Level.OBSTACLE, codes=(code,), physical=(code,), permission_check=True)
      self.assertFalse(is_allowed(Action.MANUAL_TURN, v, no_nav), code)

  def test_only_an_opposite_nav_turn_vetoes_manual_turn(self):
    forbidden = Verdict(Level.FORBIDDEN, codes=(("no_lane_exists",),), permission_check=True)
    self.assertFalse(is_allowed(Action.MANUAL_TURN, forbidden, TurnNav(pulse=False, same_turn=False, opposite_turn_near=True)))
    self.assertTrue(is_allowed(Action.MANUAL_TURN, forbidden, TurnNav(pulse=False, same_turn=True, opposite_turn_near=False)))
    adapter = make_adapter()
    adapter.observe_can([(BASE, [lane_frame(10)])])
    for maneuver, distance, expected in ((10, 50, (True, False)),   # nav turns right in 50 m: a left blinker is the wrong way
                                         (15, 50, (False, True)),   # nav turns left in 50 m
                                         (10, 81, (False, False)),  # beyond TURN_DISTANCE_M: no veto
                                         (8, 50, (False, False))):  # straight ahead: no veto
      with self.subTest(maneuver=maneuver, distance=distance):
        nav = nav_sample(100, maneuver)
        nav.navState.distanceToManeuverM = distance
        sm = SM(navStateSP=nav)
        sm.valid, sm.logMonoTime = {'navStateSP': True}, {'navStateSP': BASE}
        adapter.lane_gate.sm = sm
        state = messaging.new_message('carStateSP').carStateSP
        adapter.publish_state(state, BASE + 1)
        self.assertEqual((state.laneTurnLeftBlocked, state.laneTurnRightBlocked), expected)


def nav_sample(age_ms, maneuver=15, rerouting=False, on_route=True):
  nav = messaging.new_message('navStateSP').navStateSP
  nav.phoneLocationOk = nav.routeOk = nav.hasNavState = True
  nav.rerouting = rerouting
  nav.navState.onRoute, nav.navState.ageMs, nav.navState.maneuverType, nav.navState.distanceToManeuverM = on_route, age_ms, maneuver, 20
  return nav


class TestNavStale(TestCase):
  def test_read_maneuver_stale(self):
    # stale: every validity rule but the phone age holds (navStateSP still flows, its maneuver aged out)
    for age, valid_stale in {100: (True, False), 1999: (True, False), 2000: (False, True), 0xFFFE: (False, True), 0xFFFF: (False, True)}.items():
      m = read_maneuver(nav_sample(age), v_ego=5.0)
      self.assertEqual((m.valid, m.stale), valid_stale, age)
    for kw in ({'rerouting': True}, {'on_route': False}):
      m = read_maneuver(nav_sample(2500, **kw), v_ego=5.0)
      self.assertEqual((m.valid, m.stale), (False, False), kw)
    self.assertFalse(read_maneuver(nav_sample(2500), v_ego=5.0, fresh=False).stale)

  def test_own_nav_pulse_keeps_turn_through_aged_out_sample(self):
    adapter = make_adapter()
    state = messaging.new_message('carStateSP').carStateSP
    adapter.lane_gate.lane_status, adapter.lane_gate.lane_status_ns = 2, BASE
    sm = SM(navStateSP=nav_sample(2500))
    sm.valid, sm.logMonoTime = {'navStateSP': True}, {'navStateSP': BASE}
    adapter.lane_gate.sm = sm
    lamp = adapter.turn_signals.lamp
    lamp.owner, lamp.lease_until = Owner.NAV_TURN, 1
    adapter.publish_state(state, BASE + 1)
    self.assertFalse(state.laneTurnLeftBlocked)  # our own pulse's turn side: allowed through the aged-out sample
    self.assertTrue(state.laneTurnRightBlocked)  # never the other side
    lamp.owner, lamp.lease_until = Owner.NONE, 0  # no pulse: an aged-out sample stays "no navigation", as documented
    adapter.lane_gate.lane_status = 16  # solid line: a lane-change code, never a manual-turn veto
    adapter.publish_state(state, BASE + 1)
    self.assertFalse(state.laneTurnLeftBlocked or state.laneTurnRightBlocked)
    adapter.lane_gate.lane_status = 29  # left side obstructed: still blocks
    adapter.publish_state(state, BASE + 1)
    self.assertTrue(state.laneTurnLeftBlocked)


class TestWiredBus1(TestCase):
  """ESP32 wired forwarding: CH frames on Panda bus 1 under 0x560-0x568 decode as their original CH IDs and outrank BLE."""

  def published(self, adapter, now):
    state = messaging.new_message("carStateSP").carStateSP
    adapter.publish_state(state, now)
    return state

  def test_remap_covers_every_ch_address(self):
    self.assertEqual(CH_BUS1_REMAP, EXPECTED_BUS1_REMAP)
    self.assertEqual(sorted(CH_BUS1_REMAP.values()), sorted(card_adapter.CH_ADDRESSES))

  def test_all_nine_remapped_ids_decode_as_original(self):
    adapter = make_adapter()
    frames = [wired((0x238, ORDINARY_ROAD, CH)), wired((0x239, bytes.fromhex("52225b7e7b7dfab0"), CH)),
              wired(lane_frame(10, alc=6, report=8)), wired(visual_frame("none", planner=5, offset=2)),
              wired((0x2F8, bytes(8), CH)), wired((0x309, bytes(8), CH)), wired(status2_frame(128 + 25)),
              wired(auto_frame(11)), wired(car_log_frame(4, left_raw=20))]
    self.assertEqual([f[0] for f in frames], list(range(0x560, 0x569)))
    adapter.observe_can([(BASE - 200 * MS, [wired(intent_frame("none"))]), (BASE, frames)], now_ns=BASE)
    adapter.observe_can([(BASE + 100 * MS, [wired(visual_frame("left", planner=5, offset=2))])], now_ns=BASE + 100 * MS)
    state = self.published(adapter, BASE + 100 * MS)
    gate = state.teslaLaneGate
    self.assertEqual(adapter.lane_gate.snapshot(BASE + 100 * MS).ordinaryRoad, True)  # 0x560 -> 0x238 checksum verified
    self.assertEqual((gate.lanesFresh, gate.rightLaneExists, gate.virtualLaneViewRange), (True, True, 34))  # 0x561
    self.assertEqual((gate.laneStatus, gate.alcInternalState, gate.behaviorReport), (10, 6, 8))  # 0x562
    self.assertEqual((gate.plannerState, gate.offsetSide, gate.visualDebugFresh), (5, 2, True))  # 0x563
    self.assertEqual((adapter.turn_signals.ch.direction, gate.turnIntentFresh, gate.turnArmed), ("left", True, True))
    self.assertEqual((gate.gpsMotionAgeMs, gate.gpsPositionAgeMs), (100, 100))  # 0x564, 0x565
    self.assertAlmostEqual(gate.ppOffsetDesiredM, 0.25, places=5)  # 0x566
    self.assertEqual((gate.autoLaneStatus, gate.autoLaneStatusFresh), (11, True))  # 0x567 -> 0x399 checksum + counter
    self.assertFalse(state.laneChangeLeftAllowed)
    self.assertEqual((gate.leftLaneTargetDx, gate.carLogMux4Fresh), (1.25, True))  # 0x568
    self.assertEqual(gate.rejectedFrames, 0)

  def test_checksums_verify_against_original_ids(self):
    for wired_id, original, data in ((0x560, 0x238, ORDINARY_ROAD), (0x567, 0x399, auto_frame(11)[1])):
      with self.subTest(wired_id=hex(wired_id)):
        self.assertTrue(valid_tesla_checksum(original, data))
        for bad in (with_checksum(data, wired_id), data[:7] + bytes(((data[7] + 1) & 0xFF,))):
          adapter = make_adapter()
          adapter.observe_can([(BASE, [(wired_id, bad, 1)])], now_ns=BASE)
          gate = self.published(adapter, BASE).teslaLaneGate
          self.assertIsNone(adapter.lane_gate.snapshot(BASE).ordinaryRoad)
          self.assertFalse(gate.autoLaneStatusFresh)
          self.assertEqual(gate.rejectedFrames, 1 if original == 0x399 else 0)

  def test_wrong_dlc_rejects_and_0x563_disarms(self):
    for dlc in (0, 1, 7):
      with self.subTest(dlc=dlc):
        adapter = make_adapter()
        adapter.observe_can([(BASE - 200 * MS, [wired(intent_frame("none"))]), (BASE, [wired(lane_frame(10)), wired(auto_frame(0))])],
                            now_ns=BASE)
        self.assertTrue(adapter.turn_signals.ch.armed)
        bad = [wired(intent_frame("left"), dlc), wired(auto_frame(14), min(dlc, 3)), wired(lane_frame(1, 21), dlc),
               wired(car_log_frame(4, 99, 99), dlc)]
        adapter.observe_can([(BASE + 100 * MS, bad)], now_ns=BASE + 100 * MS)
        gate = self.published(adapter, BASE + 100 * MS).teslaLaneGate
        self.assertEqual(gate.rejectedFrames, 4)
        self.assertEqual((gate.laneStatus, gate.autoLaneStatus, gate.carLogMux4Fresh), (10, 0, False))
        ch = adapter.turn_signals.ch
        self.assertEqual((ch.direction, ch.armed), ("none", False))  # the 0x563 short frame disarms

  def test_native_bus1_ch_ids_are_still_ignored(self):
    adapter = make_adapter()
    native = [intent_frame("none", src=1), intent_frame("left", src=1, dlc=1), auto_frame(14, src=1), auto_frame(14, src=1, dlc=3),
              (0x238, ORDINARY_ROAD, 1), (0x309, bytes(8), 1), lane_frame(29, src=1), car_log_frame(4, 20, src=1)]
    adapter.observe_can([(BASE, native)], now_ns=BASE)
    state = self.published(adapter, BASE)
    gate = state.teslaLaneGate
    self.assertEqual((gate.turnIntentFresh, gate.autoLaneStatusFresh, gate.laneStatusSeen, gate.carLogMux4Fresh), (False, False, False, False))
    self.assertEqual((gate.gpsPositionAgeMs, gate.rejectedFrames), (0, 0))
    self.assertIsNone(adapter.lane_gate.snapshot(BASE).ordinaryRoad)
    self.assertEqual(adapter.ch_intake.last_wired_ns, 0)  # native frames never count as a wired link
    adapter.observe_can([(BASE + 10 * MS, [intent_frame("left"), auto_frame(14)])], now_ns=BASE + 10 * MS)  # BLE still works
    self.assertEqual((self.published(adapter, BASE + 10 * MS).teslaLaneGate.autoLaneStatus, adapter.turn_signals.ch.direction), (14, "left"))

  def test_bus1_uds_flow_control_does_not_mute_ble(self):
    adapter = make_adapter()
    uds = (0x608, bytes.fromhex("30 00 0A 55 55 55 55 55"), 1)
    with patch.object(adapter.ch_intake, "_accept", wraps=adapter.ch_intake._accept) as accept:
      adapter.observe_can([(BASE, [uds])], now_ns=BASE)
      accept.assert_not_called()
    self.assertEqual(adapter.ch_intake.last_wired_ns, 0)

    address, data, _ = auto_frame(14)
    ble = ch_can_bled.ble_message("ESP32", {"id": address, "data": data, "flags": 0, "source_ms": 1}, BASE + MS)
    adapter.observe_can([], now_ns=BASE + MS, ble_messages=[ble])
    gate = self.published(adapter, BASE + MS).teslaLaneGate
    self.assertEqual((gate.autoLaneStatus, gate.autoLaneStatusFresh), (14, True))

  def test_fresh_wired_mutes_ble_frames_and_disconnects(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE, [wired(intent_frame("none")), wired(auto_frame(11, counter=5))])], now_ns=BASE)
    # Delayed (older than wired) and newer BLE 0x399 / 0x24A frames, plus a BLE disconnect: all ignored while wired is fresh.
    adapter.observe_can([(BASE - 500 * MS, [auto_frame(0, counter=6), intent_frame("invalid")]),
                         (BASE + 100 * MS, [auto_frame(0, counter=7), intent_frame("left"), (0x24A, b"", CH)])],
                        now_ns=BASE + 100 * MS, ble_messages=[ble_disconnect()])
    gate = self.published(adapter, BASE + 100 * MS).teslaLaneGate
    self.assertEqual((gate.autoLaneStatus, gate.rejectedFrames), (11, 0))
    ch = adapter.turn_signals.ch
    self.assertEqual((ch.direction, ch.armed), ("none", True))
    # The wired rolling counter continues undisturbed by the BLE counters 6 / 7.
    adapter.observe_can([(BASE + 200 * MS, [wired(auto_frame(12, counter=6))])], now_ns=BASE + 200 * MS)
    self.assertEqual(self.published(adapter, BASE + 200 * MS).teslaLaneGate.autoLaneStatus, 12)

    # Same call: can_list precedes ble_can_list, so a wired frame mutes a BLE disconnect delivered with it.
    adapter = make_adapter()
    adapter.observe_can([(BASE - 200 * MS, [intent_frame("none")])], now_ns=BASE - 200 * MS)  # armed over BLE
    adapter.observe_can([(BASE, [wired(intent_frame("none"))])], now_ns=BASE, ble_messages=[ble_disconnect()])
    self.assertTrue(adapter.turn_signals.ch.armed)
    # The window ends exactly CH_WIRED_PRIORITY_NS after the newest wired frame.
    edge = BASE + CH_WIRED_PRIORITY_NS
    adapter.observe_can([], now_ns=edge, ble_messages=[ble_disconnect()])
    self.assertTrue(adapter.turn_signals.ch.armed)
    adapter.observe_can([], now_ns=edge + 1, ble_messages=[ble_disconnect()])
    self.assertFalse(adapter.turn_signals.ch.armed)

  def test_ble_resumes_after_wired_expires_or_ch_toggles(self):
    adapter = make_adapter()
    adapter.observe_can([(BASE, [wired(intent_frame("none")), wired(auto_frame(11))])], now_ns=BASE)
    later = BASE + CH_WIRED_PRIORITY_NS + 1
    adapter.observe_can([(later, [auto_frame(14), intent_frame("left")])], now_ns=later)
    self.assertEqual((self.published(adapter, later).teslaLaneGate.autoLaneStatus, adapter.turn_signals.ch.direction), (14, "left"))

    adapter = make_adapter()
    adapter.observe_can([(BASE, [wired(intent_frame("none"))])], now_ns=BASE)
    adapter.configure_ch(False, True)
    self.assertEqual(adapter.ch_intake.last_wired_ns, 0)
    adapter.configure_ch(True, True)
    adapter.observe_can([(BASE + 10 * MS, [intent_frame("none")])], now_ns=BASE + 10 * MS)
    self.assertTrue(adapter.turn_signals.ch.armed)

    # A wired stamp ahead of the adapter clock never mutes BLE; wired with CH off never records a link.
    adapter = make_adapter()
    adapter.observe_can([(BASE, [wired(intent_frame("none"))])], now_ns=BASE - 1)
    adapter.observe_can([(BASE - 1, [auto_frame(14)])], now_ns=BASE - 1)
    self.assertEqual(self.published(adapter, BASE - 1).teslaLaneGate.autoLaneStatus, 14)
    adapter = make_adapter(ch=False)
    adapter.observe_can([(BASE, [wired(intent_frame("none"))])], now_ns=BASE)
    self.assertEqual(adapter.ch_intake.last_wired_ns, 0)
