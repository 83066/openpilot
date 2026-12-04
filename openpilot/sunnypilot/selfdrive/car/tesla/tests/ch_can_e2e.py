"""Offline Params -> CarParamsSP -> ESP32 CH CAN BLE records -> ch_can_bled -> bleTurnIntent over IPC -> card adapter -> Panda
safety. Vehicle bus frames ride the can socket as pandad sends them. No vehicle or radio I/O.

Also covers the 0.6 s 0x24A confirmation, explicit-block-only 0x247 / 0x399 gating of the 0x249 pulse, 0x399 checksum and
rolling-counter rejection, the 0x247 side-obstacle codes, the read-only 0x24A / 0x5D9 / 0x389 diagnostics and auto-overtake (0x239 lanes +
a slow 0x5D9 lead held 3 s with a fresh modelV2 and a native bus 2 0x39B blind-spot clear -> one left 0x249 pulse that Panda accepts),
the wired link (the same CH frames on Panda bus 1 under 0x560-0x568, riding the can socket) outranking a stale BLE 0x399
and a BLE BOOT, and that every 0x249 card sends survives pandad's sendcan age check (nanos_since_boot() - logMonoTime < 1 s) over msgq.
Runs twice: once with CLOCK_BOOTTIME == CLOCK_MONOTONIC and once with the can clock 10 s ahead, as pandad's CLOCK_BOOTTIME
is after a suspend.

python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_can_e2e
"""
import struct
import time
from types import SimpleNamespace

from opendbc.car.structs import CarParams
from opendbc.car.tesla.values import CAR
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import _initialize_tesla_ch_turn_signal
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP, TeslaSafetyFlagsSP
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp, pandad_api_impl
from openpilot.sunnypilot.selfdrive.car.tesla import card_adapter, ch_can_bled
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import CONTEXT_SERVICES, TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import NEAR_SIDE_VANISH_HOLD_NS, Action
from openpilot.sunnypilot.selfdrive.car.tesla.control_profile import initialization_snapshot
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import (CH, auto_frame, car_log_frame, das_status_frame, intent_frame, lane_frame,
                                                                       status2_frame, visual_frame, wired)
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_tesla_ch_overtake import lanes_frame, mux4_frame
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import INTENT_CONFIRM_NS, PULSE_NS, create_stalk_frame, stalk_checksum
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import OVERTAKE_CONFIRM_NS, OvertakeReason, OvertakeState


def car_params(params):
  snapshot = {k: v for entry in initialization_snapshot(params) for k, v in entry.items()}
  cp = SimpleNamespace(carFingerprint=CAR.TESLA_MODEL_Y, brand="tesla")
  cp_sp = SimpleNamespace(flags=0, safetyParam=0)  # gateway car: no 0x3DF fingerprint, so no HAS_VEHICLE_BUS
  _initialize_tesla_ch_turn_signal(cp, cp_sp, snapshot)
  return cp, cp_sp


def run(suspend_ns: int):
  # pandad stamps can with CLOCK_BOOTTIME; emulate BOOTTIME = MONOTONIC + suspend_ns for the stamps, the adapter and sendcan.
  boottime_ns = lambda: time.monotonic_ns() + suspend_ns  # noqa: E731
  card_adapter.can_now_ns = pandad_api_impl.boottime_ns = ch_can_bled.boottime_ns = boottime_ns
  with OpenpilotPrefix():
    params = Params()
    assert not params.get_bool("TeslaChCan") and not params.get_bool("TeslaChTurnSignal"), "both switches default off"
    params.put_bool("TeslaChCan", True, block=True)
    params.put_bool("TeslaChTurnSignal", True, block=True)
    assert params.get("TeslaAutoOvertake", return_default=True) is False, "default: overtake off"
    params.put_bool("TeslaAutoOvertake", True, block=True)
    cp, cp_sp = car_params(params)
    assert cp_sp.flags == TeslaFlagsSP.CH_TURN_SIGNAL and cp_sp.safetyParam == TeslaSafetyFlagsSP.CH_TURN_SIGNAL

    pm = messaging.PubMaster(["can", "sendcan", "modelV2", "bleTurnIntent"])  # msgq: a publisher created after the subscriber evicts it
    sock = messaging.sub_sock("can", timeout=1000)
    ble_sock = messaging.sub_sock("bleTurnIntent", conflate=False, timeout=1000)  # as card.py
    ble_clock = ch_can_bled.ReceiveClock()
    sendcan_sock = messaging.sub_sock("sendcan", timeout=1000)
    sm = messaging.SubMaster(list(CONTEXT_SERVICES))
    adapter = TeslaCardAdapter("tesla", SimpleNamespace(CP=cp, CP_SP=cp_sp, CS=None), sm, params)
    assert adapter.lane_gate.enabled and adapter.turn_signals.ch.enabled

    packer = CANPackerSafety("tesla_model3_party_legacy_generated")
    safety = libsafety_py.libsafety
    safety.init_tests()
    safety.set_current_safety_param_sp(cp_sp.safetyParam)
    safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    safety.set_timer(1_000_000)
    safety.safety_rx_hook(packer.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": 0, "DI_autoparkState": 0}))
    safety.set_controls_allowed(True)
    warning_packet = packer.make_can_msg_safety("UI_warning", 0, {"leftBlinkerBlinking": 0, "rightBlinkerBlinking": 0})
    warning = (0x311, bytes(warning_packet[0].data[0:7]), 0)
    safety.safety_rx_hook(warning_packet)

    cs = SimpleNamespace(steeringPressed=False, gasPressed=False, brakePressed=False, canValid=True, vEgo=25.0, vCruise=110.0,
                         leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False)
    cc = SimpleNamespace(enabled=True, latActive=True)
    stalk = bytearray((0, 0xA5, 0xB0, 0xC7))

    def model():
      msg = messaging.new_message("modelV2", valid=True)
      msg.modelV2.meta.laneChangeState = "off"
      msg.modelV2.action.desiredCurvature = 0.0
      pm.send("modelV2", msg)
      sm.update(100)
      assert sm.updated["modelV2"] and sm.valid["modelV2"], "modelV2 IPC did not arrive"

    def sendcan(sends):
      """card.py's sendcan over msgq, checked exactly like pandad.cc can_send_thread()."""
      pm.send("sendcan", can_list_to_can_capnp([(s.address, s.dat, s.src) for s in sends], msgtype="sendcan"))
      strings = messaging.drain_sock_raw(sendcan_sock, wait_for_one=True)
      assert strings, "sendcan IPC did not arrive"
      with log.Event.from_bytes(strings[-1]) as event:
        age_ns = boottime_ns() - event.logMonoTime  # pandad: nanos_since_boot() - event.getLogMonoTime()
        assert 0 <= age_ns < 1e9, f"pandad would drop this sendcan as too old: {age_ns / 1e9:.3f} s"
        assert [(f.address, bytes(f.dat), f.src) for f in event.sendcan] == [(s.address, s.dat, s.src) for s in sends]
      return age_ns

    def record(address, data, record_type=ch_can_bled.RX):
      """The ESP32's 20-byte notification: ID, DLC, flags, 8 data bytes, recordType, status, source millis."""
      millis = (time.monotonic_ns() // 1_000_000) & 0xFFFFFFFF
      return struct.pack("<IBB", address, len(data), 0) + data.ljust(8, b"\0") + struct.pack("<BBI", record_type, 0, millis)

    def can(*frames, packets=()):
      """CH frames as ESP32 records through ch_can_bled.relay onto bleTurnIntent; the rest on can. card.py drains both."""
      with log.Event.from_bytes(can_list_to_can_capnp([f for f in frames if f[2] != CH])) as reader:
        event = reader.as_builder()
      event.logMonoTime += suspend_ns
      pm.send("can", event.to_bytes())
      strings = messaging.drain_sock_raw(sock, wait_for_one=True)
      assert strings, "can IPC did not arrive"
      packets = [*packets, *(record(address, data) for address, data, src in frames if src == CH)]
      ch_can_bled.relay(packets, lambda frame, ns: pm.send("bleTurnIntent", ch_can_bled.ble_message("ESP32", frame, ns)), ble_clock)
      ble = messaging.drain_sock(ble_sock, wait_for_one=bool(packets))
      assert len(ble) == len(packets), "bleTurnIntent IPC did not arrive"
      adapter.observe_can(can_capnp_to_list(strings), ble_messages=ble)
      sends = adapter.control_sends(cs, cc, sm_now_ns=time.monotonic_ns())  # card.py: can clock + SubMaster clock
      if sends:
        sendcan(sends)
      return sends

    def stock():
      stalk[1] = 0xA0 | ((stalk[1] + 1) & 15)
      stalk[0] = stalk_checksum(stalk)
      assert safety.safety_rx_hook(libsafety_py.make_CANPacket(0x249, 1, stalk))
      return (0x249, bytes(stalk), 1)

    def gate():
      state = messaging.new_message("carStateSP").carStateSP
      adapter.publish_state(state)
      return state

    def hold(direction, seconds, *extra):
      """10 Hz 0x24A on the real clock; stops at confirmation. Returns (seconds held, all sends)."""
      ch, start, sends = adapter.turn_signals.ch, time.monotonic(), []
      while time.monotonic() - start < seconds and ch.pending != direction:
        sends += can(intent_frame(direction), *extra)
        time.sleep(.1)
      return time.monotonic() - start, sends

    def confirm(direction):
      held, sends = hold(direction, 1.5)
      assert sends == [] and adapter.turn_signals.ch.pending == direction, "0x24A did not confirm"
      assert held >= INTENT_CONFIRM_NS / 1e9, f"0x24A confirmed after only {held:.3f} s"

    assert can(stock(), warning, intent_frame("left")) == [], "first request must wait for a neutral"
    assert can(intent_frame("none")) == []
    misparse = (intent_frame("left", dlc=1), intent_frame("left", src=0), intent_frame("left", src=2),
                auto_frame(14, dlc=3), lane_frame(1, 21, dlc=7), car_log_frame(4, 99, 99, dlc=7), status2_frame(200, dlc=3),
                car_log_frame(4, 99, 99, src=0), status2_frame(200, src=2), intent_frame("left", src=1), lane_frame(29, src=1))
    assert can(*misparse) == [] and can(stock(), warning) == [], "short, foreign or Vehicle bus 1 0x24A must not trigger"
    assert adapter.turn_signals.ch.direction == "none"
    state = gate()
    assert state.teslaLaneGate.rejectedFrames == 5 and state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert not (state.teslaLaneGate.carLogMux4Fresh or state.teslaLaneGate.status2Fresh), "short or foreign 0x5D9/0x389 parsed"
    assert can(intent_frame("left")) == [], "a rejected 0x24A requires a new neutral"
    assert can(intent_frame("invalid")) == [] and can(intent_frame("left")) == [] and can(stock(), warning) == [], \
      "0x24A raw 0 (unavailable) is not the in-lane neutral"
    assert can(intent_frame("none")) == []
    held, sends = hold("left", .45)
    assert sends == [] and adapter.turn_signals.ch.pending == "none" and can(intent_frame("none"), stock(), warning) == [], \
      f"a {held:.2f} s 0x24A burst must not confirm"
    confirm("left")
    assert can(intent_frame("right")) == [] and can(stock(), warning) == [], \
      "a reversal while waiting for a fresh 0x249 cancels the pending request"

    # An explicit fresh 0x247 left block holds the confirmed request without 0x249; it signals once the block clears.
    assert can(intent_frame("none")) == []
    _, sends = hold("left", 1.0, lane_frame(29), stock(), warning)
    ch = adapter.turn_signals.ch
    assert sends == [] and ch.armed and ch.pending == ch.pulse == "none", "0x247 BLOCKED_LEFT must hold the 0x249 pulse"
    assert not gate().laneChangeLeftAllowed
    _, sends = hold("left", 1.5, lane_frame(10))  # block cleared: continued intent re-confirms without a new neutral
    assert sends == [] and ch.pending == "left", "0x24A must signal once the explicit block clears"
    sends = can(stock(), warning)
    assert len(sends) == 1 and sends[0].address == 0x249 and sends[0].src == 1 and sends[0].dat[2] & 15 == 6, sends
    assert safety.safety_tx_hook(libsafety_py.make_CANPacket(sends[0].address, sends[0].src, sends[0].dat)), \
      "Panda must accept the clone with CH_TURN_SIGNAL and without HAS_VEHICLE_BUS"

    assert can(lane_frame(29), auto_frame(0)) == []
    state = gate()
    assert not state.laneChangeLeftAllowed and state.laneChangeRightAllowed
    assert state.teslaLaneGate.chEnabled and state.teslaLaneGate.turnSignalEnabled
    time.sleep(.8)
    state = gate()
    assert state.laneChangeLeftAllowed and not state.teslaLaneGate.laneStatusFresh, "0x247 must expire after 750 ms"

    # 0x247 side obstacle 7 blocks left; camera-invalid 9 does not; diagnostics decode, and only the 1.25 m mux 4 target blocks.
    can(lane_frame(10, 7))
    state = gate()
    assert not state.laneChangeLeftAllowed and state.laneChangeLeftObstacle and state.laneTurnLeftBlocked, "0x247 7 must block"
    assert state.laneChangeRightAllowed and not adapter.lane_gate.allows(Action.CH_0X24A, -1, card_adapter.can_now_ns())
    can(lane_frame(10, 9, alc=6, report=8), visual_frame("none", planner=5, offset=2), car_log_frame(4, 20, 0),
        (0x5D9, bytes.fromhex("1003030000000000"), CH), car_log_frame(2), status2_frame(128 + 25),
        (0x239, bytes.fromhex("52225b7e7b7dfab0"), CH), (0x239, bytes(8), 0))  # real HW4 0x239; bus 0 copy ignored
    gate_state = gate()
    lg = gate_state.teslaLaneGate
    # Real HW4 0x239: no left lane over a 34 m view is an explicit no-lane block (no nav: the manual left turn too).
    assert not gate_state.laneChangeLeftAllowed and gate_state.laneChangeRightAllowed and gate_state.laneTurnLeftBlocked
    assert gate_state.laneChangeLeftObstacle and not gate_state.laneTurnRightBlocked  # near side on by default (3 m)
    assert (lg.plannerState, lg.offsetSide, lg.alcInternalState, lg.behaviorReport) == (5, 2, 6, 8), lg
    assert (lg.leftLaneTargetDx, lg.rightLaneTargetDx, lg.carLogAlcState, lg.carLogAlcAbortReason) == (1.25, 0.0, 6, 0), lg
    assert abs(lg.ppOffsetDesiredM - 0.25) < 1e-5 and lg.visualDebugFresh and lg.carLogMux4Fresh and lg.carLogMux0Fresh
    assert lg.status2Fresh and lg.rejectedFrames == 5, lg
    assert lg.lanesFresh and (lg.rightLaneExists, lg.virtualLaneViewRange, lg.leftLineUsage) == (True, 34, 2), lg
    # A corrupt or replayed 0x399 neither clears nor renews a fresh 0x399 left obstacle.
    # The previous 0x399 may still be fresh (1 s window), so take the next forward counter rather than a fixed one.
    obstacle = auto_frame(11)
    counter = obstacle[1][6] >> 4
    can(obstacle)
    can(auto_frame(0, counter=(counter + 1) & 0xF, checksum_delta=1), auto_frame(0, counter=counter))
    state = gate()
    assert not state.laneChangeLeftAllowed and state.teslaLaneGate.autoLaneStatus == 11, "bad 0x399 cleared the veto"
    assert state.teslaLaneGate.rejectedFrames == 7, state.teslaLaneGate.rejectedFrames
    # An ESP32 BOOT record (ch_can_bled publishes the same invalid bleTurnIntent on a BLE disconnect) disarms the intent.
    assert can(intent_frame("none")) == [] and adapter.turn_signals.ch.armed
    assert can(packets=[record(0, b"", ch_can_bled.BOOT)]) == [] and not adapter.turn_signals.ch.armed, "BOOT must disarm"
    assert gate().teslaLaneGate.rejectedFrames == 8
    time.sleep(.8)
    lg = gate().teslaLaneGate
    assert not (lg.visualDebugFresh or lg.status2Fresh) and lg.carLogMux4Fresh and lg.carLogMux0Fresh, "0x5D9 uses 2.5 s"

    # The old CLOCK_MONOTONIC sendcan stamp is exactly what pandad drops after a >= 1 s suspend.
    with log.Event.from_bytes(can_list_to_can_capnp([], msgtype="sendcan", log_mono_time=time.monotonic_ns())) as stale:
      assert (boottime_ns() - stale.logMonoTime >= 1e9) == (suspend_ns >= 1e9), "the suspend emulation is not effective"

    # Auto-overtake: both 0x239 lanes, confirmed ordinary 0x238 road and a 0x5D9 lead 40 m ahead closing at 5 m/s,
    # held 3 s -> one left 0x249 pulse. Self-initiated: needs fresh valid modelV2 and native 0x39B blind-spot clear (0).
    ordinary_road = (0x238, bytes.fromhex("100000100000005a"), CH)  # gpsRoadMatch=1, roadClass=2, controlledAccess=0
    highway_road = (0x238, bytes.fromhex("100000102000007a"), CH)  # gpsRoadMatch=1, roadClass=2, controlledAccess=1
    overtake = adapter.turn_signals.auto_overtake
    assert overtake.enabled, "TeslaAutoOvertake needs TeslaChCan and CH_TURN_SIGNAL"
    safety.set_timer(2_000_000)  # 1 s after the 0x24A clone, so Panda's 50 ms 0x249 TX rate limit allows the next one
    start, evaluating_since, sends = time.monotonic(), None, []
    model()
    assert can(intent_frame("none"), highway_road, lanes_frame(), lane_frame(10), auto_frame(8), das_status_frame(0, 0),
               mux4_frame(40.0, 52.0, vx=-5.0), stock(), warning) == [] and overtake.reason == OvertakeReason.NO_PASSING_LANE, \
      "controlled-access 0x238 must keep auto-overtake off"
    assert can(intent_frame("none"), ordinary_road, lanes_frame(), lane_frame(10), auto_frame(8, blindspot=(0, 0)),
               das_status_frame(3, 3), mux4_frame(40.0, 52.0, vx=-5.0), stock(), warning) == [] and \
      overtake.reason == OvertakeReason.LANE_BLOCKED, "native 0x39B SNA (3) is not a clear blind spot, whatever 0x399 says"
    # The diagnostics step left a 1.25 m left 0x5D9 mux 4 target that these frames report gone: like field 0000002a seg 7,
    # the left side stays latched NEAR_SIDE_VANISH_HOLD_NS. Let it expire before expecting a left overtake.
    time.sleep(NEAR_SIDE_VANISH_HOLD_NS / 1e9)
    while time.monotonic() - start < 8 and not sends:
      model()
      sends = can(intent_frame("none"), ordinary_road, lanes_frame(), lane_frame(10), auto_frame(8), das_status_frame(0, 0),
                  mux4_frame(40.0, 52.0, vx=-5.0), stock(), warning)
      if sends:
        break
      # The pulse may start one cycle after the trigger (the stock counter can repeat the last clone's), so keep the
      # dwell start through OVERTAKING_LEFT.
      if overtake.state not in (OvertakeState.EVALUATING, OvertakeState.OVERTAKING_LEFT):
        evaluating_since = None
      elif evaluating_since is None:
        evaluating_since = time.monotonic()
      time.sleep(.05)
    assert sends and evaluating_since is not None, f"no overtake pulse ({overtake.state!r}, {overtake.reason!r})"
    held = time.monotonic() - evaluating_since
    assert held >= OVERTAKE_CONFIRM_NS / 1e9 - 0.06, f"overtake fired after only {held:.2f} s"
    assert len(sends) == 1 and sends[0].address == 0x249 and sends[0].src == 1 and sends[0].dat[2] & 15 == 6, sends
    assert safety.safety_tx_hook(libsafety_py.make_CANPacket(sends[0].address, sends[0].src, sends[0].dat)), \
      "Panda must accept the auto-overtake 0x249 like a 0x24A pulse"
    lg = gate().teslaLaneGate
    assert (lg.autoOvertakeState, lg.autoOvertakeDirection, lg.autoOvertakeReason) == (2, 1, 10), lg
    first, later = time.monotonic(), []
    while time.monotonic() - first < 1.0:
      model()
      later += [(time.monotonic() - first, send) for send in can(intent_frame("none"), ordinary_road, lanes_frame(), lane_frame(10),
                                                                 auto_frame(8), das_status_frame(0, 0), mux4_frame(40.0, vx=-5.0),
                                                                 stock(), warning)]
      time.sleep(.05)
    assert all(t < PULSE_NS / 1e9 + 0.06 and send.dat[2] & 15 == 6 for t, send in later), later  # bounded pulse, then cooldown

    # Wired link: all 9 CH frames on Panda bus 1 under 0x560-0x568 ride the can socket and decode as their original IDs.
    rejected = gate().teslaLaneGate.rejectedFrames
    # highway_road: an ordinary road would let auto-overtake suppress (disarm) stock 0x24A intent.
    can(*(wired(f) for f in (highway_road, (0x239, bytes.fromhex("52225b7e7b7dfab0"), CH), lane_frame(10, alc=6, report=8),
                             visual_frame("none", planner=6, offset=1), (0x2F8, bytes(8), CH), (0x309, bytes(8), CH),
                             status2_frame(128 + 25), auto_frame(12), car_log_frame(4, 24, 0))))
    lg = gate().teslaLaneGate
    assert adapter.lane_gate.snapshot(card_adapter.can_now_ns()).ordinaryRoad is False, "0x560 -> 0x238 checksum"
    assert (lg.virtualLaneViewRange, lg.laneStatus, lg.alcInternalState, lg.plannerState, lg.offsetSide) == (34, 10, 6, 6, 1), lg
    assert (lg.autoLaneStatus, lg.leftLaneTargetDx, lg.rejectedFrames) == (12, 1.5, rejected), lg
    assert lg.lanesFresh and lg.visualDebugFresh and lg.status2Fresh and lg.carLogMux4Fresh and lg.gpsMotionAgeMs < 1000, lg
    assert abs(lg.ppOffsetDesiredM - 0.25) < 1e-5 and adapter.turn_signals.ch.armed, lg
    # While wired is fresh, a delayed BLE 0x399 and an ESP32 BOOT (BLE disconnect) record change nothing.
    can(wired(intent_frame("none")), auto_frame(0), packets=[record(0, b"", ch_can_bled.BOOT)])
    lg = gate().teslaLaneGate
    assert (lg.autoLaneStatus, lg.rejectedFrames) == (12, rejected) and adapter.turn_signals.ch.armed, "BLE must not override wired"
    assert can(wired(intent_frame("left"), dlc=1)) == [] and not adapter.turn_signals.ch.armed, "short wired 0x563 must disarm"
    assert gate().teslaLaneGate.rejectedFrames == rejected + 1

    params.put_bool("TeslaChCan", False, block=True)
    adapter.nav_param_ns = 0
    adapter.service_params(params)
    assert adapter.lane_gate.enabled, "the params thread only snapshots; the card thread applies it"
    can(lane_frame(1))
    assert not adapter.lane_gate.enabled and not adapter.turn_signals.ch.enabled and not adapter.turn_signals.auto_overtake.enabled
    state = gate()
    assert state.laneChangeLeftAllowed and state.laneChangeRightAllowed and not state.teslaLaneGate.laneStatusSeen
    assert not (state.teslaLaneGate.carLogMux4Fresh or state.teslaLaneGate.carLogMux0Fresh), "TeslaChCan off clears 0x5D9"

    stock()  # fresh template, so only the missing engagement rejects the clone
    safety.set_controls_allowed(False)
    assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(0x249, 1, create_stalk_frame(bytes(stalk), "right")))
    safety.set_current_safety_param_sp(0)
    safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    safety.set_controls_allowed(True)
    assert safety.safety_rx_hook(libsafety_py.make_CANPacket(0x249, 1, stalk))
    assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(0x249, 1, create_stalk_frame(bytes(stalk), "right"))), \
      "without HAS_VEHICLE_BUS and CH_TURN_SIGNAL Panda must reject 0x249"

    params.put_bool("TeslaChCan", True, block=True)
    params.put_bool("TeslaChTurnSignal", False, block=True)
    _, cp_sp_off = car_params(params)
    assert cp_sp_off.flags == 0 and cp_sp_off.safetyParam == 0
    print("CH_CAN_BLE_WIRED_IPC_CARD_PANDA_MISPARSE_GATE_EXPIRY_OPTIN_DIAG_OVERTAKE_SENDCAN_OK", f"suspend={suspend_ns // 1_000_000_000}s",
          sends[0].dat.hex())


def main():
  original = card_adapter.can_now_ns, pandad_api_impl.boottime_ns, ch_can_bled.boottime_ns
  try:
    for suspend_ns in (0, 10_000_000_000):
      run(suspend_ns)
  finally:
    card_adapter.can_now_ns, pandad_api_impl.boottime_ns, ch_can_bled.boottime_ns = original


if __name__ == "__main__":
  main()
