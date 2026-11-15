"""Offline CH packet -> IPC -> card -> Panda validation. No vehicle or radio I/O.

python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ble_turn_signals_e2e
"""
import time
import struct
from types import SimpleNamespace

from opendbc.car.tesla.values import CAR
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import stalk_checksum, create_stalk_frame
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent import decode_notification
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import CONTEXT_SERVICES, TeslaCardAdapter

PEER = "11:22:33:44:55:66"


def main():
  with OpenpilotPrefix():
    params = Params()
    assert params.get("TeslaBleTurnSignalDevice", return_default=True) == ""
    params.put("TeslaBleTurnSignalDevice", PEER, block=True)
    services = ["carControl", *CONTEXT_SERVICES]
    pm = messaging.PubMaster(["bleTurnIntent", "carControl"])
    sm = messaging.SubMaster(services)
    interface = SimpleNamespace(CP=SimpleNamespace(carFingerprint=CAR.TESLA_MODEL_Y),
                                CP_SP=SimpleNamespace(flags=TeslaFlagsSP.HAS_VEHICLE_BUS, safetyParam=1), CS=None)
    adapter = TeslaCardAdapter("tesla", interface, sm, params)
    assert interface.CP_SP.safetyParam == 1
    packer = CANPackerSafety("tesla_model3_party_legacy_generated")
    safety = libsafety_py.libsafety
    safety.init_tests()
    safety.set_current_safety_param_sp(interface.CP_SP.safetyParam)
    safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    safety.set_timer(1_000_000)
    safety.safety_rx_hook(packer.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": 0, "DI_autoparkState": 0}))
    safety.set_controls_allowed(True)
    cs = SimpleNamespace(steeringPressed=False, gasPressed=False, brakePressed=False, canValid=True,
                         leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False)
    control = messaging.new_message("carControl", valid=True)
    control.carControl.enabled = True
    control.carControl.latActive = True
    control_bytes = control.to_bytes()
    packet = bytearray(struct.pack("<IBB8sBBI", 0x24A, 8, 0, bytes(8), 0, 0, 1))

    def intent(direction, valid=True):
      packet[13] = {"none": 0, "left": 2, "right": 3}[direction]
      decoded = decode_notification(packet)
      message = messaging.new_message("bleTurnIntent", valid=valid)
      message.bleTurnIntent.direction = decoded["turn_intent"]
      message.bleTurnIntent.receivedNanos = time.monotonic_ns()
      message.bleTurnIntent.sourceAddress = PEER
      pm.send("bleTurnIntent", message)
      pm.send("carControl", control_bytes)
      deadline = time.monotonic() + 2
      while time.monotonic() < deadline:
        sm.update(10)
        if sm.updated["bleTurnIntent"] and sm.seen["carControl"]:
          break
      assert sm.updated["bleTurnIntent"], "IPC input did not arrive"
      adapter.update_context()
      return adapter.control_sends(cs, sm["carControl"], time.monotonic_ns())

    assert intent("left") == [], "first connected direction must wait for neutral"
    assert intent("none") == []
    assert intent("left") == [], "no native stalk template means no output"
    data = bytearray((0, 0xA5, 0xB0, 0xC7))
    data[0] = stalk_checksum(data)
    warning = packer.make_can_msg_safety("UI_warning", 0, {"leftBlinkerBlinking": 0, "rightBlinkerBlinking": 0})
    safety.safety_rx_hook(warning)
    assert safety.safety_rx_hook(libsafety_py.make_CANPacket(0x249, 1, data))
    adapter.observe_can([(time.monotonic_ns(), [(0x249, bytes(data), 1), (0x311, bytes(warning[0].data[0:7]), 0)])])
    sends = adapter.control_sends(cs, sm["carControl"], time.monotonic_ns())
    assert len(sends) == 1 and sends[0].address == 0x249 and sends[0].src == 1, vars(adapter.turn_signals)
    assert sends[0].dat[2] & 15 == 6
    assert safety.safety_tx_hook(libsafety_py.make_CANPacket(sends[0].address, sends[0].src, sends[0].dat))
    assert not sm["carControl"].leftBlinker and not sm["carControl"].rightBlinker
    time.sleep(.025)
    data[1] = 0xA6
    data[0] = stalk_checksum(data)
    adapter.observe_can([(time.monotonic_ns(), [(0x249, bytes(data), 1)])])
    assert intent("right") == [], "an opposite intent must stop the old pulse"
    assert intent("none", valid=False) == [], "disconnect must stop the pulse"
    assert intent("left") == [], "reconnect must require a new neutral"
    time.sleep(3.05)
    control = messaging.new_message("carControl", valid=True)
    control.carControl.enabled = True
    control.carControl.latActive = False
    control_bytes = control.to_bytes()
    assert intent("none") == []
    assert intent("right") == []
    data[1] = 0xA7
    data[0] = stalk_checksum(data)
    warning = packer.make_can_msg_safety("UI_warning", 0, {"leftBlinkerBlinking": 0, "rightBlinkerBlinking": 0})
    adapter.observe_can([(time.monotonic_ns(), [(0x249, bytes(data), 1), (0x311, bytes(warning[0].data[0:7]), 0)])])
    assert adapter.control_sends(cs, sm["carControl"], time.monotonic_ns()) == [], "SP must own lateral control"
    control = messaging.new_message("carControl", valid=True)
    control.carControl.enabled = control.carControl.latActive = True
    control_bytes = control.to_bytes()
    assert intent("none") == []
    assert intent("right") == []
    data[1] = 0xA8
    data[0] = stalk_checksum(data)
    safety.set_timer(3_200_000)
    safety.safety_rx_hook(warning)
    safety.safety_rx_hook(libsafety_py.make_CANPacket(0x249, 1, data))
    adapter.observe_can([(time.monotonic_ns(), [(0x249, bytes(data), 1), (0x311, bytes(warning[0].data[0:7]), 0)])])
    right_sends = adapter.control_sends(cs, sm["carControl"], time.monotonic_ns())
    assert len(right_sends) == 1 and right_sends[0].dat[2] & 15 == 2
    assert safety.safety_tx_hook(libsafety_py.make_CANPacket(right_sends[0].address, right_sends[0].src, right_sends[0].dat))
    assert not sm["carControl"].leftBlinker and not sm["carControl"].rightBlinker
    safety.set_controls_allowed(False)
    assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(0x249, 1, create_stalk_frame(bytes(data), "right")))
    print("CH_PACKET_IPC_CARD_PANDA_LEFT_RIGHT_DISCONNECT_OWNERSHIP_OK", sends[0].dat.hex(), right_sends[0].dat.hex())


if __name__ == "__main__":
  main()
