"""Publish Kimi BLE turn intents; card alone owns the CAN output."""
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent import receive
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import PEER_PARAM


def main():
  address = Params().get(PEER_PARAM, return_default=True)
  pm = messaging.PubMaster(["bleTurnIntent"])

  lane_state, lane_received_ns, request_status = 0, 0, 0
  auto_lane_state, auto_lane_received_ns = 0, 0

  def publish(direction="none", received_ns=0, valid=False, frame=None):
    message = messaging.new_message("bleTurnIntent", valid=valid)
    message.bleTurnIntent.direction = direction
    message.bleTurnIntent.receivedNanos = received_ns
    message.bleTurnIntent.sourceAddress = address
    message.bleTurnIntent.laneChangeState = lane_state
    message.bleTurnIntent.laneChangeReceivedNanos = lane_received_ns
    message.bleTurnIntent.requestedBehaviorStatus = request_status
    message.bleTurnIntent.autoLaneChangeState = auto_lane_state
    message.bleTurnIntent.autoLaneChangeReceivedNanos = auto_lane_received_ns
    if frame is not None:
      message.bleTurnIntent.chAddress = frame["id"]
      message.bleTurnIntent.chData = bytes.fromhex(frame["data"])
      message.bleTurnIntent.chFlags = frame["flags"]
      message.bleTurnIntent.chReceivedNanos = frame["received_ns"]
      message.bleTurnIntent.sourceMillis = frame["source_ms"] if frame["source_ms"] is not None else 0
    pm.send("bleTurnIntent", message)

  publish()
  direction, received_ns = "none", 0
  try:
    for frame in receive(address):
      if frame["record_type"] == 1:
        continue
      if frame["record_type"] in (2, 3):
        direction, received_ns = "none", 0
        lane_state, lane_received_ns, request_status = 0, 0, 0
        auto_lane_state, auto_lane_received_ns = 0, 0
        publish()
        continue
      if "turn_intent" in frame:
        direction, received_ns = frame["turn_intent"], frame["received_ns"]
      if frame["id"] == 0x247:
        lane_state, lane_received_ns, request_status = 0, 0, 0
        if frame["flags"] == 0 and frame["dlc"] == 8:
          value = int.from_bytes(bytes.fromhex(frame["data"]), "little")
          lane_state = (value >> 50) & 0x3F
          request_status = (value >> 40) & 0x1F
          lane_received_ns = frame["received_ns"]
      if frame["id"] == 0x399:
        auto_lane_state, auto_lane_received_ns = 0, 0
        if frame["flags"] == 0 and frame["dlc"] == 8:
          auto_lane_state = (int.from_bytes(bytes.fromhex(frame["data"]), "little") >> 46) & 0x1F
          auto_lane_received_ns = frame["received_ns"]
      publish(direction, received_ns, True, frame)
  finally:
    lane_state, lane_received_ns, request_status = 0, 0, 0
    auto_lane_state, auto_lane_received_ns = 0, 0
    publish()


if __name__ == "__main__":
  main()
