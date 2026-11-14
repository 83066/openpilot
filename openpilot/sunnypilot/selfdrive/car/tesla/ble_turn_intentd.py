"""Publish Kimi BLE turn intents; card alone owns the CAN output."""
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent import receive
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import PEER_PARAM


def main():
  address = Params().get(PEER_PARAM, return_default=True)
  pm = messaging.PubMaster(["bleTurnIntent"])

  def publish(direction="none", received_ns=0, valid=False):
    message = messaging.new_message("bleTurnIntent", valid=valid)
    message.bleTurnIntent.direction = direction
    message.bleTurnIntent.receivedNanos = received_ns
    message.bleTurnIntent.sourceAddress = address
    pm.send("bleTurnIntent", message)

  publish()
  try:
    for frame in receive(address):
      if "turn_intent" in frame:
        publish(frame["turn_intent"], frame["received_ns"], True)
  finally:
    publish()


if __name__ == "__main__":
  main()
