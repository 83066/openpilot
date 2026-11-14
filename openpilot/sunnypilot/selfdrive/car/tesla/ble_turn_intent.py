"""Receive Kimi CH CAN notifications and decode the firmware's turn intent.

This receiver does not send CAN or alter carControl/carState.
"""

import argparse
import json
import struct
import time

SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e54dccaec"
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e54dccaec"


def decode_notification(packet: bytes) -> dict:
  if len(packet) != 16:
    raise ValueError("Expected a 16-byte Kimi CH CAN notification")
  address, dlc, flags = struct.unpack_from("<IBB", packet)
  maximum_id = 0x1FFFFFFF if flags & 1 else 0x7FF
  if dlc > 8 or flags > 3 or address > maximum_id or packet[14:16] != b"\0\0":
    raise ValueError("Invalid Kimi CH CAN ID, DLC, flags or reserved bytes")
  payload = packet[6:6 + dlc]
  frame = {"id": address, "dlc": dlc, "flags": flags, "data": payload.hex()}
  if address == 0x24A and flags == 0 and dlc == 8:
    frame["turn_intent"] = ("none", "none", "left", "right")[payload[7] & 3]
  return frame


def receive(address: str, seconds: float | None = None):
  from openpilot.system.ui.lib.bluetooth_manager import BluetoothManager

  for packet in BluetoothManager().notifications(address, SERVICE_UUID, TX_UUID, seconds):
    yield {"received_ns": time.monotonic_ns(), **decode_notification(packet)}


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--address", required=True, help="Explicit ESP32 BLE address from Bluetooth settings")
  parser.add_argument("--seconds", type=float, default=30)
  args = parser.parse_args()
  if args.seconds <= 0:
    parser.error("--seconds must be positive")
  for frame in receive(args.address, args.seconds):
    print(json.dumps(frame), flush=True)
