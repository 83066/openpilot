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
  if len(packet) not in (16, 20):
    raise ValueError("Expected a 16-byte or 20-byte CH CAN record")
  address, dlc, flags = struct.unpack_from("<IBB", packet)
  maximum_id = 0x1FFFFFFF if flags & 1 else 0x7FF
  if len(packet) == 16:
    if packet[14:16] != b"\0\0":
      raise ValueError("Invalid legacy CH CAN reserved bytes")
    record_type, status, source_ms = 0, 0, None
  else:
    record_type, status, source_ms = struct.unpack_from("<BBI", packet, 14)
  if dlc > 8 or flags > 3 or address > maximum_id or record_type > 3 or (record_type == 0 and status != 0):
    raise ValueError("Invalid CH CAN ID, DLC, flags or record type/status")
  payload = packet[6:6 + dlc]
  frame = {"id": address, "dlc": dlc, "flags": flags, "data": payload.hex(),
           "record_type": record_type, "status": status, "source_ms": source_ms}
  if record_type == 0 and address == 0x24A and flags == 0 and dlc == 8:
    frame["turn_intent"] = ("none", "none", "left", "right")[payload[7] & 3]
  return frame


def receive(address: str, seconds: float | None = None):
  from openpilot.system.ui.lib.bluetooth_manager import BluetoothManager

  previous_ms = None
  previous_ns = None
  elapsed_ms = 0
  offset_ns = None
  clock_running = False
  last_received_ns = 0
  for packet in BluetoothManager().notifications(address, SERVICE_UUID, TX_UUID, seconds):
    try:
      frame = decode_notification(packet)
    except ValueError:
      continue  # one corrupt BLE notification must not end the stream
    now_ns = time.monotonic_ns()
    source_ms = frame["source_ms"]
    if frame["record_type"] == 2 or source_ms is None:
      previous_ms, elapsed_ms, offset_ns = None, 0, None
      clock_running = False
    if previous_ms is not None:
      delta = (source_ms - previous_ms) & 0xFFFFFFFF
      if delta >= 0x80000000:
        raise ValueError("CH CAN source time moved backwards")
      elapsed_ms += delta
      clock_running |= delta > 0
    candidate_ns = now_ns - elapsed_ms * 1_000_000
    if not clock_running:
      # Legacy/untimed simulators cannot supply transport-age evidence.
      offset_ns = candidate_ns
    else:
      # Allow at most 2% clock skew; do not erase a sudden transport delay.
      offset_ns = min(candidate_ns, offset_ns + (now_ns - previous_ns) // 50)
    received_ns = max(last_received_ns + 1, offset_ns + elapsed_ms * 1_000_000)
    previous_ms, previous_ns, last_received_ns = source_ms, now_ns, received_ns
    yield {"received_ns": received_ns, **frame}


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--address", required=True, help="Explicit ESP32 BLE address from Bluetooth settings")
  parser.add_argument("--seconds", type=float, default=30)
  args = parser.parse_args()
  if args.seconds <= 0:
    parser.error("--seconds must be positive")
  for frame in receive(args.address, args.seconds):
    print(json.dumps(frame), flush=True)
