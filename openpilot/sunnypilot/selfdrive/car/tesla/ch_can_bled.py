"""Relay stock Chassis CAN frames from the selected ESP32 over BLE to card, one frame per bleTurnIntent message.

Replaces the CAN gateway that forwarded Chassis CAN to Panda bus 1. This process never sends CAN; card owns all decoding.
ESP32 record (Nordic UART notify): ID uint32 LE, DLC, flags (bit 0 extended, bit 1 RTR), 8 data bytes, then either
2 zero bytes (16-byte legacy) or recordType, status, source millis uint32 LE (20 bytes). recordType 0 RX frame,
1 TX diagnostic, 2 BOOT, 3 BUS_OFF. Newer ESP32 firmware coalesces N 20-byte records into one N * 20-byte notification.
"""
import struct
import time

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.common.clock import boottime_ns
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import CH_ADDRESSES

DEVICE_PARAM = "TeslaChBleDevice"
SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e54dccaec"
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e54dccaec"
RX, TX_DIAGNOSTIC, BOOT, BUS_OFF = range(4)
RETRY_MIN_S, RETRY_MAX_S = 1.0, 30.0  # reconnect backoff; a link that delivered frames restarts it
RECORD_SIZE = 20


def decode_notification(packet: bytes) -> dict:
  if len(packet) not in (16, 20):
    raise ValueError("Expected a 16-byte or 20-byte CH CAN record")
  address, dlc, flags = struct.unpack_from("<IBB", packet)
  maximum_id = 0x1FFFFFFF if flags & 1 else 0x7FF
  if len(packet) == 16:
    if packet[14:16] != b"\0\0":
      raise ValueError("Invalid legacy CH CAN reserved bytes")
    record_type, status, source_ms = RX, 0, None
  else:
    record_type, status, source_ms = struct.unpack_from("<BBI", packet, 14)
  if dlc > 8 or flags > 3 or address > maximum_id or record_type > BUS_OFF or (record_type == RX and status != 0):
    raise ValueError("Invalid CH CAN ID, DLC, flags or record type/status")
  return {"id": address, "dlc": dlc, "flags": flags, "data": packet[6:6 + dlc],
          "record_type": record_type, "source_ms": source_ms}


def decode_notifications(packet: bytes) -> list[dict]:
  """Every record of one notification, in order: a 16-byte legacy record, or N 20-byte records (N >= 1).
  Any invalid record rejects the whole notification (ValueError), so a corrupt packet never yields a partial batch."""
  if len(packet) == 16:
    return [decode_notification(packet)]
  if not packet or len(packet) % RECORD_SIZE:
    raise ValueError("Expected a 16-byte record or a multiple of 20-byte CH CAN records")
  return [decode_notification(packet[i:i + RECORD_SIZE]) for i in range(0, len(packet), RECORD_SIZE)]


class ReceiveClock:
  """Maps ESP32 source millis onto CLOCK_BOOTTIME (card's can clock); strictly increasing per notification.

  Without a running source clock the local arrival time is used. Once it runs, the offset may move toward the local
  clock by at most 2% of elapsed time, so drift cannot accumulate while a sudden transport delay is kept.
  """
  def __init__(self):
    self.reset()
    self.last_ns = 0

  def reset(self):
    self.previous_ms = self.previous_ns = self.offset_ns = None
    self.elapsed_ms = 0
    self.running = False

  def stamp(self, source_ms: int | None, now_ns: int) -> int:
    if source_ms is None:
      self.reset()
    if self.previous_ms is not None:
      delta = (source_ms - self.previous_ms) & 0xFFFFFFFF
      if delta >= 0x80000000:
        raise ValueError("CH CAN source time moved backwards")
      self.elapsed_ms += delta
      self.running |= delta > 0
    candidate_ns = now_ns - self.elapsed_ms * 1_000_000
    if not self.running:
      self.offset_ns = candidate_ns
    else:
      self.offset_ns = min(candidate_ns, self.offset_ns + (now_ns - self.previous_ns) // 50)
    self.last_ns = max(self.last_ns + 1, self.offset_ns + self.elapsed_ms * 1_000_000)
    self.previous_ms, self.previous_ns = source_ms, now_ns
    return self.last_ns


def ble_message(device: str, frame: dict | None, received_ns: int):
  """A bleTurnIntent carrying one CH frame; frame None is invalid (BOOT / BUS_OFF / disconnect), a link reset for card."""
  message = messaging.new_message("bleTurnIntent", valid=frame is not None)
  message.bleTurnIntent.sourceAddress = device
  if frame is not None:
    message.bleTurnIntent.chAddress = frame["id"]
    message.bleTurnIntent.chData = frame["data"]
    message.bleTurnIntent.chFlags = frame["flags"]
    message.bleTurnIntent.chReceivedNanos = received_ns
    message.bleTurnIntent.sourceMillis = frame["source_ms"] or 0
  return message


def relay(packets, publish, clock: ReceiveClock | None = None) -> None:
  """publish(frame | None, received_ns) for each relayed CH frame; None marks a link reset."""
  clock = ReceiveClock() if clock is None else clock
  for packet in packets:
    try:
      frames = decode_notifications(packet)
    except ValueError:
      continue  # one corrupt BLE notification must not end the stream
    for frame in frames:  # coalesced records in source order
      if frame["record_type"] == TX_DIAGNOSTIC:
        continue
      if frame["record_type"] in (BOOT, BUS_OFF):
        clock.reset()
        publish(None, 0)
        continue
      try:
        received_ns = clock.stamp(frame["source_ms"], boottime_ns())
      except ValueError:
        # A regressed record may be delayed data. Re-anchor on the next record, not this one.
        clock.reset()
        publish(None, 0)
        continue
      if frame["flags"] == 0 and frame["id"] in CH_ADDRESSES:
        publish(frame, received_ns)


def main():
  from openpilot.system.ui.lib.bluetooth_manager import BluetoothManager

  params = Params()
  pm = messaging.PubMaster(["bleTurnIntent"])
  delay = RETRY_MIN_S
  while True:
    address = params.get(DEVICE_PARAM, return_default=True)
    linked = False

    def publish(frame, received_ns, address=address):
      nonlocal linked
      linked |= frame is not None
      pm.send("bleTurnIntent", ble_message(address, frame, received_ns))

    try:
      relay(BluetoothManager().notifications(address, SERVICE_UUID, TX_UUID), publish)
    except Exception:
      # Bluetooth off, ESP32 unpowered or out of range: retry here instead of a Python restart and a 10 s rescan per crash.
      cloudlog.exception("ch_can_bled: BLE link failed")
    finally:
      publish(None, 0)  # disconnect or error: card disarms the 0x24A intent
    if linked:
      delay = RETRY_MIN_S
    time.sleep(delay)
    delay = min(delay * 2, RETRY_MAX_S)


if __name__ == "__main__":
  main()
