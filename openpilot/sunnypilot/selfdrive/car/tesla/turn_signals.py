"""CH BLE intent to a bounded stalk pulse on C3's VEHICLE bus."""
from opendbc.car.can_definitions import CanData

PEER_PARAM = "TeslaBleTurnSignalDevice"
INTENT_FRESH_NS = 2_000_000_000
STOCK_FRESH_NS = 250_000_000
WARNING_FRESH_NS = 500_000_000
PULSE_NS = 350_000_000
INTERVAL_NS = 50_000_000
MIN_GAP_NS = 3_000_000_000


def stalk_checksum(data: bytes) -> int:
  crc = 0
  for value in (data[1] & 0xF0, data[2], data[3], 0):
    crc ^= value
    for _ in range(8):
      crc = ((crc << 1) ^ 0x2F) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ (0x9B, 0xE8, 0x2A, 0xD3, 0xD3, 0x83, 0x4C, 0x5E, 0x3F, 0x5E, 0xE2, 0x28, 0x3A, 0x13, 0xAF, 0xCE)[data[1] & 15]


def create_stalk_frame(template: bytes, direction: str) -> bytes:
  if len(template) != 4 or template[0] != stalk_checksum(template) or template[2] & 15 or direction not in ("left", "right"):
    raise ValueError("Expected a valid neutral SCCM template and left/right direction")
  data = bytearray(template)
  data[1] = (data[1] & 0xF0) | ((data[1] + 1) & 15)
  data[2] |= 6 if direction == "left" else 2
  data[0] = stalk_checksum(data)
  return bytes(data)


class TeslaBleTurnSignals:
  def __init__(self, enabled: bool, peer: str):
    self.enabled = enabled
    self.peer = peer
    self.received_ns = 0
    self.armed = False
    self.pending = "none"
    self.pending_ns = 0
    self.pulse = "none"
    self.pulse_ns = 0
    self.last_started_ns = -MIN_GAP_NS
    self.last_tx_ns = -INTERVAL_NS
    self.last_counter = -1
    self.template = b""
    self.template_ns = 0
    self.warning_ns = 0
    self.blinkers = 15

  def _disarm(self):
    self.armed = False
    self.pending = self.pulse = "none"

  def observe_intent(self, direction: str, received_ns: int, peer: str, valid: bool):
    if not valid or peer != self.peer or received_ns < self.received_ns:
      self._disarm()
      return
    if received_ns == self.received_ns:
      return  # Other CH frames republish this sample; they must not renew or revoke it.
    if received_ns - self.received_ns > INTENT_FRESH_NS:
      self._disarm()
    self.received_ns = received_ns
    if direction != "none" and self.pulse not in ("none", direction):
      self._disarm()
    if direction == "none":
      self.armed = True
      self.pending = self.pulse = "none"
    elif self.armed:
      self.armed = False
      if self.pulse == "none":
        self.pending, self.pending_ns = direction, received_ns

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int):
    # shortcut: conventional SCCM stalk only; add other models after captured-frame validation.
    if (address, source) == (0x249, 1):
      if len(data) == 4 and data[0] == stalk_checksum(data) and data[2] & 15 == 0:
        self.template, self.template_ns = bytes(data), now_ns
      else:
        self.template = b""
        self._disarm()
    elif (address, source) == (0x311, 0):
      if len(data) == 7 and data[0] == (0x14 + sum(data[1:])) & 255:
        self.blinkers, self.warning_ns = data[3] & 15, now_ns
      else:
        self.warning_ns = 0
        self._disarm()

  def update(self, car_state, controls_enabled: bool, now_ns: int) -> list[CanData]:
    if (not self.enabled or not controls_enabled or not car_state.canValid or
        not 0 <= now_ns - self.received_ns <= INTENT_FRESH_NS):
      self._disarm()
      return []
    if self.pulse != "none" and now_ns - self.pulse_ns >= PULSE_NS:
      self.pulse = "none"
    direction = self.pulse if self.pulse != "none" else self.pending
    if direction == "none":
      return []
    stock_fresh = self.template and 0 <= now_ns - self.template_ns <= STOCK_FRESH_NS
    warning_fresh = self.warning_ns > 0 and 0 <= now_ns - self.warning_ns <= WARNING_FRESH_NS
    if self.pulse == "none":
      if now_ns - self.pending_ns > STOCK_FRESH_NS or now_ns - self.last_started_ns < MIN_GAP_NS:
        self._disarm()
        return []
      if not stock_fresh or not warning_fresh or self.template_ns < self.pending_ns:
        return []
    left = direction == "left"
    own_blinker = car_state.leftBlinker if left else car_state.rightBlinker
    opposite_blinker = car_state.rightBlinker if left else car_state.leftBlinker
    own_status = (self.blinkers if left else self.blinkers >> 2) & 3
    opposite_status = (self.blinkers >> 2 if left else self.blinkers) & 3
    if (opposite_blinker or opposite_status != 0 or own_status == 3 or
        (self.pulse == "none" and (own_blinker or own_status != 0))):
      self._disarm()
      return []
    if self.pulse == "none":
      self.pulse, self.pulse_ns = self.pending, now_ns
      self.pending = "none"
      self.last_started_ns = now_ns
    if not stock_fresh or not warning_fresh:
      self._disarm()
      return []
    if now_ns - self.last_tx_ns < INTERVAL_NS or self.template[1] & 15 == self.last_counter:
      return []
    data = create_stalk_frame(self.template, self.pulse)
    self.last_tx_ns, self.last_counter = now_ns, self.template[1] & 15
    return [CanData(0x249, data, 1)]
