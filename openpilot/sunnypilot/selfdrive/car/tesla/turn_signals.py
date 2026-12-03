"""Bus 1 CH CAN 0x24A intent to a bounded stalk pulse on C3's VEHICLE bus."""
from opendbc.car.can_definitions import CanData
from openpilot.sunnypilot.selfdrive.car.tesla.ch_frames import INTENT_NAMES, VISUAL_DEBUG_ADDRESS, decode

INTENT_FRESH_NS = 2_000_000_000
# 0x24A runs at 10 Hz: a request needs >= 0.6 s of continuous same-direction intent (one frame above 0.5 s),
# with no inter-frame gap above 350 ms, before it may start a 0x249 pulse.
INTENT_CONFIRM_NS = 600_000_000
INTENT_CONFIRM_GAP_NS = 350_000_000
STOCK_FRESH_NS = 250_000_000
WARNING_FRESH_NS = 500_000_000
PULSE_NS = 350_000_000
INTERVAL_NS = 40_000_000  # below the 49.5 ms SCCM 0x249 cadence so every fresh counter can be cloned (panda allows 40 ms)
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


class StalkFrames:
  """Verified neutral 0x249 template, 0x311 blinker status and 0x249 TX shared by every stalk sender:
  one template, one counter, one start cooldown."""

  def __init__(self):
    self.template = b""
    self.template_ns = 0
    self.warning_ns = 0
    self.blinkers = 15
    self.last_started_ns = -MIN_GAP_NS
    self.last_tx_ns = -INTERVAL_NS
    self.last_counter = -1

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int) -> bool:
    """False when a stalk or blinker-status frame fails validation."""
    # shortcut: conventional SCCM stalk only; add other models after captured-frame validation.
    if (address, source) == (0x249, 1):
      if len(data) == 4 and data[0] == stalk_checksum(data) and data[2] & 15 == 0:
        self.template, self.template_ns = bytes(data), now_ns
        return True
      self.template = b""
      return False
    if (address, source) == (0x311, 0):
      if len(data) == 7 and data[0] == (0x14 + sum(data[1:])) & 255:
        self.blinkers, self.warning_ns = data[3] & 15, now_ns
        return True
      self.warning_ns = 0
      return False
    return True

  def template_fresh(self, now_ns: int) -> bool:
    return bool(self.template) and 0 <= now_ns - self.template_ns <= STOCK_FRESH_NS

  def warning_fresh(self, now_ns: int) -> bool:
    return self.warning_ns > 0 and 0 <= now_ns - self.warning_ns <= WARNING_FRESH_NS

  def blinker_status(self, direction: str) -> tuple[int, int]:
    """0x311 (own, opposite) blinker status for a left/right pulse."""
    left = direction == "left"
    return (self.blinkers if left else self.blinkers >> 2) & 3, (self.blinkers >> 2 if left else self.blinkers) & 3

  def send(self, direction: str, now_ns: int) -> list[CanData]:
    """One frame per fresh stock counter, at most every INTERVAL_NS."""
    if not self.template_fresh(now_ns) or now_ns - self.last_tx_ns < INTERVAL_NS or self.template[1] & 15 == self.last_counter:
      return []
    data = create_stalk_frame(self.template, direction)
    self.last_tx_ns, self.last_counter = now_ns, self.template[1] & 15
    return [CanData(0x249, data, 1)]


def decode_intent(data: bytes) -> str:
  """Direction of an 8-byte CH 0x24A frame; the caller checks bus and length."""
  return INTENT_NAMES[decode(VISUAL_DEBUG_ADDRESS, data).raw["DAS_behaviorType"]]


class TeslaChTurnSignals:
  def __init__(self, enabled: bool = False, stalk: StalkFrames | None = None, confirm_ns: int = INTENT_CONFIRM_NS):
    self.enabled = enabled  # 0x24A may start a 0x249 pulse
    self.stalk = stalk if stalk is not None else StalkFrames()
    self.confirm_ns = confirm_ns
    self.candidate_dir = "none"  # direction being confirmed while armed
    self.candidate_start_ns = 0
    self.candidate_last_ns = 0
    self.received_ns = 0
    self.direction = "none"  # last observed 0x24A intent
    self.armed = False
    self.pending = "none"
    self.pending_ns = 0
    self.pulse = "none"
    self.pulse_ns = 0

  def _disarm(self):
    self.armed = False
    self.pending = self.pulse = "none"
    self.candidate_dir = "none"

  def _confirm(self, direction: str, received_ns: int):
    """Latch pending only after confirm_ns of continuous same-direction samples."""
    if self.confirm_ns > 0:
      if self.candidate_dir != direction or received_ns - self.candidate_last_ns > INTENT_CONFIRM_GAP_NS:
        # First sample, a flip, or a gap: start a new window.
        self.candidate_dir, self.candidate_start_ns, self.candidate_last_ns = direction, received_ns, received_ns
        return
      self.candidate_last_ns = received_ns
      if received_ns - self.candidate_start_ns < self.confirm_ns:
        return
    self.armed, self.candidate_dir = False, "none"
    self.pending, self.pending_ns = direction, received_ns

  def reject(self):
    """A bus 1 0x24A that is not an 8-byte CH frame: never parsed, never renews, requires a new neutral."""
    self._disarm()

  def reset(self):
    self._disarm()
    self.received_ns = 0
    self.direction = "none"

  def observe_intent(self, direction: str, received_ns: int):
    # Every 0x24A frame is a sample; frames in one CAN batch share received_ns and are applied in order.
    if received_ns < self.received_ns:
      self._disarm()
      return
    if received_ns - self.received_ns > INTENT_FRESH_NS:
      self._disarm()
    self.received_ns, self.direction = received_ns, direction
    if direction == "none":
      self.armed = True
      self.pending = self.pulse = self.candidate_dir = "none"
    elif direction == "invalid" or self.pulse not in ("none", direction) or self.pending not in ("none", direction):
      self._disarm()  # unavailable or reversed: the next request needs a fresh valid neutral
    elif self.armed and self.pulse == "none" and self.pending == "none":
      self._confirm(direction, received_ns)

  def observe_frame(self, now_ns: int, address: int, data: bytes, source: int) -> bool:
    """False when a stalk or blinker-status frame fails validation (e.g. the driver moved the stalk)."""
    valid = self.stalk.observe_frame(now_ns, address, data, source)
    if not valid:
      self._disarm()
    return valid

  def update(self, car_state, controls_enabled: bool, now_ns: int, start_allowed=None) -> list[CanData]:
    """start_allowed(direction) -> bool: an explicit CH lane gate; False holds the request without sending 0x249."""
    if (not self.enabled or not controls_enabled or not car_state.canValid or
        not 0 <= now_ns - self.received_ns <= INTENT_FRESH_NS):
      self._disarm()
      return []
    if self.pulse != "none" and now_ns - self.pulse_ns >= PULSE_NS:
      self.pulse = "none"
    direction = self.pulse if self.pulse != "none" else self.pending
    if direction == "none":
      return []
    stock_fresh = self.stalk.template_fresh(now_ns)
    warning_fresh = self.stalk.warning_fresh(now_ns)
    if self.pulse == "none":
      if now_ns - self.pending_ns > STOCK_FRESH_NS or now_ns - self.stalk.last_started_ns < MIN_GAP_NS:
        self._disarm()
        return []
      if start_allowed is not None and not start_allowed(direction):
        # Blocked: drop the request but stay armed, so continued intent re-confirms once the block clears.
        self.pending, self.armed = "none", True
        return []
      if not stock_fresh or not warning_fresh or self.stalk.template_ns < self.pending_ns:
        return []
    left = direction == "left"
    own_blinker = car_state.leftBlinker if left else car_state.rightBlinker
    opposite_blinker = car_state.rightBlinker if left else car_state.leftBlinker
    own_status, opposite_status = self.stalk.blinker_status(direction)
    if (opposite_blinker or opposite_status != 0 or own_status == 3 or
        (self.pulse == "none" and (own_blinker or own_status != 0))):
      self._disarm()
      return []
    if self.pulse == "none":
      self.pulse, self.pulse_ns = direction, now_ns
      self.pending = "none"
      self.stalk.last_started_ns = now_ns
    if not stock_fresh or not warning_fresh:
      self._disarm()
      return []
    return self.stalk.send(direction, now_ns)  # local: a concurrent reset() cannot turn it into "none"
