"""Tesla CH (Chassis CAN) frame table and intake.

MESSAGES is the one place that says which CH IDs card reads, how often they arrive, how long a cached frame stays fresh
and where every signal sits. Signals are (lsb start bit, size, scale, offset, signed) in the little-endian convention
value = int.from_bytes(data, "little"); physical value = raw * scale + offset. Names are the Tesla DBC names where the DBC
defines the signal (see tests/ch_signal_table_check.py, which compares this table with opendbc's DBC), otherwise the
name the docs use.
"""
from types import SimpleNamespace
from typing import NamedTuple

from opendbc.car.tesla.teslacan import tesla_checksum

LANE_ADDRESS, AUTO_LANE_ADDRESS = 0x247, 0x399
VISUAL_DEBUG_ADDRESS, CAR_LOG_ADDRESS, STATUS2_ADDRESS = 0x24A, 0x5D9, 0x389
GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, LANES_ADDRESS = 0x309, 0x2F8, 0x239
ROAD_ADDRESS = 0x238
DAS_STATUS_ADDRESS, DAS_STATUS_BUS = 0x39B, 2  # native Panda bus 2 (autopilot party); never relayed over BLE

GEOMETRY_LINE_USABLE = (1, 2)  # 0x239 DAS_{left,right}LineUsage AVAILABLE / FUSED; 0 REJECTED_UNAVAILABLE, 3 BLACKLISTED
GEOMETRY_FORK_SELECTED = 2  # 0x239 DAS_{left,right}Fork SELECTED

MS = 1_000_000
CH_FRESH_NS = 750 * MS  # default window: a 10 Hz frame survives 7 missed frames


class Signal(NamedTuple):
  name: str
  start: int  # lsb, little-endian
  size: int
  scale: float = 1
  offset: float = 0
  signed: bool = False
  zero: int | None = None  # raw value of physical 0, when offset == -zero * scale: decoded as (raw - zero) * scale, float-exact



class Message(NamedTuple):
  name: str
  period_ns: int | None  # nominal arrival period; None where no cadence is documented
  fresh_ns: int  # a cached frame older than this is stale
  signals: tuple[Signal, ...]
  checksum: bool = False  # Tesla additive checksum in byte 7
  counter: str | None = None  # rolling 4-bit counter signal, accepted only as a forward step (see ChFrameIntake)


S = Signal
# Key: address, or (0x5D9, mux). Other 0x5D9 muxes are valid frames that are not decoded.
MESSAGES: dict[int | tuple[int, int], Message] = {
  VISUAL_DEBUG_ADDRESS: Message("DAS_visualDebug", 100 * MS, CH_FRESH_NS, (  # 10 Hz
    S("DAS_offsetSide", 14, 2), S("DAS_plannerState", 28, 4),
    S("DAS_behaviorType", 56, 2),  # lane-change intent: 0 unavailable, 1 in-lane (the only neutral), 2 left, 3 right
  )),
  ROAD_ADDRESS: Message("UI_driverAssistMapData", 500 * MS, 1500 * MS, (  # 2 Hz; survive 2 missed frames
    S("UI_roadClass", 3, 3), S("UI_gpsRoadMatch", 28, 1), S("UI_controlledAccess", 37, 1),
  ), checksum=True),
  LANE_ADDRESS: Message("DAS_rqstedBehaviorStatus", 100 * MS, CH_FRESH_NS, (  # 10 Hz
    S("alcInternalState", 12, 4), S("behaviorReport", 16, 7), S("requestedBehaviorStatus", 40, 5),
    S("laneChangeState", 50, 6),
  )),
  AUTO_LANE_ADDRESS: Message("DAS_statusCH", 280 * MS, 1000 * MS, (  # ~3.6 Hz; R20 had a 978 ms gap between forward, checksum-valid frames
    S("DAS_autoLaneChangeState", 46, 5), S("DAS_statusCounter", 52, 4),
  ), checksum=True, counter="DAS_statusCounter"),
  (CAR_LOG_ADDRESS, 0): Message("carLogMux0", 1000 * MS, 2500 * MS, (  # 5 muxes at ~5 Hz: each mux repeats at ~1 Hz
    S("mux", 0, 4), S("alcAbortReason", 11, 4), S("alcState", 15, 3),
  )),
  (CAR_LOG_ADDRESS, 4): Message("carLogMux4", 1000 * MS, 2500 * MS, (
    S("mux", 0, 4), S("leadTargetDx", 4, 12, 0.0625), S("secondLeadTargetDx", 16, 12, 0.0625),
    S("leftLaneTargetDx", 28, 12, 0.0625), S("rightLaneTargetDx", 40, 12, 0.0625),  # 0 = NO_TARGET
    S("leadTargetVxRel", 52, 10, 0.1, -51.1),
  )),
  STATUS2_ADDRESS: Message("DAS_status2", 350 * MS, CH_FRESH_NS, (  # ~2.5-3.6 Hz
    S("DAS_ppOffsetDesiredRamp", 40, 8, 0.01, -1.28, zero=128),  # raw 128 = no offset
  )),
  GPS_POSITION_ADDRESS: Message("UI_locationStatus", None, 1500 * MS, (
    S("latitude", 0, 28, 1e-6, signed=True), S("longitude", 28, 29, 1e-6, signed=True), S("accuracy", 57, 7, 0.2),
  )),
  GPS_MOTION_ADDRESS: Message("UI_gpsVehicleSpeed", None, 1500 * MS, (
    S("UI_gpsHDOP", 0, 8, 0.1), S("UI_gpsVehicleHeading", 8, 16, 0.0078125), S("UI_gpsVehicleSpeed", 24, 16, 0.00390625),
    S("UI_gpsNmeaMIA", 53, 2),
  )),
  LANES_ADDRESS: Message("DAS_lanes", 100 * MS, CH_FRESH_NS, (  # 10 Hz
    S("DAS_leftLaneExists", 0, 1), S("DAS_rightLaneExists", 1, 1), S("DAS_virtualLaneWidth", 4, 4, 0.3125, 2.0),
    S("DAS_virtualLaneViewRange", 8, 8), S("DAS_virtualLaneC0", 16, 8, 0.035, -3.5),
    S("DAS_leftLineUsage", 48, 2), S("DAS_rightLineUsage", 50, 2), S("DAS_leftFork", 52, 2), S("DAS_rightFork", 54, 2),
  )),
  # Native bus 2 DAS_status, not a CH frame: the only blind-spot source; never relayed, kept across CH resets.
  DAS_STATUS_ADDRESS: Message("DAS_status", None, 1000 * MS, (
    S("DAS_blindSpotRearLeft", 4, 2), S("DAS_blindSpotRearRight", 6, 2),  # 0 clear, 1/2 warning levels, 3 SNA
  ), checksum=True),
}
MUX_SIGNAL = {CAR_LOG_ADDRESS: Signal("mux", 0, 4)}


def extract(value: int, sig: Signal) -> int:
  raw = (value >> sig.start) & ((1 << sig.size) - 1)
  return raw - (1 << sig.size) if sig.signed and raw >> (sig.size - 1) else raw


def physical(raw: int, sig: Signal):
  if sig.zero is not None:
    return (raw - sig.zero) * sig.scale
  value = raw * sig.scale
  return value + sig.offset if sig.offset else value


class ChFrame(NamedTuple):
  """One decoded frame: raw integers and physical values by signal name."""
  key: int | tuple[int, int]
  stamp_ns: int
  raw: dict
  values: dict


def decode(key, data: bytes, stamp_ns: int = 0) -> ChFrame:
  value = int.from_bytes(data, "little")
  raw = {sig.name: extract(value, sig) for sig in MESSAGES[key].signals}
  return ChFrame(key, stamp_ns, raw, {sig.name: physical(raw[sig.name], sig) for sig in MESSAGES[key].signals})


ZERO_FRAMES = {key: decode(key, bytes(8)) for key in MESSAGES}  # what a field reads before its first frame
# Every Chassis bus frame card reads (one entry per ID); ch_can_bled relays only these. 0x39B is native, never relayed.
CH_ADDRESSES = tuple(dict.fromkeys(key if isinstance(key, int) else key[0] for key in MESSAGES if key != DAS_STATUS_ADDRESS))
# Wired link: the ESP32 forwards the same CH frames onto the Vehicle bus (Panda bus 1) under these free IDs, raw 8-byte
# payload untouched. The intake restores the original ID before decoding and checksum checks.
CH_BUS1_REMAP: dict[int, int] = {0x560: ROAD_ADDRESS, 0x561: LANES_ADDRESS, 0x562: LANE_ADDRESS, 0x563: VISUAL_DEBUG_ADDRESS,
                                 0x564: GPS_MOTION_ADDRESS, 0x565: GPS_POSITION_ADDRESS, 0x566: STATUS2_ADDRESS,
                                 0x567: AUTO_LANE_ADDRESS, 0x568: CAR_LOG_ADDRESS}

INTENT_NAMES = ("invalid", "none", "left", "right")  # DAS_behaviorType: 0 unavailable, 1 in-lane (the only neutral)
# Bus 1 is the Vehicle bus, whose own 0x24A (1 byte) and 0x399 (3 bytes) must not be read as CH frames, so only remapped
# IDs are CH frames there. Only 8-byte frames are CH frames.
CH_WIRED_SOURCE = 1  # pandad can source: Panda bus 1
CH_BLE_SOURCE = 64  # pseudo can source; pandad sources are 0-3, +128 returned, +192 rejected
CH_DLC = 8
# A valid wired frame this recent (can clock) mutes BLE CH frames and BLE disconnects: never mix two links' counters.
CH_WIRED_PRIORITY_NS = 2_000_000_000


def fresh(stamp_ns: int, now_ns: int, window_ns: int = CH_FRESH_NS) -> bool:
  return 0 < stamp_ns <= now_ns and now_ns - stamp_ns <= window_ns


def valid_tesla_checksum(address: int, data: bytes, checksum_byte: int = 7) -> bool:
  """Standard Tesla additive checksum: address bytes plus every other data byte, mod 256."""
  return len(data) > checksum_byte and tesla_checksum(address, SimpleNamespace(start_bit=checksum_byte * 8), data) == data[checksum_byte]


def ble_can_list(messages) -> list:
  """bleTurnIntent messages, in arrival order, as can_list entries on CH_BLE_SOURCE stamped on the can clock.
  An invalid message (ESP32 BOOT / BUS_OFF, BLE disconnect) becomes an empty 0x24A: like any wrong-length CH frame it
  disarms the intent, and cached gate frames expire on their own."""
  entries = []
  for message in messages:
    ble = message.bleTurnIntent
    if not message.valid:
      entries.append((0, [(VISUAL_DEBUG_ADDRESS, b"", CH_BLE_SOURCE)]))
    elif ble.chFlags == 0:
      entries.append((ble.chReceivedNanos, [(ble.chAddress, bytes(ble.chData), CH_BLE_SOURCE)]))
  return entries


class ChFrameIntake:
  """The one place transport rules live. Every transport feeds feed(stamp_ns, address, data, source, now_ns); accepted
  frames reach `gate` already decoded (gate.accept(ChFrame)) and the 0x24A direction reaches `signals.ch`.

  Owns: wired bus 1 remap restore; the 8-byte rule and rejected_frames; wired-over-BLE priority (a recent wired frame
  mutes BLE frames and BLE invalid/disconnect entries); per-ID (0x5D9: per-mux) "never accept an older stamp"; the 0x238 /
  0x399 / 0x39B Tesla checksums; the 0x399 rolling counter. The gate never sees a rejected frame.

  gate:    .enabled, .accept(frame), .drop(key), .observe_das_status(left_raw, right_raw, stamp_ns), and .rejected_frames,
           which the intake counts (a length other than 8, or a 0x399 with a bad checksum / non-forward counter)
  signals: .ch with .observe_intent(direction, stamp_ns) and .reject(); looked up on every frame
  """

  def __init__(self, gate, signals):
    self.gate, self.signals = gate, signals
    self.last_wired_ns = 0  # can clock of the newest 8-byte wired (bus 1 remapped) CH frame
    self.auto_lane_counter: int | None = None  # 0x399 rolling counter of the last accepted frame
    self._stamps: dict = {}  # key -> stamp of the last accepted frame
    self._das_status_ns = 0  # kept across resets, like the gate's blind-spot state

  def reset(self) -> None:
    """CH disabled: forget ordering and the counter, so the next frames are accepted again."""
    self._stamps.clear()
    self.auto_lane_counter = None

  def feed(self, stamp_ns: int, address: int, data: bytes, source: int, now_ns: int) -> None:
    if source == CH_WIRED_SOURCE and address in CH_BUS1_REMAP:
      if len(data) == CH_DLC and self.gate.enabled:
        self.last_wired_ns = max(self.last_wired_ns, stamp_ns)
      self._accept(stamp_ns, CH_BUS1_REMAP[address], data)
    elif source == CH_BLE_SOURCE and address in CH_ADDRESSES:
      if not self._wired_active(stamp_ns or now_ns, now_ns):  # invalid BLE entries carry stamp 0
        self._accept(stamp_ns, address, data)
    elif (source, address) == (DAS_STATUS_BUS, DAS_STATUS_ADDRESS) and len(data) == CH_DLC and valid_tesla_checksum(address, data):
      if stamp_ns >= self._das_status_ns:  # never renewed or replaced by an older frame
        self._das_status_ns = stamp_ns
        raw = decode(DAS_STATUS_ADDRESS, data).raw
        self.gate.observe_das_status(raw["DAS_blindSpotRearLeft"], raw["DAS_blindSpotRearRight"], stamp_ns)

  def _wired_active(self, frame_ns: int, now_ns: int) -> bool:
    """A delayed BLE frame older than the newest wired one (negative age) is muted too."""
    return 0 < self.last_wired_ns <= now_ns and frame_ns - self.last_wired_ns <= CH_WIRED_PRIORITY_NS

  def _accept(self, stamp_ns: int, address: int, data: bytes) -> None:
    gate = self.gate
    if not gate.enabled:
      return
    if len(data) != CH_DLC:
      self.gate.rejected_frames += 1
      if address == VISUAL_DEBUG_ADDRESS:
        self.signals.ch.reject()
      return  # never parsed; cached gate frames keep their own timestamps and expire on their own
    key = (address, extract(int.from_bytes(data, "little"), MUX_SIGNAL[address])) if address in MUX_SIGNAL else address
    message = MESSAGES.get(key)
    if message is None:
      return
    frame = decode(key, data, stamp_ns)
    if address == VISUAL_DEBUG_ADDRESS:  # every 0x24A is an intent sample; the intent path orders and disarms itself
      self.signals.ch.observe_intent(INTENT_NAMES[frame.raw["DAS_behaviorType"]], stamp_ns)
    if message.checksum and not valid_tesla_checksum(address, data):
      if message.counter:
        self.gate.rejected_frames += 1
      elif stamp_ns >= self._stamps.get(key, 0):  # a corrupt road context invalidates an older cached one and keeps the order floor
        self._stamps[key] = stamp_ns
        gate.drop(key)
      return
    if message.counter:
      # A corrupt, repeated or delayed 0x399 must never renew or clear a fresh obstacle veto. While fresh, only a forward
      # modulo-16 step of 1..7 (normal +1, the 15 -> 0 wrap, up to 6 lost frames) is accepted; 0 is a repeat and 8..15 is
      # a frame from the past (4 -> 5 -> 4 is a step of 15). A stale gate resyncs on any frame with a valid checksum.
      counter = frame.raw[message.counter]
      if (self.auto_lane_counter is not None and fresh(self._stamps.get(key, 0), stamp_ns, message.fresh_ns) and
          not 1 <= (counter - self.auto_lane_counter) & 0xF <= 7):
        self.gate.rejected_frames += 1
        return
    if stamp_ns < self._stamps.get(key, 0):
      return
    self._stamps[key] = stamp_ns
    if message.counter:
      self.auto_lane_counter = counter
    gate.accept(frame)
