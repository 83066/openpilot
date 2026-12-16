"""Read-only CH telemetry. Signal table and counter rules from dev-sp-k 136bba4 ch_frames.py."""
import struct
from typing import NamedTuple

LANE_ADDRESS, AUTO_LANE_ADDRESS = 0x247, 0x399
VISUAL_DEBUG_ADDRESS, CAR_LOG_ADDRESS, STATUS2_ADDRESS = 0x24A, 0x5D9, 0x389
GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, LANES_ADDRESS = 0x309, 0x2F8, 0x239
ROAD_ADDRESS = 0x238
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
    S("UI_gpsNmeaMIA", 53, 1), S("UI_mapSpeedLimitUnits", 46, 1), S("UI_mppSpeedLimit", 48, 5, 5),  # 1 = KPH; raw 31 = SNA
  )),
  LANES_ADDRESS: Message("DAS_lanes", 100 * MS, CH_FRESH_NS, (  # 10 Hz
    S("DAS_leftLaneExists", 0, 1), S("DAS_rightLaneExists", 1, 1), S("DAS_virtualLaneWidth", 4, 4, 0.3125, 2.0),
    S("DAS_virtualLaneViewRange", 8, 8), S("DAS_virtualLaneC0", 16, 8, 0.035, -3.5),
    S("DAS_leftLineUsage", 48, 2), S("DAS_rightLineUsage", 50, 2), S("DAS_leftFork", 52, 2), S("DAS_rightFork", 54, 2),
  )),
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


RECORD = struct.Struct("<IBB8sBBI")
IDS = {key if isinstance(key, int) else key[0] for key in MESSAGES}


class Decoder:
  def __init__(self):
    self.stamps = {}
    self.counter = None
    self.anchor = None

  def batch(self, packet: bytes, rx_ns: int, *, stop_history=None):
    if not packet or len(packet) % RECORD.size or len(packet) > 25 * RECORD.size:
      return [{"error": "length"}]
    records = list(RECORD.iter_unpack(packet))
    for idx, (addr, size, flags, data, kind, status, src) in enumerate(records):
      boot = idx == 0 and kind == 2 and addr == size == 0 and data == bytes(8)
      if flags or status or not (boot or (kind == 0 and size == 8 and addr in IDS)):
        return [{"error": "header"}]
    result = []
    for addr, _, _, data, kind, _, src in records:
      if kind == 2:
        self.__init__()
        if stop_history is not None:
          stop_history.latest.clear()
        result.append({"boot": src})
        continue
      # Unwrap the P4 clock. Only relative queue delay can be inferred without clock sync.
      if self.anchor is None:
        self.anchor = (src, rx_ns)
      ref, stamp = self.anchor
      delta = ((src - ref + 2**31) & 0xffffffff) - 2**31
      # Track oscillator drift at <=2% of elapsed source time, preserving bursts of queue delay.
      predicted = stamp + delta * MS
      stamp = min(rx_ns, predicted + min(max(0, rx_ns - predicted), max(0, delta) * MS // 50))
      if delta >= 0:
        self.anchor = (src, stamp)
      key = (addr, data[0] & 15) if addr == CAR_LOG_ADDRESS else addr
      row = {"id": hex(addr), "ms": src}
      if isinstance(key, tuple):
        row["mux"] = key[1]
      if addr != GPS_POSITION_ADDRESS:
        row["hex"] = data.hex()
      result.append(row)
      msg = MESSAGES.get(key)
      if msg is None:
        row["unknown_mux"] = True
        continue
      if msg.checksum and (sum(data[:7]) + (addr >> 8) + (addr & 255)) % 256 != data[7]:
        row["error"] = "checksum"
        continue
      prev = self.stamps.get(key)
      if prev is not None and stamp <= prev:
        row["error"] = "duplicate_or_old"
        continue
      if rx_ns - stamp > msg.fresh_ns:
        row["error"] = "stale"
        continue
      if addr in (ROAD_ADDRESS, GPS_MOTION_ADDRESS):
        row["stamp_ns"] = stamp
      frame = decode(key, data, stamp)
      if msg.counter:
        count = frame.raw[msg.counter]
        if self.counter is not None and stamp - prev <= msg.fresh_ns and not 1 <= ((count - self.counter) & 15) <= 7:
          row["error"] = "counter"
          continue
        self.counter = count
      self.stamps[key] = stamp
      if stop_history is not None:
        stop_history.observe(frame)
      row["values"] = {"accuracy": frame.values["accuracy"]} if addr == GPS_POSITION_ADDRESS else frame.values
    return result
