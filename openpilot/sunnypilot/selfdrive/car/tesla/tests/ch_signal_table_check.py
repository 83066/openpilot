"""E2E check: ch_frames.MESSAGES against opendbc's Tesla DBCs.

  .venv/bin/python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_signal_table_check

For every signal the table shares with a DBC (explicit name map below) compare start bit, size, factor, offset, signedness
and byte order, then decode random frames with the table and with an independent extraction from the DBC definition.
Table signals that no DBC defines (0x247, 0x5D9, 0x309) are listed as unchecked. A mismatch listed in KNOWN_DEVIATIONS is
reported but does not fail: it is current behavior kept on purpose. Any other mismatch fails (exit code 1).
"""
import random
import sys
from pathlib import Path

from opendbc import DBC_PATH
from opendbc.can.dbc import DBC
from openpilot.sunnypilot.selfdrive.car.tesla.ch_frames import MESSAGES, decode

HW4 = "tesla_modely_hw4_perception.dbc"
CHASSIS = "tesla_can.dbc"
# table key -> (dbc file, dbc message address, {table signal: dbc signal})
DBC_MAP = {
  0x24A: (HW4, 586, {"DAS_offsetSide": "DAS_offsetSide", "DAS_plannerState": "DAS_plannerState",
                     "DAS_behaviorType": "DAS_behaviorType"}),
  0x238: (HW4, 568, {"UI_roadClass": "UI_roadClass", "UI_gpsRoadMatch": "UI_gpsRoadMatch",
                     "UI_controlledAccess": "UI_controlledAccess"}),
  0x399: (HW4, 921, {"DAS_autoLaneChangeState": "DAS_autoLaneChangeState", "DAS_statusCounter": "DAS_statusCounter"}),
  0x389: (HW4, 905, {"DAS_ppOffsetDesiredRamp": "DAS_ppOffsetDesiredRamp"}),
  0x239: (HW4, 569, {name: name for name in ("DAS_leftLaneExists", "DAS_rightLaneExists", "DAS_virtualLaneWidth",
                                             "DAS_virtualLaneViewRange", "DAS_virtualLaneC0", "DAS_leftLineUsage",
                                             "DAS_rightLineUsage", "DAS_leftFork", "DAS_rightFork")}),
  0x39B: (HW4, 923, {"DAS_blindSpotRearLeft": "DAS_blindSpotRearLeft", "DAS_blindSpotRearRight": "DAS_blindSpotRearRight"}),
  # Not in the HW4 perception DBC; the Chassis DBC has the same GPS motion message.
  0x2F8: (CHASSIS, 760, {name: name for name in ("UI_gpsHDOP", "UI_gpsVehicleHeading", "UI_gpsVehicleSpeed", "UI_gpsNmeaMIA")}),
}
# (table key, signal) -> why the table keeps a value the DBC does not have
KNOWN_DEVIATIONS = {
  (0x2F8, "UI_gpsNmeaMIA"): "table reads 2 bits at 53 ((motion >> 53) & 3, current gpsMotionValid rule); DBC defines 1 bit",
}


def dbc_value(dbc_sig, data: bytes):
  value = int.from_bytes(data, "little")
  raw = (value >> dbc_sig.lsb) & ((1 << dbc_sig.size) - 1)
  if dbc_sig.is_signed and raw >> (dbc_sig.size - 1):
    raw -= 1 << dbc_sig.size
  return raw * dbc_sig.factor + dbc_sig.offset


def main() -> int:
  rng = random.Random(0x5D9)
  dbcs: dict[str, DBC] = {}
  failures, known, checked = [], [], 0
  for key, (dbc_file, address, names) in DBC_MAP.items():
    dbc = dbcs.setdefault(dbc_file, DBC(str(Path(DBC_PATH) / dbc_file)))
    msg = dbc.msgs[address]
    table = {sig.name: sig for sig in MESSAGES[key].signals}
    for name, dbc_name in names.items():
      sig, dbc_sig = table[name], msg.sigs[dbc_name]
      differences = []
      if not dbc_sig.is_little_endian:
        differences.append("DBC signal is Motorola (big-endian); the table is little-endian")
      for field, mine, theirs in (("start bit", sig.start, dbc_sig.lsb), ("size", sig.size, dbc_sig.size),
                                  ("factor", sig.scale, dbc_sig.factor), ("offset", sig.offset, dbc_sig.offset),
                                  ("signed", sig.signed, dbc_sig.is_signed)):
        if mine != theirs:
          differences.append(f"{field}: table {mine} DBC {theirs}")
      checked += 1
      if sig.zero is not None and abs(sig.offset + sig.zero * sig.scale) > 1e-12:
        differences.append(f"zero {sig.zero} disagrees with offset {sig.offset}")
      if differences:
        (known if (key, name) in KNOWN_DEVIATIONS else failures).append(f"0x{key:X} {name}: " + "; ".join(differences))
        continue
      for _ in range(2000):
        data = bytes(rng.getrandbits(8) for _ in range(8))
        got, want = decode(key, data).values[name], dbc_value(dbc_sig, data)
        if abs(got - want) > 1e-9 * max(1.0, abs(want)):
          failures.append(f"0x{key:X} {name}: random frame {data.hex()} table {got} DBC {want}")
          break
    if MESSAGES[key].checksum:  # intake checks the Tesla additive checksum in byte 7
      sums = [sig for sig in msg.sigs.values() if "hecksum" in sig.name]
      if sums and sums[0].lsb != 56:
        failures.append(f"0x{key:X} {sums[0].name}: DBC checksum at bit {sums[0].lsb}, intake assumes byte 7")
    # a table signal missing from the map is a signal nobody cross-checked
    for name in table:
      if name not in names:
        failures.append(f"0x{key:X} {name}: shared message but signal not in DBC_MAP")
  for key in MESSAGES:
    if key not in DBC_MAP:
      print(f"UNCHECKED 0x{key:X}" if isinstance(key, int) else f"UNCHECKED 0x{key[0]:X} mux {key[1]}",
            "(no DBC): " + ", ".join(sig.name for sig in MESSAGES[key].signals))
  for line in known:
    print("KNOWN", line, "|", KNOWN_DEVIATIONS[next(k for k in KNOWN_DEVIATIONS if f"0x{k[0]:X} {k[1]}:" in line)])
  for line in failures:
    print("FAIL", line)
  print(f"{'PASS' if not failures else 'FAIL'}: {checked} shared signals, {len(known)} known deviation(s), {len(failures)} mismatch(es)")
  return 1 if failures else 0


if __name__ == "__main__":
  sys.exit(main())
