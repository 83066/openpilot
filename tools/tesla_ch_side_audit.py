#!/usr/bin/env python3
"""Offline C3 rlog audit: does Tesla CH 0x5D9 report a same-side vehicle before blindSpotRear turns on?

  tools/tesla_ch_side_audit.py <rlog | route> [--threshold 8] [--lookahead 10] [--csv out.csv]
  tools/tesla_ch_side_audit.py --self-test

Prints a change-only timeline of CH frames (0x5D9 mux 4/0, 0x247, 0x24A, 0x399, 0x389, 0x3E9, 0x5E9) from bleTurnIntent
(ESP32 over BLE, stamped at publish), the wired ESP32 link (bus 1 0x600-0x608, mapped back to the CH ID) or, in older
gateway logs, bus 1,
AP-PARTY 0x39B on bus 0/2 and carState, then lists Scenario 1 windows: fresh 0 < same-side Dx <= threshold while at
least one fresh raw CAN source (0x399, 0x39B level 0) reports that side clear and none (0x399, 0x39B, valid carState)
reports a warning, with the lead time until 0x399 / 0x39B blindSpotRear first turns 1/2 (3 = SNA is never a warning).
Read-only: never sends CAN. Only 8-byte frames decode, matching card's CH rule.

Layouts: 0x247/0x24A/0x399/0x389/0x5D9 mux 4/0x5E9 from talas9/tesla-can-signal-db Model Y 2026.26.6.5 CH.dbc and
0x3E9 from its VEH.dbc (commit 4850104d); 0x5D9 mux 0 alc bits follow ch_lane_gate (verified on a HW4 capture).
"""
import argparse
import csv
import itertools
import os
import sys
import tempfile

from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import CH_BUS1_REMAP

CH_BUS = 1
PARTY_BUSES = (0, 2)
CAR_LOG_FRESH_NS = 2_500_000_000
BSR_FRESH_NS = 750_000_000  # 0x399 / 0x39B / carState blind-spot evidence; matches ch_lane_gate CH_FRESH_NS

# address -> [(name, start bit, size, scale, offset)], little-endian unsigned.
CH_SIGNALS = {
  0x247: [("alcInternalState", 12, 4, 1, 0), ("behaviorReport", 16, 7, 1, 0), ("rqstedBehaviorStatus", 40, 5, 1, 0),
          ("laneChangeState", 50, 6, 1, 0)],
  0x24A: [("offsetSide", 14, 2, 1, 0), ("plannerState", 28, 4, 1, 0), ("behaviorType", 56, 2, 1, 0)],
  0x399: [("blindSpotRearLeft", 4, 2, 1, 0), ("blindSpotRearRight", 6, 2, 1, 0), ("autoLaneChangeState", 46, 5, 1, 0)],
  0x389: [("ACC_report", 26, 5, 1, 0), ("ppOffsetDesiredRamp", 40, 8, 0.01, -1.28)],
  0x3E9: [("turnIndicatorRequest", 8, 3, 1, 0), ("turnIndicatorRequestReason", 33, 5, 1, 0),
          ("restrictDoorReleaseLeft", 50, 1, 1, 0), ("restrictDoorReleaseRight", 51, 1, 1, 0)],
}
CAR_LOG_MUX = {
  4: [("leftLaneTargetDx", 28, 12, 0.0625, 0), ("rightLaneTargetDx", 40, 12, 0.0625, 0)],  # 0 = NO_TARGET
  0: [("carLogAlcAbortReason", 11, 4, 1, 0), ("carLogAlcState", 15, 3, 1, 0)],
}
ALERT_LOG_MUX = {  # 0x5E9 APP_alertLog, mux APP_alertID 0|14
  329: [("leftLaneReqAccel", 24, 7, 0.15625, -10), ("rightLaneReqAccel", 32, 7, 0.15625, -10), ("leftLaneAvailable", 39, 1, 1, 0),
        ("rightLaneAvailable", 40, 1, 1, 0), ("laneChangeLeft", 41, 1, 1, 0), ("laneChangeRight", 42, 1, 1, 0),
        ("leftLaneChngBehStatus", 43, 5, 1, 0), ("rightLaneChngBehStatus", 48, 5, 1, 0)],
  271: [("abortReason", 16, 5, 1, 0), ("direction", 21, 1, 1, 0), ("progress", 24, 8, 0.0039215, 0)],
  272: [("unavailableReason", 16, 4, 1, 0), ("lPillarBlocked", 24, 1, 1, 0), ("rPillarBlocked", 25, 1, 1, 0),
        ("lRepeaterBlocked", 26, 1, 1, 0), ("rRepeaterBlocked", 27, 1, 1, 0)],
}
PARTY_SIGNALS = [("blindSpotRearLeft", 4, 2, 1, 0), ("blindSpotRearRight", 6, 2, 1, 0), ("autoLaneChangeState", 46, 5, 1, 0)]


def _fields(value: int, signals) -> dict:
  out = {}
  for name, start, size, scale, offset in signals:
    raw = (value >> start) & ((1 << size) - 1)
    out[name] = raw if scale == 1 and offset == 0 else round(raw * scale + offset, 4)
  return out


def decode(address: int, bus: int, data: bytes):
  """(source label, fields) for an audited frame, else None."""
  if len(data) != 8:
    return None
  value = int.from_bytes(data, "little")
  if bus == CH_BUS:
    address = CH_BUS1_REMAP.get(address, address)  # wired ESP32 link; older gateway logs carry the CH ID itself
    if address in CH_SIGNALS:
      return f"ch{address:03X}", _fields(value, CH_SIGNALS[address])
    if address == 0x5D9 and (value & 0xF) in CAR_LOG_MUX:
      return f"ch5D9m{value & 0xF}", _fields(value, CAR_LOG_MUX[value & 0xF])
    if address == 0x5E9 and (value & 0x3FFF) in ALERT_LOG_MUX:
      return f"ch5E9m{value & 0x3FFF}", _fields(value, ALERT_LOG_MUX[value & 0x3FFF])
  elif bus in PARTY_BUSES and address == 0x39B:
    return f"party39B.b{bus}", _fields(value, PARTY_SIGNALS)
  return None


def iter_samples(events):
  """(logMonoTime, source, fields) from LogReader events, plus a trailing end-of-log clock marker."""
  max_t = 0
  for event in events:
    if event.logMonoTime > max_t:
      max_t = event.logMonoTime
    which = event.which()
    if which == "can":
      for frame in event.can:
        decoded = decode(frame.address, frame.src, bytes(frame.dat))
        if decoded is not None:
          yield event.logMonoTime, *decoded
    elif which == "bleTurnIntent" and event.valid and event.bleTurnIntent.chFlags == 0:
      decoded = decode(event.bleTurnIntent.chAddress, CH_BUS, bytes(event.bleTurnIntent.chData))
      if decoded is not None:
        yield event.logMonoTime, *decoded
    elif which == "carState" and event.valid:  # invalid carState is never evidence
      cs = event.carState
      yield event.logMonoTime, "carState", {
        "vEgo": round(cs.vEgo, 1), "leftBlinker": cs.leftBlinker, "rightBlinker": cs.rightBlinker,
        "leftBlindspot": cs.leftBlindspot, "rightBlindspot": cs.rightBlindspot, "cruiseEnabled": cs.cruiseState.enabled}
  if max_t > 0:
    yield max_t, None, None


def _blind_reading(source: str, fields: dict, side: str):
  """True warning, False clear, None for no valid reading. CAN levels follow opendbc carstate: 1/2 warn, 0 clear, 3 SNA.
  carState only warns: Tesla CarState collapses SNA 3 to False, so only a raw 0x399 / 0x39B level 0 is clear evidence."""
  if source == "carState":
    return True if fields.get(f"{side.lower()}Blindspot") else None
  if source.startswith(("ch399", "party39B")):
    level = fields.get(f"blindSpotRear{side}")
    return None if level is None or level not in (0, 1, 2) else level in (1, 2)
  return None


def audit(samples, threshold: float = 8.0, lookahead_s: float = 10.0):
  """(change rows, Scenario 1 windows). Rows: (t_ns, source, changed fields). vEgo alone never makes a row.

  Samples sharing a timestamp (one can message) are applied together before window state is evaluated. A window needs a
  fresh mux 4 Dx and fresh, valid same-side clear evidence with no fresh warning; it closes at the exact expiry of either.
  """
  state, rows, windows, open_window = {}, [], [], {}
  dx_ns = 0
  blind = {"Left": {}, "Right": {}}  # source -> (t_ns, reading); SNA stores None so it invalidates that source at once
  last_valid = {}  # (source, side) -> last non-SNA warning state, for onsets
  bsr_on = {"Left": [], "Right": []}  # (t_ns, source) where same-side CAN blindSpotRear goes not warning -> 1/2
  ordered = sorted(samples, key=lambda sample: sample[0])
  for t, batch in itertools.groupby(ordered, key=lambda sample: sample[0]):
    for side in list(open_window):
      if open_window[side]["deadline"] < t:
        open_window[side]["end"] = open_window[side]["deadline"]
        windows.append(open_window.pop(side))
    for _, source, fields in batch:
      if source is None:
        continue
      previous = state.get(source, {})
      changed = {k: v for k, v in fields.items() if previous.get(k) != v}
      if set(changed) - {"vEgo"} or source not in state:
        rows.append((t, source, changed))
      state[source] = {**previous, **fields}
      if source == "ch5D9m4":
        dx_ns = t
      for side in ("Left", "Right"):
        if f"blindSpotRear{side}" not in fields and f"{side.lower()}Blindspot" not in fields:
          continue
        reading = _blind_reading(source, fields, side)
        blind[side][source] = (t, reading)
        if reading is not None and source != "carState":
          if reading and not last_valid.get((source, side), False):
            bsr_on[side].append((t, source))
          last_valid[(source, side)] = reading
    dx_fresh = 0 < dx_ns <= t and t - dx_ns <= CAR_LOG_FRESH_NS
    for side in ("Left", "Right"):
      dx = state.get("ch5D9m4", {}).get(f"{side.lower()}LaneTargetDx", 0.0)
      fresh = [(t_src, r) for t_src, r in blind[side].values() if r is not None and t - t_src <= BSR_FRESH_NS]
      clear = bool(fresh) and not any(r for _, r in fresh)
      active = dx_fresh and 0 < dx <= threshold and clear
      if active:
        deadline = min(dx_ns + CAR_LOG_FRESH_NS, max(t_src for t_src, _ in fresh) + BSR_FRESH_NS)
        window = open_window.setdefault(side, {"side": side, "start": t, "min_dx": dx})
        window.update(end=t, min_dx=min(window["min_dx"], dx), deadline=deadline)
      elif side in open_window:
        open_window[side]["end"] = t
        windows.append(open_window.pop(side))
  windows.extend(open_window.values())  # their last update was the final batch, so end <= deadline already
  for window in windows:
    window.pop("deadline")
  for window in windows:
    for source in ("ch399", "party39B"):
      hits = [on for on, src in bsr_on[window["side"]] if src.startswith(source) and
              window["start"] <= on <= window["start"] + lookahead_s * 1e9]
      window[f"lead_{source}_s"] = (hits[0] - window["start"]) / 1e9 if hits else None
  return rows, sorted(windows, key=lambda w: w["start"])


def report(rows, windows, threshold, out=sys.stdout, csv_path=None):
  t0 = rows[0][0] if rows else 0
  for t, source, changed in rows:
    out.write(f"{(t - t0) / 1e9:10.3f} {source:<14} " + " ".join(f"{k}={v}" for k, v in changed.items()) + "\n")
  out.write(f"\nScenario 1 windows (0 < Dx <= {threshold} m, same-side blind spot fresh and clear): {len(windows)}\n")
  for w in windows:
    leads = {name: w[f"lead_{name}_s"] for name in ("ch399", "party39B")}
    lead = " ".join(f"{name}={'--' if value is None else f'{value:.2f}s'}" for name, value in leads.items())
    span = f"{(w['start'] - t0) / 1e9:9.3f}..{(w['end'] - t0) / 1e9:9.3f}s"
    out.write(f"  {w['side']:<5} {span} min Dx={w['min_dx']:.2f}m lead to blindSpotRear: {lead}\n")
  if csv_path:
    with open(csv_path, "w", newline="") as f:
      writer = csv.writer(f)
      writer.writerow(("t_s", "source", "field", "value"))
      for t, source, changed in rows:
        writer.writerows(((f"{(t - t0) / 1e9:.3f}", source, k, v) for k, v in changed.items()))


def _self_test() -> None:
  from openpilot.cereal import messaging
  from openpilot.tools.lib.logreader import LogReader

  ms = 1_000_000
  def can(t, frames):
    msg = messaging.new_message("can", len(frames))
    msg.logMonoTime = t
    for slot, (address, value, bus, dlc) in zip(msg.can, frames, strict=True):
      slot.address, slot.dat, slot.src = address, value.to_bytes(8, "little")[:dlc], bus
    return msg
  def car_state(t, blinker=False, left_blindspot=False, valid=True):
    msg = messaging.new_message("carState", valid=valid)
    msg.logMonoTime, msg.carState.vEgo, msg.carState.leftBlinker = t, 25.0, blinker
    msg.carState.leftBlindspot = left_blindspot
    return msg
  mux4 = lambda left, right: 4 | (round(left / 0.0625) << 28) | (round(right / 0.0625) << 40)  # noqa: E731
  base = 10_000 * ms
  events = [car_state(base), car_state(base + 50 * ms, blinker=True),
            can(base + 370 * ms, [(0x5D9, mux4(6.0, 0), 1, 8), (0x399, 0, 1, 8), (0x39B, 0, 0, 8)]),
            can(base + 1350 * ms, [(0x5D9, mux4(3.125, 0), 1, 8), (0x5D9, mux4(0.5, 0), 1, 7),  # 7-byte: ignored
                                   (0x5D9, mux4(0.5, 0), 0, 8)]),  # bus 0: not CH, ignored
            can(base + 2330 * ms, [(0x5D9, mux4(1.25, 0), 1, 8), (0x5D9, 2 | (0xFFF << 28), 1, 8),  # mux 2: ignored
                                   (0x5D9, 0x30310, 1, 8), (0x247, (7 << 40) | (6 << 12), 1, 8), (0x24A, (5 << 28) | (2 << 14), 1, 8),
                                   (0x389, (153 << 40) | (3 << 26), 1, 8), (0x3E9, (1 << 8) | (1 << 50), 1, 8),
                                   (0x5E9, 329 | (1 << 39) | (7 << 43), 1, 8)]),
            can(base + 3300 * ms, [(0x5D9, mux4(1.25, 0), 1, 8)]),
            can(base + 4720 * ms, [(0x399, 1 << 4, 1, 8)]),  # CH blindSpotRearLeft level 1
            can(base + 5220 * ms, [(0x39B, 1 << 4, 0, 8)])]
  # 2 Hz carState with blind spots False: never clear evidence on its own (CarState collapses SNA 3 to False).
  events += [car_state(base + k * 500 * ms, blinker=True) for k in range(1, 11)]
  events += [can(base + 370 * ms + k * 500 * ms, [(0x399, 0, 1, 8)]) for k in range(1, 9)]  # 2 Hz raw clear until 4.37 s
  with tempfile.TemporaryDirectory() as tmp:
    path = os.path.join(tmp, "rlog")
    with open(path, "wb") as f:
      f.write(b"".join(event.to_bytes() for event in events))
    rows, windows = audit(iter_samples(LogReader(path, sort_by_time=True)), threshold=8.0)
    csv_path = os.path.join(tmp, "out.csv")
    with open(os.devnull, "w") as devnull:
      report(rows, windows, 8.0, out=devnull, csv_path=csv_path)
    assert sum(1 for _ in open(csv_path)) > len(rows), "csv rows"
  values = {}
  for _, source, changed in rows:
    values.setdefault(source, {}).update(changed)
  assert values["ch5D9m0"] == {"carLogAlcAbortReason": 0, "carLogAlcState": 6}, values
  assert values["ch247"]["rqstedBehaviorStatus"] == 7 and values["ch247"]["alcInternalState"] == 6, values
  assert (values["ch24A"]["plannerState"], values["ch24A"]["offsetSide"]) == (5, 2), values
  assert (values["ch389"]["ppOffsetDesiredRamp"], values["ch389"]["ACC_report"]) == (0.25, 3), values
  assert values["ch3E9"]["turnIndicatorRequest"] == 1 and values["ch3E9"]["restrictDoorReleaseLeft"] == 1, values
  assert values["ch5E9m329"]["leftLaneAvailable"] == 1 and values["ch5E9m329"]["leftLaneChngBehStatus"] == 7, values
  dxs = [c["leftLaneTargetDx"] for _, s, c in rows if s == "ch5D9m4" and "leftLaneTargetDx" in c]
  assert dxs == [6.0, 3.125, 1.25], dxs  # short, bus 0 and mux 2 frames never decoded as mux 4
  assert len(windows) == 1 and windows[0]["side"] == "Left", windows
  w = windows[0]
  assert (w["start"], w["end"], w["min_dx"]) == (base + 370 * ms, base + 4720 * ms, 1.25), w
  assert abs(w["lead_ch399_s"] - 4.35) < 1e-9 and abs(w["lead_party39B_s"] - 4.85) < 1e-9, w

  s = 1_000 * ms
  m4 = lambda t, left: (t, "ch5D9m4", {"leftLaneTargetDx": left, "rightLaneTargetDx": 0.0})  # noqa: E731
  bs = lambda t, left, source="ch399": (t, source, {"blindSpotRearLeft": left, "blindSpotRearRight": 0})  # noqa: E731
  spans = lambda ws: [(w["side"], w["start"], w["end"]) for w in ws]  # noqa: E731

  # (a) mux 4 at 2.0 s expires at exactly 4.5 s (clear 0x399 every 0.4 s); the 6.0 s frame opens a second window.
  clear = [bs(2 * s + i * 400 * ms, 0) for i in range(14)]  # 2.0 .. 7.2 s
  _, split = audit(sorted([m4(2 * s, 5.0), m4(6 * s, 4.0)] + clear, key=lambda x: x[0]))
  assert spans(split) == [("Left", 2 * s, 4_500 * ms), ("Left", 6 * s, 7_200 * ms)], spans(split)
  assert [w["min_dx"] for w in split] == [5.0, 4.0], split

  # (b) no blind-spot evidence, or only SNA (3) / stale evidence, never opens a window.
  _, none = audit([m4(1 * s, 3.0), m4(2 * s, 3.0), m4(3 * s, 3.0)])
  _, sna = audit([m4(1 * s, 3.0), bs(1 * s, 3), bs(1 * s, 3, "party39B.b0"), m4(2 * s, 3.0), bs(2 * s, 3)])
  _, stale = audit([bs(1 * s, 0), m4(2 * s, 3.0)])
  assert none == sna == stale == [], (none, sna, stale)

  # (c) same-timestamp 0x5D9 mux 4 + active 0x399 / 0x39B (prior clear evidence) makes no zero-length window.
  for source in ("ch399", "party39B.b0"):
    _, same = audit([bs(1 * s, 0), bs(1 * s, 0, "party39B.b0"), m4(1_100 * ms, 3.0), bs(1_100 * ms, 2, source)])
    assert same == [], (source, same)

  # (d) 0 -> 3 (SNA) -> 1: onset is the level-1 frame. 0x39B stays clear, so the window lasts until the warning.
  _, onset = audit([m4(1 * s, 3.0), bs(1 * s, 0), bs(1 * s, 0, "party39B.b0"), bs(1_400 * ms, 3),
                    bs(1_400 * ms, 0, "party39B.b0"), bs(1_800 * ms, 1)])
  assert spans(onset) == [("Left", 1 * s, 1_800 * ms)], spans(onset)
  assert abs(onset[0]["lead_ch399_s"] - 0.8) < 1e-9 and onset[0]["lead_party39B_s"] is None, onset

  # (e) out-of-order route segments are sorted chronologically before grouping.
  _, reordered = audit([bs(1_700 * ms, 0), bs(1_400 * ms, 0), m4(1 * s, 3.0), bs(1 * s, 0)])
  assert spans(reordered) == [("Left", 1 * s, 1_700 * ms)], spans(reordered)

  # (f) trailing unaudited events extend an open window up to log end (or exact expiry if earlier).
  with tempfile.TemporaryDirectory() as tmp:
    p_trail = os.path.join(tmp, "trail_rlog")
    trail_events = [can(1 * s, [(0x5D9, mux4(3.0, 0), 1, 8), (0x399, 0, 1, 8)]),
                    can(1_400 * ms, [(0x123, 0, 0, 8)])]  # unaudited CAN ID at 1.4 s (< 1.75 s expiry)
    with open(p_trail, "wb") as f:
      f.write(b"".join(ev.to_bytes() for ev in trail_events))
    _, trail = audit(iter_samples(LogReader(p_trail, sort_by_time=True)))
    assert spans(trail) == [("Left", 1 * s, 1_400 * ms)], spans(trail)
    p_past = os.path.join(tmp, "past_rlog")
    past_events = [can(1 * s, [(0x5D9, mux4(3.0, 0), 1, 8), (0x399, 0, 1, 8)]),
                   can(2 * s, [(0x123, 0, 0, 8)])]  # unaudited event past 1.75 s expiry
    with open(p_past, "wb") as f:
      f.write(b"".join(ev.to_bytes() for ev in past_events))
    _, past = audit(iter_samples(LogReader(p_past, sort_by_time=True)))
    assert spans(past) == [("Left", 1 * s, 1_750 * ms)], spans(past)

  # (g) raw level 3 (SNA) plus carState.leftBlindspot=False is no clear evidence; carState True is still a warning.
  cs = lambda t, left: (t, "carState", {"leftBlindspot": left, "rightBlindspot": False})  # noqa: E731
  _, collapsed = audit([m4(1 * s, 3.0), bs(1 * s, 3), cs(1 * s, False), m4(2 * s, 3.0), bs(2 * s, 3), cs(2 * s, False)])
  _, warned = audit([m4(1 * s, 3.0), bs(1 * s, 0), cs(1 * s, True)])
  assert collapsed == warned == [], (collapsed, warned)

  # (h) invalid carState events are ignored: their warning neither blocks a window nor shows in the timeline.
  with tempfile.TemporaryDirectory() as tmp:
    for valid, expected in ((False, [("Left", 1 * s, 1_500 * ms)]), (True, [])):
      path = os.path.join(tmp, f"valid_{valid}_rlog")
      with open(path, "wb") as f:
        f.write(b"".join(ev.to_bytes() for ev in (can(1 * s, [(0x5D9, mux4(3.0, 0), 1, 8), (0x399, 0, 1, 8)]),
                                                   car_state(1 * s, left_blindspot=True, valid=valid),
                                                   can(1_500 * ms, [(0x399, 0, 1, 8)]))))
      rows, ws = audit(iter_samples(LogReader(path, sort_by_time=True)))
      assert spans(ws) == expected, (valid, spans(ws))
      assert any(source == "carState" for _, source, _ in rows) == valid, rows

  # (i) bleTurnIntent CH frames decode like bus 1 ones; an invalid one (ESP32 BOOT / BLE disconnect) carries no frame.
  def ble(t, address, value, valid=True):
    msg = messaging.new_message("bleTurnIntent", valid=valid)
    msg.logMonoTime = t
    msg.bleTurnIntent.chAddress, msg.bleTurnIntent.chData = address, value.to_bytes(8, "little")
    return msg
  samples = list(iter_samples([ble(1 * s, 0x5D9, mux4(3.0, 0)), ble(2 * s, 0x5D9, mux4(3.0, 0), valid=False)]))
  assert [sample[:2] for sample in samples] == [(1 * s, "ch5D9m4"), (2 * s, None)], samples

  # (j) wired ESP32 link: bus 1 0x600-0x608 decode as their CH IDs (raw payload); short ones and other buses never do.
  wired = {original: remapped for remapped, original in CH_BUS1_REMAP.items()}
  frames = [(wired[0x5D9], mux4(2.5, 0), 1, 8), (wired[0x399], 1 << 6, 1, 8), (wired[0x247], 6 << 12, 1, 8),
            (wired[0x24A], 5 << 28, 1, 8), (wired[0x389], 3 << 26, 1, 8), (wired[0x5D9], mux4(0.5, 0), 1, 7),
            (wired[0x399], 1 << 4, 0, 8), (wired[0x238], 0, 1, 8)]
  samples = list(iter_samples([can(1 * s, frames)]))
  assert [(src, f) for _, src, f in samples[:-1]] == [
    ("ch5D9m4", {"leftLaneTargetDx": 2.5, "rightLaneTargetDx": 0.0}),
    ("ch399", {"blindSpotRearLeft": 0, "blindSpotRearRight": 1, "autoLaneChangeState": 0}),
    ("ch247", {"alcInternalState": 6, "behaviorReport": 0, "rqstedBehaviorStatus": 0, "laneChangeState": 0}),
    ("ch24A", {"offsetSide": 0, "plannerState": 5, "behaviorType": 0}),
    ("ch389", {"ACC_report": 3, "ppOffsetDesiredRamp": -1.28})], samples
  print("TESLA_CH_SIDE_AUDIT_SELF_TEST_OK")


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("log", nargs="?", help="rlog path or route/segment identifier")
  parser.add_argument("--threshold", type=float, default=8.0, help="max same-side Dx in m for Scenario 1 (default 8)")
  parser.add_argument("--lookahead", type=float, default=10.0, help="s after a window start to look for blindSpotRear")
  parser.add_argument("--csv", help="also write the change timeline as CSV")
  parser.add_argument("--self-test", action="store_true", help="run the synthetic rlog check and exit")
  args = parser.parse_args()
  if args.self_test:
    _self_test()
    return
  if not args.log:
    parser.error("log is required unless --self-test")
  from openpilot.tools.lib.logreader import LogReader
  rows, windows = audit(iter_samples(LogReader(args.log, sort_by_time=True)), args.threshold, args.lookahead)
  report(rows, windows, args.threshold, csv_path=args.csv)


if __name__ == "__main__":
  main()
