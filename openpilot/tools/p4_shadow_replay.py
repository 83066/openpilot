"""Replay extracted C4 [logMonoTime, service, value] and P4 JSONL gzip files, without control processes."""
import gzip
import json
import sys
from collections import Counter

from openpilot.system.hardware.p4_shadow import Shadow, TTL


def stream(path):
  with gzip.open(path, 'rt') as src:
    for line in src:
      yield json.loads(line)


def replay(p4, op):
  state = Shadow()
  events = [(t, 0, k, value) for t, k, value in op if k in TTL]
  for row in p4:
    if 'frames' in row:
      events.append((row['rx_ns'], 1, '', row['frames']))
    elif 'radar' in row:
      events.append((row['rx_ns'], 2, '', row))
  events.sort(key=lambda e: e[:2])
  for t, typ, key, val in events:
    if typ == 0:
      state.add(key, t, val)
    elif typ == 1:
      state.chassis(t, val)
    else:
      yield t, state.evaluate(val)


def extract(directory, route):
  """Export only the OP samples needed for offline matching."""
  from pathlib import Path
  import re
  from openpilot.tools.lib.logreader import LogReader
  from openpilot.system.hardware.p4_shadow import sample
  if not re.fullmatch(r"[0-9a-f]{8}--[0-9a-f]{10}", route):
    raise ValueError("invalid route")
  for p in sorted(Path(directory).glob(route+"--*"), key=lambda p: int(p.name.split("--")[-1])):
    if (p/"rlog.lock").exists():
      continue
    for e in LogReader(str(p/"rlog.zst")):
      k = e.which()
      if k in ("carState", "radarState", "modelV2"):
        yield e.logMonoTime, k, sample(k, getattr(e, k)) if e.valid else None


if __name__ == '__main__':
  if sys.argv[1:2] == ["--extract"]:
    for record in extract(*sys.argv[2:]):
      print(json.dumps(record, separators=(',', ':')))
    sys.exit(0)
  p4_path, op_path, dest = sys.argv[1:]
  totals = Counter()
  with gzip.open(dest, 'xt') as out:
    for stamp, record in replay(stream(p4_path), stream(op_path)):
      for key in ('status', 'direction', 'space', 'lane_check', 'second', 'road_type', 'change_pair', 'change_check'):
        totals[key, record.get(key)] += 1
      out.write(json.dumps([stamp, record], allow_nan=False, separators=(',', ':'))+'\n')
  print(totals)
