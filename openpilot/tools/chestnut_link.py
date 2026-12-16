"""Read-only C4 AUX sampling. Run over SSH with python3 - --label cable1 --seconds 60."""
import argparse
import json
import time
from pathlib import Path

AUX = Path('/sys/devices/platform/soc/a600000.ssusb')


def read(path):
  try:
    data = path.read_bytes()
    return data.strip().decode() if data else None
  except (OSError, UnicodeError):
    return None


def snapshot():
  role = read(Path('/sys/class/usbpd/usbpd0/current_dr'))
  cc = read(Path('/sys/class/power_supply/usb/typec_cc_orientation'))
  row = dict(role=role, lane={'1': 'a', '2': 'b'}.get(cc, 'unknown'), cc=cc, errors=None,
             offroad=read(Path('/data/params/d/IsOffroad')))
  for dev in AUX.glob('*.dwc3/xhci*/usb*/[0-9]*-*'):
    vid, pid = read(dev/'idVendor'), read(dev/'idProduct')
    if (vid, pid) not in (('3801', '0001'), ('add1', '0001')):
      continue
    address = read(dev/'devnum')
    speed = read(dev/'speed')
    raw = read(AUX/'portli')
    if address and address == read(dev/'devnum'):
      row.update(port=dev.name, address=address, speed=speed, vid=vid)
      if raw and speed and speed.isdecimal() and int(speed) >= 5000:
        try:
          row['errors'] = int(raw, 0) & 0xffff
        except ValueError:
          pass
      break
  return row


def summarize(rows):
  changes = losses = resets = errors = 0
  seconds = 0.
  lanes = {}
  for a, b in zip(rows, rows[1:]):
    if a.get('address') and not b.get('address'):
      losses += 1
    if any(a.get(k) != b.get(k) for k in ('port', 'address', 'lane', 'speed', 'role', 'vid', 'offroad')):
      changes += 1
      continue
    x, y = a['errors'], b['errors']
    if x is None or y is None or b['t'] <= a['t']:
      continue
    if y < x:
      resets += 1
      continue
    if y == 65535:
      continue
    elapsed = b['t'] - a['t']
    lane = lanes.setdefault(a.get('lane', 'unknown'), dict(seconds=0., errors=0))
    lane['seconds'] += elapsed
    lane['errors'] += y - x
    seconds += elapsed
    errors += y - x
  for lane in lanes.values():
    lane['errors_per_min'] = round(lane['errors']*60/lane['seconds'], 2)
    lane['seconds'] = round(lane['seconds'], 2)
  return dict(lanes=lanes, valid_seconds=round(seconds, 2), errors_added=errors, errors_per_min=round(errors*60/seconds, 2) if seconds else None,
              transitions=changes, presence_losses=losses, counter_resets=resets,
              saturated=any(r['errors'] == 65535 for r in rows), missing=sum(r['errors'] is None for r in rows))


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--label', required=True)
  parser.add_argument('--seconds', type=int, default=60)
  args = parser.parse_args()
  if not 1 <= args.seconds <= 3600:
    parser.error('duration must be 1 to 3600 seconds')
  rows = []
  start = time.monotonic()
  for i in range(args.seconds+1):
    time.sleep(max(0, start+i-time.monotonic()))
    row = dict(snapshot(), t=round(time.monotonic()-start, 3), label=args.label)
    print(json.dumps(row), flush=True)
    rows.append(row)
  print(json.dumps(dict(summary=summarize(rows), label=args.label)))
