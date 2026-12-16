"""Passive P4 navigation diagnostics. Raw files stay outside the route uploader."""
import os
from pathlib import Path
import shutil
import socket
import struct
import time

from openpilot.selfdrive.controls.lib import p4_link

ROOT = Path('/data/p4_nav_raw')
HEADER = struct.Struct('<4sIIII')
FRAME = struct.Struct('<IIBB8s')
PREFIX = struct.Struct('<QH')  # C4 boottime ns, datagram bytes
MS = 1_000_000
# Full CAN capture switch. Off unless this file contains "1". Checked every second, no restart needed.
# The P4 only streams while the c4 renews the C4_NAV_1! lease, so off here also stops the P4 side within ~3 s.
SWITCH = Path('/data/p4_nav_raw_enabled')


def capture_enabled(switch=SWITCH):
  try:
    return switch.read_text().strip() == '1'
  except OSError:
    return False


def packets(path):
  with open(path, 'rb') as f:
    while prefix := f.read(PREFIX.size):
      if len(prefix) != PREFIX.size:
        return
      t, size = PREFIX.unpack(prefix)
      data = f.read(size)
      if len(data) != size:
        return
      yield t, HEADER.unpack_from(data), FRAME.iter_unpack(data[HEADER.size:])


class Capture:
  def __init__(self, root=ROOT, switch=SWITCH):
    self.root, self.switch = root, switch
    self.route = None
    self.out = self.sock = self.key = None
    self.count = self.gaps = self.old = self.loss = 0
    self.error = None

  def close(self):
    for obj in (self.sock, self.out):
      if obj:
        try:
          obj.close()
        except OSError:
          pass
    self.sock = self.out = None

  def rotate(self, route, stamp):
    self.route = route
    if not capture_enabled(self.switch):
      self.close()
      return
    try:
      if self.out:
        self.out.close()
      self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
      files = sorted((p.stat().st_mtime_ns, p.stat().st_size, p) for p in self.root.glob('nav-*.bin'))
      total = sum(size for _, size, _ in files)
      for _, size, p in files:
        if total < 1024**3 and shutil.disk_usage(self.root).free > 3 * 1024**3:
          break
        p.unlink()
        total -= size
      if shutil.disk_usage(self.root).free <= 3 * 1024**3:
        raise OSError('reserve')
      self.out = (self.root / f'nav-{route}-{stamp}.bin').open('xb', buffering=65536)
      os.fchmod(self.out.fileno(), 0o600)
      if self.sock is None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        p4_link.enable_metadata(self.sock)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 512*1024)
        self.sock.bind(('', 19202))
        self.sock.setblocking(False)
      self.error = None
    except OSError as exc:
      self.error = str(exc)
      self.close()

  def tick(self, ip):
    enabled = capture_enabled(self.switch)
    if not enabled and self.sock:
      self.close()
    elif enabled and not self.sock and self.route is not None:
      self.rotate(self.route, time.clock_gettime_ns(time.CLOCK_BOOTTIME))
    if self.sock:
      try:
        self.out.flush()
        if ip:
          info = struct.pack('=I4s4x', socket.if_nametoindex(p4_link.AP), socket.inet_aton('192.168.43.1'))
          self.sock.sendmsg([b'C4_NAV_1!'], [(socket.IPPROTO_IP, p4_link.IP_PKTINFO, info)], 0, (ip, 19200))
        self.error = None
      except OSError as exc:
        self.error = str(exc)
    return dict(enabled=enabled, frames=self.count, gaps=self.gaps, late=self.old, ring_loss=self.loss, error=self.error)

  def drain(self, ip):
    try:
      for _ in range(8):
        data, sender = p4_link.receive(self.sock)
        if ip and sender == ip:
          self.accept(time.clock_gettime_ns(time.CLOCK_BOOTTIME), data)
    except BlockingIOError:
      pass
    except OSError as exc:
      self.error = str(exc)
      self.close()

  def accept(self, stamp, data):
    n, tail = divmod(len(data)-HEADER.size, FRAME.size)
    if tail or not 1 <= n <= 78 or data[:4] != b'NAV1':
      return
    _, key, seq, drops, _ = HEADER.unpack_from(data)
    if key != self.key:
      self.key, self.last, self.drops = key, -1, 0
    delta = (seq-self.last) & 0xffffffff
    if 0 < delta < 2**31:
      self.gaps += delta-1
      self.loss += (drops-self.drops) & 0xffffffff
      self.last, self.drops = seq, drops
    else:
      self.old += 1
    self.out.write(PREFIX.pack(stamp, len(data)) + data)
    self.count += n


TURN_MIN_KPH = 10      # slower than this is a parking or pull-out maneuver
TURN_MIN_HEADING = 30  # degrees of GPS heading change for a real turn
UTURN_HEADING = 150
ROAD_CONFIRM_MS = 8000  # 0x238 road fields switch ~5 s after the turn starts


def wrap(deg):
  return (deg+180) % 360 - 180


class Turns:
  """Blinker hypothesis vs observed steering. No navigation direction inferred from availability."""
  def __init__(self):
    self.signals = {}
    self.last = self.blink = self.start = self.center = 0
    self.road = self.road_at = None
    self.pending = None

  def chassis(self, t, frames):
    for f in frames:
      if 'error' in f or 'values' not in f:
        continue
      if f['id'] == '0x238':
        d = bytes.fromhex(f['hex'])
        code = d[4] & 31
        self.signals['map'] = (t, dict(active=d[3]>>5 & 1, branch_m=None if code == 31 else code*10, ramps=d[4]>>6))
        # UI_roadClass, UI_mapSpeedLimit, UI_streetCount: a new tuple means the map matched a new road
        road = (d[0]>>3 & 7, d[1] & 31, d[3]>>2 & 3)
        if self.road is not None and road != self.road:
          self.road_at = t
        self.road = road
        self.signals['road'] = (t, dict(road_class=road[0], speed_limit=road[1], streets=road[2]))
      elif f['id'] == '0x24a':
        d = bytes.fromhex(f['hex'])
        self.signals['das'] = (t, dict(available=d[4]>>7, distance_code=d[5], usage=d[1]&3))
      elif f['id'] == '0x2f8' and not f['values']['UI_gpsNmeaMIA']:
        self.signals['heading'] = (t, f['values']['UI_gpsVehicleHeading'])

  def road_changed(self, since):
    return self.road_at is not None and self.road_at >= since

  def kind(self):
    if self.heading is None:
      return 'unknown'
    if self.max_kph < TURN_MIN_KPH:
      return 'maneuver'
    if abs(self.heading) < TURN_MIN_HEADING:
      return 'curve'
    return 'u_turn' if abs(self.heading) >= UTURN_HEADING else 'turn'

  def track_heading(self, t, row):
    # integrate per-update deltas so turns past 180 deg (U-turns) keep their size and sign
    stamp, value = self.signals.get('heading', (None, None))
    if self.heading is None or 'heading' not in row:
      self.heading = None
    elif stamp != self.heading_at:
      self.heading += wrap(value-self.heading_prev)
      self.heading_prev, self.heading_at = value, stamp

  def sample(self, t, cs):
    row = {k: v for k, (stamp, v) in self.signals.items() if 0 <= t-stamp <= (300 if k == 'das' else 1500)*MS}
    if self.pending and self.road_changed(self.pending['start_ns']):
      row['road_confirm'] = dict(self.pending, after_end_ms=(self.road_at-self.pending['end_ns'])//MS)
      self.pending = None
    elif self.pending and t-self.pending['end_ns'] > ROAD_CONFIRM_MS*MS:
      self.pending = None
    if not cs or not cs.canValid or str(cs.gearShifter) != 'drive' or not 0 <= cs.vEgo < 100 or not abs(cs.steeringAngleDeg) < 1500:
      self.last = self.start = self.blink = 0
      return row
    if not 0 < t-self.last <= 400*MS:
      self.blink = self.start = 0
    self.last = t
    side = int(cs.leftBlinker)-int(cs.rightBlinker)
    if side != self.blink:
      self.blink, self.since = side, t
    kph = round(cs.vEgo*3.6, 1)
    row.update(blinker=side, angle=cs.steeringAngleDeg, kph=kph)
    a = cs.steeringAngleDeg
    if not self.start and abs(a) >= 30 and cs.vEgo >= 1:
      self.start, self.center, self.peak, self.max_kph = t, 0, abs(a), kph
      self.direction = 1 if a > 0 else -1
      self.match = side == self.direction if side else None
      initial = self.signals.get('heading')
      self.heading = 0.0 if 'heading' in row else None
      self.heading_prev, self.heading_at = initial[1] if initial else None, initial[0] if initial else None
      row.update(event='turn_candidate', direction=self.direction, match=self.match,
                 blink_lead_ms=(t-self.since)//MS if side else None)
    elif self.start:
      self.peak = max(self.peak, abs(a))
      self.max_kph = max(self.max_kph, kph)
      self.track_heading(t, row)
      self.center = (self.center or t) if abs(a) < 15 else 0
      if (self.center and t-self.center >= 500*MS) or t-self.start > 30_000*MS or a*self.direction < -30:
        kind = self.kind()
        road = self.road_changed(self.start)
        row.update(event='turn_end', start_ns=self.start, peak_deg=self.peak,
                   heading_delta_deg=None if self.heading is None else round(self.heading, 1),
                   direction=self.direction, timeout=t-self.start > 30_000*MS, kind=kind,
                   max_kph=self.max_kph, match=self.match, road_changed=road)
        if kind in ('turn', 'u_turn') and not road:
          self.pending = dict(start_ns=self.start, end_ns=t, kind=kind)
        self.start = 0
    return row
