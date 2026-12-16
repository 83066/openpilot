import io
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock
from types import SimpleNamespace
from openpilot.system.hardware.p4_nav import Capture, HEADER, FRAME, PREFIX, Turns, MS


class TestNav(unittest.TestCase):
  def test_capture(self):
    c = Capture()
    c.out = io.BytesIO()
    payload = b''.join(FRAME.pack(20, 0x218, bus, 8, b'12345678') for bus in range(3))
    for seq in [0, 2, 1]:
      data = HEADER.pack(b'NAV1', 1, seq, seq, 25) + payload
      c.accept(10, data)
      c.accept(11, data[:-1])
    self.assertEqual((c.count, c.gaps, c.old, c.loss), (9, 1, 1, 2))
    self.assertEqual(PREFIX.unpack_from(c.out.getvalue()), (10, len(data)))
    c.accept(20, HEADER.pack(b'NAV1', 2, 0, 0, 50)+payload)
    self.assertEqual(c.gaps, 1)

  def test_switch_defaults_off_and_toggles_live(self):
    with tempfile.TemporaryDirectory() as tmp:
      root, switch = Path(tmp) / 'raw', Path(tmp) / 'p4_nav_raw_enabled'
      c = Capture(root, switch)
      with mock.patch('time.CLOCK_BOOTTIME', time.CLOCK_MONOTONIC, create=True), \
           mock.patch('socket.socket') as sock_cls, mock.patch('openpilot.system.hardware.p4_nav.p4_link'), \
           mock.patch('shutil.disk_usage', return_value=SimpleNamespace(free=10 * 1024**3)), \
           mock.patch('socket.if_nametoindex', return_value=3):
        c.rotate('r1', 1)  # no switch file -> off: no socket, no file, no lease
        self.assertIsNone(c.sock)
        self.assertFalse(root.exists() and any(root.iterdir()))
        self.assertFalse(c.tick('192.168.43.2')['enabled'])
        sock_cls.return_value.sendmsg.assert_not_called()

        switch.write_text('1\n')  # on without restart: next tick opens capture and renews the P4 lease
        state = c.tick('192.168.43.2')
        self.assertTrue(state['enabled'], state)
        self.assertIsNone(state['error'], state)
        self.assertIsNotNone(c.sock)
        self.assertEqual(len(list(root.glob('nav-r1-*.bin'))), 1)
        self.assertEqual(sock_cls.return_value.sendmsg.call_args[0][0], [b'C4_NAV_1!'])

        switch.write_text('0')  # off again: closes socket, stops renewing (P4 lease expires)
        sends = sock_cls.return_value.sendmsg.call_count
        self.assertFalse(c.tick('192.168.43.2')['enabled'])
        self.assertIsNone(c.sock)
        self.assertEqual(sock_cls.return_value.sendmsg.call_count, sends)

  def test_stale(self):
    s = Turns()
    s.chassis(0, [dict(id='0x238', hex='a82d9cf01f0042fc', values={}),
                  dict(id='0x24a', hex='0000000080000000', values={})])
    self.assertEqual(s.sample(MS, None)['map'], dict(active=1, branch_m=None, ramps=0))
    self.assertNotIn('das', s.sample(350*MS, None))
    self.assertFalse(s.sample(1600*MS, None))

  def test_turns(self):
    for sign in (-1, 1):
      s = Turns()
      cs = SimpleNamespace(canValid=True, gearShifter='drive', vEgo=5, steeringAngleDeg=0,
                           leftBlinker=sign>0, rightBlinker=sign<0)
      s.sample(100*MS, cs)
      cs.steeringAngleDeg = 40*sign
      start = s.sample(300*MS, cs)
      self.assertEqual((start['direction'], start['blink_lead_ms'], start['match']), (sign, 200, True))
      cs.steeringAngleDeg = 0
      for t in (400, 600, 900):
        row = s.sample(t*MS, cs)
      self.assertEqual(row['event'], 'turn_end')
      cs.gearShifter = 'reverse'
      cs.steeringAngleDeg = 100
      self.assertFalse(s.sample(1000*MS, cs))

  @staticmethod
  def drive(s, kph, angles, headings=None, road_at=None, t=0):
    cs = SimpleNamespace(canValid=True, gearShifter='drive', vEgo=kph/3.6, steeringAngleDeg=0,
                         leftBlinker=True, rightBlinker=False)
    rows = []
    for i, a in enumerate(angles):
      t += 100*MS
      frames = []
      if headings:
        frames.append(dict(id='0x2f8', hex='', values=dict(UI_gpsNmeaMIA=0, UI_gpsVehicleHeading=headings[i])))
      if road_at is not None:
        street = 1 if i >= road_at else 0
        frames.append(dict(id='0x238', hex=f'28 0b 00 {0xf0 | street << 2:02x} 1f 00 00 00'.replace(' ', ''), values={}))
      s.chassis(t, frames)
      cs.steeringAngleDeg = a
      rows.append(s.sample(t, cs))
    return rows, t

  def test_uturn_heading_integrates_past_180(self):
    s = Turns()
    angles = [0] + [300]*40 + [0]*8
    headings = [100] + [100-5*i for i in range(1, 41)] + [-100+360]*8  # measured from turn start (95) to 260: 195 deg left
    rows, _ = self.drive(s, 20, angles, headings, road_at=30)
    end = next(r for r in rows if r.get('event') == 'turn_end')
    self.assertEqual((end['kind'], end['heading_delta_deg'], end['road_changed']), ('u_turn', -195.0, True))

  def test_slow_or_small_is_not_a_turn(self):
    for kph, swing, kind in ((5, 90, 'maneuver'), (30, 10, 'curve'), (30, 90, 'turn')):
      s = Turns()
      headings = [0] + [-swing*i/20 for i in range(1, 21)] + [-swing]*8
      rows, _ = self.drive(s, kph, [0] + [60]*20 + [0]*8, headings)
      end = next(r for r in rows if r.get('event') == 'turn_end')
      self.assertEqual(end['kind'], kind)

  def test_road_confirm_after_turn_end(self):
    s = Turns()
    headings = [0] + [-4.5*i for i in range(1, 21)] + [-90]*60
    rows, _ = self.drive(s, 30, [0] + [60]*20 + [0]*60, headings, road_at=50)
    end = next(r for r in rows if r.get('event') == 'turn_end')
    self.assertFalse(end['road_changed'])
    confirm = [r['road_confirm'] for r in rows if 'road_confirm' in r]
    self.assertEqual(len(confirm), 1)
    self.assertEqual(confirm[0]['kind'], 'turn')

  def test_road_confirm_expires(self):
    s = Turns()
    headings = [0] + [-4.5*i for i in range(1, 21)] + [-90]*120
    rows, _ = self.drive(s, 30, [0] + [60]*20 + [0]*120, headings, road_at=130)
    self.assertFalse(any('road_confirm' in r for r in rows))
