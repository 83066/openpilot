"""Blind-spot ambient lighting on 0x679: level 1 steady red, level 2 a 2.5 Hz blink (200 ms on / 200 ms off)."""
from openpilot.sunnypilot.selfdrive.car.tesla.ambient_lighting import ADDRESS, BUS, INTERVAL_NS, AmbientLightingController, alert_frame

MS = 1_000_000
BASE = 10_000 * MS
TEMPLATE = bytes((0x01, 10, 20, 30, 0x80 | 50, 0x06, 0x00))


def frames(level, count=8, night=True):
  ctl = AmbientLightingController(blindspot_ambient_enabled=True)
  ctl.blindspot_brightness = 30
  out = []
  for i in range(count):
    now = BASE + i * INTERVAL_NS
    ctl.observe_frame(now, ADDRESS, TEMPLATE, BUS)
    ctl.update_blindspot(level, 0, night, now)
    sends = ctl.take_can_sends(now)
    assert len(sends) == 1 and sends[0].address == ADDRESS and sends[0].src == BUS, sends
    out.append(sends[0].dat)
  return out


def test_level1_is_steady_red():
  for dat in frames(1):
    assert tuple(dat[1:4]) == (255, 0, 0) and dat[4] & 0x7F == 30 and dat[4] & 0x80


def test_level2_blinks_every_two_frames():
  on = [tuple(dat[1:4]) == (255, 0, 0) and dat[4] & 0x7F == 30 for dat in frames(2)]
  off = [tuple(dat[1:4]) == (0, 0, 0) and dat[4] & 0x7F == 0 for dat in frames(2)]
  assert on == [True, True, False, False, True, True, False, False]
  assert off == [not x for x in on]
  assert all(dat[5] & 0xF8 == 0xA8 for dat in frames(2))  # off frames still address the left targets


def test_level_change_restarts_blink_phase():
  ctl = AmbientLightingController(blindspot_ambient_enabled=True)
  colors = []
  for i, level in enumerate((1, 1, 1, 2, 2, 2)):
    now = BASE + i * INTERVAL_NS
    ctl.observe_frame(now, ADDRESS, TEMPLATE, BUS)
    ctl.update_blindspot(level, 0, True, now)
    colors.append(tuple(ctl.take_can_sends(now)[0].dat[1:4]))
  assert colors == [(255, 0, 0)] * 5 + [(0, 0, 0)]  # level 2 starts with 200 ms on


def test_alert_frame_signature_is_backward_compatible():
  assert alert_frame(TEMPLATE, "left", level=2, brightness=30) == alert_frame(TEMPLATE, "left", level=1, brightness=30)
  dark = alert_frame(TEMPLATE, "right", level=2, brightness=30, blink_on=False)
  assert tuple(dark[1:4]) == (0, 0, 0) and dark[4] & 0x7F == 0
