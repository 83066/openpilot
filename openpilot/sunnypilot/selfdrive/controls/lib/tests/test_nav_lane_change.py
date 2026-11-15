from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import Decider, LEFT, RIGHT


def test_nav_lane_change():
  d = Decider()
  previous_time = 0
  previous_args = (True, True, (0., 0.), (0., 0.), True)

  def update(seconds, left=(0.7, 0.8), right=(0.1, 0.2), **gates):
    nonlocal previous_time, previous_args
    now = int(seconds * 1e9)
    for tick in range(previous_time + 50_000_000, now, 50_000_000):
      d.update(tick, *previous_args)
    previous_time = now
    previous_args = (gates.get('navigation_active', True), gates.get('big_frame', True),
                     left, right, gates.get('ready', True))
    return d.update(now, *previous_args)

  assert update(0, left=(0.6, 0.5)) == 0
  assert update(1) == 0
  assert update(1.99) == 0
  assert update(2) == LEFT
  assert update(9.99) == 0
  assert update(10) == LEFT
  assert update(18, ready=False) == 0
  assert update(18, big_frame=False) == 0
  assert update(19) == 0
  assert update(20, navigation_active=False) == 0
  assert update(21, left=(0.1, 0.2), right=(0.7, 0.8)) == 0
  assert update(22, left=(0.1, 0.2), right=(0.7, 0.8)) == RIGHT


def test_nav_short_fallback():
  for direction in (LEFT, RIGHT):
    d = Decider()
    left, right = ((.9,.9),(.1,.1)) if direction == LEFT else ((.1,.1),(.9,.9))
    taps = []
    for i in range(41):
      big = i % 15 != 0
      value = d.update(i * 50_000_000, big, big, left, right, True)
      assert not (value and not big)
      taps.append(value)
    assert [t for t in taps if t] == [direction]
    d = Decider()
    assert d.update(0, True, True, left, right, True) == 0
    assert d.update(500_000_000, False, False, left, right, True) == 0
    assert d.update(1_000_000_000, True, True, left, right, True) == 0
    assert d.update(1_500_000_000, False, True, left, right, True) == 0
    assert d.update(2_000_000_000, True, True, left, right, True) == 0


def test_tesla_stalk_pulse():
  from types import SimpleNamespace
  from unittest.mock import Mock
  from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter

  class SM(dict):
    updated = {'modelDataV2SP': True}
    valid = {'modelDataV2SP': True}
    logMonoTime = {'modelDataV2SP': 1_000_000_000}

  a = TeslaCardAdapter.__new__(TeslaCardAdapter)
  a.enabled = True
  a.car_interface = SimpleNamespace(CS=None)
  a.sm = SM(modelDataV2SP=SimpleNamespace(navLaneChange=-1, navigationActive=True, navigationModel=True),
            modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState='off')))
  a.ambient = Mock()
  a.ambient.take_can_sends.side_effect = lambda now: []
  a._night_mode = lambda now: True
  a.nav_enabled = True
  a.nav_template = None
  a.nav_template_ns = a.nav_sent_ns = a.nav_pulse_until = 0
  a.nav_last_tap = -8_000_000_000
  a.nav_turn = 0
  a.turn_signals = None
  a.traffic_control_observer = a.lighting_parser = None
  cs = SimpleNamespace(canValid=True, vEgo=2., steeringPressed=False, gasPressed=False, brakePressed=False,
                       leftBlinker=False, rightBlinker=False, leftBlindspot=True, rightBlindspot=True)
  cc = SimpleNamespace(latActive=True)
  # Reference plugin's CRC/counter format: idle counter 15 -> left counter 0.
  idle = bytes.fromhex("3baf0012")
  a.observe_can([(1_000_000_000, [(0x249, idle, 1)])])
  sends = a.control_sends(cs, cc, 1_000_000_000)
  assert len(sends) == 1
  assert sends[0].address == 0x249 and sends[0].src == 1
  assert sends[0].dat == bytes.fromhex("4aa00612")
  a.sm.updated['modelDataV2SP'] = False
  assert a.control_sends(cs, cc, 1_050_000_000) == []
  a.observe_can([(1_100_000_000, [(0x249, idle, 1)])])
  assert len(a.control_sends(cs, cc, 1_100_000_000)) == 1
  cs.brakePressed = True
  a.observe_can([(1_150_000_000, [(0x249, idle, 1)])])
  assert a.control_sends(cs, cc, 1_150_000_000) == []
  cs.brakePressed = False
  assert a.control_sends(cs, cc, 1_700_000_000) == []
  a.sm.updated['modelDataV2SP'] = True
  a.sm.logMonoTime['modelDataV2SP'] = 10_000_000_000
  a.observe_can([(10_000_000_000, [(0x249, idle, 1)])])
  assert len(a.control_sends(cs, cc, 10_000_000_000)) == 1
  a.sm.updated['modelDataV2SP'] = False
  a.sm.logMonoTime['modelDataV2SP'] = 10_600_000_000
  a.observe_can([(10_600_000_000, [(0x249, idle, 1)])])
  assert a.control_sends(cs, cc, 10_600_000_000) == []


def test_raw_big_model_blinker_output():
  import numpy as np
  from openpilot.sunnypilot.modeld_v2.big_model import BIG_OUTPUT_LEN, parse_big_outputs
  from openpilot.sunnypilot.modeld_v2.constants import Meta

  for direction, offset in ((LEFT, 833), (RIGHT, 834)):
    raw = np.zeros(BIG_OUTPUT_LEN, dtype=np.float32)
    raw[800:855] = -8.
    raw[offset] = 8.
    output = parse_big_outputs(raw)
    left = output['meta'][0, Meta.LEFT_BLINKER]
    right = output['meta'][0, Meta.RIGHT_BLINKER]
    decider = Decider()
    assert decider.update(0, True, True, left, right, True) == 0
    for i in range(1, 20):
      assert decider.update(i * 50_000_000, True, True, left, right, True) == 0
    assert decider.update(1_000_000_000, True, True, left, right, True) == direction
    assert decider.update(10_000_000_000, True, False, left, right, True) == 0
