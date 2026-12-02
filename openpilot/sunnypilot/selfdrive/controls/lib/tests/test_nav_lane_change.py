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


def idle(counter):
  """Neutral SCCM 0x249 frame; the car advances the counter every frame, a repeated counter is never re-sent."""
  from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import stalk_checksum
  data = bytearray((0, 0xA0 | counter, 0x00, 0x12))
  data[0] = stalk_checksum(data)
  return bytes(data)


def test_tesla_stalk_pulse():
  from types import SimpleNamespace
  from unittest.mock import Mock
  from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter

  class SM(dict):
    pass

  sm = SM(modelDataV2SP=SimpleNamespace(navLaneChange=-1, navigationActive=True, navigationModel=True),
          modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState='off')))
  sm.updated = {'modelDataV2SP': True}
  sm.valid = {'modelDataV2SP': True, 'navStateSP': False}
  sm.logMonoTime = {'modelDataV2SP': 1_000_000_000}
  a = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), sm)  # CH CAN off: navigation still signals
  a.ambient = Mock()
  a.ambient.take_can_sends.side_effect = lambda now: []
  a.turn_signals.nav_enabled = True
  a.lane_gate.lane_status, a.lane_gate.lane_status_ns = 10, 1_000_000_000
  cs = SimpleNamespace(canValid=True, vEgo=2., steeringPressed=False, gasPressed=False, brakePressed=False,
                       leftBlinker=False, rightBlinker=False, leftBlindspot=True, rightBlindspot=True)
  cc = SimpleNamespace(enabled=True, latActive=True)
  # Reference plugin's CRC/counter format: idle counter 15 -> left counter 0.
  assert idle(15) == bytes.fromhex("3baf0012")
  idles = (idle(c & 15) for c in range(15, 31))
  a.observe_can([(1_000_000_000, [(0x249, next(idles), 1)])])
  sends = a.control_sends(cs, cc, 1_000_000_000)
  assert len(sends) == 1
  assert sends[0].address == 0x249 and sends[0].src == 1
  assert sends[0].dat == bytes.fromhex("4aa00612")
  a.sm.updated['modelDataV2SP'] = False
  assert a.control_sends(cs, cc, 1_050_000_000) == []
  a.observe_can([(1_100_000_000, [(0x249, next(idles), 1)])])
  assert len(a.control_sends(cs, cc, 1_100_000_000)) == 1
  cs.brakePressed = True
  a.observe_can([(1_150_000_000, [(0x249, next(idles), 1)])])
  assert a.control_sends(cs, cc, 1_150_000_000) == []
  cs.brakePressed = False
  assert a.control_sends(cs, cc, 1_700_000_000) == []
  a.sm.updated['modelDataV2SP'] = True
  a.sm.logMonoTime['modelDataV2SP'] = 10_000_000_000
  a.lane_gate.lane_status_ns = 10_000_000_000
  a.observe_can([(10_000_000_000, [(0x249, next(idles), 1)])])
  assert len(a.control_sends(cs, cc, 10_000_000_000)) == 1
  a.sm.updated['modelDataV2SP'] = False
  a.sm.logMonoTime['modelDataV2SP'] = 10_600_000_000
  a.observe_can([(10_600_000_000, [(0x249, next(idles), 1)])])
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


def test_blindspot_holds_model_tap():
  d = Decider()
  left, right = (.9, .9), (.1, .1)
  for i in range(21):
    assert d.update(i * 50_000_000, True, True, left, right, True, blindspot_left=True) == 0
  assert d.update(1_050_000_000, True, True, left, right, True, blindspot_right=True) == LEFT


def nav_state(maneuver=15, distance=50, location=True, route=True, rerouting=False, has_state=True):
  from types import SimpleNamespace
  return SimpleNamespace(phoneLocationOk=location, routeOk=route, rerouting=rerouting, hasNavState=has_state,
                         navState=SimpleNamespace(maneuverType=maneuver, distanceToManeuverM=distance))


def test_turn_signal():
  from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import TurnSignal
  t = TurnSignal()
  assert t.update(nav_state(distance=81), 5., False) == 0
  assert t.update(nav_state(), 5., False) == LEFT
  assert t.update(nav_state(), 5., False) == 0  # once per approach
  assert t.update(nav_state(distance=0xFFFFFFFF), 5., False) == 0  # missing distance preserves the approach
  assert t.update(nav_state(maneuver=10), 5., False) == 0  # opposite direction at the same junction
  t = TurnSignal()
  assert t.update(nav_state(maneuver=10), 5., True) == 0  # blinker already on
  assert t.update(nav_state(maneuver=10), 0., False) == 0  # stopped: never signal
  assert t.update(nav_state(maneuver=10), 0.1, False) == 0  # standstill noise
  assert t.update(nav_state(maneuver=10), 1., False) == RIGHT  # not spent while stopped
  assert t.update(nav_state(maneuver=10), 0., False) == 0  # stop-and-go inside the zone: no second tap
  assert t.update(nav_state(maneuver=10), 1., False) == 0
  for gate in ({'maneuver': 9}, {'location': False}, {'route': False}, {'rerouting': True}, {'has_state': False},
               {'distance': 0}):
    t = TurnSignal()
    assert t.update(nav_state(**gate), 5., False) == 0, gate
  assert TurnSignal().update(nav_state(), 8.2, False) == 0  # at or above 20 mph - 3 km/h SP lane change could start
  t = TurnSignal()
  assert t.update(nav_state(), 5., False, blocked=LEFT) == 0  # a BLE request for the other side holds it
  assert t.update(nav_state(), 5., False) == LEFT  # not spent while held


def test_turn_signal_start_allowed_holds_without_spending():
  from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import TurnSignal
  t = TurnSignal()
  asked = []
  assert t.update(nav_state(), 5., False, start_allowed=lambda d: asked.append(d) or False) == 0  # obstructed: held
  assert asked == [LEFT]
  assert t.update(nav_state(), 5., False, start_allowed=lambda d: d == LEFT) == LEFT  # not spent while held
  assert t.update(nav_state(), 5., False, start_allowed=lambda d: True) == 0  # once per approach
  t = TurnSignal()
  assert t.update(nav_state(maneuver=10), 5., True, start_allowed=lambda d: asked.append(d) or True) == 0
  assert asked == [LEFT]  # blinker already on: never asks, never spends


def test_turn_signal_rearm_is_capped_per_approach():
  from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import TurnSignal
  t = TurnSignal()
  assert t.update(nav_state(), 5., False) == LEFT
  assert t.rearm()  # the first tap never reached the car
  assert t.update(nav_state(), 5., False) == LEFT
  assert not t.rearm()  # at most 2 starts per approach
  assert t.update(nav_state(), 5., False) == 0
  assert t.update(nav_state(distance=0xFFFFFFFF), 5., False) == 0  # missing distance preserves the budget
  assert t.update(nav_state(), 5., False) == 0
  for second in range(11):
    t.advance(second * 10**9, 5.)
    assert t.update(nav_state(distance=50 - second * 5), 5., False) == 0
  assert t.update(nav_state(), 5., False) == 0
  t.advance(11 * 10**9, 5.)
  assert t.update(nav_state(), 5., False) == LEFT
  assert t.rearm()
  assert t.update(nav_state(), 5., False, start_allowed=lambda d: False) == 0  # a held retry is not spent either
  assert t.update(nav_state(), 5., False) == LEFT
  assert not t.rearm()


def test_tesla_turn_signal_pulse():
  from types import SimpleNamespace
  from unittest.mock import Mock
  from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter

  class SM(dict):
    pass

  now = 1_000_000_000
  sm = SM(modelDataV2SP=SimpleNamespace(navLaneChange=0, navigationActive=True, navigationModel=True),
          modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState='off')), navStateSP=nav_state())
  sm.valid = {'modelDataV2SP': True, 'navStateSP': True}
  sm.updated = {'modelDataV2SP': True}
  sm.logMonoTime = {'modelDataV2SP': now, 'navStateSP': now}
  a = TeslaCardAdapter('tesla', SimpleNamespace(CS=None), sm)
  a.ambient = Mock()
  a.ambient.take_can_sends.side_effect = lambda _: []
  a.turn_signals.nav_enabled = True
  idles = (idle(c & 15) for c in range(15, 31))
  cs = SimpleNamespace(canValid=True, vEgo=5., steeringPressed=True, gasPressed=False, brakePressed=False,
                       leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False)
  cc = SimpleNamespace(enabled=True, latActive=False)  # turning at low speed: lateral may be off
  a.observe_can([(now, [(0x249, next(idles), 1)])])
  assert a.control_sends(cs, cc, now) == []  # driver input: no tap, and this approach's tap is not spent
  cs.steeringPressed = False
  sends = a.control_sends(cs, cc, now)
  assert len(sends) == 1 and sends[0].dat[2] & 15 == 6
  a.observe_can([(now + 100_000_000, [(0x249, next(idles), 1)])])
  assert len(a.control_sends(cs, cc, now + 100_000_000)) == 1  # pulse continues
  a.observe_can([(now + 700_000_000, [(0x249, next(idles), 1)])])
  assert a.control_sends(cs, cc, now + 700_000_000) == []  # 600 ms pulse over, no second tap this approach
  sm.logMonoTime['navStateSP'] = 0
  sm['navStateSP'] = nav_state(distance=0xFFFFFFFF)
  a.observe_can([(now + 800_000_000, [(0x249, next(idles), 1)])])
  assert a.control_sends(cs, cc, now + 800_000_000) == []  # stale nav: no tap, latch kept
  sm.logMonoTime['navStateSP'] = now + 900_000_000
  sm['navStateSP'] = nav_state()
  a.observe_can([(now + 900_000_000, [(0x249, next(idles), 1)])])
  assert a.control_sends(cs, cc, now + 900_000_000) == []
  sm['navStateSP'] = nav_state(distance=0xFFFFFFFF)
  assert a.control_sends(cs, cc, now + 950_000_000) == []  # missing distance preserves the approach
  cc.enabled = False
  sm['navStateSP'] = nav_state()
  a.observe_can([(now + 1_000_000_000, [(0x249, next(idles), 1)])])
  assert a.control_sends(cs, cc, now + 1_000_000_000) == []  # not engaged: panda would reject the clone
  cc.enabled = True
  sm.logMonoTime['navStateSP'] = now + 1_050_000_000
  a.observe_can([(now + 1_050_000_000, [(0x249, next(idles), 1)])])
  assert len(a.control_sends(cs, cc, now + 1_050_000_000)) == 1  # engaging inside the zone still signals


def test_desire_outputs_signal():
  import numpy as np
  from openpilot.sunnypilot.modeld_v2.big_model import BIG_OUTPUT_LEN, parse_big_outputs
  from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import intent_probs

  def taps(**hot):
    raw = np.zeros(BIG_OUTPUT_LEN, dtype=np.float32)
    raw[800:855] = -8.  # no blinker
    for index in hot.values():
      raw[index] = 8.
    d = Decider()
    left, right = intent_probs(parse_big_outputs(raw))
    return [d.update(i * 50_000_000, True, True, left, right, True) for i in range(21)][-1]

  desire_state, desire_pred = 2054, 855  # 8 classes; desire_pred is 4 rows x 8 classes
  for cls, direction in ((1, LEFT), (3, LEFT), (5, LEFT), (2, RIGHT), (4, RIGHT), (6, RIGHT)):
    assert taps(state=desire_state + cls) == direction, cls
    assert taps(pred=desire_pred + 8 + cls) == direction, cls  # second row
  assert taps(pred=desire_pred + 3 * 8 + 3) == 0  # fourth row is outside the horizon
  assert taps() == 0
  assert taps(blinker=833) == LEFT


def test_category_probs_split_desire_classes():
  import numpy as np
  from openpilot.sunnypilot.modeld_v2.big_model import BIG_OUTPUT_LEN, parse_big_outputs
  from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import category_probs, intent_probs

  def probs(index):
    raw = np.zeros(BIG_OUTPUT_LEN, dtype=np.float32)
    raw[800:855] = -8.  # no blinker
    raw[855:887] = -8.  # desire_pred quiet unless hot
    raw[index] = 8.
    output = parse_big_outputs(raw)
    result = category_probs(output)
    for got, want in zip(result['all'], intent_probs(output), strict=True):
      assert np.allclose(got, want)  # 'all' is exactly intent_probs
    return {kind: tuple(max(side) > .6 for side in sides) for kind, sides in result.items()}

  desire_state, desire_pred = 2054, 855
  for cls, lane_change, keep, everything in ((1, (False, False), (False, False), (True, False)),
                                             (2, (False, False), (False, False), (False, True)),
                                             (3, (True, False), (False, False), (True, False)),
                                             (4, (False, True), (False, False), (False, True)),
                                             (5, (False, False), (True, False), (True, False)),
                                             (6, (False, False), (False, True), (False, True))):
    for index in (desire_state + cls, desire_pred + cls, desire_pred + 8 + cls):
      assert probs(index) == {'lane_change': lane_change, 'keep': keep, 'all': everything}, (cls, index)
    assert probs(desire_pred + 2 * 8 + cls)['lane_change'] == (False, False)  # third row is outside the horizon
  assert probs(833)['all'] == (True, False) and probs(833)['lane_change'] == (False, False)  # meta blinker: 'all' only


def test_turn_signal_stop_rearm_keeps_the_retry_and_is_bounded():
  from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import TurnSignal, TURN_MAX_STOP_REARMS
  t = TurnSignal()
  assert t.update(nav_state(), 5., False) == LEFT
  assert t.rearm()  # the first tap never reached the car
  assert t.update(nav_state(), 5., False) == LEFT
  for _ in range(TURN_MAX_STOP_REARMS):  # each stop cancelled a lamp this tap lit: the creep restart signals again
    assert t.rearm_after_stop()
    assert t.update(nav_state(), 5., False) == LEFT
  assert not t.rearm_after_stop()
  assert t.update(nav_state(), 5., False) == 0
  assert not t.rearm()  # the failed-tap retry was spent before the stops
