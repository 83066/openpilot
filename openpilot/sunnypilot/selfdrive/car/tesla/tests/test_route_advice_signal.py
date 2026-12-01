from types import SimpleNamespace as S

from openpilot.sunnypilot.selfdrive.car.tesla.route_advice_signal import RouteAdviceLatch


def obs(t, move=-1, crossing=0, segment=4, group=7):
  return S(sampleMonoTime=t, direction=move, pathId=8, groupId=group, segment=segment, link=3, confirmedCrossing=crossing, crossingMonoTime=t)


def test_one_step_and_manual_takeover():
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  assert not latch.observe(obs(t), t)
  assert not latch.observe(obs(t), t + 20_000_000)
  assert latch.observe(obs(t + 1_000_000_000), t + 1_000_000_000) == -1
  latch.spend(t+1_000_000_000)
  assert not latch.observe(obs(t + 2_000_000_000), t + 2_000_000_000)
  latch.cancel()
  assert not latch.observe(None, t + 3_000_000_000)
  assert not latch.observe(obs(t + 4_000_000_000, crossing=-1), t + 4_000_000_000)
  assert not latch.observe(obs(t + 5_000_000_000), t + 5_000_000_000)


def test_stale_and_crossing():
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  assert not latch.observe(obs(t), t + 2_000_000_000)
  assert not latch.observe(obs(t), t)
  assert latch.observe(obs(t + 1_000_000_000), t + 1_000_000_000) == -1
  latch.spend(t+1_000_000_000)
  assert not latch.observe(obs(t + 2_000_000_000, crossing=-1), t + 2_000_000_000)
  assert latch.observe(obs(t + 3_000_000_000), t + 3_000_000_000) == -1


def test_ordinary_road_without_group():
  # Ordinary roads carry no Amap digital-track group (-1); the path/segment/link still identify the junction.
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  assert not latch.observe(obs(t, group=-1), t)
  assert latch.observe(obs(t + 1_000_000_000, group=-1), t + 1_000_000_000) == -1
  assert not latch.observe(obs(t + 2_000_000_000, group=-1, segment=-1), t + 2_000_000_000)
