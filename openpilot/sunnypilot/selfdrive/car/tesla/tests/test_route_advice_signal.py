import pytest
from types import SimpleNamespace as S

from openpilot.sunnypilot.selfdrive.car.tesla.route_advice_signal import RouteAdviceLatch


def obs(t, move=-1, crossing=0, segment=4, group=7, path=8):
  return S(sampleMonoTime=t, direction=move, pathId=path, groupId=group, segment=segment, link=3, confirmedCrossing=crossing,
           crossingMonoTime=t)


def nav(distance, remaining=None):
  state = S(onRoute=True, navigationFed=False, distanceToManeuverM=distance)
  if remaining is not None:
    state.routeRemainingM = remaining
  return S(hasNavState=True, phoneLocationOk=True, routeOk=True, rerouting=False, navState=state)


def drive(latch, t, seconds, speed, distance, advice_fn):
  """advance() at 10 Hz like the arbiter; advice_fn(t) gives the advice for each step."""
  for _ in range(int(seconds * 10)):
    t += 100_000_000
    latch.advance(t, speed, nav(distance), advice_fn(t))
  return t


def paused_on_path_8():
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  for dt in (0, 1_000_000_000):
    latch.advance(t + dt, 15.0, nav(100), obs(t + dt))
    latch.observe(obs(t + dt), t + dt)
  latch.cancel()  # driver touched the stalk on the candidate
  assert latch.paused is not None
  return latch, t + 1_000_000_000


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


def test_reroute_after_the_paused_junction_releases_the_latch():
  # The driver vetoed path 8's advice, missed that maneuver and AMap rerouted (path 9): the veto must not outlive the junction.
  latch, t = paused_on_path_8()
  t = drive(latch, t, 10.0, 15.0, 400, lambda now: obs(now, path=9, segment=0))
  assert latch.paused is None and latch.spent is None
  assert not latch.observe(obs(t, path=9, segment=0), t)
  assert latch.observe(obs(t + 1_000_000_000, path=9, segment=0), t + 1_000_000_000) == -1


def test_reroute_before_the_paused_junction_keeps_the_veto():
  latch, t = paused_on_path_8()
  t = drive(latch, t, 5.0, 15.0, 400, lambda now: obs(now, path=9, segment=0))  # 75 m of the 100 m: not past it yet
  assert latch.paused is not None
  assert not latch.observe(obs(t, path=9, segment=0), t)


def test_pause_during_a_nav_gap_still_counts_down():
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  for dt in (0, 1_000_000_000):
    latch.observe(obs(t + dt), t + dt)
  latch.advance(t + 1_000_000_000, 15.0, None, None)  # nav gap: no distance known
  latch.cancel()
  assert latch.paused is not None and latch.remaining is None
  t = drive(latch, t + 1_000_000_000, 10.0, 15.0, 100, lambda now: obs(now, segment=4))
  t = drive(latch, t, 1.0, 15.0, 300, lambda now: obs(now, segment=5))
  assert latch.paused is None


def test_pause_in_a_nav_gap_counts_from_the_locked_junction_not_the_new_route():
  # Locked during a nav gap 1 s after the last 100 m sample, then the first sample is a new route's 400 m maneuver:
  # the lock must count down from the old junction (dead-reckoned ~85 m), not from 400 m.
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  for dt in (0, 1_000_000_000):
    latch.advance(t + dt, 15.0, nav(100), obs(t + dt))
    latch.observe(obs(t + dt), t + dt)
  t = drive(latch, t + 1_000_000_000, 1.0, 15.0, 100, lambda now: None)  # nav gap
  latch.cancel()
  assert latch.paused is not None and latch.remaining == pytest.approx(85.0)
  drive(latch, t, 9.0, 15.0, 400, lambda now: obs(now, path=9, segment=0))  # 135 m: 50 m past the old junction
  assert latch.paused is None


def test_ch_pulse_gap_keeps_the_locked_junction_distance():
  # A 350 ms CH pulse skips advance(); nav drops meanwhile and the driver vetoes. The 300 m anchor must survive, so a
  # reroute's 40 m maneuver cannot unlock the veto ~230 m before the old junction.
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  for dt in (0, 1_000_000_000):
    latch.advance(t + dt, 15.0, nav(300), obs(t + dt))
    latch.observe(obs(t + dt), t + dt)
  t += 1_350_000_000
  latch.advance(t, 15.0, None, None)
  latch.cancel()
  assert latch.remaining == pytest.approx(300 - 15.0 * 0.35, abs=0.5)
  t = drive(latch, t, 6.0, 15.0, 40, lambda now: obs(now, path=9, segment=0))  # 90 m
  assert latch.paused is not None
  drive(latch, t, 16.0, 15.0, 40, lambda now: obs(now, path=9, segment=0))  # 330 m in all: past the old junction
  assert latch.paused is None


def test_unknown_distance_lock_is_not_seeded_from_a_new_route():
  # Locked with no distance ever known: a new route's maneuver is another junction and could unlock the veto early.
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  for dt in (0, 1_000_000_000):
    latch.observe(obs(t + dt), t + dt)
  latch.cancel()
  drive(latch, t + 1_000_000_000, 20.0, 15.0, 40, lambda now: obs(now, path=9, segment=0))
  assert latch.paused is not None


def paused_at_junction_900():
  """Paused on path 8 at a maneuver 100 m ahead with 1000 m of route left: junction_m 900."""
  latch = RouteAdviceLatch()
  t = 10_000_000_000
  for dt in (0, 1_000_000_000):
    latch.advance(t + dt, 15.0, nav(100, 1000), obs(t + dt))
    latch.observe(obs(t + dt), t + dt)
  latch.cancel()
  assert latch.paused is not None and latch.locked_junction == 900
  return latch, t + 1_000_000_000


def test_next_junction_on_the_route_releases_the_veto_at_once():
  # Back-to-back maneuvers: nav moved on to the next junction (junction_m 850) on the same path and segment. Dead reckoning
  # still puts the paused junction ahead, yet the route identity proves passage.
  latch, t = paused_at_junction_900()
  t += 100_000_000
  latch.advance(t, 15.0, nav(40, 890), obs(t))
  assert latch.paused is None and latch.locked_junction is None
  assert not latch.observe(obs(t), t)
  assert latch.observe(obs(t + 1_000_000_000), t + 1_000_000_000) == -1


def test_same_junction_keeps_the_veto_past_dead_reckoning():
  # Dead reckoning overshoots (15 m/s for 10 s = 150 m of the 100 m) and the segment advanced, but nav still reports the
  # paused junction (junction_m 905, within 20 m): the veto holds.
  latch, t = paused_at_junction_900()
  for _ in range(100):
    t += 100_000_000
    latch.advance(t, 15.0, nav(40, 945), obs(t, segment=5))
  assert latch.remaining < -30 and latch.paused is not None
  t += 100_000_000
  latch.advance(t, 15.0, nav(40), obs(t, segment=5))  # the same sample without routeRemainingM: the old rule releases
  assert latch.paused is None


def test_reroute_junction_falls_back_to_dead_reckoning():
  # A reroute (path 9) with a longer route: junction_m 1300 is no later junction of path 8, so the old rule decides.
  latch, t = paused_at_junction_900()
  route = lambda now: obs(now, path=9, segment=0)  # noqa: E731
  for _ in range(50):  # 75 m of the 100 m
    t += 100_000_000
    latch.advance(t, 15.0, nav(400, 1700), route(t))
  assert latch.paused is not None
  for _ in range(50):  # 150 m: past the paused junction
    t += 100_000_000
    latch.advance(t, 15.0, nav(400, 1700), route(t))
  assert latch.paused is None
