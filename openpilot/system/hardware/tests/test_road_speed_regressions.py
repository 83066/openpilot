"""Independent actuator, manual override, preview and configuration regressions."""
from unittest.mock import patch

import pytest

from openpilot.system.hardware import road_speed_control as road
from openpilot.system.hardware.tests import test_road_speed_control as harness


def control():
  t = harness.TestRoadControl()
  t.setUp()
  t.cfg.update(maximum=120, offset=10)
  return t


def test_manual_never_bypasses_reductions():
  t = control()
  t.tick(80, 80)
  for i in range(40):
    cap, _ = t.tick(80, 94, int(i == 0))
    assert cap <= 90
  for i in range(25):
    cap, _ = t.tick(60, 94)
  assert cap == 70
  for limit in (0, 60, 40):
    for i in range(15):
      cap, ticks = t.tick(limit, 95, int(i == 0))
      assert cap <= 70 and 1 not in ticks
  assert cap == 50


def test_lower_manual_setting_survives_new_sign_and_lost_data():
  t = control()
  t.tick(80, 80)
  t.tick(80, 65, 63)
  for limit in (80, 40, 0, 100):
    for _ in range(20):
      cap, ticks = t.tick(limit, 65)
      assert cap <= 65 and 1 not in ticks
    if limit == 40:
      assert cap == 50
  assert t.ctrl.policy.manual


def test_matched_scroll_back_to_ceiling_resumes_only_after_confirmation():
  t = control()
  t.tick(80, 80)
  for i in range(16):
    cap, ticks = t.tick(80, 90, int(i == 0))
    assert not ticks
  assert not t.ctrl.policy.manual
  assert t.tick(100, 90)[1] == []
  for _ in range(10):
    cap, ticks = t.tick(100, 90)
  assert ticks == [1]


@pytest.mark.parametrize("offset", (0, 5, 10))
def test_offset_preview_reaches_planner_and_warning(offset):
  t = control()
  t.cfg.update(offset=offset)
  for i in range(10):
    row = t.ctrl.policy.step(t.now + i*100_000_000, t.cfg, 120, 120, 120/3.6, 120, 60, 150-i*3)
  t.ctrl.active, t.ctrl.row, t.ctrl.cap = True, row, row["target"]
  assert row["target"] == 60 + offset
  assert t.ctrl.ahead_distance() == 123
  assert road.short_notice(row, True, t.cfg, .9)


@pytest.mark.parametrize("accel", [-1., -.3, -.1, float("nan"), float("inf"), -float("inf")])
def test_no_up_on_braking_or_bad_command(accel):
  t = control()
  t.cc.actuators.accel = accel
  for _ in range(20):
    assert not t.tick(80, 50)[1]


def test_display_only_and_old_settings(tmp_path):
  with patch.object(road, "CONFIG", tmp_path/"cfg.json"):
    road.write(road.CONFIG, {"enabled": True, "mode": 0})
    assert not road.config()["sync"]
    road.write(road.CONFIG, {"enabled": True, "mode": 2, "source": 0, "sync": False, "maximum": 80})
    assert road.config() == dict(road.DEFAULTS, enabled=True, mode=2, source=0, sync=False, maximum=80, offset=0)


@pytest.mark.parametrize("next_sign,expected", [(80, 70), (100, 60), (0, 60)])
def test_early_manual_scroll_needs_same_confirmed_sign(next_sign, expected):
  t = control()
  t.tick(80, 60)
  assert t.tick(80, 70, 1)[0] == 60
  for _ in range(15):
    cap, ticks = t.tick(next_sign, 70)
    assert not ticks
  assert cap == expected and t.ctrl.policy.manual


@pytest.mark.parametrize("a", [-.01, float("nan"), float("inf")])
def test_invalid_or_braking_plan_blocks_upward_ticks(a):
  t = control()
  t.sm["longitudinalPlanSP"].aTarget = a
  for _ in range(20):
    assert not t.tick(80, 50)[1]


def test_shortfall_is_diagnostic_only_and_uses_effective_target():
  row = dict(source="ahead", conflict=False, preview_ready=True, ahead=60, target=70,
             effective_limit=70, speed_kph=120., distance=200.)
  assert road.preview_shortfall_m(row) == pytest.approx(29.07, abs=.01)
  for change in (dict(preview_ready=False), dict(conflict=True), dict(target=60), dict(distance=300.), dict(speed_kph=70.)):
    assert road.preview_shortfall_m(row | change) == 0.


@pytest.mark.parametrize("lost_samples", [1, 6, 60])
def test_car_sign_loss_after_complete_sync(lost_samples):
  t = control()
  t.cfg["source"] = 3
  speed = 60
  for _ in range(170):
    cap, ticks = t.tick(80, speed)
    if ticks:
      assert ticks == [1]
      speed += 1
  assert speed == cap == 90 and t.ctrl.pending is None
  for _ in range(lost_samples):
    assert t.tick(0, speed) == (90, [])
  for _ in range(15):
    assert t.tick(80, speed) == (90, [])
  for _ in range(6):
    cap, ticks = t.tick(60, speed)
  assert (cap, ticks) == (70, [63])


def test_partial_stock_response_cannot_commit_an_increase():
  t = control()
  t.cs.vEgo = 90 / 3.6
  for _ in range(11):
    cap, ticks = t.tick(80, 89)
  assert ticks == [1]
  t.tick(80, 90, stock=89)
  assert t.ctrl.feedback_status == "partial"
  assert t.tick(0, 90, stock=89) == (89, [])


def test_loss_during_raise_preserves_only_acknowledged_steps():
  t = control()
  for _ in range(11):
    cap, ticks = t.tick(80, 60)
  assert ticks == [1]
  t.tick(80, 61)
  assert t.tick(0, 61) == (61, [])
  for _ in range(10):
    assert t.tick(80, 61) == (61, [])
  assert t.tick(80, 61) == (90, [1])


@pytest.mark.parametrize("source", (2, 3))
def test_preview_independent_of_current_source_but_requires_match(source):
  for mapped, enabled, confirmed, expected in ((120, True, True, 70), (100, True, True, 120),
                                               (120, False, True, 120), (120, True, False, 120)):
    policy = road.SpeedPolicy()
    cfg = dict(road.DEFAULTS, enabled=True, source=source, ahead=enabled, offset=10)
    for i in range(12):
      row = policy.step(10**10 + i*10**8, cfg, 120, mapped, 120/3.6, 120, 60, 300-i*3, preview_confirmed=confirmed)
    assert row["target"] == expected
    assert road.active_preview(row) == (expected == 70)


def test_silent_can_after_sync_and_no_gps():
  t = control()
  t.cfg.update(source=3)
  for _ in range(11):
    cap, ticks = t.tick(80, 89)
  assert ticks == [1]
  assert t.tick(80, 90) == (90, [])
  observe = t.ctrl.can.observe

  def drop_sign(event):
    if event.can[0].address != 0x39B:
      observe(event)

  with patch.object(t.ctrl.can, "observe", side_effect=drop_sign):
    for _ in range(70):
      assert t.tick(110, 90) == (90, [])
    assert t.ctrl.row["state"] == "missing"
  for _ in range(6):
    cap, ticks = t.tick(60, 90)
  assert (cap, ticks) == (70, [63])


def test_cap_reached_without_wheel_sync_is_not_an_inflight_raise():
  cfg = dict(road.DEFAULTS, enabled=True, source=3, sync=False)
  policy = road.SpeedPolicy()
  for i, sign in enumerate([40]*10 + [70]*20 + [None]*15):
    row = policy.step(10**10+i*10**8, cfg, sign, None, (40 if i < 23 else 70)/3.6, 90)
    if i >= 23:
      assert row["target"] == 70


@pytest.mark.parametrize("source", [0, 1, 2])
def test_disagreement_survives_single_source_loss(source):
  t = control()
  cfg = dict(t.cfg, source=source, offset=0)
  p = t.ctrl.policy
  for i in range(60):
    car = 60 if i < 10 else None if i < 40 else 80
    mapped = 110 if i < 30 else None if i < 40 else 80
    row = p.step(t.now+i*10**8, cfg, car, mapped, 60/3.6, 60)
    assert row["target"] == (60 if i < 50 else 80)


@pytest.mark.parametrize("speed", [0., 30., float("inf"), float("nan"), -1.])
def test_bad_or_lower_plan_never_sends_up(speed):
  t = control()
  t.follow_planner = False
  t.sm["longitudinalPlanSP"].vTarget = speed / 3.6
  for _ in range(20):
    assert not t.tick(80, 50)[1]


@pytest.mark.parametrize("style,interval", [(0, 10), (1, 8), (2, 5)])
def test_style_only_delays_upward_sync(style, interval):
  t = control()
  t.cfg.update(style=style, source=3)
  speed, sent = 60, []
  for i in range(40):
    cap, ticks = t.tick(80, speed)
    if ticks:
      assert ticks == [1]
      sent.append(i)
      speed += 1
  assert sent[:3] == [10, 10 + interval, 10 + 2 * interval]
  for _ in range(6):
    cap, ticks = t.tick(40, speed)
  assert cap == 50 and ticks == [63]


def test_held_preview_cannot_mask_a_lower_car_sign():
  t = control()
  cfg = dict(t.cfg, source=3)
  for i in range(30):
    row = t.ctrl.policy.step(t.now+i*10**8, cfg, 120 if i < 20 else 40, 120, 30., 120,
                             60 if i < 10 else None, 300-i*3 if i < 10 else None)
    if i >= 6:
      assert row["target"] <= 70
  assert row["target"] == 50


def test_matching_map_cannot_continue_wheel_raise_when_vehicle_sign_drops():
  t = control()
  gps, mapped = t.sm["gpsLocation"], t.sm["liveMapDataSP"]
  gps.hasFix, gps.horizontalAccuracy, gps.unixTimestampMillis = True, 4., 100000
  mapped.speedLimitValid, mapped.speedLimitAheadValid, mapped.speedLimit = True, False, 80/3.6
  with patch("time.time", return_value=100.):
    for _ in range(11):
      cap, ticks = t.tick(80, 60)
    assert ticks == [1]
    t.tick(80, 61)
    for _ in range(30):
      assert t.tick(0, 61) == (61., [])


def test_can_sign_only_releases_tracked_cap_after_confirmation():
  p = road.SpeedPolicy()
  cfg = dict(road.DEFAULTS, enabled=True)
  for i in range(80):
    car = 60 if i == 20 or 45 <= i < 55 else 120
    row = p.step(10**10+i*10**8, cfg, car, None if i >= 12 else 120, 30., 120,
                 60 if i < 12 else None, 70-i*3 if i < 12 else None)
    if 6 <= i < 65:
      assert row["target"] == 60
  assert row["target"] == 120
