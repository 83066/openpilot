"""Feed CAN-derived caps through the actual longitudinal planner and compiled MPC."""
from unittest.mock import patch

from openpilot.selfdrive.controls.tests.test_tesla_lead_launch_planner import Sub, SERVICES, lp, LongCtrlState, custom, structs
from openpilot.system.hardware.tests import test_road_speed_control as inputs


def simulate(mode, model_a=1.5, driver=80, legacy=False, veto=None, manual_test=False):
  source = inputs.TestRoadControl()
  source.setUp()
  source.cfg.update(sync=False, mode=mode)
  if manual_test:
    source.cfg.update(source=3, offset=10, maximum=130)
    planner_caps = []
    for _ in range(20):
      source.tick(40, 50)
  cp = structs.CarParams(brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=.2)
  planner = lp.LongitudinalPlanner(cp, custom.CarParamsSP.new_message(), init_v=15.)
  sm = Sub()
  if legacy:
    planner.tesla_sla._mode = 1
    planner.tesla_sla._refresh_config = lambda: None
    sm["carStateSP"].speedLimit = 40 / 3.6
  sm["controlsState"].longControlState = LongCtrlState.pid
  sm["selfdriveState"].enabled = sm["selfdriveState"].active = True
  sm["carControl"].enabled = sm["carControl"].longActive = True
  cs, md = sm["carState"], sm["modelV2"]
  cs.canValid, cs.vCruise, cs.vCruiseCluster = True, driver, driver
  md.orientationRate.z = [0.] * 33
  md.action.desiredAcceleration = model_a
  if veto == "model":
    md.action.shouldStop = True
  elif veto == "collision":
    cs.stockFcw = True
  elif veto == "lead":
    lead = sm["radarState"].leadOne
    lead.present, lead.dRel, lead.vRel, lead.vLead = True, 80., -2., 13.
  elif veto == "second":
    lead = sm["radarState"].leadTwo
    lead.present, lead.dRel, lead.vLead = True, 12., 12.
  elif veto == "red":
    planner.tesla_tlssc.update = lambda *_: (lp.ACCEL_MAX, False)
    planner.tesla_tlssc.tl_red_visible = True
  v, a, trace = 15., 0., []
  for i in range(180):
    if i % 2 == 0:
      source.cs.vEgo = v
      if manual_test:
        setting = min(driver, 55 + i // 2 * 5)
        cs.vCruise = cs.vCruiseCluster = setting
        cap, ticks = source.tick(40, setting, int(i < 16))
        assert cap == 50
      else:
        cap, ticks = source.tick(40 if i < 80 else 80, speed=driver)
      assert not ticks
      sm["carStateSP"].roadSpeedCapKph = cap
    now = source.now + i % 2 * 50_000_000
    sm.logMonoTime = dict.fromkeys(SERVICES, now)
    cs.vEgo, cs.aEgo = v, a
    md.velocity.x = [v] * 33
    md.position.x = [v * j * .1 for j in range(33)]
    with patch.object(lp.time, "monotonic_ns", return_value=now), patch.object(lp, "launch_trace"):
      planner.update(sm)
    if manual_test:
      planner_caps.append(planner.road_effective_target * 3.6)
    if veto:
      assert planner.road_speed_ceiling_kph == 0.
    if legacy and i > 110:
      if planner.output_a_target < 0:
        assert planner.road_speed_ceiling_kph == 0.
      else:
        assert abs(planner.road_speed_ceiling_kph - 40.) < .01
      assert planner.road_effective_target * 3.6 < 40.01
    trace.append(float(planner.output_a_target))
    a = .8 * a + .2 * trace[-1]
    v = max(0., v + a * .05)
  if manual_test:
    assert max(planner_caps) <= 50.0001
    assert abs(max(planner_caps) - 50.) < .01
  return trace


def test_manual_40_plus_10_without_p4():
  simulate(2, driver=90, manual_test=True)


def test_down_and_up():
  trace = simulate(2)
  assert min(trace[:80]) < -.3
  assert max(trace[110:]) > .3


def test_lower_constraints():
  assert max(simulate(2, legacy=True)[110:]) < .3
  assert max(simulate(2, model_a=-1.)[110:]) <= -.9
  assert max(simulate(2, driver=40)[110:]) < .3
  for mode in (1, 3):
    assert max(simulate(mode)[110:]) < .3


def approach(distance=600., delay=8, phase=0, hi=130, lo=30, baseline=False, late_feedback=False, warnings=None, offset=0, source_mode=0, outage=None, bearing=40., mapped=None, trace=None):
  source = inputs.TestRoadControl()
  source.setUp()
  source.cfg.update(sync=late_feedback, mode=2, offset=offset, source=source_mode, maximum=120)
  sent = []
  v, a = hi / 3.6, 0.
  cp = structs.CarParams(brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=delay*.05)
  planner = lp.LongitudinalPlanner(cp, custom.CarParamsSP.new_message(), init_v=v)
  sm = Sub()
  sm["controlsState"].longControlState = LongCtrlState.pid
  sm["selfdriveState"].enabled = sm["selfdriveState"].active = True
  sm["carControl"].enabled = sm["carControl"].longActive = True
  cs, md = sm["carState"], sm["modelV2"]
  cs.canValid, cs.vCruise, cs.vCruiseCluster = True, hi, hi
  md.orientationRate.z = [0.] * 33
  md.action.desiredAcceleration = 1.5
  gps, road = source.sm["gpsLocation"], source.sm["liveMapDataSP"]
  gps.hasFix, gps.horizontalAccuracy, gps.unixTimestampMillis = True, 5., 100000
  gps.bearingDeg, gps.bearingAccuracyDeg = 40., 2.
  road.previewBearingValid, road.previewBearingDeg = bearing is not None, bearing
  road.speedLimitValid = road.speedLimitAheadValid = True
  road.speedLimit, road.speedLimitAhead = (mapped or hi) / 3.6, lo / 3.6
  history, pending = [], [0.] * delay
  with (patch.object(lp, "launch_trace"), patch("time.time", return_value=100.),
        patch("openpilot.selfdrive.controls.lib.tesla_drive_assist.get_p4_enabled", return_value=False),
        patch.object(planner.lead_pullaway.p4_radar, "_ensure_socket", side_effect=AssertionError("P4 disabled"))):
    for i in range(3000):
      if i % 2 == 0:
        now = source.now + 100_000_000
        if not i or i % 20 == phase:
          road.speedLimitAheadDistance, stamp = distance, now
        source.cs.vEgo = v
        road.speedLimitAheadValid = not (outage and outage[0] <= i < outage[1])
        with patch.object(source.sm, "update", side_effect=lambda _, ts=stamp: source.sm.logMonoTime.update(liveMapDataSP=ts)):
          setting = hi - int(bool(sent) and i - sent[0] >= 30)
          cap, ticks = source.tick(hi, speed=setting)
        if warnings is not None and source.ctrl.row["warning"]:
          warnings.append(distance)
        if trace is not None:
          trace.append((cap, source.ctrl.ahead_distance(), source.ctrl.row["state"]))
        cs.vCruise = cs.vCruiseCluster = setting
        if ticks:
          assert late_feedback and not sent and ticks == [63]
          sent.append(i)
        if sent:
          assert cap == lo + offset
        sm["carStateSP"].roadSpeedCapKph = cap
        sm["carStateSP"].roadSpeedAheadDistance = 0. if baseline else source.ctrl.ahead_distance()
      now = source.now + i % 2 * 50_000_000
      sm.logMonoTime = dict.fromkeys(SERVICES, now)
      cs.vEgo, cs.aEgo = v, a
      md.velocity.x = [v] * 33
      md.position.x = [v * j * .1 for j in range(33)]
      with patch.object(lp.time, "monotonic_ns", return_value=now):
        planner.update(sm)
      assert planner.mpc.solution_status == 0
      history.append(float(planner.output_a_target))
      pending.append(history[-1])
      a = pending.pop(0)
      distance -= v * .05 + .5 * a * .05**2
      v = max(0., v + .05 * a)
      if distance <= 0.:
        if late_feedback:
          assert sent and source.ctrl.sync_fault
        return round(v*3.6, 3), round(min(history), 4)
  raise AssertionError("did not reach speed limit")


def test_motorway_preview_closed_loop():
  # 1 Hz map, 20 Hz planner, 0.4 s delayed vehicle. Compare against the unmodified cruise floor.
  assert approach(baseline=True)[0] > 40.
  for phase in (0, 6, 14):
    speed, minimum = approach(phase=phase)
    assert 29. <= speed <= 30.5
    assert -1.6 <= minimum < -1.1
  assert approach(distance=900.)[1] == -1.1
  assert approach(distance=300.)[1] == -1.6


def test_no_extra_braking_without_valid_preview():
  for distance, cap in ((0., 10.), (-1., 10.), (float("nan"), 10.), (200., 0.), (200., 36.)):
    assert lp.get_cruise_accel(10., 34., -1.1, -1.1, .05, ahead_m=distance, road_cap=cap) == -1.1


def test_late_sync_reply_does_not_cancel_preview_braking():
  speed, minimum = approach(late_feedback=True)
  assert 29. <= speed <= 30.5
  assert -1.6 <= minimum < -1.1


def test_confirmation_not_target():
  from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import pcm_confirmation_step
  from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist

  sla = SpeedLimitAssist.__new__(SpeedLimitAssist)
  sla.CP = structs.CarParams(brand="tesla")
  sla.pcm_op_long = sla.is_metric = sla._has_speed_limit = True
  sla.v_ego = sla._speed_limit_final_last = 55 / 3.6
  sla.update_calculations(60 / 3.6)
  assert sla.target_set_speed_conv == 60
  assert sla.speed_limit_final_last_conv == 55
  assert pcm_confirmation_step(False, 61, True, "tesla") == 65
  assert pcm_confirmation_step(True, 55, False, "tesla") == 130
  assert pcm_confirmation_step(True, 55, True, "other") == 120


def test_automatic_feedback_keeps_legacy_limit():
  sla = lp.TeslaSpeedLimitAssist()
  with patch.object(sla, "_refresh_config"):
    sla._mode = 1
    sla.update(10., 15., 10., True, False)
    assert sla.update(10., 16., 10., True, False, automatic_setting=True) == 10.
    assert sla.update(10., 17., 10., True, False) == 17.


def test_distance_warning_in_planner_loop():
  warnings = []
  assert approach(distance=600., warnings=warnings)[0] < 31.
  assert not warnings
  speed, minimum = approach(distance=500., warnings=warnings)
  assert 29. <= speed <= 31.
  assert minimum >= -1.6
  assert warnings and warnings[0] > 490.
  warnings.clear()
  assert approach(distance=450., warnings=warnings)[0] > 31.
  assert warnings and warnings[0] > 440.


def test_city_braking_cannot_start_or_deepen_from_preview_continuation():
  def cruise(previous, continuing, distance=40.):
    return lp.get_cruise_accel(8., 18., previous, -2., .05, ahead_m=distance, road_cap=8., continuing_preview=continuing)

  assert cruise(-1.1, True) == -1.1
  assert cruise(-1.4, True) == -1.4
  assert cruise(-1.4, False) > -1.4
  assert cruise(-1.4, True, 0.) == cruise(-1.4, False)
  assert cruise(-1.4, True, 300.) == cruise(-1.4, False)


def test_offset_preview_closed_loop():
  reference = approach(distance=350., hi=120, lo=70)
  assert reference[0] <= 71.
  for offset in (5, 10):
    assert approach(distance=350., hi=120, lo=70-offset, offset=offset) == reference


def test_late_motorway_limits_without_p4():
  # 1 Hz map with different arrival phases. An impossibly short approach
  # should warn immediately, not skip confirmation or exceed preview authority.
  for distance, low, high in ((200., 94., 98.), (300., 69., 74.)):
    for phase in (0, 6, 14):
      warnings = []
      speed, minimum = approach(distance, phase=phase, hi=120, lo=60, offset=10, warnings=warnings, source_mode=3)
      assert warnings[0] == distance
      assert low <= speed <= high
      assert minimum == -1.6


def test_motorway_continuation_only_preserves_own_braking_when_needed():
  def cruise(previous, continuing, distance):
    return lp.get_cruise_accel(70/3.6, 28., previous, -2., .05,
                               ahead_m=distance, road_cap=70/3.6, continuing_preview=continuing)

  assert cruise(-1.6, True, 100.) == -1.6
  assert cruise(-1.6, False, 100.) > -1.6
  assert cruise(-1.55, True, 100.) == -1.55
  for distance in (0., float("nan"), 400.):
    assert cruise(-1.6, True, distance) == cruise(-1.6, False, distance)


def test_motorway_preview_loss_without_p4():
  for end in (120, 140, 999):
    trace = []
    speed, minimum = approach(300, hi=120, lo=60, offset=10, source_mode=3, outage=(100, end), trace=trace)
    assert all(cap == 70 for cap, _, _ in trace[10:])
    assert trace[50][2] == "tracking"
    if end == 999:
      assert trace[-1][1:] == (0., "preview_hold")
    assert speed < 81 and minimum >= -1.6


def test_ramp_rejection_without_p4():
  for source in (0, 1, 2, 3):
    for heading, mapped in ((None, 120), (45., 120), (50., 120), (75., 120), (40., 80)):
      warnings, trace = [], []
      speed, minimum = approach(300, hi=120, lo=30, source_mode=source, bearing=heading, mapped=mapped, warnings=warnings, trace=trace)
      assert all(cap == 120 and distance == 0. for cap, distance, _ in trace)
      assert not warnings and speed > 119 and minimum >= -.1


def test_planner_wheel_vetoes():
  for veto in ("model", "red", "collision", "lead", "second"):
    simulate(2, veto=veto)
