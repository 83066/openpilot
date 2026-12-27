from unittest.mock import patch

import pytest

from openpilot.selfdrive.controls.lib.latcontrol_angle import TurnExit
from openpilot.selfdrive.controls.lib.tesla_drive_assist import TeslaSpeedLimitAssist, LeadPullawayLaunchController, LEAD_LAUNCH_PROFILES
from openpilot.selfdrive.controls.tests.test_tesla_lead_launch_planner import Sub, SERVICES, lp, LongCtrlState, custom, structs
from openpilot.system.hardware.tests.test_road_speed_control import TestRoadControl as RoadInputs
from openpilot.system.hardware import driving_learning as learning


@pytest.mark.parametrize("reader,state", [(False, "pandad_legacy"), (True, "h7_legacy")])
@pytest.mark.parametrize("sign,stock", [(40, 90), (50, 70)])
def test_verified_ceiling_without_wheel_or_p4(reader, state, sign, stock):
  source = RoadInputs()
  source.setUp()
  source.cfg.update(source=3, offset=10, maximum=130)
  ps = source.sm["pandaStates"][0]
  ps.teslaCapabilitiesKnown = False
  ps.teslaCapabilityReader = reader
  for _ in range(25):
    cap, ticks = source.tick(sign, stock)
    assert not ticks
  assert source.ctrl.row["sync_state"] == state
  assert source.ctrl.verified_sign() == sign
  assert cap == sign + 10
  cp = structs.CarParams(brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=.2)
  plan = lp.LongitudinalPlanner(cp, custom.CarParamsSP.new_message(), init_v=7.)
  plan.lead_pullaway.p4_radar._enabled = False
  plan.tesla_sla._mode = 3
  plan.tesla_sla._refresh_config = lambda: None
  sm = Sub()
  sm["carStateSP"].speedLimit = sign / 3.6
  sm["carStateSP"].roadSpeedCapKph = cap
  sm["carStateSP"].roadSpeedVerifiedSignKph = source.ctrl.verified_sign()
  sm["controlsState"].longControlState = LongCtrlState.pid
  sm["selfdriveState"].enabled = sm["selfdriveState"].active = sm["carControl"].enabled = sm["carControl"].longActive = True
  cs, md = sm["carState"], sm["modelV2"]
  cs.canValid, cs.vEgo, cs.vCruise, cs.vCruiseCluster = True, 7., stock, stock
  md.velocity.x, md.position.x, md.orientationRate.z = [7.]*33, [i*.7 for i in range(33)], [0.]*33
  md.action.desiredAcceleration = 1.
  sm.logMonoTime = dict.fromkeys(SERVICES, source.now)
  with patch.object(lp.time, "monotonic_ns", return_value=source.now):
    plan.update(sm)
    assert plan.road_effective_target * 3.6 == pytest.approx(cap)
    assert 0 < plan.road_speed_ceiling_kph <= cap
    cs.standstill, cs.vEgo = True, -4.51e-24
    with patch.object(plan.tesla_tlssc, "update", return_value=(lp.ACCEL_MAX, False)) as tick:
      plan.update(sm)
      assert tick.call_args.args[1] == 0.
      cs.vEgo = -.01
      plan.update(sm)
      assert tick.call_args.args[1] < 0.


def test_same_sign_only():
  for mode, sign, cap, expected in [(3, 50, 60, 60), (3, 0, 60, 55), (3, 60, 70, 55), (3, 50, 70, 55), (2, 50, 60, 55), (1, 50, 60, 50)]:
    sla = TeslaSpeedLimitAssist()
    sla._mode = mode
    sla._refresh_config = lambda: None
    assert sla.update(0., 70/3.6, 50/3.6, True, False, verified_sign=sign, road_cap=cap)*3.6 == pytest.approx(expected)
    assert sla.sync_ceiling_kph(50/3.6) == pytest.approx(expected)
    assert sla.update(0., 70/3.6, 0., True, False)*3.6 <= expected + .001
    assert sla.sync_ceiling_kph(0.) == 0.


@pytest.mark.parametrize("side", [-1, 1])
def test_turn_exit(side):
  for pressed, speed, torque in [(True, 9., -side), (False, 9., -side), (True, 22., -side), (True, 9., side)]:
    guard = TurnExit()
    for angle in (60., 47., 33., 18., 8., 6.):
      cmd = guard.update(side*angle, side*18., speed, pressed, .1, torque=torque)
    assert 14. <= cmd*side < 18. if pressed and speed == 9. and side * torque < 0 else cmd*side == 18.
    assert guard.update(6.*side, -12.*side, speed, pressed, .1, torque=torque) == -12.*side
    assert guard.update(6.*side, 18.*side, speed, False, .1, torque=0.) == 18.*side


def test_rolling_ramp_only_after_motion():
  c = LeadPullawayLaunchController()
  c._profile, c._level, c._refresh_config = LEAD_LAUNCH_PROFILES[2], 2, lambda: None
  def go(i, v, rolling=True, mpc=1.):
    return c.update(v, True, True, False, True, 6.+i*.08, 1.8, 1.8-v, mpc, False, .15,
                    ego_moving=rolling, radar_ns=10**9 + i*50_000_000, p4_blocked=False)
  assert not go(0, 0.)[0]
  start = go(1, 0.)
  assert go(2, .16, False) == go(3, .17) == start
  assert go(4, .2)[1] > start[1]
  assert go(5, .21, mpc=-.1) == (False, 0.)


def test_learning_manual_only():
  for mode in ("op", "manual"):
    tr = learning.Trip()
    for i in range(22):
      t = (100+i)*100_000_000
      tr.feed(dict(ns=t, mode=mode, lat_active=False, op_enabled=False, leads=[None, None], model_stop=False,
                   kph=max(0, i-10)*.36, accel=1., model_a=.2, road_source="vehicle", road_class=3,
                   access=0, sign=50, read_ns=t, access_ns=t, sign_ns=t, brake=False, blinker=None,
                   pedal_pct=0 if i<10 else 12, pedal_ns=t, stopped=i<10, stamps=dict(carState=t, radarState=t)))
    assert tr.data["cells"] == ({"city/start/clear": [1.]} if mode == "manual" else {})


def test_turn_signal_only_remembers_angle():
  guard = TurnExit()
  for a in (-65., -50., -38., -28., -20.):
    assert guard.update(a, -29., 9., True, .1, True, torque=1.) == -29.
  assert -24. < guard.update(-19., -24., 9., True, .1, torque=1.) < -19.
  for _ in range(15):
    cmd = guard.update(-8., -18., 9., False, .1, torque=0.)
  assert cmd == -18.


def test_wheel_reader_never_confers_tx_permission():
  source = RoadInputs()
  source.setUp()
  ps = source.sm["pandaStates"][0]
  ps.teslaCapabilityReader = True
  ps.teslaWheelConfigured = False
  for _ in range(20):
    _, ticks = source.tick(50, 70)
    assert ticks == []
  assert source.ctrl.row["sync_state"] == "firmware"


@pytest.mark.parametrize("field", ["tracking", "preview_hold", "conflict"])
def test_unconfirmed_offset_is_not_shared(field):
  source = RoadInputs()
  source.setUp()
  source.cfg.update(source=3, offset=10, maximum=130, sync=False)
  for _ in range(25):
    source.tick(50, 70)
  assert source.ctrl.verified_sign() == 50.
  source.ctrl.row[field] = True
  assert source.ctrl.verified_sign() == 0.


def test_build_pair_detects_mixed_generation(tmp_path):
  from tools.c4op.build import check_wheel_pair
  tx = tmp_path / "panda/board/obj/panda_h7.bin.signed"
  rx = tmp_path / "openpilot/selfdrive/pandad/pandad"
  for file in (tx, rx):
    file.parent.mkdir(parents=True)
    file.write_bytes(b"legacy")
  with pytest.raises(RuntimeError):
    check_wheel_pair(tmp_path)
  tx.write_bytes(b"TESLA_CAPS_V1_TX")
  with pytest.raises(RuntimeError):
    check_wheel_pair(tmp_path)
  rx.write_bytes(b"TESLA_CAPS_V1_RX")
  assert len(check_wheel_pair(tmp_path)) == 2
