"""The whole planner at a queue start (what the lead launch may and may not do) at a gas pedal lift and at a green light (needs the compiled MPC)."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from openpilot.cereal import custom, messaging
from opendbc.car import structs
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib import tesla_drive_assist as da
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState

try:
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
except ImportError as e:
  raise unittest.SkipTest(f"no compiled MPC here: {e}") from e

SERVICES = ("radarState", "carStateSP", "liveMapDataSP", "gpsLocationExternal", "gpsLocation", "vehicleParameters", "controlsState", "carState",
            "selfdriveState", "carControl", "modelV2", "selfdriveStateSP")


class Sub(dict):
  def __init__(self):
    super().__init__({s: getattr(messaging.new_message(s), s) for s in SERVICES})
    self.valid = self.updated = self.alive = dict.fromkeys(SERVICES, True)
    self.recv_frame = dict.fromkeys(SERVICES, 1)
    self.logMonoTime = dict.fromkeys(SERVICES, 0)

  def all_checks(self, service_list=None):
    return True


class TestLeadLaunchPlanner(OpenpilotTestCase):
  def start(self, frames=40, *, model_a=0.0, path_v=1.8, second=(0.05, 0.02), lead_v=1.2, red=False, brake=False):
    """Standing 5 m behind a lead that drives off. Returns each frame's (aTarget, shouldStop)."""
    CP = structs.CarParams(brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.2)
    planner = lp.LongitudinalPlanner(CP, custom.CarParamsSP.new_message())
    planner.lead_pullaway.p4_radar._enabled = False
    planner.lead_pullaway._level = 2
    planner.lead_pullaway._profile = da.LEAD_LAUNCH_PROFILES[2]
    planner.lead_pullaway._refresh_config = lambda: None
    tl = planner.tesla_tlssc
    tl.update = lambda *_: (lp.ACCEL_MAX, False)
    tl.tl_red_visible = red
    sm, now, gap, out = Sub(), [10**10], 5.0, []
    clock = SimpleNamespace(monotonic=lambda: now[0] * 1e-9, monotonic_ns=lambda: now[0])
    for name, value in (("time", clock), ("launch_trace", lambda *_, **__: None)):
      p = patch.object(lp, name, value)
      p.start()
      self.addCleanup(p.stop)
    sm["controlsState"].longControlState = LongCtrlState.pid
    sm["selfdriveState"].enabled = sm["selfdriveState"].active = sm["carControl"].longActive = sm["carControl"].enabled = True
    cs, md, radar = sm["carState"], sm["modelV2"], sm["radarState"]
    cs.vCruise = cs.vCruiseCluster = 50.0
    cs.canValid = cs.standstill = True
    cs.brakePressed = brake
    md.orientationRate.z = [0.01] * 33
    md.velocity.x = [0.05] * 16 + [path_v] * 17
    md.position.x = [path_v * i * 0.1 for i in range(33)]
    md.action.desiredAcceleration, md.action.shouldStop = model_a, model_a < 0.1
    for _ in range(frames):
      now[0] += 50_000_000
      sm.logMonoTime = dict.fromkeys(SERVICES, now[0])
      gap += lead_v * 0.05
      for lead, present, dd, dv in ((radar.leadOne, True, 0., 0.), (radar.leadTwo, second is not None, *(second or (0., 0.)))):
        lead.present = present
        lead.dRel, lead.vLead, lead.vLeadK, lead.vRel, lead.modelProb, lead.aLeadTau = gap + dd, lead_v + dv, lead_v + dv, lead_v + dv, 1.0, 1.5
      planner.update(sm)
      # Compare the actual command: rounding 0.100016 to 0.100 hides the first MPC release.
      out.append((float(planner.output_a_target), planner.output_should_stop))
    return out

  def test_follows_the_lead_although_the_model_hesitates(self):
    out = self.start()
    go = next(i for i, (a, stop) in enumerate(out) if a > 0.1 and not stop)
    assert 5 <= go <= 12
    assert all(0.1 < a <= 0.5 and not stop for a, stop in out[go:]), "gentle and without a break"

  def test_the_lead_in_both_slots_does_not_hold_the_launch(self):
    # the MPC's own limit behind this lead is ~0.37 m/s^2; the model alone asks 0.12
    both, one = (max(a for a, _ in self.start(model_a=0.12, second=second)) for second in ((0.05, 0.02), None))
    assert both > 0.3 and one > 0.3
    self.assertAlmostEqual(both, one, delta=0.05)

  def test_stays_when_anything_else_says_stay(self):
    for case in (dict(model_a=-0.08), dict(model_a=-0.7), dict(path_v=0.1), dict(second=(-1.5, 0.)), dict(second=(3.0, -1.0)), dict(lead_v=0.0),
                 dict(red=True), dict(brake=True)):
      assert all(stop or a <= 0.0 for a, stop in self.start(**case)), case


class TestGasLift(OpenpilotTestCase):
  """The pedal lift slowed the car at -1.8 (drive 113, 38 km/h, set 25), the driver touched the gas again, and the
  second lift took that over as our own request."""
  def lift(self, *, a_ego=-1.8, model_a=0.5, lead=None, v=10.2, set_kph=25.0, gas=True):
    """Six frames on the gas, then 20 off it. Returns aTarget from the last gas frame on."""
    CP = structs.CarParams(brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.2)
    planner = lp.LongitudinalPlanner(CP, custom.CarParamsSP.new_message(), init_v=v)
    planner.lead_pullaway.p4_radar._enabled = False
    planner.tesla_tlssc.update = lambda *_: (lp.ACCEL_MAX, False)
    planner.tesla_cem.should_use_e2e = lambda **_: True
    sm, now, out = Sub(), [10**10], []
    clock = SimpleNamespace(monotonic=lambda: now[0] * 1e-9, monotonic_ns=lambda: now[0])
    for name, value in (("time", clock), ("load_custom_config", lambda: {"coast_level": 2})):
      p = patch.object(lp, name, value)
      p.start()
      self.addCleanup(p.stop)
    sm["selfdriveState"].enabled = sm["selfdriveState"].active = sm["carControl"].enabled = True
    cs, md, radar = sm["carState"], sm["modelV2"], sm["radarState"]
    cs.vEgo, cs.aEgo, cs.vCruise, cs.vCruiseCluster, cs.canValid = v, a_ego, set_kph, set_kph, True
    md.orientationRate.z = [0.0] * 33
    md.velocity.x = [v] * 33
    md.position.x = [v * i * 0.1 for i in range(33)]
    md.action.desiredAcceleration = model_a
    if lead is not None:
      one = radar.leadOne
      one.present, one.dRel, one.vLead, one.modelProb, one.aLeadTau = True, lead[0], lead[1], 1.0, 1.5
      one.vLeadK, one.vRel = lead[1], lead[1] - v
    for i in range(26):
      now[0] += 50_000_000
      sm.logMonoTime = dict.fromkeys(SERVICES, now[0])
      on = i < 6
      cs.gasPressed = on and gas
      # the controls report the lift one plan later
      sm["controlsState"].longControlState = LongCtrlState.off if i < 7 else LongCtrlState.pid
      sm["carControl"].longActive = not on
      planner.update(sm)
      if i >= 5:
        out.append(float(planner.output_a_target))
    return out

  def test_the_lift_does_not_turn_into_our_brake_request(self):
    floor = lp.GAS_COAST_PROFILES[2]["a_min"]
    out = self.lift()
    assert min(out) >= floor - 1e-3, out
    assert max(out) <= 0.0, "still slows down to the set speed"

  def test_real_braking_is_not_held_back(self):
    assert max(self.lift(model_a=-1.5)) <= -1.4, "the model"
    assert min(self.lift(lead=(9.0, 3.0))[:4]) < -1.5, "a slow car right ahead"

  def test_other_lifts_are_unchanged(self):
    out = self.lift(a_ego=0.4)
    assert out[0] > 0.3 and min(out) >= lp.GAS_COAST_PROFILES[2]["a_min"] - 1e-3
    assert self.lift(gas=False)[0] < -1.0, "no gas pedal, no coast: engaging while slowing keeps its handover"


class TestGreenStart(OpenpilotTestCase):
  """Drive 114: the green start had just begun when the model's stop flag flipped for a frame, although its path drove
  off throughout. The start was dropped and the car nudged, stopped and went again."""
  FLAGS = (0, 0, 1, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0)

  def go(self, *, model_a=0.08, path_v=2.7, flags=FLAGS):
    CP = structs.CarParams(brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.2)
    planner = lp.LongitudinalPlanner(CP, custom.CarParamsSP.new_message())
    planner.lead_pullaway.p4_radar._enabled = False
    sm, now, out = Sub(), [10**10], []
    clock = SimpleNamespace(monotonic=lambda: now[0] * 1e-9, monotonic_ns=lambda: now[0])
    for name, value in (("time", clock), ("launch_trace", lambda *_, **__: None)):
      p = patch.object(lp, name, value)
      p.start()
      self.addCleanup(p.stop)
    tl = planner.tesla_tlssc
    tl._publish_ui_state = lambda *_: None

    def update(*_):
      tl.now, tl.engaged = now[0] * 1e-9, True
      return lp.ACCEL_MAX, False
    tl.update = update
    sm["controlsState"].longControlState = LongCtrlState.pid
    sm["selfdriveState"].enabled = sm["selfdriveState"].active = sm["carControl"].longActive = sm["carControl"].enabled = True
    cs, md = sm["carState"], sm["modelV2"]
    cs.vCruise = cs.vCruiseCluster = 50.0
    cs.canValid = cs.standstill = True
    md.orientationRate.z = [0.0] * 33
    md.velocity.x = [0.05] * 16 + [path_v] * 17
    md.position.x = [path_v * i * 0.1 for i in range(33)]
    for i, flag in enumerate((1,) * 5 + tuple(flags), -5):  # five frames at the light first
      now[0] += 50_000_000
      if i == 0:
        tl._start_launch(now[0] * 1e-9)
      sm.logMonoTime = dict.fromkeys(SERVICES, now[0])
      md.action.shouldStop = bool(flag)
      md.action.desiredAcceleration = model_a if i > 1 else 0.12
      planner.update(sm)
      if i >= 0:
        out.append((round(float(planner.output_a_target), 3), bool(planner.output_should_stop)))
    return out

  def test_one_start_without_stops_in_between(self):
    out = self.go()
    assert all(a > 0.3 and not stop for a, stop in out), out

  def test_the_stop_flag_counts_when_the_model_means_it(self):
    for case in (dict(path_v=0.1), dict(model_a=-0.3)):
      out = self.go(**case)
      assert out[1][0] > 0.3 and all(stop and a <= 0.0 for (a, stop), flag in zip(out, self.FLAGS, strict=True) if flag), (case, out)
    out = self.go(flags=(0, 0) + (1,) * 14)
    assert out[8][0] > 0.3 and all(stop and a <= 0.0 for a, stop in out[13:]), out


if __name__ == "__main__":
  unittest.main()

class TestWithoutP4(OpenpilotTestCase):
  def test_optional_discovery_does_not_change_plans(self):
    from openpilot.selfdrive.controls.lib import tesla_drive_assist as drive
    from openpilot.selfdrive.controls.tests.test_tesla_road_speed import approach, simulate

    def run(enabled, reply):
      def discover(radar, now):
        if reply and not radar.p4_ip:
          radar.ingest_payload(b'{"ok":true,"p4_ip":"192.168.43.99"}', now, "192.168.43.4")

      with (patch.object(drive, "get_p4_enabled", return_value=enabled),
            patch.object(drive.P4RadarUdpClient, "_ensure_socket", discover),
            patch.object(lp, "launch_trace")):
        # Run each fixture in its own clock scope, without opening a real UDP port.
        follow, green = TestLeadLaunchPlanner(), TestGreenStart()
        try:
          queue = follow.start()
        finally:
          follow.doCleanups()
        try:
          light = green.go()
        finally:
          green.doCleanups()
        return queue, light, simulate(2), approach()

    disabled = run(False, False)
    self.assertEqual(run(True, False), disabled)
    self.assertEqual(run(True, True), disabled)
