"""The whole planner at a queue start: what the lead launch may and may not do (needs the compiled MPC)."""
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
      out.append((round(float(planner.output_a_target), 3), planner.output_should_stop))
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


if __name__ == "__main__":
  unittest.main()
