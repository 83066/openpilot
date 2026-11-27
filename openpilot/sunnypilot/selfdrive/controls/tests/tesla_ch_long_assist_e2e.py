"""Offline 0x5D9 mux 4 CAN -> TeslaCardAdapter -> carStateSP -> process-replayed plannerd -> longitudinalPlan.aTarget.

Every Tesla longitudinal backend (official, experimental, TN-NoDEC) runs a synthetic 90 km/h drive toward a 0x5D9 lead closing
at 6 m/s, with TeslaChLongAssist on and off. On: aTarget falls below the comfort cap without exceeding 0.5 m/s^3 of extra
jerk and never rises above the off run's target by more than solver noise; once 0x5D9 goes stale it releases smoothly. A
non-Tesla fingerprint is byte-identical with the switch on and off. Needs the built longitudinal MPC solvers (scons).

python -m openpilot.sunnypilot.selfdrive.controls.tests.tesla_ch_long_assist_e2e
"""
import dataclasses

import numpy as np

from openpilot.cereal import messaging
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.process_replay.process_replay import get_process_config, replay_process
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import make_adapter
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_tesla_ch_overtake import mux4_frame

DT = 0.05
STEPS = 240  # 12 s
LAST_FRAME = 140  # 0x5D9 mux 4 every 20 steps (1 Hz) up to here; fresh for 2.5 s (50 steps) more
BASE_NS = 100_000_000_000
V_EGO = 25.0
CAP = -36.0 / (2 * (40.0 - 20.0))  # lead 40 m, closing 6 m/s, margin max(8, 0.8 * 25) = 20 m -> -0.9 m/s^2


def drive(ch_enabled: bool = True) -> list:
  adapter = make_adapter(ch=ch_enabled)
  msgs = []
  for i in range(STEPS):
    t = BASE_NS + int(i * DT * 1e9)
    if i <= LAST_FRAME and i % 20 == 0:  # 0x5D9 mux 4 repeats at ~1 Hz
      adapter.observe_can([(t, [mux4_frame(40.0, vx=-6.0)])])

    def msg(service, t=t):
      m = messaging.new_message(service, valid=True)
      m.logMonoTime = t
      msgs.append(m)
      return getattr(m, service)

    cs = msg('carState')
    cs.vEgo, cs.vEgoCluster, cs.vCruise, cs.vCruiseCluster = V_EGO, V_EGO, 110.0, 110.0
    cs.cruiseState.enabled = cs.cruiseState.available = True
    cs.cruiseState.speed = 110.0 / 3.6
    msg('controlsState').longControlState = 'pid'
    ss = msg('selfdriveState')
    ss.enabled = ss.active = True
    cc = msg('carControl')
    cc.enabled = cc.longActive = cc.latActive = True
    cc.orientationNED = [0.0, 0.0, 0.0]
    msg('radarState')
    adapter.publish_state(msg('carStateSP'), t)

    model = msg('modelV2')
    n = ModelConstants.IDX_N
    t_idxs = list(ModelConstants.T_IDXS)
    model.position.t = model.velocity.t = model.acceleration.t = t_idxs
    model.position.x = [V_EGO * x for x in t_idxs]
    model.velocity.x, model.acceleration.x = [V_EGO] * n, [0.5] * n
    for axis in ('y', 'z'):
      setattr(model.position, axis, [0.0] * n)
      setattr(model.velocity, axis, [0.0] * n)
      setattr(model.acceleration, axis, [0.0] * n)
    model.orientation.x = model.orientation.y = model.orientation.z = [0.0] * n
    model.orientationRate.x = model.orientationRate.y = model.orientationRate.z = [0.0] * n
    model.orientationRate.t = model.orientation.t = t_idxs
    model.laneLineProbs, model.roadEdgeStds = [0.9] * 4, [1.0] * 2
    model.action.desiredAcceleration = 0.5
    meta = model.meta.disengagePredictions
    meta.brakePressProbs, meta.gasPressProbs = [0.0] * 6, [0.0] * 6
    meta.t = [2.0, 4.0, 6.0, 8.0, 10.0, 12.0]
  return [m.as_reader() for m in msgs]


def plans(msgs, fingerprint: str, backend: int, assist: bool) -> np.ndarray:
  cfg = dataclasses.replace(get_process_config("plannerd"), pubs=get_process_config("plannerd").pubs + ["carStateSP"])
  out = replay_process(cfg, msgs, fingerprint=fingerprint, disable_progress=True, custom_params={
    "LongitudinalPlannerMode": backend, "TeslaChLongAssist": assist, "TeslaChCan": True, "DynamicExperimentalControl": False,
    "SmartCruiseControlVision": False, "SmartCruiseControlMap": False, "SpeedLimitMode": 0, "MpcTuningProfile": 0})
  return np.array([m.longitudinalPlan.aTarget for m in out if m.which() == "longitudinalPlan"])


def main() -> None:
  msgs = drive()
  for backend, name in ((0, "official"), (1, "experimental"), (2, "tn_no_dec")):
    on, off = plans(msgs, "TESLA_MODEL_Y", backend, True), plans(msgs, "TESLA_MODEL_Y", backend, False)
    assert len(on) == len(off) == STEPS, (name, len(on), len(off))
    stale = LAST_FRAME + 50  # 0x5D9 mux 4 is fresh for 2.5 s after its last frame
    # Params are read once per second, so the cap starts within the first second.
    assert off[20:stale].min() > CAP + 0.3, (name, off[20:stale].min())
    assert np.isclose(on[100:stale], CAP, atol=0.05).all(), (name, on[100:stale])
    assert (on[:stale] <= off[:stale] + 1e-3).all(), name
    extra = np.diff(on[:stale]) - np.minimum(np.diff(off[:stale]), 0)
    assert (extra >= -0.5 * DT - 0.02).all(), (name, extra.min())  # the cap adds at most 0.5 m/s^3 of decel jerk
    release = np.diff(on[stale:])
    assert (release <= 0.5 * DT + 0.02).all() and on[-1] > CAP + 0.5, (name, release.max(), on[-1])
    print(f"{name}: off min {off[20:stale].min():+.2f}, on hold {on[100:stale].mean():+.2f}, release to {on[-1]:+.2f}")

  toyota_on, toyota_off = plans(msgs, "TOYOTA_RAV4", 0, True), plans(msgs, "TOYOTA_RAV4", 0, False)
  assert np.array_equal(toyota_on, toyota_off), "non-Tesla planners must not change"
  print("TESLA_CH_LONG_ASSIST_PLANNERD_E2E_OK")


if __name__ == "__main__":
  main()
