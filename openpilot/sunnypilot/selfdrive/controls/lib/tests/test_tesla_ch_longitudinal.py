"""TeslaChLongitudinalAssist: 0x5D9 mux 4 comfort cap.

Failure modes covered: the output exceeds the planner target or weakens stronger braking; a 1 Hz 0x5D9 update steps the
output (jerk); a stale 0x5D9 or a dead card (carStateSP not alive) keeps the cap; non-Tesla cars, TeslaChLongAssist off or
TeslaChCan off are affected; reset leaves a cap behind; the cap starts at ACCEL_MAX and bites seconds late; a stale 0x24A
offsetSide still caps; a NaN / inf input poisons the cap.
"""
import math
from types import SimpleNamespace

import numpy as np
from opendbc.car.interfaces import ACCEL_MAX

from openpilot.cereal import messaging
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_longitudinal import TeslaChLongitudinalAssist, comfort_cap

JERK_STEP = 0.5 * DT_MDL + 1e-9


class SM(dict):
  def __init__(self, **gate):
    state = messaging.new_message('carStateSP').carStateSP
    super().__init__(carStateSP=state)
    self.seen = {'carStateSP': True}
    self.valid = {'carStateSP': True}
    self.alive = {'carStateSP': True}
    self.set(**{"chEnabled": True, "carLogMux4Fresh": True, "visualDebugFresh": True, **gate})

  def set(self, **gate):
    for key, value in gate.items():
      setattr(self['carStateSP'].teslaLaneGate, key, value)


def assist(enabled=True, brand="tesla"):
  a = TeslaChLongitudinalAssist(brand, params=SimpleNamespace(get_bool=lambda key: enabled and key == "TeslaChLongAssist"))
  a.update_params()
  return a


CLOSING = {'leadTargetDx': 40.0, 'leadTargetVxRel': -6.0, 'leadTargetVxRelValid': True}


def gate(**kw):
  return SimpleNamespace(**{'leadTargetDx': 0.0, 'leadTargetVxRel': 0.0, 'leadTargetVxRelValid': False, 'secondLeadTargetDx': 0.0,
                            'leftLaneTargetDx': 0.0, 'rightLaneTargetDx': 0.0, 'offsetSide': 0, 'visualDebugFresh': True,
                            'status2Fresh': False, 'ppOffsetDesiredM': 0.0, **kw})


def test_comfort_cap_rules():
  assert comfort_cap(gate(), 25.0) == ACCEL_MAX
  # 40 m, closing 6 m/s at 25 m/s: margin 20 m, a = -36 / 40 = -0.9
  assert np.isclose(comfort_cap(gate(**CLOSING), 25.0), -0.9)
  assert comfort_cap(gate(leadTargetDx=12.0, leadTargetVxRel=-10.0, leadTargetVxRelValid=True), 25.0) == -1.0  # floor
  assert comfort_cap(gate(leadTargetDx=80.0, leadTargetVxRel=-2.0, leadTargetVxRelValid=True), 25.0) == ACCEL_MAX  # < 0.15
  assert comfort_cap(gate(leadTargetDx=40.0, leadTargetVxRel=-6.0, leadTargetVxRelValid=False), 25.0) == ACCEL_MAX
  assert comfort_cap(gate(leadTargetDx=40.0, leadTargetVxRel=-0.8, leadTargetVxRelValid=True, secondLeadTargetDx=50.0), 25.0) == 0.0
  assert comfort_cap(gate(leadTargetDx=40.0, leadTargetVxRel=-0.8, leadTargetVxRelValid=True, secondLeadTargetDx=55.0), 25.0) == ACCEL_MAX
  assert comfort_cap(gate(leftLaneTargetDx=6.0, offsetSide=2), 25.0) == 0.3
  assert comfort_cap(gate(leftLaneTargetDx=6.0, offsetSide=1), 25.0) == ACCEL_MAX  # offset away from the target side
  assert comfort_cap(gate(rightLaneTargetDx=6.0, offsetSide=3), 25.0) == 0.3
  assert comfort_cap(gate(status2Fresh=True, ppOffsetDesiredM=-0.2), 25.0) == 0.3
  assert comfort_cap(gate(status2Fresh=False, ppOffsetDesiredM=-0.2), 25.0) == ACCEL_MAX


def test_closing_decel_is_smooth_and_bites_immediately():
  a, sm = assist(), SM(**CLOSING)
  outputs = [a.limit_accel(sm, 25.0, 0.8) for _ in range(200)]
  assert outputs[0] < 0.8 and np.isclose(outputs[0], 0.8 - 0.5 * DT_MDL)  # starts from the live target, no 6 s descent
  assert all(abs(b - c) <= JERK_STEP for b, c in zip([0.8] + outputs, outputs, strict=False))
  assert np.isclose(outputs[-1], -0.9)


def test_one_hz_steps_never_jerk_and_output_never_exceeds_base():
  a, sm = assist(), SM()
  rng = np.random.default_rng(0)
  prev_out, prev_base = None, None
  for frame in range(1200):  # 60 s; 0x5D9 mux 4 changes once per second
    if frame % 20 == 0:
      dx, vx = rng.uniform(5, 90), rng.uniform(-12, 3)
      sm.set(leadTargetDx=dx, leadTargetVxRel=vx, leadTargetVxRelValid=bool(rng.random() > 0.2),
             secondLeadTargetDx=dx + rng.uniform(0, 20), leftLaneTargetDx=rng.uniform(0, 15), offsetSide=int(rng.integers(0, 4)),
             carLogMux4Fresh=bool(rng.random() > 0.1))
    base = float(np.clip(0.6 * np.sin(frame / 37) + rng.normal(0, 0.02), -3.5, 2.0))
    out = a.limit_accel(sm, 25.0, base)
    assert out <= base  # never more acceleration, never less braking
    if prev_out is not None:
      # Output jerk is the planner's own jerk or at most 0.5 m/s^3 from the cap.
      assert out - prev_out >= min(base - prev_base, 0) - JERK_STEP - 1e-6
    prev_out, prev_base = out, base
  # Stronger braking always passes through untouched.
  assert a.limit_accel(sm, 25.0, -3.0) == -3.0


def test_compression_and_side_caps():
  a, sm = assist(), SM(leadTargetDx=30.0, leadTargetVxRel=-0.8, leadTargetVxRelValid=True, secondLeadTargetDx=38.0)
  for _ in range(100):
    out = a.limit_accel(sm, 20.0, 1.0)
  assert np.isclose(out, 0.0)
  a, sm = assist(), SM(rightLaneTargetDx=4.0, offsetSide=1)
  for _ in range(100):
    out = a.limit_accel(sm, 20.0, 1.0)
  assert np.isclose(out, 0.3)
  assert a.limit_accel(sm, 20.0, 0.1) == 0.1


def test_stale_dead_or_disabled_releases_smoothly():
  for name, change in (("mux4 stale", lambda a, sm: sm.set(carLogMux4Fresh=False)),
                       ("CH off", lambda a, sm: sm.set(chEnabled=False)),
                       ("card dead", lambda a, sm: sm.alive.update(carStateSP=False)),
                       ("invalid", lambda a, sm: sm.valid.update(carStateSP=False)),
                       ("param off", lambda a, sm: setattr(a, 'enabled', False))):
    a, sm = assist(), SM(**CLOSING)
    for _ in range(100):
      a.limit_accel(sm, 25.0, 0.5)
    change(a, sm)
    outputs = [a.limit_accel(sm, 25.0, 0.5) for _ in range(200)]
    assert all(c - b <= JERK_STEP for b, c in zip(outputs, outputs[1:], strict=False)), name
    assert outputs[0] < 0.5 and outputs[-1] == 0.5 and not a.active, name
  a, sm = assist(), SM(**CLOSING)
  for _ in range(100):
    a.limit_accel(sm, 25.0, 0.5)
  assert a.limit_accel(sm, 25.0, 0.5, reset=True) == 0.5 and a.accel_cap == ACCEL_MAX


def test_non_tesla_and_param_reads():
  a, sm = assist(brand="toyota"), SM(**CLOSING)
  assert all(a.limit_accel(sm, 25.0, 0.7) == 0.7 for _ in range(50)) and not a.enabled
  reads = []
  a = TeslaChLongitudinalAssist("tesla", params=SimpleNamespace(get_bool=lambda key: reads.append(key) or True))
  for _ in range(41):
    a.update_params()
  assert reads == ["TeslaChLongAssist"] * 3 and a.enabled  # frame 0, 1 s, 2 s
  a = assist(enabled=False)
  assert all(a.limit_accel(SM(**CLOSING), 25.0, 0.7) == 0.7 for _ in range(50))


def test_stale_offset_side_never_caps():
  for side in ({'leftLaneTargetDx': 6.0, 'offsetSide': 2}, {'rightLaneTargetDx': 6.0, 'offsetSide': 1},
               {'leftLaneTargetDx': 6.0, 'offsetSide': 3}):
    assert comfort_cap(gate(**side), 25.0) == 0.3
    assert comfort_cap(gate(visualDebugFresh=False, **side), 25.0) == ACCEL_MAX, side  # cached offsetSide of a stale 0x24A
  a, sm = assist(), SM(rightLaneTargetDx=4.0, offsetSide=1, visualDebugFresh=False)
  assert all(a.limit_accel(sm, 20.0, 1.0) == 1.0 for _ in range(100))


def test_nan_inputs_pass_through_without_poisoning_the_cap():
  a, sm = assist(), SM(**CLOSING)
  for _ in range(50):
    a.limit_accel(sm, 25.0, 0.5)
  cap, raw = a.accel_cap, a.raw_cap
  assert math.isnan(a.limit_accel(sm, 25.0, math.nan))
  assert a.limit_accel(sm, math.nan, 0.5) == 0.5 and a.limit_accel(sm, math.inf, 0.5) == 0.5
  assert a.limit_accel(sm, 25.0, -math.inf) == -math.inf
  assert (a.accel_cap, a.raw_cap) == (cap, raw)
  out = a.limit_accel(sm, 25.0, 0.5)
  assert math.isfinite(out) and abs(out - min(0.5, cap)) <= JERK_STEP
