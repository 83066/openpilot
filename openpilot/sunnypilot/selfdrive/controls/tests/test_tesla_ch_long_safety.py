"""TeslaChLongSafety full-stop hold: 0x5D9 loss and carState/carStateSP clock skew must not release it."""
from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_long_safety import TeslaChLongSafety

V_CRUISE = 25.0
T0 = 10**12
MS = 1_000_000


class _Params:
  def get_bool(self, _key):
    return True


class _SM(dict):
  def __init__(self):
    super().__init__()
    self.seen, self.valid, self.logMonoTime = {}, {}, {}


def _sm(now_ns, *, v_ego, standstill=False, dx=6.0, vx_rel=0.0, frame_ns=None, fresh=True, gas=False, sp_ns=None,
        blinker=False, curvature=0.0, lane_change=0, overtake=0):
  sm = _SM()
  sm['carState'] = SimpleNamespace(vEgo=v_ego, gasPressed=gas, leftBlinker=blinker, rightBlinker=False, standstill=standstill)
  sm['carStateSP'] = SimpleNamespace(teslaLaneGate=SimpleNamespace(
    chEnabled=True, carLogMux4Fresh=fresh, carLogMux4MonoTime=now_ns if frame_ns is None else frame_ns,
    autoOvertakeState=overtake, leadTargetDx=dx, leadTargetVxRel=vx_rel, leadTargetVxRelValid=True))
  sm['modelV2'] = SimpleNamespace(action=SimpleNamespace(desiredCurvature=curvature), meta=SimpleNamespace(laneChangeState=lane_change))
  sm['radarState'] = SimpleNamespace(leadOne=SimpleNamespace(present=False, dRel=0.0))
  for name in sm:
    sm.seen[name] = sm.valid[name] = True
  sm.logMonoTime = {'carState': now_ns, 'carStateSP': now_ns if sp_ns is None else sp_ns}
  return sm


def _stopped_behind_target():
  safety = TeslaChLongSafety(params=_Params(), now_ns=lambda: 0)
  safety.refresh_params(force=True)
  # Urgent single frame: vision misses a stopped car 25 m ahead at 10 m/s.
  assert safety.update(_sm(T0, v_ego=10.0, dx=25.0, vx_rel=-10.0), True, False, V_CRUISE) < V_CRUISE
  assert safety.active
  # Braked to a stop 6 m behind it: the envelope holds a full stop.
  now = T0 + 4000 * MS
  assert safety.update(_sm(now, v_ego=0.0, standstill=True), True, False, V_CRUISE) == 0.0
  assert safety.active
  return safety, now


def test_stopped_hold_survives_stale_0x5d9():
  safety, now = _stopped_behind_target()
  # BLE gap: carLogMux4Fresh drops. Releasing here would launch toward the car vision never saw.
  assert safety.update(_sm(now + 3000 * MS, v_ego=0.0, standstill=True, frame_ns=now, fresh=False), True, False, V_CRUISE) == 0.0
  assert safety.active
  # Still fresh by the 2.5 s gate but older than the hold window.
  assert safety.update(_sm(now + 2400 * MS, v_ego=0.0, standstill=True, frame_ns=now), True, False, V_CRUISE) == 0.0
  assert safety.active


def test_stopped_hold_survives_missing_gate():
  safety, now = _stopped_behind_target()
  sm = _sm(now + 100 * MS, v_ego=0.0, standstill=True)
  sm.valid['carStateSP'] = False
  assert safety.update(sm, True, False, V_CRUISE) == 0.0
  assert safety.active


def test_driver_gas_still_releases_stopped_hold_without_frames():
  safety, now = _stopped_behind_target()
  out = safety.update(_sm(now + 3000 * MS, v_ego=0.0, standstill=True, frame_ns=now, fresh=False, gas=True), True, False, V_CRUISE)
  assert out == V_CRUISE
  assert not safety.active


def test_moving_hold_still_releases_on_stale():
  safety = TeslaChLongSafety(params=_Params(), now_ns=lambda: 0)
  safety.refresh_params(force=True)
  assert safety.update(_sm(T0, v_ego=10.0, dx=25.0, vx_rel=-10.0), True, False, V_CRUISE) < V_CRUISE
  assert safety.update(_sm(T0 + 3000 * MS, v_ego=8.0, dx=25.0, vx_rel=-8.0, frame_ns=T0, fresh=False), True, False, V_CRUISE) == V_CRUISE
  assert safety.reason == "stale"


def test_carstate_one_cycle_older_than_the_gate_is_not_a_negative_age():
  safety, now = _stopped_behind_target()
  # card sends carStateSP before carState: SubMaster can hold this cycle's gate with the previous carState.
  frame = now + 1000 * MS
  sm = _sm(frame - 5 * MS, v_ego=0.0, standstill=True, frame_ns=frame, sp_ns=frame - 300 * MS)
  assert safety.update(sm, True, False, V_CRUISE) == 0.0
  assert safety.active and safety.reason == "active"


def test_negative_age_while_moving_keeps_the_cap():
  safety = TeslaChLongSafety(params=_Params(), now_ns=lambda: 0)
  safety.refresh_params(force=True)
  cap = safety.update(_sm(T0, v_ego=10.0, dx=25.0, vx_rel=-10.0), True, False, V_CRUISE)
  frame = T0 + 1000 * MS
  sm = _sm(frame - 5 * MS, v_ego=9.0, dx=16.0, vx_rel=-9.0, frame_ns=frame, sp_ns=frame + 1 * MS)
  assert safety.update(sm, True, False, V_CRUISE) <= cap
  assert safety.active


def test_only_the_driver_ends_a_full_stop():
  # A blinker, a model curve (wheel turned while stopped), a lane-change state or an overtake state would launch the car at the
  # target vision never saw, with fresh frames or with a frame older than the hold window but still inside the 2.5 s gate.
  for kw in ({"blinker": True}, {"curvature": 0.006}, {"lane_change": 1}, {"overtake": 2}):
    for age_ms in (100, 2400):
      safety, now = _stopped_behind_target()
      sm = _sm(now + age_ms * MS, v_ego=0.0, standstill=True, frame_ns=now, **kw)
      assert safety.update(sm, True, False, V_CRUISE) == 0.0, (kw, age_ms)
      assert safety.active and safety.stop_held()
  safety, now = _stopped_behind_target()
  assert safety.update(_sm(now + 100 * MS, v_ego=0.0, standstill=True, frame_ns=now), False, False, V_CRUISE) == V_CRUISE
  assert not safety.stop_held()


def test_moving_hold_still_yields_to_blinker_and_curve():
  for kw in ({"blinker": True}, {"curvature": 0.006}):
    safety = TeslaChLongSafety(params=_Params(), now_ns=lambda: 0)
    safety.refresh_params(force=True)
    safety.update(_sm(T0, v_ego=10.0, dx=25.0, vx_rel=-10.0), True, False, V_CRUISE)
    assert safety.update(_sm(T0 + 100 * MS, v_ego=9.0, dx=25.0, vx_rel=-9.0, frame_ns=T0, **kw), True, False, V_CRUISE) == V_CRUISE


def test_first_standstill_cycle_keeps_a_zero_cap():
  # Cap 0 while still rolling at 0.2 m/s (not yet standstill); the first standstill cycle then brings a frame just past the
  # hold window or a model curve. Re-entry is impossible below 3 m/s, so releasing there would launch the car at the target.
  for kw, age_ms in (({}, 2201), ({"curvature": 0.006}, 100), ({"blinker": True}, 100)):
    safety = TeslaChLongSafety(params=_Params(), now_ns=lambda: 0)
    safety.refresh_params(force=True)
    safety.update(_sm(T0, v_ego=10.0, dx=25.0, vx_rel=-10.0), True, False, V_CRUISE)
    now = T0 + 3000 * MS
    assert safety.update(_sm(now, v_ego=0.2), True, False, V_CRUISE) == 0.0
    assert safety.update(_sm(now + age_ms * MS, v_ego=0.0, standstill=True, frame_ns=now, **kw), True, False, V_CRUISE) == 0.0, kw
    assert safety.stop_held()


def test_rolling_below_reentry_speed_keeps_a_zero_cap_through_frame_loss():
  safety = TeslaChLongSafety(params=_Params(), now_ns=lambda: 0)
  safety.refresh_params(force=True)
  safety.update(_sm(T0, v_ego=10.0, dx=25.0, vx_rel=-10.0), True, False, V_CRUISE)
  now = T0 + 3000 * MS
  assert safety.update(_sm(now, v_ego=1.0, vx_rel=-1.0), True, False, V_CRUISE) == 0.0  # stopped target, 6 m
  assert safety.update(_sm(now + 3000 * MS, v_ego=0.8, frame_ns=now, fresh=False), True, False, V_CRUISE) == 0.0
