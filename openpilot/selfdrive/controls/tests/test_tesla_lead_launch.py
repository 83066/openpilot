import os
import sys
import tempfile
from types import SimpleNamespace
import types
import unittest
from unittest.mock import patch

# Allow running locally on Mac without compiled cereal/capnp or numpy bindings
try:
  import openpilot.cereal  # noqa: F401
except Exception:
  cereal_mod = types.ModuleType("openpilot.cereal")
  cereal_mod.log = types.SimpleNamespace(
    LongitudinalPersonality=types.SimpleNamespace(relaxed=0, standard=1, aggressive=2),
    LaneChangeState=types.SimpleNamespace(off=0),
  )
  sys.modules["openpilot.cereal"] = cereal_mod

try:
  import numpy  # noqa: F401
except ImportError:
  const_mod = types.ModuleType("openpilot.common.constants")
  const_mod.CV = types.SimpleNamespace(MS_TO_KPH=3.6, KPH_TO_MS=1.0 / 3.6)
  sys.modules["openpilot.common.constants"] = const_mod
  rt_mod = types.ModuleType("openpilot.common.realtime")
  rt_mod.DT_MDL = 0.05
  sys.modules["openpilot.common.realtime"] = rt_mod

from openpilot.selfdrive.controls.lib import tesla_custom_config as cfg_mod
from openpilot.selfdrive.controls.lib import tesla_drive_assist as da
from openpilot.selfdrive.controls.lib.tesla_drive_assist import LeadPullawayLaunchController, P4RadarUdpClient, launch_inputs_valid


class TestLeadPullawayLaunch(unittest.TestCase):
  def _make_ctrl(self, level: int) -> LeadPullawayLaunchController:
    ctrl = LeadPullawayLaunchController(p4_radar=P4RadarUdpClient(enabled=False))
    ctrl._level = level
    ctrl._profile = cfg_mod.LEAD_LAUNCH_PROFILES[level]
    ctrl._refresh_config = lambda: None
    return ctrl

  def _started(self, level):
    ctrl = self._make_ctrl(level)
    for _ in range(7):
      active, _ = ctrl.update(0, True, True, False, True, 7.9, 1.8, 1.8, .59, False, .96)
    self.assertTrue(active)
    return ctrl

  def _relax(self, ctrl, **kw):
    args = dict(v_ego=4.6, engaged=True, red_light_blocking=False, lead_present=True, d_rel=7.9, v_lead=5.5,
                v_rel=0.9, mpc_a=0.59, mpc_should_stop=False, e2e_a=0.96, dt=0.05, single_lead_valid=True)
    args.update(kw)
    return ctrl.follow_relax(**args)

  def test_follow_relax_lifts_mpc_while_lead_pulls_away(self):
    # Route 000000d2 t=412: 17 km/h, lead 7.9 m ahead pulling away at +0.9 m/s; MPC held 0.59, model asked 0.96
    ctrl = self._started(2)
    out = [self._relax(ctrl) for _ in range(20)]
    self.assertTrue(all(on for on, _ in out))
    accels = [a for _, a in out]
    # Relaxed-gap law: gap gain * (gap - relaxed gap) + speed gain * opening speed -> a modest lift, never a tailgate
    self.assertAlmostEqual(accels[-1], da.LEAD_RELAX_KP_GAP * (7.9 - (3.5 + da.LEAD_RELAX_TGAP[2] * 4.6)) + da.LEAD_RELAX_KP_VREL * 0.9, places=3)
    self.assertGreater(accels[-1], 0.59)
    self.assertLessEqual(accels[-1], 0.96)  # never above the model's own request
    steps = [b - a for a, b in zip([0.59] + accels, accels, strict=False)]
    self.assertLessEqual(max(steps), cfg_mod.LEAD_LAUNCH_PROFILES[2]["jerk"] * 0.05 + 1e-9)  # jerk-limited rise

  def test_follow_relax_never_overrides_mpc_when_unsafe_or_not_pulling_away(self):
    ctrl = self._started(2)
    for kw in (dict(v_rel=0.1),                        # lead not pulling away
               dict(v_rel=-0.5),                       # closing in
               dict(d_rel=3.5),                        # too close
               dict(v_lead=0.5),                       # lead barely moving
               dict(mpc_should_stop=True),
               dict(red_light_blocking=True),
               dict(engaged=False),
               dict(lead_present=False),
               dict(e2e_a=0.4),                        # model wants less than MPC
               dict(v_ego=26 / 3.6),                   # above level-2 v_end
               dict(a_lead=-1.0),                      # lead braking -> stop with it via MPC
               dict(v_ego=6.5, d_rel=5.0, v_lead=7.0)):  # could not stop if the lead emergency-brakes
      self.assertEqual(self._relax(ctrl, **kw), (False, 0.59), kw)
    # Withdrawn immediately (not ramped) when the lead starts closing
    for _ in range(20):
      self._relax(ctrl)
    self.assertEqual(self._relax(ctrl, v_rel=-0.3), (False, 0.59))
    for _ in range(20):
      self._relax(ctrl)
    self.assertEqual(self._relax(ctrl, a_lead=-0.8), (False, 0.59))  # lead starts braking: withdrawn at once

  def test_follow_relax_never_closer_than_relaxed_gap(self):
    ctrl = self._started(2)
    # 17 km/h, 7.5 m behind (inside 3.5 m + 0.9 s = 7.75 m), lead barely opening: no lift beyond MPC
    self.assertEqual(self._relax(ctrl, d_rel=7.0, v_rel=0.45, e2e_a=1.5), (False, 0.59))

  def test_follow_relax_blocked_by_p4_front_obstacle(self):
    ctrl = self._started(2)
    ctrl._p4_blocked = True
    self.assertEqual(self._relax(ctrl), (False, 0.59))

  def test_follow_relax_gap_follows_level(self):
    lifts = []
    for level in (0, 1, 2):
      ctrl = self._started(level)
      for _ in range(40):
        on, a = self._relax(ctrl, v_ego=4.0, d_rel=8.3, e2e_a=1.5)
      lifts.append(a)
    self.assertLess(lifts[0], lifts[1])
    self.assertLess(lifts[1], lifts[2])

  def test_relax_requires_fresh_inputs_and_single_target(self):
    sm = unittest.mock.MagicMock()
    sm.all_checks.return_value = True
    sm.__getitem__.return_value.canValid = True
    errors = types.SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)
    sm.__getitem__.return_value.radarErrors = errors
    sm.__getitem__.return_value.leadTwo.present = False
    sm.logMonoTime = {k: 1_000_000_000 for k in ('carState', 'modelV2', 'radarState', 'carControl', 'controlsState', 'selfdriveState')}
    self.assertTrue(launch_inputs_valid(sm, 1_050_000_000))
    for key in vars(errors):
      setattr(errors, key, True)
      self.assertFalse(launch_inputs_valid(sm, 1_050_000_000))
      setattr(errors, key, False)
    sm.__getitem__.return_value.leadTwo.present = True
    self.assertFalse(launch_inputs_valid(sm, 1_050_000_000))
    self.assertTrue(launch_inputs_valid(sm, 1_050_000_000, require_single_lead=False))
    sm.__getitem__.return_value.leadTwo.present = False
    sm.logMonoTime["radarState"] -= 110_000_000
    self.assertFalse(launch_inputs_valid(sm, 1_050_000_000))
    sm.all_checks.return_value = False
    self.assertFalse(launch_inputs_valid(sm, 1_000_000_000))
    c = self._started(2)
    self.assertEqual(self._relax(c, single_lead_valid=False), (False, .59))
    for a in (-1.2, 0., .09):
      self.assertEqual(self._relax(c, mpc_a=a), (False, a))
    self.assertTrue(self._relax(c)[0])
    self.assertFalse(c.update(4.6, True, False, False, True, 7.9, 5.5, .9, .59, False, .96)[0])
    self.assertIsNone(c._relax_a)
    self.assertEqual(self._relax(c), (False, .59))

  def test_relax_only_during_same_standing_launch(self):
    c = self._make_ctrl(2)
    self.assertFalse(self._relax(c)[0])
    c.update(2, True, True, False, True, 7.9, 3, 1, .59, False, .96)
    self.assertFalse(self._relax(c)[0])
    for gap, track in ((7.9, 42), (4.5, -1)):
      c = self._started(2)
      self.assertFalse(c.update(1, True, True, False, True, gap, 2, 1, .59, False, .96, track_id=track)[0])
      self.assertFalse(self._relax(c)[0])
    c = self._started(2)
    for _ in range(122):
      c.update(4.6, True, True, False, True, 7.9, 5.5, .9, .59, False, .96)
    self.assertFalse(self._relax(c)[0])

  def test_independent_departure_then_ego_motion(self):
    c = self._make_ctrl(2)
    def step(t, v=0., lead=1.8):
      return c.update(v, True, True, False, True, 7.9, lead, lead-v, .59, False, .12,
                      radar_ns=1_000_000_000 + t*50_000_000)
    self.assertFalse(step(0)[0])
    self.assertFalse(step(0)[0])
    first = step(1)
    self.assertEqual(first, (True, c._profile["a_start"]))
    for t in range(2, 7):
      self.assertEqual(step(t), first)
      self.assertFalse(self._relax(c, v_ego=0.)[0])
    moving = step(7, .4)
    self.assertGreater(moving[1], first[1])
    self.assertEqual(step(7, .4), moving)
    self.assertEqual(step(8, .4, .1), (False, 0.))
    self.assertFalse(step(9)[0])
    self.assertFalse(step(14)[0])  # source gap
    self.assertFalse(step(15)[0])
    self.assertFalse(step(13)[0])  # time reversal

  def test_queue_restart_rearms_from_zero(self):
    for level, frames in ((0, 6), (1, 3), (2, 1)):
      c = self._started(level)
      self.assertTrue(self._relax(c, v_ego=0., v_lead=1.8, v_rel=1.8)[0])
      # An MPC stop can arrive later than the observed lead halt.
      def step(speed, blocked=False):
        return c.update(0., True, True, False, True, 7.9, speed, speed, .59, False, .12,
                        p4_blocked=blocked)
      self.assertEqual(step(.02), (False, 0.))
      self.assertIsNone(c._relax_a)
      self.assertEqual(c._a_cmd, 0.)
      for _ in range(8):
        self.assertEqual(step(1.8, True), (False, 0.))
      for _ in range(frames-1):
        self.assertEqual(step(1.8), (False, 0.))
      self.assertEqual(step(1.8), (True, c._profile["a_start"]))

  def test_three_levels_confirm_speed_and_ramp_ordering(self):
    # 迅捷(2): triggers on frame 1 (0.05s) even when lead just started creeping (0.8 m/s, d=3.8m)
    swift = self._make_ctrl(2)
    active, a_swift = swift.update(
      v_ego=0.0, engaged=True, sensors_valid=True, red_light_blocking=False,
      lead_present=True, d_rel=3.8, v_lead=0.8, v_rel=0.3,
      mpc_a=0.8, mpc_should_stop=False, e2e_a=0.05, dt=0.05,
    )
    self.assertTrue(active)
    self.assertAlmostEqual(a_swift, 0.75, places=3)

    # 标准(1): does not trigger at 3.8m/0.8 m/s; needs 4.2m/1.1 m/s for 3 frames (0.15s)
    std = self._make_ctrl(1)
    for tick in range(1, 4):
      active, a_std = std.update(
        v_ego=0.0, engaged=True, sensors_valid=True, red_light_blocking=False,
        lead_present=True, d_rel=4.5, v_lead=1.3, v_rel=0.5,
        mpc_a=0.8, mpc_should_stop=False, e2e_a=0.05, dt=0.05,
      )
      self.assertEqual(active, tick >= 3)
    self.assertAlmostEqual(a_std, 0.55, places=3)

    # 保守(0): needs 5.0m/1.6 m/s for 6 frames (0.30s)
    cons = self._make_ctrl(0)
    for tick in range(1, 7):
      active, a_cons = cons.update(
        v_ego=0.0, engaged=True, sensors_valid=True, red_light_blocking=False,
        lead_present=True, d_rel=5.5, v_lead=1.8, v_rel=0.8,
        mpc_a=0.8, mpc_should_stop=False, e2e_a=0.05, dt=0.05,
      )
      self.assertEqual(active, tick >= 6)
    self.assertAlmostEqual(a_cons, 0.40, places=3)

    self.assertGreater(a_swift, a_std)
    self.assertGreater(a_std, a_cons)

  def test_red_light_hard_blocks_until_cleared_by_gas_override(self):
    ctrl = self._make_ctrl(2)
    # Lead runs red light (moving fast away), but red_light_blocking=True -> MUST stay blocked
    for _ in range(10):
      active, accel = ctrl.update(
        v_ego=0.0, engaged=True, sensors_valid=True, red_light_blocking=True,
        lead_present=True, d_rel=8.0, v_lead=6.0, v_rel=6.0,
        mpc_a=1.5, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
      )
      self.assertFalse(active)
      self.assertEqual(accel, 0.0)

    # Once driver taps gas (clearing TLSSC red_light_blocking), assist can engage normally
    active, accel = ctrl.update(
      v_ego=0.0, engaged=True, sensors_valid=True, red_light_blocking=False,
      lead_present=True, d_rel=8.0, v_lead=6.0, v_rel=6.0,
      mpc_a=1.5, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
    )
    self.assertTrue(active)
    self.assertGreaterEqual(accel, 0.75)

  def test_e2e_emergency_brake_and_mpc_stop_abort_immediately(self):
    ctrl = self._make_ctrl(2)
    active, _ = ctrl.update(
      v_ego=0.5, engaged=True, sensors_valid=True, red_light_blocking=False,
      lead_present=True, d_rel=5.0, v_lead=2.0, v_rel=1.5,
      mpc_a=1.0, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
    )
    self.assertTrue(active)

    # Crossing pedestrian triggers E2E hard brake (-0.65 m/s^2) -> instant abort
    active, accel = ctrl.update(
      v_ego=1.0, engaged=True, sensors_valid=True, red_light_blocking=False,
      lead_present=True, d_rel=5.5, v_lead=2.5, v_rel=1.5,
      mpc_a=1.0, mpc_should_stop=False, e2e_a=-0.65, dt=0.05,
    )
    self.assertFalse(active)
    self.assertEqual(accel, 0.0)

    # Re-engage then MPC asks to stop (lead slams brakes) -> instant abort
    active, _ = ctrl.update(
      v_ego=1.0, engaged=True, sensors_valid=True, red_light_blocking=False,
      lead_present=True, d_rel=5.5, v_lead=2.5, v_rel=1.5,
      mpc_a=1.0, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
    )
    self.assertTrue(active)
    active, accel = ctrl.update(
      v_ego=1.5, engaged=True, sensors_valid=True, red_light_blocking=False,
      lead_present=True, d_rel=5.0, v_lead=1.0, v_rel=-0.5,
      mpc_a=-0.8, mpc_should_stop=True, e2e_a=0.1, dt=0.05,
    )
    self.assertFalse(active)
    self.assertEqual(accel, 0.0)

  def test_invalid_sensors_and_speed_exit_and_presets(self):
    ctrl = self._make_ctrl(2)
    active, _ = ctrl.update(
      v_ego=0.5, engaged=True, sensors_valid=False, red_light_blocking=False,
      lead_present=True, d_rel=6.0, v_lead=3.0, v_rel=2.5,
      mpc_a=1.2, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
    )
    self.assertFalse(active)

    # Above v_end (25 kph for level 2) -> exits cleanly
    active, _ = ctrl.update(
      v_ego=26.0 / 3.6, engaged=True, sensors_valid=True, red_light_blocking=False,
      lead_present=True, d_rel=10.0, v_lead=10.0, v_rel=2.8,
      mpc_a=1.2, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
    )
    self.assertFalse(active)

    # Config persistence & presets
    with tempfile.TemporaryDirectory() as td:
      p = os.path.join(td, "cfg.json")
      with (patch.object(cfg_mod, "set_auto_personality_enabled"),
            patch.object(cfg_mod, "set_cutin_assist_enabled"),
            patch.object(cfg_mod, "set_lc_abort_enabled"),
            patch.object(cfg_mod, "set_auto_lc_smooth_enabled"),
            patch.object(cfg_mod, "set_side_avoid_enabled"),
            patch.object(cfg_mod, "set_blinker_pause_lat_enabled"),
            patch.object(cfg_mod, "set_cem_enabled")):
        self.assertEqual(cfg_mod.apply_preset(0, p)["lead_launch_level"], 2)  # 城区丝滑 -> 迅捷
        self.assertEqual(cfg_mod.apply_preset(1, p)["lead_launch_level"], 0)  # 高速巡航 -> 保守
        self.assertEqual(cfg_mod.apply_preset(2, p)["lead_launch_level"], 2)  # 拥堵防塞 -> 迅捷
        self.assertEqual(cfg_mod.set_level("lead_launch_level", 2, p)["lead_launch_level"], 2)

  def test_red_light_queue_creep_far_vs_head_car_lock(self):
    # Verify far-queue (>14m) releases TLSSC hold so car can creep behind queue,
    # while near-line (<=12m) stays hard-locked against following a red-light runner.
    if "opendbc.car.interfaces" not in sys.modules:
      iface_mod = types.ModuleType("opendbc.car.interfaces")
      iface_mod.ACCEL_MAX = 2.0
      sys.modules["opendbc.car.interfaces"] = iface_mod
    if "numpy" not in sys.modules:
      np_mod = types.ModuleType("numpy")
      np_mod.clip = lambda x, lo, hi: max(lo, min(hi, x))
      sys.modules["numpy"] = np_mod

    from openpilot.selfdrive.controls.lib.tesla_tlssc import ACCEL_MAX, TeslaTlsscController

    tlssc = TeslaTlsscController(dt=0.05)
    tlssc.p4_lead = SimpleNamespace(get=lambda now_ns=None: None)  # never the live /dev/shm 0x5D9 relay
    tlssc._refresh_enabled = lambda: True
    tlssc._publish_ui_state = lambda *_a, **_kw: None
    sm = {
      "carState": types.SimpleNamespace(gasPressed=False, brakePressed=False, aEgo=0.0),
      "selfdriveState": types.SimpleNamespace(enabled=True),
      "controlsState": types.SimpleNamespace(forceDecel=False),
    }

    # 1. Approach red light at 35 m (braking arms), then stopped by queue car at 30 m
    for tick in range(1, 7):
      now = 100.0 + tick * 0.05
      tlssc.update(sm, 12.0, 0.0, False, now=now,
                   tlssc_data={"ts": now, "sm": 4, "ctype": 3, "dist": 35.0, "light": 1, "vL": 1})
    self.assertTrue(tlssc.braking)

    # Stopped at 30 m behind queue -> TLSSC releases braking hold so lead pull-away can creep forward
    accel, stop = tlssc.update(sm, 0.0, -0.5, False, now=100.40,
                               tlssc_data={"ts": 100.40, "sm": 4, "ctype": 3, "dist": 30.0, "light": 1, "vL": 1})
    self.assertEqual((accel, stop), (ACCEL_MAX, False))
    self.assertFalse(tlssc.braking)
    self.assertTrue(tlssc.red_active)

    # 2. Once crept up to 11.5 m (<=12m), TLSSC immediately re-arms and stops car before stop line
    accel2, _ = tlssc.update(sm, 2.0, 0.0, False, now=100.45,
                             tlssc_data={"ts": 100.45, "sm": 4, "ctype": 3, "dist": 11.5, "light": 1, "vL": 1})
    self.assertLess(accel2, 0.0)
    self.assertTrue(tlssc.braking)

  def test_p4_udp_front_radar_blocks_below_100cm_and_fails_open_when_stale(self):
    radar = P4RadarUdpClient(enabled=False)
    ctrl = LeadPullawayLaunchController(p4_radar=radar)
    ctrl._profile = cfg_mod.LEAD_LAUNCH_PROFILES[2]  # 迅捷
    ctrl._refresh_config = lambda: None

    # 1. Fresh P4 UDP packet reporting 45 cm extreme-close front obstacle -> MUST block launch
    self.assertTrue(radar.ingest_payload(
      b'{"ok":true,"front_min_cm":45,"rear_min_cm":80,"front_block_100cm":true,"front_age_ms":10}',
      now=100.0,
    ))
    self.assertTrue(radar.poll_front_blocked(now=100.1))
    with patch.object(radar, "poll_front_blocked", return_value=True):
      active, accel = ctrl.update(
        v_ego=0.0, engaged=True, sensors_valid=True, red_light_blocking=False,
        lead_present=True, d_rel=4.5, v_lead=1.5, v_rel=1.5,
        mpc_a=1.2, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
      )
      self.assertFalse(active)
      self.assertEqual(accel, 0.0)

    # 2. Stale (>500 ms) P4 packet -> gracefully fails open (not blocked)
    self.assertFalse(radar.poll_front_blocked(now=100.6))

    # 3. Clear (>100 cm) fresh P4 packet -> allows launch normally
    self.assertTrue(radar.ingest_payload(
      b'{"ok":true,"front_min_cm":185,"rear_min_cm":500,"front_block_100cm":false,"front_age_ms":15}',
      now=101.0,
    ))
    self.assertFalse(radar.poll_front_blocked(now=101.1))
    with patch.object(radar, "poll_front_blocked", return_value=False):
      active, accel = ctrl.update(
        v_ego=0.0, engaged=True, sensors_valid=True, red_light_blocking=False,
        lead_present=True, d_rel=4.5, v_lead=1.5, v_rel=1.5,
        mpc_a=1.2, mpc_should_stop=False, e2e_a=0.1, dt=0.05,
      )
      self.assertTrue(active)
      self.assertGreaterEqual(accel, 0.75)

  def test_p4_offline_expiry_clears_peer_and_preheat_rolls_back(self):
    radar = P4RadarUdpClient(enabled=False)
    self.assertTrue(radar.ingest_payload(
      b'{"ok":true,"ip":"192.168.43.186","udp_mode":"broadcast","front":[35,120,200,200,120,55],"front_min_cm":35,"front_block_100cm":true,"front_age_ms":10}',
      now=200.0,
      sender_ip="192.168.43.186",
    ))
    self.assertEqual(radar.p4_ip, "192.168.43.186")
    self.assertTrue(radar.front_blocked)
    self.assertTrue(radar.corner_close)

    # After P4_PEER_EXPIRE_S (6.0 s) with no packets, cached peer & flags must clear cleanly
    self.assertFalse(radar.poll_front_blocked(now=206.5))
    self.assertEqual(radar.p4_ip, "")
    self.assertEqual(radar.udp_mode, "")
    self.assertFalse(radar.front_blocked)
    self.assertFalse(radar.corner_close)
    self.assertEqual(radar.front_min_cm, -1)

    # Preheat toggle must roll back to False when P4 peer is offline
    with patch.object(cfg_mod, "get_p4_peer", return_value=None):
      cfg_mod.set_p4_preheat_enabled(True)
      self.assertFalse(cfg_mod.get_p4_preheat_enabled())
      info_off = cfg_mod.get_p4_preheat_info()
      self.assertFalse(info_off["online"])
      self.assertEqual(info_off["temp_summary"], "P4 未上线")

  def test_p4_preheat_telemetry_and_target_sync(self):
    radar = P4RadarUdpClient(enabled=False)
    self.assertTrue(radar.ingest_payload(
      b'{"ok":true,"p4_ip":"192.168.43.186","udp_mode":"unicast","eff_hz":2,"front_min_cm":500,"front_age_ms":10,'
      b'"preheat_on":true,"preheat_active":true,"preheat_heating":true,"preheat_target_c":45.0,'
      b'"pack_temp_c":18.5,"ambient_temp_c":6.0,"heat_kw":4.20,"preheat_reason":"NONE"}',
      now=300.0,
      sender_ip="192.168.43.186",
    ))
    self.assertEqual(radar.eff_hz, 2)
    self.assertTrue(radar.preheat_on)
    self.assertTrue(radar.preheat_heating)
    self.assertAlmostEqual(radar.preheat_target_c, 45.0)
    self.assertAlmostEqual(radar.pack_temp_c, 18.5)
    self.assertAlmostEqual(radar.ambient_temp_c, 6.0)
    self.assertAlmostEqual(radar.heat_kw, 4.20)

    mock_peer = {
      "p4_ip": "192.168.43.186", "udp_mode": "unicast", "eff_hz": 2,
      "preheat_on": True, "preheat_active": True, "preheat_heating": True,
      "preheat_target_c": 45.0, "pack_temp_c": 18.5, "ambient_temp_c": 6.0,
      "heat_kw": 4.2, "preheat_reason": "NONE",
    }
    with patch.object(cfg_mod, "get_p4_peer", return_value=mock_peer):
      self.assertTrue(cfg_mod.get_p4_preheat_enabled())
      self.assertEqual(cfg_mod.get_p4_preheat_target_label(), "45°C")
      info = cfg_mod.get_p4_preheat_info()
      self.assertTrue(info["online"])
      self.assertIn("18.5°C", info["temp_summary"])
      self.assertIn("4.2kW", info["temp_summary"])
      self.assertIn("6.0°C", info["link_summary"])
      self.assertIn("2Hz", info["link_summary"])

  def test_p4_hard_brake_dynamic_light_trigger_hysteresis_and_udp(self):
    radar = P4RadarUdpClient(enabled=False)
    sent = []
    radar._sock = types.SimpleNamespace(sendto=lambda msg, addr: sent.append((msg, addr)))
    radar.p4_ip = "192.168.43.186"

    # Mild braking (-2.0 m/s^2) -> should NOT trigger
    self.assertFalse(radar.update_hard_brake(True, 15.0, -2.0, -1.5, False, 50.0, 0.0, now=10.0))
    self.assertEqual(sent, [])

    # Hard braking (-3.3 m/s^2 at 54 km/h) -> triggers immediately and sends C4_BRAKE 1
    self.assertTrue(radar.update_hard_brake(True, 15.0, -3.3, -2.8, False, 50.0, 0.0, now=10.1))
    self.assertEqual(sent[-1][0], b"C4_BRAKE 1")

    # Hysteresis: -2.5 m/s^2 stays active and renews after 0.4 s
    self.assertTrue(radar.update_hard_brake(True, 12.0, -2.5, -2.6, False, 50.0, 0.0, now=10.55))
    self.assertEqual(len(sent), 2)
    self.assertEqual(sent[-1][0], b"C4_BRAKE 1")

    # Release when decel eases above -2.2 m/s^2 -> immediately sends C4_BRAKE 0
    self.assertFalse(radar.update_hard_brake(True, 10.0, -1.5, -1.2, False, 50.0, 0.0, now=10.6))
    self.assertEqual(sent[-1][0], b"C4_BRAKE 0")

    # Sudden lead stop trigger (<25 m, v_rel <= -4.5, a_target <= -2.6)
    self.assertTrue(radar.update_hard_brake(True, 12.0, -2.7, -1.8, True, 18.0, -5.0, now=11.0))
    self.assertEqual(sent[-1][0], b"C4_BRAKE 1")

    # Below 8 km/h -> auto-releases
    self.assertFalse(radar.update_hard_brake(True, 2.0, -3.5, -3.5, True, 10.0, -5.0, now=11.1))
    self.assertEqual(sent[-1][0], b"C4_BRAKE 0")

  def test_cutin_brief_lead_dropout_and_tesla_fcw_assist(self):
    from openpilot.selfdrive.controls.lib.tesla_drive_assist import CutinPreDecelController
    ctrl = CutinPreDecelController()
    ctrl._enabled = True
    ctrl._refresh_config = lambda: None

    # 1. Empty road with low residual prob (0.20) + mild E2E decel -> MUST NOT trigger (no recent approaching lead)
    on, a = ctrl.update(13.0, True, False, False, 0.0, 0.0, 0.05, e2e_a=-0.20, lead_prob=0.20, stock_fcw=False)
    self.assertFalse(on)
    self.assertEqual(a, 0.0)

    # 2. Replay 000000a5--1: approaching lead locked at 44 m (vRel=-3.4), then drops (lead=0, prob=0.25, e2eA=-0.23)
    ctrl.update(13.0, True, False, True, 44.4, -3.4, 0.05, e2e_a=-0.19, lead_prob=0.50, stock_fcw=False)
    for _ in range(15):
      on, a = ctrl.update(13.0, True, False, False, 0.0, 0.0, 0.05, e2e_a=-0.23, lead_prob=0.25, stock_fcw=False)
    self.assertTrue(on)
    self.assertLessEqual(a, -0.95)  # ramps to -1.0 m/s^2 pre-coast

    # 3. Gas pressed releases immediately
    on_gas, a_gas = ctrl.update(13.0, True, True, False, 0.0, 0.0, 0.05, e2e_a=-0.23, lead_prob=0.25, stock_fcw=True)
    self.assertFalse(on_gas)
    self.assertEqual(a_gas, 0.0)

    # 4. Tesla HW3 FCW triggers firm pre-brake (-2.4 m/s^2 ramp) even without lead
    for _ in range(20):
      on_fcw, a_fcw = ctrl.update(13.0, True, False, False, 0.0, 0.0, 0.05, e2e_a=-0.10, lead_prob=0.0, stock_fcw=True)
    self.assertTrue(on_fcw)
    self.assertLessEqual(a_fcw, -2.35)

  def test_p4_center4_aeb_and_narrow_road_corner_nudge(self):
    from openpilot.selfdrive.controls.lib.tesla_drive_assist import SideAvoidanceOffsetController
    radar = P4RadarUdpClient(enabled=False)

    # 1. Outer corner <= 80 cm alone must NOT trigger center-4 AEB
    radar.ingest_payload(b'{"ok":true,"front":[45,200,200,200,200,500],"front_min_cm":45,"front_age_ms":10}', now=10.0)
    radar.ingest_payload(b'{"ok":true,"front":[45,200,200,200,200,500],"front_min_cm":45,"front_age_ms":10}', now=10.1)
    self.assertEqual(radar.center_aeb_accel(5.0, True, False, now=10.15), (False, 0.0))

    # 2. A single middle probe <= 80 cm with both neighbours clear is a lone-sensor reading: never brakes
    #    (2026-12-14 rain: probe 3 = 61 cm, neighbours 500 cm, 23 km/h, nothing ahead on camera)
    for frame, now in ((1, 10.2), (2, 10.3), (3, 10.4)):
      radar.ingest_payload(('{"ok":true,"front":[500,500,500,61,500,500],"front_min_cm":61,"front_frames":%d,"front_age_ms":10}'
                            % frame).encode(), now=now)
      self.assertEqual(radar.center_aeb_accel(5.5, True, False, now=now + 0.02), (False, 0.0))

    # 3. Middle probe <= 50 cm confirmed by its neighbour (<= 150 cm): 1st frame debounces, 2nd triggers -2.8 (<25 kph)
    radar.ingest_payload(b'{"ok":true,"front":[500,500,48,140,500,500],"front_min_cm":48,"front_frames":4,"front_age_ms":10}', now=10.5)
    self.assertEqual(radar.center_aeb_accel(5.5, True, False, now=10.52), (False, 0.0))
    radar.ingest_payload(b'{"ok":true,"front":[500,500,45,130,500,500],"front_min_cm":45,"front_frames":5,"front_age_ms":10}', now=10.6)
    self.assertEqual(radar.center_aeb_accel(5.5, True, False, now=10.62), (True, -2.8))
    # Neighbour drops out -> the next frame is unconfirmed and the brake releases
    radar.ingest_payload(b'{"ok":true,"front":[500,500,44,500,500,500],"front_min_cm":44,"front_frames":6,"front_age_ms":10}', now=10.7)
    self.assertEqual(radar.center_aeb_accel(5.5, True, False, now=10.72), (False, 0.0))
    # Above 25 km/h (7.5 m/s = 27 km/h) -> disabled
    radar.ingest_payload(b'{"ok":true,"front":[500,500,46,130,500,500],"front_min_cm":46,"front_frames":7,"front_age_ms":10}', now=10.8)
    radar.ingest_payload(b'{"ok":true,"front":[500,500,44,130,500,500],"front_min_cm":44,"front_frames":8,"front_age_ms":10}', now=10.9)
    self.assertEqual(radar.center_aeb_accel(5.5, True, False, now=10.92), (True, -2.8))
    self.assertEqual(radar.center_aeb_accel(7.5, True, False, now=10.92), (False, 0.0))

    # 4. Corner guard (<= 40 cm, < 8 km/h): a lone corner reading does nothing; confirmed by the inner neighbour it eases off
    radar.ingest_payload(b'{"ok":true,"front":[35,500,500,500,500,500],"front_min_cm":35,"front_frames":9,"front_age_ms":10}', now=11.0)
    self.assertEqual(radar.corner_guard_accel(1.8, True, False, now=11.02), (False, 0.0))
    radar.ingest_payload(b'{"ok":true,"front":[35,120,500,500,500,500],"front_min_cm":35,"front_frames":10,"front_age_ms":10}', now=11.1)
    self.assertEqual(radar.corner_guard_accel(1.8, True, False, now=11.12), (True, -1.0))
    # Above 8 km/h (2.5 m/s = 9 km/h) -> disabled to prevent low-speed pullaway false brakes
    self.assertEqual(radar.corner_guard_accel(2.5, True, False, now=11.12), (False, 0.0))

    # 3. < 30 km/h narrow-road corner differential nudge
    sa = SideAvoidanceOffsetController()
    sa._enabled = True
    cs = types.SimpleNamespace(vEgo=5.0, leftBlindspot=False, rightBlindspot=False)
    import time
    ts = time.monotonic()
    # Left corner 65 cm, right corner 250 cm -> gentle nudge right (+0.00050 desired_curvature)
    self.assertGreater(sa._compute_p4_narrow_corner_bias(cs, 18.0, p4_peer={"ts": ts, "front_ts": ts, "front_left_corner_cm": 65, "front_right_corner_cm": 250,
                                                                          "front_left_corner_confirmed": True}), 0.0)
    # Lone left corner reading (inner neighbour sees nothing) -> no nudge
    self.assertEqual(sa._compute_p4_narrow_corner_bias(cs, 18.0, p4_peer={"ts": ts, "front_ts": ts, "front_left_corner_cm": 65, "front_right_corner_cm": 250}), 0.0)
    # Right corner 70 cm, left corner 500 cm -> gentle nudge left (-0.00050 desired_curvature)
    self.assertLess(sa._compute_p4_narrow_corner_bias(cs, 18.0, p4_peer={"ts": ts, "front_ts": ts, "front_left_corner_cm": 500, "front_right_corner_cm": 70,
                                                                        "front_right_corner_confirmed": True}), 0.0)
    # Both corners close -> stay centered (0.0)
    self.assertEqual(sa._compute_p4_narrow_corner_bias(cs, 18.0, p4_peer={"ts": ts, "front_ts": ts, "front_left_corner_cm": 65, "front_right_corner_cm": 70,
                                                                        "front_left_corner_confirmed": True, "front_right_corner_confirmed": True}), 0.0)
    # >= 30 km/h -> disabled (0.0)
    self.assertEqual(sa._compute_p4_narrow_corner_bias(cs, 31.0, p4_peer={"ts": ts, "front_ts": ts, "front_left_corner_cm": 65, "front_right_corner_cm": 250}), 0.0)


class TestRadarFrames(unittest.TestCase):
  def setUp(self):
    self.r = P4RadarUdpClient(enabled=False)

  def feed(self, frame, t, age=10):
    import json
    packet = dict(ok=True, front_frames=frame, front_age_ms=age, front=[45]*6, front_min_cm=45)
    self.assertTrue(self.r.ingest_payload(json.dumps(packet).encode(), now=t))
    return self.r.center_aeb_accel(3., True, False, now=t)[0]

  def test_repeat_reorder_and_wrap(self):
    for frame, t in [(0xffffffff,10.), (0xffffffff,10.1), (0xfffffffe,10.2)]:
      self.assertFalse(self.feed(frame, t))
    self.assertFalse(self.feed(0, 10.3))  # old observation outside the confirmation window
    self.assertEqual(self.r.front_frame, 0)
    self.assertTrue(self.feed(1, 10.4))

  def packet(self, boot, seq, frame, t, source, probes):
    import json
    d = dict(ok=True, boot=boot, seq=seq, front_frames=frame, front_ms=source, front_age_ms=10,
             front=probes, front_min_cm=min(probes))
    return self.r.ingest_payload(json.dumps(d).encode(), now=t, sender_ip="192.168.43.131")

  def test_e4_split_echo_and_stationary_corner(self):
    for i, probes in enumerate(([117,136,19,500,500,500], [119,136,19,500,500,500],
                                [48,103,500,500,500,500], [48,103,500,500,500,500],
                                [500,500,500,500,500,500])):
      t = 10. + i*.1
      self.assertTrue(self.packet(22, i, 30+i, t, 1000+i*100, probes))
      self.assertEqual(self.r.center_aeb_accel(5.6, True, False, now=t)[0], i == 1)
      self.assertEqual(self.r.shadow_center_confirmed, i == 1)
      self.assertFalse(self.r.shadow_near_pair)
      self.assertEqual(self.r.launch_clear(t), i == 4)

  def test_queue_stop_distant_corner_shadow(self):
    # e3, 628.495 through 628.995. The outer return predates the 51 cm jump; with <=50 cm AEB threshold it stays quiet.
    samples = [(65061, [136,147,169,83,500,500]), (65064, [136,51,169,83,500,500]),
               (65066, [136,51,500,83,500,500]), (65069, [136,51,500,125,500,500]),
               (65071, [109,51,500,125,99,500]), (65074, [109,144,500,125,99,500])]
    for reverse in (False, True):
      self.r = P4RadarUdpClient(enabled=False)
      for i, (frame, probes) in enumerate(samples):
        t = 10. + i * .1
        self.assertTrue(self.packet(22, i, frame, t, 1000 + i * 100, probes[::-1] if reverse else probes))
        self.assertFalse(self.r.center_aeb_accel(1.1, True, False, now=t)[0])
        self.assertFalse(self.r.shadow_center_confirmed)
        self.assertTrue(self.r.launch_clear(t))

  def test_shadow_needs_two_fresh_confirmations(self):
    for probes in ([48,45,500,500,500,500], [136,45,130,500,500,500], [45]*6):
      self.r = P4RadarUdpClient(enabled=False)
      for i, seq in enumerate((1, 3, 4)):
        self.assertTrue(self.packet(22, seq, 10+i, 10. + i*.1, 1000 + i*100, probes))
        self.assertEqual(self.r.shadow_center_confirmed, i == 2)
        self.assertEqual(self.r.shadow_near_pair, i == 2 and probes[0] <= 50)
      self.assertTrue(self.packet(23, 1, 1, 11., 100, probes))
      self.assertFalse(self.r.shadow_center_confirmed)

  def test_reboot_recovers_immediately_and_rejects_previous_boot(self):
    clear, near = [500]*6, [45]*6
    self.packet(22, 4000, 10000, 10., 700000, clear)
    self.assertTrue(self.r.launch_clear(10.01))
    self.assertTrue(self.packet(23, 1, 1, 12., 40, near))
    self.assertTrue(self.r.front_blocked)
    self.assertFalse(self.r.launch_clear(12.01))
    self.assertFalse(self.packet(22, 4001, 10003, 12.05, 700100, clear))
    self.assertEqual(self.r.front_frame, 1)
    self.packet(23, 2, 4, 12.1, 140, near)
    self.assertTrue(self.r.center_aeb_accel(3., True, False, now=12.11)[0])

  def test_expired_peer_keeps_frame_watermark_until_new_boot(self):
    self.packet(10, 200, 900, 10., 5000, [45]*6)
    self.r.poll_front_blocked(now=17.)
    for old in (899, 900):
      self.assertFalse(self.packet(10, 201, old, 17.1, 5000, [500]*6))
      self.assertFalse(self.r.launch_permitted(17.1))
    self.assertTrue(self.packet(10, 202, 910, 17.2, 12100, [500]*6))
    self.assertTrue(self.r.launch_permitted(17.2))
    self.assertTrue(self.packet(11, 1, 1, 18., 40, [45]*6))
    self.assertFalse(self.r.launch_permitted(18.))

  def test_optional_telemetry_cannot_drop_obstacle(self):
    import json
    sample = {"ok": True, "front": [45]*6, "front_frames": 1, "front_min_cm": 45, "front_age_ms": 10,
              "rear_min_cm": None, "heat_kw": "--", "preheat_on": "false", "pack_temp_c": {}, "eff_hz": []}
    self.assertTrue(self.r.ingest_payload(json.dumps(sample).encode(), 10.))
    self.assertFalse(self.r.launch_permitted(10.))
    self.assertTrue(self.r.front_blocked)
    self.assertFalse(self.r.preheat_on)
    self.assertIsNone(self.r.pack_temp_c)
    self.assertEqual(self.r.heat_kw, 0.)

  def test_only_consistent_samples_count(self):
    near = [500, 45, 130, 500, 500, 500]
    for t, seq, source, probes in ((10.45, 2, 1450, near), (10., 2, 1100, near),
                                  (10.1, 3, 1100, near), (10.1, 2, 1450, near),
                                  (10.1, 2, 1100, near[::-1])):
      self.r = P4RadarUdpClient(enabled=False)
      self.packet(22, 1, 10, 10., 1000, near)
      self.packet(22, seq, 13, t, source, probes)
      self.assertFalse(self.r.center_aeb_accel(3., True, False, now=t+.01)[0])
      self.packet(22, seq+1, 16, t+.1, source+100, probes)
      self.assertTrue(self.r.center_aeb_accel(3., True, False, now=t+.11)[0])


  def test_age_budget(self):
    self.feed(1, 10., 450)
    self.feed(2, 10.1, 450)
    self.assertFalse(self.r.poll_front_blocked(now=10.26))
    self.assertFalse(self.r.corner_guard_accel(3.,True,False,now=10.26)[0])
    self.assertFalse(self.r.center_aeb_accel(3.,True,False,now=10.26)[0])
    self.assertFalse(self.feed(3, 10.3))

  def test_missing_counter_and_replay(self):
    for idx, frame in enumerate([None, None, True, 4, 4, 4]):
      self.assertFalse(self.feed(frame, 10.+idx*.2))
    self.assertFalse(self.r.poll_front_blocked(now=11.2))

  def test_repeated_frame_does_not_renew_or_hide_expiry(self):
    self.feed(10, 100.)
    self.assertTrue(self.feed(11, 100.1))
    self.assertFalse(self.feed(11, 100.2, 601))
    self.assertFalse(self.r.poll_front_blocked(now=100.21))
    self.assertFalse(self.feed(11, 100.3))
    self.assertFalse(self.feed(12, 100.4))

  def test_packet_interface_and_address(self):
    from openpilot.selfdrive.controls.lib import p4_link as link
    import socket
    import struct
    sock = unittest.mock.Mock()
    for iface, ip, ok in [('wlan1', '192.168.43.12', True), ('wlan0', '192.168.43.12', False),
                          ('wlan1', '192.168.0.12', False), ('wlan1', '192.168.43.255', False)]:
      info = [(socket.IPPROTO_IP, link.IP_PKTINFO, struct.pack('=I8x', 5))]
      sock.recvmsg.return_value = (b'{}', info, 0, (ip, 19200))
      with patch.object(socket, 'if_indextoname', return_value=iface):
        self.assertEqual(link.receive(sock)[1], ip if ok else "")
    sock.recvmsg.return_value = (b'{}', [], 0, ('192.168.43.12', 19200))
    self.assertEqual(link.receive(sock), (b'', ''))

  def test_sender_wins(self):
    self.r._sock = unittest.mock.Mock()
    with patch("openpilot.selfdrive.controls.lib.p4_link.receive", side_effect=[
      (b'{"ok":true,"p4_ip":"192.168.43.66"}', "192.168.43.10"),
      (b'P4_HELLO 192.168.43.77', "192.168.43.11"), BlockingIOError()]):
      self.r.poll_front_blocked(now=10.)
    self.assertEqual(self.r.p4_ip, "192.168.43.10")
    self.assertFalse(self.r.integration_enabled)
    self.assertTrue(self.r.launch_permitted(10.))


class TestOptionalP4AndLimits(unittest.TestCase):
  def test_status_only_does_not_arm_or_refresh_radar(self):
    radar = P4RadarUdpClient(enabled=False)
    ip = "192.168.43.10"
    status = b'{"ok":true,"p4_ip":"192.168.43.42"}'
    self.assertFalse(radar.ingest_payload(b'{"ok":true}', 10., ip))
    self.assertTrue(radar.ingest_payload(status, 11., ip))
    self.assertTrue(radar.launch_permitted(11.))
    self.assertTrue(radar.ingest_payload(b'{"ok":true,"front_frames":1,"front":[500,500,500,500,500,500],'
                                         b'"front_min_cm":500,"front_age_ms":5}', 12., ip))
    self.assertTrue(radar.integration_enabled)
    self.assertTrue(radar.launch_permitted(12.))
    self.assertTrue(radar.ingest_payload(status, 13., ip))
    self.assertFalse(radar.launch_permitted(13.))
    self.assertFalse(radar.ingest_payload(status, 13.1, "192.168.43.11"))
    self.assertEqual(radar.p4_ip, ip)

  def test_missing_socket_and_interface_recovery(self):
    radar = P4RadarUdpClient()
    with patch.object(da, "get_p4_enabled", return_value=True), patch.object(da.socket, "socket") as create:
      sock = create.return_value
      sock.bind.side_effect = OSError()
      for t in (10., 11., 14.9):
        self.assertFalse(radar.poll_front_blocked(t))
        self.assertTrue(radar.launch_permitted(t))
      create.assert_called_once()
      sock.close.assert_called_once()
      sock.bind.side_effect = None
      with patch.object(da.p4_link, "receive", side_effect=[OSError(), BlockingIOError()]):
        self.assertFalse(radar.poll_front_blocked(15.))
        self.assertIsNone(radar._sock)
        self.assertFalse(radar.poll_front_blocked(16.))
        self.assertIs(radar._sock, sock)
        self.assertTrue(radar.launch_permitted(16.))
        sock.sendto.assert_not_called()

  def test_no_peer_fast_path(self):
    radar = P4RadarUdpClient(enabled=False)
    with patch.object(da, "get_p4_enabled", return_value=True), patch.object(radar, "_reset_measurements") as reset:
      for i in range(1200):
        now = 10. + i * .05
        self.assertFalse(radar.poll_front_blocked(now))
        self.assertFalse(radar.integration_enabled)
        self.assertTrue(radar.launch_permitted(now))
        self.assertEqual(radar.corner_guard_accel(1., True, False, now), (False, 0.))
        self.assertEqual(radar.center_aeb_accel(1., True, False, now), (False, 0.))
      reset.assert_not_called()

  def test_absent_disabled_lost_and_recovered(self):
    from json import dumps
    r = P4RadarUdpClient(enabled=False)
    r._is_active = lambda now: r._runtime_enabled
    r.poll_front_blocked(now=10.)
    self.assertTrue(r.launch_permitted(10.))
    for frame, distance, t in [(1, 45, 11.), (2, 500, 18.)]:
      payload = dict(ok=True, front_frames=frame, front_age_ms=10, front=[distance]*6, front_min_cm=distance)
      self.assertTrue(r.ingest_payload(dumps(payload).encode(), now=t, sender_ip="192.168.43.131"))
      self.assertEqual(r.launch_permitted(t), frame == 2)
      for elapsed in (.7, 6.1):
        r.poll_front_blocked(now=t+elapsed)
        self.assertFalse(r.launch_permitted(t+elapsed))
    r._runtime_enabled = False
    r.poll_front_blocked(now=25.)
    self.assertTrue(r.launch_permitted(25.))

  def test_limit_spike_or_gap_keeps_prior_cap(self):
    from openpilot.selfdrive.controls.lib.tesla_drive_assist import TeslaSpeedLimitAssist
    c = TeslaSpeedLimitAssist()
    c._refresh_config = lambda: None
    c._mode = 1
    for kph in (50, 100, 50, 0, 100, 0, 50):
      self.assertAlmostEqual(c.update(50/3.6, 100/3.6, kph/3.6, True, False)*3.6, 50.)
    for _ in range(12):
      cap = c.update(50/3.6, 100/3.6, 90/3.6, True, False)
    self.assertAlmostEqual(cap*3.6, 90.)


class TestLeadTrendAndThreeTierReplay(unittest.TestCase):
  def _make(self, level: int) -> LeadPullawayLaunchController:
    c = LeadPullawayLaunchController(p4_radar=P4RadarUdpClient(enabled=False))
    c._level = level
    c._profile = cfg_mod.LEAD_LAUNCH_PROFILES[level]
    c._refresh_config = lambda: None
    return c

  def test_trend_pre_observation_never_fires_while_blocked_and_trims_post_release_delay(self):
    # Lead pulls away for 0.30s while model_stop holds (engaged=False); cached frames & red lights cannot arm trend
    c = self._make(1)  # 标准: normal confirm 0.15s (3 frames), trend_confirm 0.10s (2 frames)
    ns = 1_000_000_000
    d = 4.5
    # Red light blocks trend completely
    for i in range(4):
      ns += 50_000_000
      d += 0.12
      self.assertFalse(c.observe_lead_trend(v_ego=0.0, lead_present=True, d_rel=d, v_lead=1.5, v_rel=1.5,
                                            red_light_blocking=True, track_id=7, radar_ns=ns))
    # Clear red: need >= 3 fresh frames and >= 0.25m opening; duplicate radar_ns does not advance
    d = 4.5
    self.assertFalse(c.observe_lead_trend(v_ego=0.0, lead_present=True, d_rel=d, v_lead=1.4, v_rel=1.4,
                                          red_light_blocking=False, track_id=7, radar_ns=ns + 50_000_000))
    ns += 50_000_000
    self.assertFalse(c.observe_lead_trend(v_ego=0.0, lead_present=True, d_rel=d + 0.15, v_lead=1.4, v_rel=1.4,
                                          red_light_blocking=False, track_id=7, radar_ns=ns))  # cached
    for _ in range(3):
      ns += 50_000_000
      d += 0.12
      ready = c.observe_lead_trend(v_ego=0.0, lead_present=True, d_rel=d, v_lead=1.5, v_rel=1.5,
                                   red_light_blocking=False, track_id=7, radar_ns=ns)
      # While model_stop holds (engaged=False), update() MUST remain inactive
      self.assertEqual(c.update(0.0, False, True, False, True, d, 1.5, 1.5, 0.8, False, 0.1,
                                dt=0.05, track_id=7, radar_ns=ns), (False, 0.0))
    self.assertTrue(ready)

    # Once all gates open (engaged=True), still requires >= 2 fresh frames from rest, then fires on frame 2 (0.10s)
    ns += 50_000_000
    d += 0.12
    a1 = c.update(0.0, True, True, False, True, d, 1.5, 1.5, 0.8, False, 0.1, dt=0.05, track_id=7, radar_ns=ns)
    self.assertEqual(a1, (False, 0.0))
    ns += 50_000_000
    d += 0.12
    active, accel = c.update(0.0, True, True, False, True, d, 1.5, 1.5, 0.8, False, 0.1, dt=0.05, track_id=7, radar_ns=ns)
    self.assertTrue(active)
    self.assertAlmostEqual(accel, cfg_mod.LEAD_LAUNCH_PROFILES[1]["a_start"], places=3)

  def test_fast_follow_model_release_no_p4(self):
    for case in ("release", "cached", "stale", "still_stopped", "braking", "signal", "sensor", "second_target", "driver", "p4", "mpc_stop"):
      c = self._make(2)
      for i in range(6):
        ns = 1_000_000_000 + i * 50_000_000
        gap = 5. + i * .075
        c.observe_lead_trend(v_ego=0., lead_present=True, d_rel=gap, v_lead=1.5, v_rel=1.5,
                             red_light_blocking=False, track_id=7, radar_ns=ns)
        release = i == 5
        block = case if release and case in ("signal", "sensor", "second_target", "driver", "p4", "mpc_stop") else None
        stop = not release or case == "still_stopped"
        model_ns = ns + ({"cached": -50_000_000, "stale": 110_000_000}.get(case, 0) if release else 0)
        prior = c.release_motion(permitted=True, block=block, model_stop=stop, hesitates=False, model_ns=model_ns,
                                 model_a=-.1 if case == "braking" else .1, mpc_a=.3, observation=(ns, 7, gap, 1.5, 1.5))
        active, _ = c.update(0., not stop and not block, True, False, True, gap, 1.5, 1.5, .3, False, .1,
                             radar_ns=ns, track_id=7, prior_motion=prior, p4_blocked=False)
        self.assertEqual(active, release and case == "release", (case, i))
        if release and case != "release":
          self.assertIsNone(prior, case)

  def test_prior_motion_credit_requires_continuity_and_current_permission(self):
    def run(*, age=50, track=7, gap=5.3, speed=1.5, stopped=False, mpc=.12, blocked=False, level=2):
      controller = self._make(level)
      for i in range(6):
        ns = 1_000_000_000 + 50_000_000 * i
        controller.observe_lead_trend(v_ego=0., lead_present=True, d_rel=5. + i * .075, v_lead=1.5, v_rel=1.5,
                                      red_light_blocking=False, track_id=7, radar_ns=ns)
      prior = (ns - age * 1_000_000, track, gap, speed, speed)
      return controller.update(0., True, True, False, True, 5.375, 1.5, 1.5, mpc, stopped, 0., dt=.05,
                               track_id=7, radar_ns=ns, prior_motion=prior, p4_blocked=blocked)[0]

    self.assertTrue(run())
    for case in ({"age": 0}, {"age": 160}, {"track": 8}, {"gap": 4.}, {"speed": .2},
                 {"stopped": True}, {"mpc": -.1}, {"blocked": True}, {"level": 0}, {"level": 1}):
      self.assertFalse(run(**case), case)

  def test_three_tier_queue_departure_replay_ordering(self):
    # Closed-loop replay of all 3 tiers (0=保守, 1=标准, 2=迅捷) after 0.25s lead trend pre-observation
    first_ticks, peaks = [], []
    for level in (0, 1, 2):
      c = self._make(level)
      ns = 2_000_000_000
      d, v_ego, v_lead = 5.2, 0.0, 1.8
      for _ in range(5):
        ns += 50_000_000
        d += v_lead * 0.05
        c.observe_lead_trend(v_ego=0.0, lead_present=True, d_rel=d, v_lead=v_lead, v_rel=v_lead,
                             red_light_blocking=False, track_id=9, radar_ns=ns)
      self.assertTrue(c.trend_ready)
      first_tick, peak_a = None, 0.0
      for tick in range(1, 45):
        ns += 50_000_000
        v_lead = min(8.0, v_lead + 1.5 * 0.05)
        d += (v_lead - v_ego) * 0.05
        active, a = c.update(v_ego, True, True, False, True, d, v_lead, v_lead - v_ego,
                             1.5, False, 0.1, dt=0.05, track_id=9, radar_ns=ns)
        if active:
          if first_tick is None:
            first_tick = tick
          peak_a = max(peak_a, a)
          v_ego += a * 0.05
      first_ticks.append(first_tick)
      peaks.append(peak_a)
    # 迅捷(2) & 标准(1) react in 2 ticks (0.10s) after trend, 保守(0) in 4 ticks (0.20s); peaks strictly ordered
    self.assertEqual(first_ticks, [4, 2, 2])
    self.assertLess(peaks[0], peaks[1])
    self.assertLess(peaks[1], peaks[2])

  def test_standard_tier_covers_real_4_14m_queue_gap_and_rejects_too_close(self):
    std = self._make(1)
    # 3.8 m (< 3.9 m) stays inactive
    for _ in range(4):
      active, _ = std.update(0.0, True, True, False, True, 3.8, 1.3, 0.5, 0.8, False, 0.05, dt=0.05)
      self.assertFalse(active)
    # 4.14 m (observed in route 000000f3) triggers cleanly on 3rd tick
    for tick in range(1, 4):
      active, accel = std.update(0.0, True, True, False, True, 4.14, 1.3, 0.5, 0.8, False, 0.05, dt=0.05)
      self.assertEqual(active, tick >= 3)
    self.assertAlmostEqual(accel, cfg_mod.LEAD_LAUNCH_PROFILES[1]["a_start"], places=3)


class TestModelHesitation(unittest.TestCase):
  """2026-12-22 route 00000113: green, the lead drives off, the model's path too, but its accel stays at zero = stop."""
  GO = [0.05] * 8 + [0.05] * 8 + [1.8] * 17  # 1.8 m/s 2.5 s ahead
  STAY = [0.01] * 33

  def _run(self, frames=20, *, model_a=0.0, path=None, trend=True, v_ego=0.0, ns_step=50_000_000, ctrl=None):
    c = ctrl or TestLeadPullawayLaunch()._make_ctrl(2)
    c.trend_ready = trend
    return c, [c.model_hesitates(v_ego=v_ego, model_stop=True, model_a=model_a, model_v=self.GO if path is None else path,
                                 model_ns=10**9 + i * ns_step) for i in range(frames)]

  def test_needs_a_path_that_drives_off_for_a_moment(self):
    self.assertEqual(self._run()[1], [False] * 5 + [True] * 15)  # 0.25 s

  def test_a_model_that_holds_brakes_or_sees_no_departure_is_obeyed(self):
    nan = float("nan")
    for case in (dict(model_a=-0.08), dict(model_a=-0.5), dict(model_a=nan), dict(path=self.STAY), dict(path=[]), dict(path=[nan] * 33),
                 dict(trend=False), dict(v_ego=0.5), dict(ns_step=200_000_000)):
      self.assertFalse(any(self._run(**case)[1]), case)

  def test_a_path_that_falls_back_starts_over(self):  # route 00000111, 136 s: 0.9 m/s for a moment, then 0 again
    c, _ = self._run(5)
    self.assertFalse(c.model_hesitates(v_ego=0., model_stop=True, model_a=0., model_v=self.STAY, model_ns=10**9 + 250_000_000))
    self.assertFalse(c.model_hesitates(v_ego=0., model_stop=True, model_a=0., model_v=self.GO, model_ns=10**9 + 300_000_000))

  def test_gentle_until_the_model_wants_to_go_and_over_when_it_brakes(self):
    c = TestLeadPullawayLaunch()._started(2)
    self.assertGreater(c._a_cmd, 0.5)
    self.assertEqual(c.limit_hesitant(True, c._a_cmd, model_hesitates=True, model_a=0.0), (True, 0.5))
    for v in (0.4, 0.8):  # moving: no longer a stop, still no wish to go
      _, a = c.update(v, True, True, False, True, 7.9, 1.8, 1.8, .59, False, .1)
      self.assertEqual(c.limit_hesitant(True, a, model_hesitates=False, model_a=0.1), (True, 0.5))
    _, a = c.update(0.8, True, True, False, True, 7.9, 1.8, 1.8, .59, False, .4)
    self.assertGreater(c.limit_hesitant(True, a, model_hesitates=False, model_a=0.4)[1], 0.5)
    c.limit_hesitant(True, a, model_hesitates=True, model_a=0.0)
    self.assertEqual(c.limit_hesitant(True, a, model_hesitates=False, model_a=-0.1), (False, 0.0))
    self.assertFalse(c._active)

  def test_a_launch_the_model_wanted_is_untouched(self):
    c = TestLeadPullawayLaunch()._started(2)
    self.assertEqual(c.limit_hesitant(True, 1.2, model_hesitates=False, model_a=-0.1), (True, 1.2))


if __name__ == "__main__":
  unittest.main()
