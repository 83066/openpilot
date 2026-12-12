import os
import sys
import tempfile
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
from openpilot.selfdrive.controls.lib.tesla_drive_assist import LeadPullawayLaunchController, P4RadarUdpClient


class TestLeadPullawayLaunch(unittest.TestCase):
  def _make_ctrl(self, level: int) -> LeadPullawayLaunchController:
    ctrl = LeadPullawayLaunchController(p4_radar=P4RadarUdpClient(enabled=False))
    ctrl._profile = cfg_mod.LEAD_LAUNCH_PROFILES[level]
    ctrl._refresh_config = lambda: None
    return ctrl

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
        self.assertEqual(cfg_mod.apply_preset(0, p)["lead_launch_level"], 1)  # 城区丝滑 -> 标准
        self.assertEqual(cfg_mod.apply_preset(1, p)["lead_launch_level"], 0)  # 高速巡航 -> 保守
        self.assertEqual(cfg_mod.apply_preset(2, p)["lead_launch_level"], 2)  # 拥堵防塞 -> 迅捷
        self.assertEqual(cfg_mod.set_level("lead_launch_level", 2, p)["lead_launch_level"], 2)

  def test_p4_udp_front_radar_blocks_below_100cm_and_fails_open_when_stale(self):
    radar = P4RadarUdpClient(enabled=False)
    ctrl = LeadPullawayLaunchController(p4_radar=radar)
    ctrl._profile = cfg_mod.LEAD_LAUNCH_PROFILES[2]  # 迅捷
    ctrl._refresh_config = lambda: None

    # 1. Fresh P4 UDP packet reporting 59 cm front obstacle -> MUST block launch
    self.assertTrue(radar.ingest_payload(
      b'{"ok":true,"front_min_cm":59,"rear_min_cm":80,"front_block_100cm":true,"front_age_ms":10}',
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
      b'{"ok":true,"ip":"192.168.0.186","udp_mode":"broadcast","front":[45,120,200,200,120,55],"front_min_cm":45,"front_block_100cm":true,"front_age_ms":10}',
      now=200.0,
      sender_ip="192.168.0.186",
    ))
    self.assertEqual(radar.p4_ip, "192.168.0.186")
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
      b'{"ok":true,"p4_ip":"192.168.0.186","udp_mode":"unicast","eff_hz":2,"front_min_cm":500,"front_age_ms":10,'
      b'"preheat_on":true,"preheat_active":true,"preheat_heating":true,"preheat_target_c":45.0,'
      b'"pack_temp_c":18.5,"ambient_temp_c":6.0,"heat_kw":4.20,"preheat_reason":"NONE"}',
      now=300.0,
      sender_ip="192.168.0.186",
    ))
    self.assertEqual(radar.eff_hz, 2)
    self.assertTrue(radar.preheat_on)
    self.assertTrue(radar.preheat_heating)
    self.assertAlmostEqual(radar.preheat_target_c, 45.0)
    self.assertAlmostEqual(radar.pack_temp_c, 18.5)
    self.assertAlmostEqual(radar.ambient_temp_c, 6.0)
    self.assertAlmostEqual(radar.heat_kw, 4.20)

    mock_peer = {
      "p4_ip": "192.168.0.186", "udp_mode": "unicast", "eff_hz": 2,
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
    radar.p4_ip = "192.168.0.186"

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

    # 2. Middle 4 probes <= 80 cm: 1st frame debounces (False), 2nd consecutive frame triggers -2.8 m/s^2 (<25 kph)
    radar.ingest_payload(b'{"ok":true,"front":[500,500,72,500,500,500],"front_min_cm":72,"front_age_ms":10}', now=10.2)
    self.assertEqual(radar.center_aeb_accel(5.5, True, False, now=10.22), (False, 0.0))
    radar.ingest_payload(b'{"ok":true,"front":[500,500,68,500,500,500],"front_min_cm":68,"front_age_ms":10}', now=10.3)
    self.assertEqual(radar.center_aeb_accel(5.5, True, False, now=10.32), (True, -2.8))
    # Above 25 km/h (7.5 m/s = 27 km/h) -> disabled
    self.assertEqual(radar.center_aeb_accel(7.5, True, False, now=10.32), (False, 0.0))

    # 3. < 30 km/h narrow-road corner differential nudge
    sa = SideAvoidanceOffsetController()
    sa._enabled = True
    cs = types.SimpleNamespace(vEgo=5.0, leftBlindspot=False, rightBlindspot=False)
    # Left corner 65 cm, right corner 250 cm -> gentle nudge right (-0.00050)
    self.assertLess(sa._compute_p4_narrow_corner_bias(cs, 18.0, p4_peer={"front_left_corner_cm": 65, "front_right_corner_cm": 250}), 0.0)
    # Right corner 70 cm, left corner 500 cm -> gentle nudge left (+0.00050)
    self.assertGreater(sa._compute_p4_narrow_corner_bias(cs, 18.0, p4_peer={"front_left_corner_cm": 500, "front_right_corner_cm": 70}), 0.0)
    # Both corners close -> stay centered (0.0)
    self.assertEqual(sa._compute_p4_narrow_corner_bias(cs, 18.0, p4_peer={"front_left_corner_cm": 65, "front_right_corner_cm": 70}), 0.0)
    # >= 30 km/h -> disabled (0.0)
    self.assertEqual(sa._compute_p4_narrow_corner_bias(cs, 31.0, p4_peer={"front_left_corner_cm": 65, "front_right_corner_cm": 250}), 0.0)


if __name__ == "__main__":
  unittest.main()
