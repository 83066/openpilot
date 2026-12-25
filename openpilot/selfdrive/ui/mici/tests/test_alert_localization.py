import json
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, mock_open, patch

from openpilot.selfdrive.ui.mici.onroad import alert_renderer as renderer
from openpilot.selfdrive.ui.onroad.alert_renderer import Alert, AlertSize, AlertStatus


class TestAlertLocalization(unittest.TestCase):
  def test_big_model_ready(self):
    original = Alert(text1="Big Model Ready", size=AlertSize.small, status=AlertStatus.normal,
                     alert_type="bigModelReady/permanent")
    with patch.object(renderer, "get_alert", return_value=original):
      alert, fading = renderer.AlertRenderer.will_render(Mock())
    self.assertFalse(fading)
    self.assertEqual(alert.text1, "大模型已就绪")
    self.assertEqual(original.text1, "Big Model Ready")
    self.assertEqual(alert.alert_type, original.alert_type)
    self.assertEqual(alert.size, original.size)

  def test_critical_alert_preserves_metadata(self):
    original = Alert(text1="TAKE CONTROL IMMEDIATELY", text2="Manual Steering Required",
                     size=AlertSize.full, status=AlertStatus.critical, visual_alert=2, alert_type="test/critical")
    alert = renderer._localize_alert(original)
    self.assertEqual((alert.text1, alert.text2), ("请立即接管车辆", "请手动控制方向"))
    self.assertEqual((alert.status, alert.size, alert.visual_alert, alert.alert_type),
                     (AlertStatus.critical, AlertSize.full, 2, "test/critical"))

  def test_no_translation_needed(self):
    self.assertIsNone(renderer._localize_alert(None))
    alert = Alert(text1="Already localized")
    self.assertIs(renderer._localize_alert(alert), alert)

  def test_signal_alert(self):
    obj = SimpleNamespace(_tlssc_cfg_last=time.monotonic(), _tlssc_alert_enabled=True,
                          _tlssc_last_read=-1., _tlssc_last_chime_seq=0)
    data = json.dumps({"ts": time.monotonic(), "state": "STOPPING", "dist": 24})
    with patch("builtins.open", mock_open(read_data=data)):
      alert = renderer.AlertRenderer._get_tlssc_alert(obj)
    self.assertEqual((alert.alert_type, alert.size, alert.status), ("tlssc/normal", AlertSize.small, AlertStatus.normal))

  def test_parking_alert(self):
    obj = SimpleNamespace(_p4_park_last_read=-1.)
    data = json.dumps({"ts": time.monotonic(), "rear_min_cm": 30})
    state = {"carState": SimpleNamespace(gearShifter="reverse", vEgo=0.)}
    with patch.object(renderer.ui_state, "sm", state), patch("builtins.open", mock_open(read_data=data)):
      alert = renderer.AlertRenderer._get_p4_parking_alert(obj)
    self.assertEqual((alert.alert_type, alert.size, alert.status), ("p4park/warning", AlertSize.mid, AlertStatus.userPrompt))

  def test_invalid_signal_payload_is_discarded(self):
    now = time.monotonic()
    for value in (None, [], {"ts": None}, {"ts": now + 60}, {"ts": float("nan")},
                  {"ts": now, "dist": None}, {"ts": now, "dist": float("inf")}, {"ts": now, "chime_seq": "bad"}):
      obj = SimpleNamespace(_tlssc_cfg_last=now, _tlssc_alert_enabled=True, _tlssc_last_read=-1.,
                            _tlssc_last_chime_seq=0, _tlssc_cached_alert=Alert())
      with self.subTest(value=value), patch("builtins.open", mock_open(read_data=json.dumps(value))):
        self.assertIsNone(renderer.AlertRenderer._get_tlssc_alert(obj))
        self.assertIsNone(obj._tlssc_cached_alert)

  def test_preview_and_paint_share_alert(self):
    dm = Alert(text1="Touch Steering Wheel: No Face Detected", alert_type="driverUnresponsive1/permanent", visual_alert=2)
    parking = Alert(text1="后 30cm", alert_type="p4park/warning")
    obj = Mock()
    obj._rect.y = 0
    obj._get_tlssc_alert.return_value = None
    obj._get_p4_parking_alert.return_value = parking
    with patch.object(renderer, "get_alert", side_effect=[dm, None]) as read, \
         patch.object(renderer, "gui_app") as app, patch.object(renderer.SpeedLimitAlertRenderer, "update"):
      app.sunnypilot_ui.return_value = False
      for text in ("请轻触方向盘：未检测到人脸", "后 30cm"):
        alert, fading = renderer.AlertRenderer.will_render(obj)
        self.assertFalse(fading)
        self.assertEqual(alert.text1, text)
        self.assertTrue(renderer.AlertRenderer._render(obj, Mock()))
        self.assertIs(obj._draw_text.call_args.args[0], alert)
      self.assertEqual(read.call_count, 2)
      obj._get_p4_parking_alert.assert_called_once()

  def test_missing_font_preserves_original_and_parking_distance(self):
    obj = Mock()
    obj._zh_available = False
    obj._get_tlssc_alert.return_value = None
    obj._get_p4_parking_alert.return_value = Alert(text1="后 30cm", text2="注意近距防剐蹭", alert_type="p4park/warning")
    dm = Alert(text1="Touch Steering Wheel: No Face Detected", visual_alert=2)
    with patch.object(renderer, "get_alert", side_effect=[dm, None]):
      self.assertIs(renderer.AlertRenderer.will_render(obj)[0], dm)
      alert, _ = renderer.AlertRenderer.will_render(obj)
      self.assertEqual((alert.text1, alert.text2, alert.alert_type), ("Rear 30cm", "Obstacle close", "p4park/warning"))

  def test_short_motorway_preview_warning(self):
    now = time.monotonic_ns()
    status = dict(ns=now, ahead=60, warning=True, state="stable", preview_shortfall_m=0.)
    obj = SimpleNamespace(_speed_check_ns=now + 1_000_000_000, _speed_status=status, _zh_available=True)
    with patch.object(renderer.time, "monotonic_ns", return_value=now):
      self.assertEqual(renderer.AlertRenderer._get_speed_warning(obj).text2, "距离较短，请核实限速")
      status.update(state="ahead", preview_shortfall_m=29.1)
      alert = renderer.AlertRenderer._get_speed_warning(obj)
      self.assertEqual((alert.text1, alert.text2), ("前方限速 60 km/h", "巡航减速不足，请主动减速"))
      obj._zh_available = False
      self.assertIn("insufficient", renderer.AlertRenderer._get_speed_warning(obj).text2)
      status.update(ns=now - 400_000_001)
      self.assertIsNone(renderer.AlertRenderer._get_speed_warning(obj))
