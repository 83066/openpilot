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
