from unittest import TestCase
from unittest.mock import patch, Mock

from openpilot.system.hardware.power_monitoring import PowerMonitoring
from openpilot.sunnypilot.hardware.profile import HardwareProfile


class TestPowerProfile(TestCase):
  def test_profile_policy_keeps_standard_capacity_and_manual_shutdown(self):
    params = Mock()
    params.get.return_value = 1800
    params.get_bool.return_value = False
    with patch('openpilot.system.hardware.power_monitoring.Params', return_value=params), \
         patch('openpilot.system.hardware.power_monitoring.time.monotonic', return_value=5000):
      c = PowerMonitoring()
      c.car_battery_capacity_uWh = 0
      for profile, expected in ((HardwareProfile.STANDARD, True), (HardwareProfile.C3XL, False)):
        with patch('openpilot.sunnypilot.hardware.profile.get_hardware_profile', return_value=profile):
          self.assertEqual(c.should_shutdown(False, True, 4600, True), expected)
          params.get_bool.side_effect = lambda key: key == 'ForcePowerDown'
          self.assertTrue(c.should_shutdown(False, True, 4600, True))
          params.get_bool.side_effect = None
