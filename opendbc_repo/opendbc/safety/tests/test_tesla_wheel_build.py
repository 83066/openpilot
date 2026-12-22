import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py as lib


class TestTeslaWheelBuild(unittest.TestCase):
  def test_actual_whitelist(self):
    for release in (False, True):
      dll = lib.ffi.dlopen(lib._build_libsafety(release=release))
      for param, flags in ((1, 1025), (0, 1025), (1, 1), (1, 1024), (1, 1025)):
        with self.subTest(release=release, param=param, flags=flags):
          dll.set_current_safety_param_sp(flags)
          self.assertEqual(dll.set_safety_hooks(CarParams.SafetyModel.tesla, param), 0)
          for setup in (dll.safety_a.setup, dll.safety_b.setup):
            cfg = setup.current_safety_config
            wheel = [(m.bus, m.len) for m in cfg.tx_msgs[0:cfg.tx_msgs_len] if m.addr == 0x3C2]
            expected = not release and param == 1 and flags == 1025
            self.assertEqual(wheel, [(1, 8)] if expected else [])
            self.assertEqual(setup.tesla_wheel_configured, expected)
