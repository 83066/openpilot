import unittest
from unittest.mock import patch

from openpilot.system.hardware.chestnut import ejector


class _FakeParams:
  def __init__(self, initial=None):
    self.store = dict(initial or {})

  def get(self, key):
    return self.store.get(key)

  def get_bool(self, key):
    val = self.store.get(key, False)
    return bool(val) and val not in (b"0", "0")

  def put(self, key, val):
    self.store[key] = val

  def remove(self, key):
    self.store.pop(key, None)


class TestChestnutRecovery(unittest.TestCase):
  def test_healthy_drive_does_not_trigger_recovery(self):
    p = _FakeParams({"IsOffroad": False, "ChestnutActive": True})
    rec = ejector.ChestnutRecovery(p)
    usb = [{"vendorId": 0x3801, "productId": 0x0001}]
    rec.update(offroad=False, usb_state=usb)
    p.put("IsOffroad", True)
    with patch.object(ejector, "set_pcie_power") as mock_pwr:
      rec.update(offroad=True, usb_state=usb)
      self.assertIsNone(rec.thread)
      mock_pwr.assert_not_called()

  def test_faulted_drive_recovers_once_when_parked(self):
    p = _FakeParams({"IsOffroad": False, "ChestnutActive": False, "ChestnutRetry": True})
    rec = ejector.ChestnutRecovery(p)
    usb = [{"vendorId": 0x3801, "productId": 0x0001}]
    rec.update(offroad=False, usb_state=usb)
    p.put("IsOffroad", True)

    calls = []
    def fake_power(en):
      calls.append(en)
      return True

    with patch.object(ejector, "gpu_users", return_value=[]), \
         patch.object(ejector, "set_pcie_power", side_effect=fake_power), \
         patch.object(ejector, "RECOVERY_POWER_CYCLE_DELAY_S", 0.01):
      rec.update(offroad=True, usb_state=usb)
      self.assertIsNotNone(rec.thread)
      rec.thread.join(timeout=2.0)
      self.assertEqual(calls, [False, True])
      self.assertIsNone(p.get("ChestnutRetry"))
      self.assertIsNone(p.get("ChestnutActive"))

      # Subsequent offroad ticks must not retry again in same parked session
      rec.update(offroad=True, usb_state=usb)
      self.assertEqual(calls, [False, True])

  def test_failed_power_down_ack_stops_recovery_cleanly(self):
    p = _FakeParams({"IsOffroad": False, "ChestnutActive": False, "ChestnutRetry": True})
    rec = ejector.ChestnutRecovery(p)
    usb = [{"vendorId": 0x3801, "productId": 0x0001}]
    rec.update(offroad=False, usb_state=usb)
    p.put("IsOffroad", True)

    calls = []
    def fake_power(en):
      calls.append(en)
      return False

    with patch.object(ejector, "gpu_users", return_value=[]), \
         patch.object(ejector, "set_pcie_power", side_effect=fake_power), \
         patch.object(ejector, "RECOVERY_POWER_CYCLE_DELAY_S", 0.01):
      rec.update(offroad=True, usb_state=usb)
      rec.thread.join(timeout=2.0)
      # Must stop immediately after False ack without trying to power up
      self.assertEqual(calls, [False])
      self.assertTrue(p.get("ChestnutRetry"))

  def test_usb2_fallback_retrains_when_parked(self):
    p = _FakeParams({"IsOffroad": True})
    rec = ejector.ChestnutRecovery(p)
    usb_slow = [{"vendorId": 0x3801, "productId": 0x0001, "speedMbps": 12}]
    usb_fast = [{"vendorId": 0x3801, "productId": 0x0001, "speedMbps": 5000}]

    with patch.object(ejector, "gpu_users", return_value=[]), \
         patch.object(ejector, "soft_reset_to_usb3", return_value=True) as mock_reset:
      # Onroad must never trigger USB3 soft reset
      rec.update(offroad=False, usb_state=usb_slow)
      mock_reset.assert_not_called()

      # Offroad at 5000 Mbps must not trigger
      rec.update(offroad=True, usb_state=usb_fast)
      mock_reset.assert_not_called()

      # Offroad stuck at 12 Mbps triggers soft_reset_to_usb3
      rec.update(offroad=True, usb_state=usb_slow)
      self.assertIsNotNone(rec.thread)
      rec.thread.join(timeout=2.0)
      mock_reset.assert_called_once()


if __name__ == "__main__":
  unittest.main()
