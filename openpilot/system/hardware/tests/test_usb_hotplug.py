import queue
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from openpilot.common.hardware import usb
from openpilot.system.hardware import hardwared
from openpilot.system.hardware.chestnut.ejector import ChestnutEjector


class TestUsbHotplug(unittest.TestCase):
  def test_usb_snapshot_carries_chestnut_serial_to_wake_check(self):
    device = Path("/sys/bus/usb/devices/1-1")
    vendor_id, product_id = usb.CHESTNUT_USB_IDS[0]
    fields = {"idVendor": f"{vendor_id:x}", "idProduct": f"{product_id:x}", "serial": "test-chestnut"}
    with (patch.object(usb, "usb_devices", return_value=[device]),
          patch.object(usb, "controller", return_value=None),
          patch.object(usb, "read", side_effect=lambda path: fields.get(path.name)),
          patch.object(usb, "read_int", side_effect=lambda path, base=10: int(fields.get(path.name, "0"), base))):
      devices = usb.get_usb_state()
      self.assertEqual(devices[0]["serial"], "test-chestnut")
      params = Mock()
      params.get.return_value = ["test-chestnut"]
      self.assertTrue(ChestnutEjector(params).wake_capable(devices))

      del fields["serial"]
      devices = usb.get_usb_state()
      self.assertEqual(devices[0]["serial"], "")
      self.assertFalse(ChestnutEjector(params).wake_capable(devices))

  def test_usb_hotplug_replaces_pending_snapshot_during_blocked_network_query(self):
    stop = threading.Event()
    network_blocked = threading.Event()
    finish_network = threading.Event()
    removed = threading.Event()
    network_queue = queue.Queue(maxsize=1)

    def get_network_type():
      network_blocked.set()
      finish_network.wait()
      return hardwared.NetworkType.none

    hardware = Mock()
    hardware.get_network_type.side_effect = get_network_type
    hardware.get_modem_temperatures.return_value = []
    hardware.get_modem_data_usage.return_value = (0, 0)

    def topology():
      return set() if removed.is_set() else {"1-1"}

    class UsbQueue(queue.Queue):
      def __init__(self):
        super().__init__(maxsize=1)
        self.published = threading.Event()

      def put_nowait(self, snapshot):
        super().put_nowait(snapshot)
        self.published.set()

    usb_queue = UsbQueue()
    usb_queue.put_nowait([{"devnum": 1}])
    usb_queue.published.clear()
    network_worker = threading.Thread(target=hardwared.network_state_thread, args=(stop, network_queue))
    usb_worker = threading.Thread(target=hardwared.usb_state_thread, args=(stop, usb_queue))

    with (patch.object(hardwared, "HARDWARE", hardware),
          patch.object(hardwared, "DT_HW", 0.01),
          patch.object(hardwared, "get_usb_topology", side_effect=topology),
          patch.object(hardwared, "get_usb_state", side_effect=lambda: [] if removed.is_set() else [{"devnum": 2}])):
      network_worker.start()
      try:
        self.assertTrue(network_blocked.wait(2.0))
        usb_worker.start()
        self.assertTrue(usb_queue.published.wait(2.0))
        self.assertEqual(usb_queue.get_nowait(), [{"devnum": 2}])

        usb_queue.published.clear()
        removed.set()
        self.assertTrue(usb_queue.published.wait(2.0))
        self.assertEqual(usb_queue.get_nowait(), [])
        self.assertTrue(network_queue.empty())
        hardware.get_network_type.assert_called_once()
      finally:
        stop.set()
        finish_network.set()
        network_worker.join(2.0)
        if usb_worker.ident is not None:
          usb_worker.join(2.0)
      self.assertFalse(network_worker.is_alive())
      self.assertFalse(usb_worker.is_alive())

  def test_root_hub_strings_are_never_opened(self):
    with (patch.object(usb, "usb_devices", return_value=[Path("/sys/bus/usb/devices/usb4")]),
          patch.object(usb, "read_int", return_value=0), patch.object(usb, "read") as read):
      self.assertEqual(usb.get_usb_state()[0]["product"], "")
      read.assert_not_called()

  def test_partial_runtime_descriptor_does_not_start_flash(self):
    chestnut = hardwared.Chestnut()
    dev = {"vendorId": 0x3801, "productId": 1, "product": ""}
    with patch.object(hardwared.threading, "Thread") as thread:
      chestnut.update(True, [dev])
      self.assertFalse(chestnut.mismatch)
      chestnut.update(True, [dict(dev, product=usb.CHESTNUT_USB_PRODUCT)])
      thread.assert_not_called()
      chestnut.update(True, [dict(dev, product="custom other-CLEAN")])
      thread.assert_called_once()

  def test_incomplete_descriptor_rechecked_after_one_second(self):
    stop = Mock()
    stop.is_set.side_effect = [False, False, False, True]
    dev = {"vendorId": 0x3801, "productId": 1, "product": ""}
    snapshots = queue.Queue(maxsize=1)
    with (patch.object(hardwared, "get_usb_topology", return_value={("4-1", "2")}),
          patch.object(hardwared, "time") as clock,
          patch.object(hardwared, "get_usb_state", side_effect=[[dev], [dict(dev, product=usb.CHESTNUT_USB_PRODUCT)]]) as read):
      clock.monotonic.side_effect = [0., .5, 1.]
      hardwared.usb_state_thread(stop, snapshots)
    self.assertEqual(read.call_count, 2)
    self.assertEqual(snapshots.get_nowait()[0]["product"], usb.CHESTNUT_USB_PRODUCT)
