import struct
from unittest import TestCase
from unittest.mock import Mock, patch
from openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent import decode_notification, receive
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import TeslaBleTurnSignals
from openpilot.sunnypilot.selfdrive.car.tesla import ble_turn_intentd

def packet(ms=0, direction=0, record=0, address=0x24A):
  return struct.pack('<IBB8sBBI',address,8,0,b'\0'*7+bytes([direction]),record,0,ms)

class TestClockCompat(TestCase):
  def receive(self, packets, times):
    with patch('openpilot.system.ui.lib.bluetooth_manager.BluetoothManager') as manager, patch('openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent.time.monotonic_ns',side_effect=times):
      manager.return_value.notifications.return_value=iter(packets)
      return list(receive('test'))

  def test_legacy_reserved_bytes_and_arrival(self):
    frame=decode_notification(packet(direction=2)[:16])
    self.assertIsNone(frame['source_ms'])
    self.assertEqual(frame['turn_intent'],'left')
    for index in (14,15):
      bad=bytearray(packet()[:16]);bad[index]=1
      with self.assertRaises(ValueError):decode_notification(bad)
    values=self.receive([packet()[:16]]*2,[1_000_000_000,3_000_000_000])
    self.assertEqual([f['received_ns'] for f in values],[1_000_000_000,3_000_000_000])

  def test_fixed_clock_accepts_new_direction(self):
    for ms in (0,12345):
      frames=self.receive([packet(ms),packet(ms,2)],[1_000_000_000,2_900_000_000])
      c=TeslaBleTurnSignals(True,'test')
      for f in frames:c.observe_intent(f['turn_intent'],f['received_ns'],'test',True)
      self.assertEqual(c.pending,'left')
      self.assertEqual(c.pending_ns,2_900_000_000)

  def test_slow_clock_and_delayed_packet(self):
    packets=[packet(i*99) for i in range(1001)]+[packet(99099)]
    times=[1_000_000_000+i*100_000_000 for i in range(1001)]+[102_100_000_000]
    frames=self.receive(packets,times)
    self.assertEqual(frames[-2]['received_ns'],times[-2])
    self.assertGreater(times[-1]-frames[-1]['received_ns'],750_000_000)

  def test_same_tick_and_running_clock_stall(self):
    frames=self.receive([packet(t) for t in (0,100,100,100)],[1_000_000_000,1_100_000_000,1_101_000_000,3_100_000_000])
    self.assertGreater(frames[2]['received_ns'],frames[1]['received_ns'])
    self.assertGreater(3_100_000_000-frames[3]['received_ns'],750_000_000)

  def test_wrap_boot_and_backwards(self):
    frames=self.receive([packet(0xFFFFFFF0),packet(4),packet(14)],[1_000_000_000,1_020_000_000,1_500_000_000])
    self.assertEqual(frames[-1]['received_ns'],1_039_600_000)
    frames=self.receive([packet(1000),packet(1100),packet(0,record=2),packet(10)],[1_000_000_000,1_100_000_000,2_000_000_000,2_010_000_000])
    self.assertEqual(frames[-1]['received_ns'],2_010_000_000)
    with self.assertRaises(ValueError):self.receive([packet(100),packet(99)],[1_000_000_000,1_100_000_000])

  def test_wire_to_daemon_preserves_cached_intent_identity(self):
    for length in (16,20):
      publisher=Mock()
      with patch.object(ble_turn_intentd,'Params') as params, patch.object(ble_turn_intentd.messaging,'PubMaster',return_value=publisher), patch('openpilot.system.ui.lib.bluetooth_manager.BluetoothManager') as manager, patch('openpilot.sunnypilot.selfdrive.car.tesla.ble_turn_intent.time.monotonic_ns',side_effect=[1_000_000_000,1_100_000_000,1_200_000_000]):
        params.return_value.get.return_value='test'
        manager.return_value.notifications.return_value=iter([packet()[:length],packet(direction=2)[:length],packet(address=0x247)[:length]])
        ble_turn_intentd.main()
      messages=[c.args[1] for c in publisher.send.call_args_list]
      intent,other=messages[2].bleTurnIntent,messages[3].bleTurnIntent
      self.assertEqual(str(intent.direction),'left')
      self.assertEqual(intent.receivedNanos,1_100_000_000)
      self.assertEqual(other.receivedNanos,intent.receivedNanos)
      self.assertEqual(other.laneChangeReceivedNanos,1_200_000_000)
      self.assertEqual(other.sourceMillis,0)
