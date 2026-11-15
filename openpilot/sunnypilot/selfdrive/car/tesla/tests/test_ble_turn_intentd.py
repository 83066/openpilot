from unittest import TestCase
from unittest.mock import Mock, patch
from openpilot.sunnypilot.selfdrive.car.tesla import ble_turn_intentd

PEER="11:22:33:44:55:66"


class TestBleTurnIntentDaemon(TestCase):
  def test_raw_ch_frames_preserve_intent_receipt_and_diagnostics_invalidate(self):
    publisher=Mock();params=Mock();params.get.return_value=PEER
    def receive(address):
      self.assertEqual(address,PEER)
      base={"id":0x24A,"dlc":8,"flags":0,"data":"0000000000000000","record_type":0,"status":0,"source_ms":1}
      yield {**base,"received_ns":10_000,"turn_intent":"none"}
      yield {**base,"received_ns":20_000,"turn_intent":"left"}
      yield {**base,"received_ns":25_000,"id":0x247,"data":(10 << 50).to_bytes(8,"little").hex()}
      yield {**base,"received_ns":30_000,"id":0x399,"data":"0102030405060708"}
      yield {**base,"received_ns":35_000,"id":0x331,"record_type":1}
      yield {**base,"received_ns":40_000,"id":0,"record_type":2}
      raise ConnectionError("link lost")
    with patch.object(ble_turn_intentd,"Params",return_value=params), \
         patch.object(ble_turn_intentd.messaging,"PubMaster",return_value=publisher), \
         patch.object(ble_turn_intentd,"receive",side_effect=receive), self.assertRaises(ConnectionError):
      ble_turn_intentd.main()
    messages=[c.args[1] for c in publisher.send.call_args_list]
    self.assertEqual([m.valid for m in messages],[False,True,True,True,True,False,False])
    frame=messages[4].bleTurnIntent
    self.assertEqual((str(frame.direction),frame.receivedNanos,frame.sourceAddress),("left",20_000,PEER))
    self.assertEqual((frame.chAddress,bytes(frame.chData),frame.chFlags,frame.chReceivedNanos,frame.sourceMillis),
                     (0x399,bytes.fromhex("0102030405060708"),0,30_000,1))
    self.assertEqual(messages[5].bleTurnIntent.chReceivedNanos,0)

    self.assertEqual((frame.laneChangeState, frame.laneChangeReceivedNanos), (10, 25_000))
    self.assertEqual(messages[5].bleTurnIntent.laneChangeReceivedNanos, 0)
