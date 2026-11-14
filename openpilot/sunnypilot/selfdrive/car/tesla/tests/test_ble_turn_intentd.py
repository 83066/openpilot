from unittest import TestCase
from unittest.mock import Mock, patch

from openpilot.sunnypilot.selfdrive.car.tesla import ble_turn_intentd

PEER = "11:22:33:44:55:66"


class TestBleTurnIntentDaemon(TestCase):
  def test_stream_publishes_original_receipt_and_invalidates_on_failure(self):
    publisher = Mock()
    params = Mock()
    params.get.return_value = PEER

    def receive(address):
      self.assertEqual(address, PEER)
      yield {"received_ns": 10_000, "turn_intent": "none"}
      yield {"received_ns": 20_000, "turn_intent": "left"}
      yield {"received_ns": 30_000, "id": 0x399}
      raise ConnectionError("link lost")

    with patch.object(ble_turn_intentd, "Params", return_value=params), \
         patch.object(ble_turn_intentd.messaging, "PubMaster", return_value=publisher), \
         patch.object(ble_turn_intentd, "receive", side_effect=receive), \
         self.assertRaises(ConnectionError):
      ble_turn_intentd.main()
    messages = [call.args[1] for call in publisher.send.call_args_list]
    self.assertEqual([msg.valid for msg in messages], [False, True, True, False])
    frame = messages[2].bleTurnIntent
    self.assertEqual((str(frame.direction), frame.receivedNanos, frame.sourceAddress), ("left", 20_000, PEER))
