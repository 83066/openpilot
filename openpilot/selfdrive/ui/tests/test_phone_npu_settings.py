from unittest.mock import patch

import pyray as rl

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import phone_npu as npu
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import DialogResult


def test_link_state_labels():
  expected = {None: "Offroad", "": "Offroad", "connecting": "Connecting", "connected": "Connected", "blip": "Reconnected",
              "restart": "Server Restarted", "lost": "Link Lost", "version_mismatch": "Version Mismatch", "weird": "weird"}
  for value, label in expected.items():
    assert npu.link_state_label(value) == label


def test_host_validation_and_label():
  for host in ("", "192.168.1.20", "pixel-8.local"):
    assert npu.valid_host(host)
  for host in ("192.168.1.20 ", "a b", "host;rm", "x" * 254, "\t"):
    assert not npu.valid_host(host)
  assert npu.host_label("") == npu.host_label("auto") == npu.host_label(None) == "Auto (mDNS)"
  assert npu.host_label("10.0.0.5") == "10.0.0.5"


def test_bitrate_presets():
  assert [npu.bitrate_label(v) for v in npu.BITRATE_PRESETS] == [
    "Auto (2 Mbps ×2)", "1 Mbps ×2", "2 Mbps ×2", "3 Mbps ×2", "4 Mbps ×2", "6 Mbps ×2", "8 Mbps ×2"
  ]
  assert npu.bitrate_label("2500000") == "2.5 Mbps ×2"
  value, seen = "", []
  for _ in npu.BITRATE_PRESETS:
    value = npu.next_bitrate(value)
    seen.append(value)
  assert seen == ["1000000", "2000000", "3000000", "4000000", "6000000", "8000000", ""]
  assert npu.next_bitrate("1234") == ""


def test_items_persist_and_hide_with_chestnut():
  with OpenpilotPrefix(), patch.object(gui_app, "font", return_value=rl.Font()), patch.object(npu, "monotonic", return_value=10) as clock:
    params = Params()
    params.put("BigmodelLinkState", "connected", block=True)
    with patch.object(ui_state, "params", params), patch.object(ui_state, "chestnut_present", False):
      items = npu.PhoneNpuItems()
      assert all(item.is_visible for item in items.items)
      assert "next drive" in items.host.description
      assert items.status.action_item.text == "Connected"
      assert items.host.action_item.text == "Auto (mDNS)"
      assert items.bitrate.action_item.text == "Auto (2 Mbps ×2)"
      items._on_host(DialogResult.CONFIRM, " 192.168.1.20 ")
      assert params.get("BigmodelServerHost") == "192.168.1.20"
      assert items.host.action_item.text == "192.168.1.20"
      items._on_host(DialogResult.CONFIRM, "bad host")
      assert items._host_error and params.get("BigmodelServerHost") == "192.168.1.20"
      items._on_host(DialogResult.CANCEL, "")
      assert params.get("BigmodelServerHost") == "192.168.1.20"
      items._on_host(DialogResult.CONFIRM, "")
      assert not items._host_error and not params.get("BigmodelServerHost")  # empty reads back as None = Auto
      assert items.host.action_item.text == "Auto (mDNS)"
      for code in ("12345", "１２３４５６", "12345a"):
        items._on_pair(DialogResult.CONFIRM, code)
        assert not params.get("XlinkCompanionPairCode")
      items._on_pair(DialogResult.CONFIRM, "012345")
      assert params.get("XlinkCompanionPairCode") == "012345"
      assert items.companion.action_item.text == "Pairing"
      items.bitrate.callback()
      assert params.get("BigmodelEncoderBitrate") == "1000000"
      assert items.bitrate.action_item.text == "1 Mbps ×2"
      params.remove("BigmodelLinkState")
      assert items.status.action_item.text == "Connected"
      clock.return_value = 10.5
      assert items.status.action_item.text == "Offroad"
      ui_state.chestnut_present = True
      assert not any(item.is_visible for item in items.items)
