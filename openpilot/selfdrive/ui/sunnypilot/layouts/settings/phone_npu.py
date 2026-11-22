"""Phone NPU (bigmodeld) status and link settings. Hidden with chestnut, which runs the big model locally."""
import re

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.sunnypilot.widgets.input_dialog import InputDialogSP
from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.list_view import text_item

# BigmodelLinkState values written by bigmodeld (uplink_sender.h LinkStateTracker); empty = bigmodeld not running.
LINK_STATES = {
  "": tr_noop("Offroad"),
  "connecting": tr_noop("Connecting"),
  "connected": tr_noop("Connected"),
  "blip": tr_noop("Reconnected"),
  "restart": tr_noop("Server Restarted"),
  "lost": tr_noop("Link Lost"),
  "version_mismatch": tr_noop("Version Mismatch"),
}
# BigmodelEncoderBitrate: empty = bigmodeld default (2 Mbps), else integer bps.
BITRATE_PRESETS = ("", "1000000", "2000000", "3000000", "4000000")
_HOST_RE = re.compile(r"[A-Za-z0-9.\-]{1,253}")


def link_state_label(value: str | None) -> str:
  value = (value or "").strip()
  return tr(LINK_STATES[value]) if value in LINK_STATES else value


def host_label(value: str | None) -> str:
  value = (value or "").strip()
  return tr("Auto (mDNS)") if value in ("", "auto") else value


def valid_host(text: str) -> bool:
  """Empty clears to Auto; otherwise an IPv4 address or hostname, no whitespace or other characters."""
  return text == "" or _HOST_RE.fullmatch(text) is not None


def bitrate_label(value: str | None) -> str:
  value = (value or "").strip()
  if value == "":
    return tr("Auto (2 Mbps)")
  try:
    return f"{int(value) / 1e6:g} Mbps"
  except ValueError:
    return value


def next_bitrate(value: str | None) -> str:
  value = (value or "").strip()
  index = BITRATE_PRESETS.index(value) if value in BITRATE_PRESETS else -1
  return BITRATE_PRESETS[(index + 1) % len(BITRATE_PRESETS)]


class PhoneNpuItems:
  def __init__(self):
    self._host_error = False
    self.status = text_item(lambda: tr("Phone NPU Status"), lambda: link_state_label(ui_state.params.get("BigmodelLinkState")))
    self.host = button_item_sp(lambda: tr("Phone NPU Host"), lambda: host_label(ui_state.params.get("BigmodelServerHost")),
                               lambda: tr("Invalid host. Use an IP address or hostname without spaces.") if self._host_error else
                               tr("Phone IP address or hostname. Leave empty for automatic discovery on Wi-Fi."),
                               callback=self._edit_host)
    self.bitrate = button_item_sp(lambda: tr("Phone NPU Bitrate"),
                                  lambda: bitrate_label(ui_state.params.get("BigmodelEncoderBitrate")),
                                  lambda: tr("Video bitrate sent to the phone. Higher is sharper but needs a stronger Wi-Fi link."),
                                  callback=lambda: ui_state.params.put("BigmodelEncoderBitrate",
                                                                       next_bitrate(ui_state.params.get("BigmodelEncoderBitrate")), block=True))
    self.items = [self.status, self.host, self.bitrate]
    for item in self.items:
      item.set_visible(lambda: not ui_state.chestnut_present)

  def _edit_host(self):
    current = (ui_state.params.get("BigmodelServerHost") or "").strip()
    InputDialogSP(tr("Phone NPU Host"), tr("Phone IP address or hostname. Leave empty for automatic discovery on Wi-Fi."),
                  current_text="" if current == "auto" else current, callback=self._on_host).show()

  def _on_host(self, result: DialogResult, text: str):
    if result != DialogResult.CONFIRM:
      return
    text = text.strip()
    self._host_error = not valid_host(text)
    if not self._host_error:
      ui_state.params.put("BigmodelServerHost", text, block=True)
