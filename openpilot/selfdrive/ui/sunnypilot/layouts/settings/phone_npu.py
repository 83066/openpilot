"""Phone NPU (bigmodeld) status and link settings. Hidden with chestnut, which runs the big model locally."""
import re
from time import monotonic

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
# BigmodelEncoderBitrate: empty = bigmodeld default (2 Mbps per camera, road + wide = ~4 Mbps total), else integer bps per camera.
BITRATE_PRESETS = ("", "1000000", "2000000", "3000000", "4000000", "6000000", "8000000")
_HOST_RE = re.compile(r"[A-Za-z0-9.\-]{1,253}")
_HOST_DESCRIPTION = tr_noop("Phone IP address or hostname. Leave empty for automatic discovery on Wi-Fi.")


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
    return tr("Auto (2 Mbps ×2)")
  try:
    return f"{int(value) / 1e6:g} Mbps ×2"
  except ValueError:
    return value


def next_bitrate(value: str | None) -> str:
  value = (value or "").strip()
  index = BITRATE_PRESETS.index(value) if value in BITRATE_PRESETS else -1
  return BITRATE_PRESETS[(index + 1) % len(BITRATE_PRESETS)]


class PhoneNpuItems:
  def __init__(self):
    self._host_error = False
    self._param_cache: dict[str, tuple[float, str | None]] = {}
    self.status = text_item(lambda: tr("Phone NPU Status"), lambda: link_state_label(self._get_param("BigmodelLinkState")))
    self.host = button_item_sp(lambda: tr("Phone NPU Host"), lambda: host_label(self._get_param("BigmodelServerHost")),
                               lambda: tr("Invalid host. Use an IP address or hostname without spaces.") if self._host_error else
                               f"{tr(_HOST_DESCRIPTION)} {tr('Host changes take effect on the next drive.')}",
                               callback=self._edit_host)
    self.bitrate = button_item_sp(lambda: tr("Phone NPU Bitrate"),
                                  lambda: bitrate_label(self._get_param("BigmodelEncoderBitrate")),
                                  lambda: tr("Per-camera HEVC bitrate (road + wide, total is 2x). Default 2 Mbps per camera (~4 Mbps total). Higher needs stronger Wi-Fi or USB tethering."),
                                  callback=self._cycle_bitrate)
    self._pair_error = False
    self.companion = button_item_sp(lambda: tr("Xlink Companion / Pair"),
                                    lambda: tr("Enter 6 digits") if self._pair_error else
                                    tr("Pairing") if self._get_param("XlinkCompanionPairCode") else
                                    tr(self._get_param("XlinkCompanionStatus") or "Unpaired"),
                                    lambda: tr("Enter the six-digit pairing code shown on the phone."),
                                    callback=self._edit_pair)
    self.items = [self.status, self.host, self.bitrate, self.companion]
    for item in self.items:
      item.set_visible(lambda: not ui_state.chestnut_present)

  def _get_param(self, key: str) -> str | None:
    now = monotonic()
    cached = self._param_cache.get(key)
    if cached is None or now >= cached[0]:
      cached = self._param_cache[key] = (now + 0.5, ui_state.params.get(key))
    return cached[1]

  def _edit_pair(self):
    InputDialogSP(tr("Xlink Companion"), tr("Enter the six-digit pairing code shown on the phone."),
                  current_text="", callback=self._on_pair).show()

  def _on_pair(self, result, text):
    if result == DialogResult.CONFIRM:
      self._pair_error = re.fullmatch(r"[0-9]{6}", text) is None
      if not self._pair_error:
        ui_state.params.put("XlinkCompanionPairCode", text, block=True)
        self._param_cache.pop("XlinkCompanionPairCode", None)

  def _edit_host(self):
    current = (ui_state.params.get("BigmodelServerHost") or "").strip()
    InputDialogSP(tr("Phone NPU Host"), tr(_HOST_DESCRIPTION),
                  current_text="" if current == "auto" else current, callback=self._on_host).show()

  def _on_host(self, result: DialogResult, text: str):
    if result != DialogResult.CONFIRM:
      return
    text = text.strip()
    self._host_error = not valid_host(text)
    if not self._host_error:
      ui_state.params.put("BigmodelServerHost", text, block=True)
      self._param_cache.pop("BigmodelServerHost", None)

  def _cycle_bitrate(self):
    key = "BigmodelEncoderBitrate"
    ui_state.params.put(key, next_bitrate(ui_state.params.get(key)), block=True)
    self._param_cache.pop(key, None)
