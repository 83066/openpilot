"""Offroad power management for the Chestnut (ASM2464) eGPU PCIe rail.

The rail stays powered after modeld brings the link up, so a parked device keeps
drawing the eGPU's idle power and spinning its fans until the next reboot. This
module powers the rail down through the volatile F3 control once the device is
parked and no process is using the GPU, and leaves the next modeld start to
bring the link back up.
"""
import json
import os
import threading
import time

from openpilot.common.hardware.usb import is_chestnut_usb_id
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.hardware.chestnut.flash import set_pcie_power, soft_reset_to_usb3


def is_chestnut_runtime_device(d: dict) -> bool:
  return is_chestnut_usb_id(int(d.get("vendorId", 0)), int(d.get("productId", 0)), include_bootloader=False)

GPU_USER_MARKERS = ("modeld", "ModelState", "DEV=USB+AMD")
GPU_USER_EXCLUDES = ("warmup",)
WAIT_FOR_USERS_TIMEOUT = 10.0
WAKE_SERIALS_PATH = "/data/chestnut_wake_serials.json"
EJECT_REQUEST_PATH = "/dev/shm/chestnut_eject_request"
EJECT_STATUS_PATH = "/dev/shm/chestnut_eject_status.json"
RECOVERY_STATUS_PATH = "/dev/shm/chestnut_recovery_status.json"
RECOVERY_POWER_CYCLE_DELAY_S = 1.5
USB3_RETRAIN_MAX_ATTEMPTS = 2
USB3_RETRAIN_COOLDOWN_S = 10.0


def gpu_users() -> list[str]:
  users = []
  try:
    entries = os.listdir("/proc")
  except OSError:
    return users
  for entry in entries:
    if not entry.isdigit() or int(entry) == os.getpid():
      continue
    try:
      with open(f"/proc/{entry}/cmdline", "rb") as f:
        cmdline = f.read().replace(b"\0", b" ").decode("utf-8", errors="replace").strip()
    except OSError:
      continue
    if any(marker in cmdline for marker in GPU_USER_EXCLUDES):
      continue
    if any(marker in cmdline for marker in GPU_USER_MARKERS):
      users.append(f"{entry}: {cmdline[:200]}")
  return users


class ChestnutEjector:
  """Power the eGPU rail down offroad once the dock is known to wake again."""

  def __init__(self, params: Params):
    self.params = params
    self.thread: threading.Thread | None = None
    self.auto_power_down_attempted = False

  def _write_status(self, status: str, error: str = "") -> None:
    try:
      self.params.put("UsbGpuEjectStatus", status)
      if error:
        self.params.put("UsbGpuEjectError", error[:300])
      else:
        self.params.remove("UsbGpuEjectError")
    except Exception:
      pass
    try:
      with open(EJECT_STATUS_PATH, "w", encoding="utf-8") as f:
        json.dump({"status": status, "error": error[:300], "ts": time.monotonic()}, f)
    except OSError:
      pass

  def _consume_eject_request(self) -> bool:
    try:
      if self.params.get_bool("UsbGpuEjectRequest"):
        self.params.remove("UsbGpuEjectRequest")
        return True
    except Exception:
      pass
    if os.path.exists(EJECT_REQUEST_PATH):
      try:
        os.unlink(EJECT_REQUEST_PATH)
      except OSError:
        pass
      return True
    return False

  def wake_capable(self, usb_state: list[dict]) -> bool:
    serials = None
    try:
      serials = self.params.get("ChestnutWakeCapableSerials")
    except Exception:
      serials = None
    if not isinstance(serials, list):
      try:
        with open(WAKE_SERIALS_PATH, "r", encoding="utf-8") as f:
          serials = json.load(f)
      except (OSError, ValueError):
        serials = []
    if not isinstance(serials, list):
      return False
    serial = next((d.get("serial", "") for d in usb_state if is_chestnut_runtime_device(d)), "")
    return bool(serial) and serial in serials

  def _power_down(self, automatic: bool) -> None:
    try:
      deadline = time.monotonic() + WAIT_FOR_USERS_TIMEOUT
      while True:
        users = gpu_users()
        if not users:
          break
        if time.monotonic() >= deadline:
          raise RuntimeError(f"eGPU is still in use: {users}")
        time.sleep(0.1)
      if not self.params.get_bool("IsOffroad"):
        raise RuntimeError("eGPU power down requires offroad")
      if not set_pcie_power(False):
        raise RuntimeError("F3 power down left the PCIe link up")
      self._write_status("safe")
      cloudlog.event("chestnut power down done", automatic=automatic, error=False)
    except Exception as exc:  # noqa: BLE001
      self._write_status("error", str(exc))
      cloudlog.event("chestnut power down done", automatic=automatic, error=True, message=str(exc)[:300])

  def _start(self, automatic: bool) -> None:
    self.thread = threading.Thread(target=self._power_down, kwargs={"automatic": automatic}, daemon=True,
                                   name="chestnut-power-down" if automatic else "chestnut-eject")
    self.thread.start()

  def update(self, offroad: bool, usb_state: list[dict], *, auto_power_down: bool = False) -> None:
    runtime_detected = any(is_chestnut_runtime_device(d) for d in usb_state)

    if self._consume_eject_request():
      if not offroad:
        self._write_status("error", "eGPU can only be powered down while offroad")
        return
      if self.thread is not None and self.thread.is_alive():
        return
      self._write_status("ejecting")
      self.auto_power_down_attempted = True
      self._start(automatic=False)
      return

    if not offroad or not runtime_detected:
      self.auto_power_down_attempted = False

    if not (auto_power_down and offroad and self.params.get_bool("IsOffroad") and runtime_detected):
      return
    if self.auto_power_down_attempted or (self.thread is not None and self.thread.is_alive()):
      return
    if not self.wake_capable(usb_state):
      return

    self.auto_power_down_attempted = True
    self._start(automatic=True)


class ChestnutRecovery:
  """Safe parked (offroad) F3 PCIe power-cycle recovery after an onroad GPU fault (-7 / load failure).
  Never touches hardware onroad; waits until all GPU users exit; verifies F3 off left LTSSM L0
  (via power-ack.patch) before re-enabling L0; attempts at most once per parked session."""

  def __init__(self, params: Params):
    self.params = params
    self.thread: threading.Thread | None = None
    self._fault_seen_onroad = False
    self._attempted = False
    self._usb3_attempts = 0
    self._usb3_last_attempt = 0.0

  def _write_status(self, status: str, error: str = "") -> None:
    try:
      with open(RECOVERY_STATUS_PATH, "w", encoding="utf-8") as f:
        json.dump({"status": status, "error": error[:300], "ts": time.monotonic()}, f)
    except OSError:
      pass

  def _recover(self) -> None:
    try:
      self._write_status("recovering")
      deadline = time.monotonic() + WAIT_FOR_USERS_TIMEOUT
      while True:
        users = gpu_users()
        if not users:
          break
        if time.monotonic() >= deadline:
          raise RuntimeError(f"eGPU is still in use: {users}")
        time.sleep(0.1)
      if not self.params.get_bool("IsOffroad"):
        raise RuntimeError("eGPU recovery requires offroad")
      if not set_pcie_power(False):
        raise RuntimeError("F3 power down did not confirm link left L0")
      time.sleep(RECOVERY_POWER_CYCLE_DELAY_S)
      if not self.params.get_bool("IsOffroad"):
        raise RuntimeError("aborted recovery before power up: vehicle went onroad")
      if not set_pcie_power(True):
        raise RuntimeError("F3 power up did not retrain PCIe link to L0")
      for key in ("ChestnutRetry", "ChestnutActive"):
        try:
          self.params.remove(key)
        except Exception:
          pass
      self._fault_seen_onroad = False
      self._write_status("recovered")
      cloudlog.event("chestnut parked recovery done", error=False)
    except Exception as exc:  # noqa: BLE001
      self._write_status("error", str(exc))
      cloudlog.event("chestnut parked recovery done", error=True, message=str(exc)[:300])

  def _retrain_usb3(self) -> None:
    try:
      self._write_status("usb3_retraining")
      if not self.params.get_bool("IsOffroad"):
        raise RuntimeError("USB3 retrain requires offroad")
      if gpu_users():
        raise RuntimeError("eGPU is in use during USB3 retrain")
      ok = soft_reset_to_usb3()
      self._write_status("usb3_recovered" if ok else "usb3_failed")
      cloudlog.event("chestnut usb3 retrain done", recovered=ok, attempt=self._usb3_attempts, error=not ok)
    except Exception as exc:  # noqa: BLE001
      self._write_status("usb3_error", str(exc))
      cloudlog.event("chestnut usb3 retrain done", recovered=False, attempt=self._usb3_attempts, error=True, message=str(exc)[:300])

  def update(self, offroad: bool, usb_state: list[dict], *, ejector_busy: bool = False) -> None:
    runtime_devices = [d for d in usb_state if is_chestnut_runtime_device(d)]
    runtime_detected = bool(runtime_devices)
    if not offroad:
      self._attempted = False
      if runtime_detected:
        active = self.params.get("ChestnutActive")
        if active is False or active == b"0" or active == "0":
          self._fault_seen_onroad = True
        elif active is True or active == b"1" or active == "1":
          self._fault_seen_onroad = False
      return

    if not runtime_detected:
      self._fault_seen_onroad = False
      self._attempted = False
      self._usb3_attempts = 0
      return

    # If the dock booted before comma's xHCI Bus 4 and latched into USB2 fallback
    # (12/480 Mbps), soft-reset the ASM2464PD while parked so it retrains at 5000 Mbps.
    speeds = [int(d.get("speedMbps", 0) or 0) for d in runtime_devices]
    if any(s >= 5000 for s in speeds):
      self._usb3_attempts = 0
    elif any(0 < s < 5000 for s in speeds) and self.params.get_bool("IsOffroad"):
      now = time.monotonic()
      if (self._usb3_attempts < USB3_RETRAIN_MAX_ATTEMPTS and
          not ejector_busy and
          (self.thread is None or not self.thread.is_alive()) and
          (self._usb3_attempts == 0 or now - self._usb3_last_attempt >= USB3_RETRAIN_COOLDOWN_S)):
        self._usb3_attempts += 1
        self._usb3_last_attempt = now
        self.thread = threading.Thread(target=self._retrain_usb3, daemon=True, name="chestnut-usb3-retrain")
        self.thread.start()
        return

    if not (self._fault_seen_onroad and self.params.get_bool("IsOffroad")):
      return
    if self._attempted or ejector_busy or (self.thread is not None and self.thread.is_alive()):
      return

    self._attempted = True
    self.thread = threading.Thread(target=self._recover, daemon=True, name="chestnut-recovery")
    self.thread.start()
