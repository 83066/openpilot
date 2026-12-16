from pathlib import Path

CHESTNUT_FW_VERSION = "2a7abd11"
CHESTNUT_USB_IDS = ((0xADD1, 0x0001), (0x3801, 0x0001))
CHESTNUT_ROM_USB_IDS = ((0x174C, 0x2464), (0x174C, 0x2463))
CHESTNUT_USB_PRODUCT = f"custom {CHESTNUT_FW_VERSION}-CLEAN"
USB_DEVICES_PATH = Path("/sys/bus/usb/devices")
TYPEC_CC_ORIENTATION_PATH = Path("/sys/class/power_supply/usb/typec_cc_orientation")
UDC_PATH = Path("/sys/class/udc")
EXTCON_PATH = Path("/sys/class/extcon")
USBPD_DATA_ROLE_PATH = Path("/sys/class/usbpd/usbpd0/current_dr")
DUAL_ROLE_DATA_ROLE_PATH = Path("/sys/class/dual_role_usb/otg_default/data_role")
CHARGER_TYPE_PATH = Path("/sys/class/power_supply/usb/real_type")
PRIMARY_USB_CONTROLLER = "a600000.ssusb"


def is_chestnut_usb_id(vendor_id: int, product_id: int, include_bootloader: bool = False) -> bool:
  ids = CHESTNUT_USB_IDS + CHESTNUT_ROM_USB_IDS if include_bootloader else CHESTNUT_USB_IDS
  return (vendor_id, product_id) in ids


def get_usb_topology() -> set[tuple[str, str | None]]:
  # A Chestnut can come back at the same port after flashing while getting a new address.
  return {(device.name, read(device / "devnum")) for device in usb_devices()}


def read(path: Path) -> str | None:
  try:
    return path.read_text().strip()
  except (OSError, TypeError):
    return None


def read_int(path: Path, base: int = 10) -> int:
  try:
    return int(path.read_text(), base)
  except (OSError, ValueError, TypeError):
    return 0


def cable_connected() -> bool:
  return read_int(TYPEC_CC_ORIENTATION_PATH) != 0


def usb_host_connected() -> bool:
  """Whether the comma is the USB device, including before the gadget binds."""
  role = read(USBPD_DATA_ROLE_PATH) or read(DUAL_ROLE_DATA_ROLE_PATH)
  if role in ("dfp", "host"):
    return False  # Ignore a stale extcon or UDC report while hosting a peripheral.
  try:
    if any(read(p) in ("default", "addressed", "configured", "suspended") for p in UDC_PATH.glob("*/state")):
      return True
  except OSError:
    pass
  if read(CHARGER_TYPE_PATH) in ("USB_DCP", "USB_HVDCP", "USB_HVDCP_3", "USB_HVDCP_3P5"):
    return False
  try:
    for p in EXTCON_PATH.glob("*/state"):
      txt = read(p) or ""
      lines = set(txt.splitlines())
      if "USB=1" in lines and "USB_HOST=0" in lines:
        return True
  except OSError:
    pass
  # The PD policy engine can know the data role before extcon reports USB.
  return role in ("ufp", "device") and cable_connected()


def usb_devices() -> list[Path]:
  try:
    devices = (d for d in USB_DEVICES_PATH.glob("*") if (d / "idVendor").exists())
    return sorted(devices, key=lambda p: p.name)
  except OSError:
    return []


def controller(device: Path) -> Path | None:
  try:
    return next((parent for parent in device.resolve().parents if parent.name.endswith(".ssusb")), None)
  except OSError:
    return None


def get_usb_state() -> list[dict]:
  devices = []
  typec_orientation = read_int(TYPEC_CC_ORIENTATION_PATH)
  for device in usb_devices():
    vendor_id = read_int(device / "idVendor", 16)
    product_id = read_int(device / "idProduct", 16)
    ctrl = controller(device)
    # Root hub string attributes can block in product_show during xHCI teardown.
    root_hub = device.name.startswith("usb") and device.name[3:].isdigit()
    devices.append({
      "busnum": read_int(device / "busnum"),
      "devnum": read_int(device / "devnum"),
      "vendorId": vendor_id,
      "productId": product_id,
      "speedMbps": read_int(device / "speed"),
      "manufacturer": "" if root_hub else (read(device / "manufacturer") or ""),
      "product": "" if root_hub else (read(device / "product") or ""),
      "serial": "" if root_hub else (read(device / "serial") or ""),
      "linkErrorCount": read_int(ctrl / "portli", 0) & 0xFFFF if ctrl is not None else 0,
      "usb3Lane": {1: "a", 2: "b"}.get(typec_orientation, "unknown") if ctrl is not None and ctrl.name == PRIMARY_USB_CONTROLLER else "unknown",
    })
  return devices


def set_usb_state(device_state, devices: list[dict]) -> None:
  entries = device_state.usbState.init('devices', len(devices))

  chestnut_present = False
  for entry, device in zip(entries, devices, strict=True):
    entry.busnum = device["busnum"]
    entry.devnum = device["devnum"]
    entry.vendorId = device["vendorId"]
    entry.productId = device["productId"]
    entry.speedMbps = device["speedMbps"]
    entry.manufacturer = device["manufacturer"]
    entry.product = device["product"]
    entry.linkErrorCount = device["linkErrorCount"]
    entry.usb3Lane = device.get("usb3Lane", "unknown")

    if is_chestnut_usb_id(entry.vendorId, entry.productId):
      chestnut_present = True

  device_state.chestnutPresent = chestnut_present
  device_state.usbState.connected = cable_connected()
