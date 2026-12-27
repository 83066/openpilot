#!/usr/bin/env python3
"""Dedicated c4 <-> P4 hotspot on a second interface (wlan1), independent of wlan0 Wi-Fi.

The c4 Wi-Fi chip runs one radio but supports STA + AP concurrency (iw: managed <= 2, AP <= 2).
wlan0 stays the client used for internet (model downloads, updates). This daemon:
  * creates wlan1 as an AP interface (nl80211, no iw binary on AGNOS),
  * keeps the "Hotspot" profile (weedle-xxxx, 192.168.43.1) bound to wlan1 and always up,
  * keeps wlan0 off 5 GHz: the driver forces the AP onto the STA's channel, and the P4 is 2.4 GHz only.

Only the hotspot carries c4 <-> P4 traffic (tesla_drive_assist drops P4 packets from other subnets).
Run without arguments as the manager process; `--create-iface` is the root-only helper run through sudo.
"""
import json
import threading
import os
import select
import socket
import struct
import subprocess
import sys
import time

STA_IFACE = "wlan0"
AP_IFACE = "wlan1"
HOTSPOT_CONN = "Hotspot"
AP_CHANNEL = "11"
STATUS = "/dev/shm/c4_ap_status.json"
HEALTH_S = 30.0

# Hotspot profile settings enforced on every loop (only written when they differ)
HOTSPOT_SETTINGS = {
  "connection.interface-name": AP_IFACE,
  "connection.autoconnect": "yes",
  "connection.autoconnect-priority": "100",
  "connection.autoconnect-retries": "0",
  "802-11-wireless.band": "bg",
  "802-11-wireless.channel": AP_CHANNEL,
}


# *** nl80211 interface creation (root) ***

_NETLINK_GENERIC = 16
_GENL_ID_CTRL = 0x10
_CTRL_CMD_GETFAMILY = 3
_CTRL_ATTR_FAMILY_ID = 1
_CTRL_ATTR_FAMILY_NAME = 2
_NLMSG_ERROR = 2
_NLM_F_REQUEST = 0x1
_NLM_F_ACK = 0x4
_NL80211_CMD_NEW_INTERFACE = 7
_NL80211_ATTR_IFINDEX = 3
_NL80211_ATTR_IFNAME = 4
_NL80211_ATTR_IFTYPE = 5
_NL80211_IFTYPE_AP = 3


def _nla(attr_type: int, payload: bytes) -> bytes:
  length = 4 + len(payload)
  return struct.pack("HH", length, attr_type) + payload + b"\0" * ((4 - length % 4) % 4)


def _parse_nlas(data: bytes) -> dict[int, bytes]:
  attrs, off = {}, 0
  while off + 4 <= len(data):
    length, attr_type = struct.unpack_from("HH", data, off)
    if length < 4:
      break
    attrs[attr_type & 0x3FFF] = data[off + 4:off + length]
    off += (length + 3) & ~3
  return attrs


def _genl_request(sock: socket.socket, family: int, cmd: int, attrs: bytes, seq: int) -> bytes:
  body = struct.pack("BBH", cmd, 1, 0) + attrs
  sock.send(struct.pack("IHHII", 16 + len(body), family, _NLM_F_REQUEST | _NLM_F_ACK, seq, 0) + body)
  reply = b""
  while True:
    data = sock.recv(65536)
    off = 0
    while off + 16 <= len(data):
      msg_len, msg_type, _, msg_seq, _ = struct.unpack_from("IHHII", data, off)
      if msg_len < 16:
        raise OSError("bad netlink message")
      if msg_seq == seq:
        if msg_type == _NLMSG_ERROR:
          err = struct.unpack_from("i", data, off + 16)[0]
          if err != 0:
            raise OSError(-err, os.strerror(-err))
          return reply
        reply = data[off + 16:off + msg_len]
      off += (msg_len + 3) & ~3


def create_ap_iface(sta: str = STA_IFACE, ap: str = AP_IFACE) -> None:
  if os.path.exists(f"/sys/class/net/{ap}"):
    return
  ifindex = socket.if_nametoindex(sta)
  with socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, _NETLINK_GENERIC) as sock:
    sock.bind((0, 0))
    sock.settimeout(3.0)
    reply = _genl_request(sock, _GENL_ID_CTRL, _CTRL_CMD_GETFAMILY,
                          _nla(_CTRL_ATTR_FAMILY_NAME, b"nl80211\0"), 1)
    family = struct.unpack("H", _parse_nlas(reply[4:])[_CTRL_ATTR_FAMILY_ID][:2])[0]
    attrs = (_nla(_NL80211_ATTR_IFINDEX, struct.pack("I", ifindex)) +
             _nla(_NL80211_ATTR_IFNAME, ap.encode() + b"\0") +
             _nla(_NL80211_ATTR_IFTYPE, struct.pack("I", _NL80211_IFTYPE_AP)))
    _genl_request(sock, family, _NL80211_CMD_NEW_INTERFACE, attrs, 2)


# *** manager process ***

def _run(args: list[str], timeout: float = 20.0) -> tuple[int, str]:
  try:
    p = subprocess.run(args, capture_output=True, text=True, timeout=timeout, env={**os.environ, "LC_ALL": "C"})
    return p.returncode, (p.stdout or "") + (p.stderr or "")
  except (OSError, subprocess.TimeoutExpired) as e:
    return -1, str(e)


def _nmcli(*args: str) -> tuple[int, str]:
  return _run(["sudo", "-n", "nmcli", *args])


def sta_freq_mhz() -> int:
  rc, out = _run(["nmcli", "-t", "-f", "IN-USE,FREQ", "dev", "wifi", "list", "ifname", STA_IFACE, "--rescan", "no"], timeout=10.0)
  if rc != 0:
    return 0
  for line in out.splitlines():
    if line.startswith("*:"):
      try:
        return int(line.split(":", 1)[1].split()[0])
      except (ValueError, IndexError):
        return 0
  return 0


def ensure_hotspot_profile(log) -> bool:
  fields = ",".join(HOTSPOT_SETTINGS)
  rc, out = _run(["nmcli", "-g", fields, "con", "show", HOTSPOT_CONN], timeout=10.0)
  if rc != 0:
    return False  # wifi_manager creates the profile on first boot
  current = out.splitlines()
  changes: list[str] = []
  for i, (key, want) in enumerate(HOTSPOT_SETTINGS.items()):
    if i >= len(current) or current[i].strip() != want:
      changes += [key, want]
  if changes:
    rc, out = _nmcli("con", "modify", HOTSPOT_CONN, *changes)
    log(f"c4_ap_link: hotspot profile -> {AP_IFACE} ch{AP_CHANNEL} rc={rc} {out.strip()}")
    return rc == 0
  return True


class Retry:
  def __init__(self):
    self.until = 0.
    self.delay = 1.

  def result(self, ok):
    self.until = 0. if ok else time.monotonic() + self.delay
    self.delay = 1. if ok else min(30., self.delay * 2)


def devices():
  rc, out = _run(["nmcli", "-t", "-f", "DEVICE,STATE,CON-UUID,CONNECTION", "dev", "status"])
  if rc:
    return None
  result = {}
  for line in out.splitlines():
    fields = line.split(":", 3)
    if len(fields) == 4 and fields[1] == "connected":
      result[fields[0]] = (fields[3], fields[2])
  return result


def target_ap(rescan=False):
  # Match the exact SSID from the active row. Never persist a BSSID.
  rc, out = _run(["nmcli", "-t", "-e", "no", "-f", "IN-USE,FREQ,SIGNAL,BSSID,SSID", "dev", "wifi", "list",
                  "ifname", STA_IFACE, "--rescan", "yes" if rescan else "no"])
  if rc:
    return None
  ssid = None
  candidates = []
  for line in out.splitlines():
    fields = line.split(":", 9)
    if len(fields) != 10:
      continue
    active, freq, signal = fields[:3]
    if active == "*":
      ssid = fields[9]
    elif freq.startswith("24") and signal.isdigit():
      candidates.append((int(signal), ":".join(fields[3:9]), fields[9]))
  return max((r for r in candidates if ssid and r[2] == ssid), default=(0, None, None))[1]


def ensure_sta(uuid, freq, log, attempts=None):
  # Only change the selected client profile. Leave intentionally disabled networks alone.
  if not uuid:
    return True
  fields = "802-11-wireless.mode,802-11-wireless.band,connection.autoconnect,802-11-wireless.channel"
  rc, out = _run(["nmcli", "-g", fields, "con", "show", "uuid", uuid])
  values = out.splitlines()
  if rc or len(values) != 4 or values[0] not in ("infrastructure", ""):
    return False
  _, band, auto, channel = values
  changes = []
  if band != "bg":
    changes += ["802-11-wireless.band", "bg"]
  if channel.isdigit() and int(channel) > 14:
    changes += ["802-11-wireless.channel", "0"]
  if auto != "yes":
    changes += ["connection.autoconnect", "yes"]
  if changes and _nmcli("con", "modify", "uuid", uuid, *changes)[0]:
    log("c4_ap_link: failed to constrain STA profile")
    return False
  if freq >= 4900:
    from openpilot.system.hardware import cloud_ready
    if attempts is not None and attempts.get(uuid, 0):
      return False
    target = target_ap()
    if attempts is not None:
      if not target and "scan:"+uuid not in attempts and time.monotonic() < 60:
        attempts["scan:"+uuid] = 1
        target = target_ap(rescan=True)
      if not target:
        return False
      attempts[uuid] = 1
      try:
        cloud_ready.SWITCH.write_text(str(time.monotonic()))
      except OSError:
        pass
    # AGNOS may ignore the "ap" hint and rejoin the 5 GHz BSS. Pin only during activation.
    pin = ["con", "modify", "--temporary", "uuid", uuid, "802-11-wireless.bssid"]
    if target:
      rc, previous = _run(["nmcli", "-g", "802-11-wireless.bssid", "con", "show", "uuid", uuid])
      if rc or previous.strip() or _nmcli(*pin, target)[0]:
        log("c4_ap_link: no temporary BSSID override available")
        return False
    try:
      extra = ["ap", target] if target else []
      rc, _ = _nmcli("-w", "8", "con", "up", "uuid", uuid, "ifname", STA_IFACE, *extra)
    finally:
      if target and _nmcli(*pin, "")[0]:
        log("c4_ap_link: failed to release temporary BSSID")
    if rc:
      log("c4_ap_link: 2.4 GHz association failed")
    return False
  return True


def write_status(active, freq, ssid):
  with open(STATUS + ".tmp", "w", encoding="utf-8") as f:
    json.dump(dict(active=active, freq=freq, ssid=ssid, ts=time.monotonic()), f)
  os.replace(STATUS + ".tmp", STATUS)


class Link:
  def __init__(self):
    self.sta, self.ap = Retry(), Retry()
    self.boot = True
    self.attempts = {}
    self.sta_uuid = ""
    self.ap_uuid = ""
    self.ssid = ""

  def step(self, log):
    now = time.monotonic()
    exists = os.path.exists(f"/sys/class/net/{AP_IFACE}")
    if not exists and now >= self.ap.until:
      rc, _ = _run(["sudo", "-n", sys.executable, os.path.abspath(__file__), "--create-iface"])
      self.ap.result(rc == 0)
      write_status(False, 0, "")
      return 1. if rc == 0 else 2.
    state = devices()
    if state is None:
      write_status(False, 0, "")
      return 2.5
    sta_name, uuid = state.get(STA_IFACE, ("", ""))
    freq = sta_freq_mhz() if uuid else 0
    ap_name, ap_uuid = state.get(AP_IFACE, ("", ""))
    active = ap_name == HOTSPOT_CONN
    if exists and now >= self.ap.until:
      ok = ensure_hotspot_profile(log)
      if ok and not active:
        rc, _ = _nmcli("-w", "12", "con", "up", HOTSPOT_CONN, "ifname", AP_IFACE)
        ok = rc == 0
        if not ok:
          log("c4_ap_link: hotspot activation failed")
      self.ap.result(ok)
    if not active:
      self.ap_uuid = self.ssid = ""
    elif ap_uuid != self.ap_uuid or not self.ssid:
      rc, out = _run(["nmcli", "-g", "802-11-wireless.ssid", "con", "show", HOTSPOT_CONN])
      if not rc:
        self.ap_uuid, self.ssid = ap_uuid, out.strip()
    write_status(active, freq, self.ssid)
    if not uuid:
      self.sta_uuid = ""
    elif sta_name != HOTSPOT_CONN and now >= self.sta.until and (uuid != self.sta_uuid or freq >= 4900):
      ok = ensure_sta(uuid, freq, log, self.attempts)
      self.sta.result(ok)
      self.sta_uuid = uuid if ok else ""
    if self.boot:
      self.boot = False
      return 1.
    if not active or self.ap.until:
      return 2.5
    if self.sta.until:
      return max(1., min(HEALTH_S, self.sta.until - time.monotonic()))
    return HEALTH_S


def main() -> None:
  if sys.argv[1:2] == ["--create-iface"]:
    create_ap_iface()
    return

  from openpilot.common.swaglog import cloudlog
  from openpilot.system.hardware.cloud_ready import Monitor
  threading.Thread(target=Monitor().run, daemon=True).start()
  link = Link()
  monitor = None
  try:
    while True:
      try:
        if monitor is None or monitor.poll() is not None:
          if monitor:
            monitor.stdout.close()
          monitor = subprocess.Popen(["nmcli", "monitor"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        delay = link.step(cloudlog.warning)
        deadline = time.monotonic() + delay
        while time.monotonic() < deadline:
          if not select.select([monitor.stdout], [], [], max(0., deadline - time.monotonic()))[0]:
            break
          event = os.read(monitor.stdout.fileno(), 16384)
          if not event:
            time.sleep(2)
            break
          if b"wlan0" in event or b"wlan1" in event or b"Hotspot" in event:
            time.sleep(.25)  # coalesce state transitions
            break
      except Exception:
        cloudlog.exception("c4_ap_link: step failed")
        time.sleep(2.5)
  finally:
    if monitor and monitor.poll() is None:
      monitor.terminate()
      monitor.wait(timeout=2)


if __name__ == "__main__":
  main()
