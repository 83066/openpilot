"""Read and configure Linux Wi-Fi (nl80211) power save without relying on the `iw` binary."""
import os
import socket
import struct
import sys

NETLINK_GENERIC = 16
NLM_F_REQUEST = 0x01
NLM_F_ACK = 0x04
NLMSG_ERROR = 0x02
GENL_ID_CTRL = 0x10

CTRL_CMD_GETFAMILY = 3
CTRL_ATTR_FAMILY_ID = 1
CTRL_ATTR_FAMILY_NAME = 2

NL80211_CMD_SET_POWER_SAVE = 61
NL80211_CMD_GET_POWER_SAVE = 62
NL80211_ATTR_IFINDEX = 3
NL80211_ATTR_PS_STATE = 93
NL80211_PS_DISABLED = 0
NL80211_PS_ENABLED = 1


def _align4(length: int) -> int:
  return (length + 3) & ~3


def _pack_nla(attr_type: int, payload: bytes) -> bytes:
  nla_len = 4 + len(payload)
  return struct.pack("<HH", nla_len, attr_type) + payload + b"\x00" * (_align4(nla_len) - nla_len)


def _parse_nlas(buf: bytes) -> dict[int, bytes]:
  attrs: dict[int, bytes] = {}
  offset = 0
  while offset + 4 <= len(buf):
    nla_len, nla_type = struct.unpack_from("<HH", buf, offset)
    if nla_len < 4 or offset + nla_len > len(buf):
      break
    attrs[nla_type & 0x3FFF] = buf[offset + 4:offset + nla_len]
    offset += _align4(nla_len)
  return attrs


def _genl_call(sock: socket.socket, family_id: int, cmd: int, flags: int, seq: int, attrs: bytes) -> dict[int, bytes]:
  genl_hdr = struct.pack("<BBH", cmd, 1, 0)
  payload = genl_hdr + attrs
  nl_hdr = struct.pack("<IHHII", 16 + len(payload), family_id, flags, seq, 0)
  sock.send(nl_hdr + payload)

  while True:
    data = sock.recv(8192)
    offset = 0
    while offset + 16 <= len(data):
      nlmsg_len, nlmsg_type, _, nlmsg_seq, _ = struct.unpack_from("<IHHII", data, offset)
      if nlmsg_len < 16 or offset + nlmsg_len > len(data):
        break
      if nlmsg_seq == seq:
        if nlmsg_type == NLMSG_ERROR:
          err = struct.unpack_from("<i", data, offset + 16)[0]
          if err != 0:
            raise OSError(-err, os.strerror(-err))
          return {}
        return _parse_nlas(data[offset + 20:offset + nlmsg_len])
      offset += _align4(nlmsg_len)


def _nl80211_family_id(sock: socket.socket) -> int:
  attrs = _genl_call(sock, GENL_ID_CTRL, CTRL_CMD_GETFAMILY, NLM_F_REQUEST, 1,
                     _pack_nla(CTRL_ATTR_FAMILY_NAME, b"nl80211\x00"))
  if CTRL_ATTR_FAMILY_ID not in attrs or len(attrs[CTRL_ATTR_FAMILY_ID]) < 2:
    raise OSError("nl80211 family not available")
  return struct.unpack_from("<H", attrs[CTRL_ATTR_FAMILY_ID], 0)[0]


def get_wifi_power_save(iface: str = "wlan0") -> bool | None:
  """Return True if nl80211 power save is enabled, False if disabled, or None if unavailable."""
  if not hasattr(socket, "AF_NETLINK"):
    return None
  try:
    ifindex = socket.if_nametoindex(iface)
    with socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, NETLINK_GENERIC) as sock:
      sock.settimeout(1.0)
      sock.bind((0, 0))
      family_id = _nl80211_family_id(sock)
      attrs = _genl_call(sock, family_id, NL80211_CMD_GET_POWER_SAVE, NLM_F_REQUEST, 2,
                         _pack_nla(NL80211_ATTR_IFINDEX, struct.pack("<I", ifindex)))
    raw = attrs.get(NL80211_ATTR_PS_STATE)
    if raw is None or len(raw) < 4:
      return None
    return struct.unpack_from("<I", raw, 0)[0] == NL80211_PS_ENABLED
  except OSError:
    return None


def set_wifi_power_save(enabled: bool, iface: str = "wlan0") -> bool:
  """Set nl80211 power save state (requires CAP_NET_ADMIN). Returns True on kernel ACK."""
  if not hasattr(socket, "AF_NETLINK"):
    return False
  try:
    ifindex = socket.if_nametoindex(iface)
    state = NL80211_PS_ENABLED if enabled else NL80211_PS_DISABLED
    payload = (_pack_nla(NL80211_ATTR_IFINDEX, struct.pack("<I", ifindex)) +
               _pack_nla(NL80211_ATTR_PS_STATE, struct.pack("<I", state)))
    with socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, NETLINK_GENERIC) as sock:
      sock.settimeout(1.0)
      sock.bind((0, 0))
      family_id = _nl80211_family_id(sock)
      _genl_call(sock, family_id, NL80211_CMD_SET_POWER_SAVE, NLM_F_REQUEST | NLM_F_ACK, 2, payload)
    return True
  except OSError:
    return False


if __name__ == "__main__":
  if len(sys.argv) != 3 or sys.argv[2] not in ("on", "off", "get"):
    sys.exit(2)
  iface_arg, action = sys.argv[1], sys.argv[2]
  if action == "get":
    state = get_wifi_power_save(iface_arg)
    print("unknown" if state is None else ("on" if state else "off"))
    sys.exit(0 if state is not None else 1)
  sys.exit(0 if set_wifi_power_save(action == "on", iface_arg) else 1)
