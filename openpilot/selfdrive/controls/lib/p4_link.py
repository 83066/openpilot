"""Linux IPv4 ancillary metadata, shared by planner and parked discovery."""
import socket
import struct

IP_PKTINFO = getattr(socket, "IP_PKTINFO", 8)
AP = "wlan1"


def valid_peer(ip):
  if not isinstance(ip, str) or not ip.startswith("192.168.43."):
    return False
  try:
    return 2 <= socket.inet_pton(socket.AF_INET, ip)[3] <= 254
  except (OSError, ValueError):
    return False


def enable_metadata(sock):
  sock.setsockopt(socket.IPPROTO_IP, IP_PKTINFO, 1)


def receive(sock):
  data, ancillary, flags, addr = sock.recvmsg(2048, socket.CMSG_SPACE(12))
  if flags & (socket.MSG_CTRUNC | socket.MSG_TRUNC) or not valid_peer(addr[0]):
    return b"", ""
  for level, typ, info in ancillary:
    if level == socket.IPPROTO_IP and typ == IP_PKTINFO and len(info) >= 12:
      try:
        if socket.if_indextoname(struct.unpack_from("=I", info)[0]) == AP:
          return data, addr[0]
      except OSError:
        pass
  return b"", ""
