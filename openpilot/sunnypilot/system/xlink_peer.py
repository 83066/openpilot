"""Where the phone is: bigmodeld's trusted ESTABLISHED BGM1 connection (/proc scan), else a manual BigmodelServerHost."""
import os
import socket
import struct
from pathlib import Path

BGM1_PORT = 7070  # bigmodeld's uplink to the phone (server port on the phone)
TCP_ESTABLISHED = "01"
DEFAULT_BIGMODELD_EXE = str((Path(__file__).resolve().parents[2] / "selfdrive/bigmodeld/bigmodeld").resolve())


def bigmodeld_socket_inodes(proc_root: str = "/proc", bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> set[str]:
  """Socket inodes owned by the trusted bigmodeld binary, so renamed/unrelated executables never qualify."""
  inodes: set[str] = set()
  expected_exe = os.path.realpath(bigmodeld_exe)
  expected_name = os.path.basename(expected_exe)
  try:
    with os.scandir(proc_root) as entries:
      for entry in entries:
        if not entry.name.isdigit():
          continue
        try:
          exe_target = os.readlink(f"{entry.path}/exe")
        except OSError:
          continue
        if exe_target != expected_exe:
          if os.path.basename(exe_target) != expected_name and exe_target != bigmodeld_exe:
            continue
          if os.path.realpath(exe_target) != expected_exe:
            continue
        try:
          with os.scandir(f"{entry.path}/fd") as fds:
            for fd in fds:
              try:
                target = os.readlink(fd.path)
              except OSError:
                continue
              if target.startswith("socket:[") and target.endswith("]"):
                inodes.add(target[8:-1])
        except OSError:
          continue
  except OSError:
    return inodes
  return inodes


def find_bgm1_peers(proc_tcp_path: str = "/proc/net/tcp", proc_root: str = "/proc",
                    bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> list[str]:
  """IPv4 addresses bigmodeld has an ESTABLISHED connection to on BGM1_PORT (bigmodeld -> phone), in table order."""
  try:
    lines = Path(proc_tcp_path).read_text().splitlines()[1:]
  except OSError:  # not Linux / no procfs
    return []
  candidates: list[tuple[str, str]] = []
  for line in lines:
    fields = line.split()
    if len(fields) < 10 or fields[3] != TCP_ESTABLISHED:
      continue
    try:
      addr, port = fields[2].split(":")  # rem_address: little-endian hex IPv4 ':' hex port
      if int(port, 16) != BGM1_PORT:
        continue
      ip = socket.inet_ntoa(struct.pack("<I", int(addr, 16)))
    except (ValueError, struct.error):
      continue
    candidates.append((fields[9], ip))
  if not candidates:
    return []
  inodes = bigmodeld_socket_inodes(proc_root, bigmodeld_exe)
  if not inodes:
    return []
  peers = []
  for inode, ip in candidates:
    if inode in inodes and ip not in peers:
      peers.append(ip)
  return peers


def configured_host(params=None) -> str | None:
  """A manual BigmodelServerHost IP; None when unset or "auto"."""
  host = params.get("BigmodelServerHost") if params is not None else None
  if isinstance(host, bytes):
    host = host.decode()
  host = (host or "").strip()
  return host if host and host != "auto" else None


def companion_peer(params=None, proc_tcp_path: str = "/proc/net/tcp", proc_root: str = "/proc",
                   bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> str | None:
  """The phone: bigmodeld's established BGM1 peer, else a manual BigmodelServerHost IP."""
  peers = find_bgm1_peers(proc_tcp_path, proc_root, bigmodeld_exe)
  return peers[0] if peers else configured_host(params)
