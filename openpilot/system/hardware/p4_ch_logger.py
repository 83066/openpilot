"""Onroad CH diagnostics only. No CAN publisher or control dependencies."""
import json
from pathlib import Path
import re
import select
import shutil
import socket
import struct
import time

from opendbc.sunnypilot.car.tesla import map_speed_limit
from openpilot.selfdrive.controls.lib import p4_link
from openpilot.system.hardware import p4_diag, p4_nav, road_speed_control
from openpilot.system.hardware.p4_ch import Decoder
from openpilot.system.hardware.p4_shadow import Shadow
from openpilot.system.hardware.p4_signal_review import SignalReview
from openpilot.system.hardware.p4_stop_history import StopHistory
from openpilot.system.hardware.p4_tl_log import TrafficLog
from openpilot.selfdrive.controls.lib import tesla_p4_lead
from openpilot.system.hardware.p4_observations import DriverProfile, Pedal
from openpilot.system.hardware.p4_driver import DriverLog, SERVICES

ROOT = Path("/data/p4_ch_logs")
PORT = 19201
MAX_BYTES = 384 * 1024**2
RESERVE = 2 * 1024**3


def peer():
  try:
    with open("/dev/shm/p4_peer.json", encoding="utf-8") as f:
      d = json.load(f)
    if isinstance(d, dict) and p4_link.valid_peer(d.get("p4_ip")) and 0 <= time.monotonic() - d["udp_ts"] < 4:
      return d["p4_ip"]
  except (KeyError, TypeError, OSError, ValueError):
    pass
  return None


def renew(sock, ip):
  info = struct.pack("=I4s4x", socket.if_nametoindex(p4_link.AP), socket.inet_aton("192.168.43.1"))
  sock.sendmsg([b"C4_CH_V1!"], [(socket.IPPROTO_IP, p4_link.IP_PKTINFO, info)], 0, (ip, 19200))


def open_segment(root, route, stamp):
  if not re.fullmatch(r"[A-Za-z0-9_-]{1,96}", route):
    raise ValueError("invalid route")
  root.mkdir(mode=0o700, parents=True, exist_ok=True)
  if shutil.disk_usage(root).free < RESERVE:
    raise OSError("low disk space")
  files = sorted((p.stat().st_mtime_ns, p.stat().st_size, p) for p in root.glob("ch-*.jsonl") if p.is_file())
  total = sum(row[1] for row in files)
  for _, size, path in files:
    if total < MAX_BYTES:
      break
    path.unlink()
    total -= size
  return (root / f"ch-{route}-{stamp}.jsonl").open("x", encoding="utf-8")


def publish_map_limit(writer, frames, now_ns=None):
  try:
    writer.observe(frames, map_speed_limit.clock_ns() if now_ns is None else now_ns)
  except OSError:
    # Reader expires the last published limit independently.
    pass


def publish_lead_5d9(writer, frames, now_ns):
  try:
    writer.clear() if frames is None else writer.observe(frames, now_ns)
  except OSError:
    pass  # the reader expires the last target on its own


def record(route, lookup=peer, root=ROOT, duration=None, sm=None, read_can=None, map_limit=None, lead_5d9=None):
  if map_limit is not None:
    publish_map_limit(map_limit, [{"boot": None}])
  start = time.monotonic()
  rotate = renew_at = start
  out = ip = last_rx = None
  decoder = Decoder()
  tracker = p4_diag.Tracker()
  shadow = Shadow()
  driver = DriverLog()
  pedal = Pedal()
  profile = DriverProfile()
  nav = p4_nav.Capture()
  turns = p4_nav.Turns()
  signals = SignalReview()
  stop_history = StopHistory()
  traffic = TrafficLog()
  if read_can is not None:
    read_can = traffic.tap(read_can)
  speed_at = start
  turn_at = start
  sample_at = no_radar_at = start
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as diag:
    diag.bind(p4_diag.ADDRESS)
    p4_link.enable_metadata(sock)
    sock.bind(("", PORT))
    sock.setblocking(False)
    try:
      while duration is None or time.monotonic() - start < duration:
        now = time.monotonic()
        if now >= rotate:
          if out:
            out.close()
          out = open_segment(root, route, time.clock_gettime_ns(time.CLOCK_BOOTTIME))
          if root == ROOT:
            nav.rotate(route, time.clock_gettime_ns(time.CLOCK_BOOTTIME))
          rotate = now + 60
        if now >= renew_at:
          addr = lookup()
          if addr != ip:
            ip, last_rx, decoder = addr, None, Decoder()
            stop_history.latest.clear()
            shadow.reset_ch()
            turns = p4_nav.Turns()
            if map_limit is not None:
              publish_map_limit(map_limit, [{"boot": None}])
            if lead_5d9 is not None:
              publish_lead_5d9(lead_5d9, None, 0)
          if ip:
            try:
              renew(sock, ip)
            except OSError:
              pass
          out.write(json.dumps({"tick": time.clock_gettime_ns(time.CLOCK_BOOTTIME), "peer": bool(ip), "nav_raw": nav.tick(ip),
                                "silence_s": None if last_rx is None else round(now-last_rx, 3)}) + "\n")
          out.flush()
          renew_at = now + 1
        if sm is not None and now >= sample_at:
          if read_can is not None:
            pedal.receive(read_can)
          sm.update(0)
          shadow.update(sm)
          if root == ROOT and now >= speed_at:
            speed_at = now + .2
            road_speed_control.publish_p4(shadow, time.clock_gettime_ns(time.CLOCK_BOOTTIME))
          driver.ingest(sm)
          if read_can is not None:
            cs_ok = sm.valid["carState"] and 0 <= time.monotonic_ns()-sm.logMonoTime["carState"] <= 150_000_000
            motion = (sm.logMonoTime["carState"]*1e-9, sm["carState"].vEgo, sm["carState"].aEgo) if cs_ok else None
            for row in traffic.step(motion):
              out.write(json.dumps(row, separators=(",", ":")) + "\n")
          if now >= turn_at:
            t = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            for event in signals.sample(sm, t):
              match = stop_history.compare(event, t)
              if match:
                event["gps_repeat"] = match
              out.write(json.dumps({"signal_ns": t, "signal_review": event}, separators=(",", ":")) + "\n")
            cs = sm["carState"] if sm.valid["carState"] and 0 <= t-sm.logMonoTime["carState"] <= 100_000_000 else None
            out.write(json.dumps({"turn_ns": t, "nav_shadow": turns.sample(t, cs)}, separators=(",", ":")) + "\n")
            turn_at = now + .09
          sample_at = now + .025
          if now >= no_radar_at:
            stamp = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            out.write(json.dumps({"driver_ns": stamp, "driver": driver.snapshot(stamp), "pedal": pedal.at(stamp)}, separators=(",", ":")) + "\n")
            no_radar_at = now + .1
        ready = select.select([diag, sock] + ([nav.sock] if nav.sock else []), [], [], .025)[0]
        if diag in ready:
          buf = diag.recv(4096)
          try:
            rows = tracker.packet(buf, sm)
          except (KeyError, TypeError, ValueError, RecursionError, struct.error):
            rows = [{"event": "invalid_packet", "at_ns": time.clock_gettime_ns(time.CLOCK_BOOTTIME)}]
        else:
          rows = tracker.expire(time.clock_gettime_ns(time.CLOCK_BOOTTIME))
        for row in rows:
          if "radar" in row:
            try:
              shadow.update(sm)
              row["shadow"] = shadow.evaluate(row)
              if sm is not None:
                driver.ingest(sm)
                row["driver"] = driver.compare(row)
                row["pedal"] = pedal.at(row["rx_ns"])
                lead, _ = shadow.at("radarState", row["rx_ns"])
                cs, _ = shadow.at("carState", row["rx_ns"])
                row["profile"] = profile.update(row, lead, signal=not cs or cs[4])
                no_radar_at = time.monotonic() + .2
            except (KeyError, ValueError, TypeError, IndexError, AttributeError, OverflowError):
              row["shadow"] = {"status": "invalid_input"}
          out.write(json.dumps(row, separators=(",", ":")) + "\n")
        if nav.sock in ready:
          nav.drain(ip)
        if sock not in ready:
          continue
        try:
          data, sender = p4_link.receive(sock)
        except BlockingIOError:
          continue
        if not ip or sender != ip:
          continue
        rx = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        if last_rx is not None and now - last_rx >= 3:
          decoder = Decoder()
          stop_history.latest.clear()
          shadow.reset_ch()
          turns = p4_nav.Turns()
          if map_limit is not None:
            publish_map_limit(map_limit, [{"boot": None}])
          if lead_5d9 is not None:
            publish_lead_5d9(lead_5d9, None, 0)
        last_rx = time.monotonic()
        frames = decoder.batch(data, rx, stop_history=stop_history)
        shadow.chassis(rx, frames)
        turns.chassis(rx, frames)
        if map_limit is not None:
          publish_map_limit(map_limit, frames, rx)
        if lead_5d9 is not None:
          publish_lead_5d9(lead_5d9, frames, rx)
        out.write(json.dumps({"rx_ns": rx, "frames": frames}, separators=(",", ":")) + "\n")
    finally:
      nav.close()
      if out:
        for row in traffic.close():
          out.write(json.dumps(row, separators=(",", ":")) + "\n")
        out.close()


def main():
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  import openpilot.cereal.messaging as messaging
  sm = messaging.SubMaster(list(SERVICES))
  can_sock = messaging.sub_sock("can", conflate=False)
  params = Params()
  map_limit = map_speed_limit.Writer()
  lead_5d9 = tesla_p4_lead.Writer()
  while True:
    route = params.get("CurrentRoute")
    if not route:
      time.sleep(.05)
      continue
    try:
      record(route.decode() if isinstance(route, bytes) else route, sm=sm,
             read_can=lambda: messaging.recv_one_or_none(can_sock), map_limit=map_limit, lead_5d9=lead_5d9)
    except (OSError, ValueError):
      cloudlog.exception("P4 CH logger paused")
      time.sleep(5)


if __name__ == "__main__":
  main()
