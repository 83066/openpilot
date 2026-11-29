import ctypes
import ipaddress
import json
import math
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import HARDWARE
from openpilot.common.params import Params
from openpilot.common.version import get_version
from openpilot.sunnypilot.system.ch_gps_xlink import (DEFAULT_BIGMODELD_EXE, ChGpsBridge, MdnsPhone, XlinkCompanionGpsPusher,
                                                      companion_peer, companion_token, configured_host, find_bgm1_peers)

HTTP_PORT = 8088
WINDOW_S = 10         # adoption window
FRESH_S = 1.5         # a sample older than this (at receive, or vs the newest sample) is stale
SSE_KEEPALIVE_S = 10.0


def is_bgm1_peer(ip: str, proc_tcp_path: str = '/proc/net/tcp', proc_root: str = '/proc',
                 bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> bool:
  """True when bigmodeld has an ESTABLISHED IPv4 connection to ip:BGM1_PORT (bigmodeld -> phone)."""
  return ip in find_bgm1_peers(proc_tcp_path, proc_root, bigmodeld_exe)


def is_gps_authorized(client_ip: str, proc_tcp_path: str = '/proc/net/tcp', configured_host: str | None = None,
                      proc_root: str = '/proc', bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> bool:
  """GPS is only for the phone: an active bigmodeld BGM1 peer, the configured BigmodelServerHost, or loopback for on-device tests."""
  try:
    if ipaddress.ip_address(client_ip).is_loopback:
      return True
  except ValueError:
    return False
  return client_ip == configured_host or is_bgm1_peer(client_ip, proc_tcp_path, proc_root, bigmodeld_exe)


class SampleBuffer:
  """modelDataV2SP (capture time, bigSource) samples, shared by the sampler thread and the HTTP handlers."""

  def __init__(self, maxlen: int = 1000):
    self._lock = threading.Lock()
    self._samples: deque[tuple[float, str]] = deque(maxlen=maxlen)

  def add(self, captured: float, source: str, now: float) -> None:
    if not 0 <= now - captured < FRESH_S:
      return
    with self._lock:
      if self._samples and captured - self._samples[-1][0] > FRESH_S:
        self._samples.clear()  # after a gap the old run says nothing about the current link
      self._samples.append((captured, source))

  def snapshot(self, now: float) -> tuple[tuple[float, str], ...]:
    with self._lock:
      while self._samples and now - self._samples[0][0] >= WINDOW_S:
        self._samples.popleft()
      return tuple(self._samples)


def telemetry(samples, now: float, peer: bool, device: str) -> dict:
  """phone-adoption-v1: share of recent frames that used the phone big model (None unless fresh and peered)."""
  age = (now - samples[-1][0]) * 1000 if samples else None
  adopted = sum(source == 'big' for _, source in samples)
  return {'schema': 'phone-adoption-v1', 'device': device, 'window_s': WINDOW_S,
          'sample_count': len(samples), 'adopted_count': adopted, 'age_ms': age, 'peer_match': peer,
          'adoption_pct': adopted * 100 / len(samples) if peer and samples and 0 <= age < FRESH_S * 1000 else None}


class Handler(BaseHTTPRequestHandler):
  timeout = 5.0

  def gps_authorized(self) -> bool:
    return is_gps_authorized(self.client_address[0], self.server.proc_tcp_path, self.server.configured_host())

  def do_GET(self):
    if self.path in ('/gps', '/gps/stream') and not self.gps_authorized():
      self.send_json({'error': 'unauthorized_peer'}, 403)  # never disclose coordinates to another LAN client
      return
    if self.path == '/':
      data = {'service': 'phone-inference-link', 'device': socket.gethostname()}
    elif self.path == '/telemetry':
      now = time.monotonic()
      data = telemetry(self.server.samples.snapshot(now), now, is_bgm1_peer(self.client_address[0]), socket.gethostname())
    elif self.path == '/gps':
      ch_gps = self.server.ch_gps
      data = ch_gps.http_payload(ch_gps.clock_ns(), is_bgm1_peer(self.client_address[0], self.server.proc_tcp_path),
                                 socket.gethostname())
    elif self.path == '/gps/stream':
      self.stream_gps()
      return
    else:
      self.send_error(404)
      return
    self.send_json(data)

  def send_json(self, data: dict, status: int = 200) -> None:
    body = json.dumps(data).encode()
    self.send_response(status)
    self.send_header('Content-Type', 'application/json')
    self.send_header('Cache-Control', 'no-store')
    self.send_header('Content-Length', str(len(body)))
    self.end_headers()
    self.wfile.write(body)

  def stream_gps(self):
    """Server-Sent Events: one 'gps' event per new 0x309 fix (and the current one on connect), keepalive comments.
    Authorization is rechecked on every wakeup; the stream closes as soon as the client stops being an allowed peer."""
    bridge, stopping = self.server.ch_gps, self.server.stopping
    self.send_response(200)
    self.send_header('Content-Type', 'text/event-stream')
    self.send_header('Cache-Control', 'no-cache')
    self.end_headers()
    device = socket.gethostname()
    seq, keepalive_at = 0, time.monotonic() + SSE_KEEPALIVE_S
    try:
      while not stopping.is_set():
        current = bridge.wait_for_update(seq, 1.0)  # wakes immediately on a new fix; 1 s bounds shutdown latency
        if stopping.is_set() or not self.gps_authorized():
          break
        if current != seq:
          seq = current
          peer = is_bgm1_peer(self.client_address[0], self.server.proc_tcp_path)
          event = json.dumps(bridge.http_payload(bridge.clock_ns(), peer, device))
          self.wfile.write(f'event: gps\ndata: {event}\n\n'.encode())
        elif time.monotonic() >= keepalive_at:
          self.wfile.write(b': keepalive\n\n')
        else:
          continue
        self.wfile.flush()
        keepalive_at = time.monotonic() + SSE_KEEPALIVE_S
    except OSError:  # client went away
      pass
    self.close_connection = True

  def log_message(self, fmt, *args):
    pass


class PhoneLinkServer(ThreadingHTTPServer):
  daemon_threads = True
  allow_reuse_address = True

  def shutdown(self):
    self.stopping.set()  # ends SSE streams and the companion pusher
    super().shutdown()


def make_server(samples: SampleBuffer, host: str = '0.0.0.0', port: int = HTTP_PORT,
                ch_gps: ChGpsBridge | None = None, configured_host_fn=lambda: None,
                proc_tcp_path: str = '/proc/net/tcp') -> ThreadingHTTPServer:
  """configured_host_fn: the BigmodelServerHost IP allowed to read GPS besides BGM1 peers and loopback."""
  server = PhoneLinkServer((host, port), Handler)
  server.samples = samples
  server.ch_gps = ch_gps if ch_gps is not None else ChGpsBridge()
  server.configured_host = configured_host_fn
  server.proc_tcp_path = proc_tcp_path
  server.stopping = threading.Event()
  return server


def sample_loop(samples: SampleBuffer, ch_gps: ChGpsBridge | None = None, pusher=None) -> None:
  # carStateSP (100 Hz, onroad only) carries the CH GPS; it must not gate modelDataV2SP, so it is exempt from alive/freq.
  optional = ['carStateSP', 'deviceState', 'carState']
  sm = messaging.SubMaster(['modelDataV2SP', *optional], ignore_alive=optional, ignore_avg_freq=optional)
  while True:
    sm.update(100)  # wakes on either service instead of spinning
    if pusher and (sm.updated['deviceState'] or sm.updated['carState']):
      onroad = sm.valid['deviceState'] and sm['deviceState'].started
      gear, speed = 'unknown', 0.0
      if onroad and sm.valid['carState'] and sm.alive['carState']:
        car = sm['carState']
        value = str(car.gearShifter)
        gear = value if value in ('park', 'reverse', 'neutral', 'drive') else 'unknown'
        speed = car.vEgo if math.isfinite(car.vEgo) else 0.0
      pusher.vehicle = (onroad, gear, speed)
    if sm.updated['modelDataV2SP'] and sm.valid['modelDataV2SP']:
      samples.add(sm.logMonoTime['modelDataV2SP'] / 1e9, str(sm['modelDataV2SP'].bigSource), time.monotonic())
    if ch_gps is not None and sm.updated['carStateSP'] and sm.valid['carStateSP']:  # an invalid carStateSP is never a fix
      ch_gps.ingest(sm['carStateSP'].teslaLaneGate, ch_gps.clock_ns())


def main():
  samples = SampleBuffer()
  ch_gps = ChGpsBridge()
  params = Params()
  with make_server(samples, ch_gps=ch_gps, configured_host_fn=lambda: configured_host(params)) as server:
    # HTTP in its own thread; sampling stays in the main thread so a crash exits the process (restart_if_crash)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    pusher = XlinkCompanionGpsPusher(ch_gps, lambda: companion_peer(params), lambda: params.get("XlinkCompanionToken") or companion_token(),
                                      params.get("DongleId") or "", params=params, branch=params.get("GitBranch") or "", discover=MdnsPhone())
    threading.Thread(target=pusher.run, args=(server.stopping,), daemon=True).start()
    publisher = subprocess.Popen(['avahi-publish-service', f'LanLink-{socket.gethostname()}', '_lanlink._tcp', str(HTTP_PORT),
                                  f'version={get_version()}', f'device={HARDWARE.get_device_type()}'],
                                 preexec_fn=lambda: ctypes.CDLL(None).prctl(1, signal.SIGTERM))
    for sig in (signal.SIGINT, signal.SIGTERM):
      signal.signal(sig, lambda *_: sys.exit(0))
    try:
      sample_loop(samples, ch_gps, pusher)
    finally:
      pusher.stop()
      server.shutdown()  # sets stopping: SSE streams end within their 1 s wait
      publisher.terminate()
      try:
        publisher.wait(timeout=3)
      except subprocess.TimeoutExpired:
        publisher.kill()
        publisher.wait(timeout=3)


if __name__ == '__main__':
  main()
