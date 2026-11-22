import ctypes
import json
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import HARDWARE
from openpilot.common.version import get_version

HTTP_PORT = 8088
BGM1_PORT = 7070      # bigmodeld's uplink to the phone (server port on the phone)
WINDOW_S = 10         # adoption window
FRESH_S = 1.5         # a sample older than this (at receive, or vs the newest sample) is stale
TCP_ESTABLISHED = '01'


def is_bgm1_peer(ip: str, proc_tcp_path: str = '/proc/net/tcp') -> bool:
  """True when this device has an ESTABLISHED IPv4 connection to ip:BGM1_PORT (bigmodeld -> phone)."""
  try:
    lines = Path(proc_tcp_path).read_text().splitlines()[1:]
  except OSError:  # not Linux / no procfs
    return False
  for line in lines:
    fields = line.split()
    if len(fields) < 4 or fields[3] != TCP_ESTABLISHED:
      continue
    try:
      addr, port = fields[2].split(':')  # rem_address: little-endian hex IPv4 ':' hex port
      if int(port, 16) == BGM1_PORT and socket.inet_ntoa(struct.pack('<I', int(addr, 16))) == ip:
        return True
    except (ValueError, struct.error):
      continue
  return False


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

  def do_GET(self):
    if self.path == '/':
      data = {'service': 'phone-inference-link', 'device': socket.gethostname()}
    elif self.path == '/telemetry':
      now = time.monotonic()
      data = telemetry(self.server.samples.snapshot(now), now, is_bgm1_peer(self.client_address[0]), socket.gethostname())
    else:
      self.send_error(404)
      return
    body = json.dumps(data).encode()
    self.send_response(200)
    self.send_header('Content-Type', 'application/json')
    self.send_header('Cache-Control', 'no-store')
    self.send_header('Content-Length', str(len(body)))
    self.end_headers()
    self.wfile.write(body)

  def log_message(self, fmt, *args):
    pass


class PhoneLinkServer(ThreadingHTTPServer):
  daemon_threads = True
  allow_reuse_address = True


def make_server(samples: SampleBuffer, host: str = '0.0.0.0', port: int = HTTP_PORT) -> ThreadingHTTPServer:
  server = PhoneLinkServer((host, port), Handler)
  server.samples = samples
  return server


def sample_loop(samples: SampleBuffer) -> None:
  sm = messaging.SubMaster(['modelDataV2SP'], poll='modelDataV2SP')
  while True:
    sm.update(1000)  # wakes on each modelDataV2SP (20 Hz) instead of spinning
    if sm.updated['modelDataV2SP'] and sm.valid['modelDataV2SP']:
      samples.add(sm.logMonoTime['modelDataV2SP'] / 1e9, str(sm['modelDataV2SP'].bigSource), time.monotonic())


def main():
  samples = SampleBuffer()
  with make_server(samples) as server:
    # HTTP in its own thread; sampling stays in the main thread so a crash exits the process (restart_if_crash)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    publisher = subprocess.Popen(['avahi-publish-service', f'LanLink-{socket.gethostname()}', '_lanlink._tcp', str(HTTP_PORT),
                                  f'version={get_version()}', f'device={HARDWARE.get_device_type()}'],
                                 preexec_fn=lambda: ctypes.CDLL(None).prctl(1, signal.SIGTERM))
    for sig in (signal.SIGINT, signal.SIGTERM):
      signal.signal(sig, lambda *_: sys.exit(0))
    try:
      sample_loop(samples)
    finally:
      publisher.terminate()
      try:
        publisher.wait(timeout=3)
      except subprocess.TimeoutExpired:
        publisher.kill()
        publisher.wait(timeout=3)


if __name__ == '__main__':
  main()
