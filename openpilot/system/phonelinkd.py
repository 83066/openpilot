import ctypes
import json
import signal
import socket
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

import openpilot.cereal.messaging as messaging
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from openpilot.common.hardware import HARDWARE
from openpilot.common.version import get_version


class Handler(BaseHTTPRequestHandler):
  def do_GET(self):
    if self.path == '/':
      data = {'service': 'phone-inference-link', 'device': socket.gethostname()}
    elif self.path == '/telemetry':
      now = time.clock_gettime(time.CLOCK_BOOTTIME)
      samples = tuple((t, source) for t, source in self.server.samples if now - t < 10)
      age = (now - samples[-1][0]) * 1000 if samples else None
      peers = [line.split() for line in Path('/proc/net/tcp').read_text().splitlines()[1:]]
      peer = any(fields[3] == '01' and fields[2].endswith(':1B9E') and
                 socket.inet_ntoa(bytes.fromhex(fields[2].split(':')[0])[::-1]) == self.client_address[0] for fields in peers)
      adopted = sum(source == 'big' for _, source in samples)
      data = {'schema': 'phone-adoption-v1', 'device': socket.gethostname(), 'window_s': 10,
              'sample_count': len(samples), 'adopted_count': adopted, 'age_ms': age, 'peer_match': peer,
              'adoption_pct': adopted * 100 / len(samples) if peer and samples and 0 <= age < 1500 else None}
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

  def log_message(self, format, *args):
    pass


def main():
  with ThreadingHTTPServer(('0.0.0.0', 8088), Handler) as server:
    server.samples = ()
    server.timeout = 0.02
    sm = messaging.SubMaster(['modelDataV2SP'])
    samples = deque(maxlen=1000)
    publisher = subprocess.Popen(['avahi-publish-service', f'LanLink-{socket.gethostname()}', '_lanlink._tcp', '8088',
                                  f'version={get_version()}', f'device={HARDWARE.get_device_type()}'],
                                 preexec_fn=lambda: ctypes.CDLL(None).prctl(1, signal.SIGTERM))
    for sig in (signal.SIGINT, signal.SIGTERM):
      signal.signal(sig, lambda *_: sys.exit(0))
    try:
      while True:
        sm.update(0)
        now = time.clock_gettime(time.CLOCK_BOOTTIME)
        if sm.updated['modelDataV2SP'] and sm.valid['modelDataV2SP']:
          captured = sm.logMonoTime['modelDataV2SP'] / 1e9
          if 0 <= now - captured < 1.5:
            if samples and captured - samples[-1][0] > 1.5:
              samples.clear()
            samples.append((captured, str(sm['modelDataV2SP'].bigSource)))
        while samples and now - samples[0][0] >= 10:
          samples.popleft()
        server.samples = tuple(samples)
        server.handle_request()
    finally:
      publisher.terminate()
      publisher.wait()


if __name__ == '__main__':
  main()
