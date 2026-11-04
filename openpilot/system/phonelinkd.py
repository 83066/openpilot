import ctypes
import json
import signal
import socket
import subprocess
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from openpilot.common.hardware import HARDWARE
from openpilot.common.version import get_version


class Handler(BaseHTTPRequestHandler):
  def do_GET(self):
    if self.path != '/':
      self.send_error(404)
      return
    body = json.dumps({'service': 'phone-inference-link', 'device': socket.gethostname()}).encode()
    self.send_response(200)
    self.send_header('Content-Type', 'application/json')
    self.send_header('Content-Length', str(len(body)))
    self.end_headers()
    self.wfile.write(body)

  def log_message(self, format, *args):
    pass


def main():
  # shortcut: only the native phone's discovery probe is supported; add APIs when a real client needs them.
  with ThreadingHTTPServer(('0.0.0.0', 8088), Handler) as server:
    publisher = subprocess.Popen(['avahi-publish-service', f'LanLink-{socket.gethostname()}', '_lanlink._tcp', '8088',
                                  f'version={get_version()}', f'device={HARDWARE.get_device_type()}'],
                                 preexec_fn=lambda: ctypes.CDLL(None).prctl(1, signal.SIGTERM))
    for sig in (signal.SIGINT, signal.SIGTERM):
      signal.signal(sig, lambda *_: sys.exit(0))
    try:
      server.serve_forever()
    finally:
      publisher.terminate()
      publisher.wait()


if __name__ == '__main__':
  main()
