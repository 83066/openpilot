"""Advertise the C3 to phone inference apps and serve their discovery probe."""

import hashlib
import json
import secrets
import threading
import time
import socket
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from jeepney.wrappers import DBusErrorResponse
from openpilot.common.params import Params


challenges = {}
challenge_lock = threading.Lock()
settings_lock = threading.Lock()


class LanLinkHandler(BaseHTTPRequestHandler):
  timeout = 8

  def do_GET(self):
    if self.path == "/settings/challenge":
      nonce = secrets.token_bytes(12)
      with challenge_lock:
        now = time.monotonic()
        for addr in [k for k, (_, expiry) in challenges.items() if expiry < now]:
          del challenges[addr]
        challenges[self.client_address[0]] = (nonce, now + 15)
      self.respond(nonce)
      return
    if self.path != "/":
      self.send_error(404)
      return
    self.respond(b"C3 LANLink\n")

  def do_POST(self):
    if self.path != "/settings":
      self.send_error(404)
      return
    with challenge_lock:
      challenge = challenges.pop(self.client_address[0], None)
    token = Params().get("XlinkCompanionToken")
    if not token or not challenge or time.monotonic() > challenge[1]:
      self.send_error(403)
      return
    nonce = challenge[0]
    cipher = AESGCM(hashlib.sha256(("xlink-lanlink-v1:" + token).encode()).digest())
    try:
      size = int(self.headers.get("Content-Length", "0"))
      if not 28 <= size <= 8192:
        self.send_error(400)
        return
      packet = self.rfile.read(size)
      body = cipher.decrypt(packet[:12], packet[12:], b"request" + nonce)
    except (InvalidTag, ValueError):
      self.send_error(403)
      return
    try:
      with settings_lock:
        request = json.loads(body)
        if not isinstance(request, dict):
          raise ValueError("设置请求无效")
        from openpilot.system.lanlink_settings import settings

        result = settings(request)
    except (KeyError, ValueError, ArithmeticError, TypeError, OSError, subprocess.SubprocessError, DBusErrorResponse) as e:
      result = {"error": str(e)}
    reply_nonce = secrets.token_bytes(12)
    self.respond(reply_nonce + cipher.encrypt(reply_nonce, json.dumps(result).encode(), b"reply" + packet[:12]))

  def respond(self, body):
    self.send_response(200)
    self.send_header("Content-Type", "text/plain" if self.path == "/" else "application/octet-stream")
    self.send_header("Content-Length", str(len(body)))
    self.send_header("Cache-Control", "no-store")
    self.end_headers()
    self.wfile.write(body)

  def log_message(self, fmt, *args):
    pass


def main():
  name = socket.gethostname()
  with ThreadingHTTPServer(("", 8088), LanLinkHandler) as server:
    publish = subprocess.Popen(["avahi-publish-service", "LanLink-" + name, "_lanlink._tcp", "8088"])
    try:
      server.serve_forever()
    finally:
      publish.terminate()
      publish.wait()


if __name__ == "__main__":
  main()
