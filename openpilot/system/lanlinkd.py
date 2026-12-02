"""Advertise the C3 to phone inference apps and serve their discovery probe."""
import socket
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class LanLinkHandler(BaseHTTPRequestHandler):
  def do_GET(self):
    if self.path != "/":
      self.send_error(404)
      return
    body = b"C3 LANLink\n"
    self.send_response(200)
    self.send_header("Content-Type", "text/plain; charset=utf-8")
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    self.wfile.write(body)

  def log_message(self, format, *args):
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
