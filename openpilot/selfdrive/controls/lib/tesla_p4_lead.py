"""Tesla's own lead target (0x5D9 mux 4, DAS car log), relayed from the P4 chassis stream for the traffic-light launch.

0x5D9 exists only on the chassis bus the P4 taps, so p4_ch_logger publishes it here (as it does the map speed limit).
It is used for one thing: holding back the traffic-light green launch assist while the car right ahead has not moved
yet (a queue at the light). It never brakes and never feeds the MPC, so a phantom target can at worst delay that
assist; the driver model, MPC and cruise keep their own launch.

Real queue stop (d2, 2026-12-14): a stopped car read 3.81-3.88 m with vxRel 0.0 for 40 s, then 4.12 m and 7.94 m with
vxRel +0.8 m/s as it pulled away, before our own speed rose. Mux 4 repeats at ~1 Hz.
File format: "<dx m> <vxRel m/s> <CLOCK_BOOTTIME ns>"; dx 0 means Tesla reports no lead target.
"""
import os
import time

PATH = "/dev/shm/p4_lead_5d9"
CAR_LOG_ID = "0x5d9"
LEAD_MUX = 4
MAX_AGE_NS = 2_500_000_000  # ~1 Hz mux: survive one missed report


def clock_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME") else time.monotonic_ns()


class Writer:
  def __init__(self, path: str = PATH):
    self.path = path

  def observe(self, frames, now_ns):
    for frame in frames:
      values = frame.get("values") if isinstance(frame, dict) else None
      if frame.get("id") != CAR_LOG_ID or frame.get("mux") != LEAD_MUX or not values:
        continue
      dx, vx = values.get("leadTargetDx"), values.get("leadTargetVxRel")
      if isinstance(dx, (int, float)) and isinstance(vx, (int, float)):
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
          f.write(f"{dx:g} {vx:g} {now_ns}\n")
        os.replace(tmp, self.path)

  def clear(self):
    try:
      os.unlink(self.path)
    except OSError:
      pass


class Reader:
  """Cheap at 20 Hz: re-reads the file at most every poll_ns. get() -> (dx, vx_rel) of a fresh target, or None."""
  def __init__(self, path: str = PATH, poll_ns: int = 250_000_000):
    self.path, self.poll_ns = path, poll_ns
    self.next_poll = 0
    self.value, self.stamp = None, 0

  def get(self, now_ns: int | None = None):
    now_ns = clock_ns() if now_ns is None else now_ns
    if now_ns >= self.next_poll:
      self.next_poll = now_ns + self.poll_ns
      try:
        with open(self.path, encoding="utf-8") as f:
          dx, vx, stamp = f.read().split()
        self.value, self.stamp = (float(dx), float(vx)), int(stamp)
      except (OSError, ValueError):
        self.value, self.stamp = None, 0
    if self.value is None or self.value[0] <= 0.0 or not 0 <= now_ns - self.stamp <= MAX_AGE_NS:
      return None
    return self.value
