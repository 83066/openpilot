#!/usr/bin/env python3
import datetime
import subprocess
import time
from typing import NoReturn

import openpilot.cereal.messaging as messaging
from openpilot.system import clock_guard as guard
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.gps import get_gps_location_service


def set_time(new_time):
  diff = datetime.datetime.now(datetime.UTC).replace(tzinfo=None) - new_time
  if abs(diff) < datetime.timedelta(seconds=10):
    cloudlog.debug(f"Time diff too small: {diff}")
    return

  cloudlog.debug(f"Setting time to {new_time}")
  try:
    subprocess.run(["sudo", "-n", "/usr/bin/date", "-u", "-s", str(new_time)], check=True, timeout=3)
  except (OSError, subprocess.SubprocessError):
    cloudlog.exception("timed.failed_setting_time")


def main() -> NoReturn:
  """
    timed has two responsibilities:
    - getting the current time from GPS
    - publishing the time in the logs

    AGNOS will also use NTP to update the time.
  """

  params = Params()
  gps_location_service = get_gps_location_service(params)

  pm = messaging.PubMaster(['clocks'])
  sm = messaging.SubMaster([gps_location_service])
  floor = guard.read_floor()
  if floor and not guard.trusted() and datetime.datetime.now(datetime.UTC).replace(tzinfo=None) < floor:
    set_time(floor)  # lower bound only, never feed this estimate to the GPS
  fixes = guard.FixClock()
  retry = time.monotonic() + 90
  save = check = 0.
  while True:
    sm.update(1000)

    msg = messaging.new_message('clocks')
    now = time.monotonic()
    msg.valid = guard.trusted()
    try:
      if msg.valid and now >= save:
        save = now + 300
        guard.remember()
      elif not msg.valid and now >= retry:
        retry = now + 600
        guard.retry_ntp()
    except (OSError, subprocess.SubprocessError):
      cloudlog.exception("timed.clock_maintenance")
    msg.clocks.wallTimeNanos = time.time_ns()
    pm.send('clocks', msg)

    if not sm.updated[gps_location_service]:
      continue
    gps_time = fixes.observe(sm[gps_location_service], sm.logMonoTime[gps_location_service] / 1e9,
                             now, sm.valid[gps_location_service])
    if gps_time is None or now < check:
      continue
    check = now + 10
    if guard.NTP.exists():
      if abs(gps_time.replace(tzinfo=datetime.UTC).timestamp() - time.time()) > 10:
        cloudlog.warning("GPS time disagrees with synchronized network clock")
      continue
    if floor and gps_time < floor - datetime.timedelta(seconds=10):
      cloudlog.warning("GPS time predates last trusted clock")
      continue
    set_time(gps_time)
    if abs(gps_time.replace(tzinfo=datetime.UTC).timestamp() - time.time()) < 10:
      try:
        guard.GPS.touch()
        guard.remember()
        save = now + 300
      except OSError:
        cloudlog.exception("timed.gps_clock_marker")


if __name__ == "__main__":
  main()
