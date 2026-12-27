"""Separate a plausible boot date from a clock synchronized this boot."""
import datetime
import os
from pathlib import Path
import subprocess
import time

from openpilot.common.time_helpers import MAX_DATE, min_date, system_time_valid

NTP = Path("/run/systemd/timesync/synchronized")
GPS = Path("/dev/shm/op-gps-clock")
FLOOR = Path("/data/op-last-sync")
FALLBACK = Path("/run/systemd/timesyncd.conf.d/90-op-fallback.conf")


def trusted():
  return system_time_valid() and (NTP.exists() or GPS.exists())


def read_floor():
  try:
    stamp = int(FLOOR.read_text())
    date = datetime.datetime.fromtimestamp(stamp, datetime.UTC).replace(tzinfo=None)
    if min_date() < date < MAX_DATE:
      return date
  except (OSError, ValueError, OverflowError):
    pass
  return None


def remember():
  tmp = FLOOR.with_suffix(".tmp")
  tmp.write_text(str(int(time.time())))
  os.replace(tmp, FLOOR)


def retry_ntp(systemd=Path("/run/systemd/system")):
  # Runtime only. Retain distribution defaults and let timesyncd handle
  # packet validation, server rotation, backoff and network changes.
  if FALLBACK.exists() or NTP.exists() or not systemd.exists():
    return
  config = b"[Time]\nNTP=ntp.aliyun.com ntp.tencent.com ntp.ntsc.ac.cn\n"
  # AGNOS runs timed as comma. Use fixed arguments and never prompt or run a shell.
  subprocess.run(["sudo", "-n", "/usr/bin/install", "-D", "-m", "0644", "/dev/stdin", str(FALLBACK)],
                 input=config, timeout=3, check=True)
  if not NTP.exists():
    subprocess.run(["sudo", "-n", "/usr/bin/systemctl", "--no-block", "try-restart", "systemd-timesyncd.service"], timeout=3, check=True)


class FixClock:
  def __init__(self):
    self.previous = None

  def observe(self, gps, stamp, now, valid):
    if not valid or not gps.hasFix or not 0 <= now - stamp <= 2:
      self.previous = None
      return None
    try:
      date = datetime.datetime.fromtimestamp(gps.unixTimestampMillis / 1000., datetime.UTC).replace(tzinfo=None)
    except (OSError, ValueError, OverflowError):
      self.previous = None
      return None
    if not min_date() < date < MAX_DATE:
      self.previous = None
      return None
    prev = self.previous
    self.previous = stamp, date
    if prev:
      dt = stamp - prev[0]
      elapsed = (date - prev[1]).total_seconds()
      if 0 < dt <= 2 and elapsed > 0 and abs(elapsed - dt) < .25:
        return date
    return None
