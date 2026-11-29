"""CLOCK_BOOTTIME: the clock of pandad can logMonoTime (nanos_since_boot()) and camerad timestamp_eof. Unlike
time.monotonic_ns (SubMaster) it keeps counting through suspend. macOS has no BOOTTIME (same as common/timing.h)."""
import time


def boottime_ns() -> int:
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME") else time.monotonic_ns()
