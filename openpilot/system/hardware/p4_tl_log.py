"""Passive traffic-light shadow for the P4 logger. Reads only; never publishes or commands.

Taps the panda `can` messages the logger already reads (0x25D, bus 2) and carState motion, runs
tesla_tl_shadow, and returns JSON rows: one compact row per 0x25D frame and one summary per stop session.
Times are logMonoTime seconds (CLOCK_MONOTONIC), like the rlog.
"""
from collections import deque

from openpilot.selfdrive.controls.lib.tesla_tl_shadow import TRAFFIC_CONTROL_ADDRESS, TrafficShadow, decode_25d

TL_BUS = 2
ACTUATOR_DELAY_S = 0.15   # CarParams.longitudinalActuatorDelay on this car (routes 000000cf..d2)
BRAKE = 2.8               # strongest TLSSC brake (level 2 a_min) used for the stop-margin model
JERK = 2.8
MOTION_GAP_S = 1.0        # no fresh carState this long -> drop the shadow state (new drive / logger stall)
MAX_PENDING = 64


class TrafficLog:
  def __init__(self):
    self.pending = deque(maxlen=MAX_PENDING)
    self.shadow = None
    self.motion_t = None
    self.reported = 0  # sessions of the current shadow already written

  def _unreported(self):
    rows = [{"tl_session": x} for x in self.shadow.finish()[self.reported:]] if self.shadow is not None else []
    self.reported = 0
    return rows

  def tap(self, read):
    """Wrap the logger's CAN read so 0x25D frames are copied here before the caller consumes the message."""
    def wrapped():
      msg = read()
      if msg is not None and msg.valid:
        for f in msg.can:
          if f.address == TRAFFIC_CONTROL_ADDRESS and f.src == TL_BUS:
            self.pending.append((msg.logMonoTime * 1e-9, bytes(f.dat)))
      return msg
    return wrapped

  def _restart(self):
    rows = self._unreported()
    self.shadow = TrafficShadow(brake=BRAKE, jerk=JERK, delay=ACTUATOR_DELAY_S)
    self.motion_t = None
    return rows

  def step(self, motion):
    """motion: (t, vEgo, aEgo) of the newest valid carState, or None. Returns rows to log."""
    if motion is None:
      self.pending.clear()  # frames without motion cannot be placed on the road
      return []
    rows = []
    t, v, a = motion
    if self.shadow is None or (self.motion_t is not None and t - self.motion_t > MOTION_GAP_S):
      rows += self._restart()
    if self.motion_t is None or t > self.motion_t:
      self.shadow.motion(t, v, a)
      self.motion_t = t
    while self.pending:
      ft, payload = self.pending.popleft()
      fields = decode_25d(payload)
      if fields is None or ft < self.motion_t - MOTION_GAP_S:
        continue
      before = len(self.shadow.closed)
      r = self.shadow.frame(max(ft, self.motion_t), fields)
      rows.append({"tl": {k: r[k] for k in ("t", "light", "raw", "fused", "event", "session", "margin_m")},
                   "tl_fields": {k: fields[k] for k in ("sm", "source", "ctype", "continuation", "v_light", "v_line")}})
      rows += [{"tl_session": x.summary()} for x in self.shadow.closed[before:]]
      self.reported = len(self.shadow.closed)
    return rows

  def close(self):
    rows = self._unreported()
    self.shadow = None
    return rows
