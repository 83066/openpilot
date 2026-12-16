"""Source-frame checks and an offline TLSSC stopping envelope. No vehicle IO."""
import json
import math

TLSSC_SHM_PATH = "/dev/shm/tesla_tlssc.json"

SHM_STALE_S = 1.10
CONFIRM_RED_S = 0.25
A_TLSSC_URGENT_MIN = -2.6
J_TLSSC_URGENT_FALLBACK = 2.5
STOP_BUFFER_M = 2.5


class SignalHistory:
  """0x25D has no lane or arrow identity. Flag possible switches, never infer priority."""
  def __init__(self):
    self.ts = self.changed = self.conflict_until = -10.
    self.color = 0
    self.distance = None
    self.reason = None

  def observe(self, ts, color, distance):
    if ts < self.ts:
      self.reason = "out_of_order"
      self.conflict_until = max(self.conflict_until, self.ts + 1.)
    elif ts > self.ts and color in (1, 2):
      if ts - self.ts > SHM_STALE_S:
        self.color = 0
      if self.color and (distance - self.distance >= 4 or
                         (color != self.color and self.color == 2 and ts - self.changed <= 4.)):
        self.reason = "distance_jump" if distance - self.distance >= 4 else "green_reversed"
        self.conflict_until = ts + 3.
      if color != self.color:
        self.changed = ts
      self.color, self.ts, self.distance = color, ts, distance
    if ts >= self.conflict_until:
      self.reason = None
    return self.reason


def stop_envelope(speed, distance, age, profile):
  """First red, coast through age + confirmation, ramp from zero to strongest TLSSC brake.
  Flat road, no actuator lag. A positive margin is not proof the actual planner will stop.
  """
  b = max(-profile["a_min"], -A_TLSSC_URGENT_MIN)
  j = max(profile["j_urgent"], J_TLSSC_URGENT_FALLBACK)
  ramp = min(b / j, math.sqrt(2 * speed / j))
  remaining = max(0., speed - j * ramp**2 / 2)
  need = speed * (age + CONFIRM_RED_S + ramp) - j * ramp**3 / 6 + remaining**2 / (2 * b)
  margin = distance - need
  return {"need_m": round(need, 3), "margin_m": round(margin, 3),
          "risk": "line" if margin < 0 else "buffer" if margin < STOP_BUFFER_M else "within_envelope"}


def read_tlssc_shm(path: str = TLSSC_SHM_PATH) -> dict | None:
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    return data if isinstance(data, dict) else None
  except (OSError, ValueError):
    return None
