"""Offline TLSSC-only plant. No CAN, publisher, or actuator interfaces."""
from collections import deque


def approach(controller, sm, speed, distance, *, delay_ticks, period, soften=False):
  """20 Hz planner, zero-order held CAN, pure actuator dead time. Flat road, no drag."""
  dt = .05
  pending = deque([0.] * delay_ticks)
  prev = applied = peak = 0.
  for tick in range(600):
    t = 100. + dt*tick
    if tick % period == 0:
      data = dict(ts=t, sm=2, ctype=3, vL=1, light=1, dist=max(0, round(distance)))
    command, _ = controller.update(sm, speed, prev, False, now=t, tlssc_data=data)
    command = min(0., command)
    # Experimental end-of-stop ramp, evaluated only in this simulated plant.
    if soften and speed < 1. and data["dist"] >= 2 and command < prev:
      command = max(command, prev-2.*dt)
    pending.append(command)
    prev = command
    a = pending.popleft()
    if speed < 3.:
      peak = max(peak, abs(a-applied)/dt)
    applied = a
    step = min(dt, speed/-a) if a < 0 else dt
    distance -= speed*step + .5*a*step**2
    speed = max(0., speed+a*dt)
    if speed == 0:
      return distance, peak
  raise AssertionError("no standstill within 30 s")
