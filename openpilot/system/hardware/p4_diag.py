"""Receive-side diagnostics only. P4 milliseconds and C4 boot nanoseconds are separate clocks."""
import json
import socket
import struct
import time

ADDRESS = b"\0opc4.p4.radar.v1"
HEADER = struct.Struct("<QQ4s")
_writer = None
_drops = 0
MASK = 0xffffffff


def mirror(data, ip):
  global _writer, _drops
  try:
    stamp = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    if _writer is None:
      _writer = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK)
    _writer.sendto(HEADER.pack(stamp, _drops, socket.inet_aton(ip)) + data, ADDRESS)
  except (OSError, AttributeError, TypeError, ValueError, struct.error):
    _drops += 1


def brake_trace(radar, candidates, corner, center, hybrid, target, model_ns):
  """Mirror active candidates only. The first minimum wins ties, as in the planner."""
  if not (corner or center):
    return
  try:
    first = len(candidates) - int(corner) - int(center)
    names = (["corner"] if corner else []) + (["center"] if center else [])
    winner = min(range(len(candidates)), key=lambda i: candidates[i][0])
    reason = "hybrid_override" if hybrid else ("other" if winner < first else names[winner-first])
    trace = {"model_ns": int(model_ns), "front_frames": radar.front_frame,
             "corner_min_cm": radar.front_corner_min_cm, "center_min_cm": radar.front_center_min_cm,
             "confirm": radar._center_close_frames, "selected": reason, "plan_a": float(target),
             "requests": {name: float(candidates[first+i][0]) for i, name in enumerate(names)}}
    if center:
      # The center candidate is appended last. Compare at arbitration only,
      # not as a prediction of actuator response or closed-loop vehicle motion.
      trace["shadow_center_confirmed"] = radar.shadow_center_confirmed
      trace["shadow_near_pair"] = radar.shadow_near_pair
      if reason == "center" and not (radar.shadow_center_confirmed and radar.shadow_near_pair) and len(candidates) > 1:
        trace["shadow_min_a"] = float(min(c[0] for c in candidates[:-1]))
    mirror(json.dumps(trace, allow_nan=False, separators=(",", ":")).encode(), "0.0.0.0")
  except (TypeError, AttributeError, ValueError, IndexError, OverflowError):
    pass


def launch_trace(model_ns, radar, p4_ok, blocked, valid, signal, single, source, mpc_a, mpc_stop, model_a, launch, relax,
                 *, green=False, model_stop=False, sid=0, reason=None, wait_s=0., trend=False):
  """Record simultaneous gates, without treating any one as the sole cause."""
  try:
    trace = dict(model_ns=int(model_ns), front_frames=radar.front_frame, p4_ok=bool(p4_ok),
                 blocked=bool(blocked), sensors_ok=bool(valid), signal=bool(signal), single=bool(single),
                 source=str(source), mpc_a=float(mpc_a), mpc_stop=bool(mpc_stop), model_a=float(model_a),
                 launch=bool(launch), relax=bool(relax), green=bool(green), model_stop=bool(model_stop),
                 sid=int(sid), green_block=reason, wait_s=round(wait_s, 3), trend=bool(trend))
    mirror(json.dumps({"launch": trace}, allow_nan=False, separators=(",", ":")).encode(), "0.0.0.0")
  except (TypeError, AttributeError, ValueError, OverflowError):
    pass


def context(sm):
  if sm is None:
    return {}
  sm.update(0)
  lead = sm["radarState"].leadOne
  return {"times_ns": dict(sm.logMonoTime), "valid": dict(sm.valid), "v_ego": sm["carState"].vEgo,
          "model_accel": sm["modelV2"].action.desiredAcceleration, "lead": lead.present,
          "d_rel": lead.dRel, "v_rel": lead.vRel}


class Tracker:
  def __init__(self):
    self.prev = self.rx = None
    self.gaps = self.longest = self.runs = 0
    self.deadlines = {}
    self.frames = {}

  def expire(self, now):
    events = []
    for key, deadline in self.deadlines.items():
      if deadline is not None and now > deadline:
        events.append({"event": key + "_expired", "at_ns": deadline})
        self.deadlines[key] = None
    return events

  def packet(self, buf, sm=None):
    now, drops, addr = HEADER.unpack_from(buf)
    d = json.loads(buf[HEADER.size:])
    # This local-only tag cannot pass the wlan1 sender filter.
    if addr == bytes(4) and isinstance(d, dict) and "requests" in d:
      return [{"event": "p4_brake", "at_ns": now, "brake": d}]
    if addr == bytes(4) and isinstance(d, dict) and "launch" in d:
      return [{"event": "p4_launch", "at_ns": now, "launch": d["launch"]}]
    if not isinstance(d, dict) or d.get("ok") is not True:
      raise ValueError("invalid radar payload")
    for k in ("seq", "ms", "front_frames", "rear_frames", "front_age_ms", "rear_age_ms"):
      if type(d.get(k)) is not int or not 0 <= d[k] <= MASK:
        raise ValueError(k)
    tx = d.get("tx_ms", d["ms"])
    if type(tx) is not int or not 0 <= tx <= MASK:
      raise ValueError("tx_ms")
    for side in ("front", "rear"):
      raw = d.get(side+"_raw", d.get(side))
      if not isinstance(raw, list) or len(raw) != 6 or any(type(v) is not int for v in raw):
        raise ValueError(side)
      d[side+"_valid"] = [1 <= v <= 500 for v in raw]
    events = self.expire(now)
    prev = self.prev
    if prev and d.get("boot") != prev.get("boot"):
      events.append({"event": "p4_restart", "at_ns": now})
      self.frames.clear()
      self.deadlines.clear()
      prev = None
    delta = (d["seq"] - prev["seq"]) & MASK if prev else 1
    advance = 0 < delta < 2**31
    gap = delta - 1 if advance else 0
    self.gaps += gap
    self.runs += int(gap > 0)
    self.longest = max(self.longest, gap)
    dt = (tx - prev.get("tx_ms", prev["ms"])) & MASK if prev else 0
    row = {"rx_ns": now, "ip": socket.inet_ntoa(addr), "ipc_drops": drops, "radar": d,
           "interval_ms": (now-self.rx)/1e6 if self.rx else None, "gap": gap, "missing_total": self.gaps,
           "gap_runs": self.runs, "max_gap": self.longest, "duplicate_or_late": not advance,
           "send_hz": round(1000*delta/dt, 3) if advance and 0 < dt < 2**31 else None, "op": context(sm)}
    self.rx = now
    if advance:
      self.prev = d
      for side in ("udp", "front", "rear"):
        deadline = now + 500_000_000
        if side != "udp":
          frame = d[side+"_frames"]
          age = ((tx-d[side+"_ms"]) & MASK) if type(d.get(side+"_ms")) is int else d[side+"_age_ms"]
          if self.frames.get(side) == frame:
            continue
          self.frames[side] = frame
          deadline = now + (600-age)*1_000_000 if frame else now-1
        if deadline >= now and side in self.deadlines and self.deadlines[side] is None:
          events.append({"event": side+"_recovered", "at_ns": now})
        if deadline < now:
          if side not in self.deadlines or self.deadlines[side] is not None:
            events.append({"event": side+"_expired", "at_ns": now})
          deadline = None
        self.deadlines[side] = deadline
    row["fresh"] = {k: v is not None for k, v in self.deadlines.items()}
    return events + [row]
