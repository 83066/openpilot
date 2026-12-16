"""Read-only P4 diagnostics. All thresholds are screening criteria, never actuator limits."""
from collections import deque
import math

from openpilot.system.hardware.p4_observations import SecondTrend, proximity

MS = 1_000_000
TTL = {"carState": 100, "modelV2": 150, "radarState": 150, "0x239": 250, "0x247": 250,
       "0x24a": 250, "0x399": 700, "0x389": 750, "0x238": 1000, "0x5d9": 1000,
       "0x309": 1500, "0x2f8": 1500}


def sample(key, msg):
  if key == "carState":
    return [msg.vEgo, msg.leftBlindspot, msg.rightBlindspot, msg.steeringPressed, msg.leftBlinker or msg.rightBlinker]
  if key == "radarState":
    return [msg.leadOne.dRel if msg.leadOne.present else None, msg.leadTwo.dRel if msg.leadTwo.present else None,
            msg.leadOne.vRel, msg.leadOne.yRel]
  if len(msg.laneLines) < 4 or len(msg.roadEdges) < 2 or len(msg.laneLineProbs) < 4 or len(msg.roadEdgeStds) < 2:
    return None
  lines = [msg.laneLines[1], msg.laneLines[2], msg.roadEdges[0], msg.roadEdges[1]]
  if any(not len(line.y) for line in lines):
    return None
  return [*(line.y[0] for line in lines), msg.laneLineProbs[1], msg.laneLineProbs[2],
          msg.roadEdgeStds[0], msg.roadEdgeStds[1], str(msg.meta.laneChangeState)]


def vision_check(front, cs, model):
  if not front or not cs or not 2 <= cs[0]*3.6 < 30:
    return "none"
  if min(front[0], front[5]) > 80 or max(front[0], front[5]) < 150:
    return "none"
  side = int(front[0] <= 80)  # Existing P4 convention: index zero is front left.
  if cs[3] or cs[4] or (model and model[8] != "off"):
    return "driver_or_lane_change"
  if cs[1+side]:
    return "blindspot"
  if not model:
    return "unknown"
  sign = 1 if side else -1
  lane = model[side]*sign if model[4+side] >= .7 else None
  edge = model[2+side]*sign if 0 <= model[6+side] < 1 else None
  if any(v is not None and v < 1.38 for v in (lane, edge)):
    return "conflict"
  # The near sample alone cannot establish a safe swept path.
  return "unknown" if edge is None or lane is None else "no_near_conflict"


class Shadow:
  def __init__(self):
    self.history = {k: deque(maxlen=24) for k in TTL}
    self.last = self.rear_since = self.boot = self.peer = None
    self.trend = SecondTrend()
    self.prev_front = self.last_near = None

  def add(self, key, t, value):
    q = self.history[key]
    if q and t <= q[-1][0]:
      return
    if isinstance(value, list) and any(isinstance(v, float) and not math.isfinite(v) for v in value):
      value = None
    q.append((t, value))

  def update(self, sm):
    if sm is not None:
      for k in ("carState", "modelV2", "radarState"):
        if sm.updated[k]:
          self.add(k, sm.logMonoTime[k], sample(k, sm[k]) if sm.valid[k] else None)

  def reset_ch(self):
    self.trend = SecondTrend()
    for k in TTL:
      if k.startswith("0x"):
        self.history[k].clear()

  def chassis(self, t, frames):
    for f in frames:
      if "boot" in f:
        self.reset_ch()
      k = f.get("id")
      if k not in TTL or (k == "0x5d9" and f.get("mux", f.get("values", {}).get("mux")) != 4):
        continue
      value = None if "error" in f else f.get("values")
      self.add(k, t, value)
      if k == "0x5d9":
        self.trend.observe(t, value or {})

  def at(self, key, t):
    for stamp, value in reversed(self.history[key]):
      if stamp <= t:
        if value is not None and t-stamp <= TTL[key]*MS:
          return value, round((t-stamp)/MS, 2)
        break
    return None, None

  def evaluate(self, row):
    t, r = row["rx_ns"], row["radar"]
    if row["duplicate_or_late"] or (self.last and t <= self.last[0]):
      return {"status": "late"}
    if self.last and (self.boot != r.get("boot") or self.peer != row["ip"]):
      self.reset_ch()
      self.last = self.rear_since = None
    self.boot, self.peer = r.get("boot"), row["ip"]
    data = {k: self.at(k, t) for k in TTL}
    ages = {k: age for k, (_, age) in data.items() if age is not None}
    def ch(k):
      return data[k][0] or {}
    cs, m, op = (data[k][0] for k in ("carState", "modelV2", "radarState"))
    def probes(side):
      values = r.get(side+"_raw", [])
      if (row["fresh"].get("udp") and row["fresh"].get(side) and len(values) == 6 and
          all(type(v) is int and 1 <= v <= 500 for v in values) and all(r[side+"_valid"])):
        return values
      return None
    f, b = probes("front"), probes("rear")
    frames = (r["front_frames"], r["rear_frames"])
    continuous = (self.last and not row["gap"] and t-self.last[0] <= 220*MS and
                  all(0 < (a-z) % 2**32 < 2**31 for a,z in zip(frames,self.last[1])))
    space = "unknown"
    if cs and f and b:
      if 2 <= cs[0]*3.6 < 25:
        space = ("both" if min(f) <= 100 else "rear_only") if min(b) <= 100 else ("front_only" if min(f) <= 100 else "neither")
      else:
        space = "outside_speed"
    if space != "rear_only":
      self.rear_since = None
    elif self.rear_since is None or not continuous:
      self.rear_since = t
    near = proximity(f, b, self.prev_front, continuous)
    self.prev_front = f
    if not continuous or space in ("unknown", "outside_speed"):
      self.last_near = None
    if space in ("both", "front_only"):
      self.last_near = t
    near["after_front"] = bool(space == "rear_only" and self.last_near and t-self.last_near <= 3000*MS)
    self.last = (t, frames)
    lanes = ch("0x239")
    width = None
    if lanes.get("DAS_leftLaneExists") and lanes.get("DAS_rightLaneExists") and lanes.get("DAS_virtualLaneViewRange", 0) >= 15:
      width = lanes.get("DAS_virtualLaneWidth")
    visual = m[1]-m[0] if m and min(m[4:6]) >= .7 and m[0] < 0 < m[1] else None
    diff = round(width-visual, 3) if width and visual else None
    targets = ch("0x5d9")
    one, two = (targets.get(k) or None for k in ("leadTargetDx", "secondLeadTargetDx"))
    diff1 = round(one-op[0], 3) if op and one and op[0] else None
    second = "unknown"
    if one and two:
      if two <= one:
        second = "order_conflict"
      elif op and op[0] and op[1]:
        second = "op_near_first" if abs(op[1]-op[0]) <= 1 else "identity_unverified"
      else:
        second = "unmatched"
    road = ch("0x238")
    road_class = road.get("UI_roadClass") if road.get("UI_gpsRoadMatch") else None
    behavior = ch("0x24a").get("DAS_behaviorType")
    alc = ch("0x247").get("laneChangeState")
    auto = ch("0x399").get("DAS_autoLaneChangeState")
    pair = "unknown"
    if alc is not None and auto is not None and cs and m:
      pair = "op_changing" if m[8] != "off" else ("signalled" if cs[4] else "op_idle")
    # tesla_can.dbc 921 and tesla_modely_hw4_perception.dbc 568.
    # Keep 0x247 as an observed code until its platform-specific enum is known.
    road_type = "unknown"
    if road_class in range(1, 7):
      road_type = "controlled_access" if road.get("UI_controlledAccess") else f"class_{road_class}"
    change_check = "unknown"
    if pair != "unknown" and auto != 31:
      op_active = m[8] in ("laneChangeStarting", "laneChangeFinishing")
      active = auto in (9, 10)
      if active and behavior in (2, 3) and (auto == 9) != (behavior == 2):
        change_check = "oem_direction_disagreement"
      elif active != op_active:
        change_check = "oem_only" if active else "op_only"
      else:
        change_check = "both_active" if active else "neither_active"
    direction = vision_check(f, cs, m)
    # Unknown, insufficient room or a near rear return must not imply clearance.
    gate = "not_requested" if direction == "none" else "hold"
    if direction == "no_near_conflict" and b and min(b) > 100 and continuous:
      gate = "review"
    return {"near": near, "direction_gate": gate, "trend": self.trend.at(t, diff1),
            "status": "shadow", "age_ms": ages, "space": space,
            "rear_only_ms": (t-self.rear_since)//MS if self.rear_since is not None else 0,
            "direction": direction, "lane_delta_m": diff,
            "lane_check": "unknown" if diff is None else ("disagree" if abs(diff) > .5 else "within_0.5"),
            "first_delta_m": diff1, "second": second, "second_ch_m": two,
            "road_type": road_type, "road_class": road_class, "controlled_access": road.get("UI_controlledAccess") if road_class is not None else None,
            "gps_accuracy": ch("0x309").get("accuracy"), "gps_speed": ch("0x2f8").get("UI_gpsVehicleSpeed"),
            "change_check": change_check, "change_pair": pair, "change": [alc, auto,
                       behavior, m[8] if m else None, cs[4] if cs else None],
            "offset": ch("0x389").get("DAS_ppOffsetDesiredRamp")}
