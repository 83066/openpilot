"""Read-only lane hypotheses. Lane numbers here are 1-based from the left of the same carriageway."""

import math
from collections import deque
from statistics import median

FORK_SELECTED = 2  # 0x239 DAS_{left,right}Fork; real HW4 reports 3 (SNA) when no fork is selected
EDGE_WINDOW = 7  # rolling median of SP road edges against single-frame jitter
LANE_OBSERVATION_TTL_NS = 2_000_000_000


class LaneTracker:
  def __init__(self):
    self.group = None
    self.last = None
    self.last_trusted = False  # last came from Tesla edges, the only lane, or calibrated map numbering
    self.cancelled = False

  def update(self, s):
    n = s["count"]
    # Ordinary roads have no digital-track group: a driver cancellation lasts only for this junction's link.
    group = (s["path"], s["group"], n) + ((s.get("segment"), s.get("link")) if s["group"] == -1 else ())
    if self.group != group:
      self.last = None
      self.cancelled = False
      self.group = group
    if s["cancel"]:
      self.cancelled = True
    if s.get("lost", s["uncertain"]):
      self.last = None
    lanes = set(range(1, n + 1))
    goals = set(s["goals"])
    source = "unanchored"
    left, right = s["left"], s["right"]
    if s["stable"] and left is not None and right is not None:
      if n > 1 and not left and not right:
        lanes.clear()
      else:
        lanes &= {1} if not left else set(range(2, n + 1))
        lanes &= {n} if not right else set(range(1, n))
      source = "tesla"
    map_trusted = bool(s.get("map_trusted"))
    if len(lanes) == 1 and s["stable"] and not s["uncertain"]:
      self.last, self.last_trusted = next(iter(lanes)), True
    elif s.get("map_candidates") and (overlap := lanes.intersection(s["map_candidates"])):
      lanes = overlap
      self.last = next(iter(lanes)) if len(lanes) == 1 else None
      self.last_trusted = map_trusted
      source = "map"
    elif s["lane"] in lanes:
      self.last, self.last_trusted = s["lane"], map_trusted
      lanes = {self.last}
      source = "map"
    elif self.last is not None:
      self.last += s["crossed"]
      if self.last in lanes:
        lanes = {self.last}
        # Tracking keeps the anchor's provenance: a lane counted from uncalibrated map numbering is still a map lane.
        source = "tracked" if self.last_trusted else "map"
      else:
        self.last = None
    if len(lanes) > 1 and s["edges"] and s["width"] and s["stable"]:
      dl, dr = s["edges"]
      w = s["width"]
      # Only narrow candidates when both edges independently agree with the known lane count.
      if 2.5 <= w <= 4.5 and all(math.isfinite(d) and d > 0 for d in (dl, dr)) and abs(dl + dr - n * w) <= 0.35 * w:
        left_idx, right_idx = dl / w + 0.5, n + 0.5 - dr / w
        if round(left_idx) == round(right_idx) and max(abs(left_idx - round(left_idx)), abs(right_idx - round(right_idx))) <= 0.30 and round(left_idx) in lanes:
          lanes = {round(left_idx)}
          source = "edges"
    actions = set()
    if goals and all(1 <= i <= n for i in goals):
      for lane in lanes:
        nearest = min(abs(i - lane) for i in goals)
        actions.update((i > lane) - (i < lane) for i in goals if abs(i - lane) == nearest)
    move = next(iter(actions)) if len(actions) == 1 else 0
    if not s["aligned"]:
      reason = "different link or lane count, or guide unavailable"
    elif self.cancelled:
      reason = "driver cancelled"
    elif s["uncertain"]:
      reason = "geometry uncertain or crossing in progress"
    elif not actions:
      reason = "insufficient lane evidence"
    elif len(actions) != 1:
      reason = "candidates disagree"
    elif not move:
      reason = "already recommended"
    elif not (s["left_open"] if move < 0 else s["right_open"]):
      reason = "side not confirmed clear"
    else:
      reason = "unanimous adjacent move"
    if reason != "unanimous adjacent move":
      move = 0
    return {
      "lanes": sorted(lanes),
      "goals": sorted(goals),
      "actions": sorted(actions),
      "move": move,
      "source": source,
      "reason": reason,
      "cancelled": self.cancelled,
      "aligned": s["aligned"],
    }


class LaneShadow:
  """One instance per drive. Calibrate raw SDK numbering against stable edges; never guess the convention."""

  def __init__(self):
    self.tracker = LaneTracker()
    self.calibrated_edges = set()
    self.formats = {(base, reverse) for base in (0, 1) for reverse in (False, True)}
    self.edge = self.center = self.cross = None
    self.edge_since = self.last_ns = self.tesla_jump = self.cross_confirmed = 0
    self.c0 = None
    self.context = None
    self.edge_window = deque(maxlen=EDGE_WINDOW)

  def _drop_transient(self):
    # A stale or empty report is a dropout, not a new drive: keep the lane-numbering calibration.
    self.edge = self.center = self.cross = self.c0 = self.context = None
    self.last_ns = self.tesla_jump = 0
    self.tracker.last = None
    self.edge_window.clear()

  def observe(self, report, now, gate, car, model, left_open, right_open):
    stamp, m = report
    n, group, path = (m.get(k) for k in ("count", "group", "path"))
    front = m.get("front")
    valid_front = isinstance(front, list) and 1 <= len(front) <= 32 and all(type(v) is int and 0 <= v <= 255 for v in front)
    links = all(type(m.get(k)) is int and m[k] >= 0 for k in ("segment", "link", "rec_segment", "rec_link"))
    same_link = links and m["segment"] == m["rec_segment"] and m["link"] == m["rec_link"]
    # Lane info arrives once on entering a link, so it may describe the link just ahead on the same segment.
    link_match = same_link or links and m["segment"] == m["rec_segment"] and 0 <= m["rec_link"] - m["link"] <= 1
    has_group = type(n) is int and 1 <= n <= 32 and type(group) is int and group >= 0
    link_lanes = m.get("link_lanes")
    valid_link_lanes = type(link_lanes) is int and 1 <= link_lanes <= 32
    # A missing or mismatched junction guide leaves the current link's lane count available for display.
    link_only = not has_group and valid_link_lanes and not (valid_front and link_match and len(front) == link_lanes)
    if not (0 <= now - stamp < LANE_OBSERVATION_TTL_NS and type(path) is int and path > 0 and (has_group or valid_front and link_match or link_only)):
      self._drop_transient()
      return None
    if not has_group:
      n, group = (link_lanes if valid_link_lanes else len(front)), -1
    # Without a group the lane list may belong to the next link (an unopened turn pocket): require its lane count.
    lanes_match = (valid_front and link_lanes == len(front)) if valid_link_lanes else has_group
    context = path, group, n, m.get("segment"), m.get("link") if not has_group else None
    gap = not self.last_ns or now - self.last_ns > 500_000_000
    if context != self.context or gap:
      self.edge = self.center = self.cross = None
      self.edge_since = now
      self.c0 = None
      self.tesla_jump = self.cross_confirmed = 0
      self.tracker.last = None
      self.edge_window.clear()
    self.context, self.last_ns = context, now
    age_ms = (now - stamp) // 1_000_000

    def fresh(key, ttl):
      v = m.get(key)
      return type(v) is int and 0 <= v and v + age_ms <= ttl

    raw = m.get("raw") if has_group and fresh("lane_age_ms", 1500) else None
    if type(raw) is not int or not 0 <= raw <= n:
      raw = None
    width = gate.virtualLaneWidth
    geometry = bool(gate.chEnabled and gate.lanesFresh and gate.virtualLaneViewRange > 0 and 2.5 <= width <= 4.5 and
                    gate.leftFork != FORK_SELECTED and gate.rightFork != FORK_SELECTED)
    edge = (gate.leftLaneExists, gate.rightLaneExists) if geometry else None
    if edge != self.edge:
      self.edge_since, self.edge = now, edge
    stable = edge is not None and now - self.edge_since >= 750_000_000
    lane_candidates = set()
    if raw is not None and stamp - m["lane_age_ms"] * 1_000_000 > self.cross_confirmed:

      def decode(fmt):
        base, reverse = fmt
        return n - (raw - base) if reverse else raw - base + 1

      if stable and n > 1 and edge in ((False, True), (True, False)):
        anchor = 1 if not edge[0] else n
        agree = {fmt for fmt in self.formats if decode(fmt) == anchor}
        # A conflict revokes the calibration. This edge still constrains the local estimate.
        if agree:
          self.calibrated_edges.add(edge)
        else:
          self.calibrated_edges.clear()
        self.formats = agree or {(b, r) for b in (0, 1) for r in (False, True)}
      lane_candidates = {decode(fmt) for fmt in self.formats if 1 <= decode(fmt) <= n}

    # onShowNaviLaneInfo is event-driven (once per link), not periodic.
    rec_fresh = m.get("rec_active") is True or fresh("rec_age_ms", 60_000)
    aligned = bool(not link_only and valid_front and link_match and lanes_match and len(front) == n and rec_fresh)
    # Foreground lane actions are ordered across the junction. Exclude NULL and special-use lane types.
    goals = [i + 1 for i, v in enumerate(front) if 0 <= v <= 20 and v != 15] if valid_front and len(front) == n and not link_only else []
    edges = None
    crossed = 0
    quality = (
      geometry
      and len(model.laneLines) == 4
      and len(model.laneLineProbs) == 4
      and min(model.laneLineProbs[1], model.laneLineProbs[2]) >= 0.55  # real HW4 SP: ~0.72-0.75
      and all(len(model.laneLines[i].y) > 0 for i in (1, 2))
    )
    if quality:
      l, r = model.laneLines[1].y[0], model.laneLines[2].y[0]
      quality = math.isfinite(l + r) and abs(r - l - width) < 0.6
    if quality:
      center = (l + r) / (2 * width)
      c0 = gate.virtualLaneC0 / width
      if self.c0 is not None and 0.6 < abs(c0 - self.c0) < 1.4:
        self.tesla_jump = now
      self.c0 = c0
      if self.center is not None and 0.6 < abs(center - self.center) < 1.4:
        direction = 1 if center > self.center else -1
        if (car.rightBlinker if direction == 1 else car.leftBlinker) and car.leftBlinker != car.rightBlinker:
          self.cross = (direction, now)
        else:
          self.tracker.last = None
      if self.cross:
        direction, start = self.cross
        if now - start > 3_000_000_000 or not geometry:
          self.tracker.last = None
          self.cross = None
        elif abs(center) < 0.22 and abs(c0) < 0.25 and abs(self.tesla_jump - start) < 500_000_000 and now - start >= 150_000_000:
          crossed = direction
          self.cross_confirmed = now
          lane_candidates.clear()
          self.cross = None
      self.center = center
      # Real HW4 SP road-edge stds are ~0.9-1.05 m; the median and the width-sum check carry the precision.
      if (len(model.roadEdges) == 2 and len(model.roadEdgeStds) == 2 and max(model.roadEdgeStds) < 1.3 and
          all(len(e.y) > 0 and math.isfinite(e.y[0]) for e in model.roadEdges)):
        self.edge_window.append((-model.roadEdges[0].y[0], model.roadEdges[1].y[0]))
        if len(self.edge_window) >= 5:
          edges = tuple(median(e[i] for e in self.edge_window) for i in (0, 1))
      else:
        self.edge_window.clear()
    else:
      self.center = self.cross = self.c0 = None
      self.edge_window.clear()
      if not lane_candidates:
        self.tracker.last = None

    lc_state = str(model.meta.laneChangeState) != "off"
    uncertain_flags = sorted(tag for tag, on in (("no_geom", not geometry), ("crossing", self.cross is not None),
                                                 ("blinker", car.leftBlinker or car.rightBlinker), ("lc_state", lc_state)) if on)
    result = self.tracker.update({
      "path": path,
      "group": group,
      "segment": m.get("segment"),
      "link": m.get("link"),
      "count": n,
      "lane": None,
      "map_candidates": lane_candidates,
      "map_trusted": has_group and len(self.calibrated_edges) == 2 and len(self.formats) == 1,
      "goals": goals,
      "aligned": aligned,
      "left": edge[0] if edge else None,
      "right": edge[1] if edge else None,
      "stable": stable,
      "width": width,
      "edges": edges,
      "crossed": crossed,
      "lost": not geometry or gap,
      "uncertain": bool(uncertain_flags),
      "left_open": left_open,
      "right_open": right_open,
      "cancel": bool(gate.navDriverPaused),
    })
    if link_only:
      result["reason"] = "link lanes only"
    optimal = m.get("optimal")
    if isinstance(optimal, list) and len(optimal) <= 32 and all(type(v) is int for v in optimal):
      result["map_optimal_raw"] = optimal
    source = result["source"]
    # Map numbering needs full dual-edge calibration. Tesla edges, a confirmed crossing from an anchor, and SP road edges
    # (width sum agreeing with n lanes inside the Tesla candidates) are independent of the SDK numbering.
    calibrated_map = (source == "map" and has_group and len(self.calibrated_edges) == 2 and len(self.formats) == 1 and
                      bool(lane_candidates.intersection(result["lanes"])))
    return dict(
      result,
      signal_qualified=bool(not link_only and stable and aligned and (calibrated_map or source in ("tesla", "tracked", "edges"))),
      scheme=sorted([list(v) for v in self.formats]),
      path=path,
      group=group,
      count=n,
      raw=raw,
      crossed=crossed,
      crossing_ns=self.cross_confirmed,
      front=front if valid_front and not link_only else [],
      # Discrete diagnostics only: a continuous age would defeat phonelinkd's change-only logging.
      link_lanes=link_lanes if valid_link_lanes else None,
      link_match=bool(link_match),
      lanes_match=bool(lanes_match),
      rec_fresh=bool(rec_fresh),
      uncertain_flags=uncertain_flags,
      left_open=left_open,
      right_open=right_open,
    )
