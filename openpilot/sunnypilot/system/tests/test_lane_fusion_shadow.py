from openpilot.sunnypilot.system.lane_fusion_shadow import LaneTracker


def scene(**values):
  data = dict(
    path=7,
    group=8,
    count=4,
    lane=None,
    goals=[1],
    aligned=True,
    left=True,
    right=True,
    stable=True,
    width=3.5,
    edges=None,
    crossed=0,
    uncertain=False,
    left_open=True,
    right_open=True,
    cancel=False,
  )
  return dict(data, **values)


def test_consensus_and_conflicts():
  t = LaneTracker()
  assert t.update(scene())["move"] == -1  # middle two lanes both need left
  assert t.update(scene(goals=[1, 2]))["move"] == 0
  assert t.update(scene(goals=[1, 4]))["move"] == 0
  assert t.update(scene(lane=3, left_open=False))["move"] == 0
  assert t.update(scene(lane=3, left=False, right=True))["move"] == 0  # stable left edge, already at goal


def test_history_topology_and_cancel():
  t = LaneTracker()
  t.update(scene(lane=3))
  assert t.update(scene(crossed=-1))["lanes"] == [2]
  assert t.update(scene(cancel=True))["move"] == 0
  assert t.update(scene())["move"] == 0
  assert t.update(scene(group=9, aligned=False))["move"] == 0
  assert t.update(scene(group=9, count=5, goals=[5], uncertain=True))["move"] == 0
  assert t.update(scene(group=9, count=5, goals=[5], lane=4))["move"] == 1


def test_edge_fusion():
  t = LaneTracker()
  assert t.update(scene(count=5, edges=(5.25, 12.25), goals=[1]))["lanes"] == [2]
  assert t.update(scene(count=5, edges=(8.0, 14.0), goals=[2]))["move"] == 0
  assert t.update(scene(left=False, right=False))["move"] == 0
  # Real HW4 road edges: width sum within 0.35 w, lane index within 0.30 of an integer.
  assert t.update(scene(count=5, edges=(6.25, 12.25), goals=[1]))["lanes"] == [2]
  assert t.update(scene(count=5, edges=(6.75, 12.25), goals=[1]))["lanes"] == [2, 3, 4]


def test_tracking_keeps_the_anchor_provenance():
  # An uncalibrated map lane must not become a qualifying "tracked" lane once the map candidates drop out.
  for map_trusted, source in ((False, "map"), (True, "tracked")):
    t = LaneTracker()
    first = t.update(scene(left=None, right=None, map_candidates={3}, map_trusted=map_trusted))
    assert first["source"] == "map" and first["lanes"] == [3]
    tracked = t.update(scene(left=None, right=None, map_candidates=set(), crossed=-1, map_trusted=map_trusted))
    assert tracked["lanes"] == [2] and tracked["source"] == source


def test_tesla_anchor_tracks_as_tracked():
  t = LaneTracker()
  assert t.update(scene(left=False, right=True))["source"] == "tesla"  # leftmost lane
  tracked = t.update(scene(left=None, right=None, crossed=1))
  assert tracked["lanes"] == [2] and tracked["source"] == "tracked"


def test_dual_edge_counts_right_turn_pocket():
  # The current link has 3 lanes; the junction lane list has 4 with the right-turn pocket (goal 4). Ego drives the rightmost lane.
  t = LaneTracker()
  pocket = {"group": -1, "count": 3, "goals": [4], "front_count": 4}
  r = t.update(scene(**pocket, right=False))
  assert (r["from_right"], r["move"], r["reason"]) == (1, 0, "already recommended"), r  # the pocket opens beside ego
  r = t.update(scene(**pocket, opened=(0, 1)))  # it opened on the right without a crossing
  assert (r["from_right"], r["move"], r["reason"], r["source"]) == (2, 1, "unanimous adjacent move", "tesla"), r
  r = t.update(scene(**pocket, crossed=1))  # into the pocket
  assert (r["from_right"], r["move"]) == (1, 0), r


def test_dual_edge_counts_left_end_and_interior_goals():
  t = LaneTracker()
  left_pocket = {"group": -1, "count": 3, "goals": [1], "front_count": 4}
  assert t.update(scene(**left_pocket, left=False))["move"] == 0
  r = t.update(scene(**left_pocket, opened=(1, 0)))  # a left-turn pocket opened to the left of the leftmost lane
  assert (r["from_left"], r["move"]) == (2, -1), r
  # Goals at neither end need both counts agreeing with the junction's lane count.
  t = LaneTracker()
  interior = {"group": -1, "count": 3, "goals": [2, 3], "front_count": 4}
  r = t.update(scene(**interior, right=False))
  assert (r["from_right"], r["from_left"], r["move"], r["reason"]) == (1, None, 0, "insufficient lane evidence"), r
  t = LaneTracker()
  t.update(scene(**interior, left=False))
  for _ in range(2):
    t.update(scene(**interior, crossed=1))
  r = t.update(scene(**interior, crossed=1, right=False))  # 4 from the left and 1 from the right: four junction lanes
  assert (r["from_left"], r["from_right"], r["move"]) == (4, 1, -1), r
  # Both edges missing on a 4-lane link contradicts the lane count: no edge-count decision.
  r = LaneTracker().update(scene(count=4, goals=[2, 3], left=False, right=False))
  assert (r["from_left"], r["from_right"], r["move"]) == (1, 1, 0), r


def test_dual_edge_counts_survive_link_changes_but_not_a_new_path():
  t = LaneTracker()
  pocket = {"group": -1, "count": 3, "goals": [4], "front_count": 4, "segment": 5}
  t.update(scene(**pocket, link=10, right=False))
  r = t.update(scene(**pocket, link=11, left=None, right=None))  # next link, edges not yet stable
  assert r["from_right"] == 1, r
  r = t.update(scene(**{**pocket, "count": 4}, link=12, opened=(0, 1)))  # the pocket's own link: four lanes
  assert (r["from_right"], r["move"]) == (2, 1), r
  assert t.update(scene(**{**pocket, "path": 8}, link=12))["from_right"] is None


def test_unanchored_counts_never_move():
  r = LaneTracker().update(scene(group=-1, count=3, goals=[4], front_count=4))
  assert (r["from_left"], r["from_right"], r["move"], r["reason"]) == (None, None, 0, "insufficient lane evidence"), r
  t = LaneTracker()
  t.update(scene(group=-1, count=3, goals=[4], front_count=4, right=False))
  r = t.update(scene(group=-1, count=3, goals=[4], front_count=4, uncertain=True, opened=(0, 1)))  # lost while uncertain
  assert (r["from_right"], r["move"]) == (None, 0), r
