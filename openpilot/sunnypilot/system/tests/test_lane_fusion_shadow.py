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
