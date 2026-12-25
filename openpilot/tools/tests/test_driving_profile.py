import json

import pytest

from openpilot.system.hardware import driving_learning as dl
from openpilot.tools import driving_profile as dp


def row(i, **opts):
  t = (100 + i) * 100_000_000
  lead = {"id": -1, "m": 15, "rel_ms": 0, "v_ms": 10, "prob": 0.9, "y": 0}
  return dict(
    {
      "ns": t,
      "read_ns": t,
      "mode": "manual",
      "lat_active": False,
      "op_enabled": False,
      "kph": 36,
      "accel": 0,
      "model_a": 0.4,
      "model_stop": False,
      "brake": False,
      "blinker": None,
      "leads": [lead, None],
      "stamps": {"radarState": t},
      "pedal_pct": 15,
      "pedal_ns": t,
      "access": 0,
      "access_ns": t,
      "sign": 50,
      "sign_ns": t,
      "road_source": "vehicle",
      "road_class": 4,
    },
    **opts,
  )


def test_estimates():
  assert dl.classify(row(1)) == "city"
  assert dl.classify(row(1, access=1, road_class=3, sign=80)) == "express"
  assert dl.classify(row(1, access=1, road_class=1, sign=120, kph=10)) == "highway"
  for opts in ({"sign_ns": 1}, {"access_ns": 1}, {"road_source": "p4"}, {"conflict": True}, {"road_class": 0}, {"access": 1, "road_class": 1, "sign": 70}):
    assert dl.classify(row(1, **opts)) is None


@pytest.mark.parametrize(
  "opts",
  [
    {"mode": "cruise"},
    {"lat_active": True},
    {"op_enabled": True},
    {"model_stop": True},
    {"brake": True},
    {"leads": None},
    {"model_a": float("nan")},
    {"interrupted": True},
    {"road_source": "p4"},
  ],
)
def test_reject(opts):
  assert not dp.collect([row(i, **opts) for i in range(100)])["cells"]


def test_tracking_and_lift():
  rows = [row(i, pedal_pct=18 if i < 32 else 0) for i in range(80)]
  cells = dp.collect(rows)["cells"]
  assert cells["city/lift/medium"] == [0]
  assert cells["city/following/medium"] == [1.5] * 5
  for r in rows:
    r["stamps"]["radarState"] = 1
    r["pedal_ns"] = 1
  assert all("/response/" in k for k in dp.collect(rows)["cells"])


def test_storage(tmp_path, monkeypatch):
  monkeypatch.setattr(dl, "ROOT", tmp_path)
  assert dl.enabled()
  dl.set_enabled(True)
  for _ in range(2):
    s = dl.Session()
    for i in range(100):
      s.update("a", row(i))
    s.update()
    assert not s.error
    assert len(json.loads((tmp_path / "trips.json").read_text())["a"]["cells"]["city/following/medium"]) == 7
  assert dl.display()["city"] == "2% / 7% / 0%"
  (tmp_path / "profile.json").write_text('{"progress":null}')
  assert dl.display()["city"] == "档案异常"
  (tmp_path / "trips.json").write_text("bad")
  s = dl.Session()
  s.update("a", row(0))
  assert s.error
  assert (tmp_path / "trips.json").read_text() == "bad"


def test_holdout():
  rows = [row(i) for i in range(1000)]
  profile, a, b = dp.dataset(rows, "a", {"a": dp.collect(rows)})
  assert a[-1]["ns"] + 10**10 < b[0]["ns"]
  assert profile["progress"]["city"]["response"]["percent"] <= 20
  profile, a, b = dp.dataset(rows, "a", {"a": dp.collect(rows), "b": dp.collect(rows[:100])})
  assert not a and b == rows and profile["progress"]["city"]["response"]["samples"] == 7
  assert not list(dp.windows(rows[:30] + rows[40:75], 5))
  assert dp.project(rows[0]["leads"][0], -3, 12) == (12, -2)


def test_invariants():
  profile = dl.aggregate({"a": dp.collect([row(i) for i in range(200)])})
  for base in (-1, 0, 0.1, 1):
    for blocked in (True, False):
      cmd = dp.candidate(profile, base, 0, 10, 0.4, False, blocked, "city")
      assert cmd == (base if blocked or base <= 0 else 0)
      assert dp.candidate(profile, base, 0, 10, 0.4, False, blocked, "highway") == base


def test_disabled_and_route_changes(tmp_path, monkeypatch):
  monkeypatch.setattr(dl, "ROOT", tmp_path)
  dl.set_enabled(False)
  assert not dl.enabled()
  s = dl.Session()
  for i in range(100):
    s.update("off", row(i))
  s.update()
  assert list(tmp_path.iterdir()) == [tmp_path / "config.json"]
  dl.set_enabled(True)
  s = dl.Session()
  for i in range(31):
    for j in range(60):
      s.update(str(i), row(j))
  s.update()
  assert not s.error
  assert list(json.loads((tmp_path / "trips.json").read_text())) == [str(i) for i in range(1, 31)]
  assert json.loads((tmp_path / "profile.json").read_text())["deployable"] is False


def test_progress_is_sample_coverage_only():
  trip = {"cells": {"city/response/medium/accel/other": [0.2] * 60, "city/following/medium": [1.5] * 18, "city/lift/medium": [-0.3] * 6}}
  data = dl.aggregate({str(i): trip for i in range(5)})
  assert all(task["percent"] == 100 for task in data["progress"]["city"].values())
  assert data["deployable"] is False


def test_default_first_drive(tmp_path, monkeypatch):
  root = tmp_path / "learning"
  monkeypatch.setattr(dl, "ROOT", root)
  assert dl.enabled()
  s = dl.Session()
  for i in range(100):
    s.update("op", row(i, mode="op", op_enabled=True))
  s.update()
  assert not root.exists()
  for i in range(100):
    s.update("manual", row(i))
  s.update()
  assert not s.error and dl.enabled()
  assert list(json.loads((root / "trips.json").read_text())) == ["manual"]
  assert not (root / "config.json").exists()
  for bad in ("{", "[]", '{"enabled":1}', "{}"):
    (root / "config.json").write_text(bad)
    assert not dl.enabled()


def test_road_habits_weight_trips_equally_and_validate_on_a_separate_trip():
  trips = {str(i): {"cells": {"express/following/fast": [v] * (100 if i == 4 else 3),
                              "express/response/medium/accel/other": [.6],
                              "express/response/medium/decel/other": [-1.5]}} for i, v in enumerate([1., 1.5, 1.5, 2., 3.])}
  result = dl.aggregate(trips)
  assert result["habits"]["express"]["following"] == {"median": 1.5, "trips": 5, "last_trip_error": 1.5}
  assert dl.habit_text(result, "express") == "0.60m/s² / 1.50s / --"
  assert dl.habit_text(result, "express", "last_trip_error") == "0.00m/s² / 1.50s / --"
  assert not result["deployable"]
  assert not result["habits"]["city"]


def test_repeated_model_frames_do_not_train():
  samples = [row(i, stamps={"modelV2": 1, "radarState": i}) for i in range(120)]
  assert not dp.collect(samples)["cells"]
