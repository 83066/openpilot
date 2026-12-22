"""From a model's output to the published messages. The check and the code that reads the output have to agree: what
passes can be driven on and published, what cannot is refused in the startup test run, the GPU probe and every frame."""
from types import SimpleNamespace

import json
import os
from pathlib import Path
import tempfile

import numpy as np

from openpilot.cereal import log
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants
from openpilot.sunnypilot.modeld_v2 import chestnut_recovery as cr
from openpilot.sunnypilot.modeld_v2 import modeld
from openpilot.sunnypilot.modeld_v2.constants import Meta, ModelConstants
from openpilot.sunnypilot.modeld_v2.fill_model_msg import PublishState
from openpilot.sunnypilot.modeld_v2.tests.outputs import LAYOUTS, model_outputs


def fake_model(outputs, generation=12, constants=ModelConstants):
  model = SimpleNamespace(generation=generation, mlsim=generation >= 11, constants=constants, PLANPLUS_CONTROL=1.0,
                          LONG_SMOOTH_SECONDS=0.3, LAT_SMOOTH_SECONDS=0.1, MIN_LAT_CONTROL_SPEED=0.3,
                          prev_desire=np.ones(8), warmup=lambda: outputs, run=lambda *_: outputs,
                          adapter=SimpleNamespace(get_dummy_inputs=lambda: ({}, {}, {}), reset_warmup_buffers=lambda: None))
  return model


def publish(outputs, generation=12, constants=ModelConstants, check=True):
  """The road path. check=False leaves the refusal out, to see what the readers themselves do."""
  model = fake_model(outputs, generation, constants)
  def get_action(out):
    return modeld.ModelState.get_action_from_model(model, out, log.ModelDataV2.Action(), 0.3, 0.4, 15.0)
  problem = cr.output_problem
  if not check:
    cr.output_problem = lambda _: None
  try:
    return modeld.messages_from_output(outputs, get_action, PublishState(), 40, 40, 40, 0., 1, 0.026, True, 0, Meta)
  finally:
    cr.output_problem = problem


def refused_everywhere(outputs) -> bool:
  refused = []
  for step in (lambda: modeld.verify_runs(fake_model(outputs)), lambda: publish(outputs)):
    try:
      step()
      refused.append(False)
    except cr.BadModelOutput:
      refused.append(True)
  refused.append(not cr.probe(fake_model(outputs), lambda: None, lambda: 0.0))
  assert len(set(refused)) == 1, f"startup, road and GPU probe disagree: {refused}"
  return refused[0]


def with_shape(name, shape, dtype=np.float32):
  return {**model_outputs(), name: np.zeros(shape, dtype=dtype)}


class TestGoodOutputs(OpenpilotTestCase):
  def test_saturated_disengagement_stays_finite(self):
    state = PublishState()
    outputs = model_outputs()
    outputs["meta"][0, Meta.BRAKE_DISENGAGE] = 1.0
    with np.errstate(divide="raise", invalid="raise"):
      modeld.messages_from_output(outputs, lambda _: log.ModelDataV2.Action(), state, 40, 40, 40, 0., 1, 0.026, True, 0, Meta)
    assert np.isfinite(state.disengage_buffer).all()
    assert np.all(state.disengage_buffer[-ModelConstants.DISENGAGE_WIDTH:] == 1.)

  def test_raw_predictions_are_optional(self, monkeypatch):
    from openpilot.sunnypilot.modeld_v2 import fill_model_msg
    monkeypatch.setattr(fill_model_msg, "SEND_RAW_PRED", True)
    outputs = model_outputs()
    assert not publish(outputs)[1].modelV2.rawPredictions
    outputs["raw_pred"] = np.arange(4, dtype=np.float32)
    assert publish(outputs)[1].modelV2.rawPredictions == outputs["raw_pred"].tobytes()


  @parameterized.expand([(layout, g, c) for layout in LAYOUTS for g in (9, 12) for c in (ModelConstants, SplitModelConstants)])
  def test_every_layout_is_accepted_and_fills_whole_messages(self, layout, generation, constants):
    for seed in (None, 1):
      outputs = model_outputs(layout, seed)
      assert cr.output_problem(outputs) is None
      assert not refused_everywhere(outputs)
      action, model, driving, pose = publish(outputs, generation, constants)
      m, d = model.modelV2, driving.drivingModelData
      assert np.isfinite([action.desiredAcceleration, action.desiredCurvature]).all()
      for xyzt in (m.position, m.velocity, m.acceleration, m.orientation, m.orientationRate, *m.laneLines, *m.roadEdges):
        assert {len(xyzt.x), len(xyzt.y), len(xyzt.z), len(xyzt.t)} == {33}
      assert (len(m.position.xStd), len(m.laneLines), len(m.laneLineProbs), len(m.laneLineStds)) == (33, 4, 4, 4)
      assert (len(m.roadEdges), len(m.roadEdgeStds), len(m.leadsV3)) == (2, 2, 3)
      for lead in m.leadsV3:
        assert {len(lead.x), len(lead.v), len(lead.xStd)} == {6}
      assert (len(m.meta.desireState), len(m.meta.desirePrediction)) == (8, 32)
      assert len(m.meta.disengagePredictions.brakeDisengageProbs) == 5
      assert len(d.path.xCoefficients) == 5 and d.laneLineMeta.leftProb == m.laneLineProbs[1]
      assert (len(pose.cameraOdometry.trans), len(pose.cameraOdometry.rot), len(pose.cameraOdometry.wideFromDeviceEuler)) == (3, 3, 3)
      for msg in (model, driving, pose):
        log.Event.from_bytes(msg.to_bytes()).__enter__()

  def test_both_constants_agree_with_the_contract(self):
    for name in ('IDX_N', 'PLAN_WIDTH', 'NUM_LANE_LINES', 'NUM_ROAD_EDGES', 'LEAD_TRAJ_LEN', 'LEAD_WIDTH', 'POSE_WIDTH'):
      assert getattr(ModelConstants, name) == getattr(SplitModelConstants, name)
    assert len(ModelConstants.T_IDXS) == len(SplitModelConstants.T_IDXS) == cr.REQUIRED_SHAPES['plan'][1]


class TestBadOutputs(OpenpilotTestCase):
  def test_what_the_readers_need_is_required(self):
    for name in (*cr.REQUIRED_SHAPES, 'meta'):
      outputs = model_outputs()
      del outputs[name]
      assert refused_everywhere(outputs), name
      try:
        publish(outputs, check=False)
        raise AssertionError(f"{name} is required but nothing reads it")
      except KeyError:
        pass

  @parameterized.expand([
    ('plan', (1, 32, 15)), ('plan', (1, 34, 15)), ('plan', (1, 33, 14)), ('plan', (33, 15)), ('plan', (0, 33, 15)),
    ('plan_stds', (1, 32, 15)), ('action', (1, 2, 2)), ('action', (1, 1)), ('action', (2,)),
    ('lane_lines', (1, 1)), ('lane_lines', (1, 3, 33, 2)), ('lane_lines', (1, 4, 32, 2)), ('lane_lines', (1, 4, 33, 1)),
    ('lane_lines_stds', (1, 4)), ('lane_lines_prob', (1, 4)), ('road_edges', (1, 1)), ('road_edges', (1, 1, 33, 2)),
    ('road_edges_stds', (1, 2, 33)), ('lead', (1, 6, 4)), ('lead_prob', (1, 1)), ('desire_state', (1, 4)),
    ('desire_pred', (1, 32)), ('meta', (1, 30)), ('meta', (55,)), ('pose', (1, 3)), ('road_transform', (6,)),
    ('desired_curvature', (1, 2)), ('desired_curvature', (1,)), ('planplus', (1, 34, 15)), ('sim_pose', (1, 6)),
  ])
  def test_a_wrong_shape_is_refused(self, name, shape):
    assert refused_everywhere(with_shape(name, shape))

  def test_a_wrong_type_or_value_is_refused(self):
    assert refused_everywhere(with_shape('plan', (1, 33, 15), np.int32))
    for name in ('plan', 'lead_stds', 'pose', 'action', 'hidden_state'):
      for value in (np.nan, np.inf):
        outputs = model_outputs()
        outputs[name].flat[-1] = value
        assert refused_everywhere(outputs), (name, value)

  def test_a_shorter_meta_still_works(self):
    outputs = with_shape('meta', (1, 31))
    assert not refused_everywhere(outputs)
    assert len(publish(outputs)[1].modelV2.meta.disengagePredictions.brake5MetersPerSecondSquaredProbs) == 5


class TestRunningModel(OpenpilotTestCase):
  def test_rewritten_once_a_second_while_messages_go_out(self):
    clock = [100.0]
    real = modeld.time
    modeld.time = SimpleNamespace(monotonic=lambda: clock[0], time=lambda: 5.0)
    try:
      with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "active.json"
        state = modeld.RunningModel(path)
        state.beat()
        assert not path.exists(), "nothing drives yet"
        state.set(SimpleNamespace(chestnut=True, model_ref="big", display_name="Big"), small_backup_ready=False)
        first = json.loads(path.read_text())
        assert (first["source"], first["ref"], first["mono"], first["pid"], first["fallback"]) == ("chestnut", "big", 100.0, os.getpid(), False)
        clock[0] = 100.5
        state.beat()
        assert json.loads(path.read_text())["mono"] == 100.0
        clock[0] = 101.0
        state.beat()
        assert json.loads(path.read_text()) == {**first, "mono": 101.0}
        state.clear()
        clock[0] = 103.0
        state.beat()
        assert not path.exists()
    finally:
      modeld.time = real
