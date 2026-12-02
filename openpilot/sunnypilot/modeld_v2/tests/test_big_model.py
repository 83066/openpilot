import inspect
# big_model 纯逻辑单测（04 号 C+D）：outputs[0:2066) 解析、frame_delay 估计、交叉淡入、bigModelReply schema。
# 跑法：pytest openpilot/selfdrive/modeld/tests/test_big_model.py
import threading
import time
from functools import partial
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.sunnypilot.modeld_v2.big_model import (BIG_OUTPUT_LEN, BIG_OUTPUT_SLICES, parse_big_outputs,
                                                  SourceBlender, BigReplyLatch, nanos_since_boot, select_frame)


def test_nanos_since_boot_matches_timestamp_eof_clock():
  # timestamp_eof = 内核 SOF 时间戳（get_monotonic_boottime64 = CLOCK_BOOTTIME）+ 传感器读出时间，
  # 与它相减/比较的"现在"必须同一时钟，否则挂起累计量会混进收帧延迟和截止
  clock = getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)  # macOS 无 BOOTTIME（同 common/timing.h）
  a = time.clock_gettime_ns(clock)
  now = nanos_since_boot()
  b = time.clock_gettime_ns(clock)
  assert a <= now <= b


def test_big_model_reply_schema():
  # C-1：custom.capnp 预留槽位改名 bigModelReply，字段与 BGM1 REPLY 线布局一一对应
  import openpilot.cereal.messaging as messaging
  msg = messaging.new_message('bigModelReply')
  b = msg.bigModelReply
  b.tEof = 123456789
  b.flags = 3
  b.outputs = [0.5] * 2066
  assert b.tEof == 123456789 and b.flags == 3
  assert len(b.outputs) == 2066 and b.outputs[2065] == 0.5


def test_model_data_v2sp_meta_schema():
  # C-2：ModelDataV2SP 扩 bigActionT/desireClass（modeld → bigmodeld 元数据上行）
  import openpilot.cereal.messaging as messaging
  sp = messaging.new_message('modelDataV2SP').modelDataV2SP
  sp.bigActionT = [0.125, 0.45]
  sp.desireClass = 3
  sp.bigLatencyMs = 33.5  # C-3：REPLY 到达 − timestamp_eof（0 = 本帧没等到）；≠ cameraToModelMs
  sp.cameraToModelMs = 22.5  # 收帧时刻 − timestamp_eof（ms），仅遥测
  np.testing.assert_allclose(list(sp.bigActionT), [0.125, 0.45], rtol=1e-6)  # f32 往返
  assert sp.desireClass == 3
  assert sp.bigLatencyMs == 33.5
  assert sp.cameraToModelMs == 22.5
  sp.bigLateReplyMs = 91.5
  sp.bigLateReplyCount = 2
  assert sp.bigLateReplyMs == 91.5 and sp.bigLateReplyCount == 2


def test_big_output_slices_cover_abi():
  # MODEL_ABI §5：0-2066 无缝覆盖，hidden_state/pad 不在其中
  spans = sorted((s.start, s.stop) for s in BIG_OUTPUT_SLICES.values())
  assert spans[0][0] == 0 and spans[-1][1] == 2066
  for (_, a1), (b0, _) in zip(spans, spans[1:], strict=False):
    assert a1 == b0, f"slice gap/overlap at {a1} vs {b0}"


def test_parse_big_outputs():
  raw = np.zeros(2066, dtype=np.float32)
  raw[2062:2064] = [1.5, -2.0]   # action μ = [横向加速度, 纵向加速度]
  raw[2064:2066] = [0.0, np.log(2.)]  # action logσ
  outs = parse_big_outputs(raw)

  assert set(outs) == set(BIG_OUTPUT_SLICES) | {k + '_stds' for k in ('lane_lines', 'road_edges', 'pose',
                                                                    'wide_from_device_euler', 'road_transform',
                                                                    'plan', 'lead', 'action')} | {'lead_hypotheses', 'lead_stds_hypotheses'}
  assert outs['plan'].shape == (1, 33, 15) and outs['plan_stds'].shape == (1, 33, 15)
  assert outs['lead'].shape == (1, 3, 6, 4) and outs['lead_stds'].shape == (1, 3, 6, 4)
  assert outs['lane_lines'].shape == (1, 4, 33, 2)
  assert outs['pose'].shape == (1, 6)
  assert outs['action'].shape == (1, 2)
  np.testing.assert_allclose(outs['action'][0], [1.5, -2.0])
  np.testing.assert_allclose(outs['action_stds'][0], [1.0, 2.0], rtol=1e-6)
  np.testing.assert_allclose(outs['desire_state'], 1. / 8.)   # softmax(0)
  np.testing.assert_allclose(outs['meta'], 0.5)                # sigmoid(0)


def test_source_blender_passthrough():
  small = {'plan': np.zeros(3, dtype=np.float32), 'only_small': np.ones(2, dtype=np.float32)}
  b = SourceBlender(fade_frames=4)
  assert b.step(small, None) is small          # w=0 直通小模型
  big = {'plan': np.ones(3, dtype=np.float32)}
  for _ in range(4):
    b.step(small, big)
  assert b.w == 1.0
  assert b.step(small, big) is big


def test_source_blender_fade():
  small = {'plan': np.zeros(3, dtype=np.float32), 'only_small': np.ones(2, dtype=np.float32)}
  big = {'plan': np.ones(3, dtype=np.float32), 'only_big': np.ones(2, dtype=np.float32)}
  b = SourceBlender(fade_frames=4)

  out = b.step(small, big)                     # 淡入第 1 帧：w=0.25
  assert b.w == 0.25
  np.testing.assert_allclose(out['plan'], 0.25)
  assert out['only_small'] is small['only_small']  # 腿里没有的键不淡

  for _ in range(3):
    b.step(small, big)                         # 到 w=1.0
  out = b.step(small, None)                    # 兜底帧：w→0.75，腿 = hold 的 big
  assert b.w == 0.75
  np.testing.assert_allclose(out['plan'], 0.75)

  for _ in range(3):
    out = b.step(small, None)                  # 淡出到 w=0
  assert b.w == 0.0
  assert out is small


class _FakeSM:
  """接缝假件：永不给消息，只让读线程空转（测试只测 _on_reply/wait_for 接缝）。"""
  updated = {'bigModelReply': False}
  def update(self, timeout=0.0):
    time.sleep(min(timeout, 0.05))
  def __getitem__(self, k):
    raise KeyError(k)


def test_big_reply_latch_poll_timeout(monkeypatch):
  monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
  update = Mock(side_effect=StopIteration)
  make_submaster = Mock(return_value=SimpleNamespace(update=update))
  latch = BigReplyLatch(make_submaster)
  with pytest.raises(StopIteration):
    latch._run(make_submaster)
  make_submaster.assert_called_once_with()
  update.assert_called_once_with(1000)


class _OneReplySM:
  """读线程接缝：给一条真 capnp reader（同 SubMaster 返回的类型），之后不再有消息。"""
  def __init__(self, reply):
    self._reply, self.updated = reply, {'bigModelReply': False}
    self._owner_tid = threading.get_native_id()
  def update(self, timeout=0.0):
    assert threading.get_native_id() == self._owner_tid
    self.updated = {'bigModelReply': self._reply is not None}
    self._cur, self._reply = self._reply, None
    if not self.updated['bigModelReply']:
      time.sleep(min(timeout, 0.05))
  def __getitem__(self, k):
    return self._cur


def test_big_reply_latch_reader_thread_consumes_real_capnp_reply():
  # 回归：pycapnp 列表 reader 不支持切片，r.outputs[:N] 让读线程第一条 REPLY 就崩，
  # 之后 link_alive 恒 False，每帧 linkDown 落小模型
  import openpilot.cereal.messaging as messaging
  msg = messaging.new_message('bigModelReply')
  msg.bigModelReply.tEof = 123
  msg.bigModelReply.outputs = [0.5] * 2070
  msg.bigModelReply.stages.phoneTotalMs = 24.
  reader = messaging.log_from_bytes(msg.to_bytes()).bigModelReply
  latch = BigReplyLatch(lambda: _OneReplySM(reader))
  deadline = time.monotonic() + 2.
  while not latch.link_alive() and time.monotonic() < deadline:
    time.sleep(0.01)
  assert latch.link_alive()
  got, _, source = latch.wait_for(123, nanos_since_boot() + 1_000_000_000)
  assert source == 'big' and got.shape == (2066,) and got[0] == 0.5
  assert latch.take_stages()['phoneTotalMs'] == 24.


class _DelayedReplySM(_OneReplySM):
  """Reader thread wakes 100 ms after bigmodeld published (e.g. modeld main thread holding the GIL)."""
  def __init__(self, reply, published_ns):
    super().__init__(reply)
    self.logMonoTime = {'bigModelReply': published_ns}
  def update(self, timeout=0.0):
    if self._reply is not None:
      time.sleep(0.1)
    super().update(timeout)


def test_big_reply_latch_uses_publish_time_not_reader_wakeup():
  # A REPLY bigmodeld published before the deadline is on time even if the Python reader stamps it late.
  import openpilot.cereal.messaging as messaging
  published_ns = nanos_since_boot()
  t_eof = published_ns - 30_000_000
  msg = messaging.new_message('bigModelReply')
  msg.bigModelReply.tEof = t_eof
  msg.bigModelReply.outputs = [0.5] * 2066
  reader = messaging.log_from_bytes(msg.to_bytes()).bigModelReply
  latch = BigReplyLatch(lambda: _DelayedReplySM(reader, published_ns))
  deadline = time.monotonic() + 2.
  while not latch.link_alive() and time.monotonic() < deadline:
    time.sleep(0.01)
  got, eof_to_reply_ms, source = latch.wait_for(t_eof, t_eof + 60_000_000)
  assert source == 'big' and got[0] == 0.5
  assert abs(eof_to_reply_ms - 30.) < 1e-3


def test_big_reply_latch():
  # C-3：读线程收帧即盖真实到达时刻（不被 model.run() 遮挡）、按 tEof 匹配、
  # 已到且按时零等待取、超时/迟到兜底、迟到 Condition 唤醒、链路存活门。
  # REPLY 往返只进 bigLatencyMs 遥测，不参与截止计算（截止 = timestamp_eof + 固定宽限）
  latch = BigReplyLatch(_FakeSM)
  raw = np.arange(2066, dtype=np.float32)
  t_eof = nanos_since_boot() - 30_000_000

  assert not latch.link_alive()                       # 从未见过 REPLY → 门关（只捡不等）
  assert not hasattr(latch, 'latency')                # latch 不持有延迟估计

  latch._on_reply(t_eof, raw, t_eof + 25_000_000)     # 到达 = eof+25 ms
  assert latch.link_alive()

  got, eof_to_reply_ms, _ = latch.wait_for(t_eof, nanos_since_boot() + 10_000_000_000)
  assert got is raw and eof_to_reply_ms == 25.                  # 已到且按时：零等待取

  got, eof_to_reply_ms, _ = latch.wait_for(t_eof + 1, nanos_since_boot())
  assert got is None and eof_to_reply_ms == 0.                  # 不匹配 + 过期 → 兜底

  # 迟到 REPLY 已在手也不用（按截止时刻择优）
  late_eof = t_eof + 1_000_000
  latch._on_reply(late_eof, raw, late_eof + 60_000_000)          # 到达 = eof+60 ms
  got, eof_to_reply_ms, _ = latch.wait_for(late_eof, late_eof + 40_000_000)   # deadline = eof+40 ms
  assert got is None and eof_to_reply_ms == 0.

  threading.Timer(0.05, latch._on_reply, args=(t_eof + 2, raw, nanos_since_boot())).start()
  got, eof_to_reply_ms, _ = latch.wait_for(t_eof + 2, nanos_since_boot() + 5_000_000_000)
  assert got is raw                                   # 等 Condition，一到即醒

  latch.alive_s = 0.0
  assert not latch.link_alive()                       # 没回音 → 门关


def test_big_reply_latch_counts_late_replies():
  # 截止后才到的 REPLY：take 取走（自上次 take 起的迟到个数, 最近一个的往返 ms），按时的不算
  latch = BigReplyLatch(_FakeSM)
  raw = np.ones(2066, dtype=np.float32)
  t_eof = nanos_since_boot() - 200_000_000

  latch._on_reply(t_eof, raw, t_eof + 25_000_000)
  latch.wait_for(t_eof, t_eof + 70_000_000)
  assert latch.take_late_replies() == (0, 0.)         # 按时到达不算迟到

  gave_up = t_eof + 1_000_000
  assert latch.wait_for(gave_up, nanos_since_boot())[0] is None   # 截止时还没到 → 放弃
  latch._on_reply(gave_up, raw, gave_up + 90_000_000)              # 放弃后才到
  assert latch.take_late_replies() == (1, 90.)
  assert latch.take_late_replies() == (0, 0.)         # 只报一次

  in_hand = t_eof + 2_000_000
  latch._on_reply(in_hand, raw, in_hand + 75_000_000)
  assert latch.wait_for(in_hand, in_hand + 70_000_000)[0] is None  # 已在手但过了截止
  gave_up2 = t_eof + 3_000_000
  assert latch.wait_for(gave_up2, nanos_since_boot())[0] is None
  latch._on_reply(gave_up2, raw, gave_up2 + 95_000_000)
  assert latch.take_late_replies() == (2, 95.)        # 两次 take 之间迟到两个：都计数，往返报最近一个

  early = t_eof + 4_000_000
  latch._on_reply(early, raw, early + 20_000_000)     # 还没轮到决策的帧先到 → 不是迟到
  assert latch.take_late_replies() == (0, 0.)


def test_big_reply_latch_wait_for_reports_reason():
  latch = BigReplyLatch(_FakeSM)
  raw = np.ones(2066, dtype=np.float32)
  t_eof = nanos_since_boot() - 200_000_000
  latch._on_reply(t_eof, raw, t_eof + 25_000_000)
  assert latch.wait_for(t_eof, t_eof + 70_000_000)[2] == 'big'
  late = t_eof + 1_000_000
  latch._on_reply(late, raw, late + 80_000_000)
  assert latch.wait_for(late, late + 70_000_000)[2] == 'late'
  assert latch.wait_for(t_eof + 2_000_000, nanos_since_boot())[2] == 'timeout'


def test_big_reply_latch_take_stages():
  # 最新收到的 REPLY 的 C4 分段（按时/迟到都报）；每个只报一次
  latch = BigReplyLatch(_FakeSM)
  raw = np.ones(2066, dtype=np.float32)
  assert latch.take_stages() is None
  t_eof = nanos_since_boot() - 200_000_000
  stages = {'captureMs': 20., 'warpMs': .3, 'pairWaitMs': 1., 'encodeMs': 2., 'sendMs': .5,
            'replyWaitMs': 30., 'phoneTotalMs': 24.}
  latch._on_reply(t_eof, raw, t_eof + 56_000_000, stages=stages)
  assert latch.take_stages() == stages
  assert latch.take_stages() is None


class _FakeReplySelector:
  def __init__(self, *, alive, result):
    self.alive = alive
    self.result = result
    self.waited = []

  def link_alive(self):
    return self.alive

  def wait_for(self, t_eof, deadline_ns):
    self.waited.append((t_eof, deadline_ns))
    return self.result


def test_select_frame_obeys_warmup_enable_and_link_gates():
  latch = _FakeReplySelector(alive=True, result=(np.ones(2), 25., 'big'))
  small = {"plan": np.array([2.], dtype=np.float32)}
  blender = SourceBlender(fade_frames=2)
  action_calls = []

  def action_for(output, lat_t, long_t):
    action_calls.append((output, lat_t, long_t))
    value = float(output["plan"][0])
    return SimpleNamespace(desiredCurvature=value, desiredAcceleration=-value, shouldStop=value < 1.5)

  def select(enabled, run_count):
    return select_frame(
      small, latch=latch, enabled=enabled, run_count=run_count, timestamp_eof=1_000_000_000,
      deadline_after_eof_ms=70., warmup_frames=4, current_time_ns=lambda: 9_000_000_000, blender=blender,
      action_for=action_for, action_t=(0.1, 0.2),
      parse_outputs=lambda raw: {"plan": np.array([raw[0]], dtype=np.float32)})

  first = select(enabled=True, run_count=4)
  second = select(enabled=False, run_count=5)
  assert latch.waited == []
  assert first.big_output is None and first.eof_to_reply_ms == 0.
  assert second.big_output is None and second.model_output is small
  assert (first.source, first.deadline_ms) == ('warmup', 0.)
  assert (second.source, second.deadline_ms) == ('off', 0.)

  selected = select(enabled=True, run_count=5)
  assert latch.waited == [(1_000_000_000, 1_070_000_000)]
  assert selected.big_output["plan"][0] == 1.
  np.testing.assert_allclose(selected.model_output["plan"], [1.5])
  assert selected.eof_to_reply_ms == 25.
  assert (selected.source, selected.deadline_ms) == ('big', 70.)
  assert selected.desired_curvature == 1.5 and selected.desired_acceleration == -1.5
  assert selected.should_stop is True  # weight=.5 selects the big-model stop bit
  assert action_calls[-2][1:] == (0.1, 0.2) and action_calls[-1][1:] == (0.1, 0.2)  # 大小模型同一 action_t

  for reason in ('timeout', 'late'):
    latch.result = (None, 0., reason)
    assert select(enabled=True, run_count=5).source == reason

  latch.alive = False
  latch.result = (None, 0., 'timeout')
  down = select(enabled=True, run_count=5)
  assert latch.waited[-1] == (1_000_000_000, 9_000_000_000)
  assert (down.source, down.deadline_ms) == ('linkDown', 0.)


@pytest.mark.parametrize("invalid", [0., np.nan, np.inf, -np.inf])
def test_select_frame_rejects_invalid_reply(invalid, monkeypatch):
  monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
  latch = BigReplyLatch(_FakeSM)
  t_eof = nanos_since_boot() - 12_000_000
  latch._on_reply(t_eof, np.ones(2066, dtype=np.float32), t_eof + 12_000_000, flags=12)
  latch.wait_for(t_eof, t_eof + 70_000_000)
  assert latch.navigation_flags(t_eof) == 12

  raw = np.zeros(2066, dtype=np.float32)
  raw[-1] = invalid
  latch._on_reply(t_eof, raw, t_eof + 12_000_000, flags=12)
  small = {"plan": np.array([1.], dtype=np.float32)}
  parse_outputs = Mock()
  frame = select_frame(small, latch=latch, enabled=True, run_count=5, timestamp_eof=t_eof, deadline_after_eof_ms=70.,
                       warmup_frames=4, current_time_ns=lambda: 10, blender=SourceBlender(),
                       action_for=lambda *_: SimpleNamespace(desiredCurvature=0., desiredAcceleration=0.,
                                                            shouldStop=False),
                       action_t=(0., 0.), parse_outputs=parse_outputs)
  parse_outputs.assert_not_called()
  assert frame.big_output is None and frame.eof_to_reply_ms == 12.
  assert frame.model_output is small
  assert frame.source == 'zeroOutput'
  assert latch.navigation_flags(t_eof) == 0


def test_select_frame_uses_only_big_action_at_full_weight():
  small = {"plan": np.zeros(1)}
  big = {"plan": np.ones(1)}
  latch = _FakeReplySelector(alive=True, result=(big["plan"], 12., 'big'))
  blender = SourceBlender(fade_frames=1)
  blender.step(small, big)
  action_for = Mock(return_value=SimpleNamespace(desiredCurvature=1., desiredAcceleration=-2., shouldStop=True))
  frame = select_frame(small, latch=latch, enabled=True, run_count=5, timestamp_eof=1, deadline_after_eof_ms=70.,
                       warmup_frames=4, current_time_ns=lambda: 10, blender=blender, action_for=action_for,
                       action_t=(0.1, 0.2), parse_outputs=lambda _: big)
  action_for.assert_called_once_with(big, 0.1, 0.2)
  assert frame.model_output is big
  assert (frame.desired_curvature, frame.desired_acceleration, frame.should_stop) == (1., -2., True)


def test_frame_delay_estimator_tracks_recent_publish_delays():
  from openpilot.sunnypilot.modeld_v2.big_model import FrameDelayEstimator
  estimator = FrameDelayEstimator()
  assert estimator.value == 50.
  for delay in [0.] * 50:
    estimator.update(delay)
  assert estimator.value == 10.
  for delay in [120.] * 50:
    estimator.update(delay)
  assert estimator.value == 60.
  estimator.update(120.)
  assert estimator.value == 100.


def test_modeld_c3_wiring_source():
  """modeld main loop needs the QCOM GPU; lock the wiring invariants by source text."""
  from pathlib import Path
  src = (Path(__file__).parents[1] / "modeld.py").read_text()
  assert "BIG_REPLY_DEADLINE_MS = 60." in src
  assert "deadline_after_eof_ms=BIG_REPLY_DEADLINE_MS" in src
  assert "select_frame(" in src
  assert "BigReplyLatch(lambda: SubMaster([\"bigModelReply\"]), warmup_replies=BIG_WARMUP_FRAMES)" in src
  assert "frame_delay = frame_delay_estimator.value / 1e3 if phone_enabled else DT_MDL" in src
  assert "inputs['action_t'] = np.array(action_t, dtype=np.float32)" in src
  assert "action_t=action_t" in src
  assert "if frame.deadline_ms > 0:" in src
  assert "frame_delay_estimator.update(ms_since_eof(meta_main.timestamp_eof))" in src
  assert "stock_action_from_model(output, prev_action, lat_t, long_t, v_ego, blendful_for(output))" in src
  assert "sp.bigActionT = list(action_t)" in src
  assert "camera_to_model_ms = ms_since_eof(meta_main.timestamp_eof)" in src
  assert "sp.bigSource = frame.source" in src and "sp.bigDeadlineMs = frame.deadline_ms" in src
  assert "modelV2.big = model.chestnut or frame.big_output is not None" in src
  assert "monotonic_ns" not in inspect.getsource(BigReplyLatch)


def test_big_reply_latch_skips_replies_after_phone_sequence_reset():
  from openpilot.sunnypilot.modeld_v2.big_model import REPLY_FLAG_SEQ_RESET, REPLY_FLAG_ZERO_PAIR
  latch = BigReplyLatch(_FakeSM, warmup_replies=3)
  raw = np.ones(2066, dtype=np.float32)
  t0 = nanos_since_boot() - 1_000_000_000

  def reply(i, flags=0):
    t_eof = t0 + i * 50_000_000
    latch._on_reply(t_eof, raw, t_eof + 25_000_000, flags=flags)
    return latch.wait_for(t_eof, t_eof + 70_000_000)

  assert reply(0)[2] == 'big'                                    # 没见过 SEQ_RESET（modeld 重启，手机流不断）：不额外回落
  assert reply(1, REPLY_FLAG_SEQ_RESET | REPLY_FLAG_ZERO_PAIR) == (None, 25., 'warmup')
  assert [reply(i)[2] for i in (2, 3, 4)] == ['warmup', 'warmup', 'big']   # 新序列后头 3 个 REPLY
  assert reply(5, REPLY_FLAG_ZERO_PAIR)[2] == 'warmup'            # 单独的 ZERO_PAIR（手机解码跳帧）也不用
  assert reply(6)[2] == 'big'
  assert reply(7, REPLY_FLAG_SEQ_RESET)[2] == 'warmup'            # 断链恢复再开新序列，重新计数
  assert [reply(i)[2] for i in (8, 9, 10)] == ['warmup', 'warmup', 'big']


def _big_raw(state=None, pred_logit=0., blinker=None):
  """Raw phone REPLY: desire_state class -> probability (8-class softmax, other logits 0), desire_pred logits all
  pred_logit (0 -> 0.125 per class), meta blinkers off unless blinker = 833 (left) / 834 (right)."""
  raw = np.full(BIG_OUTPUT_LEN, 0.01, dtype=np.float32)
  raw[800:855] = -8.
  raw[855:887] = pred_logit
  raw[2054:2062] = 0.
  for cls, p in (state or {}).items():
    raw[2054 + cls] = np.log(7 * p / (1 - p))
  if blinker is not None:
    raw[blinker] = 8.
  return raw


def _ch_state(lane=10, request=0, auto=0):
  """carStateSP from the real TeslaChLaneGate with fresh 0x247 / 0x399."""
  import openpilot.cereal.messaging as messaging
  from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import TeslaChLaneGate
  gate = TeslaChLaneGate({})
  gate.lane_status, gate.request_status, gate.auto_lane_status = lane, request, auto
  gate.lane_status_ns = gate.auto_lane_status_ns = 1_000_000_000
  state = messaging.new_message('carStateSP').carStateSP
  gate.publish(state, 1_000_000_001)
  return state


class _ChFrames:
  """modeld's per-frame CH wiring around the real BigReplyLatch -> select_frame -> SourceBlender -> Blendful."""

  def __init__(self, monkeypatch):
    from openpilot.sunnypilot.modeld_v2.blendful import Blendful
    from openpilot.sunnypilot.modeld_v2.ch_big_gate import ChBigGate
    monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
    self.latch = BigReplyLatch(_FakeSM)
    self.blender = SourceBlender(fade_frames=1)
    self.ch_gate = ChBigGate()
    self.blendful = Blendful()
    self.blendful_active = []
    update = self.blendful.update

    def recording_update(output, v_ego, active, k, **kw):
      self.blendful_active.append(active)
      return update(output, v_ego, active, k, **kw)
    self.blendful.update = recording_update
    self.small = parse_big_outputs(_big_raw())
    self.t_eof = nanos_since_boot() - 5_000_000_000

  def step(self, state, raw=None, flags=12, blinkers=(False, False), classify=True, sides=None):
    """sides: ch_blocked_sides(...) output ((left, right), gate) as modeld wires it; None derives it from laneChange*Allowed."""
    self.t_eof += 50_000_000
    if raw is not None:
      # parse_big_outputs normalizes in place; BigReplyLatch builds a fresh array per reply, so copy shared cases
      self.latch._on_reply(self.t_eof, raw.copy(), self.t_eof + 12_000_000, flags=flags)
    if sides is None:
      sides = ((not state.laneChangeLeftAllowed, not state.laneChangeRightAllowed), state.teslaLaneGate if classify else None)
    blocked, classify_gate = sides
    reject = self.ch_gate.frame(blocked, blinkers, lambda: bool(self.latch.navigation_flags(self.t_eof) & 8), classify_gate)

    def blendful_for(output):
      return (partial(self.blendful.update, output, 20., not self.ch_gate.nav_active, enabled=True, obstacle_avoid=False)
              if (self.blender.w >= .5) != (output is self.small) else None)

    def action_for(output, lat_t, long_t):
      fn = blendful_for(output)
      return SimpleNamespace(desiredCurvature=fn(0.) if fn else 0., desiredAcceleration=0., shouldStop=False)

    self.blendful_active.clear()
    frame = select_frame(self.small, latch=self.latch, enabled=True, run_count=10, timestamp_eof=self.t_eof,
                         deadline_after_eof_ms=70., warmup_frames=4, current_time_ns=nanos_since_boot,
                         blender=self.blender, action_for=action_for, action_t=(0., 0.), reject_big=reject)
    assert len(self.blendful_active) == 1  # Blendful is stateful: exactly one update per frame
    return frame.source, self.blendful_active[0]


def test_ch_big_gate_rejects_by_block_category(monkeypatch):
  # Right side blocked by each CH category; probabilities: lane change 4, keep 6, turn 2, meta right blinker.
  obstacle, solid, no_lane, slow = _ch_state(lane=30), _ch_state(auto=27), _ch_state(lane=8), _ch_state(request=21)
  from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import lane_change_block_category
  assert [lane_change_block_category(s.teslaLaneGate, "Right") for s in (obstacle, solid, no_lane, slow)] == \
         ["obstacle", "solid_line", "no_lane", "slow_target"]
  assert all(s.laneChangeLeftAllowed and not s.laneChangeRightAllowed for s in (obstacle, solid, no_lane, slow))
  lane_change, keep, turn, blinker = _big_raw({4: .9}), _big_raw({6: .9}), _big_raw({2: .9}), _big_raw(blinker=834)
  cases = (  # (state, raw, nav flags, right blinker, rejected)
    (obstacle, lane_change, 12, False, True), (obstacle, keep, 12, False, True), (obstacle, turn, 12, False, True),
    (obstacle, blinker, 12, False, True), (obstacle, _big_raw(), 0, True, True),
    (obstacle, lane_change, 0, False, False), (solid, lane_change, 12, False, True), (solid, keep, 12, False, True),
    (solid, turn, 12, False, False), (solid, blinker, 12, False, False), (solid, _big_raw(), 12, True, False),
    (solid, lane_change, 0, False, False), (no_lane, lane_change, 12, False, True), (no_lane, keep, 12, False, False),
    (no_lane, turn, 12, False, False), (no_lane, blinker, 12, False, False), (no_lane, _big_raw(), 12, True, False),
    (no_lane, lane_change, 0, True, False), (slow, lane_change, 12, False, True), (slow, keep, 12, False, False),
    (slow, turn, 12, True, False),
  )
  for state, raw, flags, right_blinker, rejected in cases:
    frames = _ChFrames(monkeypatch)
    source, _ = frames.step(state, raw, flags, (False, right_blinker))
    assert source == ('off' if rejected else 'big'), (state.teslaLaneGate.laneStatus, state.teslaLaneGate.autoLaneStatus,
                                                      state.teslaLaneGate.requestStatus, flags, right_blinker)
  # The unblocked left side never rejects, whatever the model wants there.
  frames = _ChFrames(monkeypatch)
  assert frames.step(no_lane, _big_raw({3: .9}), 12, (True, False))[0] == 'big'


def test_ch_big_gate_turn_band_and_lane_change_veto_is_unchanged(monkeypatch):
  # Unclassified (turn band / lane change in progress): any blocked-side intent or same-side blinker rejects at > 0.6.
  state = _ch_state(lane=8)
  for raw, flags, blinkers, rejected in ((_big_raw({2: .9}), 12, (False, False), True), (_big_raw(), 0, (False, True), True),
                                         (_big_raw({6: .9}), 12, (False, False), True), (_big_raw({4: .4}), 12, (False, False), False),
                                         (_big_raw({2: .9}), 0, (False, False), False)):
    frames = _ChFrames(monkeypatch)
    assert frames.step(state, raw, flags, blinkers, classify=False)[0] == ('off' if rejected else 'big')


def test_ch_big_gate_hysteresis_and_resets(monkeypatch):
  no_lanes, clear = _ch_state(lane=3), _ch_state(lane=10)
  assert not (no_lanes.laneChangeLeftAllowed or no_lanes.laneChangeRightAllowed)
  frames = _ChFrames(monkeypatch)
  sources = [frames.step(no_lanes, _big_raw({4: p}))[0] for p in (.5, .7, .5, .41, .39, .5)]
  assert sources == ['big', 'off', 'off', 'off', 'big', 'big']  # enter above 0.6, release only below 0.4

  def latched(frames):
    assert frames.step(no_lanes, _big_raw({4: .7}))[0] == 'off'

  for reset in ("unblocked", "nav_inactive", "no_reply"):
    frames = _ChFrames(monkeypatch)
    latched(frames)
    if reset == "unblocked":
      assert frames.step(clear, _big_raw({4: .5}))[0] == 'big'
    elif reset == "nav_inactive":
      assert frames.step(no_lanes, _big_raw({4: .5}), flags=0)[0] == 'big'
    else:
      assert frames.step(no_lanes)[0] == 'timeout'  # no big output to evaluate
    assert frames.step(no_lanes, _big_raw({4: .5}))[0] == 'big', reset  # the latch was reset


def test_ch_big_gate_keeps_blendful_yielded_on_rejected_navigation_frames(monkeypatch):
  # Junction approach with phone navigation active: a CH-rejected big frame must not turn Blendful back on.
  no_lanes = _ch_state(lane=3)
  frames = _ChFrames(monkeypatch)
  assert frames.step(no_lanes, _big_raw({2: .9})) == ('big', False)  # turn intent under NO_LANES: accepted, yielded
  assert frames.step(no_lanes, _big_raw({4: .9})) == ('off', False)  # rejected: nav is still active, still yielded
  assert frames.latch.navigation_flags(frames.t_eof) == 0  # the rejection cleared the latch's flags
  assert frames.step(no_lanes, _big_raw({2: .9}), flags=0) == ('big', True)  # navigation over: Blendful may center
  assert frames.step(no_lanes) == ('timeout', True)


def test_modeld_ch_big_gate_wiring_source():
  from pathlib import Path
  src = (Path(__file__).parents[1] / "modeld.py").read_text()
  assert "reject_big=ch_gate.frame(" in src
  assert "blendful_active and not ch_gate.nav_active" in src
  assert "latch.navigation_flags(meta_main.timestamp_eof) & 8) if latch is not None else False" in src


def _started_lane_change(right=True):
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
  dh = DesireHelper()
  dh.alc.update_params = lambda: None
  dh.alc.lane_change_set_timer = AutoLaneChangeMode.HALF_SECOND
  dh.alc.lane_change_recheck = True
  dh.lane_turn_controller.update_params = lambda: None
  dh.lane_turn_controller.enabled = False
  cs = SimpleNamespace(vEgo=15., leftBlinker=not right, rightBlinker=right, leftBlindspot=False, rightBlindspot=False,
                       brakePressed=False, steeringPressed=False, steeringTorque=0.)
  for _ in range(40):
    dh.update(cs, True, 1., lane_change_speed_min=0.)
    if dh.lane_change_state == log.LaneChangeState.laneChangeStarting:
      return dh, cs
  raise AssertionError("lane change never started")


def _modeld_lane_change_frame(frames, dh, cs, state, raw, flags=0):
  """One modeld frame: CH sides from DH state BEFORE update_desire_helper, the phone big-model gate, then DH.update."""
  from openpilot.sunnypilot.modeld_v2.ch_big_gate import ch_blocked_sides
  sides = ch_blocked_sides(True, state, dh, cs.vEgo, dh.desire)
  source, _ = frames.step(state, raw, flags, (cs.leftBlinker, cs.rightBlinker), sides=sides)
  dh.update(cs, True, 1., lane_change_speed_min=0., left_obstacle=state.laneChangeLeftObstacle,
            right_obstacle=state.laneChangeRightObstacle)
  return sides, source


def test_ch_big_gate_lane_change_point_of_no_return_matches_desire_helper(monkeypatch):
  """modeld + DesireHelper + ChBigGate agree on the exact cutoff frame: before it a same-side obstacle rejects the phone
  model and aborts the lane change on the same frame; from it on neither happens."""
  from openpilot.common.realtime import DT_MDL
  from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_RECHECK_TIME_MAX
  right_obstacle = _ch_state(lane=30)
  assert right_obstacle.laneChangeRightObstacle and not right_obstacle.laneChangeLeftObstacle
  outcomes = []
  for clean in range(int(LANE_CHANGE_RECHECK_TIME_MAX / DT_MDL) + 5):
    dh, cs = _started_lane_change()
    frames = _ChFrames(monkeypatch)
    for _ in range(clean):  # clear frames: phone model drives
      assert _modeld_lane_change_frame(frames, dh, cs, _ch_state(), _big_raw())[1] == 'big'
    abortable = dh.in_abortable_lane_change
    sides, source = _modeld_lane_change_frame(frames, dh, cs, right_obstacle, _big_raw())
    aborted = dh.lane_change_state == log.LaneChangeState.preLaneChange
    assert sides[1] is None  # a lane change in progress keeps the strict (unclassified) veto
    assert (source == 'off') == aborted == abortable, (clean, source, dh.lane_change_state)
    outcomes.append(abortable)
    if not abortable:
      # Committed: the obstacle persists, the phone model keeps driving the active side and the lane change continues.
      for _ in range(10):
        sides, source = _modeld_lane_change_frame(frames, dh, cs, right_obstacle, _big_raw())
        assert sides[0] == (False, False) and source == 'big'
        assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert True in outcomes and False in outcomes
  assert outcomes == sorted(outcomes, reverse=True)  # one cutoff: abortable frames, then committed frames


def test_ch_blocked_sides_past_cutoff_guards_opposite_side_and_never_uses_permission(monkeypatch):
  from openpilot.common.realtime import DT_MDL
  from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_RECHECK_TIME_MAX
  from openpilot.sunnypilot.modeld_v2.ch_big_gate import ch_blocked_sides
  left_obstacle, both_obstacle, slow_right, solid = _ch_state(lane=29), _ch_state(lane=14), _ch_state(request=21), _ch_state(auto=27)
  assert not (slow_right.laneChangeRightAllowed or slow_right.laneChangeRightObstacle)
  for right in (True, False):
    dh, cs = _started_lane_change(right)
    assert dh.in_abortable_lane_change
    # Before the cutoff every physical obstacle side is guarded; permission-only blocks never are mid-lane-change.
    assert ch_blocked_sides(True, both_obstacle, dh, cs.vEgo, dh.desire) == ((True, True), None)
    assert ch_blocked_sides(True, slow_right, dh, cs.vEgo, dh.desire) == ((False, False), None)
    assert ch_blocked_sides(True, solid, dh, cs.vEgo, dh.desire) == ((False, False), None)
    assert ch_blocked_sides(False, both_obstacle, dh, cs.vEgo, dh.desire) == ((False, False), None)
    while dh.in_abortable_lane_change:
      dh.update(cs, True, 1., lane_change_speed_min=0.)
    assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert dh.lane_change_timer >= LANE_CHANGE_RECHECK_TIME_MAX - DT_MDL
    # Committed: only the active side is released; the opposite side stays guarded, and no laneChange*Allowed fallback.
    assert ch_blocked_sides(True, both_obstacle, dh, cs.vEgo, dh.desire) == (((False, True) if not right else (True, False)), None)
    assert ch_blocked_sides(True, slow_right, dh, cs.vEgo, dh.desire) == ((False, False), None)
    assert ch_blocked_sides(True, solid, dh, cs.vEgo, dh.desire) == ((False, False), None)
  # Committed right lane change: a left obstacle still rejects a phone frame that wants to go left (nav intent > 0.6).
  dh, cs = _started_lane_change(True)
  while dh.in_abortable_lane_change:
    dh.update(cs, True, 1., lane_change_speed_min=0.)
  frames = _ChFrames(monkeypatch)
  sides = ch_blocked_sides(True, left_obstacle, dh, cs.vEgo, dh.desire)
  assert sides == ((True, False), None)
  assert frames.step(left_obstacle, _big_raw({3: .9}), 12, (False, True), sides=sides)[0] == 'off'
  frames = _ChFrames(monkeypatch)
  assert frames.step(left_obstacle, _big_raw(), 0, (False, True), sides=sides)[0] == 'big'
  # Outside a lane change the classified laneChange*Allowed veto is unchanged.
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  idle = DesireHelper()
  idle.lane_turn_controller.enabled = False
  sides = ch_blocked_sides(True, slow_right, idle, 15., log.Desire.none)
  assert sides[0] == (False, True) and sides[1] is not None and sides[1].requestStatus == 21


def test_modeld_uses_ch_blocked_sides_source():
  from pathlib import Path
  src = (Path(__file__).parents[1] / "modeld.py").read_text()
  assert "ch_blocked_sides(sp_fresh, sp_state, DH, cs.vEgo, desire)" in src
  assert "elif in_lane_change:" not in src


def test_committed_lane_change_survives_turn_band_dip(monkeypatch):
  """Slowing into the junction-turn speed band after the 1.0 s cutoff must not reject the phone model or abort the lane change."""
  from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_TIME_MAX
  right_obstacle = _ch_state(lane=30)
  assert right_obstacle.laneChangeRightObstacle and right_obstacle.laneTurnRightBlocked
  dh, cs = _started_lane_change(right=True)
  dh.lane_turn_controller.enabled = True
  dh.lane_turn_controller.lane_turn_value = 8.5
  frames = _ChFrames(monkeypatch)
  while dh.in_abortable_lane_change:
    assert _modeld_lane_change_frame(frames, dh, cs, _ch_state(), _big_raw())[1] == 'big'
  assert dh.in_committed_lane_change
  # Dip below the turn speed threshold with a fresh right obstacle: the committed lane change finishes without a turn or source swap.
  cs.vEgo = 5.0
  for _ in range(5):
    sides, source = _modeld_lane_change_frame(frames, dh, cs, right_obstacle, _big_raw())
    assert sides == ((False, False), None)
    assert source == 'big'
    assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert dh.desire == log.Desire.laneChangeRight
  # Normal completion (prob drops below 0.02) still exits laneChangeStarting cleanly.
  dh.update(cs, True, 0.0, lane_change_speed_min=0.)
  assert dh.lane_change_state != log.LaneChangeState.laneChangeStarting
  # Disengagement and timeout still cancel a committed lane change even in the turn band.
  for reason in ('disengage', 'timeout'):
    dh, cs = _started_lane_change(right=True)
    dh.lane_turn_controller.enabled = True
    dh.lane_turn_controller.lane_turn_value = 8.5
    while dh.in_abortable_lane_change:
      dh.update(cs, True, 1., lane_change_speed_min=0.)
    cs.vEgo = 5.0
    if reason == 'timeout':
      dh.lane_change_timer = LANE_CHANGE_TIME_MAX + 0.1
      dh.update(cs, True, 1., lane_change_speed_min=0.)
    else:
      dh.update(cs, False, 1., lane_change_speed_min=0.)
    assert dh.lane_change_state == log.LaneChangeState.off, reason
  # Before the cutoff, dipping into the turn band still hands off to the turn band as before.
  dh, cs = _started_lane_change(right=True)
  dh.lane_turn_controller.enabled = True
  dh.lane_turn_controller.lane_turn_value = 8.5
  assert dh.in_abortable_lane_change and not dh.in_committed_lane_change
  cs.vEgo = 5.0
  sides, source = _modeld_lane_change_frame(frames, dh, cs, right_obstacle, _big_raw())
  assert sides == ((False, True), None) and source == 'off'
  assert dh.lane_change_state == log.LaneChangeState.off


def test_recheck_off_disables_early_active_side_big_model_veto(monkeypatch):
  """With LaneChangeRecheck off, an early same-side CH obstacle neither aborts DesireHelper nor vetoes the phone model."""
  from openpilot.sunnypilot.modeld_v2.ch_big_gate import ch_blocked_sides
  both_obstacle = _ch_state(lane=14)
  for right in (True, False):
    dh, cs = _started_lane_change(right=right)
    dh.alc.lane_change_recheck = False
    assert not dh.in_abortable_lane_change and not dh.in_committed_lane_change
    # Active side is not vetoed; opposite side stays guarded.
    assert ch_blocked_sides(True, both_obstacle, dh, cs.vEgo, dh.desire) == (((True, False) if right else (False, True)), None)
    frames = _ChFrames(monkeypatch)
    same_obstacle = _ch_state(lane=30 if right else 29)
    sides, source = _modeld_lane_change_frame(frames, dh, cs, same_obstacle, _big_raw())
    assert sides == ((False, False), None) and source == 'big'
    assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
    # With LaneChangeRecheck on, the same early obstacle aborts DesireHelper and vetoes the phone model on the same frame.
    dh_on, cs_on = _started_lane_change(right=right)
    dh_on.alc.lane_change_recheck = True
    assert dh_on.in_abortable_lane_change
    frames_on = _ChFrames(monkeypatch)
    sides_on, source_on = _modeld_lane_change_frame(frames_on, dh_on, cs_on, same_obstacle, _big_raw())
    assert sides_on[0][1 if right else 0] and source_on == 'off'
    assert dh_on.lane_change_state == log.LaneChangeState.preLaneChange
