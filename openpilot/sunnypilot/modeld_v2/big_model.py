# 大模型 outputs[0:2066) 解析 + 逐帧择优纯逻辑。
# 择优口径：优先大模型、小模型兜底、运行时性能优先（结果一到就发不等截止、
# 不重试不补发）；无感切换 = 全头交叉淡入（SourceBlender）+ action 共用同一 smooth 平滑链。
# slices = MODEL_ABI §5 原始输出布局，裁掉 hidden_state/pad（状态在推理服务器，见 research 02）。
import math
import threading
import time
from collections import deque
from collections.abc import Callable
from statistics import median
from typing import NamedTuple

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, get_curvature_from_plan, should_stop, smooth_value
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.sunnypilot.common.clock import boottime_ns
from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser

BIG_OUTPUT_LEN = 2066
BIGMODELD_STAGE_FIELDS = ('captureMs', 'warpMs', 'pairWaitMs', 'encodeMs', 'sendMs', 'replyWaitMs', 'phoneTotalMs')
# BigModelReply.flags：手机新建序列 / t-4 用了零图（chipmunk bgm1_server.cpp）
REPLY_FLAG_SEQ_RESET = 1 << 0
REPLY_FLAG_ZERO_PAIR = 1 << 1
_PARSER = Parser()

# timestamp_eof = 内核 SOF 时间戳（CLOCK_BOOTTIME）+ 传感器读出时间（camerad 推算）；与它比较的"现在"必须同钟，
# time.monotonic 不含挂起时长，设备挂起过就整体偏移。macOS 无 BOOTTIME（同 common/timing.h）
nanos_since_boot = boottime_ns


def ms_since_eof(timestamp_eof: int) -> float:
  """现在 − timestamp_eof（ms），与 timestamp_eof 同 BOOTTIME 时钟。"""
  return (nanos_since_boot() - timestamp_eof) / 1e6

BIG_OUTPUT_SLICES: dict[str, slice] = {
  'lane_lines': slice(0, 528),
  'lane_lines_prob': slice(528, 536),
  'road_edges': slice(536, 800),
  'meta': slice(800, 855),
  'desire_pred': slice(855, 887),
  'pose': slice(887, 899),
  'wide_from_device_euler': slice(899, 905),
  'road_transform': slice(905, 917),
  'plan': slice(917, 1907),
  'lead': slice(1907, 2051),
  'lead_prob': slice(2051, 2054),
  'desire_state': slice(2054, 2062),
  'action': slice(2062, 2066),
}


def parse_big_outputs(raw: np.ndarray) -> dict[str, np.ndarray]:
  """raw = REPLY outputs[0:2066) f32；返回与小模型 outputs_dict 同构的解析结果。"""
  assert raw.shape == (BIG_OUTPUT_LEN,), f"bad big outputs shape {raw.shape}"
  outs = {k: raw[v][np.newaxis] for k, v in BIG_OUTPUT_SLICES.items()}
  return _PARSER.parse_outputs(outs)


class FrameDelayEstimator:
  """Camera EOF to model publication in milliseconds for frames with a phone reply deadline."""
  def __init__(self):
    self._samples: deque[float] = deque(maxlen=100)
    self.value = 50.

  def update(self, eof_to_publish_ms: float) -> None:
    self._samples.append(eof_to_publish_ms)
    self.value = min(max(median(self._samples), 10.), 100.)


PHONE_MIN_LAT_CONTROL_SPEED = 0.3
PHONE_LONG_SMOOTH_SECONDS = 0.3
PHONE_LONG_RELEASE_SMOOTH_SECONDS = 0.1  # recovering from braking (obstacle cleared, mid-turn) releases faster
PHONE_LAT_SMOOTH_BP = [2.0, 6.0, 10.0]   # m/s
PHONE_LAT_SMOOTH_V = [0.12, 0.06, 0.0]   # s: low-speed turns get a short curvature filter, none at cruise


def get_phone_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                                lat_action_t: float, long_action_t: float, v_ego: float,
                                blendful: Callable[[float], float] | None = None,
                                max_curvature: float | None = None) -> log.ModelDataV2.Action:
  """Phone big-model action: same max(2.5, v_ego)^2 action scaling as the local model (stock 1.0 m/s overshot low-speed
  turns past the EPAS angle limit), optional steering-limit clip, speed-tapered curvature smoothing, faster brake release."""
  if 'action' not in model_output:
    plan = model_output['plan'][0]
    raw_accel = get_accel_from_plan(plan[:, Plan.VELOCITY][:, 0], plan[:, Plan.ACCELERATION][:, 0], ModelConstants.T_IDXS,
                                    action_t=long_action_t)
    desired_curvature = get_curvature_from_plan(plan[:, Plan.T_FROM_CURRENT_EULER][:, 2], plan[:, Plan.ORIENTATION_RATE][:, 2],
                                                ModelConstants.T_IDXS, v_ego, lat_action_t)
  else:
    raw_accel = model_output['action'][0, 1]
    desired_curvature = model_output['action'][0, 0] / (max(2.5, v_ego))**2
  raw_accel = float(raw_accel)
  desired_curvature = float(desired_curvature)
  if blendful is not None:
    desired_curvature += float(blendful(desired_curvature))
  if max_curvature is not None:
    desired_curvature = float(np.clip(desired_curvature, -max_curvature, max_curvature))

  stop = should_stop(v_ego, raw_accel)
  prev_accel = float(prev_action.desiredAcceleration)
  if not math.isfinite(prev_accel):
    prev_accel = raw_accel
  normal_accel = smooth_value(raw_accel, prev_accel, PHONE_LONG_SMOOTH_SECONDS)
  if prev_accel < 0.0 and raw_accel > prev_accel:
    # Unwind braking faster toward 0, but never exceed the normal 0.30 s filter above 0 (prevents positive noise bias).
    desired_accel = min(smooth_value(raw_accel, prev_accel, PHONE_LONG_RELEASE_SMOOTH_SECONDS), max(0.0, normal_accel))
  else:
    desired_accel = normal_accel

  prev_curv = float(prev_action.desiredCurvature)
  if not math.isfinite(prev_curv):
    prev_curv = desired_curvature
  if v_ego > PHONE_MIN_LAT_CONTROL_SPEED:
    lat_tau = float(np.interp(v_ego, PHONE_LAT_SMOOTH_BP, PHONE_LAT_SMOOTH_V))
    desired_curvature = smooth_value(desired_curvature, prev_curv, lat_tau)
  else:
    desired_curvature = prev_curv
  if max_curvature is not None:
    desired_curvature = float(np.clip(desired_curvature, -max_curvature, max_curvature))

  return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature), desiredAcceleration=float(desired_accel),
                                shouldStop=bool(stop))


class SourceBlender:
  """全头交叉淡入：w=1 直通大模型输出、w=0 直通小模型输出，切换沿 fade_frames 线性过渡。

  兜底帧没有当帧大模型输出，淡出腿用最近一次大模型输出（hold），保证过渡连续；
  满权重时先 hold_frames 帧原样保持最近大模型输出（手机 1-3 帧超时抖动不混入无导航小模型），之后才淡出。
  稳定态不做任何滤波（性能优先：直通原值）。
  """
  def __init__(self, fade_frames: int = 10, hold_frames: int = 3):  # 10 帧 = 0.5 s、3 帧 = 150 ms @20 Hz
    self._fade_frames = max(1, int(fade_frames))
    self._fade_step = 0
    self._hold_frames = hold_frames
    self._missed = 0
    self.w = 0.0
    self.last_fresh = False
    self.big_last: dict[str, np.ndarray] | None = None

  def step(self, small: dict[str, np.ndarray], big: dict[str, np.ndarray] | None) -> dict[str, np.ndarray]:
    self.last_fresh = big is not None
    if big is not None:
      self._missed = 0
      self.big_last = big
      self._fade_step = min(self._fade_frames, self._fade_step + 1)
      leg = big
    else:
      if self.big_last is not None and self._fade_step >= self._fade_frames and self._missed < self._hold_frames:
        self._missed += 1
      else:
        self._fade_step = max(0, self._fade_step - 1)
      leg = self.big_last
    self.w = self._fade_step / self._fade_frames
    if leg is None or self._fade_step <= 0:
      return small
    if self._fade_step >= self._fade_frames:
      return leg
    out = {}
    for k, v in small.items():
      lv = leg.get(k)
      out[k] = v * (1.0 - self.w) + lv * self.w if lv is not None and lv.shape == v.shape else v
    return out


class _Reply(NamedTuple):
  t_eof: int
  outputs: np.ndarray
  eof_to_reply_ms: float
  arrival_ns: int
  warming: bool = False
  flags: int = 0


class BigReplyLatch:
  """bigModelReply 后台接收闩。

  读线程独立于 model.run()：收帧即盖真实到达时刻并缓存最新一帧（按 tEof 匹配），
  到达 − tEof = REPLY 往返，只进 bigLatencyMs 遥测、不参与截止计算（截止 = tEof + 固定宽限）；主线程
  wait_for 要么零等待拿到已到的 REPLY，要么等 Condition 到 deadline。链路 alive_s
  内没回音就只捡不等，保 20 Hz 不塌（不 modeldLagging）；一有回音自恢复。
  只缓存最新一帧（msgq 语义，不重试不补发），迟到旧帧不参与匹配。
  """
  def __init__(self, make_submaster, alive_s: float = 2.0, warmup_replies: int = 0):
    self.alive_s = alive_s
    self._warmup_replies = warmup_replies  # 手机新建序列后头 N 个 REPLY 不用（模型时序状态刚清空）
    self._replies_since_reset = warmup_replies
    self._cv = threading.Condition()
    self._last: _Reply | None = None
    self._accepted_navigation = (0, 0)
    self._last_seen = 0.0
    self._gave_up_t_eof = 0   # 最近一帧没用上 REPLY 的 tEof；tEof ≤ 它的 REPLY 一到就是迟到
    self._late_count = 0
    self._late_ms = 0.
    self._stages: dict[str, float] | None = None
    threading.Thread(target=self._run, args=(make_submaster,), daemon=True).start()

  def _on_reply(self, t_eof: int, outputs: np.ndarray, arrival_ns: int,
                stages: dict[str, float] | None = None, flags: int = 0) -> None:
    eof_to_reply_ms = (arrival_ns - t_eof) / 1e6
    with self._cv:
      self._replies_since_reset = 0 if flags & REPLY_FLAG_SEQ_RESET else self._replies_since_reset + 1
      warming = bool(flags & REPLY_FLAG_ZERO_PAIR) or self._replies_since_reset < self._warmup_replies
      if t_eof <= self._gave_up_t_eof:
        self._late_count += 1
        self._late_ms = eof_to_reply_ms
      self._last = _Reply(t_eof, outputs, eof_to_reply_ms, arrival_ns, warming, flags)
      self._last_seen = time.monotonic()
      if stages is not None:
        # 已知限制：一帧周期内到两个 REPLY 只留最新的分段（罕见）
        self._stages = stages
      self._cv.notify_all()

  def _run(self, make_submaster) -> None:
    # Linux msgq sends its wakeup signal to the thread that registered the subscriber.
    sm = make_submaster()
    while True:
      sm.update(1000)
      if not sm.updated['bigModelReply']:
        continue
      r = sm['bigModelReply']
      if len(r.outputs) < BIG_OUTPUT_LEN:  # 畸形帧别让 modeld 崩在路上
        continue
      # Arrival = bigmodeld publish time (logMonoTime, same BOOTTIME as tEof). This thread can wake late
      # while modeld's main thread holds the GIL; stamping here would turn on-time REPLYs into 'late'.
      now_ns = nanos_since_boot()
      published_ns = getattr(sm, 'logMonoTime', {}).get('bigModelReply', 0)
      arrival_ns = published_ns if 0 < published_ns <= now_ns else now_ns
      s = r.stages
      stages = {k: getattr(s, k) for k in BIGMODELD_STAGE_FIELDS}
      self._on_reply(r.tEof, np.array(r.outputs, dtype=np.float32)[:BIG_OUTPUT_LEN], arrival_ns, stages, r.flags)

  def link_alive(self) -> bool:
    return time.monotonic() - self._last_seen < self.alive_s

  def navigation_flags(self, t_eof: int) -> int:
    with self._cv:
      accepted_eof, flags = self._accepted_navigation
      return flags if accepted_eof == t_eof else 0

  def clear_navigation(self, t_eof: int) -> None:
    with self._cv:
      if self._accepted_navigation[0] == t_eof:
        self._accepted_navigation = (0, 0)

  def wait_for(self, t_eof: int, deadline_ns: int) -> tuple[np.ndarray | None, float, str]:
    """要 tEof 匹配的当帧 REPLY：已到且按时立即返回（零等待），否则等到 deadline。
    返回 (outputs[2066) f32, REPLY 往返 ms, 'big')；超时 (None, 0., 'timeout')、迟到 (None, 0., 'late')；
    手机刚新建序列的 REPLY 按时到也不用：(None, REPLY 往返 ms, 'warmup')。
    结果一到就发，不等截止。
    """
    with self._cv:
      while True:
        r = self._last
        if r is not None and r.t_eof == t_eof:
          if r.arrival_ns <= deadline_ns:
            if r.warming:
              return None, r.eof_to_reply_ms, 'warmup'
            self._accepted_navigation = (t_eof, r.flags & 12)
            return r.outputs, r.eof_to_reply_ms, 'big'
          # 票面「按截止时刻择优」：迟到 REPLY（往返超预算）已在手也不用，落小模型兜底
          self._gave_up_t_eof = t_eof
          self._late_count += 1
          self._late_ms = r.eof_to_reply_ms
          return None, 0., 'late'
        now_ns = nanos_since_boot()
        if now_ns >= deadline_ns:
          self._gave_up_t_eof = t_eof
          return None, 0., 'timeout'
        self._cv.wait((deadline_ns - now_ns) / 1e9)

  def take_stages(self) -> dict[str, float] | None:
    """取走上次 take 以来最新收到的 REPLY 的 C4 分段（ModelDataV2SP.BigStageTimes 字段名 → ms）；没有 = None。"""
    with self._cv:
      stages, self._stages = self._stages, None
      return stages

  def take_late_replies(self) -> tuple[int, float]:
    """取走自上次 take 起截止后才到的 REPLY：(个数, 最近一个的往返 ms)，每个只计一次；(0, 0.) = 没有迟到。"""
    with self._cv:
      late = (self._late_count, self._late_ms)
      self._late_count, self._late_ms = 0, 0.
      return late


class FrameSelection(NamedTuple):
  model_output: dict[str, np.ndarray]
  big_output: dict[str, np.ndarray] | None
  eof_to_reply_ms: float
  desired_curvature: float
  desired_acceleration: float
  should_stop: bool
  source: str          # ModelDataV2SP.BigSource
  deadline_ms: float   # 等 REPLY 的截止（相对 eof），0 = 没等


def select_frame(small_output: dict[str, np.ndarray], *, latch, enabled: bool, run_count: int,
                 timestamp_eof: int, deadline_after_eof_ms: float, warmup_frames: int,
                 current_time_ns: Callable[[], int],
                 blender: SourceBlender, action_for: Callable, action_t: tuple[float, float],
                 parse_outputs: Callable[[np.ndarray], dict[str, np.ndarray]] = parse_big_outputs) -> FrameSelection:
  """Choose, blend, and derive this frame's action through one host-testable seam.

  ``latch`` and ``action_for`` are the runtime adapters; the policy needs no
  msgq, Cap'n Proto, model runner, or GPU to test.
  """
  raw: np.ndarray | None = None
  eof_to_reply_ms = deadline_ms = 0.
  source = 'off' if not enabled else 'warmup'
  if enabled and run_count > warmup_frames:
    deadline_ms = deadline_after_eof_ms  # 截止 = timestamp_eof + 固定宽限（modeld.BIG_REPLY_DEADLINE_MS）
    deadline_ns = timestamp_eof + int(deadline_ms * 1e6)
    alive = latch.link_alive()
    if not alive:
      deadline_ns = current_time_ns()
      deadline_ms = 0.
    raw, eof_to_reply_ms, source = latch.wait_for(timestamp_eof, deadline_ns)
    if not alive and raw is None:
      source = 'linkDown'
  if raw is not None and (not np.all(np.isfinite(raw)) or not np.any(raw)):
    raw = None
    source = 'zeroOutput'
    latch.clear_navigation(timestamp_eof)

  big_output = parse_outputs(raw) if raw is not None else None
  model_output = blender.step(small_output, big_output)
  big_leg = big_output if big_output is not None else blender.big_last
  action = action_for(big_leg, *action_t) if big_leg is not None and blender.w >= 1.0 else action_for(small_output, *action_t)
  curvature = action.desiredCurvature
  acceleration = action.desiredAcceleration
  should_stop = action.shouldStop
  if big_leg is not None and 0.0 < blender.w < 1.0:
    big_action = action_for(big_leg, *action_t)
    weight = blender.w
    curvature = (1. - weight) * curvature + weight * big_action.desiredCurvature
    acceleration = (1. - weight) * acceleration + weight * big_action.desiredAcceleration
    should_stop = big_action.shouldStop if weight >= 0.5 else should_stop
  return FrameSelection(model_output, big_output, eof_to_reply_ms, curvature, acceleration, should_stop,
                        source, deadline_ms)
