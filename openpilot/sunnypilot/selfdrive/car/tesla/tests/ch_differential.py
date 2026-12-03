"""Deterministic differential recorder for the Tesla CH lane-change / turn-signal stack.

A fixed-seed generator drives many short random sequences through TeslaCardAdapter (wired + BLE CH frames, native 0x39B, stalk frames,
carState / carControl / SubMaster context) and records, per step, everything the stack publishes or sends plus what its consumers
(DesireHelper, lane_change_alert, phonelinkd side-open, ch_lane_overlay lane-open, ch_lane_gate verdict helpers) compute from it.
Use it to prove a refactor is behavior-preserving:

  python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_differential --out BASELINE.json     # prints sha256=<hex> steps=<n>
  python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_differential --compare BASELINE.json # exit 1 on any difference

Fields that exist only in the new run are ignored (a refactor may publish more); a baseline field that changed or vanished is a difference.
Every call into production code lives in the ADAPTER section: a refactor that renames things edits only that section.
"""
import argparse
import hashlib
import json
import math
import random
import sys
from types import SimpleNamespace
from unittest.mock import Mock

from opendbc.car.tesla.teslacan import tesla_checksum
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.cereal import messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import CH_ADDRESSES, CH_BUS1_REMAP
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import (auto_frame, car_log_frame, das_status_frame, intent_frame, lane_frame,
                                                                       status2_frame, visual_frame)
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_turn_signals import stock, warning
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_tesla_ch_overtake import lanes_frame, mux4_frame

SEED, SEQUENCES, STEPS_MIN, STEPS_MAX = 20260503, 60, 50, 90
BASE = 10_000_000_000
MS = 1_000_000
CH = 64  # card_adapter.CH_BLE_SOURCE: the source tag the test_ch_can builders put on CH frames
REMAP_BY_ID = {v: k for k, v in CH_BUS1_REMAP.items()}


# ===================================================== ADAPTER: every call into production code =====================================================
# A refactor that renames / moves production entry points updates this section only; the generator and the comparison never import production.

class FakeParams:
  """The params card_adapter.service_params reads; values chosen per sequence."""

  def __init__(self, lane_turn_desire):
    self.values = {"NavLaneChange": True, "TeslaChCan": True, "BydRouteLaneSignals": True, "TeslaAutoOvertake": True,
                   "LaneTurnDesire": lane_turn_desire, "LaneTurnValue": 10, "TeslaAutoOvertakeMinSpeedKph": 20,
                   "TeslaLaneNearSideDistance": 3}

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    return self.values.get(key, True if key.startswith("TeslaLane") else None)


class SubMasterStub(dict):
  """SubMaster stand-in for the arbiter / gate: logMonoTime is the only freshness clock and shares the CAN clock."""

  def __init__(self):
    super().__init__(modelDataV2SP=SimpleNamespace(navLaneChange=0, navigationActive=False, navigationModel=False),
                     modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState="off", laneChangeDirection="none"),
                                             action=SimpleNamespace(desiredCurvature=0.0, shouldStop=False)),
                     navStateSP=None, routeLaneAdvice=None)
    self.valid = {"modelDataV2SP": True, "modelV2": True, "navStateSP": False, "routeLaneAdvice": False}
    self.updated = {"modelDataV2SP": False}
    self.logMonoTime = {"modelDataV2SP": BASE, "modelV2": BASE, "navStateSP": 0, "routeLaneAdvice": 0}


class DesireSM(dict):
  def __init__(self, fresh_sp, fresh_controls, **kw):
    super().__init__(**kw)
    self.fresh_sp, self.fresh_controls = fresh_sp, fresh_controls

  def all_checks(self, services):
    return self.fresh_sp if services == ["carStateSP"] else self.fresh_controls


def build_stack(cfg, sm):
  """(adapter, desire_helper) configured through the params path: NavLaneChange, TeslaChCan, BydRouteLaneSignals, TeslaAutoOvertake, LaneTurnDesire."""
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
  car_interface = SimpleNamespace(CS=None, CP_SP=SimpleNamespace(flags=int(TeslaFlagsSP.CH_TURN_SIGNAL)))
  adapter = TeslaCardAdapter("tesla", car_interface, sm)
  adapter.ambient = Mock()
  adapter.ambient.take_can_sends.side_effect = lambda _: []
  adapter.service_params(FakeParams(cfg["lane_turn_desire"]))
  adapter._apply_pending_config()
  dh = DesireHelper()
  dh.alc.update_params = dh.lane_turn_controller.update_params = lambda: None
  dh.alc.lane_change_set_timer, dh.alc.lane_change_recheck, dh.alc.lane_change_bsm_delay = cfg["alc_timer"], cfg["recheck"], cfg["bsm_delay"]
  dh.lane_turn_controller.enabled = cfg["lane_turn_desire"]
  dh.lane_turn_controller.lane_turn_value = 10 * 0.44704
  return adapter, dh


def observe(adapter, t, can_frames, ble_frames, ble_invalid):
  from openpilot.sunnypilot.selfdrive.car.tesla.ch_can_bled import ble_message
  messages = [ble_message("ESP32", {"id": a, "data": d, "flags": 0, "source_ms": 0}, t) for a, d in ble_frames]
  if ble_invalid:
    messages.append(ble_message("ESP32", None, 0))
  adapter.observe_can([(t, can_frames)], now_ns=t, ble_messages=messages)


def control(adapter, cs, cc, t):
  return [[s.address, bytes(s.dat).hex(), s.src] for s in adapter.control_sends(cs, cc, t, t)]


def publish(adapter, t):
  state = messaging.new_message("carStateSP").carStateSP
  adapter.publish_state(state, t, t)
  return state


def published_fields(state):
  """Every field publish_state wrote that the consumers read."""
  out = {name: bool(getattr(state, name)) for name in ("laneChangeLeftAllowed", "laneChangeRightAllowed", "laneChangeLeftObstacle",
                                                       "laneChangeRightObstacle", "laneTurnLeftBlocked", "laneTurnRightBlocked")}
  out["gate"] = state.teslaLaneGate.to_dict()
  return out


def overtake_fields(adapter):
  ot = adapter.turn_signals.auto_overtake
  return {"state": int(ot.state), "reason": int(ot.reason), "direction": ot.direction}


def desire_fields(dh, sm, state, lane_change_prob, left_edge, right_edge, suppress):
  from openpilot.selfdrive.controls.lib.desire_helper import update_desire_helper
  update_desire_helper(dh, sm, "tesla", lane_change_prob, left_edge, right_edge, suppress_lane_turn=suppress)
  return {"state": int(dh.lane_change_state), "direction": int(dh.lane_change_direction), "desire": int(dh.desire),
          "turn": int(dh.lane_turn_direction), "timer": round(dh.lane_change_timer, 6)}


def alert_fields(state, cs, t, sp_age_ns, edges):
  from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import describe_lane_gate, lane_change_block_category
  from openpilot.sunnypilot.selfdrive.car.tesla.lane_change_alert import block_category, pre_lane_change_verdict, set_block_category
  out = {}
  for side, is_left in (("Left", True), ("Right", False)):
    verdict, category = pre_lane_change_verdict("tesla", state, t, t - sp_age_ns, is_left, not is_left, cs.leftBlindspot, cs.rightBlindspot,
                                                edges[0], edges[1])
    set_block_category(category)
    out[side] = {"verdict": verdict, "category": category, "stored": block_category(),
                 "gate_category": lane_change_block_category(state.teslaLaneGate, side),
                 "describe": [list(part) for part in describe_lane_gate(state.teslaLaneGate, side)]}
  return out


def phonelinkd_side_open(state, cs):
  """phonelinkd.sample_loop (lines ~86-87) builds this expression inline around the production ch_side_open: it cannot be called as one
  function, so the three clauses are repeated here and ch_side_open is phonelinkd's own import."""
  from openpilot.system.phonelinkd import ch_side_open
  g = state.teslaLaneGate
  return {"Left": bool(ch_side_open(state, "Left") and g.blindSpotClearLeft and not (cs.leftBlindspot or g.nearSideTargetLeft)),
          "Right": bool(ch_side_open(state, "Right") and g.blindSpotClearRight and not (cs.rightBlindspot or g.nearSideTargetRight))}


def overlay_lane_open(state, cs):
  try:
    from openpilot.selfdrive.ui.sunnypilot.onroad.ch_lane_overlay import _changeable
  except Exception as e:  # headless import failure: skipped, recorded so a compare notices a later change
    return {"skipped": type(e).__name__}
  left, right = _changeable({"carStateSP": state, "carState": cs}, state.teslaLaneGate)
  return {"Left": left, "Right": right}


def make_nav(maneuver, distance, rerouting, on_route, status, phone_ok, route_ok, has_nav):
  nav = messaging.new_message("navStateSP").navStateSP
  nav.phoneLocationOk, nav.routeOk, nav.hasNavState, nav.rerouting = phone_ok, route_ok, has_nav, rerouting
  nav.navState.maneuverType, nav.navState.distanceToManeuverM, nav.navState.onRoute = maneuver, distance, on_route
  nav.navState.status = status
  return nav


def with_checksum(address, data7):
  data = bytearray(data7) + b"\0"
  data[7] = tesla_checksum(address, SimpleNamespace(start_bit=56), data)
  return bytes(data)


# ===================================================== GENERATOR: no production imports below this line =====================================================

class Sticky:
  """A value that mostly persists: the realistic shape of vehicle state, so multi-step conditions (dwells, holds) can happen."""

  def __init__(self, rng, choices, p_change, weights=None):
    self.rng, self.choices, self.p, self.weights = rng, choices, p_change, weights
    self.value = self.pick()

  def pick(self):
    return self.rng.choices(self.choices, self.weights)[0] if self.weights else self.rng.choice(self.choices)

  def step(self):
    if self.rng.random() < self.p:
      self.value = self.pick()
    return self.value


ROAD_FRAMES = [bytes.fromhex("100000100000005a"), bytes.fromhex("100000102000007a"), bytes(8)]
# Benign value first: a drive-like sequence weights it up so multi-step conditions (dwells, pulses) can complete.
INTERESTING_LANE = [10, 8, 9, 3, 4, 14, 16, 29, 30, 36, 27, 28, 1, 0, 63]
INTERESTING_REQUEST = [0, 20, 21, 7, 8, 10, 12, 13, 15, 11, 16]
INTERESTING_AUTO = [8, 0, 6, 7, 9, 10, 1, 11, 12, 13, 14, 15, 16, 21, 22, 23, 24, 25, 26, 27, 31]


def benign_first(good, n, boost):
  """Weights putting `boost` on the first (benign) choice in a good sequence, uniform otherwise."""
  return [boost if good else 1] + [1] * (n - 1)


class Sequence:
  def __init__(self, rng, index):
    self.rng, self.index = rng, index
    r = rng.random
    self.cfg = {"lane_turn_desire": r() < 0.35, "alc_timer": rng.choice((0, 1, 2, 3)), "recheck": r() < 0.6, "bsm_delay": r() < 0.3}
    self.good = r() < 0.6  # a drive-like profile: steady plausible frames with random perturbation on top
    self.dt_max = rng.choice((120, 120, 200, 200, 600))
    self.wired_p = rng.choice((0.0, 0.5, 1.0))
    self.auto_counter = rng.randrange(16)
    self.stalk_counter = 0
    self.t = BASE + index * 100_000_000_000
    self.v = Sticky(rng, [0.0, 0.2, 3.0, 5.0, 7.5, 12.0, 20.0, 25.0, 30.0], 0.06, [1, 1, 1, 1, 1, 1, 3, 8, 3] if self.good else None)
    self.cruise = Sticky(rng, [60.0, 90.0, 110.0, 130.0], 0.03)
    self.blinker = Sticky(rng, ["none", "left", "right"], 0.05, [30, 1, 1] if self.good else [6, 2, 2])
    self.blind_l, self.blind_r = (Sticky(rng, [False, True], 0.05, [30 if self.good else 8, 1]) for _ in range(2))
    self.steer, self.gas, self.brake = (Sticky(rng, [False, True], 0.04, [60 if self.good else 9, 1]) for _ in range(3))
    self.can_valid = Sticky(rng, [True, False], 0.02, [30, 1])
    self.enabled, self.lat = Sticky(rng, [True, False], 0.02, [30, 1]), Sticky(rng, [True, False], 0.03, [20, 1])
    self.intent = Sticky(rng, ["none", "left", "right", "invalid"], 0.07, [6, 3, 3, 1] if self.good else [6, 2, 2, 1])
    self.lane = Sticky(rng, INTERESTING_LANE, 0.08, benign_first(self.good, len(INTERESTING_LANE), 25))
    self.request = Sticky(rng, INTERESTING_REQUEST, 0.1, benign_first(self.good, len(INTERESTING_REQUEST), 25))
    self.auto = Sticky(rng, INTERESTING_AUTO, 0.1, benign_first(self.good, len(INTERESTING_AUTO), 25))
    self.lead = Sticky(rng, [(40.0, 52.0, -5.0), (30.0, 0.0, -2.0), (0.0, 0.0, None), (80.0, 90.0, 0.0), (20.0, 0.0, -8.0)], 0.06,
                       benign_first(self.good, 5, 6))
    self.side = Sticky(rng, [(0.0, 0.0), (2.0, 0.0), (0.0, 2.5), (8.0, 0.0), (0.0, 0.625), (30.0, 40.0), (13.0, 14.0)], 0.1, benign_first(self.good, 7, 12))
    self.blind_raw = Sticky(rng, [(0, 0), (1, 0), (0, 2), (3, 3), (2, 1)], 0.1, benign_first(self.good, 5, 10))
    self.lanes = Sticky(rng, [(True, True, 60, 0, 0, 2, 2), (False, True, 60, 0, 0, 2, 2), (True, False, 60, 0, 0, 2, 2),
                              (True, True, 10, 0, 0, 2, 2), (True, True, 60, 3, 3, 2, 2), (True, True, 60, 2, 0, 2, 2),
                              (True, True, 60, 0, 2, 2, 2), (True, True, 60, 0, 0, 0, 1)], 0.07, [10 if self.good else 6, 2, 2, 1, 1, 1, 1, 1])
    self.road = Sticky(rng, [0, 0, 1, 2], 0.05)
    self.model_state = Sticky(rng, ["off", "preLaneChange", "laneChangeStarting", "laneChangeFinishing"], 0.06, [40 if self.good else 3, 1, 1, 1])
    self.model_dir = Sticky(rng, ["none", "left", "right"], 0.06)
    self.model_valid = Sticky(rng, [True, False], 0.03, [30, 1])
    self.nav_on = Sticky(rng, [True, False], 0.04, [8, 1])
    self.nav_state = Sticky(rng, [(15, 400), (15, 60), (15, 25), (10, 20), (10, 900), (8, 100), (4, 200), (255, 0xFFFFFFFF), (13, 0), (15, 0xFFFFFFFF)], 0.07)
    self.nav_flags = Sticky(rng, [(True, True, True, False, True, 2), (True, True, True, True, True, 2), (True, False, True, False, True, 2),
                                  (False, True, True, False, True, 2), (True, True, False, False, True, 2), (True, True, True, False, False, 2),
                                  (True, True, True, False, True, 1)], 0.05, [8, 1, 1, 1, 1, 1, 1])
    self.nav_age = Sticky(rng, [0, 0, 0, 700], 0.1)
    self.advice_dir = Sticky(rng, [0, 0, -1, 1], 0.05)
    self.advice_on = Sticky(rng, [True, False], 0.04, [8, 1])
    self.nav_lane = Sticky(rng, [0, 0, -1, 1], 0.05)
    self.fresh_sp, self.fresh_controls = Sticky(rng, [True, False], 0.02, [40, 1]), Sticky(rng, [True, False], 0.02, [40, 1])

  def noisy(self, address, frame):
    """Wrong checksum / counter bytes and wrong lengths on a share of frames."""
    r = self.rng.random()
    if r < 0.05:
      data = bytearray(frame)
      data[self.rng.randrange(len(data))] ^= 1 << self.rng.randrange(8)
      return bytes(data)
    if r < 0.08:
      return bytes(frame[:self.rng.randrange(0, 8)])
    return frame

  def ch_frames(self):
    """Randomly chosen CH frames for this step as (address, data)."""
    rng, frames = self.rng, []
    p = 0.55 if self.good else 0.25
    mux4 = None
    for address in CH_ADDRESSES:
      if rng.random() > (0.92 if self.good and address == 0x24A else p):
        continue
      if address == 0x24A:
        data = (intent_frame(self.intent.value) if rng.random() < 0.5 else visual_frame(self.intent.value, rng.randrange(16), rng.randrange(4)))[1]
      elif address == 0x238:
        data = with_checksum(0x238, ROAD_FRAMES[self.road.value][:7])
      elif address == 0x247:
        data = lane_frame(self.lane.value, self.request.value, noise=rng.random() < 0.5, alc=rng.randrange(16), report=rng.randrange(128))[1]
      elif address == 0x399:
        move = rng.random()
        if move < 0.08:
          self.auto_counter = (self.auto_counter - rng.randrange(0, 4)) & 15  # repeat or step back
        elif move < 0.2:
          self.auto_counter = (self.auto_counter + rng.randrange(2, 9)) & 15
        else:
          self.auto_counter = (self.auto_counter + 1) & 15
        data = auto_frame(self.auto.value, counter=self.auto_counter, blindspot=(rng.randrange(4), rng.randrange(4)))[1]
      elif address == 0x5D9:
        lead, second, vx = self.lead.value
        left, right = self.side.value
        mux = rng.choice((4, 4, 4, 0, 2, 3))
        data = (mux4_frame(lead, second, left, right, vx) if mux == 4 else car_log_frame(mux, 0, 0, rng.randrange(8), rng.randrange(16)))[1]
        mux4 = mux == 4
      elif address == 0x389:
        data = status2_frame(rng.randrange(256))[1]
      elif address == 0x239:
        left, right, view, lfork, rfork, lusage, rusage = self.lanes.value
        data = lanes_frame(left, right, view, rng.randrange(16), lfork, rfork, lusage, rusage)[1]
      else:  # 0x309 / 0x2F8 GPS
        data = bytes(rng.randrange(256) for _ in range(8))
      frames.append((address, self.noisy(address, data)))
    return frames, mux4

  def step(self):
    """One generator step: (t, can_frames, ble_frames, ble_invalid, carState, carControl, SM mutations, desire args)."""
    rng = self.rng
    dt = rng.randrange(10, self.dt_max + 1) if self.good or rng.random() < 0.5 else rng.randrange(10, 601)
    self.t += dt * MS
    t, v = self.t, self.v.step()
    for sticky in (self.cruise, self.blinker, self.blind_l, self.blind_r, self.steer, self.gas, self.brake, self.can_valid, self.enabled, self.lat,
                   self.intent, self.lane, self.request, self.auto, self.lead, self.side, self.blind_raw, self.lanes, self.road, self.model_state,
                   self.model_dir, self.model_valid, self.nav_on, self.nav_state, self.nav_flags, self.nav_age, self.advice_dir, self.advice_on,
                   self.nav_lane, self.fresh_sp, self.fresh_controls):
      sticky.step()
    frames, _ = self.ch_frames()
    can_frames, ble_frames = [], []
    for address, data in frames:
      if rng.random() < self.wired_p:
        can_frames.append((REMAP_BY_ID[address], data, 1))
      else:
        ble_frames.append((address, data))
    if rng.random() < 0.15:  # native Vehicle bus 1 frames that must stay invisible, wrong-bus CH frames, foreign sources
      can_frames.append((rng.choice(CH_ADDRESSES), bytes(rng.randrange(256) for _ in range(rng.choice((1, 3, 8)))), rng.choice((0, 1, 2))))
    if rng.random() < 0.55:
      left, right = self.blind_raw.value
      das = das_status_frame(left, right, counter=rng.randrange(16), checksum_delta=1 if rng.random() < 0.05 else 0)
      can_frames.append(das)
    # Stalk and blinker-status frames: the 0x249 template (mostly neutral), 0x311, Panda returned / rejected copies.
    turn_signal = self.blinker.value
    if rng.random() < 0.8:
      self.stalk_counter = (self.stalk_counter + 1) & 15
      physical = rng.choice((1, 2, 5, 6, 8)) if rng.random() < 0.03 else 0
      data = stock(self.stalk_counter, physical)
      if rng.random() < 0.03:
        data = data[:3] + bytes((data[3] ^ 1,))
      can_frames.append((0x249, data, 1))
    if rng.random() < 0.7:
      bits = {"none": 0, "left": 1, "right": 4}[turn_signal] if rng.random() < 0.85 else rng.randrange(16)
      can_frames.append((0x311, warning(bits) if rng.random() < 0.97 else warning(bits)[:6], 0))
    if rng.random() < 0.08:
      can_frames.append((0x249, stock(rng.randrange(16), rng.choice((2, 6))), rng.choice((0x81, 0xC1))))
    ble_invalid = rng.random() < 0.02
    still = v < 0.3
    cs = SimpleNamespace(canValid=self.can_valid.value, vEgo=v, vCruise=self.cruise.value, leftBlinker=turn_signal == "left",
                         rightBlinker=turn_signal == "right", leftBlindspot=self.blind_l.value, rightBlindspot=self.blind_r.value,
                         steeringPressed=self.steer.value, gasPressed=self.gas.value, brakePressed=self.brake.value, standstill=still,
                         steeringTorque=rng.choice((0.0, 1.5, -1.5)))
    cc = SimpleNamespace(enabled=self.enabled.value, latActive=self.lat.value)
    maneuver, distance = self.nav_state.value
    phone_ok, route_ok, on_route, rerouting, has_nav, status = self.nav_flags.value
    sm_ops = {"model_stamp": t if self.model_valid.value else t - 400 * MS, "model_valid": self.model_valid.value,
              "lc_state": self.model_state.value, "lc_dir": self.model_dir.value, "should_stop": rng.random() < 0.03,
              "curvature": rng.choice((0.0, 0.0, 0.001, 0.01)),
              "nav": (maneuver, distance, rerouting, on_route, status, phone_ok, route_ok, has_nav) if self.nav_on.value else None,
              "nav_stamp": t - self.nav_age.value * MS,
              "advice": {"sampleMonoTime": t - rng.choice((0, 0, 50, 300)) * MS, "direction": self.advice_dir.value, "confirmedCrossing": 0,
                         "crossingMonoTime": 0, "pathId": 3, "groupId": 4 if rng.random() < 0.8 else -1, "segment": 1, "link": 2},
              "advice_valid": self.advice_on.value, "nav_lane": self.nav_lane.value, "nav_lane_updated": rng.random() < 0.7,
              "nav_active": rng.random() < 0.8}
    desire = (rng.choice((0.0, 0.01, 0.5, 1.0)), rng.random() < 0.1, rng.random() < 0.1, rng.random() < 0.05,
              rng.choice((0, 0, 0, 100 * MS, 400 * MS, 900 * MS)), (rng.random() < 0.15, rng.random() < 0.15))
    return t, can_frames, ble_frames, ble_invalid, cs, cc, sm_ops, desire, (self.fresh_sp.value, self.fresh_controls.value)


def apply_sm(sm, t, ops):
  """Mutate the SubMaster stub from the generator's plain-data description (stamps / flags only; no production calls)."""
  sm.logMonoTime["modelV2"], sm.valid["modelV2"] = ops["model_stamp"], ops["model_valid"]
  meta = sm["modelV2"].meta
  meta.laneChangeState, meta.laneChangeDirection = ops["lc_state"], ops["lc_dir"]
  sm["modelV2"].action.shouldStop, sm["modelV2"].action.desiredCurvature = ops["should_stop"], ops["curvature"]
  model = sm["modelDataV2SP"]
  sm.logMonoTime["modelDataV2SP"] = t
  model.navLaneChange, model.navigationActive, model.navigationModel = ops["nav_lane"], ops["nav_active"], ops["nav_active"]
  sm.updated["modelDataV2SP"] = ops["nav_lane_updated"]
  if ops["nav"] is None:
    sm.valid["navStateSP"] = False
  else:
    sm["navStateSP"], sm.valid["navStateSP"], sm.logMonoTime["navStateSP"] = make_nav(*ops["nav"]), True, ops["nav_stamp"]
  sm["routeLaneAdvice"], sm.valid["routeLaneAdvice"] = SimpleNamespace(**ops["advice"]), ops["advice_valid"]
  sm.logMonoTime["routeLaneAdvice"] = t


def clean(value):
  if isinstance(value, float):
    return "nan" if math.isnan(value) else "inf" if value == math.inf else "-inf" if value == -math.inf else value
  if isinstance(value, dict):
    return {k: clean(v) for k, v in value.items()}
  if isinstance(value, (list, tuple)):
    return [clean(v) for v in value]
  return value if isinstance(value, (bool, int, str)) or value is None else str(value)


def record_trace():
  rng = random.Random(SEED)
  steps = []
  for index in range(SEQUENCES):
    seq = Sequence(rng, index)
    sm = SubMasterStub()
    adapter, dh = build_stack(seq.cfg, sm)
    for n in range(rng.randrange(STEPS_MIN, STEPS_MAX + 1)):
      t, can_frames, ble_frames, ble_invalid, cs, cc, ops, desire_args, fresh = seq.step()
      apply_sm(sm, t, ops)
      observe(adapter, t, can_frames, ble_frames, ble_invalid)
      sends = control(adapter, cs, cc, t)
      state = publish(adapter, t)
      prob, left_edge, right_edge, suppress, sp_age, edges = desire_args
      desire_sm = DesireSM(fresh[0], fresh[1], carStateSP=state, carState=cs, carControl=cc)
      steps.append(clean({
        "seq": index, "n": n, "t": t - BASE - index * 100_000_000_000, "sends": sends, "published": published_fields(state),
        "overtake": overtake_fields(adapter), "desire": desire_fields(dh, desire_sm, state, prob, left_edge, right_edge, suppress),
        "alert": alert_fields(state, cs, t, sp_age, edges), "phonelinkd": phonelinkd_side_open(state, cs), "overlay": overlay_lane_open(state, cs)}))
  return steps


# ===================================================== record / compare =====================================================

def flatten(value, prefix=""):
  if isinstance(value, dict):
    for key, item in value.items():
      yield from flatten(item, f"{prefix}.{key}" if prefix else key)
  elif isinstance(value, list):
    yield f"{prefix}.#len", len(value)
    for i, item in enumerate(value):
      yield from flatten(item, f"{prefix}[{i}]")
  else:
    yield prefix, value


def differences(old_steps, new_steps):
  """(step, field, old, new) for every baseline field whose value changed or vanished; new-only fields are ignored."""
  missing = object()
  out = []
  for i, old in enumerate(old_steps):
    if i >= len(new_steps):
      out.append((i, "<step>", "present", "missing"))
      continue
    new = dict(flatten(new_steps[i]))
    for field, value in flatten(old):
      if new.get(field, missing) != value or type(new.get(field)) is not type(value):
        out.append((i, field, value, "<missing>" if field not in new else new[field]))
  return out


def digest(steps):
  return hashlib.sha256(json.dumps(steps, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def main(argv=None):
  parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  parser.add_argument("--out", help="write the JSON trace here")
  parser.add_argument("--compare", help="compare a fresh run against this baseline trace")
  args = parser.parse_args(argv)
  if bool(args.out) == bool(args.compare):
    parser.error("give exactly one of --out / --compare")
  with OpenpilotPrefix():
    steps = record_trace()
  if args.out:
    with open(args.out, "w") as f:
      json.dump({"seed": SEED, "steps": steps}, f, sort_keys=True, separators=(",", ":"))
    print(f"sha256={digest(steps)} steps={len(steps)}")
    return 0
  with open(args.compare) as f:
    baseline = json.load(f)["steps"]
  diffs = differences(baseline, steps)
  for step, field, old, new in diffs[:30]:
    print(f"step {step} {field}: old={old!r} new={new!r}")
  changed = len({d[0] for d in diffs})
  print(f"sha256={digest(steps)} steps={len(steps)} baseline_steps={len(baseline)} differences={len(diffs)} steps_with_differences={changed}")
  return 1 if diffs else 0


if __name__ == "__main__":
  sys.exit(main())
