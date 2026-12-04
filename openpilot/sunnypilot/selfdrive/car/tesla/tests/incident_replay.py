"""Field-incident replays for the Tesla CH lane-change / turn-signal stack. They lock CURRENT behavior as a refactor safety net.

Each scenario drives the production path: wired bus 1 0x560-0x568 frames and/or BLE bleTurnIntent messages (ch_can_bled.ble_message ->
card_adapter.ble_can_list) -> TeslaCardAdapter.observe_can -> control_sends -> publish_state into a carStateSP message, then
update_desire_helper / DesireHelper where the incident is about a lane change or a turn desire. Frames carry valid Tesla checksums and
0x399 counters like ch_can_e2e.py. No vehicle or radio I/O.

python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.incident_replay [scenario id ...] [-v]
Prints PASS <id> <description> or FAIL <id> <reason>; exits 1 if any scenario fails.
"""
import sys
import tempfile
import traceback
from types import SimpleNamespace
from unittest.mock import Mock

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.selfdrive.controls.lib.desire_helper_sp import DesireHelperSP as DesireHelper, LaneChangeState, update_desire_helper
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import CH_BLE_SOURCE, CH_WIRED_PRIORITY_NS, TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.ch_can_bled import ble_message
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import CH_BUS1_REMAP, Level, ch_geometry_usable, side_verdict
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import auto_frame, das_status_frame, intent_frame, lane_frame
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_turn_signals import BASE, MS, stock, warning
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_tesla_ch_overtake import lanes_frame, mux4_frame
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signal_arbiter import CANCEL_MAX_FRAMES, CANCEL_MAX_PULSES, POST_START_CANCEL_GUARD_NS
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import TURN_DISTANCE_M
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import OvertakeReason

REMAP_BY_ID = {v: k for k, v in CH_BUS1_REMAP.items()}
HOLD_MS = 1500  # 7c9980fae: documented NEAR_SIDE_TARGET_NS, spelled out so a constant change is caught
LEFT_STALK, RIGHT_STALK = 6, 2  # 0x249 data[2] & 15 of a first-detent left / right pulse
ORDINARY_ROAD = (0x238, bytes.fromhex("100000100000005a"), CH_BLE_SOURCE)  # gpsRoadMatch=1, roadClass=2, not controlled access


class SM(dict):
  """SubMaster stand-in: logMonoTime is the only freshness clock and shares the CAN clock."""

  def __init__(self):
    super().__init__(modelDataV2SP=SimpleNamespace(navLaneChange=0, navigationActive=False, navigationModel=False),
                     modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState="off", laneChangeDirection="none"),
                                             action=SimpleNamespace(desiredCurvature=0.0, shouldStop=False)),
                     navStateSP=None, routeLaneAdvice=None)
    self.valid = {"modelDataV2SP": True, "modelV2": True, "navStateSP": False, "routeLaneAdvice": False}
    self.updated = {"modelDataV2SP": False}
    self.logMonoTime = {"modelDataV2SP": BASE, "modelV2": BASE, "navStateSP": 0, "routeLaneAdvice": 0}


class Rig:
  """One TeslaCardAdapter on one clock (self.t, ns). tick() = advance, observe frames, control_sends, publish_state."""

  def __init__(self, overtake=False, nav=False, advice=False, advice_floor=0.0):
    self.t = BASE
    self.sm = SM()
    car_interface = SimpleNamespace(CS=None, CP_SP=SimpleNamespace(flags=int(TeslaFlagsSP.CH_TURN_SIGNAL)))
    self.adapter = TeslaCardAdapter("tesla", car_interface, self.sm)
    self.adapter.ambient = Mock()
    self.adapter.ambient.take_can_sends.side_effect = lambda _: []
    self.adapter.configure_ch(True, True, overtake)
    arbiter = self.adapter.turn_signals
    arbiter.nav_enabled, arbiter.route_advice_enabled, arbiter.lane_turn_speed_limit = nav, advice, advice_floor
    self.cs = SimpleNamespace(canValid=True, vEgo=25.0, vCruise=110.0, leftBlinker=False, rightBlinker=False, leftBlindspot=False,
                              rightBlindspot=False, steeringPressed=False, gasPressed=False, brakePressed=False, standstill=False,
                              steeringTorque=0.0)
    self.cc = SimpleNamespace(enabled=True, latActive=True)
    self.counter, self.turn, self.bits, self.fork = 0, 0, 0, 0
    self.live = ("modelV2", "modelDataV2SP")  # services stamped fresh every tick
    self.sends, self.state = [], None

  def tick(self, ms=50, wired=(), ble=(), raw=(), ble_invalid=False, stalk=True):
    """wired / ble: CH frames (builders of test_ch_can; sent on bus 1 under 0x560-0x568 / as bleTurnIntent). raw: (address, data, bus)."""
    self.t += ms * MS
    for service in self.live:
      self.sm.logMonoTime[service] = self.t
    frames = list(raw)
    if stalk:
      self.counter += 1
      frames += [(0x249, stock(self.counter & 15, self.turn), 1), (0x311, warning(self.bits), 0)]
    frames += [(REMAP_BY_ID[a], d, 1) for a, d, _ in wired]
    messages = [ble_message("ESP32", {"id": a, "data": d, "flags": 0, "source_ms": 0}, self.t) for a, d, _ in ble]
    if ble_invalid:
      messages.append(ble_message("ESP32", None, 0))
    self.adapter.observe_can([(self.t, frames)], now_ns=self.t, ble_messages=messages)
    self.sends = [(s.address, s.dat, s.src) for s in self.adapter.control_sends(self.cs, self.cc, self.t, self.t)]
    self.state = messaging.new_message("carStateSP").carStateSP
    self.adapter.publish_state(self.state, self.t, self.t)
    return self.sends

  def returned(self, address, data, bus):
    """A frame Panda reports back on a returned (0x80 | bus) or rejected (0xC0 | bus) source."""
    self.adapter.observe_can([(self.t, [(address, data, bus)])], now_ns=self.t)

  @staticmethod
  def stalk_turns(sends):
    return [d[2] & 15 for a, d, _ in sends if a == 0x249]

  @property
  def gate(self):
    return self.state.teslaLaneGate

  @property
  def arbiter(self):
    return self.adapter.turn_signals


class DesireDriver:
  """A persistent DesireHelper fed through the production modeld wiring (update_desire_helper) with the rig's carStateSP."""

  class DHSM(dict):
    def all_checks(self, services):
      return True

  def __init__(self, turn_band_ms=None):
    self.dh = DesireHelper()
    self.dh.alc.update_params = self.dh.lane_turn_controller.update_params = lambda: None
    self.dh.alc.lane_change_set_timer = AutoLaneChangeMode.HALF_SECOND
    self.dh.alc.lane_change_recheck = True
    controller = self.dh.lane_turn_controller
    controller.enabled, controller.lane_turn_value = turn_band_ms is not None, turn_band_ms or 0.0

  def step(self, rig):
    update_desire_helper(self.dh, self.DHSM(carStateSP=rig.state, carState=rig.cs, carControl=rig.cc), "tesla", 1.0, False, False)
    return self.dh.lane_change_state


def check(cond, msg):
  if not cond:
    raise AssertionError(msg)


def nav_args(maneuver, distance, **extra):
  return {"maneuver": maneuver, "distance": distance, **extra}


def nav_message(rig, maneuver=15, distance=50, valid=True, rerouting=False, stamp=None, age_ms=0, on_route=True):
  nav = messaging.new_message("navStateSP").navStateSP
  nav.phoneLocationOk = nav.routeOk = nav.hasNavState = True
  nav.rerouting = rerouting
  nav.navState.maneuverType, nav.navState.distanceToManeuverM, nav.navState.onRoute = maneuver, distance, on_route
  nav.navState.ageMs = age_ms
  rig.sm["navStateSP"], rig.sm.valid["navStateSP"] = nav, valid
  rig.sm.logMonoTime["navStateSP"] = rig.t if stamp is None else stamp


# 7c9980fae: Route 30 seg 15 @922.240 s / Route 33 seg 5 @322.312 s: a car within 3 m alongside did not block a lane change start.
def s1_near_side():
  params = Params()
  check(params.get("TeslaLaneNearSideCheck", return_default=True) is True, "TeslaLaneNearSideCheck must default on")
  check(params.get("TeslaLaneNearSideDistance", return_default=True) == 3, "near-side distance default must stay 3 m")
  rig, driver = Rig(), DesireDriver()
  rig.cs.vEgo, rig.cs.leftBlinker = 15.0, True
  start, log_ = rig.t, []

  def run_to(offset_ms, frames=()):
    """50 ms ticks up to start + offset_ms; the frames ride on the last tick."""
    while rig.t + 50 * MS <= start + offset_ms * MS:
      last = rig.t + 50 * MS == start + offset_ms * MS
      rig.tick(wired=frames if last else ())
      log_.append(((rig.t - start) // MS, rig.state.laneChangeLeftAllowed, rig.state.laneChangeRightAllowed, driver.step(rig)))

  run_to(500)
  check(all(allowed for _, allowed, _, _ in log_), "setup: nothing blocks yet")
  # t = 0.5 s: ONE mux 4 frame with the left target exactly 3 m away: blocks at once.
  run_to(550, [mux4_frame(left_m=3.0)])
  block = (log_[-1][0], 0)
  check(not log_[-1][1] and log_[-1][2], "single in-range 0x5D9 mux 4 frame must block left at once (and only left)")
  run_to(1550, [mux4_frame(left_m=0.0)])  # 1.0 s later the target is alongside (dx 0): hold renewed from here
  vanish = log_[-1][0]
  run_to(2550, [mux4_frame(left_m=0.0)])  # 0 -> 0 one second later: must NOT re-stamp
  run_to(5000)
  state_at = {off: (allowed, dh) for off, allowed, _, dh in log_}
  hold_end = vanish + HOLD_MS
  for off, (allowed, dh) in state_at.items():
    if off < block[0]:
      continue
    if off <= hold_end:
      check(not allowed, f"left allowed at +{off} ms, inside the {HOLD_MS} ms hold after {block}/{vanish}")
      check(dh != LaneChangeState.laneChangeStarting, f"DesireHelper reached laneChangeStarting at +{off} ms while blocked")
    elif off <= hold_end + 100:
      pass
    else:
      check(allowed, f"left still blocked at +{off} ms: a 0 -> 0 frame re-stamped the hold")
  check(state_at[block[0]][1] == LaneChangeState.preLaneChange, "blinker must wait in preLaneChange while blocked")
  check(LaneChangeState.laneChangeStarting in {dh for off, (_, dh) in state_at.items() if off > hold_end}, "lane change never started afterwards")
  return "one in-range frame blocks left at once, dx 0 holds 1.5 s, 0 -> 0 never re-stamps; DesireHelper never reaches laneChangeStarting while held"


# 4508e6ce4: field drive 0000002a seg 7: mux 4 right 0.625 m, 0.53 s later 0, then a far 52.75 m car; 0x39B only 1.74 s later.
def s2_overtake_vanish():
  def run(side_target):
    rig = Rig(overtake=True)
    lead = {"lead_m": 40.0, "second_m": 52.0, "vx": -5.0}
    steady = [ORDINARY_ROAD, lanes_frame(left=False), lane_frame(10), auto_frame(8)]  # only the right passing lane exists
    due = [(0.0, 0.625), (0.55, 0.0), (1.55, 52.75), (2.55, 52.75), (3.55, 52.75), (4.55, 52.75), (5.55, 52.75), (6.55, 52.75)]
    pulses, reasons, t0 = [], set(), rig.t
    for _ in range(150):  # 7.5 s
      since = (rig.t + 50 * MS - t0) / 1e9
      frames = list(steady)
      if due and since >= due[0][0] - 1e-9:
        dx = due.pop(0)[1]
        frames.append(mux4_frame(right_m=dx if side_target else 0.0, **lead))
      right_level = 1 if side_target and since >= 0.55 + 1.74 else 0  # native 0x39B warns 1.74 s after the 0
      sends = rig.tick(wired=frames, raw=[das_status_frame(0, right_level)])
      pulses += [(round(since, 2), turn) for turn in rig.stalk_turns(sends)]
      reasons.add(rig.gate.autoOvertakeReason)
    return pulses, reasons

  control, _ = run(False)
  check(control and control[0][1] == RIGHT_STALK, f"control (no side target) must overtake right: {control}")
  pulses, reasons = run(True)
  check(not pulses, f"overtake 0x249 sent despite the vanished 0.625 m right target: {pulses}")
  check(int(OvertakeReason.TARGET_LANE_OCCUPIED) in reasons, f"overtake never reported TARGET_LANE_OCCUPIED: {reasons}")
  return "right overtake fires at ~0.6 s without a side target; with 0.625 -> 0 -> 52.75 m and the 0x39B warning at +1.74 s no pulse in 7.5 s"


def nav_tick(rig, speed, lamp, ms=100, distance=48):
  nav_message(rig, distance=distance)
  rig.cs.vEgo = speed
  rig.cs.leftBlinker = lamp
  rig.bits = 1 if lamp else 0
  return rig.tick(ms=ms)


def stopped_nav_lamp():
  """C3 R20 seg 5-6: a 48 m junction tap lights the left lamp, the driver briefly touches the wheel, the car stops."""
  rig = Rig(nav=True)
  sends = nav_tick(rig, 3.2, False)
  check(rig.stalk_turns(sends) == [LEFT_STALK], f"junction tap did not start: {sends}")
  start_ns = rig.t
  rig.returned(0x249, stock(1, LEFT_STALK), 0x81)  # Panda returns our own TX
  for k in range(1, 20):
    rig.cs.steeringPressed = k == 6
    nav_tick(rig, 3.2 if k < 15 else 1.5, True)
    if k == 6:
      check(not rig.arbiter.nav_owned, "a steering touch must still take nav ownership back")
  rig.cs.steeringPressed = False
  return rig, start_ns


# 7d41336c4: C3 R20 seg 5-6: a stopped car sat 59 s with the nav lamp on and no cancel 0x249 was ever sent.
def s3_stop_cancel():
  rig, start_ns = stopped_nav_lamp()
  check(rig.arbiter.lamp.stop_ok, "stop-cancel eligibility lost with nav ownership")
  cancels = []
  for _ in range(100):  # 10 s stopped, the lamp never goes off: bursts retried POST_START_CANCEL_GUARD_NS apart
    cancels += [rig.t + 100 * MS for turn in rig.stalk_turns(nav_tick(rig, 0.0, True)) if turn == LEFT_STALK]
    check(rig.stalk_turns(rig.sends) in ([], [LEFT_STALK]), f"non same-side 0x249 in a stop cancel: {rig.sends}")
  check(cancels, "no stop-cancel 0x249 was ever sent")
  check(cancels[0] - start_ns >= POST_START_CANCEL_GUARD_NS, "first cancel merged into the start tap")
  bursts = []
  for t in cancels:
    if bursts and t - bursts[-1][0] < POST_START_CANCEL_GUARD_NS // 2:
      bursts[-1].append(t)
    else:
      bursts.append([t])
  check(len(bursts) <= CANCEL_MAX_PULSES and all(len(b) <= CANCEL_MAX_FRAMES for b in bursts), f"burst bounds exceeded: {bursts}")
  check(all(b[0] - a[0] >= POST_START_CANCEL_GUARD_NS for a, b in zip(bursts, bursts[1:], strict=False)), f"retry closer than the guard: {bursts}")
  rig, _ = stopped_nav_lamp()  # second run: the lamp goes off right after the first cancel frame
  sent_cancel, after_off = False, 0
  for _ in range(100):
    sends = nav_tick(rig, 0.0, not sent_cancel)
    if sent_cancel:
      after_off += len(rig.stalk_turns(sends))
    sent_cancel = sent_cancel or bool(rig.stalk_turns(sends))
  check(sent_cancel and after_off == 0, f"cancel frames after the lamp went off: {after_off}")
  return f"left lamp cancelled >= 1 s after the start tap ({len(cancels)} frames in {len(bursts)} bounded bursts); nothing once the lamp is off"


class NavSM(dict):
  def __init__(self, maneuver=15, distance=100):
    super().__init__()
    self.valid, self.logMonoTime, self.frame = {"navStateSP": True}, {"navStateSP": 0}, 0
    self["navStateSP"] = SimpleNamespace(frameIndex=0, phoneLocationOk=True, routeOk=True, rerouting=False, hasNavState=True,
                                         navState=SimpleNamespace(onRoute=True, maneuverType=maneuver, distanceToManeuverM=distance, ageMs=0),
                                         hasRoadAttributes=False, roadAttributes=SimpleNamespace(roadClass=255, ramp=False))

  def tick(self, distance=None):
    self.frame += 1
    self.logMonoTime["navStateSP"] = self.frame
    self["navStateSP"].frameIndex = self.frame
    if distance is not None:
      self["navStateSP"].navState.distanceToManeuverM = distance
    return self


# 2c56489fd: C3 R21 seg 7: sccMap held the 20 km/h junction cap ~4.5 s after the turn although nav was on the next maneuver.
def s4_scc_junction():
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import map_controller as module
  original = module.Params
  with tempfile.TemporaryDirectory() as tmp:
    params = Params(tmp)
    params.put_bool("SmartCruiseControlMap", True, block=True)
    module.Params = lambda *args: params
    try:
      def after_turn(next_maneuver):
        now = [10_000_000_000]
        controller = module.SmartCruiseControlMap(clock=lambda: now[0])
        sm = NavSM(15, 20)
        controller.update(sm.tick(), True, False, 5.626, 0.0, 49.5 / 3.6)
        for _ in range(96):  # 4.8 s crawling through the junction with a repeated phone distance
          now[0] += 50_000_000
          controller.update(sm.tick(), True, False, 5.626, 0.0, 49.5 / 3.6)
        check(-15.0 < controller.junction[0] < 0.0 and abs(controller.v_target - 20 / 3.6) < 1e-6,
              f"setup: junction {controller.junction}, v_target {controller.v_target}")
        if next_maneuver:
          sm["navStateSP"].navState.maneuverType = next_maneuver
        now[0] += 50_000_000
        controller.update(sm.tick(distance=1018 if next_maneuver else None), True, False, 5.626, 0.0, 49.5 / 3.6)
        return controller

      held = after_turn(0)
      check(held.junction is not None and abs(held.v_target - 20 / 3.6) < 1e-6, "control: the same maneuver must keep the hold")
      done = after_turn(10)
      check(done.junction is None and done.v_target == 0, f"junction still held after nav moved on: {done.junction}, {done.v_target}")
    finally:
      module.Params = original
  return "junction target released on the very next update once nav reports another maneuver 1018 m away; control stays held"


# AUTO_LANE_FRESH_NS (ch_lane_gate.py): R20 had a 978 ms gap between forward, checksum-valid 0x399 frames.
def s5_auto_lane_gap():
  rig = Rig()
  rig.tick(ble=[auto_frame(11, counter=3)])
  check(not rig.state.laneChangeLeftAllowed and rig.gate.autoLaneStatusFresh, "0x399 obstacle must veto left")
  rig.tick(928)
  check(not rig.state.laneChangeLeftAllowed and rig.gate.autoLaneStatusFresh, "veto lost inside the 978 ms gap")
  rig.tick(50, ble=[auto_frame(11, counter=4)])  # 978 ms after the first: the next forward frame renews it
  check(rig.gate.rejectedFrames == 0, "forward frame after a 978 ms gap rejected")
  rig.tick(500)
  check(not rig.state.laneChangeLeftAllowed, "renewed veto lost")
  rig.tick(600)  # 1.1 s without a frame: expired
  check(rig.state.laneChangeLeftAllowed and not rig.gate.autoLaneStatusFresh, "veto never expired after AUTO_LANE_FRESH_NS")
  return "0x399 obstacle veto survives a 978 ms gap, renews on the next forward frame, expires after 1 s of silence"


def advice_run(speed, floor, fork, seconds=2.5):
  """Route advice 'move right' on an ordinary road, 400 m from the maneuver; returns every 0x249 stalk value sent."""
  rig = Rig(nav=True, advice=True, advice_floor=floor)
  rig.cs.vEgo = speed
  rig.live = ("modelV2", "modelDataV2SP", "navStateSP", "routeLaneAdvice")
  rig.sm.valid.update(navStateSP=True, routeLaneAdvice=True)
  turns = []
  for _ in range(int(seconds * 20)):
    nav_message(rig, maneuver=15, distance=400)
    rig.sm["routeLaneAdvice"] = SimpleNamespace(sampleMonoTime=rig.t + 50 * MS, direction=1, confirmedCrossing=0, pathId=3, groupId=4,
                                                segment=1, link=2)
    turns += rig.stalk_turns(rig.tick(wired=[lanes_frame(left_fork=fork, right_fork=fork), lane_frame(10), auto_frame(8)],
                                      raw=[das_status_frame(0, 0)]))
  return turns


# 07e5fe3ed: real HW4 0x239 reports fork SNA (3), not 0; only FORK_SELECTED (2) disqualifies geometry and route advice.
def s6_fork_sna():
  verdict = {}
  for fork in (0, 3, 2):
    rig = Rig()
    rig.tick(wired=[lanes_frame(left_fork=fork, right_fork=fork), lane_frame(4)])  # 0x247 AP-inactive: only geometry can confirm
    verdict[fork] = [(ch_geometry_usable(rig.gate, side), side_verdict(rig.gate, side).level == Level.CONFIRMED) for side in ("Left", "Right")]
  check(verdict[3] == verdict[0] == [(True, True)] * 2, f"fork SNA must keep geometry usable and confirming: {verdict}")
  check(verdict[2] == [(False, False)] * 2, f"FORK_SELECTED must disqualify geometry: {verdict}")
  advice = {fork: advice_run(25.0 / 3.6, 0.0, fork) for fork in (3, 2)}
  check(advice[3] and set(advice[3]) == {RIGHT_STALK}, f"fork SNA must not stop route advice: {advice}")
  check(advice[2] == [], f"FORK_SELECTED must stop route advice: {advice}")
  return "fork 3 (SNA) keeps geometry and route advice, fork 2 (FORK_SELECTED) disqualifies both"


# 16058cd4e: route advice at 25 km/h must not trigger a junction turn; a Panda 0xC1 reject of a cancel clone ends the burst.
def s9_floor_and_reject():
  floor = 20 * 0.44704  # LaneTurnValue 20 mph, as card_adapter.service_params derives it
  control = advice_run(25.0 / 3.6, 0.0, 0)
  check(control and set(control) == {RIGHT_STALK}, f"control: 25 km/h advice without a floor must send right pulses: {control}")
  blocked = advice_run(25.0 / 3.6, floor, 0)
  check(blocked == [], f"25 km/h advice under the LaneTurnDesire floor sent {blocked}")
  frames = {}
  for reject in (False, True):
    rig, _ = stopped_nav_lamp()
    first, count = None, 0
    for _ in range(60):
      sends = nav_tick(rig, 0.0, True, ms=50)
      n = len(rig.stalk_turns(sends))
      first = first or (rig.t if n else None)
      if first is not None and rig.t - first < 400 * MS:
        count += n
        if reject and n == 1 and count == 1:
          check(rig.arbiter.lamp.cancel_burst, "no cancel burst active when the reject arrives")
          rig.returned(0x249, sends[0][1], 0xC1)
          check(not rig.arbiter.lamp.cancel_burst, "0xC1 reject did not end the burst")
    frames[reject] = count
  check(frames[False] > 1, f"control burst must carry several frames: {frames}")
  check(frames[True] == 1, f"burst continued after the Panda reject: {frames}")
  return f"25 km/h advice under the speed floor sends nothing (control fires); 0xC1 reject ends a {frames[False]}-frame cancel burst after 1"


# 69ec19b4a: preserve the double-solid NO_LANES veto; an older 0x247 never overrides a newer 0x399 restriction.
def s8_no_lanes():
  def sides(*steps):
    rig = Rig()
    for frames in steps:
      rig.tick(wired=frames)
    return rig.state.laneChangeLeftAllowed, rig.state.laneChangeRightAllowed

  both_vetoed, both_open = (False, False), (True, True)
  check(sides([lane_frame(3)]) == both_vetoed, "0x247 NO_LANES (3) must veto both sides")
  check(sides([auto_frame(1, counter=1)]) == both_vetoed, "0x399 status 1 must veto both sides")
  check(sides([lane_frame(3), auto_frame(8, counter=1)]) == both_vetoed, "0x247 3 beside 0x399 8 stays vetoed")
  check(sides([lane_frame(10)], [auto_frame(1, counter=1)]) == both_vetoed, "older 0x247 10 overrode a newer 0x399 NO_LANES")
  check(sides([lane_frame(10)], [auto_frame(6, counter=1)])[1] is False, "older 0x247 10 overrode a newer 0x399 6 (right unavailable)")
  check(sides([lane_frame(10)], [auto_frame(7, counter=1)])[0] is False, "older 0x247 10 overrode a newer 0x399 7 (left unavailable)")
  check(sides([auto_frame(1, counter=1)], [lane_frame(10)]) == both_open, "a newer explicit 0x247 permission must relax 0x399 NO_LANES")
  return "0x247 3 / 0x399 1 veto both sides; an older 0x247 never relaxes a newer 0x399; a newer one does"


# 0x399 integrity (ch_lane_gate.observe_status): bad checksum / repeated / backwards counter never renews or clears a fresh veto.
def s7_auto_integrity():
  rig = Rig()
  rig.tick(wired=[auto_frame(11, counter=5)])
  check(not rig.state.laneChangeLeftAllowed and rig.gate.rejectedFrames == 0, "0x399 obstacle must veto")
  attempts = [("repeat", auto_frame(0, counter=5)), ("backwards", auto_frame(0, counter=4)), ("far back", auto_frame(0, counter=13)),
              ("bad checksum", auto_frame(0, counter=6, checksum_delta=1))]
  for n, (name, frame) in enumerate(attempts, 1):
    rig.tick(100, wired=[frame])
    check(not rig.state.laneChangeLeftAllowed and rig.gate.autoLaneStatus == 11, f"{name} 0x399 cleared the veto")
    check(rig.gate.rejectedFrames == n, f"{name} not counted as rejected ({rig.gate.rejectedFrames})")
  # Replays of the obstacle itself do not renew it: it expires 1 s after the one accepted frame (0.4 s of the 1 s are gone).
  rig.tick(300, wired=[auto_frame(11, counter=5)])
  rig.tick(250, wired=[auto_frame(11, counter=4)])
  check(not rig.state.laneChangeLeftAllowed and rig.gate.rejectedFrames == 6, "replays inside the window must be rejected, veto intact")
  rig.tick(100)  # 1.05 s after the one accepted frame
  check(rig.state.laneChangeLeftAllowed and not rig.gate.autoLaneStatusFresh, "replayed obstacle frames renewed the veto")
  rig.tick(50, wired=[auto_frame(0, counter=9)])
  check(rig.gate.autoLaneStatusFresh and rig.gate.rejectedFrames == 6, "a stale gate must resync on any checksum-valid frame")
  return "repeat / backwards counters and a bad checksum are rejected and counted, never renew or clear a fresh 0x399 veto"


# 70e423600: while an 8-byte wired CH frame is fresh (2 s, can clock) BLE CH frames and BLE invalid entries are ignored.
def s10_wired_priority():
  rig = Rig()
  rig.tick(wired=[intent_frame("none"), auto_frame(0, counter=1)])
  check(rig.arbiter.ch.armed and rig.gate.autoLaneStatus == 0, "wired setup")
  rig.tick(500, ble=[auto_frame(11, counter=2), intent_frame("left")], ble_invalid=True)
  check(rig.state.laneChangeLeftAllowed and rig.gate.autoLaneStatus == 0, "a BLE 0x399 overrode fresh wired")
  check(rig.arbiter.ch.direction == "none" and rig.arbiter.ch.armed, "a BLE 0x24A / invalid entry touched wired intent")
  check(rig.gate.rejectedFrames == 0, "muted BLE frames must not count as rejected")
  rig.tick(1400, ble=[auto_frame(11, counter=3)], ble_invalid=True)  # 1.9 s after the last wired frame
  check(rig.state.laneChangeLeftAllowed and rig.arbiter.ch.armed, "wired priority ended before CH_WIRED_PRIORITY_NS")
  rig.tick(int(CH_WIRED_PRIORITY_NS / MS) - 1900 + 50)  # just past 2 s with no wired frame
  rig.tick(50, ble=[auto_frame(11, counter=4)])
  check(not rig.state.laneChangeLeftAllowed and rig.gate.autoLaneStatus == 11, "BLE still ignored after 2 s without wired frames")
  rig.tick(50, ble_invalid=True)
  check(not rig.arbiter.ch.armed, "a BLE disconnect must disarm once wired is stale")
  return "wired fresh mutes BLE CH frames and BLE invalid entries; BLE is used again after 2 s without wired frames"


# 05f2f5d6a: manual turn gating in the LaneTurnDesire band (CH lane-change codes never veto; only an opposite nav turn does).
def s11_manual_turn():
  def run(nav, blinker="left", stale=False, valid=True, lanes=None):
    rig, driver = Rig(), DesireDriver(turn_band_ms=8.0)
    rig.cs.vEgo = 5.0
    rig.live = ("modelV2", "modelDataV2SP")
    lanes = lanes or lanes_frame()
    for _ in range(3):
      rig.tick(wired=[lanes, lane_frame(10)])
      driver.step(rig)
    rig.cs.leftBlinker, rig.cs.rightBlinker = blinker == "left", blinker == "right"
    desires = []
    for _ in range(4):
      if nav is not None:
        nav_message(rig, valid=valid, stamp=rig.t - 600 * MS if stale else rig.t + 50 * MS, **nav)
      rig.tick(wired=[lanes, lane_frame(10)])
      driver.step(rig)
      desires.append(int(driver.dh.desire))
    return desires, rig.state

  left, right, far = int(log.Desire.turnLeft), int(log.Desire.turnRight), TURN_DISTANCE_M
  for name, nav, blinker, expected in (
      ("left turn inside 30 m", nav_args(15, 10), "left", left),
      ("left turn at 50 m", nav_args(15, 50), "left", left),
      ("route turns right, blinker left", nav_args(10, 10), "left", 0),
      ("route turns right exactly at the opposite-turn limit", nav_args(10, far), "left", 0),
      ("route turns right beyond it", nav_args(10, far + 1), "left", left),
      ("1 s old report of 84 m at 5 m/s is 79 m: inside the limit", nav_args(10, far + 4, age_ms=1000), "left", 0),
      ("1 s old report of 86 m at 5 m/s is 81 m: beyond it", nav_args(10, far + 6, age_ms=1000), "left", left),
      ("straight route", nav_args(8, 10), "left", left),
      ("right turn, blinker right", nav_args(10, 10), "right", right),
      ("route turns left, blinker right", nav_args(15, 10), "right", 0)):
    desires, _ = run(nav, blinker)
    check(desires[-1] == expected, f"{name}: desires {desires}, expected {expected}")
  desires, state = run(None, lanes=lanes_frame(left=False))
  check(desires[-1] == left and not state.laneTurnLeftBlocked, f"outer-lane turn: 0x239 no lane must not block it: {desires}")
  for name, nav, kw in (("absent nav", None, {}), ("stale nav", nav_args(10, 200), {"stale": True}),
                        ("invalid nav", nav_args(10, 200), {"valid": False}),
                        ("off-route nav", nav_args(10, 10, on_route=False), {}),
                        ("nav of unknown age", nav_args(10, 10, age_ms=0xFFFF), {}),
                        ("nav of saturated age", nav_args(10, 10, age_ms=0xFFFE), {})):
    desires, state = run(nav, **kw)
    check(desires[-1] == left and not state.laneTurnLeftBlocked, f"{name} must never block a manual turn: {desires}")
  return "only a valid nav turn the other way within 80 m or a physical obstruction blocks; CH lane codes / absent nav never do"


SCENARIOS = {"S1": ("7c9980fae", s1_near_side), "S2": ("4508e6ce4", s2_overtake_vanish), "S3": ("7d41336c4", s3_stop_cancel),
             "S4": ("2c56489fd", s4_scc_junction), "S5": ("AUTO_LANE_FRESH_NS", s5_auto_lane_gap), "S6": ("07e5fe3ed", s6_fork_sna),
             "S7": ("0x399 integrity", s7_auto_integrity), "S8": ("69ec19b4a", s8_no_lanes), "S9": ("16058cd4e", s9_floor_and_reject),
             "S10": ("70e423600", s10_wired_priority), "S11": ("05f2f5d6a", s11_manual_turn)}


def main(argv):
  failed = 0
  with OpenpilotPrefix():
    for sid, (_, scenario) in SCENARIOS.items():
      if argv and sid not in argv:
        continue
      try:
        print(f"PASS {sid} {scenario()}")
      except Exception as e:
        failed += 1
        print(f"FAIL {sid} {type(e).__name__}: {e}")
        if "-v" in sys.argv:
          traceback.print_exc()
  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main([a for a in sys.argv[1:] if not a.startswith("-")]))
