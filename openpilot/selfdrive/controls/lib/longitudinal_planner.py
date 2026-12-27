#!/usr/bin/env python3
import time

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.system.hardware.p4_diag import brake_trace, launch_trace
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.common.road_limits import PREVIEW_MAX_DECEL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.tesla_custom_config import GAS_COAST_PROFILES, load_config as load_custom_config
from openpilot.selfdrive.controls.lib.tesla_tlssc import LAUNCH_E2E_ABORT, TeslaTlsscController
from openpilot.selfdrive.controls.lib.tesla_drive_assist import (
  AutoPersonalityController,
  ConditionalExperimentalController,
  CutinPreDecelController,
  HybridLatOnlyController,
  LeadPullawayLaunchController,
  launch_inputs_valid,
  model_drives_off,
  TeslaSpeedLimitAssist,
)
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import (
  LongitudinalPlannerSP,
  LongitudinalPlanSource as LongitudinalPlanSourceSP,
)

LAUNCH_GUARD_MAX_V = 7.0  # m/s, covers all Tesla launch profiles through 25 km/h
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
# Smooth Tesla-EAP-style coasting back to set speed after gas pedal override release
A_GAS_COAST_MIN = -0.20      # m/s^2 (~-0.72 kph/s), natural EV coasting instead of active -0.50 regen
J_GAS_COAST_DECEL = 0.25     # m/s^3, gentle onset of coasting deceleration
GAS_COAST_TAU = 2.0          # s, smooth taper as speed converges to v_cruise
AGGRESSIVE_ACCEL_BOOST = 0.25  # m/s^2
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, gas_coast=False, coast_profile=None,
                     *, ahead_m=0., road_cap=0., continuing_preview=False):
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  if gas_coast and v_ego > v_cruise:
    a_coast_min = coast_profile["a_min"] if coast_profile else A_GAS_COAST_MIN
    j_coast_decel = coast_profile["j_decel"] if coast_profile else J_GAS_COAST_DECEL
    coast_tau = coast_profile["tau"] if coast_profile else GAS_COAST_TAU
    # The pedal lift itself can slow the car harder than the coast allows (regen): never carry that on as our request
    a_cruise_prev = max(a_cruise_prev, a_coast_min)
    target_accel = smooth_value(v_cruise - v_ego, min(a_cruise_prev, 0.0), tau=coast_tau, dt=dt)
    target_accel = np.clip(target_accel, a_coast_min, 0.0)
    if a_cruise_prev > 0.0:
      # Release positive accel promptly on gas lift without overshooting into braking
      a_low = max(a_cruise_prev - 2.0 * j_cruise * dt, -j_coast_decel * dt)
    else:
      a_low = min(a_cruise_prev, a_target_prev) - j_coast_decel * dt
    target_accel = float(np.clip(target_accel, a_low, a_cruise_prev + j_cruise * dt))
    return target_accel

  # commaai/openpilot #39589: direct predicted-speed error instead of laggy tau=1.0 filter
  target_accel = v_cruise - v_ego
  a_min_eff = float(np.interp(v_ego - v_cruise, [0.5, 4.0], [A_CRUISE_MIN, -1.1])) if v_ego > v_cruise + 0.5 else A_CRUISE_MIN
  # Only a confirmed, fresh motorway preview may demand more than normal cruise braking.
  # Reserve 0.5 s actuator lag, half the jerk ramp and a taper near the limit.
  # Use the posted limit, never a lower curve/lead target, for the distance calculation.
  if 0. < ahead_m < 10000. and 0. < road_cap < v_ego and v_cruise <= road_cap and v_ego > 20.:
    # Allow extra distance for returning to the default deceleration below ~22 m/s.
    reserve = v_ego * (0.5 + max(0., 1.5 + a_cruise_prev) / (2. * j_cruise))
    reserve += road_cap * 1.5 + max(0., 22. - road_cap) * 3.
    required = (v_ego**2 - road_cap**2) / (2. * max(1., ahead_m - reserve))
    # Fade back to the normal law at city speeds and for small speed differences.
    weight = min(1., (v_ego - 20.) / 5., max(0., v_ego - road_cap - 5.) / 5.)
    a_min_eff -= weight * max(0., min(PREVIEW_MAX_DECEL, required) + a_min_eff)
  # Preserve only braking already established on the same motorway approach.
  # Do not initiate stronger city braking or inherit a lead/MPC brake request.
  if (continuing_preview and 0. < ahead_m < 10000. and 0. < road_cap < v_ego - 1.
      and v_cruise <= road_cap and v_ego > 10. and a_cruise_prev < -1.1):
    # The error-based fade can start above 25 m/s, long before a short
    # approach has enough room to release. At speed reserve only actuator
    # lag, retaining the existing taper allowance below 25 m/s.
    reserve_s = .5 if v_ego >= 25. else 1.5
    needed = (v_ego**2 - road_cap**2) / (2. * max(1., ahead_m - reserve_s * road_cap))
    a_min_eff = min(a_min_eff, -min(-a_cruise_prev, PREVIEW_MAX_DECEL, needed))
  target_accel = np.clip(target_accel, a_min_eff, ACCEL_MAX)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


def _is_same_target(lead_one, lead_two) -> bool:
  """Vision without a radar match reports the car ahead in both lead slots: the same place at the same speed is one
  car (all but 1 of 18348 slow frames with a near second target, drives 109-113). Two radar tracks are two objects."""
  if not (getattr(lead_one, "present", False) and getattr(lead_two, "present", False)):
    return False
  ids = [int(getattr(lead, "radarTrackId", -1)) for lead in (lead_one, lead_two)]
  if min(ids) >= 0 and ids[0] != ids[1]:
    return False
  return all(abs(float(getattr(lead_one, k)) - float(getattr(lead_two, k))) < limit  # False for NaN
             for k, limit in (("dRel", 1.0), ("yRel", 0.5), ("vLead", 1.0)))


def _is_near_inlane_second_target(lead_one, lead_two) -> bool:
  if not getattr(lead_two, "present", False) or _is_same_target(lead_one, lead_two):
    return False
  d_rel = float(getattr(lead_two, "dRel", 0.0))
  y_rel = abs(float(getattr(lead_two, "yRel", 0.0)))
  return d_rel <= 15.0 and y_rel <= 2.2


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.curve_speed = CurveSpeed(dt)
    self.tesla_tlssc = TeslaTlsscController(is_tesla=(CP.brand == "tesla"), dt=dt)
    self.auto_personality = AutoPersonalityController()
    self.road_cap = 0.0
    self.motorway_preview = None
    self.tesla_sla = TeslaSpeedLimitAssist()
    self.cutin_pre_decel = CutinPreDecelController()
    self.tesla_cem = ConditionalExperimentalController()
    self.hybrid_lat_only = HybridLatOnlyController()
    self.lead_pullaway = LeadPullawayLaunchController()

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False
    self.gas_pressed_while_engaged = False
    self.gas_coast_active = False
    self.gas_coast_v_cruise = 0.0
    self.coast_profile = GAS_COAST_PROFILES[1]
    self._custom_cfg_frame = 0
    self._next_launch_trace_ns = 0

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    # At standstill the speed filter can ring through zero (~-4e-24 m/s on route 132).
    if self.CP.brand == "tesla" and sm['carState'].standstill and -1e-6 < v_ego < 0.:
      v_ego = 0.
    personality = self.auto_personality.update(v_ego, sm['selfdriveState'].personality)
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise_driver = v_cruise
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)
    try:
      sla_ts = sm.logMonoTime['carStateSP']
      fresh = sm.all_checks(['carStateSP']) and 0 < sla_ts <= time.monotonic_ns() <= sla_ts + 150_000_000
      _sla_lim_ms = float(sm['carStateSP'].speedLimit) if fresh else 0.0
    except KeyError:
      fresh = False
      _sla_lim_ms = 0.0
    verified = fresh and self.CP.brand == "tesla" and self.CP.openpilotLongitudinalControl
    legacy_target = self.tesla_sla.update(
      v_ego, v_cruise, _sla_lim_ms,
      not long_control_off and not sm['controlsState'].forceDecel,
      sm['carState'].gasPressed, self.dt, v_cruise_driver=v_cruise_driver,
      verified_sign=getattr(sm["carStateSP"], "roadSpeedVerifiedSignKph", 0.) if verified else 0.,
      road_cap=getattr(sm["carStateSP"], "roadSpeedCapKph", 0.) if verified else 0.,
      automatic_setting=fresh and getattr(sm["carStateSP"], "roadSpeedSyncActive", False),
    )

    v_cruise = legacy_target
    self.road_effective_target = None
    self.road_speed_ceiling_kph = 0.
    ahead_m = 0.
    # Never lift a lower SCC/SLA or driver target. Hold the last cap across a stale SP packet.
    if self.CP.brand == "tesla" and self.CP.openpilotLongitudinalControl:
      if long_control_off:
        self.road_cap = 0.0
      elif fresh:
        cap = getattr(sm["carStateSP"], "roadSpeedCapKph", 0.)
        if cap == 0 or 5 <= cap <= 150:
          self.road_cap = cap * CV.KPH_TO_MS
          ahead_m = getattr(sm["carStateSP"], "roadSpeedAheadDistance", 0.)
      if self.road_cap > 0:
        # One final ceiling for the cruise law and published plan. Independent
        # limits can tighten it, but must never authorize raising the setpoint.
        v_cruise = min(legacy_target, v_cruise_driver, self.road_cap)
        self.road_effective_target = v_cruise
        if fresh and not sm["controlsState"].forceDecel and not sm["carState"].gasPressed:
          ceilings = (self.tesla_sla.sync_ceiling_kph(_sla_lim_ms), self.sla.output_v_target * CV.MS_TO_KPH,
                      self.scc.vision.output_v_target * CV.MS_TO_KPH, self.scc.map.output_v_target * CV.MS_TO_KPH)
          if all(0. < v < 10000. for v in ceilings):
            self.road_speed_ceiling_kph = min(130., *ceilings)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
    self.mpc.update(sm['radarState'], personality=personality, modelV2=sm['modelV2'])

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    # zoompilot: Set Speed Assist shapes the model's accel itself, so the boost only applies with it off.
    # Never apply positive boost while E2E is commanding deceleration (<= 0), so early pedestrian/obstacle slowing is preserved.
    if personality == log.LongitudinalPersonality.aggressive and not self.e2e_set_speed.enabled:
      speed_scale = np.interp(v_ego, [1.5, 6.0], [0.3, 1.0])
      accel_scale = np.interp(output_a_target_e2e, [0.0, 0.3], [0.0, 1.0])
      output_a_target_e2e += AGGRESSIVE_ACCEL_BOOST * speed_scale * accel_scale
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    output_a_target_e2e, output_should_stop_e2e = LongitudinalPlannerSP.update_e2e_target(self, sm, output_a_target_e2e,
                                                                                          output_should_stop_e2e, reset_state)

    # Smooth coasting state machine (Scheme B): after releasing accelerator above v_cruise,
    # coast gently back to the unchanged cluster set speed; immediately exit on manual set-speed drop,
    # SCC/SLA takeover, brake, disengage, or once speed returns to v_cruise.
    engaged = sm['selfdriveState'].enabled and not sm['controlsState'].forceDecel and not sm['carState'].brakePressed
    if not engaged or not v_cruise_initialized:
      self.gas_pressed_while_engaged = False
      self.gas_coast_active = False
    elif sm['carState'].gasPressed:
      self.gas_pressed_while_engaged = True
      self.gas_coast_active = False
    else:
      if self.gas_pressed_while_engaged:
        self.gas_pressed_while_engaged = False
        if v_ego > v_cruise + 0.3 and self.source == LongitudinalPlanSourceSP.cruise:
          self.gas_coast_active = True
          self.gas_coast_v_cruise = v_cruise
      if self.gas_coast_active:
        if v_ego <= v_cruise + 0.15 or v_cruise < self.gas_coast_v_cruise - 0.2 or self.source != LongitudinalPlanSourceSP.cruise:
          self.gas_coast_active = False
        elif v_cruise > self.gas_coast_v_cruise:
          self.gas_coast_v_cruise = v_cruise

    if self._custom_cfg_frame % max(1, int(round(1.0 / self.dt))) == 0:
      self.coast_profile = GAS_COAST_PROFILES[load_custom_config()["coast_level"]]
    self._custom_cfg_frame += 1

    # While the pedal overrides, the plan already shows the coast that follows: the controls use it until the first plan after the lift
    coast_next = (self.gas_pressed_while_engaged and self.a_cruise < 0.0 and v_ego > v_cruise + 0.3
                  and self.source == LongitudinalPlanSourceSP.cruise)
    previous_preview = self.motorway_preview
    self.motorway_preview = None
    continuous = False
    if (engaged and not reset_state and not sm["carState"].gasPressed and not self.gas_coast_active and not coast_next
        and self.source == LongitudinalPlanSourceSP.cruise
        and 0. < ahead_m < 10000. and self.road_cap > 0. and v_ego > self.road_cap + 1.):
      # Reject stale, changed or discontinuous previews. Map updates are 1 Hz.
      continuous = (previous_preview is not None and self.road_cap == previous_preview[0]
                    and 0. < (sla_ts - previous_preview[2]) * 1e-9 <= .15
                    and -5. <= previous_preview[1] - ahead_m <= v_ego * .15 + 5.)
      if continuous or (v_ego >= 25. and v_ego - self.road_cap >= 10.):
        self.motorway_preview = (self.road_cap, ahead_m, sla_ts)
    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt,
                                     gas_coast=self.gas_coast_active or coast_next, coast_profile=self.coast_profile,
                                     ahead_m=ahead_m, road_cap=self.road_cap, continuing_preview=continuous)
    self.a_cruise = LongitudinalPlannerSP.update_cruise_accel(self, self.a_cruise)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    _lead_one = sm['radarState'].leadOne
    model_action = sm['modelV2'].action
    # Match the monotonic timestamps from messaging.new_message for these Python services.
    now_ns = time.monotonic_ns()
    # An unmatched second target vetoes relaxed MPC headway; for green-light launch, ignore distant (>15 m) or adjacent-lane (|yRel|>2.2 m) second targets.
    launch_valid = launch_inputs_valid(sm, now_ns, require_single_lead=False)
    launch_second_target_ok = launch_valid and not _is_near_inlane_second_target(_lead_one, sm['radarState'].leadTwo)
    model_stop = model_action.shouldStop or output_should_stop_e2e
    # Poll once before evaluating either launch path.
    p4 = self.lead_pullaway.p4_radar
    p4_blocked = p4.poll_front_blocked(op_active=bool(sm['selfdriveState'].active or sm['selfdriveState'].enabled))
    self.tesla_tlssc.p4_enabled = p4.integration_enabled
    previous_wait = self.tesla_tlssc.launch_wait
    a_tlssc, should_stop_tlssc = self.tesla_tlssc.update(sm, v_ego, a_prev, reset_state)
    red_light_blocking = (
      self.tesla_tlssc.signal_ambiguous or self.tesla_tlssc.green_pending
      or self.tesla_tlssc.tl_red_visible or self.tesla_tlssc.red_active or self.tesla_tlssc.red_latched
      or self.tesla_tlssc.braking or a_tlssc < ACCEL_MAX or should_stop_tlssc
    )
    # Far back in a queue (>25 m from the stop line), distant arrow/head flips (signal_ambiguous alone,
    # with no red/brake/latch) should not stall follow-launch behind a moving lead.
    far_queue_ambiguous_relax = (
      _lead_one.present and self.tesla_tlssc.last_dist > 25.0
      and not (self.tesla_tlssc.green_pending or self.tesla_tlssc.tl_red_visible
               or self.tesla_tlssc.red_active or self.tesla_tlssc.red_latched
               or self.tesla_tlssc.braking or a_tlssc < ACCEL_MAX or should_stop_tlssc)
    )
    lead_signal_blocking = False if far_queue_ambiguous_relax else red_light_blocking
    # No P4 installed: all normal sensor, signal, MPC and driver checks still apply.
    p4_ok = not p4_blocked and p4.launch_permitted(time.monotonic())
    # Hard vetoes take precedence over a temporary stop requested by the model.
    def _launch_block(signal_blocking: bool) -> str | None:
      if not launch_valid:
        return "sensors"
      if not engaged or reset_state or not self.CP.openpilotLongitudinalControl or not sm['carControl'].longActive:
        return "inactive"
      if sm['carState'].gasPressed or sm['carState'].brakePressed:
        return "driver"
      if sm['carState'].stockFcw or sm['carState'].stockAeb or self.fcw:
        return "collision"
      if signal_blocking:
        return "signal"
      if not p4_ok:
        return "p4"
      if self.mpc.solution_status or not output_a_target_mpc > 0:
        return "mpc"
      if cruise_should_stop or not self.a_cruise > 0:
        return "cruise"
      if not (output_a_target_e2e > LAUNCH_E2E_ABORT and model_action.desiredAcceleration > LAUNCH_E2E_ABORT):
        return "model_brake"
      if not launch_second_target_ok:
        return "second_target"
      if output_should_stop_mpc:
        return "mpc_stop"
      return None

    block = _launch_block(red_light_blocking)
    tl_launch_ok = block is None and not model_stop
    green_block = block or ("lead" if _lead_one.present or self.tesla_tlssc.near_lead_blocked else None)
    green_requested = self.tesla_tlssc.launch_active
    launch_active, a_launch = self.tesla_tlssc.launch_assist(
      v_ego, output_a_target_e2e, allowed=green_block is None, allow_rolling=tl_launch_ok,
      model_stop=model_stop, model_ns=sm.logMonoTime["modelV2"], model_a=float(model_action.desiredAcceleration),
      model_goes=bool(model_action.shouldStop) and model_drives_off(float(model_action.desiredAcceleration), sm['modelV2'].velocity.x))
    waiting = self.tesla_tlssc.launch_wait
    wait_change = (previous_wait is None) != (waiting is None)
    if wait_change or (green_requested and not launch_active and not waiting):
      elapsed = max(0., time.monotonic() - previous_wait.start) if previous_wait else 0.
      if waiting:
        reason = "model_stop"
      elif launch_active:
        reason = "resumed"
      else:
        reason = green_block or ("timeout" if previous_wait and elapsed >= previous_wait.timeout else "cancelled")
      tl = self.tesla_tlssc
      cloudlog.info(f"green_launch sid={tl.session_id} reason={reason} wait_s={elapsed:.3f} "
                    f"v={v_ego:.2f} age={tl.dist_age:.3f} green={tl.green_last is not None} "
                    f"ambiguous={tl.signal_ambiguous} highway={tl.highway_suppressed} "
                    f"model_stop={bool(model_stop)} model_a={model_action.desiredAcceleration:.3f}")
    if launch_active:
      output_a_target_e2e = max(output_a_target_e2e, a_launch)
      output_should_stop_e2e = False

    lead_trend_ready = self.lead_pullaway.observe_lead_trend(
      v_ego=v_ego,
      lead_present=_lead_one.present,
      d_rel=_lead_one.dRel,
      v_lead=_lead_one.vLead,
      v_rel=_lead_one.vRel,
      red_light_blocking=lead_signal_blocking,
      track_id=_lead_one.radarTrackId,
      radar_ns=sm.logMonoTime["radarState"],
    ) if engaged and launch_valid else False
    # The model can keep its accel at zero, which reads as a stop, while its own path already drives off behind the lead.
    model_hesitates = self.lead_pullaway.model_hesitates(
      v_ego=v_ego,
      model_stop=bool(model_action.shouldStop),
      model_a=float(model_action.desiredAcceleration),
      model_v=sm['modelV2'].velocity.x,
      model_ns=sm.logMonoTime["modelV2"],
    )
    lead_block = _launch_block(lead_signal_blocking)
    # With a duplicated radar target the MPC can alternate between slots.
    same_lead = self.mpc.source == LongitudinalPlanSource.lead0 or (
      self.mpc.source == LongitudinalPlanSource.lead1 and _is_same_target(_lead_one, sm['radarState'].leadTwo))
    lead_ok = lead_block is None and (not model_stop or model_hesitates) and same_lead
    # Carry only motion evidence across one blocked tick, never an acceleration request.
    prior = self.lead_pullaway.release_motion(
      permitted=lead_trend_ready and same_lead and not red_light_blocking and not p4_blocked,
      block=lead_block, model_stop=model_stop, hesitates=model_hesitates, model_ns=sm.logMonoTime["modelV2"],
      model_a=min(output_a_target_e2e, float(model_action.desiredAcceleration)), mpc_a=output_a_target_mpc,
      observation=(sm.logMonoTime["radarState"], _lead_one.radarTrackId, _lead_one.dRel, _lead_one.vLead, _lead_one.vRel))
    lead_launch_active, a_lead_launch = self.lead_pullaway.update(
      v_ego=v_ego,
      engaged=lead_ok,
      prior_motion=prior,
      ego_moving=not model_stop and not sm["carState"].standstill and sm["carState"].aEgo > .1,
      sensors_valid=launch_valid,
      track_id=_lead_one.radarTrackId,
      radar_ns=sm.logMonoTime["radarState"],
      red_light_blocking=lead_signal_blocking,
      lead_present=_lead_one.present,
      d_rel=_lead_one.dRel,
      v_lead=_lead_one.vLead,
      v_rel=_lead_one.vRel,
      mpc_a=output_a_target_mpc,
      mpc_should_stop=output_should_stop_mpc,
      e2e_a=output_a_target_e2e,
      dt=self.dt,
      p4_blocked=p4_blocked,
    )
    lead_launch_active, a_lead_launch = self.lead_pullaway.limit_hesitant(
      lead_launch_active, a_lead_launch, model_hesitates=model_stop and model_hesitates,
      model_a=float(model_action.desiredAcceleration))
    model_holds = model_stop and not (lead_launch_active or launch_active)  # a launch on a stop: only while the model's path drives off
    if lead_launch_active:
      output_a_target_e2e = max(output_a_target_e2e, a_lead_launch)
      output_should_stop_e2e = False

    # Stop-and-go follow relax: while the lead clearly pulls away, let the model's accel through the lead MPC's
    # long standoff (bounded by a relaxed city gap and a lead-emergency-brake stop check; see tesla_drive_assist).
    relax_active, a_relax = self.lead_pullaway.follow_relax(
      v_ego=v_ego,
      engaged=engaged,
      red_light_blocking=lead_signal_blocking,
      lead_present=_lead_one.present,
      d_rel=_lead_one.dRel,
      v_lead=_lead_one.vLead,
      v_rel=_lead_one.vRel,
      mpc_a=output_a_target_mpc,
      mpc_should_stop=output_should_stop_mpc,
      e2e_a=min(float(model_action.desiredAcceleration), output_a_target_e2e),
      dt=self.dt,
      a_lead=_lead_one.aLeadK,
      single_lead_valid=lead_launch_active and lead_ok and launch_second_target_ok,
    )
    if (p4.p4_ip and engaged and v_ego < 3.5 and now_ns >= self._next_launch_trace_ns
        and (wait_change or green_requested or self.tesla_tlssc.launch_pending or (_lead_one.present and _lead_one.vRel > 0))):
      self._next_launch_trace_ns = now_ns + 100_000_000
      launch_trace(sm.logMonoTime["modelV2"], p4, p4_ok, p4_blocked, launch_valid, red_light_blocking,
                   not sm['radarState'].leadTwo.present, self.mpc.source, output_a_target_mpc,
                   output_should_stop_mpc, model_action.desiredAcceleration, lead_launch_active, relax_active,
                   green=launch_active, model_stop=model_stop, sid=self.tesla_tlssc.session_id,
                   reason=green_block or ("model_stop" if model_stop else "model_recheck" if waiting else None),
                   wait_s=max(0., now_ns*1e-9 - waiting.start) if waiting else 0.,
                   trend=lead_trend_ready)
    if relax_active:
      output_a_target_mpc = a_relax

    _use_e2e = self.tesla_cem.should_use_e2e(
      v_ego=v_ego,
      curve_offset=curve_offset,
      tlssc_active=(self.tesla_tlssc.braking or self.tesla_tlssc.red_latched or launch_active),
      lead_status=_lead_one.present,
      d_rel=_lead_one.dRel,
      v_rel=_lead_one.vRel,
    )
    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (a_tlssc, LongitudinalPlanSource.cruise, should_stop_tlssc)]
    if model_holds and self.CP.brand == "tesla" and self.CP.openpilotLongitudinalControl and v_ego < LAUNCH_GUARD_MAX_V:
      output_should_stop_e2e = True
      output_a_target_e2e = min(0.0, output_a_target_e2e, float(model_action.desiredAcceleration))
      _use_e2e = True
    if _use_e2e:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))
    _l0_prob = float(sm['modelV2'].leadsV3[0].prob) if len(sm['modelV2'].leadsV3) > 0 else 0.0
    _cutin_on, _a_cutin = self.cutin_pre_decel.update(
      v_ego, engaged, sm['carState'].gasPressed, _lead_one.present, _lead_one.dRel, _lead_one.vRel, self.dt,
      e2e_a=float(model_action.desiredAcceleration),
      lead_prob=_l0_prob,
      stock_fcw=bool(sm['carState'].stockFcw),
    )
    if _cutin_on:
      candidates.append((_a_cutin, LongitudinalPlanSource.cruise, False))
    _corner_on, _a_corner = self.lead_pullaway.p4_radar.corner_guard_accel(v_ego, engaged, sm['carState'].gasPressed)
    if _corner_on:
      candidates.append((_a_corner, LongitudinalPlanSource.cruise, False))
    _center_aeb_on, _a_center_aeb = self.lead_pullaway.p4_radar.center_aeb_accel(v_ego, engaged, sm['carState'].gasPressed)
    if _center_aeb_on:
      candidates.append((_a_center_aeb, LongitudinalPlanSource.cruise, False))

    _hybrid_on, _a_hybrid, _stop_hybrid = self.hybrid_lat_only.update(v_ego, sm['carState'].aEgo, engaged, sm['carState'].gasPressed, self.dt)
    if _hybrid_on:
      # 人纵OP横: never auto-accelerate; lift-off produces smooth Tesla single-pedal regen, MPC emergency braking preserved
      if output_a_target_mpc < _a_hybrid:
        output_a_target = output_a_target_mpc
        self.mpc.source = self.mpc.source
      else:
        output_a_target = _a_hybrid
        self.mpc.source = LongitudinalPlanSource.cruise
      self.output_should_stop = output_should_stop_mpc or _stop_hybrid
    else:
      output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
      self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    # Wheel sync uses the final arbitration, not just the cruise candidate.
    if (self.road_speed_ceiling_kph and
        (not engaged or reset_state or not launch_valid or self.output_should_stop or model_stop or red_light_blocking or p4_blocked
         or sm["carState"].stockFcw or sm["carState"].stockAeb or self.fcw or sm["carState"].brakePressed
         or not launch_second_target_ok or _hybrid_on or _corner_on or _center_aeb_on
         or self.mpc.solution_status or not np.isfinite(self.output_a_target) or self.output_a_target < 0.
         or not np.isfinite(output_a_target_mpc) or output_a_target_mpc < 0.
         or (_lead_one.present and _lead_one.vRel < -.5))):
      self.road_speed_ceiling_kph = 0.
    if _corner_on or _center_aeb_on:
      brake_trace(self.lead_pullaway.p4_radar, candidates, _corner_on, _center_aeb_on,
                  _hybrid_on, self.output_a_target, sm.logMonoTime["modelV2"])
    self.lead_pullaway.p4_radar.update_hard_brake(
      engaged=engaged,
      v_ego=v_ego,
      a_target=float(self.output_a_target),
      a_ego=float(sm['carState'].aEgo),
      lead_present=_lead_one.present,
      d_rel=_lead_one.dRel,
      v_rel=_lead_one.vRel,
    )

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
