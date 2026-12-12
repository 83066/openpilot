#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.turn_accel_cap import TurnAccelCap  # sp-npu: turn-accel-cap
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.selfdrive.controls.lib.tesla_drive_assist import (
  CutinPreDecelController,
  HybridLatOnlyController,
  LeadPullawayLaunchController,
)

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, dt, a_min):
  if not (np.isfinite(v_cruise) and np.isfinite(v_ego)):
    return float(a_cruise_prev) if np.isfinite(a_cruise_prev) else 0.0
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  if np.isfinite(a_cruise_prev):
    target_accel = np.clip(target_accel, a_cruise_prev - j_cruise * dt, a_cruise_prev + j_cruise * dt)

  return float(target_accel)


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.curve_speed = CurveSpeed(dt)
    self.turn_accel_cap = TurnAccelCap(CP, dt)  # sp-npu: turn-accel-cap

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.lead_pullaway = LeadPullawayLaunchController()
    self.cutin_pre_decel = CutinPreDecelController()
    self.hybrid_lat_only = HybridLatOnlyController()

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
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
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], self.radar_state, personality=sm['selfdriveState'].personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, self.radar_state, personality=sm['selfdriveState'].personality)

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
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, self.dt, self.scc.cruise_decel_limit(A_CRUISE_MIN))
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    engaged = not long_control_off
    _lead_one = self.lead_radar_state(sm).leadOne
    lead_launch_active, a_lead_launch = self.lead_pullaway.update(
      v_ego=v_ego,
      engaged=engaged,
      gas_pressed=sm['carState'].gasPressed,
      lead_present=_lead_one.present,
      d_rel=_lead_one.dRel,
      v_rel=_lead_one.vRel,
      v_lead=_lead_one.vLead,
      e2e_a=output_a_target_e2e,
      dt=self.dt,
      op_active=bool(sm['selfdriveState'].active or sm['selfdriveState'].enabled),
    )
    if lead_launch_active:
      output_a_target_e2e = max(output_a_target_e2e, a_lead_launch)
      output_should_stop_e2e = False

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    _l0_prob = float(sm['modelV2'].leadsV3[0].prob) if len(sm['modelV2'].leadsV3) > 0 else 0.0
    _cutin_on, _a_cutin = self.cutin_pre_decel.update(
      v_ego, engaged, sm['carState'].gasPressed, _lead_one.present, _lead_one.dRel, _lead_one.vRel, self.dt,
      e2e_a=float(sm['modelV2'].action.desiredAcceleration),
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
      if output_a_target_mpc < _a_hybrid:
        output_a_target = output_a_target_mpc
      else:
        output_a_target = _a_hybrid
        self.mpc.source = LongitudinalPlanSource.cruise
      self.output_should_stop = output_should_stop_mpc or _stop_hybrid
    else:
      output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
      output_a_target = min(output_a_target, self.turn_accel_cap.update(sm, reset_state))  # sp-npu: turn-accel-cap
      self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    if lead_launch_active:
      self.output_should_stop = should_stop(v_ego, output_a_target)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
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
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = self.lead_radar_state(sm).leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
