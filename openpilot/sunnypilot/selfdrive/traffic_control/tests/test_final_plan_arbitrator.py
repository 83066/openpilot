from types import SimpleNamespace as ns

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.sunnypilot.selfdrive.traffic_control.controller import TrafficControlConfig, TrafficControlMode, TrafficControlPhase
from openpilot.sunnypilot.selfdrive.traffic_control.final_plan_arbitrator import (
  FinalPlanArbitrator,
  FIRM_STOP_JERK,
  MAX_TRAFFIC_STOP_BRAKE,
  MOVING_GREEN_SPEED,
  START_JERK_LIMIT,
  START_MAX_ACCEL,
  START_MAX_DURATION_NS,
  START_NEAR_LEAD_DISTANCE,
  STOP_RELEASE_JERK,
  STOP_TIGHTEN_JERK,
  START_MAX_SPEED,
  TrafficPlanAction,
  TrafficStartBlockReason,
  create_final_plan_arbitrator,
)
from openpilot.sunnypilot.selfdrive.traffic_control.radar_state import TrafficRadarSource
from openpilot.sunnypilot.selfdrive.traffic_control.tests.test_radar_state import red_light_sm


NOW_NS = 1_000_000_000
LEAD_SOURCES = (
  log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  log.LongitudinalPlan.LongitudinalPlanSource.lead1,
  log.LongitudinalPlan.LongitudinalPlanSource.lead2,
)


def test_go_constants_and_first_cycle_numerics_are_frozen():
  assert START_MAX_ACCEL == 1.6
  assert START_MAX_SPEED == 2.5
  assert START_MAX_DURATION_NS == 3_000_000_000
  assert START_JERK_LIMIT == 1.0
  assert START_NEAR_LEAD_DISTANCE == 8.0

  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=100, session_id=100, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=101, session_id=100, distance=0.0, v_ego=0.0,
  )
  plan = base_plan(a_target=0.1)
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)
  assert plan.aTarget == pytest.approx(0.25)
  assert not plan.shouldStop
  assert plan.allowThrottle
  np.testing.assert_allclose(plan.speeds, [
    0.0, 0.000095367431640625, 0.001239776611328125, 0.00553131103515625,
    0.01621246337890625, 0.037670135498046875, 0.07543563842773438,
    0.1361846923828125, 0.2277374267578125, 0.3590583801269531,
    0.5402565002441406, 0.7825851440429688, 1.0984420776367188,
    1.4890670776367188, 1.9109420776367188, 2.3640670776367188,
    2.8484420776367188,
  ])
  np.testing.assert_allclose(plan.accels, [
    0.0, 0.009765625, 0.0390625, 0.087890625, 0.15625, 0.244140625,
    0.3515625, 0.478515625, 0.625, 0.791015625, 0.9765625, 1.181640625,
    1.40625, 1.6, 1.6, 1.6, 1.6,
  ])
  np.testing.assert_allclose(plan.jerks, [
    1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
    0.7936000000000004, 0.0, 0.0, 0.0, 0.0,
  ])


def test_start_veto_holds_a_green_start():
  # TeslaChLongSafety holds a full stop behind a car only 0x5D9 sees: a same-session green must not launch into it.
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  veto = [True]
  arbitrator.start_veto = lambda: veto[0]
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=100, session_id=100, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=101, session_id=100, distance=0.0, v_ego=0.0,
  )
  plan = base_plan(a_target=0.0, should_stop=True)
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)
  assert plan.aTarget <= 0.0 and plan.shouldStop
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead
  veto[0] = False  # the 0x5D9 target pulled away: the same green may start now
  plan = base_plan(a_target=0.1)
  arbitrator.apply(plan, green, NOW_NS + 100_000_000)
  assert plan.aTarget == pytest.approx(0.25) and not plan.shouldStop


def test_moving_green_release_leaves_the_base_plan_unchanged():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=102, session_id=102, distance=25.0, v_ego=8.0,
  )
  arbitrator.apply(base_plan(a_target=-0.8, should_stop=True), red, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=103, session_id=102, distance=0.0, v_ego=8.0,
  )
  plan = base_plan(a_target=-0.8, should_stop=True)
  original = plan_output(plan)
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)
  assert plan_output(plan) == original
  assert arbitrator.diagnostics.start_requested
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


class FakeSubMaster:
  def __init__(self, values):
    self.values = values
    self.seen = dict.fromkeys(values, True)
    self.alive = dict.fromkeys(values, True)
    self.valid = dict.fromkeys(values, True)

  def __getitem__(self, key):
    return self.values[key]


def base_plan(*, a_target=0.4, should_stop=False, has_lead=False,
              source=log.LongitudinalPlan.LongitudinalPlanSource.cruise):
  return ns(
    speeds=[8.0] * 17,
    accels=[a_target] * 17,
    jerks=[0.0] * 17,
    aTarget=a_target,
    shouldStop=should_stop,
    allowThrottle=True,
    hasLead=has_lead,
    longitudinalPlanSource=source,
  )


def plan_output(plan):
  return (list(plan.speeds), list(plan.accels), list(plan.jerks), plan.aTarget,
          plan.shouldStop, plan.allowThrottle, plan.hasLead)


def fake_sm(*, phase=TrafficControlPhase.off, light_state=0, target=False,
            allowed=False, start=False, event_id=0, distance=30.0,
            v_ego=8.0, base_model_stop=False, session_id=None, direction_unknown=False,
            personality=log.LongitudinalPersonality.standard):
  traffic = ns(
    phase=int(phase), lightState=light_state, targetPresent=target,
    controlAllowed=allowed, plannerStartRequested=start, eventId=event_id,
    distanceToStopPoint=distance, publishMonoTime=NOW_NS, confidence=1.0,
    shouldStop=phase == TrafficControlPhase.hold, mode=4,
    oemTargetDistance=distance + 5.0, rawDistance=distance + 5.0, sourceBus=2, quality=2,
    stopSessionId=event_id if session_id is None else session_id,
    directionUnknown=direction_unknown,
    driverOverrideActive=False, canRemaining=distance,
    stationInnovation=0.0,
    stopControlAllowed=allowed, stopSafetyAllowed=allowed,
    rawObservationFresh=True, observationAgeMs=0.0,
    stopDirectionUnknown=direction_unknown,
  )
  no_lead = ns(present=False, dRel=0.0)
  return FakeSubMaster({
    "trafficRadarState": traffic,
    "radarState": ns(leadOne=no_lead, leadTwo=ns(present=False, dRel=0.0)),
    "carState": ns(vEgo=v_ego, aEgo=0.0, gasPressed=False, brakePressed=False, vCruise=50.0),
    "carControl": ns(enabled=True, longActive=True, leftBlinker=False, rightBlinker=False),
    "controlsState": ns(forceDecel=False),
    "modelV2": ns(action=ns(shouldStop=base_model_stop)),
    "selfdriveState": ns(personality=personality),
  })


def test_no_target_is_output_transparent():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  plan = base_plan()
  original = (list(plan.speeds), list(plan.accels), list(plan.jerks), plan.aTarget,
              plan.shouldStop, plan.allowThrottle)

  arbitrator.apply(plan, fake_sm(), NOW_NS)

  assert (plan.speeds, plan.accels, plan.jerks, plan.aTarget,
          plan.shouldStop, plan.allowThrottle) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


@pytest.mark.parametrize("mode", [0, 1])
def test_disabled_or_legacy_observe_clears_a_latched_hold_and_is_output_transparent(mode):
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=201, session_id=201, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)

  observe = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=False, event_id=201, session_id=201, distance=0.0, v_ego=0.0,
  )
  observe["trafficRadarState"].mode = mode
  plan = base_plan(a_target=0.4, should_stop=False)
  original = plan_output(plan)
  observe["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(plan, observe, NOW_NS + 50_000_000)

  assert plan_output(plan) == original
  assert not arbitrator.diagnostics.applied
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_stop_not_applied_when_base_plan_is_already_more_conservative():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=202, session_id=202, distance=20.0, v_ego=5.0,
  )
  plan = base_plan(a_target=-3.0, should_stop=True)
  plan.speeds = [0.0] * len(plan.speeds)
  plan.accels = [-3.0] * len(plan.accels)
  plan.jerks = [0.0] * len(plan.jerks)
  plan.allowThrottle = False
  original = plan_output(plan)

  arbitrator.apply(plan, red, NOW_NS)

  assert plan_output(plan) == original
  assert not arbitrator.diagnostics.applied
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_future_stop_constraint_is_active_but_not_currently_applied_behind_a_lead():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=209, session_id=209, distance=20.0, v_ego=0.1,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = 4.0
  plan = base_plan(
    a_target=-0.1, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original_a_target = plan.aTarget
  original_should_stop = plan.shouldStop

  arbitrator.apply(plan, red, NOW_NS)

  assert plan.aTarget == original_a_target
  assert plan.shouldStop == original_should_stop
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert not arbitrator.diagnostics.applied
  message = messaging.new_message("longitudinalPlanSP")
  arbitrator.annotate_plan_sp(message.longitudinalPlanSP)
  target = message.longitudinalPlanSP.teslaTrafficControl
  assert target.active
  assert not target.applied
  assert target.action == int(TrafficPlanAction.stop)


def test_should_stop_change_alone_is_currently_applied():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=224, session_id=224, distance=0.0, v_ego=0.0,
  )
  plan = base_plan(a_target=0.0, should_stop=False)

  arbitrator.apply(plan, hold, NOW_NS)

  assert plan.aTarget == 0.0
  assert plan.shouldStop
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert arbitrator.diagnostics.applied


def test_current_acceleration_attribution_ignores_only_the_documented_noise_tolerance():
  plan = base_plan(a_target=0.0)
  before = FinalPlanArbitrator._plan_snapshot(plan)

  plan.aTarget = 0.001
  assert not FinalPlanArbitrator._actuation_changed(before, plan)

  plan.aTarget = 0.00101
  assert FinalPlanArbitrator._actuation_changed(before, plan)


def test_stop_is_radar_independent_but_active_start_fails_closed_without_radar_state():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=110, session_id=110, distance=0.0, v_ego=0.0,
  )
  for health in (red.seen, red.alive, red.valid):
    health.pop("radarState")
  red.values.pop("radarState")
  held = base_plan(a_target=0.0, should_stop=True)
  arbitrator.apply(held, red, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=111, session_id=110, distance=0.0, v_ego=0.0,
  )
  for health in (green.seen, green.alive, green.valid):
    health.pop("radarState")
  green.values.pop("radarState")
  plan = base_plan(a_target=0.1)
  original = plan_output(plan)
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert plan_output(plan) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead

  rolling = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  moving_red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=112, session_id=112, distance=25.0, v_ego=8.0,
  )
  for health in (moving_red.seen, moving_red.alive, moving_red.valid):
    health.pop("radarState")
  moving_red.values.pop("radarState")
  rolling.apply(base_plan(a_target=-0.8, should_stop=True), moving_red, NOW_NS)

  moving_green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=113, session_id=112, distance=0.0, v_ego=8.0,
  )
  for health in (moving_green.seen, moving_green.alive, moving_green.valid):
    health.pop("radarState")
  moving_green.values.pop("radarState")
  rolling_plan = base_plan(a_target=-0.8, should_stop=True)
  rolling.apply(rolling_plan, moving_green, NOW_NS + 50_000_000)

  assert rolling.diagnostics.action == TrafficPlanAction.none
  assert rolling.diagnostics.start_requested
  assert not rolling.diagnostics.start_applied
  assert rolling_plan.aTarget == pytest.approx(-0.8)
  assert rolling_plan.shouldStop


def test_far_red_is_tracked_without_constraining_before_the_dynamic_braking_horizon():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  plan = base_plan(a_target=0.4)
  original = (list(plan.speeds), list(plan.accels), list(plan.jerks), plan.aTarget,
              plan.shouldStop, plan.allowThrottle)
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=70, distance=190.0, v_ego=20.0,
  )

  arbitrator.apply(plan, sm, NOW_NS)

  assert (plan.speeds, plan.accels, plan.jerks, plan.aTarget,
          plan.shouldStop, plan.allowThrottle) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_dynamic_braking_horizon_tracks_speed_and_longitudinal_personality():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  relaxed = arbitrator._traffic_activation_distance(fake_sm(
    v_ego=14.0, personality=log.LongitudinalPersonality.relaxed,
  ))
  standard = arbitrator._traffic_activation_distance(fake_sm(
    v_ego=14.0, personality=log.LongitudinalPersonality.standard,
  ))
  aggressive = arbitrator._traffic_activation_distance(fake_sm(
    v_ego=14.0, personality=log.LongitudinalPersonality.aggressive,
  ))
  low_speed = arbitrator._traffic_activation_distance(fake_sm(v_ego=5.0))

  assert relaxed > standard > aggressive > low_speed


def test_aggressive_yellow_horizon_uses_the_standard_comfort_admission_style():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  aggressive_sm = fake_sm(v_ego=20.0, personality=log.LongitudinalPersonality.aggressive)
  aggressive_sm["carState"].aEgo = 2.0
  standard_sm = fake_sm(v_ego=20.0, personality=log.LongitudinalPersonality.standard)
  standard_sm["carState"].aEgo = 2.0

  aggressive_red = arbitrator._traffic_activation_distance(aggressive_sm)
  aggressive_yellow = arbitrator._traffic_activation_distance(aggressive_sm, yellow_admission=True)
  standard_yellow = arbitrator._traffic_activation_distance(standard_sm, yellow_admission=True)

  assert aggressive_yellow == pytest.approx(standard_yellow)
  assert aggressive_yellow > aggressive_red


def test_standard_style_arms_before_route5a_high_speed_stop_becomes_harsh():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=75, session_id=75, distance=115.0, v_ego=17.3,
    personality=log.LongitudinalPersonality.standard,
  )
  plan = base_plan(a_target=-0.3)

  arbitrator.apply(plan, sm, NOW_NS)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.traffic_a_target < 0.0


def test_dynamic_braking_horizon_latches_until_the_stop_event_ends():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  entering = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=74, distance=55.0, v_ego=14.0,
  )
  arbitrator.apply(base_plan(), entering, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  # Slowing down shrinks the computed horizon below the remaining distance,
  # but an already armed event must keep a continuous stop constraint.
  slowed = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=74, distance=50.0, v_ego=5.0,
  )
  arbitrator.apply(base_plan(), slowed, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop


def test_target_replacement_keeps_an_armed_stop_for_the_same_session():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  first = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=80, session_id=20, distance=40.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(), first, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  replacement = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=81, session_id=20, distance=100.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(), replacement, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop


def test_signal_loss_recovery_new_session_rechecks_stop_feasibility():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=300, session_id=300, distance=30.0, v_ego=5.0,
  )
  arbitrator.apply(base_plan(a_target=0.4), red, NOW_NS)
  assert arbitrator._armed_stop_session_id == 300
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  lost = fake_sm(
    phase=TrafficControlPhase.release, light_state=0, target=False,
    allowed=True, event_id=300, session_id=300, distance=0.0, v_ego=5.0,
  )
  lost["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(base_plan(a_target=0.4), lost, NOW_NS + 50_000_000)

  recovered = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=301, session_id=301, distance=2.0, v_ego=20.0,
  )
  recovered["trafficRadarState"].publishMonoTime = NOW_NS + 100_000_000
  plan = base_plan(a_target=0.4)
  arbitrator.apply(plan, recovered, NOW_NS + 100_000_000)

  assert arbitrator._armed_stop_session_id == 0
  assert arbitrator._rejected_stop_session_id == 301
  assert arbitrator.diagnostics.action != TrafficPlanAction.stop
  assert not arbitrator.diagnostics.terminal_catch_active


def test_missing_radar_state_preserves_committed_traffic_hold():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=82, session_id=21, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  for health in (hold.seen, hold.alive, hold.valid):
    health.pop("radarState")
  hold.values.pop("radarState")
  plan = base_plan(a_target=0.25, should_stop=False)
  arbitrator.apply(plan, hold, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert plan.shouldStop
  assert plan.aTarget <= 0.0


def test_armed_stop_has_bounded_raw_can_dropout_grace_and_hold_stays_latched():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  stopping = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=85, session_id=24, distance=40.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(), stopping, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  stopping["trafficRadarState"].stopControlAllowed = False
  stopping["trafficRadarState"].rawObservationFresh = False
  stopping["trafficRadarState"].observationAgeMs = 900.0
  arbitrator.apply(base_plan(), stopping, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  stopping["trafficRadarState"].observationAgeMs = 5000.0
  arbitrator.apply(base_plan(), stopping, NOW_NS + 100_000_000)
  assert arbitrator.diagnostics.action != TrafficPlanAction.stop

  held = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=86, session_id=25, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), held, NOW_NS + 150_000_000)
  held["trafficRadarState"].stopControlAllowed = False
  held["trafficRadarState"].rawObservationFresh = False
  held["trafficRadarState"].observationAgeMs = 5000.0
  plan = base_plan(a_target=0.2)
  arbitrator.apply(plan, held, NOW_NS + 200_000_000)
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert plan.shouldStop


def test_stale_grace_never_bypasses_a_stop_safety_gate():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  stopping = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=114, session_id=114, distance=40.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(), stopping, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  stopping["trafficRadarState"].stopControlAllowed = False
  stopping["trafficRadarState"].stopSafetyAllowed = False
  stopping["trafficRadarState"].stopDirectionUnknown = True
  stopping["trafficRadarState"].rawObservationFresh = False
  stopping["trafficRadarState"].observationAgeMs = 900.0
  plan = base_plan()
  arbitrator.apply(plan, stopping, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.release
  assert plan.aTarget > 0.0


def test_new_off_frame_at_zero_age_keeps_an_armed_stop_continuous():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  stopping = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=115, session_id=115, distance=40.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(), stopping, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  stopping["trafficRadarState"].stopControlAllowed = False
  stopping["trafficRadarState"].stopSafetyAllowed = True
  stopping["trafficRadarState"].rawObservationFresh = False
  stopping["trafficRadarState"].observationAgeMs = 0.0
  stopping["trafficRadarState"].rawDistance = 254.0
  arbitrator.apply(base_plan(), stopping, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop


def test_missing_raw_frame_still_cannot_use_zero_age_dropout_grace():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  stopping = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=116, session_id=116, distance=30.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(), stopping, NOW_NS)
  stopping["trafficRadarState"].stopControlAllowed = False
  stopping["trafficRadarState"].rawObservationFresh = False
  stopping["trafficRadarState"].observationAgeMs = 0.0
  stopping["trafficRadarState"].rawDistance = 255.0

  arbitrator.apply(base_plan(), stopping, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.action != TrafficPlanAction.stop


def test_stop_is_shadow_when_physics_cannot_stop_within_trusted_distance():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=83, session_id=22, distance=195.0,
    v_ego=120.0 / 3.6,
  )
  plan = base_plan(a_target=0.2)
  arbitrator.apply(plan, sm, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert plan.aTarget == 0.2


def test_route08_initially_impossible_stop_cannot_rearm_as_terminal_catch_at_zero():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  late = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=208, session_id=208, distance=10.0, v_ego=7.6,
  )
  first = base_plan(a_target=-1.5, should_stop=True)
  arbitrator.apply(first, late, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.terminal_catch_active

  late["carState"].vEgo = 1.6
  late["trafficRadarState"].distanceToStopPoint = 0.0
  late["trafficRadarState"].rawDistance = 0.0
  late["trafficRadarState"].publishMonoTime = NOW_NS + 500_000_000
  terminal = base_plan(a_target=-1.4, should_stop=True)
  original = plan_output(terminal)
  arbitrator.apply(terminal, late, NOW_NS + 500_000_000)

  assert plan_output(terminal) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.terminal_catch_active


def test_infeasible_red_after_rejected_yellow_remains_rejected():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  yellow = fake_sm(
    phase=TrafficControlPhase.yellowStop, light_state=3, target=True,
    allowed=True, event_id=212, session_id=212, distance=26.9, v_ego=10.707,
    personality=log.LongitudinalPersonality.standard,
  )
  yellow["carState"].aEgo = -1.111
  plan = base_plan(a_target=-1.04)
  original = plan_output(plan)
  arbitrator.apply(plan, yellow, NOW_NS)

  assert plan_output(plan) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.applied

  yellow["trafficRadarState"].phase = int(TrafficControlPhase.braking)
  yellow["trafficRadarState"].lightState = 1
  yellow["trafficRadarState"].distanceToStopPoint = 15.0
  yellow["trafficRadarState"].publishMonoTime = NOW_NS + 500_000_000
  yellow["carState"].vEgo = 8.0
  red = base_plan(a_target=-1.2)
  original = plan_output(red)
  arbitrator.apply(red, yellow, NOW_NS + 500_000_000)

  assert plan_output(red) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


@pytest.mark.parametrize(("red_distance", "red_accel", "personality", "arms"), [
  (24.6, 0.0, log.LongitudinalPersonality.aggressive, False),
  (26.0, -0.2, log.LongitudinalPersonality.aggressive, True),
  (26.0, 0.0, log.LongitudinalPersonality.relaxed, True),
])
def test_red_after_rejected_yellow_requires_margin_and_executable_stop(red_distance, red_accel, personality, arms):
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.yellowStop, light_state=3, target=True, allowed=True,
    session_id=212, distance=red_distance + 4.0, v_ego=8.0, personality=personality,
  )
  yellow = base_plan()
  original = plan_output(yellow)
  arbitrator.apply(yellow, sm, NOW_NS)
  assert plan_output(yellow) == original
  assert arbitrator._rejected_stop_session_id == 212

  # A confirmed red is admitted on the firm envelope (3 m/s^2, FIRM_STOP_JERK) it is then executed with, whatever the
  # personality: about 22.7 m at 8 m/s with no decel. The 2.2 m margin rules out 24.6 m.
  traffic = sm["trafficRadarState"]
  traffic.phase = int(TrafficControlPhase.braking)
  traffic.lightState = 1
  traffic.distanceToStopPoint = red_distance
  traffic.publishMonoTime = NOW_NS + 500_000_000
  sm["carState"].aEgo = red_accel
  red = base_plan()
  arbitrator.apply(red, sm, traffic.publishMonoTime)
  if arms:
    assert arbitrator._armed_stop_session_id == 212
    assert arbitrator.diagnostics.action == TrafficPlanAction.stop
    assert red.aTarget < 0.0
  else:
    assert arbitrator._rejected_stop_session_id == 212
    assert arbitrator.diagnostics.action == TrafficPlanAction.none
    assert plan_output(red) == original


@pytest.mark.parametrize("personality", [
  log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard, log.LongitudinalPersonality.aggressive,
])
@pytest.mark.parametrize("red_distance", [26.0, 27.0, 28.0])
def test_red_after_rejected_yellow_stops_at_the_line(personality, red_distance):
  # Device: Relaxed admitted on the hard envelope but braked with its own 0.55 jerk and stopped 4.8 m past the line.
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.yellowStop, light_state=3, target=True, allowed=True,
    session_id=212, distance=red_distance + 1.0, v_ego=8.0, personality=personality,
  )
  arbitrator.apply(base_plan(), sm, NOW_NS)
  assert arbitrator._rejected_stop_session_id == 212
  traffic = sm["trafficRadarState"]
  traffic.phase = int(TrafficControlPhase.braking)
  traffic.lightState = 1
  now, v, a, distance = NOW_NS + 500_000_000, 8.0, 0.0, red_distance
  actuator = [0.0] * 4  # 0.2 s actuator delay at 20 Hz
  while v >= 0.3:
    traffic.distanceToStopPoint, traffic.rawDistance, traffic.publishMonoTime = max(distance, 0.0), max(distance, 0.0) + 5.0, now
    sm["carState"].vEgo, sm["carState"].aEgo = v, a
    plan = base_plan(a_target=0.0)
    plan.speeds = [v] * 17
    arbitrator.apply(plan, sm, now)
    assert arbitrator._armed_stop_session_id == 212
    actuator.append(plan.aTarget)
    a = actuator.pop(0)
    v = max(0.0, v + a * 0.05)
    distance -= v * 0.05
    now += 50_000_000
  assert distance > -0.5


def test_firm_red_stop_executes_with_the_admission_brake_ceiling():
  # Admission assumes MAX_TRAFFIC_STOP_BRAKE; a Relaxed style capped at ~2.3 m/s^2 would execute a weaker envelope.
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(v_ego=20.0, distance=104.54, personality=log.LongitudinalPersonality.relaxed)
  style = arbitrator._traffic_stop_style(sm, remaining_distance=104.54, terminal=False, firm=True)
  assert style.comfort_brake == MAX_TRAFFIC_STOP_BRAKE and style.jerk_limit >= FIRM_STOP_JERK
  assert arbitrator._traffic_stop_style(sm, remaining_distance=104.54, terminal=False).comfort_brake < MAX_TRAFFIC_STOP_BRAKE


def test_driver_pass_clears_latched_hold_even_if_planner_missed_gas():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True, allowed=True,
    session_id=212, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(), hold, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold

  # The traffic producer saw the brief pedal press; the planner only sees
  # the latched pass after longitudinal control becomes active again.
  driver_pass = fake_sm(phase=TrafficControlPhase.driverPass, light_state=1, v_ego=0.0)
  plan = base_plan()
  original = plan_output(plan)
  arbitrator.apply(plan, driver_pass, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.phase == TrafficControlPhase.driverPass
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert plan_output(plan) == original


@pytest.mark.parametrize(("field", "value"), [
  ("vEgo", float("nan")),
  ("aEgo", float("nan")),
  ("vEgo", float("inf")),
])
def test_non_finite_vehicle_state_rejects_stop_ownership_without_mutating_the_plan(field, value):
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=219, session_id=219, distance=20.0, v_ego=5.0,
  )
  setattr(red["carState"], field, value)
  plan = base_plan(a_target=0.2)
  original = plan_output(plan)

  arbitrator.apply(plan, red, NOW_NS)

  assert plan_output(plan) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.applied


def test_non_finite_motion_sample_cannot_poison_an_already_armed_stop_profile():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=222, session_id=222, distance=40.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(a_target=0.4), red, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  red["carState"].aEgo = float("nan")
  red["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  plan = base_plan(a_target=0.2)
  arbitrator.apply(plan, red, NOW_NS + 50_000_000)

  assert plan.aTarget == 0.0
  assert not plan.shouldStop
  assert not plan.allowThrottle
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied


def test_non_finite_motion_sample_preserves_an_owned_standstill_hold():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=225, session_id=225, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0), hold, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold

  hold["carState"].aEgo = float("nan")
  hold["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  plan = base_plan(a_target=0.8, should_stop=False)
  arbitrator.apply(plan, hold, NOW_NS + 50_000_000)

  assert plan.aTarget == 0.0
  assert plan.shouldStop
  assert not plan.allowThrottle
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert arbitrator.diagnostics.applied


def test_driver_override_clears_hold_even_when_the_motion_sample_is_non_finite():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=226, session_id=226, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0), hold, NOW_NS)
  assert arbitrator._hold_latched

  radar_sm = red_light_sm()
  car_state, car_control = hold["carState"], hold["carControl"]
  radar_sm.messages.update(carState=car_state, carControl=car_control)
  radar_sm["carStateSP"].teslaTrafficControl.frameMonoTime = NOW_NS
  radar_sm["carStateSP"].teslaTrafficControl.distance = 5.0
  source = TrafficRadarSource(TrafficControlConfig(mode=TrafficControlMode.stopGo))
  car_state.leftBlinker = car_state.rightBlinker = False
  car_state.aEgo = float("nan")
  car_state.gasPressed = True
  car_control.longActive = False
  traffic = source.update(radar_sm, NOW_NS + 50_000_000).trafficRadarState
  assert traffic.phase == TrafficControlPhase.off
  assert not traffic.targetPresent
  hold.values["trafficRadarState"] = traffic
  override = base_plan(a_target=0.8)
  original = plan_output(override)
  arbitrator.apply(override, hold, NOW_NS + 50_000_000)

  assert plan_output(override) == original
  assert not arbitrator._hold_latched

  car_state.aEgo = 0.0
  car_state.gasPressed = False
  hold.values["trafficRadarState"] = source.update(radar_sm, NOW_NS + 100_000_000).trafficRadarState
  arbitrator.apply(base_plan(a_target=0.8), hold, NOW_NS + 100_000_000)

  car_control.longActive = True
  recovered = base_plan(a_target=0.8)
  original = plan_output(recovered)
  arbitrator.apply(recovered, hold, NOW_NS + 150_000_000)

  assert plan_output(recovered) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_early_yellow_with_clear_comfort_margin_still_stops():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  yellow = fake_sm(
    phase=TrafficControlPhase.yellowStop, light_state=3, target=True,
    allowed=True, event_id=213, session_id=213, distance=60.0, v_ego=10.0,
    personality=log.LongitudinalPersonality.standard,
  )
  plan = base_plan(a_target=0.4)
  arbitrator.apply(plan, yellow, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied


@pytest.mark.parametrize("personality", [
  log.LongitudinalPersonality.relaxed,
  log.LongitudinalPersonality.standard,
  log.LongitudinalPersonality.aggressive,
])
def test_marginal_flashing_green_uses_comfort_admission_and_stays_rejected_after_red(personality):
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  flash = fake_sm(
    phase=TrafficControlPhase.flashingGreenStop, light_state=4, target=True,
    allowed=True, event_id=221, distance=40.0, v_ego=10.0, personality=personality,
  )
  plan = base_plan(a_target=0.4)
  original = plan_output(plan)
  arbitrator.apply(plan, flash, NOW_NS)

  # Forty metres fits the hard braking envelope but not the comfortable
  # yellow/flash envelope. An advance warning must not introduce a harsh STOP.
  assert plan_output(plan) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none

  flash["trafficRadarState"].phase = int(TrafficControlPhase.braking)
  flash["trafficRadarState"].lightState = 1
  flash["trafficRadarState"].distanceToStopPoint = 15.0
  flash["trafficRadarState"].publishMonoTime = NOW_NS + 500_000_000
  flash["carState"].vEgo = 5.0
  red = base_plan(a_target=-0.5)
  original = plan_output(red)
  arbitrator.apply(red, flash, NOW_NS + 500_000_000)

  assert plan_output(red) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.terminal_catch_active


def test_aggressive_flashing_green_uses_the_earlier_comfort_activation_horizon():
  flash = fake_sm(
    phase=TrafficControlPhase.flashingGreenStop, light_state=4, target=True,
    allowed=True, event_id=222, v_ego=15.0,
    personality=log.LongitudinalPersonality.aggressive,
  )
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red_horizon = arbitrator._traffic_activation_distance(flash)
  comfort_horizon = arbitrator._traffic_activation_distance(flash, yellow_admission=True)
  flash["trafficRadarState"].distanceToStopPoint = (red_horizon + comfort_horizon) / 2.0
  plan = base_plan(a_target=0.4)
  arbitrator.apply(plan, flash, NOW_NS)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert plan.aTarget < 0.0

  # The ordinary RED activation distance retains its existing behavior.
  red_arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  flash["trafficRadarState"].phase = int(TrafficControlPhase.braking)
  flash["trafficRadarState"].lightState = 1
  red_plan = base_plan(a_target=0.4)
  original = plan_output(red_plan)
  red_arbitrator.apply(red_plan, flash, NOW_NS)
  # Not armed and no braking; just outside the horizon the pre-arm coast only lifts throttle at 1 m/s^3.
  assert red_arbitrator._armed_stop_session_id == 0
  assert plan_output(red_plan)[:3] == original[:3]
  assert red_plan.aTarget == pytest.approx(0.4 - STOP_RELEASE_JERK * 0.05)


def test_early_flashing_green_with_clear_comfort_margin_stops_before_yellow():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  flash = fake_sm(
    phase=TrafficControlPhase.flashingGreenStop, light_state=4, target=True,
    allowed=True, event_id=223, distance=60.0, v_ego=10.0,
  )
  plan = base_plan(a_target=0.4)
  arbitrator.apply(plan, flash, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert not arbitrator.diagnostics.start_applied


def test_decided_stop_sessions_do_not_recompute_stop_ownership_envelopes(monkeypatch):
  # Count the ownership envelopes themselves: the executor's output jerk limiter also uses
  # required_stop_distance, but it is not an ownership decision.
  calls = 0

  def counted(original):
    def wrapper(*args, **kwargs):
      nonlocal calls
      calls += 1
      return original(*args, **kwargs)
    return wrapper

  for name in ("_traffic_activation_distance", "_traffic_stop_feasible"):
    monkeypatch.setattr(FinalPlanArbitrator, name, counted(getattr(FinalPlanArbitrator, name)))

  armed = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=214, session_id=214, distance=60.0, v_ego=10.0,
  )
  armed.apply(base_plan(a_target=0.4), red, NOW_NS)
  calls_after_arm = calls
  assert calls_after_arm > 0

  red["trafficRadarState"].distanceToStopPoint = 55.0
  red["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  armed.apply(base_plan(a_target=0.4), red, NOW_NS + 50_000_000)
  assert calls == calls_after_arm

  red["trafficRadarState"].confidence = 0.5
  red["trafficRadarState"].publishMonoTime = NOW_NS + 100_000_000
  armed.apply(base_plan(a_target=0.4), red, NOW_NS + 100_000_000)
  assert calls == calls_after_arm

  red["trafficRadarState"].confidence = 1.0
  red["trafficRadarState"].publishMonoTime = NOW_NS + 150_000_000
  armed.apply(base_plan(a_target=0.4), red, NOW_NS + 150_000_000)
  assert calls == calls_after_arm

  rejected = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  yellow = fake_sm(
    phase=TrafficControlPhase.yellowStop, light_state=3, target=True,
    allowed=True, event_id=215, session_id=215, distance=26.9, v_ego=10.707,
    personality=log.LongitudinalPersonality.standard,
  )
  yellow["carState"].aEgo = -1.111
  rejected.apply(base_plan(a_target=-1.0), yellow, NOW_NS)
  calls_after_reject = calls
  assert calls_after_reject > calls_after_arm

  yellow["trafficRadarState"].phase = int(TrafficControlPhase.braking)
  yellow["trafficRadarState"].lightState = 1
  yellow["trafficRadarState"].distanceToStopPoint = 15.0
  yellow["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  rejected.apply(base_plan(a_target=-1.0), yellow, NOW_NS + 50_000_000)
  assert calls > calls_after_reject
  calls_after_red = calls
  rejected.apply(base_plan(a_target=-1.0), yellow, NOW_NS + 100_000_000)
  assert calls == calls_after_red


def test_traffic_service_loss_prevents_reused_session_id_from_inheriting_stop_ownership():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  old = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=1, session_id=1, distance=60.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(a_target=0.4), old, NOW_NS)
  assert arbitrator._armed_stop_session_id == 1

  old.alive["trafficRadarState"] = False
  arbitrator.apply(base_plan(a_target=0.4), old, NOW_NS + 50_000_000)
  assert arbitrator._armed_stop_session_id == 0

  restarted = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=1, session_id=1, distance=2.0, v_ego=20.0,
  )
  restarted["trafficRadarState"].publishMonoTime = NOW_NS + 100_000_000
  plan = base_plan(a_target=0.4)
  original = plan_output(plan)
  arbitrator.apply(plan, restarted, NOW_NS + 100_000_000)

  assert plan_output(plan) == original
  assert arbitrator._rejected_stop_session_id == 1
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_high_speed_stop_still_applies_when_physics_are_feasible():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=84, session_id=23, distance=180.0,
    v_ego=95.0 / 3.6,
  )
  plan = base_plan(a_target=0.2)
  arbitrator.apply(plan, sm, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert plan.aTarget < 0.2


def test_green_start_survives_one_cycle_of_start_request_dropout():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=73, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(should_stop=True), hold, NOW_NS)

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, target=False,
    allowed=True, start=True, event_id=73, distance=0.0, v_ego=0.0,
  )
  first = base_plan(a_target=0.4, should_stop=True)
  arbitrator.apply(first, green, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.start_applied

  # A single publisher-cycle request dropout must pause, not complete, GO,
  # including after Traffic has moved the vehicle beyond the rolling-release
  # threshold.
  green["carState"].vEgo = MOVING_GREEN_SPEED + 0.05
  green["trafficRadarState"].plannerStartRequested = False
  arbitrator.apply(base_plan(a_target=0.4, should_stop=True), green, NOW_NS + 100_000_000)

  green["trafficRadarState"].plannerStartRequested = True
  resumed = base_plan(a_target=0.4, should_stop=True)
  arbitrator.apply(resumed, green, NOW_NS + 150_000_000)
  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none


def test_green_release_uses_stable_stop_session_across_target_event_replacement():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True, allowed=True,
    event_id=70, session_id=9, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(should_stop=True), red, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=71, session_id=9, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=-0.1, should_stop=True), green, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none


def test_seen_only_session_keeps_low_speed_go_but_moving_release_is_transparent():
  rolling = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  far_red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=87, session_id=26, distance=190.0, v_ego=8.0,
  )
  rolling.apply(base_plan(a_target=-0.8, should_stop=True), far_red, NOW_NS)
  assert rolling.diagnostics.action == TrafficPlanAction.none
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, target=False,
    allowed=True, start=True, event_id=88, session_id=26, distance=0.0, v_ego=8.0,
  )
  plan = base_plan(a_target=-0.8, should_stop=True)
  original = plan_output(plan)
  rolling.apply(plan, green, NOW_NS + 50_000_000)
  assert rolling.diagnostics.action == TrafficPlanAction.none
  assert not rolling.diagnostics.start_applied
  assert plan_output(plan) == original

  low = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  low_red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=89, session_id=27, distance=190.0, v_ego=0.0,
  )
  low.apply(base_plan(a_target=0.0), low_red, NOW_NS)
  low_green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, target=False,
    allowed=True, start=True, event_id=90, session_id=27, distance=0.0, v_ego=0.0,
  )
  low_plan = base_plan(a_target=0.1)
  low.apply(low_plan, low_green, NOW_NS + 50_000_000)
  assert low.diagnostics.start_applied
  assert low_plan.aTarget == pytest.approx(0.25)


def test_owned_green_while_moving_clears_traffic_state_without_overriding_model():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True, allowed=True,
    event_id=72, session_id=10, distance=25.0, v_ego=8.0,
  )
  arbitrator.apply(base_plan(a_target=-0.8, should_stop=True), red, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=73, session_id=10, distance=0.0, v_ego=8.0,
  )
  plan = base_plan(a_target=-0.8, should_stop=True)
  original = plan_output(plan)
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.start_applied
  assert plan_output(plan) == original


def test_unowned_generic_green_never_overrides_base_e2e_stop():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  green = fake_sm(
    phase=TrafficControlPhase.off, light_state=2, target=False, allowed=False,
    event_id=0, session_id=0, distance=0.0, v_ego=8.0,
  )
  plan = base_plan(a_target=-0.8, should_stop=True)
  original = (list(plan.speeds), list(plan.accels), plan.aTarget, plan.shouldStop)
  arbitrator.apply(plan, green, NOW_NS)
  assert (plan.speeds, plan.accels, plan.aTarget, plan.shouldStop) == original


def test_passed_event_immediately_removes_the_traffic_release_tail():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=116, session_id=116, distance=20.0, v_ego=6.0,
  )
  arbitrator.apply(base_plan(a_target=-0.5), red, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  passed = fake_sm(
    phase=TrafficControlPhase.passed, light_state=1, target=False,
    allowed=False, event_id=116, session_id=0, distance=0.0, v_ego=6.0,
  )
  passed["trafficRadarState"].rawDistance = 254.0
  plan = base_plan(a_target=0.4)
  original = (list(plan.speeds), list(plan.accels), list(plan.jerks), plan.aTarget,
              plan.shouldStop, plan.allowThrottle)
  arbitrator.apply(plan, passed, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert (plan.speeds, plan.accels, plan.jerks, plan.aTarget,
          plan.shouldStop, plan.allowThrottle) == original


def test_confirmed_red_builds_a_bounded_complete_stop_plan():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  plan = base_plan()
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=7, distance=24.0,
  )

  arbitrator.apply(plan, sm, NOW_NS)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert plan.aTarget <= 0.0
  assert np.all(np.asarray(plan.speeds) <= 8.0)
  assert np.all(np.asarray(plan.accels) <= 0.4)
  assert len(plan.speeds) == len(plan.accels) == len(plan.jerks) == 17


def test_traffic_stop_initial_deceleration_scales_with_current_speed():
  def traffic_accel(v_ego):
    arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
    sm = fake_sm(
      phase=TrafficControlPhase.braking, light_state=1, target=True,
      allowed=True, event_id=40, distance=70.0, v_ego=v_ego,
    )
    arbitrator.apply(base_plan(), sm, NOW_NS)
    return arbitrator.diagnostics.traffic_a_target

  low_speed_accel = traffic_accel(8.0)
  high_speed_accel = traffic_accel(16.0)

  assert high_speed_accel < low_speed_accel - 0.02


def test_traffic_stop_uses_the_selected_longitudinal_personality():
  def traffic_accel(personality):
    arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
    sm = fake_sm(
      phase=TrafficControlPhase.braking, light_state=1, target=True,
        allowed=True, event_id=41, distance=80.0, v_ego=14.0,
      personality=personality,
    )
    arbitrator.apply(base_plan(), sm, NOW_NS)
    return arbitrator.diagnostics.traffic_a_target

  relaxed = traffic_accel(log.LongitudinalPersonality.relaxed)
  standard = traffic_accel(log.LongitudinalPersonality.standard)
  aggressive = traffic_accel(log.LongitudinalPersonality.aggressive)

  assert relaxed > standard > aggressive


def test_fresh_raw_can_target_survives_a_300ms_interprocess_planner_gap():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  plan = base_plan()
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=7, distance=24.0,
  )

  arbitrator.apply(plan, sm, NOW_NS + 300_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert plan.aTarget < 0.4


def test_zero_remaining_distance_while_moving_keeps_braking_until_stopped():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=8, session_id=8, distance=4.0, v_ego=1.1,
  )
  arbitrator.apply(base_plan(), sm, NOW_NS)
  sm["trafficRadarState"].distanceToStopPoint = 0.0
  sm["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  plan = base_plan()

  arbitrator.apply(plan, sm, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert plan.aTarget < 0.0
  assert not plan.shouldStop
  assert not plan.allowThrottle


def test_hold_phase_while_vehicle_is_still_moving_keeps_braking():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=8, session_id=8, distance=3.0, v_ego=0.7,
  )
  arbitrator.apply(base_plan(), sm, NOW_NS)
  sm["trafficRadarState"].phase = int(TrafficControlPhase.hold)
  sm["trafficRadarState"].shouldStop = True
  sm["trafficRadarState"].distanceToStopPoint = 0.0
  sm["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  plan = base_plan()

  arbitrator.apply(plan, sm, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert arbitrator.diagnostics.applied
  assert plan.aTarget < 0.0
  assert plan.shouldStop
  assert not plan.allowThrottle


def test_terminal_stop_does_not_sample_zero_after_the_predicted_stop():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.5))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=8, session_id=8, distance=3.0, v_ego=0.8,
  )
  sm["carState"].aEgo = -2.4
  arbitrator.apply(base_plan(a_target=0.1), sm, NOW_NS)
  sm["trafficRadarState"].distanceToStopPoint = 0.0
  sm["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  plan = base_plan(a_target=0.1)

  arbitrator.apply(plan, sm, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.terminal_catch_active
  assert arbitrator.diagnostics.traffic_a_target < 0.0
  assert plan.aTarget < 0.0
  assert not plan.shouldStop
  assert not plan.allowThrottle


def test_low_speed_stop_enters_terminal_catch_before_distance_is_exhausted():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=9, session_id=9, distance=4.0, v_ego=1.1,
  )
  arbitrator.apply(base_plan(), sm, NOW_NS)
  sm["trafficRadarState"].distanceToStopPoint = 0.5
  sm["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  plan = base_plan()

  arbitrator.apply(plan, sm, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.terminal_catch_active
  assert plan.aTarget < 0.0
  assert not plan.shouldStop
  assert not plan.allowThrottle


def test_terminal_catch_survives_a_short_traffic_publisher_gap():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=9, session_id=9, distance=4.0, v_ego=1.5,
  )
  arbitrator.apply(base_plan(), sm, NOW_NS)
  sm["trafficRadarState"].distanceToStopPoint = 0.8
  sm["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(base_plan(), sm, NOW_NS + 50_000_000)
  sm.alive["trafficRadarState"] = False
  sm["carState"].vEgo = 1.4
  latched = base_plan(a_target=0.3)

  arbitrator.apply(latched, sm, NOW_NS + 100_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert not latched.shouldStop
  assert not latched.allowThrottle
  assert latched.aTarget < 0.0


def test_same_hold_is_reestablished_safely_after_traffic_service_recovers():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=227, session_id=227, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.3), hold, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold

  hold.alive["trafficRadarState"] = False
  gap = base_plan(a_target=0.3)
  arbitrator.apply(gap, hold, NOW_NS + 50_000_000)
  assert gap.shouldStop

  hold.alive["trafficRadarState"] = True
  hold["trafficRadarState"].publishMonoTime = NOW_NS + 100_000_000
  recovered = base_plan(a_target=0.3)
  arbitrator.apply(recovered, hold, NOW_NS + 100_000_000)

  assert recovered.aTarget == 0.0
  assert recovered.shouldStop
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert arbitrator._armed_stop_session_id == 227


def test_moving_terminal_catch_survives_same_red_traffic_service_recovery():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=228, session_id=228, distance=4.0, v_ego=1.5,
  )
  arbitrator.apply(base_plan(a_target=0.3), red, NOW_NS)

  red["carState"].vEgo = 1.4
  red["trafficRadarState"].distanceToStopPoint = 0.2
  red["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  terminal = base_plan(a_target=0.3)
  arbitrator.apply(terminal, red, NOW_NS + 50_000_000)
  assert terminal.aTarget < 0.0
  assert arbitrator._hold_latched

  red.alive["trafficRadarState"] = False
  gap = base_plan(a_target=0.3)
  arbitrator.apply(gap, red, NOW_NS + 100_000_000)
  assert gap.aTarget < 0.0

  red.alive["trafficRadarState"] = True
  red["carState"].vEgo = 1.3
  red["trafficRadarState"].publishMonoTime = NOW_NS + 150_000_000
  recovered = base_plan(a_target=0.3)
  arbitrator.apply(recovered, red, NOW_NS + 150_000_000)

  assert recovered.aTarget < 0.0
  assert not recovered.shouldStop
  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert arbitrator._rejected_stop_session_id == 228


def test_terminal_to_hold_sequence_brakes_until_actual_standstill():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.5))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=10, session_id=10, distance=4.0, v_ego=1.5,
  )
  arbitrator.apply(base_plan(a_target=0.3), sm, NOW_NS)
  sm["trafficRadarState"].distanceToStopPoint = 0.8
  sm["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000

  terminal = base_plan(a_target=0.3)
  arbitrator.apply(terminal, sm, NOW_NS + 50_000_000)

  sm.alive["trafficRadarState"] = False
  sm["carState"].vEgo = 1.0
  publisher_gap = base_plan(a_target=0.3)
  arbitrator.apply(publisher_gap, sm, NOW_NS + 100_000_000)

  sm["carState"].vEgo = 0.0
  standstill = base_plan(a_target=0.3)
  arbitrator.apply(standstill, sm, NOW_NS + 150_000_000)

  for moving_plan in (terminal, publisher_gap):
    assert moving_plan.aTarget < 0.0
    assert not moving_plan.shouldStop
    assert not moving_plan.allowThrottle
  assert standstill.aTarget == 0.0
  assert standstill.shouldStop
  assert not standstill.allowThrottle


def test_green_start_requires_same_event_hold_and_base_permission():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=9, distance=0.0, v_ego=0.0,
  )
  hold_plan = base_plan(a_target=0.0)
  arbitrator.apply(hold_plan, hold, NOW_NS)
  assert hold_plan.shouldStop

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True,
    start=True, event_id=9, distance=0.0, v_ego=0.0,
  )
  start_plan = base_plan(a_target=0.1, should_stop=False)
  arbitrator.apply(start_plan, green, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.start
  assert arbitrator.diagnostics.start_applied
  assert 0.0 < start_plan.aTarget <= 1.60
  assert not start_plan.shouldStop

  continuing = base_plan(a_target=0.1, should_stop=False)
  arbitrator.apply(continuing, green, NOW_NS + 100_000_000)
  assert arbitrator.diagnostics.start_applied
  assert 0.0 < continuing.aTarget <= 1.60


def test_can_green_start_reaches_the_cp_low_speed_acceleration_envelope():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=10, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True,
    start=True, event_id=10, distance=0.0, v_ego=0.0,
  )

  plan = base_plan(a_target=0.1, should_stop=False)
  for cycle in range(1, 21):
    plan = base_plan(a_target=0.1, should_stop=False)
    now_ns = NOW_NS + cycle * 50_000_000
    green["trafficRadarState"].publishMonoTime = now_ns
    arbitrator.apply(plan, green, now_ns)

  assert arbitrator.diagnostics.start_applied
  assert plan.aTarget == pytest.approx(1.2)


def test_active_green_start_continues_across_moving_release_threshold():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=225, session_id=225, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=226, session_id=225, distance=0.0, v_ego=0.0,
  )

  # Route session 10: Traffic ramps through the model's residual stop plan
  # before measured speed first crosses the rolling-release threshold.
  plan = base_plan(a_target=-0.132, should_stop=True)
  for cycle in range(1, 17):
    now_ns = NOW_NS + cycle * 50_000_000
    green["carState"].vEgo = 0.251 * cycle / 16
    green["trafficRadarState"].publishMonoTime = now_ns
    plan = base_plan(a_target=-0.132, should_stop=True)
    arbitrator.apply(plan, green, now_ns)
    assert arbitrator.diagnostics.start_applied

  assert plan.aTarget == pytest.approx(1.0)

  now_ns = NOW_NS + 17 * 50_000_000
  green["carState"].vEgo = 0.312
  green["trafficRadarState"].publishMonoTime = now_ns
  crossing = base_plan(a_target=-0.132, should_stop=True)
  arbitrator.apply(crossing, green, now_ns)

  assert arbitrator.diagnostics.action == TrafficPlanAction.start
  assert arbitrator.diagnostics.start_applied
  assert crossing.aTarget >= plan.aTarget
  assert not crossing.shouldStop


@pytest.mark.parametrize("lead_source", [None, *LEAD_SOURCES])
def test_moving_green_without_active_start_rolls_only_without_a_base_plan_lead(lead_source):
  # Formerly transparent at the threshold and completed on speed alone, which let a still-braking e2e
  # plan stop the car and latch alreadyStarted (0000003b--ee18795a08/9 12:02:54.723).
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=227, session_id=227, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=228, session_id=227, distance=0.0,
    v_ego=MOVING_GREEN_SPEED + 0.001,
  )
  source = log.LongitudinalPlan.LongitudinalPlanSource.e2e if lead_source is None else lead_source
  plan = base_plan(a_target=-0.132, should_stop=True, has_lead=lead_source is not None, source=source)
  original = plan_output(plan)

  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.start_requested
  assert arbitrator._completed_start_session_id != 227
  if lead_source is None:
    assert arbitrator.diagnostics.start_applied
    assert arbitrator.diagnostics.action == TrafficPlanAction.start
    assert plan.aTarget == pytest.approx(0.25)
    assert not plan.shouldStop
  else:
    assert plan_output(plan) == original
    assert not arbitrator.diagnostics.start_applied
    assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead
    assert arbitrator.diagnostics.action == TrafficPlanAction.none


def _route3b9_braking_arbitrator():
  # 0000003b--ee18795a08/9 12:02:50-56: session 4 braked for RED at about 2 m/s (Model Y actuator delay 0.15 s).
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=4, session_id=4, distance=6.0, v_ego=1.952,
  )
  red["carState"].aEgo = -0.8
  arbitrator.apply(base_plan(a_target=-0.827), red, NOW_NS)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=5, session_id=4, distance=0.0, v_ego=1.952,
  )
  return arbitrator, green


def test_route3b9_green_while_braking_rolls_smoothly_instead_of_latching_already_started():
  # GREEN at 12:02:52.497 with vEgo 1.952 m/s while e2e still braked -0.827 -> -0.491 and raised
  # shouldStop 0 -> 1. The moving-green branch completed session 4 on speed alone; e2e then stopped the
  # car (0.275 -> 0.0 m/s) and alreadyStarted held it at the green light (aTarget -1.571).
  arbitrator, green = _route3b9_braking_arbitrator()
  last = arbitrator.diagnostics.final_a_target
  assert last <= -0.827
  v_ego = 1.952
  cycle = 0
  while v_ego < START_MAX_SPEED:
    cycle += 1
    assert cycle <= 60
    now_ns = NOW_NS + cycle * 50_000_000
    green["carState"].vEgo = v_ego
    green["trafficRadarState"].publishMonoTime = now_ns
    plan = base_plan(
      a_target=float(np.interp(cycle, [1, 10], [-0.827, -0.491])), should_stop=cycle >= 3,
      source=log.LongitudinalPlan.LongitudinalPlanSource.e2e,
    )
    arbitrator.apply(plan, green, now_ns)

    assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none
    assert arbitrator.diagnostics.start_applied
    assert not plan.shouldStop
    # The first cycle carries the actuator-delay lookahead of the ramp; later cycles rise at START_JERK_LIMIT.
    step = START_JERK_LIMIT * ((0.15 + 0.05) if cycle == 1 else 0.05)
    assert 0.0 <= plan.aTarget - last <= step + 1e-6
    last = plan.aTarget
    v_ego += plan.aTarget * 0.05
    assert v_ego > MOVING_GREEN_SPEED

  green["carState"].vEgo = v_ego
  done_ns = NOW_NS + (cycle + 1) * 50_000_000
  green["trafficRadarState"].publishMonoTime = done_ns
  arbitrator.apply(base_plan(a_target=0.3), green, done_ns)
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator._completed_start_session_id == 4


def test_route3b9_moving_green_never_completes_the_session_while_the_base_plan_still_stops():
  arbitrator, green = _route3b9_braking_arbitrator()
  green["radarState"].leadOne = ns(present=True, dRel=6.0)
  lead_plan = base_plan(
    a_target=-0.491, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original = plan_output(lead_plan)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(lead_plan, green, NOW_NS + 50_000_000)
  assert plan_output(lead_plan) == original
  assert arbitrator._completed_start_session_id != 4

  # e2e brought the car to a stop at the green light and the lead has left: the standstill GO still starts.
  green["radarState"].leadOne = ns(present=False, dRel=0.0)
  for cycle, v_ego in enumerate((0.275, 0.0), start=2):
    green["carState"].vEgo = v_ego
    now_ns = NOW_NS + cycle * 500_000_000
    green["trafficRadarState"].publishMonoTime = now_ns
    plan = base_plan(a_target=-1.571, should_stop=True, source=log.LongitudinalPlan.LongitudinalPlanSource.e2e)
    arbitrator.apply(plan, green, now_ns)
    assert arbitrator.diagnostics.start_block_reason != TrafficStartBlockReason.alreadyStarted
    assert arbitrator.diagnostics.start_applied
    assert not plan.shouldStop


def _rolling_block_lead_source(sm, arbitrator):
  return base_plan(a_target=-0.6, should_stop=True, has_lead=True,
                   source=log.LongitudinalPlan.LongitudinalPlanSource.lead1)


def _rolling_block_physical_lead(sm, arbitrator):
  sm["radarState"].leadOne = ns(present=True, dRel=START_NEAR_LEAD_DISTANCE - 4.0)
  return None


def _rolling_block_start_veto(sm, arbitrator):
  arbitrator.start_veto = lambda: True
  return None


def _rolling_block_force_decel(sm, arbitrator):
  sm["controlsState"].forceDecel = True
  return None


def _rolling_block_max_speed(sm, arbitrator):
  sm["carState"].vEgo = START_MAX_SPEED
  return None


@pytest.mark.parametrize(("block", "reason"), [
  (_rolling_block_lead_source, TrafficStartBlockReason.physicalLead),
  (_rolling_block_physical_lead, TrafficStartBlockReason.physicalLead),
  (_rolling_block_start_veto, TrafficStartBlockReason.physicalLead),
  (_rolling_block_force_decel, TrafficStartBlockReason.unsafeBasePlan),
  (_rolling_block_max_speed, TrafficStartBlockReason.none),
])
def test_rolling_green_start_keeps_every_start_safety_gate(block, reason):
  arbitrator, green = _route3b9_braking_arbitrator()
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  plan = block(green, arbitrator) or base_plan(
    a_target=-0.6, should_stop=True, source=log.LongitudinalPlan.LongitudinalPlanSource.e2e,
  )
  original = plan_output(plan)

  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert plan_output(plan) == original
  assert arbitrator.diagnostics.start_requested
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == reason
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert arbitrator._completed_start_session_id != 4


def test_moving_green_completes_the_session_only_after_the_base_plan_resumes_for_half_a_second():
  arbitrator, green = _route3b9_braking_arbitrator()
  green["carState"].vEgo = START_MAX_SPEED + 1.0
  for cycle in range(1, 12):
    now_ns = NOW_NS + cycle * 50_000_000
    green["trafficRadarState"].publishMonoTime = now_ns
    plan = base_plan(a_target=0.3)
    original = plan_output(plan)
    arbitrator.apply(plan, green, now_ns)
    assert plan_output(plan) == original
    assert (arbitrator._completed_start_session_id == 4) == (cycle >= 11)


def test_active_green_start_stops_immediately_for_near_lead_after_threshold():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=229, session_id=229, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=230, session_id=229, distance=0.0, v_ego=0.0,
  )
  first = base_plan(a_target=-0.132, should_stop=True)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(first, green, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.start_applied

  green["carState"].vEgo = MOVING_GREEN_SPEED + 0.012
  green["radarState"].leadOne.present = True
  green["radarState"].leadOne.dRel = 4.0
  green["trafficRadarState"].publishMonoTime = NOW_NS + 100_000_000
  blocked = base_plan(
    a_target=-0.132, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original = plan_output(blocked)

  arbitrator.apply(blocked, green, NOW_NS + 100_000_000)

  assert plan_output(blocked) == original
  assert arbitrator.diagnostics.start_requested
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_active_green_start_still_stops_at_max_speed():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=231, session_id=231, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=232, session_id=231, distance=0.0, v_ego=0.0,
  )
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(base_plan(a_target=0.1), green, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.start_applied

  green["carState"].vEgo = START_MAX_SPEED + 0.01
  green["trafficRadarState"].publishMonoTime = NOW_NS + 100_000_000
  bounded = base_plan(a_target=0.3)
  original = plan_output(bounded)

  arbitrator.apply(bounded, green, NOW_NS + 100_000_000)

  assert plan_output(bounded) == original
  assert arbitrator.diagnostics.start_requested
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_active_green_start_still_stops_at_max_duration_after_threshold():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=233, session_id=233, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=234, session_id=233, distance=0.0, v_ego=0.0,
  )
  start_ns = NOW_NS + 50_000_000
  green["trafficRadarState"].publishMonoTime = start_ns
  arbitrator.apply(base_plan(a_target=0.1), green, start_ns)
  assert arbitrator.diagnostics.start_applied

  expired_ns = start_ns + START_MAX_DURATION_NS + 1
  green["carState"].vEgo = MOVING_GREEN_SPEED + 0.2
  green["trafficRadarState"].publishMonoTime = expired_ns
  bounded = base_plan(a_target=0.3)
  original = plan_output(bounded)

  arbitrator.apply(bounded, green, expired_ns)

  assert plan_output(bounded) == original
  assert arbitrator.diagnostics.start_requested
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_distant_unselected_visual_lead_does_not_block_green_start():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=30, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True,
    start=True, event_id=30, distance=0.0, v_ego=0.0,
  )

  green["radarState"].leadOne.present = True
  green["radarState"].leadOne.dRel = START_NEAR_LEAD_DISTANCE + 30.0
  unaffected = base_plan(
    a_target=0.1, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.e2e,
  )
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(unaffected, green, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.start_applied
  assert unaffected.aTarget > 0.1


def test_route75_transient_unselected_near_lead_does_not_poison_later_green():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=203, session_id=203, distance=0.0, v_ego=0.0,
  )
  hold["radarState"].leadOne.present = True
  hold["radarState"].leadOne.dRel = 6.0
  arbitrator.apply(
    base_plan(a_target=0.0, should_stop=True, source=log.LongitudinalPlan.LongitudinalPlanSource.e2e),
    hold, NOW_NS,
  )

  # The unselected visual target disappears and remains healthily clear long
  # before the same stop session receives its first confirmed green.
  hold["radarState"].leadOne.present = False
  for offset_ns in range(50_000_000, 650_000_000, 50_000_000):
    hold["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS + offset_ns)

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=204, session_id=203, distance=0.0, v_ego=0.0,
  )
  green["trafficRadarState"].publishMonoTime = NOW_NS + 37_050_000_000
  plan = base_plan(a_target=0.1, should_stop=True)
  arbitrator.apply(plan, green, NOW_NS + 37_050_000_000)

  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none


def test_selected_lead_beyond_eight_meters_does_not_block_bounded_start():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=205, session_id=205, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=206, session_id=205, distance=0.0, v_ego=0.0,
  )
  green["radarState"].leadOne.present = True
  green["radarState"].leadOne.dRel = START_NEAR_LEAD_DISTANCE + 0.5
  plan = base_plan(
    a_target=0.1, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )

  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none


def test_real_capnp_plan_source_enum_is_supported():
  message = messaging.new_message("longitudinalPlan")
  plan = message.longitudinalPlan

  plan.longitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource.lead0
  assert FinalPlanArbitrator._base_plan_lead_source(plan) == int(
    log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )

  plan.longitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource.e2e
  assert FinalPlanArbitrator._base_plan_lead_source(plan) is None


def test_fake_lead_plan_source_without_a_published_lead_does_not_block_go():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=35, session_id=35, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(
    base_plan(
      a_target=0.0, should_stop=True, has_lead=False,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ),
    hold, NOW_NS,
  )
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=36, session_id=35, distance=0.0, v_ego=0.0,
  )
  plan = base_plan(
    a_target=0.1, should_stop=True, has_lead=False,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none
  assert plan.aTarget > 0.1


def test_hold_near_lead_delegation_survives_first_green_frame_dropout():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=31, session_id=31, distance=0.0, v_ego=0.0,
  )
  hold["radarState"].leadOne.present = True
  hold["radarState"].leadOne.dRel = 4.0
  arbitrator.apply(
    base_plan(
      a_target=0.0, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ),
    hold, NOW_NS,
  )

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=32, session_id=31, distance=0.0, v_ego=0.0,
  )
  dropped = base_plan(
    a_target=0.1, should_stop=True, has_lead=False,
    source=log.LongitudinalPlan.LongitudinalPlanSource.e2e,
  )
  original = plan_output(dropped)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(dropped, green, NOW_NS + 50_000_000)

  assert plan_output(dropped) == original
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead


def test_unhealthy_radar_falls_back_to_published_has_lead():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=33, session_id=33, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=34, session_id=33, distance=0.0, v_ego=0.0,
  )
  green.alive["radarState"] = False
  plan = base_plan(
    a_target=0.1, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.e2e,
  )
  original = plan_output(plan)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert plan_output(plan) == original
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead


@pytest.mark.parametrize(("v_ego", "a_target", "should_stop"), [
  (0.0, -0.4, True),
  (8.0, -0.7, True),
  (1.0, 0.5, False),
])
def test_green_go_with_selected_lead_leaves_base_plan_unchanged(v_ego, a_target, should_stop):
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=130, session_id=130, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=131, session_id=130, distance=0.0, v_ego=v_ego,
  )
  green["radarState"].leadOne.present = True
  green["radarState"].leadOne.dRel = 4.0
  plan = base_plan(
    a_target=a_target, should_stop=should_stop, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original = plan_output(plan)

  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert plan_output(plan) == original
  assert arbitrator.diagnostics.start_requested
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_selected_lead_delegates_the_entire_stop_session_to_the_base_planner():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=132, session_id=132, distance=0.0, v_ego=0.0,
  )
  hold["radarState"].leadOne.present = True
  hold["radarState"].leadOne.dRel = 4.0
  for offset_ns in range(0, 600_000_000, 50_000_000):
    hold["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(
      a_target=0.0, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ), hold, NOW_NS + offset_ns)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=133, session_id=132, distance=0.0, v_ego=0.0,
  )
  green["radarState"].leadOne.present = False

  blocked = base_plan(
    a_target=-0.3, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original = plan_output(blocked)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(blocked, green, NOW_NS + 50_000_000)
  assert plan_output(blocked) == original
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead

  # Once delegated, a distant/unselected or temporarily missing lead cannot
  # produce an acceleration pulse later in the same stop session.
  green["radarState"].leadOne.present = True
  green["radarState"].leadOne.dRel = START_NEAR_LEAD_DISTANCE + 30.0
  still_delegated = base_plan(
    a_target=-0.2, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.e2e,
  )
  original = plan_output(still_delegated)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 550_000_000
  arbitrator.apply(still_delegated, green, NOW_NS + 550_000_000)
  assert plan_output(still_delegated) == original
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead

def test_route6d_lead_flicker_cannot_emit_a_start_pulse():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=134, session_id=134, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=135, session_id=134, distance=0.0, v_ego=0.0,
  )

  for offset_ns, has_lead in (
    (50_000_000, True),
    (100_000_000, False),
    (200_000_000, False),
    (300_000_000, True),
    (350_000_000, False),
    (450_000_000, False),
    (550_000_000, False),
    (650_000_000, False),
  ):
    green["radarState"].leadOne.present = has_lead
    green["radarState"].leadOne.dRel = 4.0 if has_lead else 0.0
    source = (log.LongitudinalPlan.LongitudinalPlanSource.lead0 if has_lead
              else log.LongitudinalPlan.LongitudinalPlanSource.e2e)
    plan = base_plan(a_target=-0.1, should_stop=True, has_lead=has_lead, source=source)
    original = plan_output(plan)
    green["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(plan, green, NOW_NS + offset_ns)
    assert plan_output(plan) == original
    assert not arbitrator.diagnostics.start_applied
    assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead

  stable_clear = base_plan(a_target=0.1)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 750_000_000
  arbitrator.apply(stable_clear, green, NOW_NS + 750_000_000)
  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none


def test_near_visual_lead_delegation_survives_an_interrupted_release():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=140, session_id=140, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=141, session_id=140, distance=0.0, v_ego=0.0,
  )

  green["radarState"].leadOne.present = True
  green["radarState"].leadOne.dRel = START_NEAR_LEAD_DISTANCE
  plan = base_plan(
    a_target=0.0, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.e2e,
  )
  green["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(plan, green, NOW_NS + 50_000_000)
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead

  green["trafficRadarState"].plannerStartRequested = False
  green["trafficRadarState"].publishMonoTime = NOW_NS + 250_000_000
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), green, NOW_NS + 250_000_000)

  green["trafficRadarState"].plannerStartRequested = True
  green["radarState"].leadOne.present = False
  still_delegated = base_plan(a_target=0.0, should_stop=True)
  original = plan_output(still_delegated)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 600_000_000
  arbitrator.apply(still_delegated, green, NOW_NS + 600_000_000)
  assert plan_output(still_delegated) == original
  assert not arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead


def test_lead_delegation_does_not_leak_into_a_new_stop_session():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  first_hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=136, session_id=136, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), first_hold, NOW_NS)
  first_green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=137, session_id=136, distance=0.0, v_ego=0.0,
  )
  blocked = base_plan(
    a_target=0.0, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  first_green["radarState"].leadOne.present = True
  first_green["radarState"].leadOne.dRel = 4.0
  arbitrator.apply(blocked, first_green, NOW_NS + 50_000_000)
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead

  second_hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=138, session_id=138, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0, should_stop=True), second_hold, NOW_NS + 100_000_000)
  second_green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=139, session_id=138, distance=0.0, v_ego=0.0,
  )
  immediate = base_plan(a_target=0.1)
  arbitrator.apply(immediate, second_green, NOW_NS + 150_000_000)

  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none
  assert immediate.aTarget > 0.1


def test_can_authoritative_green_overrides_model_stop_and_negative_base_plan():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=11, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0), hold, NOW_NS)

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True,
    start=True, event_id=11, distance=0.0, v_ego=0.0,
    base_model_stop=True,
  )
  start = base_plan(a_target=-0.2, should_stop=True)
  arbitrator.apply(start, green, NOW_NS + 50_000_000)

  assert arbitrator.diagnostics.start_applied
  assert start.aTarget > 0.0
  assert not start.shouldStop


def test_committed_hold_survives_traffic_publisher_loss_until_driver_override():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=12, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0), hold, NOW_NS)
  hold.alive["trafficRadarState"] = False
  latched = base_plan(a_target=0.3)

  arbitrator.apply(latched, hold, NOW_NS + 300_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.hold
  assert latched.shouldStop
  assert not latched.allowThrottle
  assert latched.aTarget == 0.0

  hold["carState"].brakePressed = True
  released = base_plan(a_target=0.3)
  arbitrator.apply(released, hold, NOW_NS + 350_000_000)
  assert not arbitrator.diagnostics.applied
  assert released.aTarget == 0.3


def test_published_lead_does_not_suppress_traffic_stop():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=13,
  )
  sm["radarState"].leadOne.present = True
  plan = base_plan(has_lead=True)

  arbitrator.apply(plan, sm, NOW_NS)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert plan.aTarget < 0.4


def test_confirmed_queue_lead_owns_standstill_motion_far_before_the_stop_line():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=210, session_id=210, distance=20.0, v_ego=0.0,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = 4.0
  for offset_ns in range(0, 600_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(
      a_target=-0.1, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ), red, NOW_NS + offset_ns)

  departing = base_plan(
    a_target=0.3, should_stop=False, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original = plan_output(departing)
  red["trafficRadarState"].publishMonoTime = NOW_NS + 650_000_000
  arbitrator.apply(departing, red, NOW_NS + 650_000_000)

  assert plan_output(departing) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none
  assert not arbitrator.diagnostics.applied


@pytest.mark.parametrize("invalid_distance", [float("nan"), 0.0, -1.0])
def test_invalid_selected_lead_distance_blocks_go_but_cannot_own_queue_motion(invalid_distance):
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=217, session_id=217, distance=20.0, v_ego=0.0,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = invalid_distance
  for offset_ns in range(0, 650_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    plan = base_plan(
      a_target=0.3, should_stop=False, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    )
    arbitrator.apply(plan, red, NOW_NS + offset_ns)

  assert arbitrator._lead_delegated_session_id == 0
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert plan.aTarget == 0.0

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True,
    event_id=218, session_id=217, distance=0.0, v_ego=0.0,
  )
  green["radarState"].leadOne.present = True
  green["radarState"].leadOne.dRel = invalid_distance
  green_plan = base_plan(
    a_target=0.1, should_stop=True, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original = plan_output(green_plan)
  green["trafficRadarState"].publishMonoTime = NOW_NS + 700_000_000
  arbitrator.apply(green_plan, green, NOW_NS + 700_000_000)

  assert plan_output(green_plan) == original
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.physicalLead


def test_queue_follow_does_not_snap_back_to_stop_above_point_three_meters_per_second():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=216, session_id=216, distance=20.0, v_ego=0.0,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = 4.0
  for offset_ns in range(0, 600_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(
      a_target=-0.1, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ), red, NOW_NS + offset_ns)

  for cycle, v_ego in enumerate((0.301, 0.5, 1.0, 2.0), start=13):
    red["carState"].vEgo = v_ego
    now_ns = NOW_NS + cycle * 50_000_000
    red["trafficRadarState"].publishMonoTime = now_ns
    moving = base_plan(
      a_target=0.5, should_stop=False, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    )
    original = plan_output(moving)
    arbitrator.apply(moving, red, now_ns)

    assert plan_output(moving) == original
    assert arbitrator.diagnostics.action == TrafficPlanAction.none
    assert not arbitrator.diagnostics.applied


def test_queue_follow_yields_before_consuming_the_dynamic_stop_line_guard():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=220, session_id=220, distance=30.0, v_ego=0.0,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = 4.0
  for offset_ns in range(0, 600_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(
      a_target=-0.1, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ), red, NOW_NS + offset_ns)

  red["carState"].vEgo = 5.0
  guard_distance = arbitrator._queue_stop_guard_distance(red)
  assert guard_distance > 5.0
  red["trafficRadarState"].distanceToStopPoint = guard_distance - 0.1
  red["trafficRadarState"].publishMonoTime = NOW_NS + 650_000_000
  guarded = base_plan(
    a_target=0.5, should_stop=False, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  arbitrator.apply(guarded, red, NOW_NS + 650_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert guarded.aTarget < 0.5


def test_historical_queue_delegation_cannot_release_stop_for_a_far_lead_slot():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=221, session_id=221, distance=20.0, v_ego=0.0,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = 4.0
  for offset_ns in range(0, 600_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(
      a_target=-0.1, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ), red, NOW_NS + offset_ns)

  red["radarState"].leadOne.dRel = 40.0
  red["trafficRadarState"].publishMonoTime = NOW_NS + 650_000_000
  far_lead = base_plan(
    a_target=0.3, should_stop=False, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  arbitrator.apply(far_lead, red, NOW_NS + 650_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert far_lead.aTarget == 0.0


def test_queue_motion_requires_fresh_confirmation_after_radar_health_recovers():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=223, session_id=223, distance=20.0, v_ego=0.0,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = 4.0
  for offset_ns in range(0, 600_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(
      a_target=-0.1, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ), red, NOW_NS + offset_ns)

  red.alive["radarState"] = False
  red["trafficRadarState"].publishMonoTime = NOW_NS + 650_000_000
  unhealthy = base_plan(
    a_target=0.3, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  arbitrator.apply(unhealthy, red, NOW_NS + 650_000_000)
  assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  red.alive["radarState"] = True
  for offset_ns in range(700_000_000, 1_200_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    confirming = base_plan(
      a_target=0.3, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    )
    arbitrator.apply(confirming, red, NOW_NS + offset_ns)
    assert arbitrator.diagnostics.action == TrafficPlanAction.stop

  red["trafficRadarState"].publishMonoTime = NOW_NS + 1_200_000_000
  reconfirmed = base_plan(
    a_target=0.3, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  original = plan_output(reconfirmed)
  arbitrator.apply(reconfirmed, red, NOW_NS + 1_200_000_000)
  assert plan_output(reconfirmed) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_confirmed_queue_lead_cannot_release_the_last_stop_line_guard():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.approachRed, light_state=1, target=True,
    allowed=True, event_id=211, session_id=211, distance=20.0, v_ego=0.0,
  )
  red["radarState"].leadOne.present = True
  red["radarState"].leadOne.dRel = 4.0
  for offset_ns in range(0, 600_000_000, 50_000_000):
    red["trafficRadarState"].publishMonoTime = NOW_NS + offset_ns
    arbitrator.apply(base_plan(
      a_target=-0.1, should_stop=True, has_lead=True,
      source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
    ), red, NOW_NS + offset_ns)

  red["trafficRadarState"].distanceToStopPoint = 4.0
  red["trafficRadarState"].publishMonoTime = NOW_NS + 650_000_000
  guarded = base_plan(
    a_target=0.3, should_stop=False, has_lead=True,
    source=log.LongitudinalPlan.LongitudinalPlanSource.lead0,
  )
  arbitrator.apply(guarded, red, NOW_NS + 650_000_000)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert guarded.aTarget <= 0.0


def test_turn_signal_does_not_veto_current_lane_stop_or_green_start():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=31, distance=50.0, v_ego=12.0,
  )
  red["carControl"].rightBlinker = True
  stop_plan = base_plan()

  arbitrator.apply(stop_plan, red, NOW_NS)

  assert arbitrator.diagnostics.action == TrafficPlanAction.stop
  assert arbitrator.diagnostics.applied
  assert stop_plan.aTarget < 0.4

  red["carControl"].rightBlinker = False
  red["carState"].vEgo = 0.0
  red["trafficRadarState"].phase = int(TrafficControlPhase.hold)
  red["trafficRadarState"].shouldStop = True
  red["trafficRadarState"].distanceToStopPoint = 0.0
  arbitrator.apply(base_plan(a_target=0.0), red, NOW_NS + 50_000_000)

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True,
    start=True, event_id=31, distance=0.0, v_ego=0.0,
  )
  green["carControl"].rightBlinker = True
  start = base_plan(a_target=0.1)
  arbitrator.apply(start, green, NOW_NS + 100_000_000)

  assert arbitrator.diagnostics.start_applied
  assert arbitrator.diagnostics.start_block_reason == TrafficStartBlockReason.none


def test_green_start_remains_blocked_when_longitudinal_control_is_disabled():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  hold = fake_sm(
    phase=TrafficControlPhase.hold, light_state=1, target=True,
    allowed=True, event_id=32, distance=0.0, v_ego=0.0,
  )
  arbitrator.apply(base_plan(a_target=0.0), hold, NOW_NS)

  green = fake_sm(
    phase=TrafficControlPhase.release, light_state=2, allowed=True,
    start=True, event_id=32, distance=0.0, v_ego=0.0,
  )
  green["carControl"].enabled = False
  green["carControl"].longActive = False
  plan = base_plan(a_target=0.1)

  arbitrator.apply(plan, green, NOW_NS + 50_000_000)

  assert not arbitrator.diagnostics.start_applied
  assert plan.aTarget == 0.1


def test_publish_sink_forwards_unrelated_services_unchanged():
  sent = []
  pm = ns(send=lambda service, message: sent.append((service, message)))
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  sm = fake_sm()
  sink = arbitrator.publisher(pm, sm, NOW_NS)
  message = object()

  sink.send("driverAssistance", message)

  assert sent == [("driverAssistance", message)]


def test_disabled_or_non_tesla_sessions_do_not_create_an_arbitrator():
  params = ns(get_bool=lambda key: False)
  assert create_final_plan_arbitrator(ns(brand="tesla", longitudinalActuatorDelay=0.2), params) is None

  enabled = ns(get_bool=lambda key: True)
  assert create_final_plan_arbitrator(ns(brand="toyota", longitudinalActuatorDelay=0.2), enabled) is None
  assert isinstance(
    create_final_plan_arbitrator(ns(brand="tesla", longitudinalActuatorDelay=0.2), enabled),
    FinalPlanArbitrator,
  )


def test_plan_sp_schema_records_base_final_and_start_diagnostics():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.2))
  plan = base_plan()
  arbitrator.apply(
    plan,
    fake_sm(
      phase=TrafficControlPhase.braking, light_state=1, target=True,
      allowed=True, event_id=21, distance=24.0,
    ),
    NOW_NS,
  )
  message = messaging.new_message("longitudinalPlanSP")

  arbitrator.annotate_plan_sp(message.longitudinalPlanSP)

  diagnostics = message.longitudinalPlanSP.teslaTrafficControl
  assert diagnostics.applied
  assert diagnostics.action == int(TrafficPlanAction.stop)
  assert diagnostics.eventId == 21
  assert diagnostics.rawDistance == pytest.approx(29.0)
  assert diagnostics.baseATarget == pytest.approx(0.4)
  assert diagnostics.finalATarget == pytest.approx(plan.aTarget)
  assert not diagnostics.terminalCatchActive
  assert message.longitudinalPlanSP.aTarget == pytest.approx(plan.aTarget)


def _published(arbitrator, a_target, now_ns, *, traffic_bound=True):
  arbitrator._last_published_a_target = a_target
  arbitrator._last_published_ns = now_ns
  arbitrator._traffic_bound_ns = now_ns if traffic_bound else 0


def test_stop_output_jerk_limiter_bounds_tightening_unless_the_stop_no_longer_fits():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  sm = fake_sm(v_ego=10.0)
  _published(arbitrator, -1.5, NOW_NS)
  later = NOW_NS + 50_000_000

  assert arbitrator._limit_stop_jerk(-3.0, sm, 60.0, later) == pytest.approx(-1.5 - STOP_TIGHTEN_JERK * 0.05)
  # A 2.5 m/s^3 stop from -1.5 m/s^2 at 10 m/s needs about 23 m: nearer than that, tighten at once.
  assert arbitrator._limit_stop_jerk(-3.0, sm, 15.0, later) == pytest.approx(-3.0)
  # The fit check uses the less-braking of measured and commanded accel.
  sm["carState"].aEgo = 1.0
  assert arbitrator._limit_stop_jerk(-3.0, sm, 30.0, later) == pytest.approx(-3.0)


def test_stop_output_jerk_limiter_releases_slowly_only_while_traffic_owned_motion():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  sm = fake_sm(v_ego=10.0)
  _published(arbitrator, -1.5, NOW_NS)
  assert arbitrator._limit_stop_jerk(-0.2, sm, 60.0, NOW_NS + 50_000_000) == pytest.approx(
    -1.5 + STOP_RELEASE_JERK * 0.05)
  # dt is bounded to [0.02, 0.2] s; a gap beyond the planner staleness bound is not continuous.
  assert arbitrator._limit_stop_jerk(-0.2, sm, 60.0, NOW_NS + 300_000_000) == pytest.approx(-1.3)
  assert arbitrator._limit_stop_jerk(-0.2, sm, 60.0, NOW_NS + 400_000_000) == pytest.approx(-0.2)
  assert arbitrator._limit_stop_jerk(-0.2, sm, 60.0, NOW_NS) == pytest.approx(-1.5 + STOP_RELEASE_JERK * 0.02)

  _published(arbitrator, -1.5, NOW_NS, traffic_bound=False)
  assert arbitrator._limit_stop_jerk(-0.2, sm, 60.0, NOW_NS + 50_000_000) == pytest.approx(-0.2)
  sm["carState"].vEgo = 0.0
  _published(arbitrator, -1.5, NOW_NS)
  assert arbitrator._limit_stop_jerk(0.0, sm, 0.0, NOW_NS + 50_000_000) == 0.0


def test_stop_entry_from_cruise_tightens_at_the_output_jerk_limit():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  cruise = base_plan(a_target=0.4)
  arbitrator.apply(cruise, fake_sm(v_ego=10.0), NOW_NS)
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=301, session_id=301, distance=50.0, v_ego=10.0,
  )
  last = cruise.aTarget
  for cycle in range(1, 21):
    now_ns = NOW_NS + cycle * 50_000_000
    red["trafficRadarState"].publishMonoTime = now_ns
    red["trafficRadarState"].distanceToStopPoint = 50.0 - 0.5 * cycle
    plan = base_plan(a_target=0.4)
    arbitrator.apply(plan, red, now_ns)
    assert arbitrator.diagnostics.action == TrafficPlanAction.stop
    assert plan.aTarget >= last - STOP_TIGHTEN_JERK * 0.05 - 1e-6
    last = plan.aTarget
  assert last < 0.0


def test_stop_profile_restart_continues_from_the_published_output_not_noisy_a_ego():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  red = fake_sm(
    phase=TrafficControlPhase.braking, light_state=1, target=True,
    allowed=True, event_id=302, session_id=302, distance=40.0, v_ego=10.0,
  )
  arbitrator.apply(base_plan(a_target=-1.0), red, NOW_NS)
  assert arbitrator.diagnostics.final_a_target <= -1.0

  arbitrator._profile.reset()
  red["carState"].aEgo = 0.8
  red["trafficRadarState"].publishMonoTime = NOW_NS + 50_000_000
  arbitrator.apply(base_plan(a_target=-1.0), red, NOW_NS + 50_000_000)
  assert arbitrator._profile.previous_accel <= -0.9


def test_release_after_a_profile_restart_ramps_from_the_published_braking():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  arbitrator._was_stopping = True
  _published(arbitrator, -1.0, NOW_NS)
  plan = base_plan(a_target=0.4)
  arbitrator._apply_release(plan, fake_sm(v_ego=5.0), NOW_NS + 50_000_000)
  assert plan.aTarget == pytest.approx(-1.0 + START_JERK_LIMIT * (0.15 + 0.05))


def test_terminal_style_blends_in_over_half_a_second():
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  sm = fake_sm(v_ego=1.4)
  plain = arbitrator._traffic_stop_style(sm, remaining_distance=2.0, terminal=False)
  start = arbitrator._traffic_stop_style(sm, remaining_distance=2.0, terminal=True, terminal_blend=0.0)
  full = arbitrator._traffic_stop_style(sm, remaining_distance=2.0, terminal=True, terminal_blend=1.0)
  assert start == plain
  assert full.comfort_brake == MAX_TRAFFIC_STOP_BRAKE
  assert full.jerk_limit >= 1.0 and full.decel_margin >= 1.10

  blends = [arbitrator._terminal_blend(True, NOW_NS + offset_ms * 1_000_000) for offset_ms in (0, 50, 250, 500, 600)]
  assert blends == pytest.approx([0.0, 0.1, 0.5, 1.0, 1.0])
  assert arbitrator._terminal_blend(False, NOW_NS + 650_000_000) == 0.0
  assert arbitrator._terminal_blend(True, NOW_NS + 700_000_000) == 0.0
  # A gap longer than the planner staleness bound restarts the blend.
  assert arbitrator._terminal_blend(True, NOW_NS + 750_000_000) == pytest.approx(0.1)
  assert arbitrator._terminal_blend(True, NOW_NS + 1_200_000_000) == 0.0


def _pre_arm_red(*, coast_s, v_ego=10.0, light_state=1, phase=TrafficControlPhase.braking):
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  sm = fake_sm(
    phase=phase, light_state=light_state, target=True,
    allowed=True, event_id=303, session_id=303, v_ego=v_ego,
  )
  sm["trafficRadarState"].distanceToStopPoint = arbitrator._traffic_activation_distance(sm) + coast_s * v_ego
  return arbitrator, sm


def test_pre_arm_coast_lifts_throttle_toward_a_confirmed_red_without_braking():
  arbitrator, red = _pre_arm_red(coast_s=1.0)
  expected = 0.4
  for cycle in range(12):
    now_ns = NOW_NS + cycle * 50_000_000
    red["trafficRadarState"].publishMonoTime = now_ns
    plan = base_plan(a_target=0.4)
    original = plan_output(plan)
    arbitrator.apply(plan, red, now_ns)
    expected = max(0.0, expected - STOP_RELEASE_JERK * 0.05)
    assert plan.aTarget == pytest.approx(expected)
    assert plan_output(plan)[:3] == original[:3]
    assert arbitrator._armed_stop_session_id == 0
    assert arbitrator.diagnostics.applied
  assert plan.aTarget == 0.0


@pytest.mark.parametrize("case", ["far", "yellow", "base_not_accelerating", "not_allowed", "gas"])
def test_pre_arm_coast_is_transparent_outside_its_conditions(case):
  arbitrator, sm = _pre_arm_red(
    coast_s=3.0 if case == "far" else 1.0,
    light_state=3 if case == "yellow" else 1,
    phase=TrafficControlPhase.yellowStop if case == "yellow" else TrafficControlPhase.braking,
  )
  if case == "not_allowed":
    sm["trafficRadarState"].stopControlAllowed = False
  if case == "gas":
    sm["carState"].gasPressed = True
  plan = base_plan(a_target=0.0 if case == "base_not_accelerating" else 0.4)
  original = plan_output(plan)
  arbitrator.apply(plan, sm, NOW_NS)
  assert plan_output(plan) == original
  assert arbitrator.diagnostics.action == TrafficPlanAction.none


def test_route3c2_point_jump_keeps_one_session_and_bounded_jerk_through_the_chain():
  # 0000003c--c7671c043b/2: 0x25D moved the red-light point 51 -> 61 m (+10 m/+20 %) mid-brake and the chain rebuilt
  # five sessions. TrafficRadarSource -> FinalPlanArbitrator, 2 Hz CAN, 20 Hz planner, Model Y actuator delay 0.15 s.
  # Before this change the same synthetic approach opened 2 sessions with -8.9 / +4.0 m/s^3 output jerk.
  source = TrafficRadarSource(TrafficControlConfig(mode=TrafficControlMode.stopGo))
  radar_sm = red_light_sm()
  car = radar_sm["carState"]
  car.vEgo, car.vCruise = 10.0, 50.0
  arbitrator = FinalPlanArbitrator(ns(longitudinalActuatorDelay=0.15))
  plan_sm = fake_sm(v_ego=10.0)
  plan_sm.values["carState"] = car
  raw = radar_sm["carStateSP"].teslaTrafficControl
  light, ego, jumped = 95.0, 0.0, False
  sessions, last = set(), None
  for cycle in range(400):
    now_ns = NOW_NS + cycle * 50_000_000
    if cycle % 10 == 0:
      if not jumped and light - ego <= 51.0:
        light, jumped = light + 10.0, True
      raw.frameMonoTime, raw.distance = now_ns, max(0.0, light - ego)
    target = source.update(radar_sm, now_ns).trafficRadarState
    plan_sm.values["trafficRadarState"] = target
    plan = base_plan(a_target=0.3)
    arbitrator.apply(plan, plan_sm, now_ns)
    sessions.add(int(target.stopSessionId))
    if last is not None and car.vEgo > 0.01:
      assert -STOP_TIGHTEN_JERK * 0.05 - 1e-6 <= plan.aTarget - last <= STOP_RELEASE_JERK * 0.05 + 1e-6
    last = plan.aTarget
    car.aEgo = plan.aTarget
    car.vEgo = max(0.0, car.vEgo + plan.aTarget * 0.05)
    ego += car.vEgo * 0.05

  assert jumped
  assert sessions - {0} == {1}
  # LongControl's stopping state owns the last creep once shouldStop is set; the sim does not model it.
  assert plan.shouldStop and car.vEgo < 0.3
  assert abs(ego - (light - 5.0)) < 1.0
