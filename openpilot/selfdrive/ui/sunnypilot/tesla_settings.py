"""Tesla setting metadata and guarded tuning access shared by native layouts."""
from openpilot.system.ui.lib.multilang import tr_noop
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.tuning import (
  apply_backend_profile, backend_values, save_backend_values,
)

LABELS = {
 'TeslaCoopSteering': 'Cooperative Steering', 'TeslaEapCoexist': 'EAP / Autopark Coexist',
 'TeslaTouchLongitudinalSwitch': '4-Finger Longitudinal Switch',
 'TeslaApHybrid': 'AP Hybrid Control', 'TeslaDynamicApLongitudinal': 'Dynamic AP Control',
 'DynamicAutoStock': 'Dynamic Stock ACC', 'DynamicAutoStockBlinkerToSP': 'Turn Signal to SP Longitudinal',
 'DynamicAutoStockCurveToSP': 'Curve to SP Longitudinal',
 'TeslaTrafficSignalControlEnabled': 'Traffic Light Control',
 'TeslaTrafficFlashingGreenStop': 'Stop on Flashing Green',
 'TeslaBlindspotAmbientEnabled': 'Blindspot Ambient Lights', 'AccelPersonalityEnabled': 'TN Accel Personality',
 'TeslaMadsScreenButton': 'MADS Touch Gesture',
 'TeslaChLongSafety': '0x5D9 Long Safety (Trial)',
 'AccelPersonality': 'TN Accel Profile', 'DynamicAutoStockSpeedKph': 'Stock ACC Entry Speed',
 'DynamicAutoStockSpeedLowKph': 'Stock ACC Exit Speed', 'TeslaTrafficStopReference': 'Traffic Light Stop Distance',
 'TeslaTrafficControlMaxSpeed': 'Traffic Control Max Speed', 'TeslaAutoOvertakeMinSpeedKph': 'Auto Overtake Min Speed',
 'TeslaBlindspotAmbientDayBrightness': 'Blindspot Day Brightness', 'TeslaBlindspotAmbientBrightness': 'Blindspot Night Brightness',
 't_follow_relaxed': 'Relaxed Follow Time', 't_follow_standard': 'Standard Follow Time', 't_follow_aggressive': 'Aggressive Follow Time',
 'x_ego_obstacle_cost': 'Obstacle Cost', 'j_ego_cost': 'Jerk Cost', 'a_change_cost': 'Accel Change Cost',
 'danger_zone_cost': 'Danger Zone Cost', 'lead_danger_factor': 'Lead Danger Factor',
 'comfort_brake': 'Comfort Brake', 'stop_distance': 'Stop Distance', 'jerk_factor_relaxed': 'Relaxed Jerk Factor',
}

# C3 titles support localization; mici labels stay in English for font support.
TITLES = {
  'TeslaCoopSteering': tr_noop('Cooperative Steering (Beta)'), 'TeslaEapCoexist': tr_noop('Tesla EAP / Autopark Coexist'),
  'TeslaMadsScreenButton': tr_noop('MADS Screen Activation'),
  'TeslaTouchLongitudinalSwitch': tr_noop('4-Finger Longitudinal Switch'), 'TeslaApHybrid': tr_noop('AP Hybrid Control (Experimental)'),
  'TeslaDynamicApLongitudinal': tr_noop('Dynamic AP Control (Experimental)'), 'DynamicAutoStock': tr_noop('Dynamic Auto Stock ACC'),
  'DynamicAutoStockBlinkerToSP': tr_noop('Turn Signal → SP Longitudinal'), 'DynamicAutoStockCurveToSP': tr_noop('Curve → SP Longitudinal'),
  'DynamicAutoStockSpeedKph': tr_noop('Speed Threshold High'), 'DynamicAutoStockSpeedLowKph': tr_noop('Speed Threshold Low'),
  'TeslaTrafficSignalControlEnabled': tr_noop('Traffic Light Control (Experimental)'),
  'TeslaTrafficFlashingGreenStop': tr_noop('Stop on Flashing Green'),
  'TeslaTrafficStopReference': tr_noop('Traffic Light Stop Reference'), 'TeslaTrafficControlMaxSpeed': tr_noop('Traffic Light Control Maximum Speed'),
  'TeslaBlindspotAmbientEnabled': tr_noop('Blind Spot Ambient Lights'), 'TeslaBlindspotAmbientDayBrightness': tr_noop('Blind Spot Light: Day Brightness'),
  'TeslaBlindspotAmbientBrightness': tr_noop('Blind Spot Light: Night Brightness'), 'AccelPersonality': tr_noop('TN Accel Profile'),
  'AccelPersonalityEnabled': tr_noop('TN Accel Personality'), 'TeslaAutoOvertakeMinSpeedKph': tr_noop('Auto Overtake Min Speed'),
  'TeslaChLongSafety': tr_noop('0x5D9 Longitudinal Safety Assist (Trial)'),
}

CH_LONG_SAFETY_DESC = tr_noop(
  "Backup that hands the 1 Hz CH CAN 0x5D9 in-lane lead to the longitudinal planner as a lead when the vision model and radar miss, " +
  "or significantly overestimate the distance to, a slower or stopped vehicle ahead; the planner then follows it or stops behind it " +
  "like any other lead. Does not replace model lead detection; automatically yields during lane changes, overtakes, tight curves, " +
  "or driver pedal input. Requires CH CAN Frames. Off by default.")

CAN_CHECK_KEYS = ("TeslaLanePermissionCheck", "TeslaLaneRequestCheck", "TeslaLaneSideCheck", "TeslaLaneFrontCheck",
                  "TeslaLaneTtcCheck", "TeslaLaneNearSideCheck")

CAN_ROWS = (
  ("TeslaChCan", tr_noop("CH CAN Frames (Bluetooth)"),
   tr_noop("Use stock Chassis CAN frames that the ESP32 selected under Bluetooth relays: 0x24A turn intent, 0x247 lane " +
           "change availability, 0x399 lane change status, 0x5D9 targets, 0x239 lanes, 0x238 road, 0x389 and 0x309 / 0x2F8 GPS. " +
           "Only 8-byte frames are used; Panda bus frames with the same IDs are ignored. Shows CH CAN debug info on the driving screen.")),
  ("TeslaChTurnSignal", tr_noop("CH CAN Turn Signals"),
   tr_noop("When 0x24A requests a lane change, send one turn-stalk pulse (0x249) while sunnypilot is engaged. " +
           "Requires CH CAN Frames. Takes effect on the next drive.")),
  ("TeslaAutoOvertake", tr_noop("CH CAN Auto Overtake (Trial)"),
   tr_noop("On a road 0x238 has matched (ordinary roads, elevated roads and expressways), when a slower lead stays ahead " +
           "for 0.6–1.5 s (shorter when closing fast) and 0x239 reports a clear passing lane whose traffic is not slower than " +
           "the lead, send one turn-stalk pulse toward it; 10 s cooldown. Only above the minimum speed. " +
           "Blind spots, CH blocks, solid lines, close targets, curves, traffic lights and stop controls ahead, a stopping lead, " +
           "an upcoming navigation turn, navigation and driver input stop it. Requires CH CAN Frames and CH CAN Turn Signals. Off by default.")),
  ("LaneChangeRecheck", tr_noop("Recheck Obstacles During Lane Change"),
   tr_noop("When on, cancel the lane-change intent if a blind spot or selected CH obstacle appears after the start. When off, " +
           "check before starting only.")),
  ("TeslaLanePermissionCheck", tr_noop("Stock Lane Change Availability"),
   tr_noop("Check fresh CH 0x247 and 0x399 before starting a lane change. 0x399 reports left/right availability and lane marking restrictions. " +
           "0x247 states 29 and 30 block only the reported side.")),
  ("TeslaLaneRequestCheck", tr_noop("0x247 Slow Vehicle Check"),
   tr_noop("Left 20 / right 21. On by default. When off, this check does not block the start or trigger a recheck, but the reason " +
           "is shown as skipped. Takes about one second. Change while parked.")),
  ("TeslaLaneSideCheck", tr_noop("0x399 Side Obstacle Check"),
   tr_noop("0x399 left 11/15, right 12/16; 0x247 left 7/8/10, right 12/13/15. On by default. When off, this check does not " +
           "block the start or trigger a recheck, but the reason is shown as skipped. Takes about one second. Change while parked.")),
  ("TeslaLaneFrontCheck", tr_noop("0x399 Front Obstacle Check"),
   tr_noop("Left 13 / right 14. On by default. When off, this check does not block the start or trigger a recheck, but the reason " +
           "is shown as skipped. Takes about one second. Change while parked.")),
  ("TeslaLaneTtcCheck", tr_noop("0x399 Time-to-Collision Check"),
   tr_noop("Left 22/23 / right 24/25. On by default. When off, this check does not block the start or trigger a recheck, but the reason " +
           "is shown as skipped. Takes about one second. Change while parked.")),
  ("TeslaLaneNearSideCheck", tr_noop("0x5D9 Front-Side Target Check (Trial)"),
   tr_noop("With CH CAN on, two recent same-side readings within the selected distance can delay a lane change. " +
           "Off by default. Change while parked.")),
)

BOOL_KEYS = (
  'TeslaCoopSteering', 'TeslaEapCoexist', 'TeslaTouchLongitudinalSwitch', 'TeslaApHybrid',
  'TeslaDynamicApLongitudinal', 'DynamicAutoStock', 'DynamicAutoStockBlinkerToSP',
  'DynamicAutoStockCurveToSP', 'TeslaTrafficSignalControlEnabled', 'TeslaTrafficFlashingGreenStop',
  'TeslaBlindspotAmbientEnabled', 'AccelPersonalityEnabled', 'TeslaChLongSafety',
)
RANGES = {
  'DynamicAutoStockSpeedKph': (40, 120, 5, 'km/h', 1),
  'DynamicAutoStockSpeedLowKph': (20, 115, 5, 'km/h', 1),
  'TeslaTrafficStopReference': (20, 120, 5, 'm', 10),
  'TeslaTrafficControlMaxSpeed': (20, 120, 5, 'km/h', 1),
  'TeslaAutoOvertakeMinSpeedKph': (20, 100, 5, 'km/h', 1),
  'TeslaBlindspotAmbientDayBrightness': (0, 100, 1, '%', 1),
  'TeslaBlindspotAmbientBrightness': (0, 100, 1, '%', 1),
}
CHOICES = {
  'TeslaMadsScreenButton': [('Off', 0), ('3-Finger', 1), ('5-Finger', 2)],
  'AccelPersonality': [('Eco', 0), ('Normal', 1), ('Sport', 2)],
}


def setting_label(key, value):
  if key in RANGES:
    _, _, _, unit, divisor = RANGES[key]
    number = f'{value / divisor:.1f}' if divisor != 1 else str(value)
    return number + ('%' if unit == '%' else ' ' + unit)
  return next((label for label, choice in CHOICES[key] if choice == value), str(value))


for key, (minimum, maximum, step, _, _) in RANGES.items():
  CHOICES[key] = [(setting_label(key, value), value) for value in range(minimum, maximum + 1, step)]


def option_kwargs(key):
  minimum, maximum, step, _, _ = RANGES[key]
  return {'min_value': minimum, 'max_value': maximum, 'value_change_step': step,
          'label_callback': lambda value: setting_label(key, value)}


INVALID_CONFIG = 'Cannot read tuning configuration. Original data preserved. Restore a valid configuration before saving.'


def load_tuning(params, backend):
  try:
    return backend_values(params, backend), ''
  except ValueError:
    return None, INVALID_CONFIG


def apply_tuning_profile(params, backend, profile):
  _, error = load_tuning(params, backend)
  if error:
    return None, error
  try:
    return apply_backend_profile(params, backend, profile), ''
  except ValueError:
    return None, 'Not saved: invalid tuning configuration or selected preset.'


def save_tuning(params, backend, values):
  _, error = load_tuning(params, backend)
  if error:
    return error
  try:
    save_backend_values(params, backend, values, 2)
    return ''
  except ValueError:
    return 'Not saved: invalid values or following times out of order.'


# Kept in the UI source so font glyph collection covers the provider's notice.
OFFICIAL_TUNING_NOTICE = ('Official keeps the upstream six-parameter solver. Comfort Brake and Stop Distance use obstacle-shift approximations, ' +
                        'not equivalent eight-parameter MPC tuning. Defaults preserve upstream behavior.')


def tuning_notice(backend):
  return backend.tuning_notice or (OFFICIAL_TUNING_NOTICE if backend.slug == 'official' else '')


TUNING_ITEMS = (
  ("stop_distance", "MpcStopDistance", tr_noop("Stop Distance"), "m"),
  ("comfort_brake", "MpcComfortBrake", tr_noop("Comfort Brake"), "m/s²"),
  ("lead_danger_factor", "MpcLeadDangerFactor", tr_noop("Lead Danger Factor"), ""),
  ("t_follow_relaxed", "MpcTFollowRelaxed", tr_noop("T Follow Relaxed"), "s"),
  ("t_follow_standard", "MpcTFollowStandard", tr_noop("T Follow Standard"), "s"),
  ("t_follow_aggressive", "MpcTFollowAggressive", tr_noop("T Follow Aggressive"), "s"),
  ("x_ego_obstacle_cost", "MpcXObstacleCost", tr_noop("Obstacle Cost"), ""),
  ("j_ego_cost", "MpcJerkCost", tr_noop("Jerk Cost"), ""),
  ("jerk_factor_relaxed", "MpcJerkFactorStandard", tr_noop("Relaxed Jerk Factor"), ""),
  ("a_change_cost", "MpcAccelChangeCost", tr_noop("Accel Change Cost"), ""),
  ("danger_zone_cost", "MpcDangerZoneCost", tr_noop("Danger Zone Cost"), ""),
)

TUNING_UNITS = {field: unit for field, _, _, unit in TUNING_ITEMS}
