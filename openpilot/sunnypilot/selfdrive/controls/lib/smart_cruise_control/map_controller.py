import json
import math
import platform
import time

from openpilot.cereal import custom
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.navd.helpers import Coordinate
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import NavManeuverTracker
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuvers import TURN_LEFT, TURN_RIGHT

MapState = VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.MapState

ACTIVE_STATES = (MapState.turning, )
ENABLED_STATES = (MapState.enabled, MapState.overriding, *ACTIVE_STATES)

TARGET_JERK = -0.6  # m/s^3 There's some jounce limits that are not consistent so we're fudging this some
TARGET_ACCEL = -1.2  # m/s^2 should match up with the long planner limit
TARGET_OFFSET = 1.0  # seconds - This controls how soon before the curve you reach the target velocity. It also helps
                     # reach the target velocity when inaccuracies in the distance modeling logic would cause overshoot.
                     # The value is multiplied against the target velocity to determine the additional distance. This is
                     # done to keep the distance calculations consistent but results in the offset actually being less
                     # time than specified depending on how much of a speed differential there is between v_ego and the
                     # target velocity.

# navStateSP junction-turn fallback (Valhalla maneuvers, nav_maneuvers.py): conservative turn speeds in m/s.
JUNCTION_SPEEDS = {TURN_LEFT[2]: 20 / 3.6, TURN_RIGHT[0]: 16 / 3.6, **dict.fromkeys((*TURN_RIGHT[1:], *TURN_LEFT[:2]), 13 / 3.6)}
JUNCTION_MAX_M = 180  # start the turn slowdown no farther out than this
JUNCTION_HOLD_NS = 3_000_000_000  # dead-reckon a latched junction through a nav dropout this long
JUNCTION_PAST_M = -15.0  # ... or until this far past it
TARGET_MATCH_M = 20.0  # a coordinate-less (curvature / junction) target is the same point within this distance
MOTORWAY = 0  # navStateSP roadAttributes.roadClass (Valhalla): 0 motorway ... 7 service_other, 255 invalid


def calculate_accel(t, target_jerk, a_ego):
  return a_ego + target_jerk * t


def calculate_velocity(t, target_jerk, a_ego, v_ego):
  return v_ego + a_ego * t + target_jerk/2 * (t ** 2)


def calculate_distance(t, target_jerk, a_ego, v_ego):
  return t * v_ego + a_ego/2 * (t ** 2) + target_jerk/6 * (t ** 3)


def _is_number(value) -> bool:
  return type(value) in (int, float) and math.isfinite(value)


def _valid_coordinate(lat, lon) -> bool:
  return -90 <= lat <= 90 and -180 <= lon <= 180 and not (lat == 0 and lon == 0)


def _smooth_curvatures(raw, window=3):
  """Centered median, zero-padded: drops single-sample polyline artifacts, keeps peaks spanning >= window // 2 + 1 samples."""
  h = window // 2
  padded = [0.0] * h + list(raw) + [0.0] * h
  return [sorted(padded[i:i + window])[h] for i in range(len(raw))]


class SmartCruiseControlMap:
  v_target: float = 0
  a_target: float = 0.
  v_ego: float = 0.
  a_ego: float = 0.
  output_v_target: float = V_CRUISE_UNSET
  output_a_target: float = 0.

  def __init__(self, *, clock=None):
    self.params = Params()
    self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params
    self.enabled = self.params.get_bool("SmartCruiseControlMap")
    self.long_enabled = False
    self.long_override = False
    self.is_enabled = False
    self.is_active = False
    self.state = MapState.disabled
    self.v_cruise = 0
    self.target_lat = 0.0
    self.target_lon = 0.0
    self.target_d = None  # dead-reckoned distance to a held coordinate-less target
    self.junction = None  # [remaining_m, v_turn, last_sample_ns, maneuverType]
    self.junction_key = None  # (distanceToManeuverM, maneuverType) of the latched phone distance
    self.nav_sample = None
    self.nav_tracker = NavManeuverTracker()
    self.frame = -1
    self.clock = clock or (time.monotonic_ns if platform.system() == "Darwin" else
                           lambda: time.clock_gettime_ns(time.CLOCK_BOOTTIME))
    self.last_bad_log_ns = 0
    self._json_cache = {}
    self.snapshot = None
    self.sample_time_ns = 0
    self.travelled_m = 0.0
    self.last_update_ns = None
    self.motion_valid = True
    self.sm = None
    self.gps_service = get_gps_location_service(self.params)

  def get_v_target_from_control(self) -> float:
    if self.is_active:
      return max(self.v_target, MIN_V)

    return V_CRUISE_UNSET

  def get_a_target_from_control(self) -> float:
    return self.a_ego

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.enabled = self.params.get_bool("SmartCruiseControlMap")
      # sp-npu: nav-junction: NavLaneChange alone runs the navStateSP junction slowdown, never phone / OSM curve speeds
      self.curves_enabled, self.enabled = self.enabled, self.enabled or self.params.get_bool("NavLaneChange")

  def clear_targets(self):
    self.snapshot = None
    self.v_target = 0.0
    self.target_lat = self.target_lon = 0.0
    self.target_d = None

  def _parse_json(self, key, raw):
    cached = self._json_cache.get(key)
    if cached is None or cached[0] != raw:
      try:
        value, error = json.loads(raw), None
      except (ValueError, TypeError, RecursionError) as exc:
        value, error = None, str(exc)
      cached = self._json_cache[key] = (raw, value, error)
    _, value, error = cached
    if error is not None:
      raise ValueError(error)
    return value

  def read_targets(self, now_ns):
    """Phone nav envelope from bigmodeld (nav_outputs.cpp MapTargetWriter); None when absent, expired or invalid.

    Distances are along the phone route at sample_time_ns; latitude/longitude only identify a curve point across
    snapshots (target retention), they are never used for geometry.
    """
    raw = self.mem_params.get("NavMapTargetVelocities")
    if raw is None:
      return None
    try:
      snapshot = self._parse_json("NavMapTargetVelocities", raw)
      if snapshot == []:
        return None
      if not isinstance(snapshot, dict):
        raise ValueError("expected distance envelope")
      sample_ns, valid_until_ns = snapshot["sample_time_ns"], snapshot["valid_until_ns"]
      if (type(sample_ns) is not int or type(valid_until_ns) is not int or
          not 0 < sample_ns <= now_ns <= valid_until_ns <= sample_ns + 2_000_000_000):
        raise ValueError("invalid or expired sample times")
      if "curvatures" in snapshot:
        raw = snapshot["curvatures"]
        spacing, offset = snapshot["spacing_m"], snapshot["first_offset_m"]
        if (not isinstance(raw, list) or not 1 <= len(raw) <= 120 or
            not all(_is_number(k) and abs(k) <= 0.32767 for k in raw) or
            spacing != 10 or not _is_number(offset) or abs(offset) > 1200):
          raise ValueError("invalid curvature profile")
        points = [{"distance_m": offset + i * spacing, "velocity": math.sqrt(2.0 / abs(k)),
                   "latitude": 0.0, "longitude": 0.0} for i, k in enumerate(_smooth_curvatures(raw))
                  if offset + i * spacing >= 0 and abs(k) > 1e-6]
        return {**snapshot, "points": points}
      points = snapshot["points"]
      if not isinstance(points, list) or not 1 <= len(points) <= 8:
        raise ValueError("invalid point count")
      previous_distance = 0
      for point in points:
        if not isinstance(point, dict):
          raise ValueError("invalid point")
        lat, lon, distance, velocity = (point[key] for key in ("latitude", "longitude", "distance_m", "velocity"))
        if not all(_is_number(value) for value in (lat, lon, distance, velocity)):
          raise ValueError("non-finite point")
        if (not _valid_coordinate(lat, lon) or not previous_distance <= distance <= 600 or velocity <= 0):
          raise ValueError("invalid coordinates, distance or velocity")
        previous_distance = distance
      return snapshot
    except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as error:
      if now_ns - self.last_bad_log_ns >= 5_000_000_000 or self.last_bad_log_ns == 0:
        cloudlog.warning("SCC-map rejected targets: %s", error)
        self.last_bad_log_ns = now_ns
      return None

  def nav_targets(self, now_ns, previous_ns):
    """Forward (distance_m, velocity, lat, lon) from the phone nav envelope, or None to fall back to OSM."""
    snapshot = self.read_targets(now_ns)
    if snapshot is None:
      self.snapshot = None
      return None
    sample_ns = snapshot["sample_time_ns"]
    if sample_ns < self.sample_time_ns or (sample_ns == self.sample_time_ns and
        (self.snapshot is None or snapshot["points"] != self.snapshot["points"])):
      self.snapshot = None  # out of order, or a changed payload reusing a sample time
      return None
    if sample_ns > self.sample_time_ns:
      self.sample_time_ns = sample_ns
      self.travelled_m = self.v_ego * ((now_ns - sample_ns) / 1e9)
    else:
      # 重复快照只能缩短期限；不能重新扣传输延迟或重置已行驶距离。
      valid_until_ns = min(snapshot["valid_until_ns"], self.snapshot["valid_until_ns"])
      if now_ns > valid_until_ns:
        self.snapshot = None
        return None
      if valid_until_ns < snapshot["valid_until_ns"]:
        snapshot = {**snapshot, "valid_until_ns": valid_until_ns}
      self.travelled_m += self.v_ego * ((now_ns - previous_ns) / 1e9)
    self.snapshot = snapshot
    return [(max(0.0, p["distance_m"] - self.travelled_m), p["velocity"], p["latitude"], p["longitude"])
            for p in snapshot["points"]]

  def gps_position(self):
    """Car position: sm[gps_service] when the caller passes its SubMaster, else mapd's LastGPSPosition."""
    if self.sm is not None:
      try:
        gps = self.sm[self.gps_service]
      except (KeyError, TypeError):
        gps = None
      if gps is not None and getattr(gps, "hasFix", False) and _valid_coordinate(gps.latitude, gps.longitude):
        return Coordinate(gps.latitude, gps.longitude)
    try:
      position = self._parse_json("LastGPSPosition", self.mem_params.get("LastGPSPosition") or "{}")
      lat, lon = position["latitude"], position["longitude"]
    except (ValueError, TypeError, KeyError, AttributeError):
      return None
    return Coordinate(lat, lon) if _is_number(lat) and _is_number(lon) and _valid_coordinate(lat, lon) else None

  def osm_targets(self):
    """Upstream mapd (OSM) MapTargetVelocities: forward (distance_m, velocity, lat, lon) from the nearest point."""
    position = self.gps_position()
    if position is None:
      return None
    try:
      points = self._parse_json("MapTargetVelocities", self.mem_params.get("MapTargetVelocities") or "[]")
      if not isinstance(points, list):
        return None
      targets = []
      for p in points:
        lat, lon, velocity = p["latitude"], p["longitude"], p["velocity"]
        if not all(_is_number(v) for v in (lat, lon, velocity)) or not _valid_coordinate(lat, lon) or velocity <= 0:
          return None
        targets.append((position.distance_to(Coordinate(lat, lon)), velocity, lat, lon))
    except (ValueError, TypeError, KeyError, AttributeError, OverflowError, RecursionError):
      return None
    if not targets:
      return None
    # only look at points from our current position forward
    nearest = min(range(len(targets)), key=lambda i: targets[i][0])
    return targets[nearest:]

  def junction_targets(self, now_ns, travelled_m):
    """navStateSP left/right/sharp/U-turn ahead as a coordinate-less (distance_m, velocity, 0, 0) target."""
    if self.junction is not None:
      self.junction[0] -= travelled_m
    valid = getattr(self.sm, "valid", None)
    nav = self.sm["navStateSP"] if isinstance(valid, dict) and valid.get("navStateSP", False) else None
    if nav is not None:
      sample = (self.sm.logMonoTime.get("navStateSP", 0), nav.frameIndex)
      new = sample != self.nav_sample  # only a new sample re-latches; a repeated one would undo the dead reckoning
      self.nav_sample = sample
      road = nav.roadAttributes
      # A motorway mainline "turn" is a lane split or interchange, never an urban junction; its exit ramp still slows.
      motorway = nav.hasRoadAttributes and road.roadClass == MOTORWAY and not road.ramp
      m = self.nav_tracker.update(nav, v_ego=self.v_ego)
      on_route = m.valid
      if (new and on_route and not motorway and
          m.maneuver_type in JUNCTION_SPEEDS and m.reported_m is not None and 0 < m.reported_m <= JUNCTION_MAX_M):
        key = (m.reported_m, m.maneuver_type)
        if key != self.junction_key:
          # The phone updates the distance at ~1 Hz; navStateSP repeats it at 20 Hz. Only a new distance re-latches.
          self.junction_key, self.junction = key, [m.distance_m, JUNCTION_SPEEDS[m.maneuver_type], now_ns, m.maneuver_type]
        elif self.junction is not None:
          self.junction[2] = now_ns  # a fresh repeat keeps the latch alive without undoing the dead reckoning
      elif new:
        self.junction_key = None
        # Reached the junction and a fresh on-route sample has moved on to another maneuver: the turn is over.
        # Before the junction, or with the same turn at 0 m, keep dead-reckoning (early switch / phone jitter).
        if (on_route and self.junction is not None and self.junction[0] <= 0.0 and
            (m.maneuver_type != self.junction[3] or m.reported_m is None or m.reported_m > JUNCTION_MAX_M)):
          self.junction = None
    if self.junction is not None and (now_ns - self.junction[2] > JUNCTION_HOLD_NS or self.junction[0] <= JUNCTION_PAST_M):
      self.junction = None
    return [] if self.junction is None else [(max(0.0, self.junction[0]), self.junction[1], 0.0, 0.0)]

  def update_calculations(self) -> None:
    now_ns = self.clock()
    previous_ns = self.last_update_ns
    self.last_update_ns = now_ns
    if (not self.motion_valid or not math.isfinite(self.v_ego) or self.v_ego < 0 or
        not math.isfinite(self.a_ego) or (previous_ns is not None and now_ns < previous_ns)):
      self.clear_targets()
      self.junction = self.junction_key = None
      return
    travelled_m = 0.0 if previous_ns is None else self.v_ego * (now_ns - previous_ns) / 1e9
    if self.target_d is not None:
      self.target_d -= travelled_m
    # Phone nav (route-aware) wins while fresh; otherwise OSM/mapd keeps SCC-map working.
    targets = self.nav_targets(now_ns, previous_ns)
    if targets is None:
      targets = self.osm_targets()
    if self.enabled and not getattr(self, "curves_enabled", True):  # sp-npu: nav-junction
      targets = None
    # The junction turn merges with the curve targets; select_target keeps the stricter one.
    targets = (targets or []) + self.junction_targets(now_ns, travelled_m)
    if not targets:
      self.clear_targets()
      return
    self.select_target(targets)

  def max_decel_distance(self, tv):
    """Distance needed to slow from v_ego to tv with TARGET_JERK then TARGET_ACCEL, or None if unreachable."""
    a_diff = (self.a_ego - TARGET_ACCEL)
    accel_t = abs(a_diff / TARGET_JERK)
    min_accel_v = calculate_velocity(accel_t, TARGET_JERK, self.a_ego, self.v_ego)

    if tv > min_accel_v:
      # calculate time needed based on target jerk
      a = 0.5 * TARGET_JERK
      b = self.a_ego
      c = self.v_ego - tv
      t_a = -1 * ((b**2 - 4 * a * c) ** 0.5 + b) / (2 * a)
      t_b = ((b**2 - 4 * a * c) ** 0.5 - b) / (2 * a)
      if not isinstance(t_a, complex) and t_a > 0:
        t = t_a
      else:
        t = t_b
      if isinstance(t, complex):
        return None
      return calculate_distance(t, TARGET_JERK, self.a_ego, self.v_ego)

    max_d = calculate_distance(accel_t, TARGET_JERK, self.a_ego, self.v_ego)
    # calculate additional time needed based on target accel
    t = abs((min_accel_v - tv) / TARGET_ACCEL)
    return max_d + calculate_distance(t, 0, TARGET_ACCEL, min_accel_v)

  def select_target(self, targets) -> None:
    # find velocities that we are within the distance we need to adjust for, and keep the smallest
    min_v, target_lat, target_lon, target_d = 100.0, 0.0, 0.0, None
    for d, tv, lat, lon in targets:
      if tv > self.v_ego:
        continue
      max_d = self.max_decel_distance(tv)
      if max_d is not None and d < max_d + tv * TARGET_OFFSET and tv < min_v:
        min_v, target_lat, target_lon, target_d = float(tv), lat, lon, d

    # Keep a held (lower) target while the same point is still ahead. Undershooting before the curve is retained;
    # once reached, undershoot releases it as before.
    if self.v_target < min_v and not (self.target_lat == 0 and self.target_lon == 0):
      for d, tv, lat, lon in targets:
        if d <= 0 and tv > self.v_ego:
          continue
        if lat == self.target_lat and lon == self.target_lon and tv == self.v_target:
          return
    # Curvature and junction points have no coordinates: hold the same point (by dead-reckoned distance) until passed.
    if self.v_target < min_v and self.target_d is not None:
      for d, tv, lat, lon in targets:
        if lat == 0 and lon == 0 and d > 0 and abs(d - self.target_d) <= TARGET_MATCH_M and tv <= self.v_target + 0.1:
          return

    self.v_target = min_v
    self.target_lat = target_lat
    self.target_lon = target_lon
    self.target_d = target_d if target_lat == 0 and target_lon == 0 else None

  def _update_state_machine(self) -> tuple[bool, bool]:
    # ENABLED, TURNING
    if self.state != MapState.disabled:
      if not self.long_enabled or not self.enabled:
        self.state = MapState.disabled
      elif self.long_override:
        self.state = MapState.overriding

      else:
        # ENABLED
        if self.state == MapState.enabled:
          if self.v_cruise > self.v_target != 0:
            self.state = MapState.turning

        # TURNING
        elif self.state == MapState.turning:
          if self.v_cruise <= self.v_target or self.v_target == 0:
            self.state = MapState.enabled

        # OVERRIDING
        elif self.state == MapState.overriding:
          if not self.long_override:
            if self.v_cruise > self.v_target != 0:
              self.state = MapState.turning
            else:
              self.state = MapState.enabled

    # DISABLED
    elif self.state == MapState.disabled:
      if self.long_enabled and self.enabled:
        if self.long_override:
          self.state = MapState.overriding
        else:
          self.state = MapState.enabled

    enabled = self.state in ENABLED_STATES
    active = self.state in ACTIVE_STATES

    return enabled, active

  def update(self, *args, sm=None, motion_valid: bool = True) -> None:
    """update([sm,] long_enabled, long_override, v_ego, a_ego, v_cruise, *, sm=None, motion_valid=True).

    sm (positional first or keyword) supplies the car GPS for the OSM fallback; without it LastGPSPosition is used.
    """
    if len(args) == 6:
      sm, args = args[0], args[1:]
    long_enabled, long_override, v_ego, a_ego, v_cruise = args
    self.sm = sm
    self.motion_valid = motion_valid
    self.long_enabled = long_enabled
    self.long_override = long_override
    self.v_ego = v_ego
    self.a_ego = a_ego
    self.v_cruise = v_cruise

    self.update_params()
    self.update_calculations()

    self.is_enabled, self.is_active = self._update_state_machine()

    self.output_v_target = self.get_v_target_from_control()
    self.output_a_target = self.get_a_target_from_control()

    self.frame += 1
