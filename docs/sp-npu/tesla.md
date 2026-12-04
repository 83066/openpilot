# Tesla integration: seams, truth sources, evidence

Tesla code lives in fork files: `openpilot/sunnypilot/selfdrive/car/tesla/**` (absent from the sync base), fork modules
such as `traffic_control/`, `longitudinal_backends/` and `nav_maneuver.py`, and new files under
`opendbc/sunnypilot/car/tesla/`. It reaches UPSTREAM code (see `upstream.md`) only through the seams below. Brand
checks happen on the fork side; non-Tesla cars behave exactly as before. `tools/sp_tesla_e2e/audit_governance.py`
reads the first column of the tables in the two allowlist sections, so keep that format.

## C0 seam allowlist

The audit takes the UPSTREAM `.py` files outside tests whose fork-added lines (`git diff -U0 <sync-base>`) match
`car\.tesla|tesla\.|ch_lane_gate|ch_frames|turn_signal_arbiter|nav_maneuver|traffic_control|longitudinal_backends`
and compares them with the rows below, both ways. A file missing here fails the audit: a new seam, or a Tesla
reference outside one, is L2 (the user confirms the design note) and adds its row in the same commit. A row whose file
no longer matches also fails: delete it, so a converged file cannot regress.

### Target seams: keep, shrink each to one marked hook

| UPSTREAM file | Seam | Fork entry | `-U0` hunks now |
|---|---|---|---|
| `openpilot/selfdrive/car/card.py` | CAN and vehicle state | `TeslaCardAdapter` | 20 |
| `openpilot/selfdrive/selfdrived/selfdrived.py` | runtime and alerts | `TeslaControlRuntime` (absorbs `lane_change_alert`) | 23 |
| `openpilot/selfdrive/controls/controlsd.py` | longitudinal control | `create_long_control` | 2 |
| `openpilot/selfdrive/controls/plannerd.py` | longitudinal plan | `create_longitudinal_planner` (absorbs the traffic arbitrator) | 5 |
| `openpilot/system/manager/process_config.py` | processes | one `procs +=` hook | 14 |
| `openpilot/selfdrive/ui/ui_state.py` | UI state | a fork UI state module | 8 |
| `openpilot/selfdrive/ui/sunnypilot/onroad/hud_renderer.py` | onroad HUD | `TrafficControlRenderer`, `ch_lane_overlay` | 5 |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/vehicle/brands/tesla.py` | Tesla settings page | `tesla_settings.py` | 12 |

### Legacy importers: converge, then delete the row

| UPSTREAM file | References | Convergence target |
|---|---|---|
| `openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py` | `longitudinal_backends.tuning` | the backend injects MPC tuning through the planner seam |
| `openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/map_controller.py` | `nav_maneuver`, `nav_maneuvers` | nav speed targets injected by the longitudinal backend |
| `openpilot/selfdrive/selfdrived/events.py` | `tesla.lane_change_alert` | alert text owned by the runtime seam |
| `openpilot/sunnypilot/mads/mads.py` | `tesla.control_runtime` | Autopark yield passed in by the runtime seam |
| `openpilot/sunnypilot/selfdrive/car/interfaces.py` | `tesla.control_profile` | the card adapter seam |
| `openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/__init__.py` | `tesla.speed_limit_policy` | the longitudinal backend |
| `openpilot/system/manager/manager.py` | `longitudinal_backends.session` | the process seam or a backend shutdown hook |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/cruise.py` | `longitudinal_backends.registry` | the Tesla settings page seam |
| `openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py` | `traffic_control` (UI) | the onroad HUD seam |

Convergence order (one module per commit, zero output diff proven by `process_replay` or the rlog set): capnp slot
plan (done), `desire_helper.py` (done: back at the sync base, logic in fork `desire_helper_sp.py`), `selfdrived.py`
and `card.py`, `long_mpc.py` and `map_controller.py`, then the rest.

The design count of 22 came from a file-level grep. Four of those files, sunnypilot's `mads/helpers.py`,
`steering_sub_layouts/mads_settings.py`, `sunnylink/capabilities.py` and `system/params_migration.py`, match only on
their own `opendbc.sunnypilot.car.tesla.values` import, an unchanged upstream line. The audit reads fork-added lines
only, so they need no row: 17 files carry fork-added Tesla/fork references.

## C1 single sources of truth

Extend these; never bypass them. No other module parses raw CH bytes, keeps its own CH freshness window, or sends lamp
or stalk frames.

| Concern | Owner | File |
|---|---|---|
| CH addresses, decoding, periods, freshness, checksums, intake | `MESSAGES`, `ChFrameIntake.feed()` | `sunnypilot/selfdrive/car/tesla/ch_frames.py` |
| Whether a side may start a lane change | `side_verdict()` | `sunnypilot/selfdrive/car/tesla/ch_lane_gate.py` |
| Lamp and stalk ownership | `TurnSignalArbiter.lamp` | `sunnypilot/selfdrive/car/tesla/turn_signal_arbiter.py` |
| Navigation maneuver | `read_maneuver()` | `sunnypilot/selfdrive/controls/lib/nav_maneuver.py` |

## C1 raw CH address allowlist

Files that may hold a raw CH CAN address (`0x24A`, `0x238`, `0x239`, `0x247`, `0x389`, `0x399`, `0x5D9`, `0x2F8`,
`0x309`) as a hex literal in code. The audit tokenizes the non-test `openpilot/**/*.py` files; comments, docstrings and
UI strings do not count, and decimal spellings are not detected. Everything else imports the constants from `ch_frames`.

| File | Why |
|---|---|
| `openpilot/sunnypilot/selfdrive/car/tesla/ch_frames.py` | owns `MESSAGES` and the address constants |

## Signal evidence (C2)

A community DBC signal stays unverified until a real rlog confirms its address, mux, scale, period and checksum. Add the
signal to `MESSAGES` and to `tests/ch_signal_table_check.py` (`.venv/bin/python -m
openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_signal_table_check`), then record the rlog numbers here. Evidence
levels are defined in `validation.md`.

| Address | Message | Definition check | Real-rlog evidence | Level |
|---|---|---|---|---|
| `0x24A` | `DAS_visualDebug` | HW4 DBC: `DAS_offsetSide`, `DAS_plannerState`, `DAS_behaviorType` | none recorded | synthetic |
| `0x238` | `UI_driverAssistMapData` | HW4 DBC: road class, GPS road match, controlled access | 29-rlog set: 0 checksum failures | replay |
| `0x239` | `DAS_lanes` | HW4 DBC: 9 lane signals | none recorded | synthetic |
| `0x247` | `DAS_rqstedBehaviorStatus` | no DBC defines it | 2026-11-27 replay: CH gate decisions over 73 segments matched the baseline | replay (gate output only) |
| `0x389` | `DAS_status2` | HW4 DBC: `DAS_ppOffsetDesiredRamp` | none recorded | synthetic |
| `0x399` | `DAS_statusCH` | HW4 DBC: `DAS_autoLaneChangeState`, `DAS_statusCounter` | route R20: 978 ms gap between valid frames, inside the 1000 ms window | replay |
| `0x5D9` mux 0, 4 | `carLogMux0`, `carLogMux4` | no DBC defines it | 29-rlog set: `leadTargetDx` max 243 m, p95 224 m, p99 233 m; its frame interval p50 846 ms, p95 1,138 ms, p99 1,964 ms; 47 of 741 consecutive tracked frames (6.3%) jump > 10 m after speed compensation | replay |
| `0x2F8` | `UI_gpsVehicleSpeed` | Chassis DBC; known deviation: `UI_gpsNmeaMIA` read as 2 bits, DBC has 1 | none recorded | synthetic |
| `0x309` | `UI_locationStatus` | no DBC defines it | none recorded | none |
| `0x39B` (native bus 2) | `DAS_status` | HW4 DBC: `DAS_blindSpotRearLeft`, `DAS_blindSpotRearRight` | none recorded | synthetic |

Timing constants (`fresh_ns`, `ageMs` limits, rates) cite the rlog statistic they come from (route and percentile) in a
code comment.

## Params flags (C4)

One Params key per feature, declared in `params_keys.h` (its default is authoritative), default off unless the feature
only tightens openpilot (veto, slow, delay). With the flag off, output equals the pre-feature behavior. Hook, logic,
tests and flag land in one commit that `git revert` undoes.

| Key | Default | Controls | Note |
|---|---|---|---|
| `TeslaChCan` | 0 | CH intake (BLE / wired) and every CH feature | master switch |
| `TeslaChBleDevice` | "" | BLE address for `ch_can_bled` | |
| `TeslaChTurnSignal` | 0 | `0x24A` request to `0x249` stalk pulse | TX, needs `TeslaChCan` |
| `TeslaChLongSafety` | 0 | `0x5D9` lead hand-off to the MPC (`tesla_ch_lead.py`) | longitudinal |
| `TeslaAutoOvertake` | 0 | CH auto overtake | needs `TeslaChTurnSignal` |
| `TeslaAutoOvertakeMinSpeedKph` | 20 | minimum overtake speed | |
| `TeslaLanePermissionCheck`, `TeslaLaneRequestCheck`, `TeslaLaneSideCheck`, `TeslaLaneFrontCheck`, `TeslaLaneTtcCheck` | 1 | CH lane-change vetoes | tighten only |
| `TeslaLaneNearSideCheck` | 1 | `0x5D9` near-side target veto | tighten only |
| `TeslaLaneNearSideDistance` | 3 | near-side range (m) | |
| `LaneChangeRecheck` | 1 | obstacle recheck during a lane change | tighten only |
| `NavLaneChange` | 0 | navigation lane changes | |
| `BydRouteLaneSignals` | 0 | route lane-advice turn signals | |
| `NavSideLaneChange` | 0 | navigation lane approach and exit signal (`nav_side_lane.py`) | needs `NavLaneChange`, CH lanes |
| `TeslaBlindspotAmbientEnabled` | 0 | blind-spot ambient light (`ambient_lighting.py`) | TX; brightness keys 30 / 100 |
| `TeslaSpeedLimitEnabled` | 1 | Tesla speed-limit follow (card adapter) | default on: pre-rule exception |
| `TeslaSpeedLimitStep`, `TeslaSpeedLimitPolicy`, `TeslaSpeedLimitOffsetType`, `TeslaSpeedLimitValueOffset`, `TeslaSpeedLimitOffsetMaxSpeed` | 1, 3, 0, 0, 0 | speed-limit options | |
| `TeslaTrafficSignalControlEnabled` | 0 | traffic-light / stop control (`traffic_control`) | longitudinal |
| `TeslaTrafficStopReference`, `TeslaTrafficControlMaxSpeed`, `TeslaTrafficFlashingGreenStop` | 50, 60, 1 | traffic-control options | |
| `TeslaTouchLongitudinalSwitch`, `TeslaApHybrid`, `TeslaDynamicApLongitudinal` | 0 | control-profile ownership (`control_profile.py`) | |
| `DynamicAutoStock` (+ `BlinkerToSP`, `CurveToSP`, `SpeedKph` 80, `SpeedLowKph` 70) | 0 | stock-AP / sunnypilot hand-over | |
| `LongitudinalPlannerMode`, `ActiveLongitudinalBackend`, `LongitudinalTuningConfig` | 0, -, - | longitudinal backend selection | |

Other fork keys (not Tesla-specific): `Mpc*` tuning, `AccelPersonality*`, `Bigmodel*`, `Xlink*`, driver monitoring,
`ExperimentalMode*`, `DynamicExperimentalControl`, `LoggingEnabled`, `LastGPSPositionFused`, `NavMapTargetVelocities`,
`SpeedLimitOffsetMaxSpeed`, `SPCarParamsMassNormalizationBackup`, `SPDriverMonitoringDefaultsMigrated`.

## TX safety (C5)

- Every new CAN TX frame, rate or payload goes through panda safety (`opendbc/safety/modes/tesla.h`) with tests in
  `opendbc/safety/tests/test_tesla.py`, in its own commit (L3). Driver input always wins.
- Bus 1 body / comfort frames use the dynamic TX whitelist: `docs/tesla-dynamic-tx-whitelist.md`. Firmware enforces
  Bus 1 only (never steering `0x488`, longitudinal `0x2b9`, EAC `0x27D` or Bus 2), no protected IDs (`0x3C2`, `0x249`,
  `0x679`, `0x300`, `0x301`, `0x3DF`), at most 16 rules at 10 ms or slower, blocked during relay malfunction and
  Autopark / Summon, and the table locks once `SAFETY_TESLA` starts.
- Stalk (`0x249`) and lamp frames are sent only by `TurnSignalArbiter`.
- CH / HW4 data may only tighten openpilot decisions; loosening or overriding an openpilot block is L3.
