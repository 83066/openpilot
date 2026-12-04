# Upstream sync and divergence ledger

UPSTREAM is every path that exists in the sync base: `git cat-file -e <sync-base>:<path>` succeeds. That includes
`openpilot/sunnypilot/**`, `opendbc/sunnypilot/**` and every submodule; `openpilot/sunnypilot/**` is sunnypilot's
directory, not ours. Everything else is fork-owned. `tools/sp_tesla_e2e/audit_governance.py` reads the audit keys
below and the first column of the Ledger table, so keep both formats.

## Sync base

| Repo | Upstream | Sync base | Fork when this ledger was cut |
|---|---|---|---|
| main | `sunnypilot/sunnypilot` master | `26b8501e7` (2026-11-11, merged by `edf016d15`) | `dfea73ee2`: 154 M, 22 D, 232 A paths (`--no-renames`) |
| `opendbc_repo` | `sunnypilot/opendbc` | `659905001` | `33d23965c`: 23 M, 12 A, +5,726/-312 |
| `panda` | `sunnyhaibin/panda` | `8a16e089` | `0b2d14dde`: 21 M, 32 A, +24,946/-19 |
| `tinygrad_repo` | `sunnypilot/tinygrad` | `92b742f7` | `8ba9558cc`: 1 M, +2/-1 |

Audit keys. The sync commit updates `sync-base`; `a6-since` stays.
- `sync-base: 26b8501e7`
- `a6-since: dfea73ee2` (the A6 commit-message check starts after this commit)

There is no upstream remote in this checkout; the sync runbook below adds one.

## Capnp slots and fields

Event union in `openpilot/cereal/log.capnp`:

| Slots | Owner | State |
|---|---|---|
| @107-@116 | sunnypilot: `selfdriveStateSP` ... `modelDataV2SP` (its `customReserved0-9`) | upstream |
| @124-@126 | upstream `customReservedRawData0-2` (untyped `Data`) | free |
| @136-@141 | fork: `trafficRadarState`, `bigModelReply`, `bleTurnIntent`, `navStateSP`, `gpsLocationSP`, `routeLaneAdvice` (were `customReserved10-15`) | frozen |
| @142-@145 | `customReserved16-19` | free; a new fork slot takes @145 first, then downward |

- sunnypilot fills `customReserved` from the bottom. Its next service lands on @136, which is our `trafficRadarState`:
  the rlog wire format would clash, and the Mac regression set would decode the wrong type.
- Before every sync run `git diff <sync-base> <new-base> -- openpilot/cereal/log.capnp | grep -n customReserved`.
  If upstream claims any of @136-@141, migrate first: `bigModelReply` moves for free (`should_log` is False in
  `services.py`, so it is not in rlogs); the others move with a `selfdrive/test/process_replay/migration.py` step and a
  re-run of the rlog regression set.
- Take no new Event slot until then. A new slot is L3 (explicit user approval), comes from @145 downward and gets a
  row here.
- Fields appended to sunnypilot structs are frozen; upstream's next field there collides with ours:
  `CarStateSP` @1-@15, `ModelDataV2SP` @10-@21, `LongitudinalPlanSP` @8-@9, `CarParamsSP` @6.
  New fields go into fork structs (`TeslaLaneGate` and the other 37 fork structs in `custom.capnp`).
- Un-deprecated or renamed upstream fields (existing exceptions, never add another):
  `LongitudinalPlanSP.dec @0`, `SelfdriveState.experimentalMode @10`, `OnroadEventSP.EventName.experimentalModeSwitched @14`;
  `Event.liveLocationKalman @72` became `liveLocationKalmanDEPRECATED` with the sunnypilot#2112 pre-port.

### Slot migration plan (when upstream claims @136-@141)

| Slot | Service | `services.py` (log, Hz, decimation) | In rlogs | Log readers |
|---|---|---|---|---|
| @136 | `trafficRadarState` | True, 20, 5 | yes | `traffic_control/tests/test_route_replay.py`, `controls/tests/tesla_ch_lead_e2e.py` |
| @137 | `bigModelReply` | False, 0, - | no | none |
| @138 | `bleTurnIntent` | True, 0, 1 | yes | `tools/tesla_ch_side_audit.py`, tesla `incident_replay` / `ch_differential` |
| @139 | `navStateSP` | True, 20, 10 | yes | tesla `incident_replay` / `route_advice_replay` / `ch_differential` |
| @140 | `gpsLocationSP` | True, 20, 20 | yes | none found |
| @141 | `routeLaneAdvice` | True, 20, 10 | yes | tesla `incident_replay` / `route_advice_replay` / `ch_differential` |

- Capacity: only @142-@145 are free typed slots, four for five logged services, and upstream takes them after @141.
  Moving every slot one-for-one does not fit. Each claimed slot needs a decision at that sync (L3, user approval).
- Order: `bigModelReply` gives up its slot first; it is unlogged, so only the code moves. Then the highest-numbered
  claimed logged service moves to @145 and downward. If slots run out, merge `navStateSP` and `routeLaneAdvice`
  (one publisher, `phonelinkd`, both 20 Hz with decimation 10) into one fork struct.
- rlogs: an old @136 event decodes as upstream's new type, and the new schema cannot name the old struct. Rewrite the
  Mac regression set offline with the old `log.capnp` loaded (old slot to new slot, same struct), store the rewritten
  set and its new manifest hashes, then re-run it. A `migration.py` step is needed only to read pre-sync device rlogs.
- Pre-sync checks: `git diff <sync-base> <new-base> -- openpilot/cereal/{log.capnp,custom.capnp,services.py}` and
  `grep -nE "@(13[6-9]|14[0-5])" openpilot/cereal/log.capnp` on the new base.

## Params

`openpilot/common/params_keys.h`: the fork added 71 keys in 9 `-U0` hunks and deleted 3 upstream keys
(`AccelBoostSP`, `EnableCopyparty`, `LastGPSPositionLLK`). New keys go into one contiguous `// sp-npu keys` block
(the first new key creates it), default off, never between upstream keys. Do not delete or retype upstream keys; leave
unused ones in place. The Tesla flag inventory is in `tesla.md`.

## Manual ports

Upstream changes copied by hand, without git's `cherry picked from commit` line. Each conflicts at the next sync unless
the copy equals upstream's final version; take upstream's side for these hunks. A6 blocks new ones.

| Commit | Upstream PRs | Size | Main files |
|---|---|---|---|
| `08e47ce69` | openpilot 39440, 39248, 39430; sunnypilot 2124 | 13 files, +74/-243 | `long_mpc.py`, both `longitudinal_planner.py`, AccelBoost deletion, cruise settings, `params_keys.h` |
| `3342eaa24` | openpilot 39307 | 4 files, +36/-2 | `curve_speed.py`, `longitudinal_planner.py`, `plant.py`, `process_replay.py` |
| `3d144106e` | openpilot 39445 | 5 files, +227/-41 | `long_mpc.py`, `longitudinal_planner.py`, longitudinal maneuver tests |
| `2f22fe43a` | sunnypilot 2112 | 29 files, +288/-2,024 | locationd replaced by the GPS fuser; 18 of the 22 deletions |

Done right (`cherry-pick -x`): `9916af250` (openpilot 39384), `c52215919` (sunnypilot 2031), `a839b07d8` (sunnypilot 2100).

## Ledger

One row per UPSTREAM path that differs from the sync base, from
`git diff --name-status --no-renames <sync-base> HEAD` (statuses M, D and T). A commit that creates, changes or removes
such a difference updates the row in the same commit. The audit fails on a missing row and on a row whose path no
longer differs. Hunks are `git diff -U0` hunks.

Ratchet: at `dfea73ee2` these paths carry +6,833/-3,516 changed lines (+4,578/-3,506 without translations). The total
may only fall or stay at each sync.

Classes:
- `seam`: a target C0 seam (`tesla.md`). Keep one hook marked `sp-npu: <feature>`; move the logic into fork modules.
- `tesla`: a legacy C0 importer. Move the Tesla/fork reference behind a seam, then delete its `tesla.md` row.
- `hook`: within the hook budget (at most 2 hunks and 10 added lines). Mark it `sp-npu:` when next touched.
- `inline`: over the budget. Move the logic into a fork module when the file is next touched.
- `port`, `pick`: hand port / `cherry-pick -x` of an upstream change. Take upstream at the sync; the row disappears.
- `del-port`: a deletion that pre-ports upstream. The row disappears once upstream deletes the path too.
- `del-fork`: a fork-only deletion. Upstream edits to the path become modify/delete conflicts; prefer restoring the
  file and disabling it with a flag.
- `schema`, `params`, `submodule`: see the sections above and below.
- `i18n`: take upstream, regenerate, re-add the fork strings. Never three-way merge `.po` files.
- `build`, `ci`, `binary`, `test`: as named. `binary` takes one side whole and rebuilds.

Counts: inline 61, hook 29, del-port 20, test 11, build 9, seam 8, tesla 9, port 6, ci 4, submodule 4, binary 4,
schema 3, i18n 3, del-fork 2, params 1, pick 1 (175).

| Path | St | +/- | Hunks | Class | Why |
|---|---|---|---|---|---|
| `.gitattributes` | M | +3/-0 | 1 | build | fork CJK font subset stays out of LFS |
| `.github/workflows/build-default-models.yaml` | M | +5/-5 | 5 | ci | pinned plain model artifacts (`df127a961`) |
| `.github/workflows/compile-warp-kernels.yaml` | M | +2/-2 | 2 | ci | pinned artifacts; QCOM in-place frames (pick `a839b07d8`) |
| `.github/workflows/sunnypilot-build-prebuilt.yaml` | M | +3/-2 | 2 | ci | pinned plain model artifacts |
| `.github/workflows/test_models.yml` | M | +7/-1 | 3 | ci | pinned plain model artifacts |
| `.gitignore` | M | +3/-0 | 1 | build | reproducible dev-sp source / font workflow |
| `.gitmodules` | M | +3/-3 | 3 | submodule | panda, opendbc, tinygrad URLs point at onemiless forks |
| `SConstruct` | M | +8/-1 | 4 | build | hardware profile (C3XL) packages; phone NPU build |
| `launch_chffrplus.sh` | M | +1/-1 | 1 | build | AGNOS manifest chosen per hardware profile |
| `launch_env.sh` | M | +25/-1 | 2 | build | AGNOS version / manifest per device (C3, C3XL) |
| `opendbc_repo` | M | +1/-1 | 1 | submodule | fork opendbc: Tesla safety, carstate, DBC (see Submodules) |
| `openpilot/cereal/SConscript` | M | +3/-1 | 2 | build | capnpc import path for opendbc `car.capnp` |
| `openpilot/cereal/custom.capnp` | M | +413/-12 | 16 | schema | 37 fork structs; fields appended to SP structs (see Capnp) |
| `openpilot/cereal/log.capnp` | M | +8/-8 | 4 | schema | Event @136-@141 fork services; un-deprecates `experimentalMode @10` |
| `openpilot/cereal/services.py` | M | +6/-1 | 1 | schema | fork services; drops `liveLocationKalman` (2112 pre-port) |
| `openpilot/common/hardware/base.py` | M | +6/-2 | 1 | hook | Wi-Fi power-save API (phone NPU uplink) |
| `openpilot/common/hardware/comma/agnos.py` | M | +12/-3 | 5 | inline | AGNOS manifest validation via `sunnypilot.hardware.agnos` |
| `openpilot/common/hardware/comma/hardware.h` | M | +6/-0 | 3 | inline | C3XL reports the TIZI device type |
| `openpilot/common/hardware/comma/hardware.py` | M | +25/-2 | 5 | inline | C3 / C3XL hardware, Wi-Fi power save |
| `openpilot/common/hardware/usb.py` | M | +12/-2 | 4 | inline | Chestnut runtime USB IDs (via merge `268fbdd10`) |
| `openpilot/common/params_keys.h` | M | +77/-3 | 9 | params | 71 fork keys in 9 blocks; deletes 3 upstream keys (see Params) |
| `openpilot/common/transformations/camera.py` | M | +23/-0 | 1 | inline | opt-in Chestnut road stream scaling |
| `openpilot/selfdrive/assets/fonts/NotoSansCJKsc-Regular.otf` | M | binary | 0 | binary | CJK glyphs for fork UI strings |
| `openpilot/selfdrive/assets/fonts/NotoSansCJKtc-Regular.otf` | M | binary | 0 | binary | CJK glyphs for fork UI strings |
| `openpilot/selfdrive/car/car_events.py` | M | +1/-3 | 2 | hook | L3: drops `seatbeltNotLatched` for all brands; no `invalidLkasSetting` on Tesla |
| `openpilot/selfdrive/car/card.py` | M | +50/-11 | 20 | seam | `TeslaCardAdapter`, backend registry (C0 seam) |
| `openpilot/selfdrive/controls/controlsd.py` | M | +2/-2 | 2 | seam | `create_long_control` factory (C0 seam) |
| `openpilot/selfdrive/controls/lib/accel_boost.py` | D | +0/-38 | 1 | del-fork | AccelBoost shell removed (`d044ab842`) |
| `openpilot/selfdrive/controls/lib/longcontrol.py` | M | +8/-2 | 4 | inline | `stopping_policy` for longitudinal backends |
| `openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py` | M | +70/-27 | 20 | tesla | backend tuning inline; ports of 39445 / 39440 |
| `openpilot/selfdrive/controls/lib/longitudinal_planner.py` | M | +19/-13 | 14 | inline | ports of 39307 / 39445 / 39440; CH lead hand-off; `sp-npu: turn-accel-cap` hook (fork `turn_accel_cap.py`, Tesla only) |
| `openpilot/selfdrive/controls/plannerd.py` | M | +16/-6 | 5 | seam | `create_longitudinal_planner`, traffic arbitrator (C0 seam) |
| `openpilot/selfdrive/modeld/helpers.py` | M | +4/-4 | 2 | hook | Chestnut loading, selected-model readiness |
| `openpilot/selfdrive/modeld/modeld.py` | M | +12/-6 | 7 | inline | `DesireHelperSP` and `model_brand_hooks` imports (`sp-npu:` marked), carStateSP for the CH gate; `AM_PERF_LEVEL=high` removed (hardware exception: UT3G eGPUs drop off the bus at the top clock, `c865dfb21`) |
| `openpilot/selfdrive/pandad/SConscript` | M | +2/-2 | 1 | build | libusb + SPI for the F4 / DOS panda |
| `openpilot/selfdrive/pandad/panda.cc` | M | +30/-3 | 5 | inline | dynamic TX whitelist commands (0xe9 / 0xea) |
| `openpilot/selfdrive/pandad/panda.h` | M | +33/-1 | 3 | inline | dynamic TX whitelist commands |
| `openpilot/selfdrive/pandad/panda_comms.h` | M | +36/-2 | 5 | inline | comms base class for the F4 / DOS panda |
| `openpilot/selfdrive/pandad/panda_safety.cc` | M | +41/-0 | 1 | inline | L3: uploads Tesla dynamic TX rules before the safety mode |
| `openpilot/selfdrive/pandad/pandad.cc` | M | +5/-3 | 3 | inline | keeps vehicle CAN wake in Always Offroad |
| `openpilot/selfdrive/pandad/pandad.h` | M | +1/-0 | 1 | hook | DOS firmware validation |
| `openpilot/selfdrive/pandad/pandad.py` | M | +20/-11 | 9 | inline | `InternalPanda`, `PandaStartup` for C3 F4 / DOS |
| `openpilot/selfdrive/pandad/pandad_api_impl.py` | M | +12/-2 | 3 | inline | CLOCK_BOOTTIME stamps, `logMonoTime` override |
| `openpilot/selfdrive/selfdrived/alerts_offroad.json` | M | +4/-0 | 1 | hook | `Offroad_ChestnutUncompiled` alert |
| `openpilot/selfdrive/selfdrived/events.py` | M | +19/-10 | 4 | tesla | CH / solid-line lane-change alerts (`lane_change_alert`) |
| `openpilot/selfdrive/selfdrived/helpers.py` | M | +12/-6 | 5 | pick | upstream 39384 via `cherry-pick -x` (`9916af250`) |
| `openpilot/selfdrive/selfdrived/selfdrived.py` | M | +51/-18 | 23 | seam | `TeslaControlRuntime`, lane-change alert (C0 seam) |
| `openpilot/selfdrive/test/longitudinal_maneuvers/maneuver.py` | M | +18/-2 | 5 | port | tests of the 39445 port (`3d144106e`) |
| `openpilot/selfdrive/test/longitudinal_maneuvers/plant.py` | M | +32/-19 | 10 | port | ports of 39445 / 39307 / 39440 |
| `openpilot/selfdrive/test/longitudinal_maneuvers/test_longitudinal.py` | M | +132/-0 | 3 | port | tests of the 39445 port |
| `openpilot/selfdrive/test/process_replay/migration.py` | M | +2/-6 | 2 | hook | `normalize_car_params` from SP params migration (via merge) |
| `openpilot/selfdrive/test/process_replay/process_replay.py` | M | +2/-2 | 2 | hook | fork services and params in process replay |
| `openpilot/selfdrive/ui/layouts/home.py` | M | +2/-1 | 1 | hook | home page stops popping offroad alerts |
| `openpilot/selfdrive/ui/layouts/settings/developer.py` | M | +4/-3 | 4 | inline | C3 settings layout |
| `openpilot/selfdrive/ui/layouts/settings/toggles.py` | M | +57/-4 | 10 | inline | DM switch, experimental mode, C3 toggles |
| `openpilot/selfdrive/ui/mici/layouts/settings/toggles.py` | M | +74/-2 | 13 | inline | DM switch, experimental mode (mici) |
| `openpilot/selfdrive/ui/mici/onroad/alert_renderer.py` | M | +4/-1 | 3 | inline | localized live alerts |
| `openpilot/selfdrive/ui/onroad/alert_renderer.py` | M | +4/-1 | 3 | inline | localized live alerts |
| `openpilot/selfdrive/ui/onroad/augmented_road_view.py` | M | +1/-1 | 1 | hook | experimental button click guard (via merge) |
| `openpilot/selfdrive/ui/onroad/hud_renderer.py` | M | +13/-0 | 4 | inline | legacy experimental button on the HUD (via merge) |
| `openpilot/selfdrive/ui/onroad/model_renderer.py` | M | +2/-3 | 2 | hook | CH 0x239 lane-line colors |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/cruise.py` | M | +13/-10 | 10 | tesla | longitudinal backend registry in cruise settings |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/cruise_sub_layouts/speed_limit_settings.py` | M | +20/-1 | 4 | inline | restores "Disable Offset At or Above" |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/developer.py` | M | +12/-7 | 5 | inline | phone NPU settings, `LoggingEnabled` |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/display.py` | M | +11/-0 | 2 | inline | fixed screen brightness |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/settings.py` | M | +10/-6 | 9 | inline | Bluetooth and BMS panels, live tab translation |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/software.py` | M | +14/-6 | 5 | inline | dev-sp branch compatibility |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/lane_change_settings.py` | M | +3/-10 | 3 | inline | nav lane-change toggle; Tesla rechecks moved out |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/mads_settings.py` | M | +9/-7 | 4 | inline | brake steering preference survives capability loss |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/vehicle/brands/tesla.py` | M | +153/-9 | 12 | seam | Tesla settings page: CH, overtake, traffic, speed limit (C0 seam) |
| `openpilot/selfdrive/ui/sunnypilot/mici/layouts/settings.py` | M | +5/-0 | 2 | hook | mici Tesla settings entry |
| `openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py` | M | +4/-0 | 4 | tesla | `TrafficControlRenderer` (compact) |
| `openpilot/selfdrive/ui/sunnypilot/onroad/hud_renderer.py` | M | +45/-0 | 9 | seam | `TrafficControlRenderer`, CH lane card, NPU HUD (C0 seam) |
| `openpilot/selfdrive/ui/sunnypilot/onroad/model_renderer.py` | M | +26/-0 | 4 | inline | CH 0x239 lane overlay styles |
| `openpilot/selfdrive/ui/sunnypilot/ui_state.py` | M | +7/-7 | 7 | inline | model readiness, brightness, Tesla switches |
| `openpilot/selfdrive/ui/translations/app.pot` | M | +125/-0 | 1 | i18n | fork strings |
| `openpilot/selfdrive/ui/translations/app_zh-CHS.po` | M | +1065/-5 | 7 | i18n | fork strings (zh-CHS) |
| `openpilot/selfdrive/ui/translations/app_zh-CHT.po` | M | +1065/-5 | 7 | i18n | fork strings (zh-CHT) |
| `openpilot/selfdrive/ui/ui_state.py` | M | +17/-5 | 8 | seam | legacy experimental flag from the backend session (C0 seam) |
| `openpilot/sunnypilot/SConscript` | M | +1/-2 | 1 | build | `legacy_mpc` build; locationd dropped (2112 pre-port) |
| `openpilot/sunnypilot/common/transformations/SConscript` | D | +0/-4 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/common/transformations/coordinates.cc` | D | +0/-100 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/common/transformations/coordinates.hpp` | D | +0/-43 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/common/transformations/orientation.cc` | D | +0/-143 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/common/transformations/orientation.hpp` | D | +0/-17 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/mads/helpers.py` | M | +0/-1 | 1 | hook | brake steering preference |
| `openpilot/sunnypilot/mads/mads.py` | M | +12/-1 | 5 | tesla | Autopark yield via `TeslaControlRuntime`; pick 2031 (`c52215919`) |
| `openpilot/sunnypilot/mads/tests/test_mads_steering_mode.py` | M | +94/-4 | 8 | test | pick 2031, brake steering preference |
| `openpilot/sunnypilot/mapd/live_map_data/base_map_data.py` | M | +3/-3 | 3 | port | sunnypilot#2112 GPS fuser pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/mapd/live_map_data/osm_map_data.py` | M | +4/-6 | 4 | port | sunnypilot#2112 pre-port |
| `openpilot/sunnypilot/mapd/tests/test_osm_map_data.py` | M | +12/-16 | 11 | port | sunnypilot#2112 pre-port |
| `openpilot/sunnypilot/modeld_v2/blendful.py` | M | +21/-9 | 8 | inline | Blendful avoidance (`YIELD`, obstacle yield); Tesla `ch_obstacle_avoid` moved to `car/tesla/model_hooks.py` |
| `openpilot/sunnypilot/modeld_v2/compile_warp.py` | M | +12/-4 | 4 | inline | pinned artifacts; pick 2100 (`a839b07d8`) |
| `openpilot/sunnypilot/modeld_v2/fill_model_msg.py` | M | +7/-3 | 4 | inline | precomputed path polynomial fit (perf) |
| `openpilot/sunnypilot/modeld_v2/frame_fusion.py` | M | +9/-6 | 5 | inline | pinned artifacts; pick 2100 |
| `openpilot/sunnypilot/modeld_v2/helpers.py` | M | +18/-1 | 4 | inline | pinned artifacts; pick 2100 |
| `openpilot/sunnypilot/modeld_v2/model_adapters.py` | M | +19/-5 | 8 | inline | Chestnut loading, selected-model readiness |
| `openpilot/sunnypilot/modeld_v2/modeld.py` | M | +103/-13 | 19 | inline | phone NPU model over xlink, SubMaster checks; brand behavior through `model_brand_hooks` (no `CP.brand` checks) |
| `openpilot/sunnypilot/modeld_v2/models/driving_warp_1344x760_tinygrad.pkl` | M | +2/-2 | 1 | binary | rebuilt warp kernels |
| `openpilot/sunnypilot/modeld_v2/models/driving_warp_1928x1208_tinygrad.pkl` | M | +2/-2 | 1 | binary | rebuilt warp kernels |
| `openpilot/sunnypilot/modeld_v2/tests/test_blendful.py` | M | +25/-0 | 1 | test | Blendful avoidance |
| `openpilot/sunnypilot/modeld_v2/tests/test_plain_artifact.py` | M | +15/-0 | 1 | test | pick 2100 |
| `openpilot/sunnypilot/selfdrive/car/interfaces.py` | M | +6/-6 | 3 | tesla | Tesla `control_profile` initialization snapshot |
| `openpilot/sunnypilot/selfdrive/controls/lib/accel_boost.py` | D | +0/-67 | 1 | del-port | removed by the 2124 hand-port (`08e47ce69`) |
| `openpilot/sunnypilot/selfdrive/controls/lib/auto_lane_change.py` | M | +13/-2 | 7 | inline | CH BLE blinkers use the selected lane-change mode |
| `openpilot/sunnypilot/selfdrive/controls/lib/lane_turn_desire.py` | M | +24/-3 | 4 | inline | same-side CH obstruction defers desires; no reissue after cancel |
| `openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py` | M | +31/-6 | 13 | inline | `sp-npu: tesla-ch-lead` hand-off (body in fork `tesla_ch_lead.py`), accel personality, traffic control |
| `openpilot/sunnypilot/selfdrive/controls/lib/relc.py` | M | +3/-2 | 2 | hook | maneuver test switches |
| `openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/map_controller.py` | M | +291/-122 | 21 | tesla | phone nav curve / junction speeds via `nav_maneuver`; `NavLaneChange` alone runs the junction slowdown only |
| `openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/smart_cruise_control.py` | M | +12/-2 | 3 | inline | phone / OSM target velocities, braking limit |
| `openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/tests/test_map_controller.py` | M | +655/-16 | 12 | test | nav curve / junction speeds; NavLaneChange-only junction slowdown |
| `openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/tests/test_vision_controller.py` | M | +52/-4 | 3 | test | turn speed, curve undershoot |
| `openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/vision_controller.py` | M | +20/-22 | 11 | inline | turn speed, curve undershoot |
| `openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/__init__.py` | M | +13/-0 | 2 | tesla | Tesla `speed_limit_policy` (PCM long max) |
| `openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_assist.py` | M | +10/-4 | 4 | inline | PCM long required max |
| `openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/speed_limit_resolver.py` | M | +72/-33 | 20 | inline | phone road speed limits, Tesla speed confirmation |
| `openpilot/sunnypilot/selfdrive/controls/lib/speed_limit/tests/test_speed_limit_resolver.py` | M | +143/-2 | 9 | test | phone speed limits, Tesla confirmation |
| `openpilot/sunnypilot/selfdrive/controls/lib/tests/test_accel_boost.py` | D | +0/-81 | 1 | del-port | removed by the 2124 hand-port (`08e47ce69`) |
| `openpilot/sunnypilot/selfdrive/controls/lib/tests/test_auto_lane_change.py` | M | +36/-0 | 2 | test | CH BLE blinkers |
| `openpilot/sunnypilot/selfdrive/locationd/.gitignore` | D | +0/-3 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/SConscript` | D | +0/-30 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/locationd.cc` | D | +0/-750 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/locationd.h` | D | +0/-100 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/models/.gitignore` | D | +0/-1 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/models/__init__.py` | D | +0/-0 | 0 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`); renamed to `controls/lib/dec/__init__.py` |
| `openpilot/sunnypilot/selfdrive/locationd/models/car_kf.py` | D | +0/-180 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/models/constants.py` | D | +0/-92 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/models/live_kf.cc` | D | +0/-122 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/models/live_kf.h` | D | +0/-66 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/models/live_kf.py` | D | +0/-242 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/tests/.gitignore` | D | +0/-1 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/locationd/tests/test_locationd.py` | D | +0/-96 | 1 | del-port | sunnypilot#2112 pre-port (`2f22fe43a`) |
| `openpilot/sunnypilot/selfdrive/selfdrived/events.py` | M | +26/-9 | 7 | inline | PCM long max, hardware profile alerts |
| `openpilot/sunnypilot/sunnylink/capabilities.py` | M | +4/-7 | 4 | inline | longitudinal capability from `CarParams` |
| `openpilot/sunnypilot/sunnylink/settings_ui.json` | M | +244/-26 | 3 | inline | generated from `settings_ui_src`; regenerate, do not merge |
| `openpilot/sunnypilot/sunnylink/settings_ui_src/pages/cruise.yaml` | M | +97/-11 | 6 | inline | accel personality, relaxed distance (2124 port) |
| `openpilot/sunnypilot/sunnylink/settings_ui_src/pages/developer.yaml` | M | +0/-7 | 1 | hook | drops `EnableCopyparty` |
| `openpilot/sunnypilot/sunnylink/statsd.py` | M | +0/-1 | 1 | hook | drops `EnableCopyparty` |
| `openpilot/sunnypilot/sunnylink/tests/test_capabilities.py` | M | +19/-0 | 2 | test | longitudinal capability |
| `openpilot/sunnypilot/system/params_migration.py` | M | +52/-0 | 4 | inline | one-time DM defaults reset, car params normalization |
| `openpilot/system/athena/registration.py` | M | +52/-51 | 6 | inline | bounded offline first-boot registration |
| `openpilot/system/athena/tests/test_registration.py` | M | +32/-0 | 1 | test | offline registration |
| `openpilot/system/camerad/cameras/camera_common.cc` | M | +1/-1 | 1 | hook | 1344x760 road frames, Chestnut scaling |
| `openpilot/system/camerad/cameras/camera_common.h` | M | +1/-0 | 1 | hook | 1344x760 road frames, Chestnut scaling |
| `openpilot/system/camerad/cameras/camera_qcom2.cc` | M | +72/-10 | 8 | inline | queued road frames before exposure work (perf) |
| `openpilot/system/camerad/cameras/hw.h` | M | +2/-1 | 2 | hook | C3XL disables the driver camera |
| `openpilot/system/camerad/cameras/ife.h` | M | +10/-1 | 4 | inline | Chestnut road stream scaling |
| `openpilot/system/camerad/cameras/spectra.cc` | M | +32/-3 | 7 | inline | Chestnut scaling, cabin frame dispatch (perf) |
| `openpilot/system/camerad/cameras/spectra.h` | M | +3/-1 | 3 | inline | Chestnut scaling, cabin frame dispatch |
| `openpilot/system/camerad/test/test_camerad.py` | M | +2/-0 | 1 | test | non-C4 road stream 1344x760 |
| `openpilot/system/hardware/chestnut/flash.py` | M | +13/-4 | 4 | inline | read-only link status checks |
| `openpilot/system/hardware/chestnut/monitoring.py` | M | +2/-3 | 2 | hook | model / camera paths |
| `openpilot/system/hardware/chestnut/status.py` | M | +3/-3 | 2 | hook | selected-model readiness |
| `openpilot/system/hardware/hardwared.py` | M | +67/-4 | 13 | inline | dev-sp channel gate, Park auto-offroad, DOS power |
| `openpilot/system/hardware/power_monitoring.py` | M | +5/-9 | 7 | inline | no low-voltage shutdown; profile-scoped policy |
| `openpilot/system/hardware/tests/test_power_monitoring.py` | M | +10/-22 | 9 | test | power policy |
| `openpilot/system/loggerd/SConscript` | M | +1/-0 | 1 | build | phone NPU encoder stream |
| `openpilot/system/loggerd/encoder/encoder.cc` | M | +10/-3 | 3 | inline | phone NPU stream (xlink 7070) |
| `openpilot/system/loggerd/encoder/encoder.h` | M | +11/-1 | 3 | inline | phone NPU stream (xlink 7070) |
| `openpilot/system/loggerd/encoder/v4l_encoder.cc` | M | +1/-1 | 1 | hook | phone NPU stream |
| `openpilot/system/loggerd/encoder/v4l_encoder.h` | M | +3/-0 | 1 | hook | phone NPU stream |
| `openpilot/system/manager/helpers.py` | M | +3/-0 | 1 | hook | `LoggingEnabled` |
| `openpilot/system/manager/manager.py` | M | +4/-0 | 3 | tesla | `end_longitudinal_session` on exit |
| `openpilot/system/manager/process.py` | M | +17/-1 | 6 | inline | bounded UI restart |
| `openpilot/system/manager/process_config.py` | M | +39/-21 | 14 | seam | fork processes: `ch_can_bled`, `trafficcontrold`, phonelinkd (C0 seam) |
| `openpilot/system/ui/lib/application.py` | M | +2/-2 | 2 | hook | fallback font glyphs for fork strings |
| `openpilot/system/ui/lib/multilang.py` | M | +4/-0 | 1 | hook | C3 runtime paths |
| `openpilot/system/ui/lib/text_measure.py` | M | +3/-0 | 2 | hook | HUD text measuring (CH audit) |
| `openpilot/system/ui/lib/wifi_manager.py` | M | +1/-0 | 1 | hook | Wi-Fi power save |
| `openpilot/system/ui/lib/wrap_text.py` | M | +3/-0 | 2 | hook | HUD text wrapping (CH audit) |
| `openpilot/system/ui/widgets/scroller_tici.py` | M | +4/-0 | 1 | hook | Bluetooth settings |
| `openpilot/system/updated/updated.py` | M | +13/-5 | 2 | inline | C3XL AGNOS manifest via `launch_env.sh` |
| `openpilot/third_party/copyparty/copyparty-sfx.py` | D | +0/-512 | 1 | del-fork | retired copyparty (`5fcfe24c1`) |
| `panda` | M | +1/-1 | 1 | submodule | fork panda: F4 / DOS board, dynamic TX (see Submodules) |
| `tinygrad_repo` | M | +1/-1 | 1 | submodule | fork tinygrad: `ops_amd.py` fix for pinned models |

## Submodules

| Submodule | Base to fork HEAD | Diff | Upstream files touched |
|---|---|---|---|
| `opendbc_repo` | `659905001` to `33d23965c` (22 commits) | 35 files, +5,726/-312 | 23 M: `safety/modes/tesla.h` +511/-132 (11 commits), `safety/modes/defaults.h`, `safety/safety.h`, `safety/declarations.h`, `car/structs.py`, `car/car_helpers.py`, `car/tesla/{carcontroller,carstate,interface,teslacan,values,fingerprints}.py`, `dbc/tesla_model3_{party,vehicle}.dbc`, `sunnypilot/car/interfaces.py`, `sunnypilot/car/tesla/{carstate_ext,coop_steering,values}.py`, tests |
| `panda` | `8a16e089` to `0b2d14dde` (6 commits) | 53 files, +24,946/-19 | 21 M under `board/**`, `python/**`, `SConscript`; 32 A (`board/stm32f4/**`, DOS board) |
| `tinygrad_repo` | `92b742f7` to `8ba9558cc` (1 commit) | 1 file, +2/-1 | `tinygrad/runtime/ops_amd.py` |
| `msgq_repo`, `rednose_repo`, `teleoprtc_repo`, `openpilot/sunnypilot/neural_network_data` | unchanged | | |

- Safety C (`opendbc/safety/**`, `panda/board/**`) is its own commit, with `opendbc/safety/tests/test_tesla.py` passing.
- New signals go into the fork DBCs (`tesla_model3_party_supplement.dbc`, `tesla_modely_hw4_perception.dbc`); do not
  edit signals that already exist in an upstream DBC. New opendbc logic goes into new files under
  `opendbc/sunnypilot/car/tesla/`, with one call from the upstream file.
- Push the submodule commit first, then the parent pointer.

## Sync runbook

1. Start from a clean `dev-sp-npu`. `git config rerere.enabled true` (local config; set in this checkout on 2026-12-04).
2. Once: `git remote add sunnypilot https://github.com/sunnypilot/sunnypilot.git`. Then `git fetch sunnypilot`.
3. Pre-checks: the capnp slot check above, and `git diff --stat <sync-base> sunnypilot/master -- <ledger paths>` to see
   which ledger rows upstream also changed.
4. `git merge --no-ff sunnypilot/master`. The sync commit holds only the merge and its conflict resolutions. Resolve
   each conflict by taking upstream and re-attaching the fork hook. `.po`: take upstream, regenerate, re-add fork strings.
   `settings_ui.json`: regenerate from `settings_ui_src`. `port` / `pick` / `del-port` rows: take upstream.
5. Submodules: sync each fork submodule with its upstream the same way, push it, then bump the pointer.
6. Update `sync-base` above, then run the audit: add rows it reports missing, delete rows it reports stale, and
   refresh the stats columns. Check the ratchet.
7. Run the checks in `validation.md` and the rlog regression set; commit with an `Evidence:` trailer.
8. Cadence: once per sunnypilot release, at most 4 weeks apart.

## Hook template

A thin hook in an UPSTREAM file: one import, one call, marked, all logic in the fork module (pattern of
`create_long_control` in `openpilot/selfdrive/controls/controlsd.py`):

```python
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.longcontrol_factory import create_long_control  # sp-npu: long-backends
...
    self.LoC = create_long_control(self.CP, self.CP_SP)  # sp-npu: long-backends
```

Pre-push hook (`.git/hooks/pre-push`, `chmod +x`), auditing every pushed commit:

```sh
#!/bin/sh
while read -r _ sha _ _; do
  [ -z "$(printf %s "$sha" | tr -d 0)" ] && continue  # a branch deletion pushes the all-zero sha
  .venv/bin/python tools/sp_tesla_e2e/audit_governance.py --rev "$sha" || exit 1
done
```
