# Fork feature standard: layers, contracts, extension checklist

Every fork feature (navigation, model backends, CAN frames, lane data, anything new) follows this standard. It turns the
rules in `AGENTS.md` into a per-layer contract. `tesla.md` holds the Tesla specifics (seams, truth sources, signals,
flags, TX), `upstream.md` the boundary and ledger, `validation.md` the evidence levels. Paths below are under
`openpilot/` unless they start with `docs/`.

Status words: **standard** means the current code is the reference implementation. **debt** means the current code
breaks the contract; new code must not copy it, and the row lists the target.

## Layers

A feature is a chain of these layers. Each layer has exactly one owner per data source; a consumer never reaches past
its layer (no raw bytes in a decision, no freshness window in a UI widget).

| Layer | Contract | Reference | Status |
|---|---|---|---|
| 1 Source | One producer per message. It publishes honest validity and age (`ageMs`, `valid`), clears on loss instead of holding the last value, and owns its transport (BLE, wired, phone link). Data enters through a fork capnp struct (`custom.capnp`), never an upstream struct. | `ch_can_bled.py` (`bleTurnIntent`), `system/phonelinkd.py` (`navStateSP`, `routeLaneAdvice`) | standard; `phonelinkd` imports Tesla CH modules (debt: brand-neutral producer) |
| 2 Truth source | One module decodes, validates and declares freshness for a domain, and exposes a read API with an explicit invalid value. Everything else imports it. | `ch_frames.py` (`MESSAGES`, `ChFrameIntake.feed`), `nav_maneuver.read_maneuver()` (`NO_MANEUVER`) | CH standard; navStateSP debt (see Freshness) |
| 3 Decision | Pure policy over truth-source outputs: one verdict type and one policy table, `is_allowed(action, verdict)` style. Tighten only (veto, slow, delay). Stale or missing input gives upstream behavior. | `ch_lane_gate.side_verdict()` / `is_allowed()`, `route_lane_policy.py`, `nav_lane_change.Decider` | standard |
| 4 Actuation | One owner per actuator; it arbitrates every requester and lets driver input win. CAN TX only through panda safety with tests. | `TurnSignalArbiter.lamp` (stalk, lamp), `desire_helper_sp` (desire) | standard for Tesla; no brand-neutral interface yet |
| 5 Integration | Fork logic reaches UPSTREAM code through one marked hook per file and feature (`sp-npu: <feature>`), within the hook budget. Brand differences go through a hooks object, not `CP.brand` checks. | `desire_helper_sp` (0 hunks in `desire_helper.py`), `create_long_control`, `modeld_v2/brand_hooks.py` | most seams are debt (`tesla.md` C0 hunk counts) |

## Cross-cutting rules

- **Model priority.** A model block (road edge, model lane change, model lead) is never cleared by CH, nav or phone
  data. Those sources may only add vetoes, slow-downs or delays. Clearing an openpilot or model block is L3.
- **Flags.** One Params key per feature, default off (tighten-only features may default on), read in one place at a
  throttled rate, never per frame. Flag off: output identical to before, proven by a differential or replay run.
- **Freshness.** A window belongs to the truth source (`Message.fresh_ns`, `NAV_MAX_AGE_MS`). A consumer that needs a
  different window takes it from the truth source by name; a deliberately looser one is a named, commented exception.
- **Thresholds.** Physical and timing constants cite a real-rlog statistic (route, percentile) in a comment, or carry
  `shortcut: <limit>, <when to upgrade>` until one exists. Synthetic fixtures alone never justify one.
- **Brand boundary.** Generic logic (nav, model selection, lane geometry) imports no brand module. Brand code lives
  under `car/<brand>/` and enters through seams. A brand-neutral interface (message table per brand, turn actuator)
  is defined when a second brand is actually added, not before.
- **Loops.** No blocking IO, network calls or unbounded loops in the 100 Hz and 20 Hz loops. A bounded wait (the phone
  reply deadline) is documented with its bound and its fallback.

## Domains: current state

| Domain | Standard parts | Debt (target) |
|---|---|---|
| CAN / CH | `MESSAGES` table (period, `fresh_ns`, checksum, counter); one intake; one verdict API; driver-wins arbiter | consumer windows in `tesla_ch_lead.py`, `turn_signals.py`, `ambient_lighting.py` (derive from `MESSAGES`); `card_adapter` positional params tuple (named snapshot); a new signal touches 6-8 places (one checklist below) |
| Navigation | single producer (`phonelinkd`); single maneuver reader (`read_maneuver`) | navStateSP windows in `ch_lane_gate` (500 ms), `ch_lane_overlay` (2 s), `speed_limit_resolver` (3 s), `nav_maneuver` (2 s), `phonelinkd` (2.5 s), `modeld_v2` (200 ms hold) (one freshness module, named exceptions); dead reckoning duplicated in `map_controller`, `route_advice_signal`, `TurnSignal` (`DistanceLatch`); maneuver types spread over `nav_maneuvers.py`, `map_controller.JUNCTION_SPEEDS`, `ch_lane_overlay.TURN_LABELS` (one registry); `NavLaneChange` gates signalling, junction slowdown and route advice (one flag per feature); `nav_state_fresh` lives in Tesla `ch_lane_gate` (move to the nav truth source) |
| Model inference | phone NPU selection is a pure, host-testable policy (`big_model.select_frame`, `BigReplyLatch`, `SourceBlender`) with fallback to the local model on timeout, link loss and zero output | no backend interface: chestnut and phone are inline branches in `modeld_v2/modeld.py` (a `ModelBackend` with load / ready / infer-with-deadline / health) (done: brand behavior through `modeld_v2/brand_hooks.py`, Tesla in `car/tesla/model_hooks.py`); phone has no enable flag; 50 ms deadline and 2 s alive window cite no rlog; no B1 before/after numbers; `blendful.py` back at the sync base (fork `blendful_sp.py`, done); `AM_PERF_LEVEL` removal is a recorded hardware exception (`upstream.md`) |
| Lane data | model lane lines and `0x239` both feed origin-lane geometry with the model preferred | `0x239` and `0x39B` evidence is synthetic (`tesla.md` C2); `lane_fusion_shadow` anchors on Tesla `0x239` only |

## New feature checklist

Write the answers in the design note (`AGENTS.md`, at most 12 lines) before editing:

1. Which layers does it add or touch? Name the owner module of each; reuse the existing owner.
2. Source: which fork capnp struct carries the data? A new Event slot is L3 (`upstream.md` slot plan).
3. Truth source: decode, validity and freshness in the owner; register signals (`ch_frames.MESSAGES` and
   `ch_signal_table_check.py`) with their evidence level.
4. Decision: a new `Action` row in the existing policy table, not a parallel check. Tighten only.
5. Actuation: through the existing owner; new TX frames are L3 with panda safety tests.
6. Integration: the hook and its budget; update the `upstream.md` ledger row in the same commit.
7. Flag: its key, default, single reader, and the flag-off proof.
8. Thresholds: rlog citation or a `shortcut:` comment.
9. Tests: unit for the policy, a differential or replay run for flag-off, and the evidence label.

## Extension recipes

| Change | Touch |
|---|---|
| New CH signal | `ch_frames.MESSAGES` and its address constant, `CH_BUS1_REMAP` for wired, `ch_signal_table_check.py`, `tesla.md` C1/C2, fork struct field (append only), the gate's publish step, ESP32 filter, `docs/tesla-ch-can.md` |
| New lane / turn decision | `Action` and its `is_allowed` row in `ch_lane_gate.py`, reason codes, flag (`params_keys.h`, `tesla.md` C4, Tesla settings page), `card_adapter` params snapshot |
| New CAN TX frame | panda `tesla.h` rule and `test_tesla.py` (own commit, L3), a fork builder, sent only by the actuator owner |
| New nav maneuver | today: `nav_maneuvers.py`, `map_controller.JUNCTION_SPEEDS`, `ch_lane_overlay.TURN_LABELS`; target: one registry |
| New model backend | today: `modeld_v2/modeld.py` startup, run, fallback and flags, capnp `bigSource`, `process_config.py`, params; target: a `ModelBackend` behind one hook |
| Second brand | its own `car/<brand>/` adapter, message table and actuator; generic nav and model code must not change |
