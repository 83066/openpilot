# Working rules (dev-sp-npu)

Details on demand: `docs/sp-npu/feature-standard.md` (layer contracts, new-feature checklist, extension recipes; read before any new feature), `docs/sp-npu/upstream.md` (sync base, ledger, capnp slots, sync runbook), `docs/sp-npu/tesla.md` (seams, truth sources, signal evidence, flags), `docs/sp-npu/validation.md` (evidence levels, checks, rlog regression set), `docs/tesla-ch-can.md`.

## Git
- Work on `dev-sp-npu` in this checkout. Create no branch or worktree unless the user asks.
- Before editing, check branch, HEAD and dirty files. Never commit, stash or overwrite changes you did not make.
- One goal per commit, only its files; never commit failing checks. Undo with `git revert <sha>`.
- Upstream code enters only by a sync merge or `git cherry-pick -x <merged upstream sha>`. Never hand-port an upstream PR. A message citing an upstream PR (`#1234`) without the cherry-pick line needs a `Fork-only: <why>` trailer.
- Before every push run `.venv/bin/python tools/sp_tesla_e2e/audit_governance.py --rev HEAD`; it must exit 0.

## Upstream boundary
- UPSTREAM = any path that exists in the sync base (`git cat-file -e <base>:<path>`), including `openpilot/sunnypilot/**`, `opendbc/sunnypilot/**` and all submodules.
- In UPSTREAM files add hooks only: per file and feature at most 1 import, 2 hunks, 10 added lines, each block marked `sp-npu: <feature>`. Logic, constants and state live in fork modules (pattern: `create_long_control`).
- In UPSTREAM files never reformat, reorder imports, rename, re-indent, delete files, or change constants or defaults. Disable upstream behavior with a hook or flag.
- Tesla code lives in fork files and enters UPSTREAM code only through the seams in `docs/sp-npu/tesla.md`. A new seam, or a Tesla import outside one, is L2. Non-Tesla cars must behave exactly as before.
- capnp: never renumber, retype, rename or un-deprecate a field. Add no field to an upstream struct; extend fork structs. A new Event slot needs user approval and is taken from `customReserved19` downward.
- Params: append keys only in the `sp-npu keys` block of `params_keys.h`, default off. Never delete or retype upstream keys. New processes use the single fork hook in `process_config.py`.
- opendbc/panda: safety C (`opendbc/safety/**`, `panda/board/**`) is its own commit with safety tests passing. New signals go in fork supplement DBCs. Push the submodule commit before the parent pointer.
- A commit that changes an UPSTREAM file's divergence updates its ledger row in `docs/sp-npu/upstream.md` in the same commit.

## Tesla
- Extend, never bypass, the single sources of truth: CH frames, decoding and freshness `ch_frames.py`; side permission `ch_lane_gate.side_verdict()`; lamp and stalk ownership `TurnSignalArbiter.lamp`; nav maneuvers `nav_maneuver.read_maneuver()`. No other module parses raw CH bytes, keeps its own freshness window, or sends lamp or stalk frames.
- Community DBC signals stay unverified until a real rlog confirms address, mux, scale, period and checksum; register them in `ch_signal_table_check.py`.
- CH/HW4, nav and phone data may only tighten openpilot decisions (veto, slow, delay); a model block always wins. Loosening or overriding an openpilot block is L3.
- Each feature ships behind its own Params flag, default off, with flag-off output identical to before, revertable as one commit.
- New CAN TX frames, rates or payloads go through panda safety with tests. Driver input always wins.

## Change levels (state the level before editing)
- L0 docs, tests, fork tools: proceed.
- L1 fork-module logic behind a flag: design note and tests.
- L2 upstream hooks, params or capnp additions, `process_config`, settings UI: the user confirms the design note.
- L3 safety/TX, actuator limits, physical thresholds, loosened gates, Event slots, deleting upstream files: explicit user approval, real-rlog evidence, separate commit.
- Design note (at most 12 lines, before L1+ edits): goal, non-goals, files tagged UPSTREAM or fork, upstream line budget, failure modes, validation plan and evidence level, rollback. Over budget: stop and ask.

## Engineering
- Write the failing reproduction (E2E, rlog replay or unit test) before the fix; prefer E2E with repeatable commands and artifacts.
- Before control, perception or safety edits, write the scope, an envelope table (30–120 km/h, worst-case frame phase and age) and the failure modes.
- Derive physical thresholds (`0x5D9` range, `ageMs`, rates) from real rlog statistics and cite route and percentile in a comment. Synthetic fixtures alone never justify one.
- Optimizations show before/after numbers on the same rlog or device and base commit. Refactor, performance and behavior changes are separate commits; a refactor proves zero output diff.
- In 100 Hz and 20 Hz loops add no blocking IO, per-frame `Params` reads or unbounded loops. Stale or invalid inputs fall back to upstream behavior.
- Fix root causes across every consumer of a shared mechanism (SubMaster checks, validity rules, resets) in one change.
- Restructure stable modules only for a named pain point (sync conflicts count), one module per commit, verified before the next.
- Do not expand scope: report unrelated findings, do not fix them. Never delete, skip or loosen a test or assertion to pass; a changed expectation needs log evidence.
- After two failed fixes for one issue, stop and report hypotheses. Revert a regression first, then fix it.

## Reporting
- Label evidence `synthetic`, `replay` (real rlog), `deployed` (device HEAD = sha), `active` (triggered on road, route given) or `none`; never upgrade a label. Add an `Evidence:` commit trailer.
- Report the local commit and the device's active commit separately. Artifacts outside Git cite source commit and content hash.
