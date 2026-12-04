# Validation: evidence levels, checks, rlog regression set

## Evidence levels

Reports and commits (an `Evidence:` trailer) name every level a change actually reached, e.g.
`Evidence: synthetic; replay (29 rlogs, report sha256 <hash>)`. Never write a higher level than was shown.

| Level | Meaning | Minimum proof to cite |
|---|---|---|
| `synthetic` | unit tests, E2E on synthetic fixtures, self-tests, static audits | command and pass count |
| `replay` | real-vehicle rlogs replayed through the changed code | manifest, code sha, baseline ref, report path and sha256 |
| `deployed` | the device's active checkout is this commit | device `git rev-parse HEAD` after the service restart |
| `active` | the change triggered on the road | route / segment and what was observed |
| `none` | not validated | say what is missing |

A shared branch name, an uploaded copy or a passing replay is not `deployed`. Report the local commit and the device's
active commit separately. Artifacts kept outside Git cite their source commit and content hash.

## Standard checks

Run from the repo root with the repo `.venv` (`-p no:cacheprovider` keeps the tree clean).

```sh
# governance: before every push
.venv/bin/python tools/sp_tesla_e2e/audit_governance.py --rev HEAD
.venv/bin/python tools/sp_tesla_e2e/audit_governance.py --self-test
.venv/bin/ruff check <changed .py files>

# unit
.venv/bin/python -m pytest -p no:cacheprovider openpilot/sunnypilot/selfdrive/car/tesla/tests \
  openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_permission.py \
  openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_obstacles.py \
  openpilot/sunnypilot/selfdrive/controls/lib/tests/test_nav_lane_change.py \
  openpilot/sunnypilot/system/tests openpilot/system/tests/test_phonelinkd.py

# closed-loop and replay E2E: each exits 0 only if every check passes
.venv/bin/python -m openpilot.sunnypilot.selfdrive.controls.tests.tesla_ch_lead_e2e   # 3 longitudinal backends
.venv/bin/python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.incident_replay
.venv/bin/python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_can_e2e         # can -> card adapter -> panda safety lib
.venv/bin/python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_signal_table_check
.venv/bin/python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_differential --compare BASELINE.json
.venv/bin/python -m openpilot.sunnypilot.system.tests.ch_gps_xlink_e2e
.venv/bin/python tools/sp_tesla_e2e/ch_lead_replay.py --self-test
.venv/bin/python tools/tesla_ch_side_audit.py --self-test

# safety C (its own commit)
.venv/bin/python -m pytest -p no:cacheprovider opendbc_repo/opendbc/safety/tests/test_tesla.py \
  opendbc_repo/opendbc/car/tesla/tests/test_tesla.py
```

UI tests (`openpilot/selfdrive/ui/tests/*`) need a display: `xvfb-run -s "-screen 0 2160x1080x24" ...`.
`docs/tesla-ch-can.md` ("检查") lists the CH-specific set. Tests that need the `neural_network_data` submodule do not
run in this checkout.

Which checks a change needs: every change runs the governance checks. L1 and up add the unit and E2E checks of the
touched area, and pass the rlog regression set before going on the car. L2 and up show zero output diff where behavior
must not change (`process_replay` or the rlog set). L3 adds the safety tests and real-rlog evidence for the threshold
or gate it changes.

## rlog regression set (Mac)

Real-vehicle rlogs live only on the Mac ("Mile的MacBook Air"); this Linux box has none. Replay gates run there through
Codex.

- Location: `/Users/mile/work/rlog-regression/dev-sp-npu/`, with `manifest.json`, `README.md` and `empirical-summary.md`.
- Contents (archived 2026-12-04): 29 complete `rlog.zst` segments, 277.18 MiB, 27 of them SHA-256 checked. They cover
  the 2026-12-04 incident route and its neighbor segments, a 183 m curve lead approach, adjacent-lane traffic and phone
  NPU timeouts.
- Run: `.venv/bin/python tools/sp_tesla_e2e/ch_lead_replay.py /Users/mile/work/rlog-regression/dev-sp-npu/manifest.json
  --baseline-ref <ref> --json <report.json>`. The report's first line must say `29 rlog(s)`; a lower count means the
  manifest names files the tool did not find.

Empirical baseline of the set (from `empirical-summary.md`):

| Signal | Statistic |
|---|---|
| `0x5D9` `leadTargetDx` | max 243.00 m, p95 224.25 m, p99 233.36 m |
| `0x5D9` frame interval | p50 846 ms, p95 1,138 ms, p99 1,964 ms |
| `0x5D9` jumps | 47 of 741 consecutive tracked frames (6.3%) jump > 10 m after speed compensation |
| nav `ageMs` | p50 628 ms, p95 1,114 ms, p99 1,663 ms; 0 of 15,863 known samples >= 2,000 ms |
| nav `distanceToManeuverM` | stair-stepped (the phone does not extrapolate), so subtracting `v * ageMs` is not double compensation |
| `modelV2` rate | median 20 Hz; no 1 s window below 16 Hz |
| `0x238`, `0x311` checksums | 0 failures on the checked paths |

Physical thresholds (`0x5D9` range, `ageMs` limits, loop rates) come from statistics like these, cited by route and
percentile in a code comment; synthetic fixtures alone never justify one.

Accepted gate reports: none yet. The first gate (`dfea73ee2` against `11b26c0e0`) was running on the Mac when this file
was written. Record each accepted report here: date, code sha, baseline ref, report path, report sha256, verdict.

## 2026-11-27 reference replay (73 segments)

From `docs/tesla-ch-can.md` ("11 月 27 日 C3XL 日志回放"): baseline `c109a8056`, 73 complete C3XL rlog segments, raw CH
frames aligned with the recorded lane-change state.
- With the trial switch off, the gate decision at all 106,134 replay checkpoints equals the baseline.
- With the near-side check on at 3 m: 2 near-target confirmation windows, neither overlapping a same-side lane-change
  request. The logs hold 13 started lane changes and 6 navigation lane-change requests; 0 new blocks.
- Limits: no side camera and no same-side near target during a real lane-change request, so the false-block rate is
  not measurable from this set.
- Its segment list is not pinned in Git or in the Mac set. Add its manifest and expected-output hashes before using it
  as a gate.

## Performance benchmarks (B1)

1. Pin the input: the same rlog set, or the same device, route and conditions; the same base commit for before and after.
2. Measure from the logs, not from estimates: `modelV2.modelExecutionTime`, `modelV2.frameDropPerc`,
   `modelDataV2SP.bigLatencyMs`, per-process CPU and memory from `procLog`, `deviceState` temperatures and throttling,
   and service rates (`modelV2` 20 Hz, `carState` / `controlsState` 100 Hz).
3. Report N, p50, p95 and max for before and after, with the device, route and both commit shas.
4. Commit refactor, performance and behavior changes separately. A refactor shows zero output diff (`process_replay` or
   the same rlog replay); a performance commit shows the before / after table in its message.
5. In 100 Hz loops (card, controlsd) and 20 Hz loops (plannerd, modeld) add no blocking IO, no per-frame `Params`
   reads, no file or network calls and no unbounded loops. A new process is off by default and reports its CPU and
   memory.
