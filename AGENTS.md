# Working rules

- Work on `dev-sp-npu` for this project. Do not create a feature branch or another worktree unless the user explicitly requests it.
- Verify the checkout, branch, HEAD, and dirty files before editing. Do not switch unrelated worktrees or overwrite another task's changes.
- Complete each coherent change on `dev-sp-npu` with a scoped commit. Include only that change's files. Use `git revert <commit>` to undo a committed change while preserving later work.
- Keep test code and candidate implementations in the same branch and record their validation status. Logs and generated replay results may live outside Git; identify the source commit and content hashes.
- Report the local commit and the device's active commit separately. A shared branch name, an uploaded test copy, or a successful replay does not establish deployment or activation.
- NEVER write unit tests after writing code. Prefer E2E validation with repeatable commands and verifiable artifacts. Before isolated testing, list the ways the system can fail.
- Before editing control, perception, or safety logic, define the scope (what it does and explicitly does not do), verify a speed/phase/latency/deceleration table across the full operating envelope (e.g. 30–120 km/h, worst-case frame phase and age), and list failure modes before writing code.
- Validate longitudinal, CH, and navigation parameter or rule changes against real vehicle rlog replay data whenever logs are available; never rely on synthetic fixtures alone to tune physical thresholds (`0x5D9` range, `ageMs`, loop frequency, etc.).
- Fix root causes across all call sites: when a systemic mechanism fails (e.g. SubMaster frequency checks, shared validity rules, state resets), audit every consumer in the repository in the same change instead of patching one site.
- Avoid stacking multiple unverified refactors before vehicle validation. Do not restructure stable modules without a concrete pain point; land one clear goal at a time and verify on device before stacking the next.
