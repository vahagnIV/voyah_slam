---
phase: 03-multi-map-and-global-ba-hardening
plan: 06
subsystem: global-ba
tags: [global-ba, time-budget, memory, corridor1, decision, phase-5-todo]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plan 03-01 time_budget_s option and plan 03-04 measured candidate table (user chose 30 s); plan 03-05 memory split and the user's no-budget decision"
provides:
  - "GlobalBaOptions::time_budget_s defaults to 30 s (D-03), pinned by GlobalBaOptionsTest.SpecDefaults"
  - "A full corridor1 stereo run with the library default: one map, one budget-reached run published, ATE 0.1038 m"
  - "DESIGN decisions-log rows 'Default global BA time budget: 30 s (D-03)' and 'Memory reductions decided (D-08)'"
  - "Open Phase 5 (Android memory) TODO items for R1, R2, R3 with their measured savings"
affects: [03-07, 03-14, phase-5]

actuals:
  tokens: 9000
  tasks: 3
  commits: 2
plan_head_before: 556f45bedd2fac16a6a2429ba57a8140fc5efa11
plan_head_after: 94bbc405ff83b67d743e1f38a4c3b42df05b104f

tech-stack:
  added: []
  patterns:
    - "A user-chosen default lives in the options struct with the date and the measurement it came from, and is pinned by the SpecDefaults test"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/global_ba/global_ba.h
    - libs/slam/tests/global_ba/global_ba_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-03: GlobalBaOptions::time_budget_s default is 30 s (user, 2026-11-18, 'Pick 30'), set in code here"
  - "D-07/D-08 (user, 2026-11-24): no memory budget; R1, R2, R3 are not implemented in Phase 3 (plan prohibition: no unapproved reduction); recorded as Phase 5 TODO items"

requirements-completed: [GBA-01]

coverage:
  - id: D1
    description: "GlobalBaOptions::time_budget_s defaults to 30 s, pinned by a test"
    requirement: GBA-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/global_ba/global_ba_test.cpp#GlobalBaOptionsTest.SpecDefaults"
        status: pass
    human_judgment: false
  - id: D2
    description: "Full corridor1 stereo run with --loop_closing and the library default budget: one map, a budget-reached run published and merged, largest global BA 32.7 s inside budget + setup + one iteration"
    requirement: GBA-01
    verification:
      - kind: e2e
        ref: "tools/corridor1_runs.sh stereo budget_stereo 1 --loop_closing (summary.tsv: exit 0, maps 1, gba_budget 1, gba_max_ms 32674.6)"
        status: pass
    human_judgment: false
  - id: D3
    description: "The memory decisions (no budget, R1-R3 deferred) recorded in DESIGN section 8 and as open Phase 5 TODO items with savings"
    requirement: GBA-01
    verification: []
    human_judgment: true
    rationale: "A documentation record of a user decision; a human reads it against the quoted decision in 03-05-SUMMARY.md"
  - id: D4
    description: "Whole suite stays green with the new default"
    requirement: GBA-01
    verification:
      - kind: integration
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (933 tests, 0 failed)"
        status: pass
    human_judgment: false

duration: 87min
completed: 2026-11-24
status: complete
---

# Phase 3 Plan 06: Default Budget and Memory Decisions Summary

**`GlobalBaOptions::time_budget_s` now defaults to the user's 30 s, confirmed on a full corridor1 stereo run (largest global BA 32.7 s, one budget-reached run published, one map), and the user's no-memory-budget decision is recorded with R1-R3 as open Phase 5 items.**

## Performance

- **Duration:** 87 min (two 16 min corridor1 runs, the first unusable because of a suspend; check_all 148 s)
- **Started:** 2026-11-24T12:47:56Z
- **Completed:** 2026-11-24T14:14:46Z
- **Tasks:** 3 (Task 1 in full; Tasks 2 and 3 reduced to their documentation parts by the user's decision)
- **Files modified:** 4

## Accomplishments

- **D-03 in code.** `time_budget_s = 30.0` with a comment naming the user's choice, its date and the measurement; `GlobalBaOptionsTest.SpecDefaults` pins it. RED first: the test expected 30 and failed against +infinity (`03-06-red.log`, "1 FAILED TEST"); GREEN: `GlobalBaOptionsTest.*:GlobalBa*:GlobalBundleAdjuster*` 31 tests passed.
- **Confirming corridor1 run (`budget_stereo`, no budget flag).** Exit 0, one map, 4 loops corrected, 0 rejected, ATE SE3 0.1038 m (1038 of 5956 poses; the unbounded `gba_stereo` runs gave 0.1057 / 0.1130 m), peak RSS 2881188 kB (baseline 2.87-2.92 GB), `Slam::Stop()` 1.4 ms.
- **Global BA totals in that run (4 runs, 0 interrupted, 1 budget reached):** 4.9 s (537 Frames), 17.3 s (1162), 28.4 s (1477), 32.7 s (1516). The one budget-reached run (map 1, epoch 7) completed nine iterations (chi2 538453), was cut in the linear solve of iteration 10 (32.1 s after its start), published its last finished iteration and was merged (the run kept one map).
- **Bound check.** The largest total, 32.67 s, is within budget + setup + the largest single iteration of that run: 30 + 0.36 + 3.23 = 33.6 s, and within the 39 s the plan 03-04 candidate table gives for 30 s (30 + 0.5 s setup + 5.6 s steady stereo iteration, plus the iteration-0 allowance of that table).
- **Memory decisions recorded (no code, by the user's decision).** DESIGN section 8 row "Memory reductions decided (D-08)" marked "[USER DECISION] 2026-11-24" (no budget; the 03-05 peaks are a regression baseline; none of R1-R3 in Phase 3). TODO: three open items under "Phase 5 (Android memory)": R1 (about 122 / 132 MB mono / stereo), R2 (about 160 / 174 MB), R3 (about 750 / 745 MB RSS between runs, about 0 at the peak); the "Memory, about 1 MB per Frame" item and the "Global BA iteration or size cap" item updated.

## Task Commits

1. **Task 1 (tracer): the user's default budget, pinned, confirmed on corridor1** - `18b7c8a` (feat)
2. **Task 2: R1 and R3** - not implemented (user: none approved); its documentation part (the Phase 5 TODO items) is in `94bbc40`
3. **Task 3: R2 and the D-08 record** - R2 not implemented (user: none approved); DESIGN row, TODO item update and `check_all` in `94bbc40` (docs)

**Plan metadata:** the commit that adds this SUMMARY, STATE.md and ROADMAP.md.

## Files Created/Modified

- `libs/slam/include/voyahslam/global_ba/global_ba.h` - `time_budget_s` default 30 s and its comment
- `libs/slam/tests/global_ba/global_ba_test.cpp` - `SpecDefaults` pins 30 s
- `docs/DESIGN.md` - the budget paragraph, "Confirmation of the default" paragraph, the two decisions-log rows (default budget, memory reductions decided), a pointer from the user-decision note to the TODO items
- `docs/TODO.md` - Phase 5 (Android memory) items R1, R2, R3; memory and cap items updated

## Decisions Made

- D-03: the default is 30 s as the user chose (not re-decided here).
- D-07/D-08: as agreed by the user on 2026-11-24 ("go. No budget"); no reduction implemented, per the plan's prohibition on any unapproved reduction. Tasks 2 and 3's code and tests (FrameDatabaseTest.SharesTheCallersBowVector, MapReplicaTest.DatabaseSharesKeyFrameBow, MapReplicaTest.ReplicasShareTransactionBow) do not exist, by design.

## Deviations from Plan

None - plan executed as the user's decision directs. The plan's text for Tasks 2 and 3 is conditional ("if approved"); the user approved none, so only their "not approved" branches ran (TODO items, DESIGN row, `check_all`). One process point: the first `budget_stereo` run overlapped a laptop suspend (journalctl `PM: suspend` at 17:00:53), so its wall time was unusable; it was aborted at about 17:53, kept as `budget_stereo_suspended_aborted`, and the run was repeated under `systemd-inhibit` (sleep, idle, lid switch) with no suspend overlapping it.

## Issues Encountered

- The suspended first run, as above.
- The confirming run's steady stereo iterations (2.6-3.2 s at about 1500 Frames) are about half of plan 03-04's (5.2-5.6 s); same code path, cause not measured (machine spread). Recorded in DESIGN. It does not weaken the choice (03-04's unbounded runs remain the evidence) but this run reached its budget only on the last of its four global BA runs, so it exercises the budget path once, not on the heavy iteration 0 of 03-04.
- `check_all`: 933 tests, 0 failed (one vocabulary test skipped as before); CLAUDE.md's count of 910 is out of date.

## Known Stubs

None. This plan changed a default, a test and documentation.

## Threat Flags

None.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- GBA-01's two decisions are applied: bounded (30 s default, user-chosen) and its memory side decided (baseline, not a limit). GBA-01 is also declared by plans 03-14 and 03-15, so REQUIREMENTS.md keeps it open until they finish (shared-ID gate, #2388); the executor did not mark it complete.
- Plan 03-14 carries the memory bar (baseline plus about 10 %: mono about 2.59 GB, stereo about 3.21 GB) and derives `AtlasOptions::max_old_maps` from the measured memory per kept map; its acceptance runs check ATE against the Phase 2 bars with the 30 s default (T-03-11, T-03-15).
- Phase 5 owns R1, R2, R3 (open TODO items).

## Self-Check: PASSED

- `libs/slam/include/voyahslam/global_ba/global_ba.h`, `libs/slam/tests/global_ba/global_ba_test.cpp`, `docs/DESIGN.md`, `docs/TODO.md` exist and carry the changes (grep checks of the plan's verify: "Default global BA time budget" and "Memory reductions decided (D-08)" in DESIGN; three "Phase 5 (Android memory)" items in TODO; the `budget_stereo` awk check passed).
- Commits `18b7c8a` and `94bbc40` are on `feat/phase3-gba-atlas`.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-11-24*
