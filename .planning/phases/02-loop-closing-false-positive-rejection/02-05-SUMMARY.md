---
phase: 02-loop-closing-false-positive-rejection
plan: 05
subsystem: mapping
tags: [merge, verify-before-publish, work-copy, dry-run, loop-rejected, mapper, fail-closed]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-03: WorkingCopy, MeasureOutliers, PublishRejection, max_outlier_share; plan 02-04: LoopCloser consumes LoopRejected"
provides:
  - "Mapper::MergeWorkingCopy: a merge runs on copies of the absorbed and the target map; live maps, active map, current_map_id() change only on accept"
  - "WeldWindows returns its own CorrectionCheck (outlier share counted before it removes its outliers); one Mapper::Verdict rule and bar for loops and merges (D-09)"
  - "LoopCorrectionOptions::min_verification_observations (TooFewObservations, D-20), dry_run (measurement mode), max_recent_rejections (Mapper-side guard)"
  - "Merge rejected: / Merge dry run: / Loop dry run: info lines; Map N merged into map M: extended with the shares, observation count and copy time (D-18)"
affects: [02-06, 02-08, 02-09, 02-10, 02-12]

actuals:
  tokens: 15400
  tasks: 3
  commits: 3
plan_head_before: f3e00c8f432588c14b9325d3d411d10fc036f352
plan_head_after: 8e6aecea8d7ac2ca74408ddc3a965ff369438858

tech-stack:
  added: []
  patterns:
    - "Copy-and-swap over two maps: RAII MergeWorkingCopy redirects active_ / active_state_ to the target copy, Commit() is the only place that touches maps_, active_ and current_map_id_"
    - "One verdict function shared by loops and merges; the dry run and the recently-rejected guard sit around it, not inside it"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/mapping/mapper.h
    - libs/slam/src/mapping/mapper_merge.cpp
    - libs/slam/src/mapping/mapper_loop.cpp
    - libs/slam/src/mapping/mapper_internal.h
    - libs/slam/tests/mapping/mapper_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md
    - .planning/phases/02-loop-closing-false-positive-rejection/deferred-items.md

key-decisions:
  - "D-09: merges are verified on copies of both maps; the gated value is the weld's own outlier share before it removes its outliers (provisional until plan 02-09 decides RESEARCH Open Question 4 from numbers)"
  - "D-20 (second half): verdict order is not evaluated, too few observations, share above the bar; the minimum defaults to 0"
  - "Dry run discards are counted in num_corrections_rejected() and remembered by the recently-rejected guard, so a dry run measures each place pair once"
  - "Dry-run and rejection log lines are separate texts ('Loop dry run:' vs 'Loop rejected:') so tools/corridor1_runs.sh keeps counting only real rejections"

patterns-established:
  - "A rejected merge publishes exactly one LoopRejected (kind Merge, Event::map_id the absorbed map) and restores num_transactions_built()"

requirements-completed: []

coverage:
  - id: D1
    description: "A merge whose weld has outliers above the bar leaves both live maps (full digests), the active map, current_map_id(), num_merges(), num_keyframes(), num_map_points() and num_transactions_built() unchanged, publishes one LoopRejected (Merge, absorbed map) and no MapTransaction; map 2 keeps mapping at epoch 0"
    requirement: MERGE-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperMergeRejectTest.RejectedMergeKeepsBothMaps"
        status: pass
    human_judgment: false
  - id: D2
    description: "A loop or merge whose windows hold fewer observations than min_verification_observations is dropped as TooFewObservations, maps unchanged"
    requirement: MERGE-01
    verification:
      - kind: unit
        ref: "mapper_test.cpp#MapperLoopFewObservationsTest.RejectsTooFewObservations, MapperMergeFewObservationsTest.RejectsTooFewObservations"
        status: pass
    human_judgment: false
  - id: D3
    description: "Dry run: a loop and a merge are attempted, measured (finite shares, observations > 0) and discarded as DryRun with no MapTransaction and the maps unchanged; the repeat of a dry-run place pair is ignored"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "mapper_test.cpp#MapperLoopDryRunTest.DryRunMeasuresAndDiscards, MapperMergeDryRunTest.DryRunMeasuresAndDiscards"
        status: pass
    human_judgment: false
  - id: D4
    description: "A queued repeat of a rejected place pair (the same query, or a covisible one) is ignored before any copy; with max_recent_rejections 0 it is attempted again"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "mapper_test.cpp#MapperLoopRetryTest.RecentlyRejectedLoopIsNotRetried, MapperLoopRetryDisabledTest.GuardOffAttemptsAgain"
        status: pass
    human_judgment: false
  - id: D5
    description: "At the defaults (bar 1.0, minimum 0, dry run off) every existing merge, loop, global-BA test and SlamTest.*MergesMaps / *ClosesLoop passes; ThreadSanitizer clean; check_all green"
    requirement: MERGE-01
    verification:
      - kind: integration
        ref: "check_all: 884 tests, 0 failed; Debug SlamTest.{Mono,Stereo}MergesMaps, *ClosesLoop, LostMapsDiscardedWithoutLoopClosing pass"
        status: pass
      - kind: other
        ref: "cmake-build-tsan: voyah_slam_tests Mapper*:LoopCloser* 148 passed, voyah_integration_tests *ClosesLoop:*MergesMaps 4 passed, 0 'WARNING: ThreadSanitizer'"
        status: pass
    human_judgment: false
  - id: D6
    description: "Whether the weld's own outlier share separates a real false merge from a true one on corridor1, and which bar and minimum observation count to set, is not measured by this plan"
    requirement: MERGE-01
    verification: []
    human_judgment: true
    rationale: "Needs the corridor1 dry run and the --drop_frames merge smoke of plans 02-09 / 02-10 / 02-12; the synthetic scene only shows the mechanism"

duration: 65min
completed: 2026-10-28
status: complete
---

# Phase 2 Plan 5: Merge Verification, Dry Run and Recently-Rejected Guard Summary

**A merge now runs on copies of both maps and is dropped before anything is published when the weld's own outlier share is above the loops' bar; thin windows fail closed, a dry-run mode measures and discards every correction, and the Mapper ignores queued repeats of a rejected place pair before paying for a copy.**

## Accomplishments

- `Mapper::MergeWorkingCopy`: copies the absorbed (active) map and the target, `SwitchToTarget()` makes the target copy the active map after `AbsorbMap` ran on the copies, `Commit()` is the only place that moves the copy into the target, erases the absorbed map, sets `active_` and stores `current_map_id_`. Leaving the scope without it restores `active_` / `active_state_` (every exit path).
- `WeldWindows` returns a `CorrectionCheck`: observations of the weld problem, outliers as `inlier == false` counted before any is removed, evaluated only if the BA ran and succeeded. `OnMergeDetected` also measures the share before the merge (each window's health), pre-weld and post-weld, logs all four and gates on the weld's own.
- `Mapper::Verdict` is the one rule for loops and merges: not evaluated -> `EvaluationFailed`, fewer observations than `min_verification_observations` -> `TooFewObservations`, share above `max_outlier_share` -> `OutlierShare` (equal accepted).
- `dry_run`: a loop or merge that passes the guards is attempted on the copy, measured, discarded with `LoopRejected` reason `DryRun`, logged as `Loop dry run:` / `Merge dry run:` with the verdict it would have had. `max_recent_rejections` (64, 0 disables): `RecentlyRejected` after the cheap guards and before any copy; `RememberRejection` for every drop and dry-run discard.
- Six new fixtures plus the extended `MapperLoopRejectTest` (sets `max_recent_rejections = 0`): `MapperMergeRejectTest`, `MapperLoopFewObservationsTest`, `MapperMergeFewObservationsTest`, `MapperLoopDryRunTest`, `MapperMergeDryRunTest`, `MapperLoopRetryTest` and `MapperLoopRetryDisabledTest`.
- DESIGN ("Verify before publish" extended with merges, thin windows, dry run, guard; four dated section 8 rows citing D-09 and D-20) and TODO updated.

## Synthetic-scene numbers for the plan 02-09 review (RESEARCH Open Question 4)

Merge scene (4 + 10 Frames windows, 7000 observations in the weld problem), shares for the three measured points:

| Merge | before | pre-weld | weld (gated) | post-weld |
|---|---|---|---|---|
| true pairs, 1 deg / 4 cm similarity error | 0.0411 | 0.2839 | **0.0000** | 0.0000 |
| every 10th pair matched to a wrong point | 0.0411 | 0.2839 | **0.0286** | 0.0000 |
| every 5th / 3rd / 20th / 50th pair wrong | 0.0411-0.0411 | 0.2839 | 0.0567 / 0.0943 / 0.0143 / 0.0057 | 0.0000 |

Reading: the weld's own share grows with the fraction of wrong pairs, while the share measured after the weld stays 0.0000 (RESEARCH Pitfall 4 confirmed: it under-reports). But the weld also absorbs a wrong similarity: the true pairs with a displaced similarity (tried 0.1 m, nothing larger since a displaced similarity is accepted at bar 0) give weld share 0.0000, so the weld's share separates wrong *pairs* and not a wrong *similarity*. The pre-weld share (0.2839) sees the similarity's error but is the same for the true and the false merge here (it is dominated by the similarity). Neither number is calibrated; the corridor1 dry run decides.

## RED steps

- Task 1: with the old `OnMergeDetected`, `MapperMergeRejectTest.RejectedMergeKeepsBothMaps` failed because the merge was accepted (`$LOGS/02-05-red.log`): `Map 2 merged into map 1: Frame 17 ... epoch 1` followed by `no LoopRejected`.
- Task 2: honest note, as in plan 02-03: I wrote the production code before the RED build and produced `logs/02-05-t2-red.log` by temporarily restoring the four production files from `HEAD` (saved copies put back afterwards): `error: 'struct voyahslam::mapping::LoopCorrectionOptions' has no member named 'max_recent_rejections' / 'min_verification_observations' / 'dry_run'`.

## Task Commits

1. **Task 1 (tracer): verify merges on copies of both maps** - `480764d` (feat). Tracer gate: the plan's `<verify>` filter (35 tests: MapperMergeRejectTest, MapperMergeTest, MapperSmallMergeWindowTest, MapperLoopRejectTest, MapperLoopTest, MapperGlobalBaTest) passed end to end before Task 2 started.
2. **Task 2: thin windows, dry run, guard** - `9d1a042` (feat). The 9 listed tests pass; `check` 843 tests, 0 failed.
3. **Task 3: DESIGN, TODO, integration, ThreadSanitizer, check_all** - `8e6aece` (docs).

## Deviations from Plan

**1. [Test premise] The scene's true merge has weld share 0.0000, so a bar of 0 accepts it**
- **Found during:** Task 1 GREEN. `RejectedMergeKeepsBothMaps` as specified (true merge, bar 0, expects `OutlierShare` with `outlier_share > 0`) still accepted the merge: the weld absorbs the scene's 1 degree / 4 cm error completely (weld share 0.0000; equal to the bar is accepted).
- **Fix:** the rejected merge in the tests is a false one: every tenth point pair of the detection is matched to a wrong point (`WrongMergePairs()`), as a look-alike place would give (weld share 0.0286 > 0). The true merge is used for the FewObservations and DryRun fixtures, where the share does not matter. Production code is exactly the specified gate.
- **Files:** `libs/slam/tests/mapping/mapper_test.cpp`. **Commit:** `480764d`.

**2. [Rule 1 - Test refactor] Shared merge fixture helpers in `MapperMergeVerifyTest`**
- The plan names `MapperMergeRejectTest`, `MapperMergeFewObservationsTest` and `MapperMergeDryRunTest` separately; their state comparison helpers (both maps' digests, active map, counters) live in a common base `MapperMergeVerifyTest`. No behavior difference.

**3. [Rule 2 - Log separation] Dry-run discards log `Loop dry run:` / `Merge dry run:`, not `Loop rejected:`**
- `tools/corridor1_runs.sh` counts the text `Loop rejected:` for its `loops_rejected` column; a dry run should not look like a real rejection there. `num_corrections_rejected()` still counts the discards (documented in the option's comment).

**4. [Plan wording] First task's test list**
- `MapperMergeRejectTest`'s single test checks `ExpectMapTwoKeepsMapping` via `PublishReturnFrameTracked` (epoch 0, a Frame is created in map 2), mirroring the existing loop test.

**Total deviations:** 1 test-premise change, 1 refactor, 1 log-text choice, 1 note. **Impact:** none on the production behavior the plan specified.

## Issues Encountered

- **Pre-existing latent `BundleAdjust` assertion (deferred, not fixed).** A merge whose point pairs are all wrong made the weld abort with the g2o assert `_sizePoses > 0` in Debug (the plain stage keeps only edges of fixed Frames; Release is undefined). Reproduced with a throwaway test (not committed). It predates this plan and lives in `libs/algs`, outside this plan's files, so it is recorded in `deferred-items.md` and `docs/TODO.md` with a fix idea (`run_pass` returns false when no level-0 edge touches a free pose, so the weld reports "BA failed" and the merge is dropped as `EvaluationFailed`). A real false merge with grossly wrong pairs can reach it; worth fixing before the corridor1 merge smoke of plan 02-12.
- No flaky test failures in this plan's `check`, `check_all` (884 tests) or TSan runs; `SlamTest.StereoRelocalizesAfterBlackout` did not fail.

## Open question for the plan 02-09 user review (carried from plan 02-04)

Should a failed-evaluation (`EvaluationFailed`) or too-few-observations (`TooFewObservations`) rejection be **remembered (suppressed)** or **retried later**? Today the LoopCloser remembers them like `OutlierShare` rejections (only `DryRun` is ignored, as plan 02-04 said), and this plan's Mapper-side guard remembers every rejection and dry-run discard alike. Both kinds say "could not judge", not "judged wrong", and a retry after the map grew might find enough observations; silencing the region could cost a true return. I did not change the LoopCloser. It is recorded in `docs/TODO.md`.

## Known Stubs

None.

## Threat Flags

None beyond the plan's register. T-02-10 (a rejected merge erasing/switching maps): mitigated and tested (`maps_.erase` and `current_map_id_` only in `MergeWorkingCopy::Commit`; `MapperMergeRejectTest` compares both digests, the active map and the counters). T-02-11 (transient memory of two copies): copies only after the cheap guards and the recently-rejected guard; peak RSS on the real merge runs is still to be recorded by plans 02-09 / 02-12. T-02-12 (queued events forcing copies): mitigated and tested (`MapperLoopRetryTest`). T-02-13 (dry run left on): accepted, off by default. T-02-SC: no package added.

## Self-Check: PASSED

- Commits `480764d`, `9d1a042`, `8e6aece` are ancestors of HEAD on `feat/phase2-loop-rejection`; `git rev-list --count` from the ledger base gives 3.
- `grep -n 'Verdict(' libs/slam/src/mapping/mapper_loop.cpp libs/slam/src/mapping/mapper_merge.cpp` prints lines in both; `WeldWindows` returns `CorrectionCheck`; in `OnMergeDetected` the only `maps_.erase` is in `MergeWorkingCopy::Commit()`, called after the verdict.
- DESIGN has the rows "Merges share the loop check and bar" and "Dry-run measurement mode"; the Debug integration filter, TSan (0 warnings) and `check_all` (884 tests, 0 failed) pass.
