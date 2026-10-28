---
phase: 02-loop-closing-false-positive-rejection
plan: 06
subsystem: loop-closing
tags: [loop-closing, drift-consistency, sim3, look-alike-rejection, loop-closer, tracer]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-04: LoopCloser consumes LoopRejected and remembers rejected regions; plan 02-05: merge verification (the verify-before-publish half of D-01)"
provides:
  - "loop_closing::DriftBounds, PathMeasure, DriftResidual, DriftRejection; MeasurePath<FE>, MeasureDrift, ExceedsDrift"
  - "LoopCloserOptions::monocular_drift / binocular_drift (every field +infinity: measure only until plan 02-10, D-13)"
  - "CommonRegionStats::drift_rejections, CommonRegion::drift; LoopCloser::LogDriftRejections ('Drift gate: ...' debug lines, residual in the 'shares a ... region' line)"
  - "The drift gate at the three loop-only sites: candidate (VerifyCandidates, before the normal gate), covisible confirmation, later-query refinement (RefineCommonRegion)"
affects: [02-07, 02-09, 02-10, 02-13]

actuals:
  tokens: 10570
  tasks: 3
  commits: 3
plan_head_before: e09b574e9a9285794cc362e57f452b2b1ee7a481
plan_head_after: e1b3df220f0a26edc95d3fa872b1f171406c0953

tech-stack:
  added: []
  patterns:
    - "One total rotation angle, translation and |log scale| residual E = M^-1 o S against the map's own relative pose, bounded by floor + rate x Frame-order path; one code path for mono and stereo, only the option struct differs"
    - "Gates are measured everywhere and rejecting nowhere until the bounds are finite (infinite defaults), so the dry run can log every candidate's residual"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/loop_closing/common_region.h
    - libs/slam/src/loop_closing/common_region.cpp
    - libs/slam/include/voyahslam/loop_closing/loop_closer.h
    - libs/slam/src/loop_closing/loop_closer.cpp
    - libs/slam/tests/loop_closing/loop_closer_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-10/D-12: residual E = M^-1 o S_query_match; rotation = acos((trace(E.R)-1)/2) clamped, translation ||E.t||, |log E.scale|; rejected when any component is strictly above floor + rate x path; a non-finite component always fails (T-02-15)"
  - "D-11: path = sum of camera-centre distances of consecutive surviving Frames by FrameId (MeasurePath walks the id range through replica.keyframe, no new accessor)"
  - "D-03: the gate runs on candidates, covisible confirmations and later-query refinements, loops only; merges are not drift-gated"
  - "D-04: max_normal_disagreement stays 0.5; gate order per loop candidate is ORB-SLAM3 gates, drift, normals (add alongside; normal-gate removal deferred to a later phase on corridor1 numbers)"
  - "An infinite rate over an empty path adds nothing (inf x 0 would be NaN): the bound of a zero-length path is its floor"

patterns-established:
  - "A covisible neighbour's Sim3 is the query's moved by their relative pose in the map, so its residual equals the candidate's; the confirmation site differs only by the path, and tests probe it with a bound the candidate just meets at its own path"

requirements-completed: [LOOP-04]

coverage:
  - id: D1
    description: "A displaced same-heading look-alike (region A moved 40 m, every image a true revisit) is published at L3 with infinite bounds, and with the scene bounds never collects a confirmation or holds the pending slot (drift rejection translation >= 30 for every L0..L4, seeds 1..5, mono and stereo)"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserTest.DisplacedLookAlikeRejectedByDrift"
        status: pass
    human_judgment: false
  - id: D2
    description: "LOOP-04 anchor: an opposite-facing region (map 180 deg apart, Sim3 about 0 deg) is rejected by the rotation bound (>= 170 deg) with the normal gate off"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserTest.OppositeFacingRegionRejectedByDrift"
        status: pass
    human_judgment: false
  - id: D3
    description: "The gate runs at all three sites: later-query refinement and covisible confirmations reject with their own DriftRejection"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserTest.RefinementRejectedByDrift, LoopCloserTest.ConfirmationsAreDriftGated"
        status: pass
    human_judgment: false
  - id: D4
    description: "Scale bound (mono), inclusive bound edges, fail-closed non-finite residuals, residual of a known drift, zero residual at identity, path by Frame order incl. single-Frame range and a culled Frame"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserTest.ScaleJumpRejectedByDrift, LoopCloserDriftTest.{ResidualOfKnownDrift,IdentityResidualIsZero,BoundIsInclusive,PathFollowsFrameOrder}"
        status: pass
    human_judgment: false
  - id: D5
    description: "Merges are not drift-gated (rotated worlds, bounds finite and all zero): still published, no drift rejection in the merge stats; default options unchanged (infinite bounds, max_normal_disagreement 0.5)"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserMergeTest.MergeIsNotDriftGated, LoopCloserOptionsTest.OrbSlam3Defaults"
        status: pass
    human_judgment: false
  - id: D6
    description: "Whole suite green and ThreadSanitizer clean"
    requirement: LOOP-04
    verification:
      - kind: integration
        ref: "check_all: 894 tests, 0 failed (1 skipped: VocabularyEquivalenceTest); cmake-build-tsan voyah_slam_tests LoopCloser*:Mapper* 158 passed, voyah_integration_tests *ClosesLoop:*MergesMaps 4 passed, 0 'WARNING: ThreadSanitizer'"
        status: pass
    human_judgment: false
  - id: D7
    description: "The numeric bounds that separate corridor1's look-alikes from its true loops (and so whether the real 2262 to 1587 case and the 0.15-0.69 ratio look-alikes are caught) are not measured here"
    requirement: LOOP-04
    verification: []
    human_judgment: true
    rationale: "The defaults stay infinite; plans 02-09 (dry run on the uncorrected map) and 02-10 (measured defaults) decide them from corridor1 numbers. The synthetic scene only shows the mechanism."

duration: 65min
completed: 2026-10-28
status: complete
---

# Phase 2 Plan 6: Drift-Consistency Gate Summary

**A loop candidate's Sim3 is compared with the map's own relative pose of the two Frames and rejected when its rotation angle, translation or |log scale| residual exceeds floor + rate x the Frame-order path length, at the candidate, covisible-confirmation and later-query-refinement sites (loops only); the bounds are infinite until plan 02-10, so by default it measures and logs without rejecting.**

## Accomplishments

- `MeasureDrift`: `E = M^-1 o S_query_match` with `M = T_cw(query) T_cw(match)^-1`; rotation `acos` of the clamped `(trace - 1) / 2`, translation `||E.t||`, `|log E.scale|`, plus the map's and the Sim3's claimed distance for the log. `ExceedsDrift`: strictly above `floor + rate x path`, a residual at its bound passes, a non-finite component fails closed whatever the bounds, and an infinite rate over a zero-length path adds nothing (inf x 0 is NaN).
- `MeasurePath`: sum, median spacing and count over the surviving Frames from `min(from,to)` to `max(from,to)`; a culled Frame is skipped, a one-Frame range has length 0. O(id range x log n); no new replica accessor.
- `LoopCloserOptions::monocular_drift` / `binocular_drift` (`DriftBounds`), chosen by `FixesScale(query)`; all fields `+infinity`. `CommonRegionStats::drift_rejections` (evaluation order), `CommonRegion::drift`; `LoopCloser::LogDriftRejections` and the winner's residual in the debug log.
- The gate at the three sites, before the normal gate at each; a rejected candidate does `continue` so the next candidate can still win. Merges skip every drift site (map ids differ). `max_normal_disagreement` and the normal gate are untouched (D-04).
- New scene `Revisit::Displaced` (region A and the true return poses moved `kLookAlikeShift` = 40 m along x), helpers `WithoutDriftGate()`, `DriftGateOptions()` (rotation 0.1 rad + 0.001/m, translation 1 m + 0.02/m, scale 0.15 + 0.001/m: synthetic-scene values, not defaults). Ten new tests: `LoopCloserDriftTest` x4, `LoopCloserTest` x5, `LoopCloserMergeTest` x1; `OrbSlam3Defaults` now pins the infinite bounds.
- DESIGN ("Detection (LoopCloser)" paragraph, three dated section 8 rows citing D-03, D-04, D-10, D-11, D-12) and TODO (drift item marked implemented; normal-gate removal added as a deferred item).

## Numbers

Displaced look-alike, seed 1, query L0, candidate in the start Frames (drift gate rejection, scene bounds):

| Mode | translation residual | rotation | path | Frames |
|---|---|---|---|---|
| mono | 44.39 | 3.97 deg | 156.39 | 12 |
| stereo | 40.38 | 3.97 deg | 160.41 | 12 |

(the 40 m shift, scaled by the 10 % mono drift and perturbed by the 4 deg drift rotation). The path is about 156-160 m rather than the roughly 200 m of the plan text: the id-range walk from E0 (id 0) to L0 (id 12) covers the start, middle and one return Frame.

Opposite-facing region: every drift rejection has rotation >= 170 deg in all 10 seed/mode runs (the bound in the test is 0.1 rad + 0.001 rad/m x path, about 17 deg). Scale jump: MonoDrift's 10 % scale gives `log_scale` within 0.03 of `log 1.1` = 0.095; floor 0.05 rejects every L0..L4, floor 0.2 publishes at L3.

## RED steps

- Task 1: compile-level RED first (`$LOGS/02-06-red.log`: `'DriftBounds' does not name a type`, `'struct LoopCloserOptions' has no member named 'monocular_drift'`, `'PathMeasure' was not declared`, ...). Then, with the types, `MeasureDrift` and `ExceedsDrift` in place but the gate not yet wired into `VerifyCandidates`, the behavioural RED (appended to the same log): `LoopCloserTest.DisplacedLookAlikeRejectedByDrift` failed for every seed and mode, `Value of: stats.drift_rejections.empty() Actual: true Expected: false` with `Loop detected: Frame 15 with Frame 2` in the log; the two `LoopCloserDriftTest` residual tests passed.
- Task 2: all seven tests written first (`$LOGS/02-06-t2-red.log`). Only the two tests that exercise the sites not yet gated failed: `RefinementRejectedByDrift` (`drift` not filled, no rejection) and `ConfirmationsAreDriftGated` (`gated.region->num_coincidences` 3 against 0, `drift_rejections.size()` 0 against 3). The other five passed already (the candidate site covers the opposite-facing, scale-jump and displaced scenes; the edge tests need no wiring), which is expected, not a vacuous pass.

## Deviations from Plan

### Auto-fixed / adapted

**1. [Rule 3 - Blocking] `ConfirmationsAreDriftGated` could not follow either branch of the plan's recipe**
- **Found during:** Task 2
- **Issue:** The plan asks for a translation bound between the candidate's residual and its confirmations' residuals, or, if they coincide, a drift rejection per confirmation "at bounds of 0". A neighbour's Sim3 is the query's moved by their relative map pose, so `E_n = M_n^-1 S_n = M_q^-1 S_q = E_q`: the residuals coincide (to 1e-6 for translation, rotation and log scale, all seeds), and bounds of 0 reject the candidate before any confirmation is reached.
- **Fix:** The test asserts the coincidence and then exploits the one thing that does differ, the path: a neighbour is an earlier Frame, so its path from the match is shorter. With `translation_floor` 0 and `translation_rate = r_candidate (1 + 1e-4) / path_candidate` the candidate passes and every confirming neighbour misses its own, shorter, bound; the test asserts `num_coincidences` 0, one rejection per confirmation with the neighbour as `frame`, and the path shorter than the candidate's.
- **Files modified:** libs/slam/tests/loop_closing/loop_closer_test.cpp
- **Commit:** 7be9436

**2. [Rule 2 - Missing critical] Pinned the new defaults and the merge case in existing tests**
- `LoopCloserOptionsTest.OrbSlam3Defaults` now asserts every `DriftBounds` field is `+infinity` (the plan said every field is infinite until 02-10, but only the pre-existing tests would have shown a change); `ExpectMergeAtThirdConfirmation` took an options parameter (default unchanged) and asserts no drift rejection in the merge stats at R0 for every merge test.
- **Commit:** ec8c3ea, 7be9436

**Total deviations:** 2 (1 blocking-test adaptation, 1 added assertions). **Impact:** none on production code; the confirmation site is covered by a path-based probe instead of a residual-based one, and the finding that the neighbour residual equals the candidate's is recorded here and in DESIGN.

## Auth gates

None.

## Known Stubs

None. The infinite default bounds are intentional (measure only, D-13); plan 02-10 sets them.

## Threat Flags

None. No new endpoint, auth path or file access; T-02-14 (id-range walk cost: a few thousand `keyframe()` lookups per call, per-query time is reported by `QueryStats` and watched in the plan 02-09 runs) and T-02-15 (non-finite residuals fail closed, covered by `BoundIsInclusive`) are mitigated as planned.

## Task Commits

1. Task 1 (tracer): `ec8c3ea` feat(02-06): drift-consistency gate at the candidate site (LOOP-04)
2. Task 2: `7be9436` feat(02-06): drift gate at confirmations and refinements; anchors and edges (D-03)
3. Task 3: `e1b3df2` docs(02-06): drift-consistency check

Tracer feedback gate (auto mode off, `end-of-phase`, automated-only verify): the tracer's verify (`LoopCloserDriftTest.*`, `LoopCloserTest.*`, `LoopCloserMergeTest.*`) was re-run after the commit: 39 tests passed, then 46 after Task 2. Tracer verified end-to-end, expansion proceeded.

## Verification

- `LoopCloser*Drift*:LoopCloserTest.*LookAlike*`: 11 passed (the plan wanted at least 9); `LoopCloser*`: 46 passed.
- `check`: 853 passed. `check_all`: 894 tests, 0 failed (one skipped vocabulary-equivalence test). No flaky test was hit this run.
- ThreadSanitizer (`cmake-build-tsan`, no other job running): `voyah_slam_tests --gtest_filter='LoopCloser*:Mapper*:-*DeathTest*'` 158 passed (447 s), `voyah_integration_tests SlamTest.*ClosesLoop:SlamTest.*MergesMaps` 4 passed (398 s), zero `WARNING: ThreadSanitizer`. The plan asked for at least 25 minutes of TSan; the two runs plus the TSan rebuild took about 23 minutes of wall time here (the run time of the requested filters, nothing was cut).
- Acceptance greps: `drift_rejections.push_back` (line 446) precedes the first `CompareNormals(` call in `VerifyCandidates` (line 450); `ExceedsDrift(` appears 4 times in `common_region.cpp`; `max_normal_disagreement = 0.5` is unchanged.

## Self-Check: PASSED

- Created/modified files exist: all seven `files_modified` entries present.
- Commits `ec8c3ea`, `7be9436`, `e1b3df2` are on `feat/phase2-loop-rejection`.
