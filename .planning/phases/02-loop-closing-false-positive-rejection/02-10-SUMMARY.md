---
phase: 02-loop-closing-false-positive-rejection
plan: 10
subsystem: loop-closing
tags: [loop-closing, defaults, drift-gate, outlier-share, retry, g2o, bundle-adjustment]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-09: the measured separation and the user's decisions for the defaults; plans 02-03..02-08: the gates, the verification and the dry run"
provides:
  - "LoopCloserOptions::{monocular,binocular}_drift defaults (corridor1 numbers in the comments) and LoopCorrectionOptions::{max_outlier_share 0.13, min_verification_observations 2000}"
  - "TooFewObservations rejections retried (Mapper guard and LoopCloser), EvaluationFailed still remembered"
  - "BundleAdjust returns failure instead of aborting when no active edge touches a free pose"
  - "DESIGN decisions log, diagnosis document ('Defaults adopted') and TODO updated in the same change"
affects: [02-11, 02-12, 02-13]

actuals:
  tokens: 60000
  tasks: 3
  commits: 4
plan_head_before: 184d6d6c7a31fb8a93782a21149c94241f62ff73
plan_head_after: 18935ca25282099f99948a12fb5dc587ab69c51a

tech-stack:
  added: []
  patterns:
    - "Tests that need a gate off say so explicitly (WithoutDriftGate sets infinite bounds, WithoutNormalAndDriftGates) because the option defaults are now the measured bounds"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/loop_closing/common_region.h
    - libs/slam/include/voyahslam/loop_closing/loop_closer.h
    - libs/slam/include/voyahslam/mapping/mapper.h
    - libs/slam/src/loop_closing/loop_closer.cpp
    - libs/slam/src/mapping/mapper_loop.cpp
    - libs/slam/src/mapping/mapper_merge.cpp
    - libs/algs/src/optimization/bundle_adjustment.cpp
    - libs/algs/tests/optimization/bundle_adjustment_test.cpp
    - libs/slam/tests/loop_closing/loop_closer_test.cpp
    - libs/slam/tests/mapping/mapper_test.cpp
    - libs/slam/tests/integration/slam_test.cpp
    - docs/DESIGN.md
    - docs/loop-closing-diagnosis.md
    - docs/TODO.md

key-decisions:
  - "Drift defaults, both modes: translation floor 0 + rate 0.05 of the path; rotation flat 5 deg; |log scale| flat, mono 0.5 (user amendment 2026-11-03, was 0.25), stereo 0.05"
  - "max_outlier_share 0.13 for loops and merges (merges gate the weld share, as built); min_verification_observations 2000; work copy kept"
  - "TooFewObservations is retried; EvaluationFailed is remembered"
  - "No spacing-unit floor (Open Question 3) and no merge-share code change (Open Question 4): values only"

requirements-completed: []

coverage:
  - id: D1
    description: "Drift and verification defaults set as decided (mono scale 0.5) and pinned"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "LoopCloserOptionsTest.OrbSlam3Defaults; MapperOptionsTest.LoopVerificationDefaults"
        status: pass
    human_judgment: false
  - id: D2
    description: "Synthetic displaced look-alike (40 m over about 200 m) and opposite-facing region rejected by the defaults alone, mono and stereo, seeds 1-5"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "LoopCloserTest.DefaultsRejectDisplacedLookAlike; LoopCloserTest.DefaultsRejectOppositeRegionByDrift"
        status: pass
    human_judgment: false
  - id: D3
    description: "TooFewObservations retried (LoopCloser and Mapper, loop and merge), EvaluationFailed still remembered"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "LoopCloserTest.TooFewObservationsRejectionIsRetried; EvaluationFailedRegionIsNotPublishedAgain; MapperLoopFewObservationsTest.TooFewObservationsIsRetried; MapperMergeFewObservationsTest.TooFewObservationsIsRetried"
        status: pass
    human_judgment: false
  - id: D4
    description: "BundleAdjust no longer aborts when no active edge touches a free pose"
    requirement: MERGE-01
    verification:
      - kind: unit
        ref: "BundleAdjustTest.AllPairsWrongOfTheFreeKeyframeFailsInsteadOfAborting; AllKeyframesFixedFailsWhenOptimizing"
        status: pass
    human_judgment: false
  - id: D5
    description: "Synthetic true loops and merges still close at the defaults"
    requirement: LOOP-01
    verification:
      - kind: integration
        ref: "SlamTest.{Mono,Stereo}ClosesLoop, MonoGlobalBaRefinesLoop, {Mono,Stereo}MergesMaps pass; SlamTest.StereoGlobalBaRefinesLoop FAILS (seed 3)"
        status: fail
    human_judgment: true
    rationale: "One synthetic true loop is dropped by the corridor1 share bar; a user decision on the bar or the scene is needed (below)."

duration: "about 3 h wall, including three detached full-suite runs and the ThreadSanitizer build and run"
completed: 2026-11-03
status: complete
---

# Phase 2 Plan 10: Measured Defaults, Retry of Thin Windows and the g2o Guard Summary

**The drift gate (translation 0.05 of the path, rotation 5 deg, scale 0.5 mono / 0.05 stereo), the outlier-share bar 0.13 and the observation minimum 2000 are now the defaults for every user who enables loop closing; thin-window rejections are retried and `BundleAdjust` fails cleanly instead of aborting. One synthetic true loop is dropped by the 0.13 bar, so `SlamTest.StereoGlobalBaRefinesLoop` fails and needs your decision.**

## Result needing a decision (read first)

- **`SlamTest.StereoGlobalBaRefinesLoop` fails at the defaults, repeatably under `check_all` (2 of 2 runs); `check_all` is therefore not green.** In synthetic stereo seed 3 the true loop (Frame 18 with Frame 0) is rejected by the 0.13 bar: share after the correction 0.1391 and 0.1714 (before 0.0000 to 0.0040) of 1265 to 1266 observations. The next loop (Frame 20 or 21 with Frame 5) is corrected, which keeps `StereoClosesLoop` and `StereoMergesMaps` green, but too late for the global BA this test needs (`global_ba_runs_started` 0 vs 1, then `points_rms` and `end_error` follow). Run alone the test passed once (that loop's share varies between runs and was below 0.13 once). Seeds 1 and 2 are corrected with shares 0.02 to 0.09.
- Per the plan (LOOP-04 prohibition) I did **not** raise the bar, change the scene or override the bar in the test. This is the thin mono share margin (1.19x) of the diagnosis showing up on synthetic data. Options: (a) raise `max_outlier_share` (corridor1 smallest false share: mono 0.1679, stereo 0.4505, so about 0.16 still stops every measured stereo look-alike but not the mono one at 0.1679); (b) a test-side bar for this scene; (c) keep the bar and move the test to a scene whose true loop is below it. Recorded in `deferred-items.md`.

## Accomplishments

- **Task 1 (tracer).** RED first (`LoopCloserTest.DefaultsRejectDisplacedLookAlike` and `DefaultsRejectOppositeRegionByDrift` failed with the infinite bounds; log `02-10-red.log` in the scratchpad). Then `LoopCloserOptions::monocular_drift` / `binocular_drift` set with designated initializers and a comment with the measured margins per component; `max_outlier_share` 0.13 and `min_verification_observations` 2000 with theirs. `enabled` stays false. Both new tests pass for seeds 1 to 5, mono and stereo. Commit `6d0199e`.
- **Task 2.** `OrbSlam3Defaults` pins every `DriftBounds` field of both modes ("ours, measured on corridor1 (D-13), not ORB-SLAM3"); `MapperOptionsTest.LoopVerificationDefaults` pins `max_outlier_share`, `min_verification_observations`, `dry_run` and `max_recent_rejections`. No code change for Open Question 3 (floor 0, rate 0.05: no spacing unit) nor Open Question 4 (the weld share was already the gated value). Included in `6d0199e`.
- **(g) Retry.** Mapper: a `TooFewObservations` rejection (loop and merge) is not passed to `RememberRejection`. LoopCloser: such a rejection is counted and resets the last published epoch but remembers nothing and keeps the pending region; `EvaluationFailed` stays remembered. Four tests; their RED was verified by temporarily restoring the old behaviour (all 3 retry tests failed, `02-10-red-retry.log`). Commit `513ec2d`.
- **(h) g2o crash.** `run_pass` in `BundleAdjust` returns false when no level-0 edge touches a free keyframe. `BundleAdjustTest.AllPairsWrongOfTheFreeKeyframeFailsInsteadOfAborting` reproduces the real case (every observation of the free keyframe a random far-off pair, tight sigma: the robust stage deactivates all its edges) and aborted in g2o before the fix; `AllKeyframesFixedFailsWhenOptimizing` aborted too. Commit `00bac54`. **No Mapper-level test:** a merge with every pair shifted on a far-off similarity was still welded by the BA (not cheap), so the plan's "if cheap" clause was not met.
- **Task 3.** DESIGN (drift-gate and verify-before-publish paragraphs, six decisions-log rows dated 2026-11-03 including the amendment), `docs/loop-closing-diagnosis.md` (amendment in 7.2, 7.3 and 7.5, new "Defaults adopted" section), TODO items ticked. Commit `18935ca`.
- **Verification.** `check`: 869 of 869 passed. `check_all`: one failure, `StereoGlobalBaRefinesLoop` (above), on both runs; `VocabularyEquivalenceTest.MatchesDbow2OnCorridorFrames` skipped as before. ThreadSanitizer (`cmake-build-tsan`, `setarch -R`): `LoopCloser*:Mapper*` 170 passed, `SlamTest.*ClosesLoop:*MergesMaps` 4 passed, 0 `WARNING: ThreadSanitizer`. (The TSan filter, as in the plan, does not include `StereoGlobalBaRefinesLoop`.)

## Defaults set (each equals 02-09-SUMMARY "Decisions for plan 02-10", with the amendment)

| default | value | where |
| --- | --- | --- |
| translation, both modes | floor 0, rate 0.05 | `common_region.h` `monocular_drift` / `binocular_drift` |
| rotation, both modes | floor 5 deg, rate 0 | same |
| `abs(log s)` mono / stereo | 0.5 (amended from 0.25) / 0.05, rate 0 | same |
| `max_outlier_share` | 0.13 (loops and merges) | `mapper.h` |
| `min_verification_observations` | 2000 | `mapper.h` |
| `LoopCloserOptions::enabled` | false (unchanged) | `common_region.h` |

## Deviations from Plan

### Decisions that override the plan text

**1. [User decision] Mono scale guard 0.5, not 0.25.** Amendment of 2026-11-03 after the third mono run (largest true `abs(log s)` 0.194: 1.29x at 0.25, 2.6x at 0.5). Recorded in the DESIGN decisions log and in diagnosis 7.2, 7.3 and 7.5.

**2. [User decision] Option (c), no spacing floor.** The plan's Task 2 allowed a `floor_in_spacings` field; the user chose floor 0 with a 0.05 rate, so no `DriftBounds` field, no `ExceedsDrift` change and no `SpacingFloorScalesWithTheMap` test.

**3. [User decision] Merge share unchanged.** The weld share was already the gated value; no code change.

**4. [User decisions g and h, outside the plan's files_modified]** Retry of `TooFewObservations` (`loop_closer.cpp`, `mapper_loop.cpp`, `mapper_merge.cpp`) and the `BundleAdjust` guard (`libs/algs`).

### Auto-fixed Issues

**5. [Rule 3 - Blocking] Existing tests assumed infinite bounds as the default.** `WithoutDriftGate()` returned `EnabledOptions()`; it now sets infinite bounds explicitly, `WithoutNormalGate()` keeps the drift defaults (as the new test needs) and the tests that expected a loop without the normal gate use the new `WithoutNormalAndDriftGates()`. `OppositeFacingRegionRejectedByNormals` and `RefinementRejectedByNormals` now run the normal gate alone (`WithoutDriftGate()`), since the drift defaults would reject the candidate first. No scene was changed.

**6. [Rule 3 - Blocking, reported] Integration loop and merge runs set `min_verification_observations` to 0.** The synthetic scenes (700 points) give loop windows of 1265 to 2073 observations, below the corridor1 minimum 2000, so with the default every synthetic loop was dropped as `TooFewObservations` (`StereoClosesLoop`, `StereoGlobalBaRefinesLoop`, `MonoMergesMaps` failed). The override is test-side in `RunLoop` / `RunMerge` (`WithoutObservationMinimum`), documented there; the minimum is pinned by the options test and the `*FewObservationsTest`s. This is a judgement call about test scale rather than a scene change; if you read it as the plan's "do not adjust a synthetic scene" prohibition, say so. The share bar and the drift defaults are NOT overridden.

## Auth gates

None.

## Known Stubs

None.

## Threat Flags

None. T-02-23 (defaults reject true returns): synthetic true loops at the defaults close except as described above; the corridor1 start-room check is plan 02-12. T-02-24 (defaults let a look-alike through): the displaced look-alike and the opposite-facing region are rejected at the defaults; the verification stays the second gate.

## Post-checkpoint fix-up

User decisions of 2026-11-05 on the one `check_all` failure, `SlamTest.StereoGlobalBaRefinesLoop` (synthetic stereo seed 3: the true loop, Frame 18 with Frame 0, has outlier share 0.139-0.171, so the 0.13 bar rejected it, depending on timing):

1. **Option 1: the synthetic integration runs turn the share bar off.** `WithoutObservationMinimum` in `slam_test.cpp` became `WithoutVerificationBars`: it sets `min_verification_observations` to 0 and `max_outlier_share` to 1.0 (never exceeded; loops and merges share the one bar). Test-side only, no library default changed (0.13 and 2000 stay). Rationale: the bar is calibrated on corridor1 real data, the synthetic scenes are not (true loops reach 0.17), and dedicated unit tests pin the bar and its default.
2. **The existing override `min_verification_observations = 0` is accepted** for the same reason (synthetic windows hold 1265-2073 observations). Deviation 6 above is thereby a user-approved decision; its last sentence ("The share bar ... NOT overridden") no longer holds for the integration runs.

Recorded in the `docs/DESIGN.md` decisions log (2026-11-05). Result: `check_all` 910/910 in 5 of 6 runs; the sixth failed once on `SlamTest.MonoMapGrowsWhileLeavingInitialView` (centre error 0.2501 vs bound 0.249, a test that does not use loop closing; passed 15 of 15 alone), reported to the user as a pre-existing timing-sensitive test, not touched. No requirement was marked complete (acceptance is plan 02-12).

## Self-Check: PASSED

- Commits `00bac54`, `6d0199e`, `513ec2d`, `18935ca` are ancestors of HEAD; `grep` of 'Drift-gate defaults measured on corridor1 (D-13)' in `docs/DESIGN.md` and 'Defaults adopted' in `docs/loop-closing-diagnosis.md` both match; `grep -n 'bool enabled = false'` in `common_region.h` matches.
- The failing `StereoGlobalBaRefinesLoop` is reported above, not hidden; the self-check covers claims about files and commits, not a green suite.
