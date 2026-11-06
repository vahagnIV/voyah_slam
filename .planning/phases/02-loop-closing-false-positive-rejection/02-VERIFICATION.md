---
phase: 02-loop-closing-false-positive-rejection
verified: 2026-11-06T19:30:00Z
status: passed
score: 4/4 must-haves verified
covered_files:
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-01-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-01-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-02-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-02-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-03-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-03-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-04-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-04-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-05-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-05-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-06-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-06-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-07-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-07-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-08-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-08-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-09-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-09-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-10-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-10-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-11-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-11-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-12-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-12-SUMMARY.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-13-PLAN.md"
  - ".planning/phases/02-loop-closing-false-positive-rejection/02-13-SUMMARY.md"
  - "libs/slam/include/voyahslam/loop_closing/common_region.h"
  - "libs/slam/include/voyahslam/mapping/mapper.h"
  - "libs/slam/src/loop_closing/common_region.cpp"
  - "libs/slam/src/mapping/mapper_loop.cpp"
  - "libs/slam/src/mapping/mapper_merge.cpp"
  - "libs/slam/tests/integration/slam_test.cpp"
  - "tools/corridor1_runs.sh"
  - "tools/loop_report.py"
covered_digest: "v3:sha256:cfdcb5683e2820027783d816b6b23a12489a2764e306df5993e422116f287f4d"
behavior_unverified: 0
overrides_applied: 2
overrides:
  - must_have: "the true return to the start room at the end of the run is still corrected (every run, mono and stereo)"
    reason: "Recorded user decision 2026-11-06 (docs/DESIGN.md decisions log, 'User decisions after the Phase 2 acceptance' (3)): complete under the reading 'the start-room return is corrected wherever it is detected'. Stereo never detects it (RANSAC, place recogniser; docs/TODO.md), mono detected it in 4 of 5 runs and corrected every one it detected. Detection is outside Phase 2."
    accepted_by: "user (DESIGN decisions log, 2026-11-06)"
    accepted_at: "2026-11-06T00:00:00Z"
  - must_have: "thin merge integration margins are wider than today (stereo whole-run ratio 1.33-1.40 against the 1.5 bar)"
    reason: "Recorded user decision 2026-11-06 (DESIGN decisions log (1)): the ratio bar stays 1.5x and the D-16 1.25x target is dropped rather than fitted to five seeds. Worst measured ratios are now 1.262 mono / 1.299 stereo (was 1.33-1.40 stereo), a modest widening; map-1 Frame margin widened strongly (24-55 against 10-11)."
    accepted_by: "user (DESIGN decisions log, 2026-11-06)"
    accepted_at: "2026-11-06T00:00:00Z"
---

# Phase 2: Loop-Closing False-Positive Rejection Verification Report

**Phase Goal:** Loop closing and map merging can be enabled on TUM-VI corridor1 without making the result worse, because same-heading look-alike loops and false merges are rejected while true returns are kept.
**Verified:** 2026-11-06
**Status:** passed (two user-accepted deviations carried as overrides; five warnings below)
**Re-verification:** No, initial verification

## Branch and release state

- Branch `feat/phase2-loop-rejection`, HEAD `4c788b7`. `git branch --contains HEAD` lists only this branch. `master` tip is `de6498d` (docs commits only); `git diff master..HEAD -- libs` shows 22 files changed. Nothing merged or pushed: confirmed.
- Version 0.10.0: `CMakeLists.txt:2` and `conanfile.py:21`.
- Library code unchanged since the acceptance revision `4096515`: `git diff 4096515 HEAD -- libs` is empty; only `examples/full_slam/full_slam_common.h` (flag refusal, IN-04), `tools/corridor1_runs.sh` and `tools/loop_report.py` changed, so the run artifacts really test the shipped library code.
- `.planning/ROADMAP.md` still shows the Phase 2 line as `- [ ]` and the 0.9.2/Phase 1 wording; bookkeeping for the orchestrator, not a goal gap.

## Goal Achievement

### Observable Truths (ROADMAP success criteria)

| # | Truth | Status | Evidence |
|---|-------|--------|----------|
| 1 | On corridor1 (Release, `--vocabulary --loop_closing`, full sequence, mono and stereo) the documented same-heading look-alikes and the opposite-facing 2262 to 1587 loop are not corrected; the start-room return is still corrected | VERIFIED for look-alikes; PASSED (override) for start-room | I read `loops.csv` and the reports from `~/data/voyahslam-runs/phase2/{accept,merge}_{mono,stereo}`. Across all 10 runs the detected (published) loops were 3-5 per run; the report's symptom table shows the five look-alikes "corrected: no, published: no" in every run. The 6 rows per run rejected by `Drift` are the look-alike candidates (translation/path 0.16-0.58 vs bound 0.05; rotation 180 degrees for the opposite-facing). Start room: mono corrected in accept 1-3 and merge 1 (4 of 5), missed in merge 2; stereo not detected in any of 5 runs (candidates die at `Ransac`). Override per user decision, see frontmatter. |
| 2 | ATE with loop closing on no worse than off (mono 0.341 / 0.500, stereo 0.098 / 0.138 recorded); no map lost to a false correction | VERIFIED | `summary.tsv`: mono ATE 0.1151 / 0.0928 / 0.1265 / 0.1062 / 0.0569 against re-measured no-loop baselines 0.5845 / 0.4080 / 0.3692; stereo 0.1083 / 0.1082 / 0.1118 / 0.1160 / 0.1110 against baselines 0.1076 / 0.0763 / 0.1336 (worst 0.1336; the D-15 bar). All 10 runs exit 0 with `maps = 1`. Note stereo is not below the baseline mean (0.106 vs 0.111), only below the worst-run bar; the ATE only scores the two mocap rooms (917-1039 matched of ~5900 poses), so it does not measure the middle of the run. `grep "terminate called\|BA failed"` over all 18 `app.log` files: 0 hits. |
| 3 | Merge smoke (`--drop_frames` on corridor1) shows no false merge; thin integration margins widened | VERIFIED; ratio part PASSED (override) | `merge_{mono,stereo}`: 4 applied merges (one per run, `merges` column 3 = one merge's three log lines), reports class all "true" (ref 0.63-0.88 m), one map at the end. Integration margins: `MergeMapperOptions()` lifts map-1 Frames at the loss from 9-11 to 24-55, asserted at `2 * min_frames_to_keep` in `slam_test.cpp`. Ratios: worst 1.262 mono / 1.299 stereo against bar 1.5 (D-16 target 1.25 dropped by the user). |
| 4 | Normal-consistency gate retested after the fix; `SlamTest.{Mono,Stereo}ClosesLoop` / `*MergesMaps` still pass | VERIFIED (with a warning) | All 10 reports: "records rejected by the normal gate: 0; of them true returns: 0" (2026-10-09 smoke: 178 stereo / 70 mono). The gate is still in code (`max_normal_disagreement`, `common_region.h:79`) and unit-tested; it simply never fires in these runs. check_all 910 / 910 on HEAD per 02-13 (not re-run here, see below). |

**Score:** 4/4 truths verified (2 with user-accepted overrides), 0 behavior-unverified.

### Plan must-haves and mechanism truths (behavior-dependent)

| Mechanism | Status | Evidence |
|-----------|--------|----------|
| LOOP-04 drift-consistency gate in LoopCloser, loops only, not merges | VERIFIED | `ExceedsDrift` called at `common_region.cpp:510, 556, 681` (detection, covisible confirmation, refinement); defaults `monocular_drift` / `binocular_drift` in `common_region.h:103-114`, wired through `LoopCloserOptions`. Merges skip it (`MergeIsNotDriftGated`). The ran tests: `voyah_slam_tests --gtest_filter='*Reject*:*Drift*'` ran 36 tests, 36 passed, including `RejectedCorrectionLeavesMapUnchanged`, `DisplacedLookAlikeRejectedByDrift`, `OppositeFacingRegionRejectedByDrift`, `RejectedMergeKeepsBothMaps`, `RecentlyRejectedLoopIsNotRetried`. |
| LOOP-03 verify-before-publish for loops on a work copy | VERIFIED | `mapper_loop.cpp:~115-135, 232-252`: `Verdict()` fails closed on not-evaluated, `TooFewObservations`, `OutlierShare`; on rejection the work copy is dropped, transaction counter rolled back, `PublishRejection` emits `events::LoopRejected` (`mapper_loop.cpp:301-318`). Defaults `max_outlier_share = 0.13`, `min_verification_observations = 2000` at `mapper.h:80, 89`. On real data it was evaluated (accepted corrections show `share 0.011-0.063 (before 0.000-0.006)`). |
| MERGE-01 hypothesis-independent merge check | VERIFIED (with warning) | `mapper_merge.cpp:150-215`: the weld's outlier share goes through the same `Verdict()`; both copies are dropped on rejection, merge not applied. `BundleAdjust` no longer aborts on all-fixed edges (decisions log 2026-11-03). Real data: 4 true merges, all accepted (weld share 0.0012-0.0020). |
| Rejected loop/merge is announced, not retried in a loop | VERIFIED | `RecentlyRejected` / `RememberRejection` (`mapper_loop.cpp:~255-295`), `TooFewObservations` not remembered; tests above. |
| Loop closing stays opt-in | VERIFIED | `bool enabled = false` at `common_region.h:45`. |

### Required Artifacts

| Artifact | Status | Details |
|----------|--------|---------|
| `libs/slam/src/loop_closing/common_region.cpp` (drift gate) | VERIFIED | substantive, wired at three sites |
| `libs/slam/src/mapping/mapper_loop.cpp` (loop verification) | VERIFIED | substantive, wired in `OnLoopDetected` path |
| `libs/slam/src/mapping/mapper_merge.cpp` (merge verification) | VERIFIED | substantive, wired |
| `libs/events/include/voyahslam/events/loop_rejected.h`, `loop_candidates.h`, `loop_kind.h` | VERIFIED | exist; consumed by Mapper (`PublishRejection`) and tests |
| `tools/corridor1_runs.sh`, `tools/loop_report.py` | VERIFIED | exist and produced the run artifacts and reports read here |
| 10 acceptance runs + baselines under `~/data/voyahslam-runs/phase2/` | VERIFIED | `summary.tsv`, `loops.csv`, `app.log`, `ate.txt` read |

### Key Link Verification

| From | To | Status |
|------|----|--------|
| LoopCloser drift gate | `LoopDetected` published to Mapper only if inside the bounds | WIRED (csv shows `rejected_by = Drift` rows never reach `detected`) |
| Mapper `Verdict` | `PublishRejection` -> `LoopRejected` event -> observers | WIRED |
| `LoopRejected` -> LoopCloser memory of rejected regions | WIRED (`RejectedRegionIsNotPublishedAgain`, `max_rejected_regions`) |

### Requirements Coverage

| Requirement | Source Plans | Status | Evidence |
|-------------|--------------|--------|----------|
| LOOP-01 | 01, 07, 08, 09, 10, 12, 13 | SATISFIED (with override on start-room reading) | Truths 1, 2 |
| LOOP-02 | 01 (frontmatter only) | OUT OF SCOPE (D-02) | REQUIREMENTS.md lists it under Out of Scope, traceability "Out of Scope (D-02)"; no code expected |
| LOOP-03 | 02, 03, 04, 05, 09, 10, 12, 13 | SATISFIED | verification code + tests + real-data shares |
| LOOP-04 | 06, 07, 09, 10, 12, 13 | SATISFIED | drift gate; the 2262 to 1587 example rejected in all 10 runs (rotation 180 degrees) |
| MERGE-01 | 04, 05, 09, 10, 11, 12, 13 | SATISFIED (with warning W2) | Truth 3 |

All four phase requirement IDs appear in plan frontmatter and in REQUIREMENTS.md (marked Complete, 2026-11-06). No ORPHANED requirement: every Phase 2 row in REQUIREMENTS.md traceability is claimed by a plan.

### Anti-Patterns Found

Debt-marker scan (`TBD|FIXME|XXX|TODO|HACK`) over the lines added in `master..HEAD` under `libs/`, `examples/`, `tools/`: the only hits are comments that point to `docs/TODO.md`; no unreferenced debt marker. No stubs found in the mechanism files.

### Behavioral Spot-Checks and Probes

| Behavior | Command | Result | Status |
|----------|---------|--------|--------|
| Rejection and drift tests | `voyah_slam_tests --gtest_filter='*Reject*:*Drift*'` (existing Debug binary) | 36 / 36 passed, 15.8 s | PASS |
| Full suite | not re-run (910 / 910, 0 failed, 1 skipped, 153.5 s claimed on HEAD) | the Debug test binary on disk is dated before the review-fix commits, so I did not rebuild; accepted from the 02-13 gate log | SKIPPED |
| Probes | none declared by the plans | - | N/A |

### Warnings (not blockers; decisions already taken by the user are recorded)

- **W1 Stereo start-room return never corrected (0 of 5 runs); mono missed it in 1 of 5.** The roadmap literally says the return "is still corrected". Accepted by the user under the "wherever it is detected" reading; the gap is a place-recogniser limit listed in `docs/TODO.md` and stated in DESIGN, README and ROADMAP. If the user later wants the literal criterion, a follow-up phase is needed.
- **W2 The MERGE-01 check has only been exercised on synthetic false pairs.** No real false merge appeared in corridor1, and `docs/loop-closing-diagnosis.md` (sections 5, 7.5) records that no share separates a look-alike first merge from a true one (look-alike merge weld shares 0.007-0.019 against the bar 0.13), so a look-alike first merge has "no measured protection beyond the visual gates". Merges are not drift-gated. The requirement's acceptance (no false merge on the smoke, margins wider) is met; the broader "false merges are rejected" claim holds for grossly wrong pairs only.
- **W3 On real data every look-alike was stopped by the drift gate, none by the Mapper's share bar.** `Mapper` rejected 0 in all 10 runs, so the LOOP-03 bar is defence in depth, demonstrated by unit tests and synthetic runs, not by a real-data catch. Likewise the normal gate rejected 0.
- **W4 The synthetic integration tests (`RunLoop` / `RunMerge`) turn the share bar and observation minimum off** (user decision 2026-11-05, DESIGN decisions log). `SlamTest.*ClosesLoop` / `*MergesMaps` pass, but they do not exercise the shipped verification bars end to end; the bars are pinned by `MapperOptionsTest` and `MapperLoopRejectTest` / merge-reject tests (which I ran).
- **W5 True-return side on held-out data is not clean.** `docs/loop-closing-diagnosis.md` section 8: on corridor3 mono the drift gate rejected a revisit that is probably true (mono scale drift trade-off); on magistrale1 stereo 18 candidates fell above the 0.13 share bar and the share swings 0.02-0.25 on one revisit. The phase goal is scoped to corridor1, where no true return was rejected (0 normal-gate rejections, all corrected loops class true or between), so this does not fail the goal, but it limits "true returns are kept" beyond corridor1. Peak RSS is 2.0-2.4x the no-loop baseline, and loop closing stays off by default by user decision (DEC-2026-10-10-1).

### Human Verification Required

None. The remaining decision (whether to merge, and whether to flip loop closing on) belongs to the user and is already tracked ("merge and push" only on the user's literal instruction).

### Gaps Summary

No gaps. All four ROADMAP success criteria hold on corridor1 evidence read directly from the run artifacts, with two user-recorded deviations (stereo start-room detection; the dropped 1.25x merge ratio target) carried as overrides. The mechanisms exist, are substantive and wired, and the named rejection tests pass. The warnings above are limits of what was demonstrated, not failures of what the phase promised.

---

_Verified: 2026-11-06_
_Verifier: Claude (gsd-verifier)_
