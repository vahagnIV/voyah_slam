---
phase: "02"
slug: "loop-closing-false-positive-rejection"
# status lifecycle: draft (seeded by plan-phase) → validated (set by validate-phase §6)
# audit-milestone §5.5 distinguishes NOT-VALIDATED (draft) from PARTIAL (validated + nyquist_compliant: false) (#2117)
status: validated
nyquist_compliant: true
wave_0_complete: true
created: "2026-10-27"
---

# Phase 02 — Validation Strategy

> Per-phase validation contract for feedback sampling during execution.
> Source: `02-RESEARCH.md` "## Validation Architecture". Per project memory, no tests are added only to fill
> post-phase gaps; the tests below are the TDD tests of the new code, and the corridor1 gates stay manual
> release-gate steps.

---

## Test Infrastructure

| Property | Value |
|----------|-------|
| **Framework** | GoogleTest (`gtest_discover_tests` + `ctest`; labels `unit`, `integration`, `vocabulary`) |
| **Config file** | `cmake/VoyahTests.cmake`; `libs/<lib>/tests/CMakeLists.txt` |
| **Quick run command** | `cmake --build cmake-build-debug/build/Debug --target check` |
| **Full suite command** | `cmake --build cmake-build-debug/build/Debug --target check_all` |
| **Estimated runtime** | ~10 s (check, 869 tests) / ~140 s (check_all, 910 tests), plus the build |

---

## Sampling Rate

- **After every task commit:** the touched test binary with `--gtest_filter`, then `--target check`
- **After every plan wave:** `--target check_all`
- **After every loop-closing change:** TSan in `cmake-build-tsan`, each binary under `setarch -R`, death tests excluded; expect 0 `WARNING: ThreadSanitizer`
- **Before `/gsd-verify-work`:** `check_all` green, manual gates M1–M5 recorded in `docs/DESIGN.md`
- **Max feedback latency:** ~60 s for the targeted test binaries

---

## Per-Task Verification Map

Task IDs are filled in by the planner; the requirement → test mapping is fixed here.

| Requirement | Behavior | Test Type | Automated Command | File Exists | Status |
|-------------|----------|-----------|-------------------|-------------|--------|
| LOOP-04 | Drift residual formula (rotation, translation, log s; stereo s = 1) | unit | `voyah_slam_tests --gtest_filter='LoopCloser*Drift*'` | ✅ | ✅ green |
| LOOP-04 | Same-heading look-alike rejected as candidate, covisible confirmation and later refinement; counted; no pending slot | unit | `voyah_slam_tests --gtest_filter='LoopCloserTest.*LookAlike*'` | ✅ | ✅ green |
| LOOP-04 | Opposite-facing region rejected by rotation with the normal gate off (anchor 2262→1587) | unit | same filter | ✅ | ✅ green |
| LOOP-04 | True drifted returns still found; merges not drift-gated | unit | `voyah_slam_tests --gtest_filter='LoopCloserTest.*:LoopCloserMergeTest.*'` | ✅ | ✅ green |
| LOOP-04 | Defaults pinned | unit | `LoopCloserOptionsTest.OrbSlam3Defaults` (extend) | ✅ | ✅ green |
| LOOP-04 | Path length in Frame order, culled Frames skipped | unit | new replica-accessor test | ✅ | ✅ green |
| LOOP-03 | Wrong-Sim3 correction rejected: no `MapTransaction`, one rejection event, live map unchanged, transaction count unchanged | unit | `voyah_slam_tests --gtest_filter='MapperLoopTest.*Reject*'` | ✅ | ✅ green |
| LOOP-03 | True correction still publishes as today | unit | `voyah_slam_tests --gtest_filter='MapperLoopTest.*:MapperLoopCullingTest.*'` | ✅ | ✅ green |
| LOOP-03 | Evaluate-only `BundleAdjust` returns input chi² and inlier flags | unit | `voyah_algs_tests --gtest_filter='BundleAdjust*'` | ✅ | ✅ green |
| LOOP-03 | LoopCloser consumes the rejection event; region not republished; dry-run verdict ignored | unit | `voyah_slam_tests --gtest_filter='LoopCloserTest.*Rejected*'` | ✅ | ✅ green |
| LOOP-03 | Event plain-data conventions; enumerator before `TrackingLost`; viewer table | unit | `voyah_events_tests`, `voyahviz_tests --gtest_filter='SceneStateTest.*'` | ✅ | ✅ green |
| MERGE-01 | Bad merge rejected: both maps live, active map unchanged, `kind = merge`, `num_merges()` unchanged | unit | `voyah_slam_tests --gtest_filter='MapperMergeTest.*Reject*'` | ✅ | ✅ green |
| MERGE-01 | Existing merge behaviour intact | unit | `voyah_slam_tests --gtest_filter='MapperMergeTest.*'` | ✅ | ✅ green |
| MERGE-01 / D-16 | Map 1 ≥ 2 × `min_frames_to_keep` at loss; whole-run ratio ≤ 1.25 over seeds | integration | `voyah_integration_tests --gtest_filter='SlamTest.MonoMergesMaps:SlamTest.StereoMergesMaps'` | ✅ (edited) | ✅ green (ratio bar kept at 1.5, user decision 2026-11-06; 1.25 not met) |
| LOOP-01 / SC-4 | `SlamTest.{Mono,Stereo}ClosesLoop` green with gates on at defaults | integration | `voyah_integration_tests --gtest_filter='SlamTest.*ClosesLoop:SlamTest.*GlobalBaRefinesLoop'` | ✅ | ✅ green |
| Concurrency | New Mapper→LoopCloser flow race-free | TSan | see Sampling Rate | ✅ tree | ✅ green (run manually, 02-13: 0 warnings) |

*Status: ⬜ pending · ✅ green · ❌ red · ⚠️ flaky*

### Planner mapping (plans 02-01..02-13)

The plans name the tests concretely; where a draft filter above differs, the plan's name is the one built:

| Row | Plan / task | Tests as planned |
|-----|-------------|------------------|
| LOOP-04 residual formula | 02-06 T1 | `LoopCloserDriftTest.ResidualOfKnownDrift`, `IdentityResidualIsZero` |
| LOOP-04 look-alike at every site | 02-06 T1-T2 | `LoopCloserTest.DisplacedLookAlikeRejectedByDrift` (new scene `Revisit::Displaced`), `ConfirmationsAreDriftGated`, `RefinementRejectedByDrift` |
| LOOP-04 opposite-facing anchor | 02-06 T2 | `LoopCloserTest.OppositeFacingRegionRejectedByDrift` |
| LOOP-04 true returns kept, merges not gated | 02-06 T2, 02-10 T1 | existing `LoopCloserTest.*`, `LoopCloserMergeTest.MergeIsNotDriftGated`, `LoopCloserTest.DefaultsRejectDisplacedLookAlike` |
| LOOP-04 defaults pinned | 02-10 T2 | `LoopCloserOptionsTest.OrbSlam3Defaults` (extended) |
| LOOP-04 path length | 02-06 T2 | `LoopCloserDriftTest.PathFollowsFrameOrder`, `BoundIsInclusive` |
| LOOP-03 wrong correction rejected, map unchanged | 02-03 T1-T2 | `MapperLoopRejectTest.RejectedCorrectionLeavesMapUnchanged`, `DisplacedCorrectionHasHigherOutlierShare` |
| LOOP-03 evaluate-only BA | 02-03 T1 | `BundleAdjustTest.EvaluateOnlyReportsInputChi2` |
| LOOP-03 LoopCloser consumes rejection | 02-04 T1-T2 | `LoopCloserTest.RejectedRegionIsNotPublishedAgain`, `DryRunRejectionDoesNotSuppress`, `RejectionOfOtherRegionKeepsLoop`, `InvalidRejectionIgnored`, `RejectedRegionMemoryIsBounded` |
| LOOP-03 event / viewer | 02-02 T1, 02-07 T2 | `EventSystemTest.LoopRejectedTypeTag`, `LoopCandidatesTypeTag`, `SceneStateTest.CountsLoopRejected`, `CountsLoopCandidates` |
| LOOP-03 fail closed, dry run, guard | 02-05 T2 | `MapperLoopFewObservationsTest.*`, `MapperLoopDryRunTest.*`, `MapperLoopRetryTest.*` |
| MERGE-01 bad merge rejected | 02-05 T1-T2 | `MapperMergeRejectTest.RejectedMergeKeepsBothMaps`, `MapperMergeDryRunTest.*`, `MapperMergeFewObservationsTest.*`, `LoopCloserMergeTest.RejectedMergeKeepsPendingLoop` |
| MERGE-01 / D-16 margins | 02-11 | `SlamTest.MonoMergesMaps`, `SlamTest.StereoMergesMaps` (seeds 1..5) |
| D-17 records | 02-07 | `LoopCloserTest.PublishesCandidateRecordsWhenAsked`, `NoCandidateEventsByDefault`, `RecordsCoverEverySite`, `LookAlikeRecordsNameTheDriftGate`, `RecordsAreDeterministic` |
| Manual M1 | 02-01 T2 | `tools/corridor1_runs.sh` baseline_mono / baseline_stereo |
| Manual M2 | 02-09 T1 | dryrun_mono, dryrun_stereo, dryrun_merge_mono, dryrun_merge_stereo |
| Manual M3 / M4 | 02-12 T1-T2 | accept_mono, accept_stereo, merge_mono, merge_stereo |
| Manual M5 | every code plan's last task (not 02-02: nothing publishes its event yet), 02-13 T2 | TSan commands in the plans |
| Full suite | every plan's last task (not 02-09: it edits only the diagnosis document and ends in the user's decision checkpoint) | `cmake --build cmake-build-debug/build/Debug --target check_all` |
| Manual M6 | 02-13 T2 | three `conan create` |

---

## Wave 0 Requirements

- [x] `Revisit::LookAlike` (built as `Revisit::Displaced`) scene and a `WithoutDriftGate()` helper in `libs/slam/tests/loop_closing/loop_closer_test.cpp`
- [x] Bad-Sim3 helpers in `MapperLoopTest` / `MapperMergeTest` and a live-`MapState` before/after comparison via `MapperTestAccess`
- [x] Evaluate-only `BundleAdjust` unit test in `libs/algs/tests`
- [x] Release tree rebuilt from 0.9.2 master; trajectories and CSV go to a scratch directory, not the repo

No new framework install.

---

## Manual-Only Verifications

Release-gate steps on TUM-VI corridor1. They need the 5990-frame dataset and 10–20 minutes per run, so they cannot run in the test suite.

| # | Behavior | Requirement | Why Manual | Test Instructions |
|---|----------|-------------|------------|-------------------|
| M1 | No-loop-closing baselines, mono + stereo, N≈3 | LOOP-01 (D-14) | Full dataset, long runs | Release `{monocular,binocular}_full_slam <corridor1> --rate=0 --vocabulary <ORBvoc.bin> --trajectory_out X.txt`; `python3 tools/ate.py X.txt <mocap> --align sim3\|se3` |
| M2 | Dry-run measurement of drift residuals and outlier shares (sets D-13 / D-08 defaults) | LOOP-03, LOOP-04 | Output is the measured table | M1 plus `--loop_closing` and the new CSV flag |
| M3 | Acceptance: look-alikes and 2262→1587 not corrected, start-room return corrected, no lost map, every run ATE ≤ worst baseline; normal gate retested | LOOP-01, LOOP-04 | Full dataset | M1 plus `--loop_closing`, N≈3 per mode |
| M4 | Merge smoke: no false merge | MERGE-01 | Full dataset | M1 plus `--loop_closing --drop_frames 1500:1700`, mono + stereo, 2 runs each |
| M5 | ThreadSanitizer after every loop-closing change | all | Separate sanitizer tree | See Sampling Rate |
| M6 | Package build after the version bump | release | Minutes, local conan cache | `conan create . --build=missing -pr profiles/linux-gcc13` (static and `-o shared=True`), Android arm64 |

---

## Validation Sign-Off

- [x] All tasks have `<automated>` verify or Wave 0 dependencies
- [x] Sampling continuity: no 3 consecutive tasks without automated verify
- [x] Wave 0 covers all MISSING references
- [x] No watch-mode flags
- [x] Feedback latency < 60s (`check`; `check_all` ~140 s at task end)
- [x] `nyquist_compliant: true` set in frontmatter

**Approval:** validated 2026-11-06. Real-data, TSan and package checks stay manual release gates (M1-M6), run and green in plans 02-12 and 02-13; the stereo start-room return is not detected (place recogniser, TODO), outside the automated scope.

## Validation Audit 2026-11-06

| Metric | Count |
|---|---|
| Gaps found | 0 |
| Resolved | 0 |
| Escalated | 0 |
| Manual-only (release gates) | 6 |
