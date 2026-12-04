---
phase: 03-multi-map-and-global-ba-hardening
fixed_at: 2026-12-04T00:00:00Z
review_path: .planning/phases/03-multi-map-and-global-ba-hardening/03-REVIEW.md
iteration: 1
findings_in_scope: 6
fixed: 6
skipped: 0
status: all_fixed
---

# Phase 3: Code Review Fix Report

**Fixed at:** 2026-12-04
**Source review:** .planning/phases/03-multi-map-and-global-ba-hardening/03-REVIEW.md
**Iteration:** 1

**Summary:**
- Findings in scope: 6 (fix_scope: all)
- Fixed: 6
- Skipped: 0

Every fix is one commit on `feat/phase3-gba-atlas`, and each records its decision in `docs/DESIGN.md` (decisions log, plus the relevant section where one exists).

**Where verification ran:** the main checkout, Debug tree `cmake-build-debug/build/Debug`. No isolated worktree was created: the orchestrator's instructions named that build tree, and a hand-made worktree has no Conan dependencies or build tree to run the gates in. All commits are on the branch directly, so there is no temp branch, sentinel or cleanup tail.

**Verification result:** `check_all` passed 987 of 987 tests (labels unit 943, integration 43, vocabulary 1), 0 failed, about 154 s. The run reported one test as skipped: `VocabularyEquivalenceTest.MatchesDbow2OnCorridorFrames` (a dataset-dependent test, not affected by these changes). The baseline was 981; the 6 new tests account for the difference. No flaky test appeared, so nothing was re-run.

## Fixed Issues

### CR-01: A late reactivation after the wait timed out leaves the Tracker Lost forever while the Mapper is Mapping

**Files modified:** `libs/slam/src/tracking/tracker.cpp`, `libs/slam/tests/tracking/tracker_test.cpp`, `libs/slam/tests/mapping/mapper_test.cpp`, `docs/DESIGN.md`
**Commit:** 760f5f0
**Status:** fixed (logic fix; the regression tests below show the stuck state and its exit, but a human should confirm the semantics)
**Applied fix:** In `Tracker::ApplyEvent`, when the Tracker is `Lost` and adopts a map through a reactivation (`!transaction.new_map`), it publishes `PublishTrackingLost(final_lost_at_, /*final=*/true)` for the adopted map, mirroring the existing `FollowMerge` pattern (the orchestrator's preferred fix). The Mapper's `OnTrackingLost` then sees an active map, sets it aside and returns to `Initializing`.

The review's first alternative (no timeout while a request is open) was not taken. It would let a slow or lost Mapper hold the Tracker in `RecentlyLost` indefinitely. The review's second alternative (move the Tracker back to `RecentlyLost` and resume relocalizing inside the reactivated map) was not taken either. The Mapper had already gone through the Tracker's final-loss path, and re-announcing keeps the Mapper and the Tracker in the same state by the same protocol as the merge case. A Tracker that is `Lost` when it adopts an existing map can only have given up that request, and the Mapper reads the re-announced loss after the reactivation (per-sender order), so the re-announcement is always correct.

**New tests:**
- `TrackerAtlasTest.LostTrackerReannouncesLossAfterLateReactivation`: request, timeout to `Lost`, then the reactivation. It expects one final `TrackingLost` for the old map B with the timeout's timestamp. I confirmed it fails without the fix.
- `TrackerAtlasTest.ReactivationWhileAwaitingAnnouncesNoLoss`: the ordinary answer publishes nothing extra.
- `MapperReactivationTest.ReannouncedLossAfterLateReactivationRestartsInitialization`: the Mapper reactivates map 1 and ignores the stale loss of map 2 (the stuck state: `Mapping`). The re-announced loss of map 1 then returns it to `Initializing` with no active map.

### WR-01: `CurrentMemoryUsage()` on the Mapper and GlobalBA threads walks every malloc arena under its lock

**Files modified:** `libs/common/src/logging/memory_usage.cpp`, `libs/common/include/voyahslam/logging/memory_usage.h`, `libs/common/tests/logging/memory_usage_test.cpp`, `docs/DESIGN.md`, `docs/TODO.md`
**Commit:** 306d5bf
**Applied fix:** `mallinfo2` is gone. `MemoryUsage::heap_in_use_bytes` is removed. The RSS comes from `/proc/self/statm` (resident pages times the page size) and the peak RSS still from `VmHWM`. `ToString` prints "RSS X MB, peak Y MB". The callers (GlobalBA "memory start/setup/end", the Mapper's "Loop/Merge work copy memory") are unchanged and now log the two figures. `MemoryUsage` is new in the unreleased 0.11.0, so removing the field breaks no released consumer. The test is renamed `MemoryUsageTest.ReportsRssOnLinux` and also asserts the text carries no "heap" figure. The D-07 text of DESIGN and the TODO mention of the marks were updated.

### IN-01: `RelocalizedInMap` supersedes earlier `FrameTracked` events even when the Mapper then ignores the request

**Files modified:** `libs/slam/src/mapping/mapper.cpp`, `libs/slam/include/voyahslam/mapping/mapper.h`, `libs/slam/tests/mapping/mapper_test.cpp`, `docs/DESIGN.md`
**Commit:** 9c44d13
**Applied fix:** New `Mapper::CanReactivate` (the acceptance test of `OnRelocalizedInMap`: `map_id` is the active map and the target is another live map). `MarkSupersededFrameTracked` now counts a `RelocalizedInMap` as a supersede point only when `CanReactivate` holds. The check uses the Mapper's state at the start of the batch, so a request that an earlier event of the same batch makes invalid can still drop frames. This is accepted and noted in the decisions log. The test `MapperReactivationTest.RejectedRequestKeepsQueuedFrameTrackedOfActiveMap` fails without the change (confirmed); the existing `SupersedesQueuedFrameTrackedOfLostMap` still passes.

### IN-02: `AbortToken` and `IterationCheck` are not thread-safe if g2o is built with OpenMP

**Files modified:** `libs/algs/src/optimization/bundle_adjustment.cpp`, `docs/DESIGN.md`
**Commit:** 0817792
**Applied fix:** `bundle_adjustment.cpp` now stops with `#error` when `G2O_OPENMP` is defined, and the `AbortToken` comment states the single-thread assumption. I confirmed the `#error` fires by preprocessing the file with `-DG2O_OPENMP`. The g2o conan recipe is deliberately not edited: pinning the option to its default would change the recipe revision with no change to the build. Making the token atomic was not done, because no OpenMP build is wanted.

### IN-03: `--gba_time_budget=` accepts trailing garbage and is validated only late

**Files modified:** `examples/full_slam/full_slam_common.h`, `docs/DESIGN.md`
**Commit:** 0f970d4
**Applied fix:** New `ParseTimeBudget`: the whole text must be a number above zero (`inf` stays valid). `10s`, `0`, `-1`, `nan` and the empty string print the usage and exit 1. I checked this by running `monocular_full_slam` with each value (the usage text for the bad ones, the dataset error for `5`, `inf` and `1e1`). The apps have no unit-test target, so there is no automated test. The optional `Slam` constructor validation was not added (the adjuster validates where it is built, and the apps are the only source of an unvalidated value).

### IN-04: The free `Relocalize` overloads do not validate `max_candidates`

**Files modified:** `libs/slam/src/tracking/relocalizer.cpp`, `libs/slam/include/voyahslam/tracking/relocalizer.h`, `libs/slam/tests/tracking/relocalization_test.cpp`, `docs/DESIGN.md`
**Commit:** 7290ae0
**Applied fix:** `SelectRelocalizationCandidates` and the list form of `Relocalize` (so also the single-replica form) throw `std::invalid_argument` for `max_candidates == 0`, matching the Tracker constructor. An exception was chosen over `assert` so a release build enforces it too. The header comments were updated. New tests: `RelocalizationCandidatesTest.ZeroMaxCandidatesThrows` and `RelocalizationTest.ZeroMaxCandidatesThrows`.

## Skipped Issues

None. No item was added to `docs/TODO.md` for a skipped finding (the only TODO edit is the wording of the memory marks, WR-01).

---

_Fixed: 2026-12-04_
_Fixer: Claude (gsd-code-fixer)_
_Iteration: 1_
