---
phase: 03-multi-map-and-global-ba-hardening
reviewed: 2026-12-03T00:00:00Z
depth: standard
files_reviewed: 52
files_reviewed_list:
  - CMakeLists.txt
  - conanfile.py
  - examples/full_slam/binocular_full_slam.cpp
  - examples/full_slam/full_slam_common.h
  - examples/full_slam/monocular_full_slam.cpp
  - libs/algs/CMakeLists.txt
  - libs/algs/include/voyahslam/features/projection_matcher.h
  - libs/algs/include/voyahslam/geometry/mlpnp.h
  - libs/algs/include/voyahslam/geometry/pnp.h
  - libs/algs/include/voyahslam/optimization/bundle_adjustment.h
  - libs/algs/src/geometry/mlpnp.cpp
  - libs/algs/src/geometry/pnp.cpp
  - libs/algs/src/optimization/bundle_adjustment.cpp
  - libs/algs/tests/CMakeLists.txt
  - libs/algs/tests/geometry/mlpnp_test.cpp
  - libs/algs/tests/optimization/bundle_adjustment_test.cpp
  - libs/common/CMakeLists.txt
  - libs/common/include/voyahslam/logging/memory_usage.h
  - libs/common/src/logging/memory_usage.cpp
  - libs/common/tests/CMakeLists.txt
  - libs/common/tests/logging/memory_usage_test.cpp
  - libs/events/include/voyahslam/events/events.h
  - libs/events/include/voyahslam/events/event_types.h
  - libs/events/include/voyahslam/events/relocalized_in_map.h
  - libs/events/tests/events/event_system_test.cpp
  - libs/slam/include/voyahslam/global_ba/global_ba.h
  - libs/slam/include/voyahslam/global_ba/global_bundle_adjuster.h
  - libs/slam/include/voyahslam/mapping/mapper.h
  - libs/slam/include/voyahslam/slam/slam.h
  - libs/slam/include/voyahslam/tracking/map_replica.h
  - libs/slam/include/voyahslam/tracking/relocalizer.h
  - libs/slam/include/voyahslam/tracking/tracker.h
  - libs/slam/src/global_ba/global_ba.cpp
  - libs/slam/src/global_ba/global_bundle_adjuster.cpp
  - libs/slam/src/mapping/mapper.cpp
  - libs/slam/src/mapping/mapper_loop.cpp
  - libs/slam/src/mapping/mapper_merge.cpp
  - libs/slam/src/slam/slam.cpp
  - libs/slam/src/tracking/relocalizer.cpp
  - libs/slam/src/tracking/tracker.cpp
  - libs/slam/tests/features/projection_matcher_test.cpp
  - libs/slam/tests/global_ba/global_ba_test.cpp
  - libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp
  - libs/slam/tests/integration/slam_test.cpp
  - libs/slam/tests/mapping/mapper_test.cpp
  - libs/slam/tests/test_access.h
  - libs/slam/tests/tracking/relocalization_test.cpp
  - libs/slam/tests/tracking/tracker_test.cpp
  - libs/slam/tests/tracking/tracker_test_fixture.h
  - tools/corridor1_runs.sh
  - vizualization/src/scene_state.cpp
  - vizualization/tests/scene_state_test.cpp
findings:
  critical: 1
  warning: 1
  info: 4
  total: 6
status: issues_found
---

# Phase 3: Code Review Report

**Reviewed:** 2026-12-03
**Depth:** standard
**Files Reviewed:** 52
**Status:** issues_found

## Summary

I reviewed the Phase 3 changes (diff base `1a396b7`) with most attention on the production code. That covers the BA force-stop and budget cut, the GlobalBA thread, the Mapper atlas cap and reactivation, the Tracker multi-map relocalization handshake, the relocalizer candidate cap, the SearchFromFrame scale gate, MLPnP, the app flags and the corridor script. I read the test files only for reliability problems.

I traced the g2o force-stop mechanism against the vendored g2o source (`third_party/g2o/src/g2o/core/sparse_optimizer.cpp` and `optimization_algorithm_levenberg.cpp`). It holds up in every case I followed:
- A cut iteration still returns a count above 0 from `optimize()`.
- The snapshot restore discards the cut iteration's state.
- The token and check objects outlive the optimizer.
- No static state is shared with the Mapper's concurrent local BA.

The SearchFromFrame gate matches ORB-SLAM3's min/max distance invariance. The MLPnP algebra (planar and general branches, sign fix, polar decomposition, Gauss-Newton) is consistent. The log strings the corridor script greps match the log lines the code emits.

The one real defect is a race in the RelocalizedInMap handshake that can leave the Tracker permanently Lost.

## Critical Issues

### CR-01: A late reactivation after the wait timed out leaves the Tracker Lost forever while the Mapper is Mapping

**File:** `libs/slam/src/tracking/tracker.cpp:350-370` (cause), `:127-150` (`ApplyEvent`), `:309-311` (`ProcessMeasurement`); Mapper side `libs/slam/src/mapping/mapper.cpp:249-277`

**Issue:** While a request is open, `ProcessRecentlyLost` skips relocalization but still runs the timeout:
- On timeout it resets `awaiting_reactivation_`, goes `Lost` and publishes a final `TrackingLost` for map L.
- The Mapper's inbox keeps per-sender order, so `RelocalizedInMap(map_id = L)` is always processed before that final `TrackingLost`.
- When the Mapper is slow (a loop correction, merge copy or local BA can take hundreds of ms to seconds), or the relocalization succeeded in the last frames of the `recently_lost_seconds` window, the timeout fires before the Mapper answers.
- The Mapper cannot know the Tracker gave up. `OnRelocalizedInMap` sees `IsActive(L)` true, sets L aside and activates B, with state staying `Mapping`. The following final `TrackingLost(L)` is ignored as stale.
- The Tracker, now `Lost`, receives the transaction. `ApplyEvent` takes the `active != previous` branch (`AdoptMap(B)`), and that branch never changes the state. Only a `new_map` transaction calls `StartTracking`. A reactivation transaction has `new_map == false`.
- From then on, `ProcessMeasurement` in `Lost` only calls `PublishInitializationMeasurement`. `Mapper::OnInitializationMeasurement` returns immediately because `state() != Initializing`. Nothing ever ends the loss.

The existing test `TimeoutWhileAwaitingGoesLost` covers only the Tracker's own timeout. It does not feed a later reactivation transaction.

**Fix:** Do either of the following (preferably the first, plus the second as a safety net).
1. Do not time out while a request is open, or give the request a bounded grace period past `recently_lost_seconds`.
2. Handle an adoption of an existing map while `Lost` in `ApplyEvent`:
```cpp
} else if (active && active != previous) {
    AdoptMap(*active);
    if (state() == TrackerState::Lost && !transaction.new_map) {
        // Reactivated old map after we gave up: resume relocalization inside it.
        recently_lost_since_ = final_lost_at_;
        SetState(TrackerState::RecentlyLost);   // or restart the window at the last timestamp
    }
}
```
Then add a Tracker test: request, timeout to `Lost`, then a transaction that activates the awaited map, and expect the state to leave `Lost`.

## Warnings

### WR-01: `CurrentMemoryUsage()` on the Mapper and GlobalBA threads walks every malloc arena under its lock

**File:** `libs/common/src/logging/memory_usage.cpp:49-52`; call sites `libs/slam/src/mapping/mapper_loop.cpp:88-93,127`, `libs/slam/src/mapping/mapper_merge.cpp:108-113,159`, `libs/slam/src/global_ba/global_bundle_adjuster.cpp` (start, setup and end of every run)

**Issue:** glibc `mallinfo2()` locks each arena in turn and walks all fastbin and bin free lists, so its cost grows with the number of free chunks. After a loop-correction or merge work copy (GBs of map) the heap is highly fragmented. Every allocation by the Tracker thread (per-frame feature and matching allocations) in the arena being walked blocks for the duration of the call. This is called three times per loop correction, three times per merge and three times per global BA run, on threads that run beside the real-time Tracker. This conflicts with the no-lock-contention intent of the design, and the stall is not bounded. The header comment says "cheap enough" but only the `/proc` parse is.

**Fix:** Take the heap figure only when a debug or diagnostic level is enabled, or drop `mallinfo2` and report RSS (`/proc/self/statm` or `VmRSS`) on these paths. For example, guard the three `CurrentMemoryUsage()` calls per site with `log_->should_log(spdlog::level::debug)`, or add a `MemoryUsage CurrentMemoryUsage(bool with_heap = false)` flag that the apps set from a `--memory_marks` option.

## Info

### IN-01: `RelocalizedInMap` supersedes earlier `FrameTracked` events even when the Mapper then ignores the request

**File:** `libs/slam/src/mapping/mapper.cpp:97-118`

**Issue:** `MarkSupersededFrameTracked` treats every `RelocalizedInMap` like a final loss. All earlier `FrameTracked` events of `event.map_id` in the batch are skipped (counted only). `OnRelocalizedInMap` can then reject the request as stale or as an unknown target, and the map stays active. The skipped events include urgent keyframe candidates. The window is small, because the Tracker publishes no `FrameTracked` while RecentlyLost, but a keyframe candidate right before the loss can be dropped.

**Fix:** Accept it and note it in the DESIGN decisions log, or exclude `RelocalizedInMap` from the supersede rule and rely on `OnRelocalizedInMap`'s own checks.

### IN-02: `AbortToken` and `IterationCheck` are not thread-safe if g2o is built with OpenMP

**File:** `libs/algs/src/optimization/bundle_adjustment.cpp:57-79` (`Poll`, `edge_calls_`, `aborted_`)

**Issue:** `SparseOptimizer::computeActiveErrors` (`sparse_optimizer.cpp:88`) and the block solver's `buildSystem` (`block_solver.hpp:356`) use `#pragma omp parallel for` when g2o is built with `G2O_USE_OPENMP`. The in-repo recipe leaves it OFF, so there is no bug today. If that option is ever switched on, `Poll()` would run concurrently from several threads. That means a data race on `edge_calls_` and `aborted_`, and concurrent calls of the user's `should_stop`, which in the GlobalBA calls `ApplyArrived` and mutates the replica.

**Fix:** Record the assumption next to `AbortToken` and in `third_party/g2o/conanfile.py` (`G2O_USE_OPENMP` stays OFF), or make `edge_calls_` and `aborted_` atomic and serialize the predicate call.

### IN-03: `--gba_time_budget=` accepts trailing garbage and is validated only late

**File:** `examples/full_slam/full_slam_common.h:186-191`; `libs/slam/include/voyahslam/global_ba/global_bundle_adjuster.h:112-117`

**Issue:** `std::stod("10s")` returns 10 and silently ignores the rest. The sibling flags use the strict `ParseCount`. A zero, negative or NaN budget is rejected only when the `GlobalBundleAdjuster` is constructed, which happens only when loop closing and global BA are both in effect. Otherwise the bad value is silently ignored.

**Fix:** Parse with `std::stod(text, &pos)` and require `pos == text.size()` and `!(value > 0)` to call `usage()`. Optionally validate `GlobalBaOptions` in the `Slam` constructor regardless of whether a GlobalBA is created.

### IN-04: The free `Relocalize` overloads do not validate `max_candidates`

**File:** `libs/slam/src/tracking/relocalizer.cpp:195-212` (`SelectRelocalizationCandidates`); validation only in `libs/slam/include/voyahslam/tracking/tracker.h:192-198`

**Issue:** The documented contract ("Must be > 0") is enforced only by the Tracker constructor. A direct caller of `Relocalize` or `SelectRelocalizationCandidates` with 0 gets an empty candidate list and a silent failure.

**Fix:** Add `assert(max_candidates > 0)` in `SelectRelocalizationCandidates`, or document the 0 behaviour in `relocalizer.h`.

---

_Reviewed: 2026-12-03_
_Reviewer: Claude (gsd-code-reviewer)_
_Depth: standard_
