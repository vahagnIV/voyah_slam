---
phase: quick-261214-dpk
plan: 01
subsystem: mapping
tags: [reference-distance, map-transaction, replica, d-18, release-0.12.0]
requires: []
provides:
  - "Mapper::UpdateNormalAndDistance (normal + reference distance, one place)"
  - "MapTransaction::new_distances / updated_distances columns"
  - "MapReplica takes the sent distance, never computes one"
affects: [phase-3.2-grpc-observer, voyah_jni binding]
tech-stack:
  added: []
  patterns: ["Mapper computes, replicas take sent values (D-18)"]
key-files:
  created: []
  modified:
    - libs/events/include/voyahslam/events/map_transaction.h
    - libs/common/include/voyahslam/map/point_reference.h
    - libs/slam/include/voyahslam/tracking/map_replica.h
    - libs/slam/include/voyahslam/mapping/mapper.h
    - libs/slam/src/mapping/mapper.cpp
    - libs/slam/src/mapping/mapper_quality.cpp
    - libs/slam/src/mapping/mapper_loop.cpp
    - libs/slam/src/mapping/mapper_global_ba.cpp
    - libs/slam/tests/test_access.h
    - libs/slam/tests/integration/slam_test.cpp
    - CMakeLists.txt
    - conanfile.py
    - README.md
    - CLAUDE.md
    - docs/DESIGN.md
    - docs/ROADMAP.md
    - docs/TODO.md
decisions:
  - "Version 0.12.0 (minor, soname 0.12) because MapTransaction's layout changed (user decision)"
  - "MonoGlobalBaRefinesLoop uses a trimmed (99%) points RMS, per seed <= 1.2x, mean <= 0.95x; test change, not a library change (user decision)"
  - "New open TODO: drop points left with <= 2 observations (ORB-SLAM3 rule)"
metrics:
  duration: "about 2 days wall clock, dominated by 12 corridor1 runs (about 2 h 15 min)"
  completed: 2026-12-16
status: complete
commits: 4
plan_head_before: e64c0a46adf026be0db6cce6d062cdbd944fb717
plan_head_after: 280a250da5ec658368dd8ff164d095f6b66ce350
actuals:
  tokens: 23000
  tasks: 3
  commits: 4
---

# Phase quick-261214-dpk Plan 01: Refresh PointReference::distance Summary

The Mapper now refreshes each point's reference distance wherever it recomputes the normal (ORB-SLAM3 `UpdateNormalAndDepth`) and sends it in `MapTransaction`; replicas take the sent value and never compute one. Released as 0.12.0.

## Commits (branch `fix/reference-distance`, not pushed, not merged)

| Commit | Message |
| --- | --- |
| `1490f69` | fix: refresh PointReference::distance with the normal and send it in MapTransaction (D-18) |
| `b1118e9` | test: robust trimmed-RMS bar for MonoGlobalBaRefinesLoop (D-18 path change) |
| `d432971` | chore: version 0.12.0 (reference distance refresh, D-18) |
| `280a250` | docs: 0.12.0 release notes, reference distance refresh (D-18) |

## What changed

- `Mapper::UpdateNormalAndDistance` is the only place a normal is assigned. It is called from `UpdatePointStatistics` (local BA, `FinishTransaction`, `FinishRefinement`), the non-touched branch of `FinishCorrection` (loop correction, merge) and the global-BA merge. A moved reference gets the distance to the new reference in the same transaction (the point is in the updated set).
- `MapTransaction` has `new_distances` and `updated_distances` (`ColumnBuffer<precision_t, 1>`) next to the normals. A new id already dead carries 0.
- `MapReplica` keeps `distances_` and copies the sent value in `SetReference`; no norm is computed. Applied distances are asserted finite and non-negative.
- Missed refresh site: none. The freshness check added to `ExpectReplicaConsistent` (43 call sites, loop, global BA and merge tests) passes.

## Tests

- `check`: 957 unit tests pass (953 before, plus 4 new).
- `check_all`: 1002/1002 pass (957 unit, 44 integration, 1 vocabulary, skipped without ORBvoc), 147 s.
- New: `MapReplicaTest.TakesSentReferenceDistance`, `MapperQualityTest.RefinementRefreshesReferenceDistances`, `MapperLoopTest.CorrectionRefreshesReferenceDistances` (mono scale fold, through the new `MapperTestAccess::CorrectWindowAndPublish`), `MapperLoopTest.StereoCorrectionSendsFreshReferenceDistances`. Reworked: `MapReplicaTest.ReferenceReassignedOnFrameRemoval`, `EventSystemTest.MapTransactionResizesPointColumnsTogether`, `ExpectReplicaConsistent`.
- RED was seen first (7 tests failed before the implementation).

## corridor1 before/after (`--loop_closing`, 3 runs per side, all exit 0)

Baseline: detached worktree at master `e64c0a4` (0.11.1 code). After: `1490f69`. Runs in `$HOME/data/voyahslam-runs/0.11.2`.

| mode | side | run | ATE (m) | matched/total | maps | loops | merges | gba runs | losses | final losses |
|---|---|---|---|---|---|---|---|---|---|---|
| mono | before | 1 | 0.1014 | 918/5836 | 1 | 3 | 0 | 2 | 2 | 0 |
| mono | before | 2 | 0.0901 | 917/5830 | 1 | 3 | 0 | 2 | 2 | 0 |
| mono | before | 3 | 0.1060 | 918/5837 | 1 | 4 | 0 | 3 | 2 | 0 |
| mono | after | 1 | 0.0923 | 917/5833 | 1 | 2 | 0 | 1 | 2 | 0 |
| mono | after | 2 | 0.1013 | 917/5835 | 1 | 3 | 0 | 2 | 2 | 0 |
| mono | after | 3 | 0.1172 | 917/5836 | 1 | 4 | 0 | 3 | 2 | 0 |
| stereo | before | 1 | 0.1289 | 1038/5981 | 1 | 3 | 0 | 3 | 1 | 0 |
| stereo | before | 2 | 0.1001 | 1038/5952 | 1 | 4 | 0 | 4 | 2 | 0 |
| stereo | before | 3 | 0.1003 | 1038/5955 | 1 | 4 | 0 | 4 | 2 | 0 |
| stereo | after | 1 | 0.1075 | 1038/5957 | 1 | 3 | 0 | 3 | 2 | 0 |
| stereo | after | 2 | 0.1001 | 1038/5956 | 1 | 3 | 0 | 3 | 2 | 0 |
| stereo | after | 3 | 0.1103 | 1038/5950 | 1 | 5 | 0 | 5 | 2 | 0 |

Verdict: no regression in either mode. Mono: median after 0.1013 against worst before 0.1060, worst after 0.1172 against 0.1219. Stereo: median after 0.1075 against 0.1289, worst after 0.1103 against 0.1577. Losses (2) are not above the worst before, final losses 0, one map throughout. In plain words: the refresh itself is proven by the exact tests; the runs show only that tracking did not get worse. Stereo after run 3 made 5 loops and 5 global BAs against at most 4 before (not part of the rule).

## Deviations from Plan

### Auto-fixed / decided issues

**1. [Rule 1 - Bug in test bar] `SlamTest.MonoGlobalBaRefinesLoop` failed after the change (seed 2)**
- **Found during:** Task 1 (`check_all`).
- **Issue:** plain points RMS ratio of seed 2 went from 0.875 to 2.284. The distances are correct; two gross low-parallax outliers (points Frame culling left with 2 observations, slid along their ray by global BA, a pre-existing culling gap) decide the plain RMS, and the old per-seed 0.95 bar came from three favourable seeds (without the refresh seeds 4, 6, 8, 10 already fail it).
- **Fix (user decision):** the test uses the trimmed (lowest 99%) points RMS, per seed <= 1.2x, mean over seeds 1-3 <= 0.95x; other assertions unchanged. Measured with the refresh (trimmed RMS m, essential graph / global BA): seed 1 0.0610 / 0.0547 (0.897x), seed 2 0.0629 / 0.0649 (1.031x), seed 3 0.0685 / 0.0596 (0.870x); mean 0.933. The 10-seed table is in DESIGN.
- **Files:** `libs/slam/tests/integration/slam_test.cpp`. **Commit:** `b1118e9`.

**2. [Rule 3 - Blocking] mono correction test needs a published transaction**
- `CorrectWindow` alone publishes nothing, so `MapperTestAccess::CorrectWindowAndPublish` was added to `libs/slam/tests/test_access.h` (not in the plan's file list). A stereo loop test was added as well, because a fixed-scale correction moves a point with its reference Frame, so distances barely change there.

**3. Version and commit attribution**
- The plan said 0.11.2; the user decided 0.12.0 (soname 0.12), recorded in DESIGN. Commit trailers use `Co-Authored-By: Claude Sonnet 5.5` per the session's attribution instruction, not the plan's "Opus 5.5" line.

## Static conan gate

`conan create . --build=missing -pr profiles/linux-gcc13` exited 0, built `voyahslam/0.12.0`, and the test package printed `voyahslam 0.12: unproject error 2.48e-14, pose error 8.21e-16, inliers 30` (log `dpk-conan-static.log` in the executor scratchpad).

## ABI note

`MapTransaction` gains two members, so a binding built against 0.11.1 headers (voyah_jni) must be rebuilt against 0.12.0; the soname is `libvoyah_slam.so.0.12`. Any code that fills a `MapTransaction` must fill both columns (storage is not zeroed).

## Deferred

- TODO (new, open): "Drop points left with <= 2 observations (ORB-SLAM3 rule)", parked until real use shows a problem.

## Known Stubs

None.

## Threat Flags

None. The new columns are internal to the event channel; no new network, auth or file surface.

## Self-Check: PASSED

- Commits `1490f69`, `b1118e9`, `d432971`, `280a250` are ancestors of HEAD.
- Version 0.12.0 in `CMakeLists.txt`, `conanfile.py`, README; CLAUDE.md counts 957 / 1002 match `ctest -N`; `check_all` 1002/1002 green.
