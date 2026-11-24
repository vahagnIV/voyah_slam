---
phase: 03-multi-map-and-global-ba-hardening
plan: 07
subsystem: mapping
tags: [atlas, mapper, keep-lost-maps, old-map-cap, base-map, relocalization-prep]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plans 03-05/03-06: no memory budget (D-07/D-08); max_old_maps is derived from measured memory per kept map in plan 03-14, so the default here is a placeholder"
provides:
  - "mapping::AtlasOptions::keep_lost_maps (default false): a lost map with at least min_frames_to_keep Frames stays inactive also without loop closing (D-13)"
  - "mapping::AtlasOptions::max_old_maps (default 4, 0 throws std::invalid_argument): one cap on inactive maps in both modes (D-14)"
  - "Private Mapper::SetAsideActive(): keep or discard by min_frames_to_keep, then the cap; returns every removed map id (reused by plan 03-08's reactivation path)"
  - "Mapper::base_map_ (the session's first map): never evicted by the cap, moved to a merge target that absorbs it, cleared when discarded by the 10-Frame rule (D-14, D-18)"
affects: [03-08, 03-14, atlas, relocalization]

actuals:
  tokens: 10500
  tasks: 3
  commits: 3
plan_head_before: 6a871d4c95ae41692d11e1d13c4458d376aa35fe
plan_head_after: 9263851fc2122dc794d50f2add00fd4882dcec08

tech-stack:
  added: []
  patterns:
    - "One private set-aside helper decides keep/discard and eviction, and returns the removed ids for the transaction's removed_maps, so replicas stay equal through the existing AtlasReplica::Apply"
    - "Tests that need other Atlas thresholds than the fixture's set them through MapperTestAccess::SetAtlasLimits"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/mapping/mapper.h
    - libs/slam/src/mapping/mapper.cpp
    - libs/slam/src/mapping/mapper_merge.cpp
    - libs/slam/src/slam/slam.cpp
    - libs/slam/include/voyahslam/slam/slam.h
    - libs/slam/tests/mapping/mapper_test.cpp
    - libs/slam/tests/test_access.h
    - libs/slam/tests/integration/slam_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-13: keep_lost_maps is an opt-in AtlasOptions field appended after merge_window; Slam forces min_frames_to_keep = SIZE_MAX only without a loop closer and with the option off, so off means 0.10.0 behaviour and memory"
  - "D-14: max_old_maps (default 4, unmeasured, RESEARCH A5) caps inactive maps in both modes; the smallest non-base map goes, ties to the lowest MapId; exactly the cap evicts nothing"
  - "D-14: the base map passes its protection to a merge target that absorbs it (implemented in mapper_merge.cpp, tested in plan 03-08 once a reactivated base map can be active)"
  - "D-18 (user, 2026-11-07): the map just set aside is an eviction candidate; a base map discarded by the 10-Frame rule leaves no map protected (the second map never becomes the base)"

requirements-completed: [ATLAS-01]

coverage:
  - id: D1
    description: "keep_lost_maps keeps a lost map without loop closing and changes nothing when off"
    requirement: ATLAS-01
    verification:
      - kind: integration
        ref: "libs/slam/tests/integration/slam_test.cpp#SlamTest.LostMapsKeptWithKeepLostMapsOption"
        status: pass
      - kind: integration
        ref: "libs/slam/tests/integration/slam_test.cpp#SlamTest.LostMapsDiscardedWithoutLoopClosing"
        status: pass
    human_judgment: false
  - id: D2
    description: "Old-map cap: smallest non-base map evicted, the just set aside map is a candidate, the cap boundary, deterministic ties, zero cap rejected"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperAtlasTest.CapEvictsSmallestNonBaseMap / JustSetAsideMapIsEvictionCandidate / CapExactlyReachedEvictsNothing / KeepsAtExactlyMinFramesToKeep / EvictionTieTakesLowestMapId / RejectsZeroMaxOldMaps"
        status: pass
    human_judgment: false
  - id: D3
    description: "Base map: never evicted, kept as base through a merge into it, no protection once discarded by the 10-Frame rule"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperAtlasTest.BaseMapNeverEvicted / BaseMapDiscardedLeavesNoProtection; MapperAtlasMergeTest.MergeIntoBaseMapKeepsIt"
        status: pass
    human_judgment: false
  - id: D4
    description: "Base map protection moves to a merge target that absorbs the base map (code path in mapper_merge.cpp)"
    requirement: ATLAS-01
    verification: []
    human_judgment: true
    rationale: "Needs a reactivated base map as the active (query) map, which exists only after plan 03-08; MapperReactivationTest.MergedBaseMapPassesProtection tests it there"
  - id: D5
    description: "Default max_old_maps = 4 is adequate"
    requirement: ATLAS-01
    verification: []
    human_judgment: true
    rationale: "Unmeasured placeholder (RESEARCH A5); plan 03-14 derives it from measured memory per kept map"

duration: 20 min
completed: 2026-11-24
status: complete
---

# Phase 3 Plan 07: Kept Lost Maps, Old-Map Cap and Base Map Summary

**Opt-in `keep_lost_maps` without loop closing and one `max_old_maps` cap (smallest non-base map evicted, ties to the lowest id) with a protected base map, behind a single `Mapper::SetAsideActive` helper that plan 03-08 reuses.**

## Performance

- **Duration:** about 20 min (the clock was not recorded at start; derived from the first build and the end of the last task)
- **Started:** 2026-11-24 about 14:15 UTC
- **Completed:** 2026-11-24T14:35:06Z (last task commit)
- **Tasks:** 3 (1 tracer, 2 auto)
- **Files modified:** 10

## Accomplishments

- `AtlasOptions::keep_lost_maps` (default false): `Slam`'s `MapperOptionsFor` forces `min_frames_to_keep = SIZE_MAX` only without a loop closer and with the option off, so the default is the 0.10.0 behaviour and memory.
- `OnTrackingLost` now builds its transaction first and appends `SetAsideActive()`'s removed ids; the helper keeps or discards by `min_frames_to_keep`, then applies the cap in the same transaction.
- `AtlasOptions::max_old_maps` (default 4): above it the inactive map with the fewest Frames other than the base map is discarded (ties: lowest `MapId`); the map just set aside is a candidate; a Mapper built with 0 throws `std::invalid_argument`.
- `Mapper::base_map_` (the session's first map) is never a candidate, is moved to the target when a merge absorbs it, and is cleared when the 10-Frame rule discards it (the second map never becomes the base).
- DESIGN: Mapper text plus three decision rows (D-13, D-14, D-18); TODO: the Mapper side of ATLAS-01 noted done, `max_old_maps` flagged unmeasured until 03-14.

## Task Commits

1. **Task 1: tracer, keep_lost_maps without loop closing through SetAsideActive** - `d177844` (feat). RED: build error `no member named 'keep_lost_maps'` (`$LOGS/03-07-red.log`, scratchpad logs).
2. **Task 2: old-map cap with a protected base map** - `adde79d` (feat). RED: 8 of the 14 tests in the filter failed against the Task 1 sources (`03-07-cap-red.log`); `KeepsAtExactlyMinFramesToKeep` passed already, as a boundary pin of existing behaviour.
3. **Task 3: DESIGN and TODO; check_all** - `9263851` (docs). `check_all`: 943 tests, 0 failed, 1 skipped (`VocabularyEquivalenceTest.MatchesDbow2OnCorridorFrames`, skipped before this plan too), 148 s.

**Plan metadata:** the SUMMARY/STATE commit follows this file.

## Files Created/Modified

- `libs/slam/include/voyahslam/mapping/mapper.h` - `keep_lost_maps`, `max_old_maps`, `SetAsideActive`, `base_map_`, `base_map_assigned_`
- `libs/slam/src/mapping/mapper.cpp` - constructor validation, base map assignment, `SetAsideActive` with the cap, `OnTrackingLost` refactor
- `libs/slam/src/mapping/mapper_merge.cpp` - the target inherits the base map after a merge commit
- `libs/slam/src/slam/slam.cpp`, `libs/slam/include/voyahslam/slam/slam.h` - `MapperOptionsFor` honours `keep_lost_maps`; constructor comment
- `libs/slam/tests/mapping/mapper_test.cpp` - eight new `MapperAtlasTest` cases, `MapperAtlasMergeTest.MergeIntoBaseMapKeepsIt`, fixture helpers, invariant relaxed for cap removals
- `libs/slam/tests/test_access.h` - `MapperTestAccess::BaseMap`, `InactiveMapIds`, `SetAtlasLimits`
- `libs/slam/tests/integration/slam_test.cpp` - `SlamTest.LostMapsKeptWithKeepLostMapsOption`
- `docs/DESIGN.md`, `docs/TODO.md` - the decisions and the follow-up note

## Decisions Made

See key-decisions. All of D-13, D-14 and D-18 were fixed by the plan or the user; no new decision was taken. The cap default 4 stays an unmeasured placeholder.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug] The plan's expectation for the Slam test did not match the measured run**
- **Found during:** Task 1
- **Issue:** the plan expected map 1 to be live at the end of the `LostMapsDiscardedWithoutLoopClosing` scene with `keep_lost_maps`. In that run (no loop closer, seed 1, lock step) map 1 is lost with 2 Frames and map 2 with 67 Frames; `RunMerge` (with loop closing) is the run where map 1 reaches 55 Frames.
- **Fix:** the test asserts what the run shows: map 2 (67 Frames, at least `min_frames_to_keep`) is live next to the active map, map 1 (2 Frames) is discarded also with the option, no merge. The off-case test is unchanged and discards map 2.
- **Files modified:** `libs/slam/tests/integration/slam_test.cpp`
- **Verification:** `SlamTest.LostMapsKeptWithKeepLostMapsOption` and `SlamTest.LostMapsDiscardedWithoutLoopClosing` pass
- **Committed in:** `d177844`

**2. [Rule 3 - Blocking] `MapperAtlasTest` already existed; the cases were added to it**
- **Found during:** Task 2
- **Issue:** the plan says "a new `MapperAtlasTest` fixture" and counts 9 `TEST_F(MapperAtlasTest`; the fixture already holds 5 tests (min 10 Frames), so the count is 13, and its options cannot suit maps of one or two Frames.
- **Fix:** the eight cases went into the existing fixture, with `MapperTestAccess::SetAtlasLimits(min_frames_to_keep, max_old_maps)` to set the thresholds per test; the merge case uses `using MapperAtlasMergeTest = MapperMergeTest` (suite `MapperAtlasMergeTest`) because it needs the merge scene. Maps differ in Frame count through stereo (1 Frame), monocular initialization (2 Frames, sequence frames 17 and 24 initialize) and `GrowMonoMap`.
- **Files modified:** `libs/slam/tests/mapping/mapper_test.cpp`, `libs/slam/tests/test_access.h`
- **Verification:** all 14 cases pass, `Mapper*` 124 tests pass
- **Committed in:** `adde79d`

**3. [Rule 1 - Bug] The fixture's transaction invariant forbade a cap removal**
- **Found during:** Task 2
- **Issue:** `TakeCaptured` asserted that a no-active-map transaction removes only its own map.
- **Fix:** it now requires the removed ids to be unique (the lost map when discarded, plus the cap's); comment updated.
- **Files modified:** `libs/slam/tests/mapping/mapper_test.cpp`
- **Committed in:** `adde79d`

---

**Total deviations:** 3 auto-fixed (2 Rule 1, 1 Rule 3)
**Impact on plan:** test-side only; the behaviour and the options are as planned. `grep -c 'TEST_F(MapperAtlasTest'` prints 13 instead of 9 (8 new, 1 of the nine lives in `MapperAtlasMergeTest`).

## Issues Encountered

- The nine-case table of the plan is covered (eight in `MapperAtlasTest`, `MergeIntoBaseMapKeepsIt` in `MapperAtlasMergeTest`). `MergeIntoBaseMapKeepsIt` checks the base map stays map 1 and survives the cap, but the merged map 1 is larger than the other map, so it cannot distinguish "protected" from "largest"; `BaseMapNeverEvicted` (base map strictly smallest) is the discriminating case.
- No suspend or sleep appears in the journal for the session window; no timings are reported from this plan.

## Known Stubs

None.

## Threat Flags

None. The only new surface is the eviction inside the existing `removed_maps` path (T-03-16, T-03-17, T-03-18 mitigations are tested).

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Plan 03-08 can call `SetAsideActive()` from its reactivation path and test `MapperReactivationTest.MergedBaseMapPassesProtection` (the base map absorbed, moved to the target).
- Plan 03-14 must replace the placeholder `max_old_maps = 4` with the value derived from measured memory per kept map (never below 1) and record the evidence.
- `ATLAS-01` stays open: it is declared by the later plans of this phase (the shared-id gate leaves it unmarked).

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-11-24*

## Self-Check: PASSED

- Files: `mapper.h`, `mapper.cpp`, `mapper_merge.cpp`, `slam.cpp`, `slam.h`, `mapper_test.cpp`, `test_access.h`, `slam_test.cpp`, `DESIGN.md`, `TODO.md` exist and are committed.
- Commits `d177844`, `adde79d`, `9263851` are ancestors of HEAD; `git rev-list --count 6a871d4..HEAD` was 3 before this SUMMARY.
- Acceptance: RED logs hold the errors; both Slam tests and every `Mapper*` test pass; DESIGN has the three rows and the Atlas text; `check_all` 943 tests, 0 failed.
