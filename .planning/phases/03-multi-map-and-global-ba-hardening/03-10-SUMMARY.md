---
phase: 03-multi-map-and-global-ba-hardening
plan: 10
subsystem: tracking
tags: [relocalization, atlas, multi-map, handshake, relocalized-in-map, recently-lost]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plan 03-08: events::RelocalizedInMap and the Mapper's reactivation transaction; plan 03-09: the list Relocalize over several maps with RelocalizationResult::map_id"
provides:
  - "Tracker::SearchableMaps(): the active map when it has more than min_map_frames_to_relocalize Frames, then every other map of the Atlas above that size by ascending MapId; TryRelocalize passes it to the list Relocalize (D-10)"
  - "Entry rule D-16: a failed track enters RecentlyLost also when the active map is young if any inactive map is searchable (AnySearchableOldMap); the young map is not a search target"
  - "A winner in an inactive map B publishes events::RelocalizedInMap{map_id = the lost map, target_map = B, frame, timestamp, num_inliers}, keeps RecentlyLost and sets awaiting_reactivation_ = B (D-12, Tracker side)"
  - "The handshake: no relocalization attempt while a request is open; the wait ends on an active-map change (to B: AdoptMap and the normal path inside B), when B leaves the Atlas, or at the recently_lost_seconds timeout (final TrackingLost)"
  - "Tracker::num_reactivation_requests() (any thread); TrackerTestAccess::NumRelocalizationAttempts, AwaitingReactivation, SearchableMapIds"
  - "TrackerAtlasTest.* (9 cases at the real default min_map_frames_to_relocalize of 10); DESIGN subsection and four decisions-log rows; TSan clean"
affects: [03-11, 03-14, 03-15, tracker, atlas]

actuals:
  tokens: 12900
  tasks: 3
  commits: 3
plan_head_before: ae28465b228ab14d38984be0d1d5af0509dca2e4
plan_head_after: 657087311d82112e1ce050bb9d2467912b3b7f85

tech-stack:
  added: []
  patterns:
    - "A request/answer handshake over events only: the Tracker asks, keeps its state, and follows whatever active-map transaction the Mapper publishes; it never writes a map object or switches the active map"
    - "Tests inject extra maps through MapTransactions into the Tracker's inbox only (the Mapper ignores requests naming a map it does not know), and make a map searchable by padding it with Frames that have no observations"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/tracking/tracker.h
    - libs/slam/src/tracking/tracker.cpp
    - libs/slam/tests/tracking/tracker_test.cpp
    - libs/slam/tests/tracking/tracker_test_fixture.h
    - libs/slam/tests/test_access.h
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-10: old maps are searched during the recently-lost window only; once Lost (final) none is searched and a new map starts as today"
  - "D-16 [USER DECISION 2026-11-07]: a young active map opens the window when an old map is searchable; the boundary is strictly more than min_map_frames_to_relocalize Frames (exactly 10 is not searchable, 11 is)"
  - "Handshake: no attempts while awaiting; the flag clears on any active-map change, on the awaited map leaving the Atlas, and at the timeout"
  - "RESEARCH Open Question 5 decided: no local-map check before the request; the 50-inlier verification asks, the local-map step runs after the reactivation inside the reactivated map"

patterns-established:
  - "Pad-a-map test helper: copies of a map's first Frame without observations raise its Frame count to test size rules at the real default"

requirements-completed: []

coverage:
  - id: D1
    description: "A Tracker lost in its active map relocalizes in an inactive map, publishes one RelocalizedInMap, stays RecentlyLost, follows the Mapper's reactivation transaction and tracks in the old map (stage Relocalization)"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.RelocalizesIntoInactiveMap"
        status: pass
    human_judgment: false
  - id: D2
    description: "The young-map entry rule (D-16) at the real default and its boundary: a young active map opens the window only when an old map is searchable; exactly min_map_frames_to_relocalize Frames is not searchable, one more is"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.YoungActiveMapOpensWindowWhenOldMapSearchable"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.YoungActiveMapWithoutOldMapGoesLost"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.MapAtExactlyMinFramesNotSearchable"
        status: pass
    human_judgment: false
  - id: D3
    description: "Every exit of the request handshake: no attempts while awaiting, timeout to a final loss, another active map resumes attempts, the awaited map leaving the Atlas resumes attempts, a winner in the active map publishes no request"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.NoAttemptsWhileAwaitingReactivation"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.TimeoutWhileAwaitingGoesLost"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.OtherActiveMapChangeResumesAttempts"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.AwaitedMapRemovedResumesAttempts"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/tracker_test.cpp#TrackerAtlasTest.WinnerInActiveMapUnchanged"
        status: pass
    human_judgment: false
  - id: D4
    description: "With one map in the Atlas nothing changes: every pre-existing Tracker*, Relocalization* and PostRelocalization* case and the Slam relocalization cases pass"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "voyah_slam_tests --gtest_filter='TrackerAtlasTest.*:Tracker*:Relocalization*:PostRelocalization*' (67 tests)"
        status: pass
      - kind: other
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (971 tests, 0 failed, 1 pre-existing skip)"
        status: pass
    human_judgment: false
  - id: D5
    description: "The Tracker's request is race-free under ThreadSanitizer"
    requirement: ATLAS-01
    verification:
      - kind: other
        ref: "cmake-build-tsan: voyah_slam_tests Tracker*:Mapper*:Relocalization* (198 tests) and voyah_integration_tests SlamTest.*RelocalizesAfterBlackout:LostMaps*:*MergesMaps (6 tests), no ThreadSanitizer warning"
        status: pass
    human_judgment: false
  - id: D6
    description: "The cross-map relocalization works through the real Mapper at Slam level (a real blackout across two maps)"
    requirement: ATLAS-01
    verification: []
    human_judgment: true
    rationale: "Not in this plan: the unit tests inject the Mapper's answer by hand; the end-to-end scenario with the real Mapper is plan 03-11"

duration: 53 min
completed: 2026-12-02
status: complete
---

# Phase 3 Plan 10: Tracker relocalization into inactive maps Summary

**A lost Tracker now searches its active map and every large-enough inactive map in one attempt during the recently-lost window, opens that window for a young map when an old map is worth searching, and on a match in an old map asks the Mapper with `RelocalizedInMap` and waits for the answer without racing it.**

## Performance

- **Duration:** 53 min (about 40 of them the ThreadSanitizer build and runs)
- **Started:** 2026-12-02T05:05:28Z
- **Completed:** 2026-12-02T05:59:17Z
- **Tasks:** 3
- **Files modified:** 7

## Accomplishments

- The Tracker side of ATLAS-01 (D-10, D-12): `SearchableMaps()` feeds the list `Relocalize` of plan 03-09 (active map first, then the others by ascending `MapId`, each strictly above `min_map_frames_to_relocalize` Frames). A winner in the active map takes today's path. A winner in map B publishes `RelocalizedInMap`, keeps `RecentlyLost`, returns no pose and waits.
- The handshake: while `awaiting_reactivation_` is set no relocalization attempt runs, only the timeout check. The flag clears when the replica's active map changes (to B: `AdoptMap`, the next measurement relocalizes inside B and the Tracker is `Tracking` in B; to any other map: attempts resume), when B leaves the Atlas, or at the timeout (final `TrackingLost`).
- D-16: a failed track enters `RecentlyLost` also when the active map is young if an inactive map is searchable; the young map is not searched. Tested at the real default of 10 (RESEARCH Pitfall 6): every `TrackerAtlasTest` case pads its maps to the sizes it needs instead of lowering the threshold.
- DESIGN: subsection "Relocalization into inactive maps (ATLAS-01, Phase 3)", the state machine, the `RecentlyLost` entry bullet and the relocalizer step text updated, four decisions-log rows (D-10, D-16, handshake, Open Question 5). TODO: the item is ticked, one new item for a request the Mapper refuses.
- ThreadSanitizer clean; `check_all` 971 tests, 0 failed.

## Task Commits

1. **Task 1: tracer, the Tracker relocalizes into an inactive map and asks the Mapper** - `84f45c5` (feat)
2. **Task 2: young-map entry rule and handshake branches** - `339999b` (feat)
3. **Task 3: DESIGN and TODO** - `6570873` (docs)

**Plan metadata:** the docs commit that follows this summary.

## TDD evidence

- Task 1 RED: `TrackerAtlasTest.RelocalizesIntoInactiveMap` built and failed at run time (`requested.size()` 0, the old map was not searched); log `/tmp/claude-1000/-home-vahagn-git-voyah-slam/df9e0f52-fc13-4c48-a82f-4066afbb5b98/scratchpad/logs/03-10-red.log` (build log `03-10-red-build.log`). GREEN: `03-10-green1.log` (59 tests passed; the log has the line "Relocalized in map 5 (Frame 1000, 441 inliers) while lost in map 1: asked the Mapper to reactivate it").
- Task 2 RED: with the counter and the accessors in place but not the entry rule, 8 of the 9 cases passed and `YoungActiveMapOpensWindowWhenOldMapSearchable` failed (a young map went to a final loss); log `.../logs/03-10-task2-red.log`. The handshake cases passed at once because Task 1 had implemented those branches. To show they are not vacuous, a temporary mutation (the awaiting guard in `ProcessRecentlyLost` forced open, the clear-on-change in `ApplyEvent` disabled) made exactly `NoAttemptsWhileAwaitingReactivation`, `OtherActiveMapChangeResumesAttempts` and `AwaitedMapRemovedResumesAttempts` fail; the file was restored and rebuilt before the GREEN run. GREEN: `.../logs/03-10-task2.log` (67 tests passed).
- The tracer gate (end-of-phase mode, automated verify) was re-run after Task 1: passed, so expansion went ahead.
- Full runs: `.../logs/03-10-check_all.log`; TSan: `.../logs/03-10-tsan-build.log`, `03-10-tsan-slam.log`, `03-10-tsan-integration.log`.

## Files Created/Modified

- `libs/slam/include/voyahslam/tracking/tracker.h`, `libs/slam/src/tracking/tracker.cpp` - `SearchableMaps`, `AnySearchableOldMap`, the old-map branch of `TryRelocalize`, `PublishRelocalizedInMap`, the awaiting flag, `num_reactivation_requests()`, the attempt counter, the entry rule
- `libs/slam/tests/tracking/tracker_test.cpp` - `TrackerAtlasTest` (9 cases) with helpers that build a second scene's map through a Mapper and Tracker of their own, pad maps, inject the Mapper's answer and a map removal
- `libs/slam/tests/tracking/tracker_test_fixture.h` - the event capture records `RelocalizedInMap` (`target_map`, frame, inliers)
- `libs/slam/tests/test_access.h` - `NumRelocalizationAttempts`, `AwaitingReactivation`, `SearchableMapIds`
- `docs/DESIGN.md`, `docs/TODO.md` - as above

## Decisions Made

See key-decisions. One interpretation: the attempt counter counts attempts that searched at least one map (an empty `SearchableMaps()` returns before it), so a Tracker whose maps are all young makes no attempt and the timeout alone ends the window.

## Deviations from Plan

### Auto-fixed Issues

**1. [Task split] The attempt counter, `AnySearchableOldMap` and the test accessors landed in Task 2, as planned, but Task 1's header comment and tests already used the map list**
- **Found during:** Task 1
- **Issue:** none in behaviour; the Task 1 header text describes only D-10 and D-12, the D-16 text came with Task 2.
- **Fix:** none needed; recorded for the commit boundary.
- **Committed in:** `84f45c5`, `339999b`

**2. [Rule 3 - Blocking] A map of another scene needs its own Mapper and Tracker**
- **Found during:** Task 1 (test design)
- **Issue:** the existing `TrackerMergeTest::InjectTargetMap` builds the second map from a copy of the active map's own start Frame, so both maps hold the same scene and the winner is decided by a tie; the plan asks for B built from the scene the later measurements see and A from another scene.
- **Fix:** `FirstTransactionOf(scene)` stereo-initializes a throwaway Mapper and Tracker pair on another seed and returns the Mapper's first `MapTransaction`; the test re-labels its map id and Frame id and injects it as an inactive map. A map is made searchable by `PadMap` (Frames without observations).
- **Files modified:** `libs/slam/tests/tracking/tracker_test.cpp`
- **Verification:** `RelocalizesIntoInactiveMap` found 441 inliers in map 5 and none in map 1.
- **Committed in:** `84f45c5`

---

**Total deviations:** 2 (one test-construction blocker, one commit-boundary note). No behaviour differs from the plan.

## Issues Encountered

None. `SlamTest.MonoRelocalizesAfterBlackout` (the load-sensitive timing flake of plan 03-08) passed in the TSan run (3.8 s) and in `check_all` (1.0 s); `check_all` ran alone on the machine, with the TSan run finished first, so the load that produces the flake was absent and no repeated single runs were needed.

## Known Stubs

None.

## Threat Flags

None. T-03-24 (an in-flight request answered after the Tracker recovered elsewhere) is mitigated by no attempts while awaiting, the flag cleared on any active-map change and the three exit tests; T-03-25 (a Tracker stuck waiting) by the unchanged timeout (`TimeoutWhileAwaitingGoesLost`); T-03-26 (a race between the request and the map switch) by events only and the TSan gate. The Tracker's new publication, `RelocalizedInMap`, is the trust boundary the plan's threat model already lists.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Plan 03-11 can drive the end-to-end scenario at Slam level (a real blackout across two maps with `keep_lost_maps`): the Tracker publishes the request, the Mapper's plan 03-08 path answers, the Tracker follows. Open item for it: a request the Mapper refuses is only ended by the timeout (new TODO entry).
- Plan 03-14 measures `max_old_maps` and `max_candidates` on corridor1; the Tracker's debug log prints the candidate counts per attempt.
- ATLAS-01 stays open (shared with later plans); `requirements.ready-ids` decides the mark.

## Self-Check: PASSED

Created files: none (all modified files exist). Commits `84f45c5`, `339999b`, `6570873` are ancestors of HEAD; `git rev-list --count` from the ledger base is 3; `grep -c 'TEST_F(TrackerAtlasTest'` prints 9; `grep -n 'make_shared<events::RelocalizedInMap>'` prints tracker.cpp line 699.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-12-02*
