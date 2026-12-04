---
phase: 03-multi-map-and-global-ba-hardening
plan: 08
subsystem: mapping
tags: [atlas, mapper, events, relocalization, reactivation, relocalized-in-map, slot-padding]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plan 03-07: Mapper::SetAsideActive(), base_map_, max_old_maps cap, keep_lost_maps (kept inactive maps exist)"
provides:
  - "events::RelocalizedInMap (relocalized_in_map.h) and EventType::RelocalizedInMap before TrackingLost (D-17): the Tracker's plain-data request to reactivate an old map; ABI change, released as 0.11.0 in plan 03-15"
  - "Mapper::OnRelocalizedInMap / ActivateExisting: a request whose map_id is the active map and whose target is a live inactive map sets the lost map aside by today's rule (kept or discarded, then the cap with the target protected), makes the target active and publishes one ordinary MapTransaction (active_map = target, removed_maps = the maps dropped); stale or invalid requests change and publish nothing (D-12, Mapper side)"
  - "Mapper::num_reactivations() (any thread)"
  - "Slot padding in AddKeyFrame: the first Frame added to a reactivated map takes its slot id - first_slot, the slots in between stay empty (RESEARCH Pitfall 4)"
  - "A RelocalizedInMap supersedes queued FrameTracked of the lost map in the same batch"
affects: [03-10, 03-15, atlas, tracker, voyah_jni]

actuals:
  tokens: 13000
  tasks: 3
  commits: 3
plan_head_before: 3994b0e7c0d4f119bdb0acde72e7715821e69e0b
plan_head_after: 03516dde9743439f1e8002ec9a02b7a2b9b831d8

tech-stack:
  added: []
  patterns:
    - "A reactivation reuses the existing transaction contract: AtlasReplica::Apply already drops removed_maps and takes active_map, so no new transaction field was needed"
    - "SetAsideActive takes an optional incoming map that counts as active for the cap and is never evicted"

key-files:
  created:
    - libs/events/include/voyahslam/events/relocalized_in_map.h
  modified:
    - libs/events/include/voyahslam/events/event_types.h
    - libs/events/include/voyahslam/events/events.h
    - libs/slam/include/voyahslam/tracking/map_replica.h
    - vizualization/src/scene_state.cpp
    - libs/events/tests/events/event_system_test.cpp
    - vizualization/tests/scene_state_test.cpp
    - libs/slam/include/voyahslam/mapping/mapper.h
    - libs/slam/src/mapping/mapper.cpp
    - libs/slam/tests/mapping/mapper_test.cpp
    - libs/slam/tests/test_access.h
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-17 (user, 2026-11-07): a dedicated plain-data RelocalizedInMap event, not a reuse of FrameTracked; EventType::RelocalizedInMap sits before TrackingLost (ABI change, 0.11.0 with a SOVERSION bump and a voyah_jni note in plan 03-15)"
  - "D-12 (Mapper side): the lost map is set aside by today's rule through SetAsideActive; the target is passed as `incoming` so the cap counts it as active and never evicts it"
  - "Slot padding resizes the slot vector with empty optionals up to the new Frame's id; the assert stays for a lower id"
  - "D-14 rest: a merge that absorbs a reactivated base map hands the protection to its target (the move itself came with plan 03-07; proven here)"

requirements-completed: []

coverage:
  - id: D1
    description: "RelocalizedInMap is plain data, keeps its numeric place before TrackingLost, round-trips through an Observable as the same object, and every exhaustive switch names it"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/events/tests/events/event_system_test.cpp#EventSystemTest.RelocalizedInMapTypeTag"
        status: pass
      - kind: unit
        ref: "vizualization/tests/scene_state_test.cpp#SceneStateTest.CountsRelocalizedInMap"
        status: pass
    human_judgment: false
  - id: D2
    description: "The Mapper reactivates a kept map on a valid request, sets the lost map aside by today's rule and the cap, and ignores stale or invalid requests"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationTest.ReactivatesKeptMapAndSetsActiveAside"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationTest.YoungActiveMapIsDiscarded"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationTest.CapAppliesOnReactivation"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationTest.IgnoresStaleRequest"
        status: pass
    human_judgment: false
  - id: D3
    description: "The first Frame of a reactivated map lands in its slot (Pitfall 4); a queued FrameTracked of the lost map is superseded; replicas follow the reactivation"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationTest.NewFrameInReactivatedMapGetsItsSlot"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationTest.SupersedesQueuedFrameTrackedOfLostMap"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationTest.ReplicaFollowsReactivation"
        status: pass
    human_judgment: false
  - id: D4
    description: "A base map reactivated and then absorbed by a merge hands its protection to the merge target, which the cap then never evicts"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperReactivationMergeTest.MergedBaseMapPassesProtection"
        status: pass
    human_judgment: false
  - id: D5
    description: "The change is race-free under ThreadSanitizer and the whole suite is green"
    requirement: ATLAS-01
    verification:
      - kind: other
        ref: "cmake-build-tsan: voyah_events_tests (85 tests) and voyah_slam_tests Mapper*:AtlasReplica*:Tracker* (183 tests), no ThreadSanitizer warning"
        status: pass
      - kind: other
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (953 tests, 100% passed on the second run; see Issues Encountered)"
        status: pass
    human_judgment: false

duration: 18 min (continuation executor only; the first executor's time, lost with the reboot, is not included)
completed: 2026-12-02
status: complete
---

# Phase 3 Plan 08: RelocalizedInMap and Mapper reactivation Summary

**The Tracker can now ask the Mapper to make an old map active again: a plain-data `RelocalizedInMap` event, and a Mapper path that sets the lost map aside by today's rule, activates the kept one, pads the Frame slots and tells every replica with one ordinary `MapTransaction` (no new transaction field).**

## Performance

- **Duration:** 18 min for this continuation executor (Task 2 finished, Task 3 and close-out); the first executor's time is not recorded
- **Started:** 2026-12-02T04:29:38Z (continuation)
- **Completed:** 2026-12-02T04:48Z
- **Tasks:** 3
- **Files modified:** 13 (1 created)

## Accomplishments

- `events::RelocalizedInMap` (`map_id` = the map the Tracker was lost in, `target_map`, `frame`, `timestamp`, `num_inliers`) and `EventType::RelocalizedInMap` directly before `TrackingLost`; `MapReplica::Apply` and `SceneState::Apply` name it as a no-op, the Mapper as a real case; no switch-coverage warning.
- `Mapper::OnRelocalizedInMap` honours a request only when `map_id` is the active map and the target is another live map; it sets the lost map aside through `SetAsideActive(target)` (kept with at least `min_frames_to_keep` Frames else discarded; the cap counts the target as active and never evicts it), `ActivateExisting` switches the active map and its counters, and one `MapTransaction` built after the switch carries `active_map = target` and `removed_maps`. `num_reactivations()` counts it.
- `AddKeyFrame` pads the slot vector, so the first Frame of a reactivated map (an id far above the map's slots) is found by `FindRecord`; parents, root and older Frames are unchanged.
- A queued `FrameTracked` of the lost map is superseded by a `RelocalizedInMap`, like by a final `TrackingLost`.
- DESIGN: events-table row, "Reactivating an old map (ATLAS-01, Phase 3)" paragraph in the Mapper text, three §8 rows (D-17 with the user-decision mark, D-12, padded slots).
- ThreadSanitizer clean on `voyah_events_tests` (85) and `voyah_slam_tests` `Mapper*:AtlasReplica*:Tracker*` (183, includes the new cases).

## Task Commits

1. **Task 1: RelocalizedInMap event (D-17)** - `a91bdb6` (feat; tracer, committed by the first executor)
2. **Task 2: the Mapper reactivates a kept map on request (D-12)** - `bb8456c` (feat; implementation and tests were left uncommitted by the first executor and reviewed, completed and committed here)
3. **Task 3: DESIGN, TSan, full suite** - `03516dd` (docs)

**Plan metadata:** the docs commit that adds this SUMMARY, STATE and ROADMAP.

## Files Created/Modified

- `libs/events/include/voyahslam/events/relocalized_in_map.h` - the request event (plain data)
- `libs/events/include/voyahslam/events/event_types.h`, `events.h` - the enumerator and the include
- `libs/slam/include/voyahslam/tracking/map_replica.h`, `vizualization/src/scene_state.cpp` - no-op cases
- `libs/slam/include/voyahslam/mapping/mapper.h`, `libs/slam/src/mapping/mapper.cpp` - `OnRelocalizedInMap`, `ActivateExisting`, `SetAsideActive(incoming)`, `num_reactivations()`, supersede rule, slot padding
- `libs/slam/tests/mapping/mapper_test.cpp`, `libs/slam/tests/test_access.h` - `MapperReactivationTest.*`, `MapperReactivationMergeTest.MergedBaseMapPassesProtection`, `MapperTestAccess::Root`, a relaxed per-transaction invariant in the atlas fixture
- `libs/events/tests/events/event_system_test.cpp`, `vizualization/tests/scene_state_test.cpp` - Task 1 tests
- `docs/DESIGN.md`, `docs/TODO.md` - design text; one TODO for a load-dependent flake

## Decisions Made

See key-decisions. D-17 is a user decision of 2026-11-07, recorded with that mark in DESIGN §8.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 3 - Blocking] `SetAsideActive` takes an optional `incoming` map**
- **Found during:** Task 2 (reviewing the previous executor's work)
- **Issue:** the plan says the lost map is set aside through `SetAsideActive` and the target must survive the cap; with the target still inactive and in `maps_`, the cap could evict the target (the smallest non-base map) and would count it as inactive. The plan text did not say how.
- **Fix:** `SetAsideActive(std::optional<MapId> incoming = std::nullopt)` counts the incoming map as active and skips it as a victim; `CapAppliesOnReactivation` covers the case where the target is the smallest map.
- **Files modified:** libs/slam/include/voyahslam/mapping/mapper.h, libs/slam/src/mapping/mapper.cpp
- **Verification:** `MapperReactivationTest.CapAppliesOnReactivation`; existing `MapperAtlasTest` cap cases unchanged and passing.
- **Committed in:** bb8456c

**2. [Rule 3 - Blocking] The atlas fixture's per-transaction invariant allowed no removed maps for an active-map transaction**
- **Found during:** Task 2
- **Issue:** `MapperAtlasTest`'s checker required `removed_maps` empty whenever `active_map` is set; a reactivation legitimately removes the discarded and evicted maps.
- **Fix:** it now requires that the active map is not among the removed ones and that each id is removed once.
- **Files modified:** libs/slam/tests/mapping/mapper_test.cpp
- **Committed in:** bb8456c

**3. [Naming] `MergedBaseMapPassesProtection` lives in `MapperReactivationMergeTest`, not `MapperReactivationTest`**
- **Found during:** Task 2
- **Issue:** the case needs the `MapperMergeTest` scene fixture (a merge scene), while the other seven use the `MapperAtlasTest`-derived fixture; gtest does not allow two fixtures under one suite name.
- **Fix:** a small `MapperReactivationMergeTest : MapperMergeTest` suite. The plan's literal filter `MapperReactivationTest.*` does not select it; `MapperReactivation*` does, and `check`/`check_all` run it.
- **Files modified:** libs/slam/tests/mapping/mapper_test.cpp
- **Committed in:** bb8456c

---

**Total deviations:** 3 (2 blocking fixes, 1 naming)
**Impact on plan:** none on the behaviour or the interfaces; deviation 1 is the natural way to protect the target.

## TDD Gate Compliance

- **Task 1 (tracer):** the RED log (`03-08-red.log`) and the verify build logs were lost: the first executor died with an API network error and the laptop then rebooted, which cleared the scratchpad. The RED step for Task 1 is therefore not evidenced by a saved log; the commit `a91bdb6` exists and both tests pass now (`EventSystemTest.RelocalizedInMapTypeTag`, `SceneStateTest.CountsRelocalizedInMap` in `check_all`).
- **Task 2:** the first executor's RED log was lost the same way. RED was reproduced here: the implementation files (`mapper.h`, `mapper.cpp`) were restored to `HEAD` (the working-tree versions were backed up to the scratchpad first and restored byte-identical afterwards, checked with a diff), the test binary was built and failed to compile (8 errors such as "no member named `num_reactivations`", in `$LOGS/03-08-mapper-red.log`). This is a compile-error RED, not an assertion RED: the tests cannot run without the API, so it shows that the tests depend on the new code, not that each assertion fails for the planned reason. Then the implementation was restored and the same tests built and passed (`03-08-mapper-green.log`).
- The test and implementation of Task 2 are in one commit (`bb8456c`), because they were left together uncommitted; there is no separate `test(03-08)` RED commit.

## Issues Encountered

- `SlamTest.MonoRelocalizesAfterBlackout` failed once in the first `check_all` run (error 0.1555 against the 0.1397 bound; the test took 1.7 s under the parallel load against 0.65 s alone). It passed 6 of 6 alone and the second `check_all` ran 953 of 953 green. The Tracker does not publish `RelocalizedInMap` yet, so the reactivation path is not involved. Recorded in `docs/TODO.md` (Relocalization) as a probable load-dependent timing flake.
- `VocabularyEquivalenceTest.MatchesDbow2OnCorridorFrames` is reported as skipped by ctest (not caused by this plan).
- The TSan build prints the existing `-Wtsan` warnings about `atomic_thread_fence`; they are not new.
- The first executor died mid-Task 2; the uncommitted work was reviewed line by line against the plan and kept as written (only a duplicate blank line was removed).

## User Setup Required

None - no external service configuration required.

## Known Stubs

None.

## Threat Flags

None beyond the plan's threat model (T-03-19 mitigated by the `IsActive(map_id)` and live-inactive-target checks and `IgnoresStaleRequest`; T-03-20 by the slot padding and `NewFrameInReactivatedMapGetsItsSlot` in the Debug build; T-03-21 is for plan 03-15: the SOVERSION bump and the voyah_jni note).

## Next Phase Readiness

- The Mapper side of D-12 and D-17 is complete; plan 03-10 teaches the Tracker to publish `RelocalizedInMap` (and the handshake that avoids a stale request).
- ATLAS-01 stays open: plan 03-10 (and later plans) also declare it (`requirements.ready-ids` reported 0 of 1 ready).
- Plan 03-15 owns the 0.11.0 release note: `TrackingLost` shifts by one in `EventType` (SOVERSION bump, voyah_jni note).

## Self-Check: PASSED

- `libs/events/include/voyahslam/events/relocalized_in_map.h`: FOUND
- commits `a91bdb6`, `bb8456c`, `03516dd`: FOUND on `feat/phase3-gba-atlas`
- acceptance criteria re-run: the enumerator sits between `LoopCandidates,` and `TrackingLost,` (lines 17-19 of `event_types.h`); one `case EventType::RelocalizedInMap` in each of `map_replica.h` and `scene_state.cpp`; `case events::EventType::RelocalizedInMap` in `mapper.cpp` line 134; the DESIGN greps (`| \`RelocalizedInMap\` |`, `asks the Mapper with a new event (D-17)`, `(D-12)`) print; `check_all` 953 of 953 passed (second run); TSan logs hold no ThreadSanitizer warning.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-12-02*
