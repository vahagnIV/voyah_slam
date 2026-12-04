---
phase: 03-multi-map-and-global-ba-hardening
plan: 09
subsystem: tracking
tags: [relocalization, atlas, multi-map, candidate-cap, projection-matcher, scale-gate]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plan 03-08: kept maps, RelocalizedInMap event and Mapper reactivation (the consumer of a relocalization into an old map)"
provides:
  - "tracking::Relocalize over a list of RelocalizationMap{map_id, replica}: one BoW transform, one database query per map, per-map grouping, a global cut against the best group score over all maps, a global ranking and the max_candidates cap; each candidate carries its map's replica through SearchByBoW, OptimizeMatchedPose and SearchFromFrame (D-11)"
  - "RelocalizationResult::map_id (the winner's map) and num_candidates_before_cap (the D-11 measurement input); the single-replica Relocalize keeps its signature and delegates with one map"
  - "RelocalizationCandidateGroups and SelectRelocalizationCandidates: the grouping and the cross-map cut, rank and cap as pure, tested functions; RelocalizationCandidates is now the one-map composition of them"
  - "RelocalizationOptions::max_candidates (10); the Tracker constructor throws std::invalid_argument for 0; the Tracker debug log prints candidates before and after the cap"
  - "features::SearchFromFrame scale-distance gate (D-15): ORB-SLAM3's 0.8 x min / 1.2 x max invariance distance, inclusive, scale_slack"
affects: [03-10, 03-14, tracker, atlas]

actuals:
  tokens: 14200
  tasks: 3
  commits: 3
plan_head_before: 9faa8d9278c7a6f51228df4303665aa73a345ab6
plan_head_after: 43c02bfd24b449d35a59002ec435199c877f3eec

tech-stack:
  added: []
  patterns:
    - "Cross-map ranking as a pure function over per-map group lists (SelectRelocalizationCandidates), so the cut, cap, boundary and tie rules are unit-tested without a Tracker"
    - "A relocalization candidate carries a pointer to its map's replica; nothing downstream assumes a single replica"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/tracking/relocalizer.h
    - libs/slam/src/tracking/relocalizer.cpp
    - libs/slam/include/voyahslam/tracking/tracker.h
    - libs/slam/src/tracking/tracker.cpp
    - libs/slam/tests/tracking/relocalization_test.cpp
    - libs/algs/include/voyahslam/features/projection_matcher.h
    - libs/slam/tests/features/projection_matcher_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-11: groups of all maps are cut against the best group score over all maps and ranked together; only the first max_candidates (10, unmeasured until plan 03-14) are verified; equal scores keep the list's map order, then the hits' order, so the caller decides ties (the Tracker will pass the active map first)"
  - "BoW group scores of different maps compare directly (a sum of bow::Score of the same query against Frames' own BowVectors); recorded as a backstop truth, not tested separately"
  - "D-15: SearchFromFrame has the FuseMatches / SearchBySim3Projection scale-distance formula; scale_slack now names both users"
  - "RelocalizationMap carries its MapId explicitly (the list form needs it for a replica that is not the Tracker's active one); the single-replica form passes replica.map_id()"

patterns-established:
  - "max_candidates is validated in the Tracker constructor (as max_old_maps in the Mapper constructor), not in the relocalizer"

requirements-completed: []

coverage:
  - id: D1
    description: "One relocalization over two maps finds the measurement's place in the inactive map and names it (map_id), in either list order; the other map alone does not hold it"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationTest.RelocalizesInInactiveMap"
        status: pass
    human_judgment: false
  - id: D2
    description: "The cut is global, the cap bounds the verified candidates across maps, ties keep the list order, a group at exactly the ratio is kept, exactly max_candidates groups are all kept"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationCandidatesTest.GlobalCutDropsWeakMapGroups"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationCandidatesTest.ExactlyMaxCandidatesAllKept"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationCandidatesTest.EqualScoresKeepListOrder"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationTest.CapVerifiesTopGroupsAcrossMaps"
        status: pass
    human_judgment: false
  - id: D3
    description: "max_candidates defaults to 10 and a Tracker with 0 throws std::invalid_argument"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationOptionsTest.SpecDefaults"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#TrackerOptionsTest.ZeroMaxCandidatesThrows"
        status: pass
    human_judgment: false
  - id: D4
    description: "SearchFromFrame rejects a projected point outside the scale-distance window and accepts it at the inclusive bounds"
    verification:
      - kind: unit
        ref: "libs/slam/tests/features/projection_matcher_test.cpp#SearchFromFrameTest.ScaleGateRejectsTooNearPoint"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/features/projection_matcher_test.cpp#SearchFromFrameTest.ScaleGateRejectsTooFarPoint"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/features/projection_matcher_test.cpp#SearchFromFrameTest.ScaleGateAcceptsAtBounds"
        status: pass
    human_judgment: false
  - id: D5
    description: "The default value 10 of max_candidates is a reasonable cap on real data"
    verification: []
    human_judgment: true
    rationale: "The value is the TODO's example and RESEARCH A5, not measured; plan 03-14 re-derives it from the corridor1 candidate counts the Tracker's debug log now prints"

duration: 13 min
completed: 2026-12-02
status: complete
---

# Phase 3 Plan 09: Relocalization over several maps and the scale gate Summary

**One relocalization attempt searches every given map together, cuts and ranks candidates globally, verifies only the top 10 groups and names the winning map; SearchFromFrame gains ORB-SLAM3's scale-distance gate.**

## Performance

- **Duration:** 13 min
- **Started:** 2026-12-02T04:50:13Z
- **Completed:** 2026-12-02T05:03:38Z
- **Tasks:** 3
- **Files modified:** 9

## Accomplishments

- The relocalizer side of ATLAS-01 (D-11): the list `Relocalize` queries each map's Frame database with the same BowVector, groups per map, cuts against the best group score over all maps, ranks all groups and verifies the first `max_candidates`. The winner's map is in `RelocalizationResult::map_id`. Every existing single-replica test passes unchanged.
- The cap logic is a pure function (`SelectRelocalizationCandidates`) with tests for the global cut, the boundary (exactly N groups kept, N + 1 drops the lowest, a group at exactly 0.75 x best kept) and the tie order (maps in list order).
- The Tracker rejects `max_candidates == 0` and logs candidates before and after the cap per attempt, the input of the plan 03-14 re-derivation.
- D-15: `SearchFromFrame` skips projected points outside [(1 - scale_slack) min, (1 + scale_slack) max]; the header comment, DESIGN and TODO are updated.
- Full suite: `check_all` 962 tests passed (one pre-existing skip, `VocabularyEquivalenceTest.MatchesDbow2OnCorridorFrames`), including the integration relocalization tests.

## Task Commits

1. **Task 1: tracer, relocalization over two maps** - `3c2f22e` (feat)
2. **Task 2: global cut and candidate cap** - `5e079e9` (feat)
3. **Task 3: scale-distance gate; DESIGN and TODO** - `43c02bf` (feat)

**Plan metadata:** the docs commit that follows this summary.

## TDD evidence

- Task 1 RED: `RelocalizesInInactiveMap` did not compile (`RelocalizationMap` undeclared); log `/tmp/claude-1000/-home-vahagn-git-voyah-slam/df9e0f52-fc13-4c48-a82f-4066afbb5b98/scratchpad/logs/03-09-red.log`.
- Task 2 RED: the new tests did not compile (`max_candidates` missing, `SelectRelocalizationCandidates` with too many arguments); log `.../logs/03-09-task2-red.log`.
- Task 3 RED: the three gate tests ran and failed (the rejection assertions returned 1 match; the at-bound accept assertions passed before the gate); log `.../logs/03-09-task3-red.log`.
- GREEN logs: `03-09-green1.log`, `03-09-task2.log`, `03-09-task3.log`; the full run is `03-09-check_all.log`.
- The tracer gate (end-of-phase mode, automated verify) was re-run after Task 1: passed, so expansion went ahead.

## Files Created/Modified

- `libs/slam/include/voyahslam/tracking/relocalizer.h` - `RelocalizationMap`, `RelocalizationGroup`, `RelocalizationCandidateRef`, `RelocalizationSelection`, the grouping and selection functions, the list `Relocalize`, `max_candidates`, the two new result fields.
- `libs/slam/src/tracking/relocalizer.cpp` - per-map query and grouping, global selection, candidates that carry their replica; the one-map form delegates.
- `libs/slam/include/voyahslam/tracking/tracker.h`, `libs/slam/src/tracking/tracker.cpp` - `max_candidates` validation; the debug log of the counts.
- `libs/algs/include/voyahslam/features/projection_matcher.h` - the scale-distance gate and its comments.
- `libs/slam/tests/tracking/relocalization_test.cpp`, `libs/slam/tests/features/projection_matcher_test.cpp` - the tests listed in the coverage block.
- `docs/DESIGN.md`, `docs/TODO.md` - the cross-map search, the gate, two decisions-log rows, two ticked TODO items.

## Decisions Made

See key-decisions. DESIGN got two decisions-log rows (D-11 and D-15) and the "Relocalization" steps 2 and 6 text.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 3 - Blocking] Gate tests as `SearchFromFrameTest` members, with a test-local tolerance**
- **Found during:** Task 3
- **Issue:** The plan asks for "points at exactly 0.8 x min_distance and 1.2 x max_distance". The distance is computed through `T_cw.Inverse().translation()` and a norm, so bit-exact equality with `(1 - slack) * min` cannot be set up.
- **Fix:** `ScaleGateAcceptsAtBounds` places the point 1e-9 (relative) inside each bound (matched) and 1e-9 outside (not matched), which pins the bound to nine digits; the implementation uses inclusive comparisons (`<` and `>` reject). The rejection tests also run a control with `scale_slack = 100` to show the gate, not another filter, rejects.
- **Files modified:** `libs/slam/tests/features/projection_matcher_test.cpp`
- **Committed in:** `43c02bf`

**2. [Task split] `SelectRelocalizationCandidates` introduced in Task 1 without the cap parameter**
- **Found during:** Task 1
- **Issue:** The plan introduces the extraction in Task 2, but Task 1's cut and ranking over several maps need the same code.
- **Fix:** Task 1 added `SelectRelocalizationCandidates(per_map, ratio)`; Task 2 added the `max_candidates` argument and the field. No behaviour differs from the plan.
- **Committed in:** `3c2f22e`, `5e079e9`

---

**Total deviations:** 2 (1 Rule 3 test tolerance, 1 task-boundary placement). No existing SearchFromFrameTest case needed a changed reference distance.

## Issues Encountered

None. `SlamTest.MonoRelocalizesAfterBlackout` (the load-sensitive timing flake from 03-08) passed in `check_all`.

## Known Stubs

None.

## Threat Flags

None. T-03-22 (candidate explosion) is mitigated by the cap after the global cut plus the constructor validation; T-03-23 by the unchanged 50-inlier verification and the new scale gate.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Plan 03-10 can pass the active map first and the old maps by ascending `MapId` to the list `Relocalize`, and send `RelocalizedInMap` when `result.map_id` is not the active map.
- Plan 03-14 re-derives `max_candidates` from the corridor1 counts (`num_candidates_before_cap`, `num_candidates` in the Tracker debug log).
- ATLAS-01 stays open (shared with later plans); `requirements.ready-ids` reported 0 of 1 ready.

## Self-Check: PASSED

Created files: none (all modified files exist). Commits `3c2f22e`, `5e079e9`, `43c02bf` are ancestors of HEAD; `git rev-list --count` from the ledger base is 3.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-12-02*
