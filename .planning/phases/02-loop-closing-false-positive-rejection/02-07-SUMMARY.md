---
phase: 02-loop-closing-false-positive-rejection
plan: 07
subsystem: loop-closing
tags: [loop-closing, diagnosis, events, candidate-records, loop-closer, tracer]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-02: LoopKind, EventType/LoopRejected wiring pattern; plan 02-06: the drift gate and its DriftResidual, PathMeasure"
provides:
  - "events::LoopCandidateSite, events::LoopGate, events::LoopCandidateRecord, events::LoopCandidates (loop_candidates.h); EventType::LoopCandidates after LoopRejected and before TrackingLost; no-op in MapReplica::Apply and SceneState::Apply"
  - "CommonRegionStats::records: one record per candidate (with its rejecting gate), per covisible confirmation and per later-query refinement, in evaluation order"
  - "LoopCloserOptions::publish_candidates (false by default): one LoopCandidates per query that holds at least one record, otherwise nothing reaches the Mapper's inbox"
affects: [02-08, 02-09, 02-10, 02-13]

actuals:
  tokens: 15400
  tasks: 3
  commits: 3
plan_head_before: f42c26e397aad037bf802a75be33a83e817f56b5
plan_head_after: 2fc68bc626616daa5e1aa5058418b6f19dd1a494

tech-stack:
  added: []
  patterns:
    - "A diagnosis record is filled as the gates are met (counts, then drift, then normals) and emitted once at the exit, through one emit(gate) lambda per site, so the first rejecting gate is the single point of truth"
    - "An opt-in plain-data event per unit of work (query), built from stats the free functions already return; the free functions stay pure and unaware of publishing"

key-files:
  created:
    - libs/events/include/voyahslam/events/loop_candidates.h
  modified:
    - libs/events/include/voyahslam/events/event_types.h
    - libs/events/include/voyahslam/events/events.h
    - libs/events/tests/events/event_system_test.cpp
    - libs/slam/include/voyahslam/tracking/map_replica.h
    - libs/slam/include/voyahslam/loop_closing/common_region.h
    - libs/slam/include/voyahslam/loop_closing/loop_closer.h
    - libs/slam/src/loop_closing/common_region.cpp
    - libs/slam/src/loop_closing/common_region_internal.h
    - libs/slam/src/loop_closing/loop_closer.cpp
    - libs/slam/tests/loop_closing/loop_closer_test.cpp
    - vizualization/src/scene_state.cpp
    - vizualization/tests/scene_state_test.cpp
    - docs/DESIGN.md

key-decisions:
  - "D-17: every candidate, covisible confirmation and later-query confirmation becomes one LoopCandidateRecord with identity and timestamps, the counts of each gate reached (0 for one not reached), normal pairs and disagreement, the drift residual with path length, median spacing and Frame count, and rejected_by (LoopGate::None if it passed)"
  - "D-21: records leave the LoopCloser thread as one events::LoopCandidates per query, only with LoopCloserOptions::publish_candidates; alternatives (records inside LoopDetected, a log-only path) rejected in DESIGN section 8"
  - "A confirmation carries its candidate's BoW, RANSAC, coarse and optimized counts and its own count by projection; a refinement carries only the gates it met (projection, optimized, refined projection)"
  - "Records are built in the stats whether or not they are published (a few pushes next to RANSAC); only the copy into the event and the Notify are gated by the option"

patterns-established:
  - "Test helper Harness::TakeCandidates shares one Drain() with Take(), so neither loses the other's events"

requirements-completed: [LOOP-01, LOOP-04]

coverage:
  - id: D1
    description: "Asked to (publish_candidates), the LoopCloser publishes one LoopCandidates per query that evaluated a candidate; at L0 the true return's candidate record has site Candidate, kind Loop, rejected_by None, a match in E0..E4, the BoW/RANSAC/coarse/optimized/projection counts above their bars, a drift residual with a positive path, normal pairs, and the Frames' timestamps (mono and stereo)"
    requirement: LOOP-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserTest.PublishesCandidateRecordsWhenAsked"
        status: pass
    human_judgment: false
  - id: D2
    description: "By default no LoopCandidates event is published (mono and stereo); the option's default is false"
    requirement: LOOP-01
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserTest.NoCandidateEventsByDefault, LoopCloserOptionsTest.OrbSlam3Defaults"
        status: pass
    human_judgment: false
  - id: D3
    description: "Records at all three sites: candidates, covisible confirmations (confirming_frame an earlier covisible return Frame) and later-query refinements (confirming_frame the query), loop records that reached the drift gate carry the residual"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserTest.RecordsCoverEverySite"
        status: pass
    human_judgment: false
  - id: D4
    description: "A displaced same-heading look-alike has a record with rejected_by Drift and translation >= 30 at every return L0..L4; an unmapped look-alike is stopped at Ransac, CoarseProjection, Optimized or Projection and never reaches the drift gate"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserTest.LookAlikeRecordsNameTheDriftGate"
        status: pass
    human_judgment: false
  - id: D5
    description: "LOOP-04 ordering edge: the same scene run twice gives identical record sequences, field for field"
    requirement: LOOP-04
    verification:
      - kind: unit
        ref: "loop_closer_test.cpp#LoopCloserTest.RecordsAreDeterministic"
        status: pass
    human_judgment: false
  - id: D6
    description: "EventType::LoopCandidates sits after LoopRejected and below TrackingLost with plain-data defaults; the viewer's SceneState counts it and changes nothing else"
    verification:
      - kind: unit
        ref: "libs/events/tests/events/event_system_test.cpp#EventSystemTest.LoopCandidatesTypeTag, vizualization/tests/scene_state_test.cpp#SceneStateTest.CountsLoopCandidates"
        status: pass
    human_judgment: false
  - id: D7
    description: "Whole suite green and ThreadSanitizer clean"
    verification:
      - kind: integration
        ref: "check_all: 901 tests, 0 failed (1 skipped: VocabularyEquivalenceTest); cmake-build-tsan voyah_events_tests 84 passed, voyah_slam_tests LoopCloser*:Mapper* 163 passed, voyah_integration_tests *ClosesLoop:*MergesMaps 4 passed, 0 'WARNING: ThreadSanitizer'"
        status: pass
    human_judgment: false
  - id: D8
    description: "Publishing under real threads (the Mapper's inbox receiving and ignoring LoopCandidates while the TSan integration scenes run) is not exercised: the TSan integration scenes run with the default publish_candidates = false"
    verification: []
    human_judgment: true
    rationale: "The tests drive the LoopCloser synchronously and the TSan scenes publish nothing by default; plan 02-08 publishes into the apps' inbox, and the 02-13 release gate runs the corridor1 dry run with --loop_candidates, which is where the threaded path is first exercised. Recorded as a manual release-gate step rather than a new test (project preference)."

duration: 50min
completed: 2026-10-28
status: complete
---

# Phase 2 Plan 7: Per-Candidate Records and the LoopCandidates Event Summary

**The LoopCloser now records every loop and merge candidate, covisible confirmation and later-query refinement it evaluates as plain data (counts of each gate reached, normals, drift residual with path, timestamps, and the first rejecting gate), and publishes them as one opt-in `events::LoopCandidates` per query when `publish_candidates` is set; by default nothing is published.**

## Performance

- **Duration:** 50 min
- **Started:** 2026-10-28T05:30Z (approx.)
- **Completed:** 2026-10-28
- **Tasks:** 3 (tracer, two auto)
- **Files modified:** 14 (1 created)

## Accomplishments

- **Event and enumerators (Task 1, tracer).** `loop_candidates.h` with `LoopCandidateSite`, `LoopGate` (`None, NearQuery, BowMatches, Ransac, CoarseProjection, Optimized, Projection, Drift, Normals`), `LoopCandidateRecord`, `LoopCandidates`; `EventType::LoopCandidates` after `LoopRejected`; the two exhaustive switches name it (no `-Wswitch`). The tracer slice ran end to end: `VerifyCandidates` record, `CommonRegionStats::records`, `LoopCloser::PublishCandidates` from `DetectQuery`, harness `TakeCandidates`.
- **Every site, with the gate that stopped it (Task 2).** `VerifyCandidates` emits one candidate record per exit (NearQuery through Normals, or None) and one confirmation record per covisible Frame tried (Projection, Drift, Normals or None), always after its candidate's record; `RefineCommonRegion` emits one Refinement record per call that reaches a verdict (Projection, Optimized, Projection with the refined Sim3, Drift, Normals, None).
- **Documentation (Task 3).** DESIGN: events table row, LoopCloser role bullet, a "Per-candidate records" paragraph in "Detection (LoopCloser)", and two decisions-log rows (D-17, D-21).
- **Tests.** Six in `loop_closer_test.cpp` (one extra: the default-false assertion in `OrbSlam3Defaults`), one in events, one in the viewer; the harness got `TakeCandidates()` sharing one `Drain()` with `Take()`.

## Task Commits

1. **Task 1: tracer, per-candidate records and the opt-in LoopCandidates event** - `adfa32a` (feat)
2. **Task 2: records at every site with the rejecting gate** - `6ff4f9a` (feat)
3. **Task 3: DESIGN, ThreadSanitizer, check_all** - `2fc68bc` (docs)

The RED steps are not separate commits (the plan asks for the failure logs, not RED commits): Task 1 RED was a compile failure on the missing header, Task 2 RED was `RecordsCoverEverySite` and `LookAlikeRecordsNameTheDriftGate` failing on a missing confirmation, refinement and gate-name records; the logs are in the executor scratchpad.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Test expectation] Records of candidates that fail early, and the refinement sites**
- **Found during:** Task 2 (GREEN)
- **Issue:** the plan's behavior spec said every Candidate-site record in a drifted revisit passes, Refinement records appear "at L1..L3", and every look-alike record stops at Ransac..Projection. In the scene, other database hits (region B Frames, a Frame in a covisible window) are real candidates that fail at `BowMatches` or `NearQuery`; a pending region has no confirmation at L0 (`ConfirmPending` needs one), so the refinements are at L2 and L3, and DetectPending runs only at L0 and L1.
- **Fix:** the tests assert on the records that matter: at least two passing candidates (L0, L1), at least one covisible confirmation, at least two refinements, and for the unmapped look-alike at least one verified record per return in the Ransac..Projection set (BoW rejections of other candidates are skipped). The mechanism needed no change.
- **Files modified:** libs/slam/tests/loop_closing/loop_closer_test.cpp
- **Verification:** the six record tests pass
- **Committed in:** 6ff4f9a

**2. [Rule 3 - Blocking] First TSan chain stopped after the build**
- **Found during:** Task 3
- **Issue:** a `pkill -f` meant to restart the chain matched its own wrapper, so the build finished but no test ran.
- **Fix:** ran the three TSan test binaries by hand against the finished build.
- **Files modified:** none
- **Verification:** logs `02-07-tsan-{events,slam,integration}.log`, zero `WARNING: ThreadSanitizer`

---

**Total deviations:** 2 auto-fixed (1 test expectation, 1 tooling). **Impact:** none on the library; the recorded behavior is the plan's mechanism.

## Issues Encountered

None open. `SlamTest.StereoRelocalizesAfterBlackout` (known flaky) passed in `check_all`.

## Known Stubs

None.

## Threat Flags

None. T-02-16 is mitigated as planned (`NoCandidateEventsByDefault`, one event per query only when there are records). T-02-17 accepted: records hold ids and residuals, no pointers into map objects.

## Next Phase Readiness

Plan 02-08 can write `LoopCandidates` to CSV in the apps (timestamps are in the records, not only Frame ids). Plan 02-09 reads the drift residuals of true returns against look-alikes from the records. The `voyah_jni` marshaller ignores the new type; the numeric value of `TrackingLost` moved again (folded into the 0.10.0 ABI bump, D-19).

## Self-Check: PASSED

- Created file present: libs/events/include/voyahslam/events/loop_candidates.h
- Commits adfa32a, 6ff4f9a, 2fc68bc are ancestors of HEAD
- Acceptance criteria: `LoopCandidates,` after `LoopRejected,` and before `TrackingLost,` in event_types.h; `case EventType::LoopCandidates` once in map_replica.h and scene_state.cpp; `bool publish_candidates = false` in common_region.h; `LoopCandidateSite::Refinement` in common_region.cpp (1); DESIGN has the events-table row and the D-21 row; both new loop tests and every LoopCloser test pass
- Verification: `check` 860 tests passed; `check_all` 901 tests, 0 failed; TSan clean
