---
phase: 02-loop-closing-false-positive-rejection
plan: 02
subsystem: events
tags: [events, loop-closing, loop-rejected, plain-data, abi]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-01 baselines and the Phase 2 decisions (branch feat/phase2-loop-rejection)"
provides:
  - "events::LoopRejected, events::LoopRejectionReason and events::LoopKind as plain-data public types"
  - "EventType::LoopRejected (before TrackingLost, which stays last), named in MapReplica::Apply and SceneState::Apply"
  - "DESIGN events-table row and 2026-10-27 decision D-07"
affects: [02-03, 02-04, 02-05, 02-07, 02-13]

actuals:
  tokens: 6500
  tasks: 2
  commits: 2
plan_head_before: 162e44407ef4638692fe0a275ea3af68cdb41ad0
plan_head_after: d8e22ac623a330127b2817394242ab2f0f47d04a

tech-stack:
  added: []
  patterns:
    - "New event type: own header modelled on loop_detected.h, enumerator before TrackingLost, case label in each exhaustive no-default switch"

key-files:
  created:
    - libs/events/include/voyahslam/events/loop_kind.h
    - libs/events/include/voyahslam/events/loop_rejected.h
  modified:
    - libs/events/include/voyahslam/events/event_types.h
    - libs/events/include/voyahslam/events/events.h
    - libs/slam/include/voyahslam/tracking/map_replica.h
    - vizualization/src/scene_state.cpp
    - libs/events/tests/events/event_system_test.cpp
    - vizualization/tests/scene_state_test.cpp
    - docs/DESIGN.md

key-decisions:
  - "D-07: a dropped correction is announced by a new plain-data event type, not a field on an existing one; EventType::LoopRejected moves TrackingLost's numeric value (ABI change, release 0.10.0 with SOVERSION bump per D-19)"

requirements-completed: [LOOP-03]

coverage:
  - id: D1
    description: "LoopRejected is plain data with the agreed fields and defaults, ordered before TrackingLost, and travels Observable -> AsyncObserver as the same object"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "EventSystemTest.LoopRejectedTypeTag"
        status: pass
    human_judgment: false
  - id: D2
    description: "The viewer counts LoopRejected and both exhaustive switches name it without a -Wswitch warning"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "SceneStateTest.CountsLoopRejected"
        status: pass
      - kind: other
        ref: "build log of voyah_events_tests voyahviz_tests voyah_slam_tests: no Wswitch, no warning lines"
        status: pass
    human_judgment: false
  - id: D3
    description: "DESIGN records the event (events table row, section 8 decision D-07); the full suite is green"
    requirement: LOOP-03
    verification:
      - kind: integration
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (868 tests, 0 failed)"
        status: pass
    human_judgment: false

duration: 15min
completed: 2026-10-28
status: complete
---

# Phase 2 Plan 2: LoopRejected Event Summary

**A plain-data `events::LoopRejected` (with `LoopKind` and `LoopRejectionReason`) wired through the event layer, the replica and the viewer, so plan 02-03's Mapper can announce a dropped correction.**

## Accomplishments

- `loop_kind.h` (`LoopKind { Loop, Merge }`) and `loop_rejected.h` (`LoopRejectionReason { OutlierShare, TooFewObservations, EvaluationFailed, DryRun }`, `LoopRejected` with query/match map and Frame ids, the Frames' timestamps, kind, reason, outlier share after and before, the bar, observation count, `evaluated`).
- `EventType::LoopRejected` sits directly before `TrackingLost`; `events.h` includes both headers; `MapReplica::Apply` and `SceneState::Apply` list the type in their no-op groups (no `default` added, no `-Wswitch` warning).
- Tracer: a `LoopRejected` notified on an `Observable` reaches an `AsyncObserver` listener as the same object with every field intact; the viewer counts it under `EventType::LoopRejected`.
- DESIGN: events-table row after `GlobalBAFinished`, and a 2026-10-27 decisions row "LoopRejected event (D-07)".

## RED step

Before the types existed, building the two tests failed (`$LOGS/02-02-red.log`), for example:

```
event_system_test.cpp:215:51: error: 'LoopRejected' is not a member of 'voyahslam::events::EventType'; did you mean 'LoopDetected'?
event_system_test.cpp:220:31: error: 'LoopKind' has not been declared
event_system_test.cpp:221:33: error: 'LoopRejectionReason' has not been declared
```

## Task Commits

1. **Task 1: Tracer: LoopRejected from an Observable to a listener and the viewer** - `a66c7c9` (feat). Tracer gate: the end-to-end verify (build, filters, `check`) passed; expansion continued.
2. **Task 2: DESIGN row and decision D-07; full suite** - `d8e22ac` (docs). `check_all`: 868 tests, 0 failed.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug] SceneStateTest.CountsLoopRejected used a non-existent accessor**
- **Found during:** Task 1 (RED step)
- **Issue:** the test as first written called `scene.has_map()`, which SceneState does not have.
- **Fix:** "the scene still has no map" is asserted with `scene.map_ids().empty()`.
- **Files modified:** `vizualization/tests/scene_state_test.cpp`
- **Committed in:** `a66c7c9`

No other deviations. The plan's verify command was run as separate steps (build, no `Wswitch`/warning lines in the log, both gtest filters, `check`) rather than as one chained line; every check passed.

## Notes for later plans

- `tools/corridor1_runs.sh` counts the log text `Loop rejected:`; this plan adds no logging, so the column stays 0. Plan 02-03, which publishes the event, should log a line with that text or update the tool.
- No ThreadSanitizer run here: nothing publishes the event yet.
- `TrackingLost`'s numeric value moved (T-02-30); the release is 0.10.0 with a SOVERSION bump in plan 02-13.

## Known Stubs

None.

## Threat Flags

None.

## Self-Check: PASSED

- `loop_kind.h` and `loop_rejected.h` exist; DESIGN has the `LoopRejected` table row and the `LoopRejected event (D-07)` decision.
- Commits `a66c7c9` and `d8e22ac` are ancestors of HEAD on `feat/phase2-loop-rejection`.
- `LoopRejected,` precedes `TrackingLost,` in `event_types.h`; `case EventType::LoopRejected` appears once in each of `map_replica.h` and `scene_state.cpp`; `events.h` has 2 matching includes.

---
*Phase: 02-loop-closing-false-positive-rejection*
*Completed: 2026-10-28*
