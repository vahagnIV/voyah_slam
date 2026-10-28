---
phase: 02-loop-closing-false-positive-rejection
plan: 04
subsystem: loop-closing
tags: [loop-closing, loop-rejected, region-memory, candidate-suppression, loop-closer]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-02: events::LoopRejected, LoopRejectionReason, LoopKind; plan 02-03: the Mapper publishes LoopRejected for loops"
provides:
  - "LoopCloser::OnLoopRejected: validates a LoopRejected, drops the pending region of its kind in the rejected window, remembers the region, resets last_loop_epoch_"
  - "Candidate suppression in DetectRegions: candidates of a remembered region's kind in its window are erased before verification when the query is the rejected query or covisible with it"
  - "LoopCloserOptions::max_rejected_regions (256), QueryStats::rejections_received / suppressed_candidates, both in the Stop() summary line"
  - "detail::WindowOf shared by the candidate gates and the LoopCloser"
affects: [02-05, 02-07, 02-09, 02-10]

actuals:
  tokens: 6400
  tasks: 3
  commits: 3
plan_head_before: 40f212abdd6fa9a4f41d258e547e4c38d4b5976a
plan_head_after: cccf7d0455eaa1f095d32295b5b16220a44ac693

tech-stack:
  added: []
  patterns:
    - "Bounded FIFO memory of plain-data records (kind, match map, window set, query) on the worker thread; no lock, no shared state"
    - "Input validation of a plain-data event at the consumer: ignore and log at debug, remember nothing"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/loop_closing/common_region.h
    - libs/slam/include/voyahslam/loop_closing/loop_closer.h
    - libs/slam/src/loop_closing/common_region.cpp
    - libs/slam/src/loop_closing/common_region_internal.h
    - libs/slam/src/loop_closing/loop_closer.cpp
    - libs/slam/tests/loop_closing/loop_closer_test.cpp
    - libs/slam/tests/test_access.h
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-07 (LoopCloser side): the memory is (kind, match map, match Frame window, rejected query), a FIFO of max_rejected_regions (256), not tied to the map epoch"
  - "A candidate is suppressed only for the rejected query or a Frame covisible with it, so a look-alike persisting over many queries stays quiet while a later, unrelated return is searched"
  - "DryRun and malformed rejections are ignored (nothing remembered); a remembered rejection resets last_loop_epoch_"

requirements-completed: []

coverage:
  - id: D1
    description: "A LoopRejected drops the pending loop region and the region is not published again from the following queries (mono and stereo, seeds 1..5); rejections_received 1, suppressed_candidates above 0"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserTest.RejectedRegionIsNotPublishedAgain"
        status: pass
    human_judgment: false
  - id: D2
    description: "A DryRun rejection is ignored, so a dry run keeps measuring every true return and look-alike"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserTest.DryRunRejectionDoesNotSuppress"
        status: pass
    human_judgment: false
  - id: D3
    description: "A rejection of another region (region B's window) leaves the loop with region A published at L3"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserTest.RejectionOfOtherRegionKeepsLoop"
        status: pass
    human_judgment: false
  - id: D4
    description: "Malformed rejections (NaN or infinite share, unknown map, unknown match Frame, kind against map ids) are ignored and remembered nowhere (T-02-07)"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserTest.InvalidRejectionIgnored"
        status: pass
    human_judgment: false
  - id: D5
    description: "The memory is a bounded FIFO: with max_rejected_regions 2 the oldest region is forgotten and its loop is published again (T-02-08)"
    requirement: LOOP-03
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserTest.RejectedRegionMemoryIsBounded"
        status: pass
    human_judgment: false
  - id: D6
    description: "A merge rejection drops the pending merge region only; the pending loop region keeps confirming and its loop is published alone"
    requirement: MERGE-01
    verification:
      - kind: unit
        ref: "libs/slam/tests/loop_closing/loop_closer_test.cpp#LoopCloserMergeTest.RejectedMergeKeepsPendingLoop"
        status: pass
    human_judgment: false
  - id: D7
    description: "ThreadSanitizer: no data race with the LoopCloser consuming LoopRejected; the whole suite stays green"
    requirement: LOOP-03
    verification:
      - kind: other
        ref: "cmake-build-tsan: voyah_slam_tests LoopCloser*:Mapper* 141 passed, voyah_integration_tests SlamTest.*ClosesLoop:*MergesMaps 4 passed, 0 'WARNING: ThreadSanitizer'; check_all 877 tests, 0 failed"
        status: pass
    human_judgment: false
  - id: D8
    description: "Whether the memory silences the real look-alike on corridor1 (Frames 2215-2236 against 692-807) without silencing a true return is not measured by this plan"
    requirement: LOOP-03
    verification: []
    human_judgment: true
    rationale: "Needs the corridor1 dry run and acceptance runs of plans 02-09 / 02-10 with a real Mapper rejecting; the synthetic scenes only show the mechanism"

duration: 50min
completed: 2026-10-28
status: complete
---

# Phase 2 Plan 4: LoopCloser Rejection Memory Summary

**The LoopCloser now consumes `LoopRejected`: it drops the pending region of that kind in the rejected window, remembers (kind, match map, window, query) in a bounded FIFO, and erases later candidates of that region for the rejected query and its covisible Frames before any RANSAC, so a persistent look-alike is no longer published every few queries.**

## Accomplishments

- `LoopCloser::OnLoopRejected` (dispatched in `ApplyEvent` before the MapTransaction filter): ignores `DryRun`; validates that the kind agrees with the map ids (loop: one map, merge: two), both maps and the match Frame exist, and both outlier shares are finite (otherwise a debug line `LoopRejected for Frame Q / Frame M ignored: <why>` and nothing remembered); stores a `RejectedRegion`; drops the pending slot of that kind when its match map is the region's and its match Frame is in the window; resets `last_loop_epoch_`; counts `rejections_received`; logs at info `Rejected <loop|merge> region of Frame M (map X) for query Q: ...`.
- `DetectRegions` computes the query's neighbourhood (the query plus all its covisible Frames) once, only when something is remembered, and `std::erase_if`s the loop and merge candidate lists with `IsSuppressed` before `DetectPending`. Only the lists that will actually be verified are filtered, so `suppressed_candidates` counts real avoided verifications.
- `detail::WindowOf` moved into `common_region_internal.h` unchanged so the rejected window is computed exactly as the candidate gates compute theirs.
- `LoopCloserOptions::max_rejected_regions = 256` (oldest forgotten first); `QueryStats::rejections_received` / `suppressed_candidates`; the `Stop()` summary line reports both.
- Tests (six new, plus `max_rejected_regions == 256` in `OrbSlam3Defaults`): `RejectedRegionIsNotPublishedAgain` (mono and stereo, seeds 1..5), `DryRunRejectionDoesNotSuppress`, `RejectionOfOtherRegionKeepsLoop`, `InvalidRejectionIgnored` (seven malformed variants), `RejectedRegionMemoryIsBounded`, `LoopCloserMergeTest.RejectedMergeKeepsPendingLoop` (seeds 1..5). Test helpers: `Harness::PublishRejected`, `MakeRejection`, `LoopCloserTestAccess::NumRejectedRegions` / `PendingMatchFrame`.
- DESIGN: component text, the "Detection (LoopCloser)" bullet, and a dated section 8 row citing D-07 with the rationale; TODO: the `last_loop_epoch_` item notes that a rejection resets it for both kinds.

## RED step

Tests were written first; the build failed before any production change (`$LOGS/02-04-red.log`, scratchpad `logs/02-04-red.log`):

```
loop_closer_test.cpp:767:23: error: 'const struct ...::QueryStats' has no member named 'rejections_received'
loop_closer_test.cpp:768:23: error: 'const struct ...::QueryStats' has no member named 'suppressed_candidates'
test_access.h:268:28: error: 'const class ...::LoopCloser<...>' has no member named 'num_rejected_regions'
```

After GREEN, a mutation check proved `RejectedRegionIsNotPublishedAgain`, `RejectedRegionMemoryIsBounded` and `RejectedMergeKeepsPendingLoop` bite: with the suppression block disabled (`if (false && ...)`, restored afterwards) they fail (a loop is published, `NumCoincidences` and `suppressed_candidates` are wrong). Dropping the pending region alone is not enough: the restarted region confirms again by the same L3, which is exactly why the candidate suppression is needed.

## Task Commits

1. **Task 1 (tracer): LoopCloser drops and remembers regions the Mapper rejected** - `d9e2a41` (feat). Tracer gate: the plan's `<verify>` (`LoopCloserTest.*:LoopCloserMergeTest.*:LoopCloserOptionsTest.*`, 31 tests) passed end to end, and `check` (831) was green, before expansion.
2. **Task 2: rejection memory edges** - `53212f8` (test). The six rejection tests pass; all 36 `LoopCloser*` tests pass.
3. **Task 3: DESIGN, TODO, ThreadSanitizer, full suite** - `cccf7d0` (docs).

## Deviations from Plan

**1. [Rule 1 - Test defect in my own new test] Merge candidates in map 1 include region B's Frames**
- **Found during:** Task 2. `RejectedMergeKeepsPendingLoop` first asserted that no merge candidate lies in map 1 after the rejection; region B's Frames (5..11) are legitimate candidates (same vocabulary words as map 2's region G) and were correctly not suppressed.
- **Fix:** assert that no merge candidate is a start Frame of region A (`IsStartFrame`), which is what the rejection covers. The production code was right.
- **Files modified:** `libs/slam/tests/loop_closing/loop_closer_test.cpp`. **Commit:** `53212f8`.

**2. [Plan wording] The first Task 2 verify filter matches more than six tests**
- `LoopCloserTest.*Reject*` also matches the pre-existing `UnmappedLookAlikeRejected`, `OppositeFacingRegionRejectedByNormals` and `RefinementRejectedByNormals`, so "exactly 6 tests" cannot hold with that filter. I ran the six by exact name (6 passed) and the full `LoopCloser*` filter (36 passed).

**3. [Plan wording] `PendingMatchFrame` added in Task 1, not Task 2**
- Task 1's test must show the pending slot is dropped, and `NumCoincidences` is 0 both with an empty slot and with a region that has no confirmation yet (L0), so the accessor was needed earlier. It reads the friend's `pending_` / `pending_merge_` directly; no production accessor was added for it.

**4. [Rule 2 - stricter validation] A rejection whose query map is unknown is also ignored**
- The plan lists unknown map and match Frame; I check both the query map and the match map, since a region whose query map is gone can never match a current query and would only occupy a slot. Covered by `InvalidRejectionIgnored` (unknown query/match map, one Merge to an unknown match map).

**5. [Requirements] `requirements-completed` left empty**
- `gsd requirements.ready-ids` reports 0 of 2 ready (LOOP-03 and MERGE-01 are declared by later plans of this phase without a SUMMARY), and the acceptance of LOOP-03 is the corridor1 gates of plans 02-09 / 02-12. REQUIREMENTS.md was not touched, as in plan 02-03.

**Total deviations:** 1 auto-fixed test defect, 2 plan-wording notes, 1 stricter validation, 1 requirements note. **Impact:** none on behavior.

## Known flaky test

`SlamTest.StereoRelocalizesAfterBlackout` (recorded in `deferred-items.md` by plan 02-03) did not fail in either `check_all` run of this plan (871+ tests twice, final 877 tests, 0 failed); nothing to add there.

## Authentication Gates

None.

## Known Stubs

None.

## Threat Flags

None beyond the plan's register. T-02-07 (malformed rejection silencing a true return): mitigated and tested (`InvalidRejectionIgnored`, `DryRunRejectionDoesNotSuppress`). T-02-08 (unbounded memory): mitigated and tested (`RejectedRegionMemoryIsBounded`). T-02-09 (the same look-alike re-published): mitigated for rejections the LoopCloser has received; an event already queued at the Mapper before the rejection arrives is still the Mapper-side guard of plan 02-05. T-02-SC: no package added.

## Notes for later plans

- The Mapper publishes `LoopRejected` for loops only so far; merges follow in plan 02-05, and the `Merge` path here is covered by a synthetic rejection in the test.
- A rejection with reason `EvaluationFailed` is remembered like an `OutlierShare` one (the plan says only `DryRun` is ignored). If a failed evaluation (no work copy) should be retried rather than silenced, that is a one-line change in `OnLoopRejected`; worth deciding when plan 02-05 adds `TooFewObservations`.
- The suppression is by place pair and query neighbourhood, never by epoch: a true return to the same place after the Mapper's later correction improves the map would still be suppressed for queries covisible with the rejected one. Plans 02-09 / 02-10 measure whether that costs a true loop on corridor1.
- Not measured here: the effect on corridor1 (needs the Mapper's bar from plan 02-10); the synthetic scenes show only the mechanism.

## Self-Check: PASSED

- Commits `d9e2a41`, `53212f8`, `cccf7d0` are ancestors of HEAD on `feat/phase2-loop-rejection`.
- `grep -n 'EventType::LoopRejected' loop_closer.cpp` prints line 84, inside `ApplyEvent` before the MapTransaction check; `WindowOf` is in `common_region_internal.h`; `test_access.h` has `NumRejectedRegions` and `PendingMatchFrame`.
- DESIGN has "remembers rejected regions" (component bullet and section 8 row) and `max_rejected_regions`.
- `LoopCloser*` 36 passed; the six rejection tests pass by name; TSan: 0 warnings; `check_all`: 877 tests, 0 failed.

---
*Phase: 02-loop-closing-false-positive-rejection*
*Completed: 2026-10-28*
