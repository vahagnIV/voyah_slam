---
phase: 02-loop-closing-false-positive-rejection
reviewed: 2026-11-06T00:00:00Z
depth: standard
files_reviewed: 31
files_reviewed_list:
  - CMakeLists.txt
  - conanfile.py
  - examples/full_slam/binocular_full_slam.cpp
  - examples/full_slam/full_slam_common.h
  - examples/full_slam/monocular_full_slam.cpp
  - libs/algs/src/optimization/bundle_adjustment.cpp
  - libs/algs/tests/optimization/bundle_adjustment_test.cpp
  - libs/events/include/voyahslam/events/event_types.h
  - libs/events/include/voyahslam/events/events.h
  - libs/events/include/voyahslam/events/loop_candidates.h
  - libs/events/include/voyahslam/events/loop_kind.h
  - libs/events/include/voyahslam/events/loop_rejected.h
  - libs/events/tests/events/event_system_test.cpp
  - libs/slam/include/voyahslam/loop_closing/common_region.h
  - libs/slam/include/voyahslam/loop_closing/loop_closer.h
  - libs/slam/include/voyahslam/mapping/mapper.h
  - libs/slam/include/voyahslam/tracking/map_replica.h
  - libs/slam/src/loop_closing/common_region.cpp
  - libs/slam/src/loop_closing/common_region_internal.h
  - libs/slam/src/loop_closing/loop_closer.cpp
  - libs/slam/src/mapping/mapper_internal.h
  - libs/slam/src/mapping/mapper_loop.cpp
  - libs/slam/src/mapping/mapper_merge.cpp
  - libs/slam/tests/integration/slam_test.cpp
  - libs/slam/tests/loop_closing/loop_closer_test.cpp
  - libs/slam/tests/mapping/mapper_test.cpp
  - libs/slam/tests/test_access.h
  - tools/corridor1_runs.sh
  - tools/loop_report.py
  - vizualization/src/scene_state.cpp
  - vizualization/tests/scene_state_test.cpp
findings:
  critical: 0
  warning: 5
  info: 5
  total: 10
status: issues_found
---

# Phase 02: Code Review Report

**Reviewed:** 2026-11-06
**Depth:** standard
**Files Reviewed:** 31
**Status:** issues_found

## Summary

Reviewed the phase's diff (`de6498d..HEAD`) of the library code (drift gate, verify-before-publish
on a working copy, rejection memory in Mapper and LoopCloser, diagnosis events), the example
CSV writer, the BA guard and the two tooling scripts. Test files were only checked for
reliability hazards (no sleeps / skips / disabled tests were added).

The core design holds up against the project rules. The Mapper stays the only map writer and
runs corrections on a private `MapState` copy, so a rejected correction leaves the live map and
`map_epoch` untouched. `WorkingCopy` / `MergeWorkingCopy` restore `active_` / `active_state_`
on every non-committed exit. No raw pointer into the live map is used after `Commit()`. The
LoopCloser only reads its replica and publishes plain-data events. New events are plain data and
are handled by every exhaustive `switch` on `EventType` (`map_replica.h`, `scene_state.cpp`,
`Mapper::ApplyEvent` default). `kNumEventTypes` still keys off `TrackingLost`. I found no
BLOCKER-level defect (no crash, data loss, or security hole). The findings are a handful of
robustness and semantics problems in the rejection memory and in the diagnosis tooling, whose
numbers drive the tuning of the new defaults.

## Warnings

### WR-01: `EvaluationFailed` rejections are remembered permanently, although they say nothing about the place

**File:** `libs/slam/src/mapping/mapper_loop.cpp:137`, `libs/slam/src/mapping/mapper_merge.cpp:168`, `libs/slam/src/loop_closing/loop_closer.cpp:164-190`
**Issue:** `TooFewObservations` is deliberately not remembered ("says nothing about the place",
plan 02-09 decision g). `EvaluationFailed` (no observations, `BundleAdjust` failed, non-finite
result, or the weld BA not running) is just as uninformative about the place. Yet the Mapper
(`reason != TooFewObservations` guard) and the LoopCloser (only the `TooFewObservations` branch
returns early) remember it exactly like a bar failure. A transient numerical or empty-window
failure then suppresses the query neighbourhood against that match window, so a true loop is not
retried. The new `any_free_pose` guard in `bundle_adjustment.cpp` makes "BA failed" a reachable,
silent path for merge welds, which widens the exposure.
**Fix:** Treat `EvaluationFailed` like `TooFewObservations` in both places:
```cpp
// mapper_loop.cpp / mapper_merge.cpp
if (reason != events::LoopRejectionReason::TooFewObservations &&
    reason != events::LoopRejectionReason::EvaluationFailed) {
    RememberRejection(event, match_window);
}
// loop_closer.cpp OnLoopRejected: take the early-return branch for both reasons
if (rejected.reason == events::LoopRejectionReason::TooFewObservations ||
    rejected.reason == events::LoopRejectionReason::EvaluationFailed) { ... }
```
Update the header comment in `loop_closer.h` and `mapper.h` that currently says
"EvaluationFailed is remembered like a bar failure".

### WR-02: Rejected candidates are erased after the N-best cut, so they take a slot without being replaced

**File:** `libs/slam/src/loop_closing/loop_closer.cpp:270-287` (`Suppress` at 213-225)
**Issue:** `DetectNBestCandidates` already truncated the list to the best few groups. `Suppress`
then erases the rejected-region candidates from that truncated list, with no backfill. A persistent
look-alike (the case this phase targets) still occupies a top-N slot on every query. A true place
ranked just below it is never verified at that query. Recall for the true loop therefore drops
exactly while a look-alike is in view. With few slots (ORB-SLAM3 keeps 3) and a window of 11 Frames
per look-alike, this is likely on corridor1-like data.
**Fix:** Pass the suppression predicate into `NBestCandidates` / `DetectNBestCandidates` (exclude
hits in rejected windows before grouping and truncation), or request extra candidates and truncate
after suppression. Keep the suppression counter.

### WR-03: `loop_report.py` attributes the wrong drift record to a published loop

**File:** `tools/loop_report.py:241-246`
**Issue:** The drift shown for a detected loop is `matching[-1]` over every candidate-CSV row with
`has_drift == '1'` and the same `(query_frame, match_frame)`. Within one query the rows are, in
order, the Candidate record, its CovisibleConfirmation records, and any Refinement record. The
last one is therefore usually a confirmation of a covisible Frame (its own pair of Frames and path),
not the record of the Sim3 that was published. The fallback `('match_frame',)` then drops the query
and picks a drift from an unrelated query of the same match. Every "rot deg / trans m / path m /
trans/path" cell in the published-loops table can be wrong, and that table is used to fit the
`DriftBounds` defaults.
**Fix:** Select by site: prefer the `Refinement` row for the detection query (confirming_frame ==
query_frame), else the `Candidate` row with `confirming_frame == query_frame`; never fall back to
match-frame-only:
```python
matching = [c for c in candidates if c['has_drift'] == '1'
            and c['query_frame'] == row['query_frame'] and c['match_frame'] == row['match_frame']
            and c['confirming_frame'] == row['query_frame']
            and c['site'] in ('Refinement', 'Candidate')]
drift = next((c for c in matching if c['site'] == 'Refinement'), matching[-1] if matching else None)
```

### WR-04: `corridor1_runs.sh` summary under-counts rejections and reports zero in dry-run mode

**File:** `tools/corridor1_runs.sh:142`
**Issue:** `loops_rejected` greps only `Loop rejected:`. The Mapper logs rejected merges as
`Merge rejected:` and dry runs as `Loop dry run:` / `Merge dry run:` (`mapper_loop.cpp:141-153`,
`mapper_merge.cpp:171`). With `--loop_dry_run` (the mode this tool exists to drive for the D-13 /
D-08 measurements) both `loops_corrected` and `loops_rejected` are 0 while the app printed
`corrections rejected: N`. A summary that says "nothing rejected" for a run that rejected merges
misleads the tuning review.
**Fix:** Count all rejections and add a dry-run column, or read the app's own total:
```bash
rejected=$(count_matches -E '(Loop|Merge) rejected:' "$run_dir/app.log")
dry_run=$(count_matches -E '(Loop|Merge) dry run:' "$run_dir/app.log")
```
(adjust `count_matches` to pass `-E`, or use `sed -n 's/^corrections rejected: //p'`).

### WR-05: `thin()` raises `ZeroDivisionError` for `--max-list 1`

**File:** `tools/loop_report.py:411-415`
**Issue:** With `limit == 1` and more than one item, `step = (len(items) - 1) / (limit - 1)` divides
by zero. `--max-list 1` is a legal value for the option as documented ("N rows").
**Fix:**
```python
def thin(items, limit):
    if limit <= 0 or len(items) <= limit:
        return items
    if limit == 1:
        return [items[len(items) // 2]]
    step = (len(items) - 1) / (limit - 1)
    return [items[round(i * step)] for i in range(limit)]
```

## Info

### IN-01: Non-const reference parameter without the `out_` prefix

**File:** `examples/full_slam/full_slam_common.h:338`
**Issue:** `void WriteTo(std::ostream& out) const` writes to a non-const reference parameter;
the project convention (CLAUDE.md, DESIGN) requires the `out_` prefix. The same applies to the
`Mapper& mapper` parameter of the new `WorkingCopy` / `MergeWorkingCopy` constructors in
`libs/slam/include/voyahslam/mapping/mapper.h` (they store it and mutate through it); that one is
arguably a stored reference rather than an output parameter, so renaming is optional there.
**Fix:** `void WriteTo(std::ostream& out_stream) const`.

### IN-02: Two independent `num_covisibles` options must agree for the rejection guards to match

**File:** `libs/slam/include/voyahslam/mapping/mapper.h:57`, `libs/slam/include/voyahslam/loop_closing/common_region.h:54`
**Issue:** The Mapper's `RecentRejection` window (`MatchWindow`, `LoopCorrectionOptions::num_covisibles`)
and the LoopCloser's candidate window (`WindowOf`, `LoopCloserOptions::num_covisibles`) are the
same idea configured in two places, both 10. If an app changes one, the Mapper's repeat guard and
the LoopCloser's suppression silently stop describing the same Frames. The merge guard already
differs by design (`MergeWindowOf`).
**Fix:** Note the coupling in both option comments (or derive one from the other in the `Slam`
constructor), and add a test that the defaults are equal.

### IN-03: `CreateTransaction()` followed by `fetch_sub` makes `num_transactions_built_` transiently wrong

**File:** `libs/slam/src/mapping/mapper_loop.cpp:132`, `libs/slam/src/mapping/mapper_merge.cpp:163`
**Issue:** A rejected correction increments `num_transactions_built_` in `CreateTransaction()` and
decrements it again later on the Mapper thread. Any thread reading the counter in that window
(tests that poll it, the app's stats) sees a transaction that is never published. Harmless in
production; a potential flake source for tests that wait for a count.
**Fix:** Build the transaction object without counting, and count it where it is published
(`Notify`), or document the transient in `num_transactions_built()`.

### IN-04: `--loop_csv` / `--loop_dry_run` without `--loop_closing` are accepted silently

**File:** `examples/full_slam/full_slam_common.h:138-146`, `examples/full_slam/monocular_full_slam.cpp:57-60`
**Issue:** The usage text says both "need --loop_closing", but `ParseOptions` does not enforce it.
`--loop_csv` without it creates a header-only CSV and subscribes the writer to the full Mapper
event stream for nothing. The writer's inbox also receives every `MapTransaction` between polls
(they are dropped at the next `Poll`), which retains large payloads for the length of a frame.
**Fix:** After parsing, `if ((options.loop_csv != "" || options.loop_dry_run) && !options.loop_closing) usage();`
(or print a warning). Optionally subscribe the writer only to the LoopCloser plus a filtered
Mapper view.

### IN-05: New `EventType` enumerators shift `TrackingLost`'s numeric value

**File:** `libs/events/include/voyahslam/events/event_types.h:16-18`
**Issue:** `LoopRejected` and `LoopCandidates` are inserted before `TrackingLost`, so its
`uint8_t` value changes. The new headers state the events "can cross a process boundary". In-process
consumers are fine (`kNumEventTypes` keys off `TrackingLost`), but any persisted or wire-level use of
the numeric tag breaks across the 0.9.2 to 0.10.0 bump.
**Fix:** Record in DESIGN / release notes that `EventType` numeric values are not a stable wire
format, or pin explicit values (`LoopRejected = 7`, ...) once a wire format exists.

---

_Reviewed: 2026-11-06_
_Reviewer: Claude (gsd-code-reviewer)_
_Depth: standard_
