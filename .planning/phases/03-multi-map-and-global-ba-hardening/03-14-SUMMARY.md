---
phase: 03-multi-map-and-global-ba-hardening
plan: 14
subsystem: acceptance
tags: [corridor1, acceptance, global-ba, atlas, max-candidates, max-old-maps, stereo-ate, user-decision]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "the MLPnP decision (03-13: P3P stays default), the blackout flags and the reactivations column (03-11), the global BA budget (03-06), the memory baseline (03-05)"
provides:
  - "RelocalizationOptions::max_candidates = 16 from corridor1 candidate counts (D-11), pinned by SpecDefaults"
  - "AtlasOptions::max_old_maps stays 4, a user decision; the memory-derived 1 is recorded as data (D-14), pinned by MapperAtlasTest.DefaultOptions"
  - "the Phase 3 acceptance on corridor1 in DESIGN, symptom first, with the stereo ATE misses recorded as missed"
  - "tools/corridor1_runs.sh counts a merge once (the Mapper's line)"
affects: [03-15]

actuals:
  tokens: 7800
  tasks: 3
  commits: 4
plan_head_before: db11d6ba7960c243ed94afcdd84630bdec63a607
plan_head_after: ed19ac06f4c916c070a0dd55a84a57fccf20d864

tech-stack:
  added: []
  patterns:
    - "a default chosen from measurement, then overridden by an explicit user decision that is recorded as [USER DECISION] next to the measurement, which stays as data"
    - "an acceptance recorded with the failed bar stated plainly instead of a success claim"

key-files:
  created: []
  modified:
    - libs/slam/include/voyahslam/tracking/relocalizer.h
    - libs/slam/include/voyahslam/mapping/mapper.h
    - libs/slam/tests/tracking/relocalization_test.cpp
    - libs/slam/tests/mapping/mapper_test.cpp
    - tools/corridor1_runs.sh
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "[USER DECISION] 2026-12-03: close Phase 3 with the stereo ATE bar missed in 3 of 7 stereo runs, no further stereo measurement and no bar change"
  - "[USER DECISION] 2026-12-03: max_old_maps default 4, not the memory-derived 1"
  - "max_candidates default 16 (twice the largest pre-cap count of 8, a full cap about 40 ms)"
  - "Relocalizing into the active map 2 at the start-room return is the designed behaviour, not a defect; a real-data demonstration of the direct rejoin is a TODO only if real use needs it"
  - "General rule from the user: no speculative measurement; park open questions in TODO until real use shows a problem"

requirements-completed: [GBA-01, ATLAS-01]

coverage:
  - id: D1
    description: "max_candidates default 16, pinned"
    requirement: "ATLAS-01"
    verification:
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationOptionsTest.SpecDefaults"
        status: pass
    human_judgment: false
  - id: D2
    description: "max_old_maps default 4 (user decision), pinned"
    requirement: "ATLAS-01"
    verification:
      - kind: unit
        ref: "libs/slam/tests/mapping/mapper_test.cpp#MapperAtlasTest.DefaultOptions"
        status: pass
    human_judgment: false
  - id: D3
    description: "Global BA bounded (longest 35.3 s against up to 85 s), Stop() wait at most 2.9 s, one map at the end, every finished global BA merged, merge smoke unchanged (one true merge per run)"
    requirement: "GBA-01"
    verification:
      - kind: manual_procedural
        ref: "tools/corridor1_runs.sh m4_mono, m4_stereo, m5_merge_mono, m5_merge_stereo (summary.tsv under ~/data/voyahslam-runs/phase3)"
        status: pass
    human_judgment: true
    rationale: "Real corridor1 runs; the stereo ATE bar was missed in 3 of 7 stereo runs and accepted by the user, so the judgment is the user's"
  - id: D4
    description: "Stereo ATE inside the Phase 2 bar 0.1336 m"
    requirement: "GBA-01"
    verification:
      - kind: manual_procedural
        ref: "m4_stereo 0.1559 / 0.0959 / 0.1487, base3_stereo 0.1092 / 0.1581, m5_merge_stereo 0.1160 / 0.1171"
        status: fail
    human_judgment: true
    rationale: "Bar missed in 3 of 7 stereo runs; accepted as run-to-run spread by the user on 2026-12-03, not claimed as met"
  - id: D5
    description: "A lost Tracker rejoining an old map on corridor1"
    requirement: "ATLAS-01"
    verification:
      - kind: manual_procedural
        ref: "m5_atlas_* and m5_atlas2_* (8 runs, reactivations 0)"
        status: unknown
    human_judgment: true
    rationale: "Not demonstrated on real data: the Tracker relocalized into the active map 2, the designed behaviour; the rejoin is covered by SlamTest.{Mono,Stereo}RelocalizesIntoInactiveMap only"

duration: "about 9 h 20 min wall (01:07 to 10:27 +04:00), nearly all of it corridor1 runs and the wait for the user's decision"
completed: 2026-12-03
status: complete
---

# Phase 3 Plan 14: Acceptance on corridor1 Summary

**The Phase 3 acceptance on corridor1 (22 runs): global BA bounded at 35.3 s against up to 85 s, Stop() at most 2.9 s against 6-8 s, one map and every finished global BA merged; the stereo ATE bar was missed in 3 of 7 stereo runs and is accepted by the user's decision, not claimed as met.**

## Performance

- **Duration:** about 9 h 20 min wall, nearly all of it the corridor1 batches (2026-12-03 01:07:50-02:58:02 and 03:10:08-06:22:37, +04:00, AC on, no suspend overlap, no sleep blocker) and the wait at the checkpoint
- **Started:** 2026-12-03T01:07:50+04:00 (first run)
- **Completed:** 2026-12-03T10:27+04:00
- **Tasks:** 3
- **Files modified:** 7

## Accomplishments

- `max_candidates` 16: twice the largest candidate count before the cap on corridor1 (8; the mean 1.6), a full cap about 40 ms per attempt, inside the 100 ms bound; the cap never bound in any run.
- `max_old_maps` stays 4 (the plan 03-07 placeholder): the memory rule gave 1 (a kept Frame about 1.0-1.1 MB of live heap, a corridor1-size old map 1.45-1.73 GB, baseline peak 2.36 / 2.92 GB), the user does not apply a memory rule before real use shows a problem. The measurement stays in DESIGN as data.
- The acceptance, answered symptom first in DESIGN "Acceptance, multi-map and global BA (Phase 3, 0.11.0)":
  - longest global BA 30.5-32.2 s mono and 32.7-35.3 s stereo (bound 39 s) against up to 85 s; every finished global BA merged; no `BA failed`;
  - `Slam::Stop()` 1.1-172.5 ms in 9 of 10 loop-closing runs, 2.9 s in the tenth (`m4_mono` 1), against 6-8 s;
  - peak RSS 2.18-2.29 GB mono, 2.84-2.99 GB stereo: inside the baseline plus 10 % (2.59 / 3.21 GB), not lower, still 2.3-2.4x / 1.9-2.0x of the no-loop-closing runs;
  - one map at the end in all 10 loop-closing runs; merge smoke: one true merge per run (4 of 4), no false merge, ATE inside the bars;
  - mono ATE 0.0999-0.1150 m with loop closing (bar 0.5845 m), 0.5079 / 0.4371 m without;
  - 0 reactivations in 8 `m5_atlas*` runs: the second blackout lies where the active map 2 already holds the start-room entry, so the Tracker relocalized into map 2 (5 runs); in 3 first-batch runs it was not recovered at all (the known short-blackout failure).

## Stereo ATE against the Phase 2 bar 0.1336 m (missed, stated plainly)

| Run | ATE (m) | Against the bar |
|---|---|---|
| m4_stereo 1 / 2 / 3 | 0.1559 / 0.0959 / 0.1487 | above / inside / above |
| base3_stereo 1 / 2 | 0.1092 / 0.1581 | inside / above |
| m5_merge_stereo 1 / 2 | 0.1160 / 0.1171 | inside / inside |

3 of the 5 runs of M4 and `base3_stereo` are above the bar (3 of 7 stereo runs with the merge runs). The plan said to stop before writing a success claim; the checkpoint was returned and the user decided (below). No success claim is written for the stereo bar. Stereo without loop closing has ranged 0.076-0.188 m over the 7 runs on record. The two loop-closing runs above the bar coincide with global BAs cut by the 30 s budget after 1-3 iterations, but `m5_merge_stereo` 2 was cut after 2 and 1 iterations and ended at 0.1171 m, `base3_stereo` 2 has no global BA, and iteration time varies 3-5x at the same map size: an open observation, not a finding.

## User decision (2026-12-03, verbatim)

"Since we do not have real world data, I would like to stop here and adapt our library to the real world problems and come to these problems later iff they arise. E.g., maybe the memory budget is not needed at all." and then "1. close Phase 3, max_old_maps 4."

Applied: no further stereo measurement and no bar change; the three stereo misses recorded as within the stereo run-to-run spread, not as a regression; one TODO item "Stereo accuracy: revisit if real use shows stereo accuracy issues" with (a) a statistical stereo bar or regression check against 0.10.0 and (b) a minimum number of global BA iterations before the budget may cut; the 30 s default unchanged; the missing real-data rejoin is not a defect (TODO note only); `max_old_maps` 4. Going forward: no speculative measurement; open questions are parked in `docs/TODO.md` until real use shows a problem.

## Task Commits

1. **Task 1: MLPnP decision applied (keep P3P, no code change) and the M5 runs** - no code commit (decision of plan 03-13 applied by leaving the code); runs `m5_merge_*`, `m5_atlas_*` at `db11d6b`
2. **Task 2: measured caps and the M4 / base3 runs** - `cc38e4a` (feat: max_candidates 16, max_old_maps 1 with DESIGN rows and TODO), `58b16b1` (fix: corridor1_runs.sh merges column), `4f246db` (fix: max_old_maps back to 4, RED then GREEN logs `03-14-cap4-red.log`, `03-14-cap4-green.log` in the scratchpad `logs/`)
3. **Task 3: the acceptance recorded** - `ed19ac0` (docs; `check_all` 981 tests, 0 failed)

**Plan metadata:** the docs(03-14) commit of this SUMMARY follows.

## Files Created/Modified

- `libs/slam/include/voyahslam/tracking/relocalizer.h` - `max_candidates` 16 with the evidence in the comment
- `libs/slam/include/voyahslam/mapping/mapper.h` - `max_old_maps` 4, the comment records the user decision and the measured memory
- `libs/slam/tests/tracking/relocalization_test.cpp` - `SpecDefaults` pins 16
- `libs/slam/tests/mapping/mapper_test.cpp` - `MapperAtlasTest.DefaultOptions` pins the `AtlasOptions` defaults including 4
- `tools/corridor1_runs.sh` - the merges column counts the Mapper's line once
- `docs/DESIGN.md` - the acceptance section, D-11 and D-14 rows, spots that quoted the caps
- `docs/TODO.md` - items ticked, follow-ups added

## Decisions Made

See key-decisions. `MapperMergeTest.ChainedMergesThreeMaps` no longer sets its own cap (the default 4 holds three maps); the explicit cap 2 that `cc38e4a` added to its fixture is dropped, which restores the pre-03-14 test.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug] The merges column counted one merge three times**
- **Found during:** Task 1 (M5 merge runs)
- **Issue:** the Tracker logs `Map N merged into map M` too (info and debug, plan 03-10), so `summary.tsv` read 3 merges for one merge.
- **Fix:** `tools/corridor1_runs.sh` counts only `[Mapper] [info] Map N merged into map`. The two `m5_merge_*` summaries written before the fix still read 3; each log holds exactly one Mapper merge line per run, and DESIGN gives 1.
- **Files modified:** `tools/corridor1_runs.sh`
- **Commit:** `58b16b1`

**2. [Plan adaptation] `ChainedMergesThreeMaps` needed a cap of 2 under the default 1, dropped again under 4**
- **Found during:** Task 2 (with `max_old_maps` 1, the three-map fixture lost map 2 when set aside)
- **Fix:** `cc38e4a` set cap 2 in the fixture; `4f246db` removed it when the default returned to 4 (RED shown: the fixture failed with the 1 default and no explicit cap).
- **Commits:** `cc38e4a`, `4f246db`

**3. [Plan adaptation] `m5_atlas2_*` rerun**
- **Found during:** Task 2 (the cap defaults changed after the `m5_atlas_*` runs)
- **Fix:** the atlas label was rerun with the plan 03-14 code (4 runs); both sets are recorded. The first set ran at `db11d6b` (caps 10 / 4), the rerun at `58b16b1` (16 / 1); no cap bound in any run (no `old-map cap` eviction, largest pre-cap count 8).

**4. [User decision] acceptance closed with the stereo ATE bar missed**
- **Found during:** Task 3 (bar evaluation)
- **Issue:** stereo ATE above 0.1336 m in 3 of 7 stereo runs; the plan requires a checkpoint and no success claim.
- **Resolution:** the checkpoint was returned, the user decided as quoted above, and Task 3 was recorded with the misses stated, no bar change, a TODO item, and no claim that the bar was met. `max_old_maps` was changed from 1 to 4 on the user's instruction after the runs (a documented default change, not a change made to turn a failing run into a pass; no run depended on it).

**Total deviations:** 1 auto-fixed bug, 2 plan adaptations, 1 user decision.
**Impact on plan:** the evidence is complete (22 runs on disk); GBA-01 and ATLAS-01 are closed by the user's decision to stop, not by a clean pass of every bar.

## Issues Encountered

- 3 of the 4 first-batch atlas runs did not recover the second blackout and started a map 3; the 4 reruns and the other first run relocalized into map 2. The runs differ for an unknown reason and the cause was not looked for (decision above); TODO keeps it under the short-blackout item.
- Thermal-throttle messages appeared in every run (42-58 per run); they do not separate good from bad stereo runs.

## Known Stubs

None.

## Threat Flags

None. No new endpoint, auth path or file access; only a test, two default values, a log-counting shell script and documents.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Ready for plan 03-15 (release 0.11.0): the defaults are set and pinned, the acceptance is recorded, `check_all` is 981 tests with 0 failed. CLAUDE.md's test counts are for 03-15.
- Open for the release notes, stated honestly: stereo ATE above its bar in 3 of 7 stereo runs (accepted by the user, TODO "Stereo accuracy"); memory not reduced (Phase 5); the rejoin of an old map not demonstrated on real data (TODO).

## Self-Check: PASSED

Modified files and the commits `cc38e4a`, `58b16b1`, `4f246db`, `ed19ac0` exist and are ancestors of HEAD; `check_all` 981 tests, 0 failed (1 skipped vocabulary equivalence test).

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-12-03*
