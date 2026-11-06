---
phase: 02-loop-closing-false-positive-rejection
plan: 11
subsystem: testing
tags: [integration-tests, map-merging, keyframes, d-16]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-10 defaults (share bar 0.13, drift bounds) and the WithoutVerificationBars synthetic runs"
provides:
  - "MergeMapperOptions(): the Frame density of the merge integration tests; map 1 holds 24-55 Frames at the loss (asserted >= 2 x min_frames_to_keep), seeds 1..5"
  - "Measured per-seed Frames and error ratios (three repeats) in DESIGN and TODO"
affects: [02-12, 02-13]

actuals:
  tokens: 9000
  tasks: 3
  commits: 2
plan_head_before: cadcc88e7cc6d2025ea6c0c85701a2e8f5934a8e
plan_head_after: 12a06a2b8f3dfece7be6bae3469448ba40b454bd

tech-stack:
  added: []
  patterns:
    - "Merge test scenario density set through test-side MapperOptions (keyframe ratios, no redundancy culling), never shipped defaults"

key-files:
  created: []
  modified:
    - libs/slam/tests/integration/slam_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "Frame density through MergeMapperOptions (ratio_stereo 1.0, ratio_mono 0.93, redundancy_ratio 1.01); max_interval and later blackouts do not reach 20 Frames in both modes"
  - "The 1.25x ratio bar is NOT adopted (mono seed 3 1.262, stereo seed 5 1.299); the bar stays 1.5x, not loosened and not tuned to the seeds"

requirements-completed: []

duration: "about 2 h wall (sweeps about 40 min, three repeats about 30 min, check_all)"
completed: 2026-11-06
status: complete
---

# Phase 2 Plan 11: Merge Integration Margins (D-16) Summary

**Map 1 now holds 24-55 Frames at the loss (was 9-11) in both merge tests over seeds 1..5, asserted at 2 x `min_frames_to_keep`; the 1.25x error-ratio target of D-16 is not reached (worst seeds 1.262 mono, 1.299 stereo), so the bar stays 1.5x and the gap is recorded.**

## Result

| D-16 target | Result |
| --- | --- |
| map 1 >= 2 x `min_frames_to_keep` (20) at the loss, seeds 1..5, asserted | Met: mono 41-55, stereo 24-32 Frames; `EXPECT_GE(merged.frames_before, 2 * AtlasOptions{}.min_frames_to_keep)` in `ExpectMergesMaps` |
| ratio bar 1.25 if every seed of both modes measures <= 1.25 | Not met: mono seed 3 1.262, stereo seed 5 1.299; bar stays `1.5 *` (never loosened) |

## Sweep (Task 1)

Seed 1 unless stated; Frames of map 1 at the loss / whole-run ratio merged to baseline. Full table (with the configurations that failed) is in DESIGN "Merge scenario of plan 02-11"; the raw logs are in the session scratchpad (`sweep1.txt` ... `sweep7.txt`; the plan's `$LOGS/02-11-sweep.txt` was not set, the table is in DESIGN instead).

| Configuration | Mono | Stereo |
| --- | --- | --- |
| defaults, blackout 140-165 | 9 / 1.29 | 11 / 0.90 |
| `keyframe.max_interval` 0.5 or 0.33 | 9 / 1.29 (no effect) | 11 / 0.90 (no effect) |
| defaults, blackout 200-225 | 14 / 0.98 | 15 / 0.49 |
| defaults, blackout 285-310 (501 frames) | 15 / 0.99 | 20 / 0.77 |
| redundancy_ratio 1.01 only | 41 / 1.45-1.61 (seeds 2, 3: 3.04, 6.90) | 11 / 0.90 |
| redundancy_ratio 1.01, ratio_mono 0.91 / 0.92 | seeds up to 1.71 | - |
| **redundancy_ratio 1.01, ratio_mono 0.93, ratio_stereo 1.0 (adopted)** | 55 / 1.11 | 24 / 0.94 |
| redundancy_ratio 1.01, ratio_mono 0.95 | 59 / 1.09 | - |

Chosen: the last adopted row. Why not the plan's knobs: `KeyFrameOptions::max_interval` is OR-ed with `backlog == 0`, always true in lock step, so it never binds; later blackouts add Frames only in stereo (the second lap adds almost none; mono stays at 15). The Frames of a run are limited by the inlier ratio (creation) and by redundancy culling; both are Mapper options, set test-side. ratio_mono 0.93 over 0.95 for run time (mono 28 s against 50 s for one seed, ratios 0.95-1.26 against 0.97-1.22).

## Seeds 1..5, three repeats (Task 2)

Identical in all three repeats except stereo seed 2's ratio (0.956-0.961).

| Seed | Mono Frames / ratio | Stereo Frames / ratio |
| --- | --- | --- |
| 1 | 55 / 1.106 | 24 / 0.942 |
| 2 | 41 / 1.054 | 26 / 0.956-0.961 |
| 3 | 52 / **1.262** | 31 / 0.781 |
| 4 | 51 / 0.963 | 32 / 1.220 |
| 5 | 53 / 0.948 | 27 / **1.299** |

The ratio of one seed moves 2x with the blackout position (stereo seed 5: 1.32, 1.23, 1.30, 0.94, 2.29, 2.56 at blackout starts 110, 125, 140, 155, 170, 200), so a 1.25 bar could only be met by fitting the scenario to the seeds; not done.

## Commits

- `9b006e5` test(02-11): wider merge integration margins (D-16)
- `12a06a2` docs(02-11): merge integration margins (DESIGN sweep and decisions-log row, TODO items; also a comment fix in `slam_test.cpp`)

## Verification

- Merge tests (Mono, Stereo, LostMapsDiscardedWithoutLoopClosing): 3 of 3 repeats exit 0.
- `check`: 869 of 869. `check_all`: 910 of 910 (141 s wall; was about 30 s), VocabularyEquivalence skipped as before. No flaky test failed. TSan: not asked by the plan, not run (test-only change).

## Deviations from Plan

**1. [Plan knob does not work, reported] `keyframe.max_interval` has no effect; the Frame density comes from `keyframe.ratio_*` and `map_quality.redundancy_ratio`.** The plan named `max_interval`; swept first (Task 1) and showed none. The replacement is test-side `MergeMapperOptions()`, not a library default; recorded in DESIGN and TODO.

**2. [Cost, needs your judgement] The merge tests are slow.** `MonoMergesMaps` about 2 min, `StereoMergesMaps` about 1.5 min, `LostMapsDiscardedWithoutLoopClosing` about 30 s in Debug -O2 (dominated by loop corrections over 100+ Frames, up to 17 s each); `check_all` wall time 30 s to 141 s. Cheaper options are in TODO (fewer seeds in the check label, Release-only seed range, cheaper essential graph).

**3. [Plan step skipped] Task 1's seed-1-only tracer and `$LOGS/02-11-sweep.txt`.** I went straight from the sweep to the five-seed tests; the sweep table is in DESIGN. `LOGS` was not set.

**4. [Auto-fixed] `LostMapsDiscardedWithoutLoopClosing` uses `MergeMapperOptions` too** so it stays the same scenario; its comment ("10-Frame map 2") is still true in meaning (any size is discarded).

## Known Stubs

None.

## Threat Flags

None (test-only change). T-02-25: the bar is the old 1.5, decided from three repeats of five seeds, recorded here and in DESIGN.

## Self-Check: PASSED

- `9b006e5` and `12a06a2` are ancestors of HEAD; `grep -n 'Merge integration margins widened (D-16)' docs/DESIGN.md` and `grep -n D-16 docs/TODO.md` match; `grep -n 'seed <= 5'` matches in both merge tests; `grep -n 'min_frames_to_keep' slam_test.cpp` shows the assertion.
- No requirement marked complete (acceptance is 02-12).
