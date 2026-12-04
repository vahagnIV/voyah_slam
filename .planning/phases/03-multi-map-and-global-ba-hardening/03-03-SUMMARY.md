---
phase: 03-multi-map-and-global-ba-hardening
plan: 03
subsystem: global-ba-instrumentation
tags: [logging, memory, mallinfo2, global-ba, corridor1, measurement]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plans 03-01/03-02: per-iteration BaIterationStats (chi2, ms, solve ms), time budget, in-iteration cut"
provides:
  - "voyahslam::CurrentMemoryUsage() / ToString(MemoryUsage) in voyah_common (heap, RSS, peak RSS)"
  - "GlobalBA log lines: setup ms, memory start/setup/end, per-iteration linear-solve ms, 'stopped a running run in X ms'"
  - "Mapper log lines: 'Loop/Merge work copy memory: before, copied, verified'"
  - "App flag --gba_time_budget=S and the 'Slam::Stop() took X ms' line"
  - "tools/corridor1_runs.sh: phase3 runs root and columns gba_runs gba_interrupted gba_budget gba_max_ms stop_ms"
affects: [03-04, 03-05, 03-06, 03-14]

tech-stack:
  added: []
  patterns:
    - "Process-level memory marks (glibc mallinfo2 + /proc/self/status) as info log lines, a few per run, never per frame"

key-files:
  created:
    - libs/common/include/voyahslam/logging/memory_usage.h
    - libs/common/src/logging/memory_usage.cpp
    - libs/common/tests/logging/memory_usage_test.cpp
  modified:
    - libs/common/CMakeLists.txt
    - libs/common/tests/CMakeLists.txt
    - libs/slam/include/voyahslam/global_ba/global_bundle_adjuster.h
    - libs/slam/src/global_ba/global_bundle_adjuster.cpp
    - libs/slam/src/mapping/mapper_loop.cpp
    - libs/slam/src/mapping/mapper_merge.cpp
    - examples/full_slam/full_slam_common.h
    - examples/full_slam/monocular_full_slam.cpp
    - examples/full_slam/binocular_full_slam.cpp
    - tools/corridor1_runs.sh
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "--gba_time_budget is std::optional<double> in the apps' Options (not +infinity): an explicit inf stays distinct from 'flag not given', so the library default reaches the apps once plan 03-06 sets it"
  - "Memory marks are process-wide readings, not per-component sizes; attribution is by subtraction in the controlled runs of plan 03-05"

patterns-established:
  - "A measurement line is read-only: it changes no behaviour, and every existing test still passes"

requirements-completed: [GBA-01]

actuals:
  tokens: 8500
  tasks: 3
  commits: 3
plan_head_before: cf9d45bf0389f43d11160299039f87335e49cc68
plan_head_after: 0dc86679b8975dfe80946064bb8ba8b4ed72e4ce

coverage:
  - id: D1
    description: "CurrentMemoryUsage() reports heap, RSS and peak RSS on Linux/glibc and 'n/a' for unknown values"
    requirement: GBA-01
    verification:
      - kind: unit
        ref: "libs/common/tests/logging/memory_usage_test.cpp#MemoryUsageTest.ReportsHeapAndRssOnLinux"
        status: pass
      - kind: unit
        ref: "libs/common/tests/logging/memory_usage_test.cpp#MemoryUsageTest.UnknownValuesPrintNotAvailable"
        status: pass
    human_judgment: false
  - id: D2
    description: "A real corridor1 global BA run logs setup time, memory start/setup/end, per-iteration linear-solve time, and the Stop() wait"
    requirement: GBA-01
    verification:
      - kind: integration
        ref: "tools/corridor1_runs.sh stereo instr_stereo 1 --loop_closing --max-frames=2400 (app.log lines quoted below)"
        status: pass
      - kind: integration
        ref: "tools/corridor1_runs.sh mono instr_mono_5500 1 --loop_closing --max-frames=5500 (interrupted runs, 'stopped a running run in 989.1 ms')"
        status: pass
    human_judgment: false
  - id: D3
    description: "Mapper logs process memory around each loop work copy; apps take --gba_time_budget and print Slam::Stop() time; run tool tabulates 5 new columns under the phase3 root"
    requirement: GBA-01
    verification:
      - kind: integration
        ref: "summary.tsv of instr_stereo and instr_mono: 20 columns, exit 0, numeric stop_ms"
        status: pass
      - kind: unit
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (933 tests, 0 failed)"
        status: pass
    human_judgment: false
  - id: D4
    description: "The Mapper's merge work-copy memory line"
    requirement: GBA-01
    verification: []
    human_judgment: true
    rationale: "No corridor1 run in this plan produced a merge attempt, so the 'Merge work copy memory' line was compiled and unit-tested through the Mapper suites but not seen in a real run; plan 03-05's controlled runs will show it"

duration: 53 min
completed: 2026-11-17
status: complete
---

# Phase 3 Plan 03: Global BA measurement instrumentation Summary

**Process memory marks (glibc mallinfo2 + VmRSS/VmHWM), uninterruptible-setup and Stop() wait times, per-iteration linear-solve ms and work-copy memory lines, plus an app budget flag and five run-tool columns, so D-03, D-06 and D-07 can be decided from corridor1 logs.**

## Performance

- **Duration:** 53 min (about 40 min of it corridor1 runs)
- **Started:** 2026-11-17T19:51:25Z
- **Completed:** 2026-11-17T20:44Z
- **Tasks:** 3
- **Files modified:** 15 (3 created)

## Accomplishments

- `voyahslam::CurrentMemoryUsage()` in `voyah_common`; every figure is optional and prints 'n/a' where unknown (non-glibc, no /proc).
- Every global BA run logs `memory start`, `setup X ms` (the uninterruptible part before the first poll), `memory setup`, per-iteration `linear solve Y ms`, `memory end`; `Stop()` logs `Global BA stopped a running run in X ms` when a run was active.
- The Mapper logs `Loop work copy memory: before ..., copied ..., verified ...` once per loop attempt (and the same for merges).
- Apps: `--gba_time_budget=S`, `Slam::Stop() took X ms`. Run tool: phase3 root, 20-column `summary.tsv`.

### Measured on corridor1 (Release, one run each)

Stereo `instr_stereo` (--loop_closing --max-frames=2400), summary row:

```
instr_stereo 1 0 502.60 1193868 0.1277 535 2398 1 1 0 0 0 0 0 1 0 0 5763.2 142.6
```
(columns after merges_dry_run: gba_runs 1, gba_interrupted 0, gba_budget 0, gba_max_ms 5763.2, stop_ms 142.6)

```
Loop work copy memory: before heap 800.6 MB, RSS 809.8 MB, peak 809.8 MB, copied heap 859.1 MB, RSS 852.8 MB, peak 852.8 MB, verified heap 856.3 MB, RSS 862.7 MB, peak 862.7 MB
Global BA of map 1 at epoch 1: memory start: heap 782.0 MB, RSS 862.8 MB, peak 862.8 MB
Global BA of map 1 at epoch 1: setup 216.6 ms
Global BA of map 1 at epoch 1: memory setup: heap 962.8 MB, RSS 1039.9 MB, peak 1039.9 MB
Global BA of map 1 at epoch 1: iteration 0 chi2 201749 in 624.7 ms, linear solve 318.2 ms
Global BA of map 1 at epoch 1: memory end: heap 800.7 MB, RSS 1157.6 MB, peak 1188.9 MB
Global BA of map 1 at epoch 1: 545 Frames, 36661 points in 5763.2 ms, result 1.17 MB
Slam::Stop() took 142.6 ms
```

Mono `instr_mono` (--max-frames=4800) closed no loop, so it has no global BA (the first mono loop comes at about frame 5000); its row is valid for the tool (exit 0, stop_ms 43.3):

```
instr_mono 1 0 510.34 1244220 0.0338 415 4644 1 0 0 0 0 0 0 0 0 0 n/a 43.3
```

Mono `instr_mono_5500` (--max-frames=5500) shows two interrupted runs and the Stop() wait:

```
instr_mono_5500 1 0 609.63 2282888 0.0576 428 5346 1 2 0 0 0 0 0 0 2 0 40623.8 1011.2
Global BA of map 1 at epoch 1: memory setup: heap 1777.9 MB, RSS 1847.1 MB, peak 1847.1 MB   (setup 474.3 ms)
Global BA of map 1 at epoch 1 interrupted after 40623.8 ms
Global BA of map 1 at epoch 2: iteration 0 ... (iteration 0 of epoch 1: chi2 4.79121e+06 in 2692.2 ms, linear solve 1984.2 ms)
Global BA of map 1 at epoch 2 interrupted after 14954.0 ms
Global BA stopped a running run in 989.1 ms
Slam::Stop() took 1011.2 ms
```

Reading (the decisions are plans 03-04/03-05, not made here): stereo global BA of 545 Frames is 5.8 s with a 0.2 s setup; mono at about 1400 Frames is 40 s and a Stop() during it waited about 1 s even with the in-iteration cut of plan 03-02.

## Task Commits

1. **Task 1 (tracer): memory marks, setup and stop-wait lines for global BA** - `c23e3b1` (feat)
2. **Task 2: work-copy memory marks, --gba_time_budget, Stop() time, run tool columns** - `53e626d` (feat)
3. **Task 3: measurement lines for D-03, D-06, D-07 (DESIGN, TODO; corridor1 runs; check_all)** - `0dc8667` (docs)

**Plan metadata:** the commit after this file (docs: complete plan)

## Files Created/Modified

See the frontmatter `key-files`. `docs/DESIGN.md` gains "Measurement lines (Phase 3)" in the Global BA section and the tool's new columns; `docs/TODO.md` notes the marks in the memory item.

## Decisions Made

- `--gba_time_budget` is optional in the apps' `Options` (see key-decisions).
- The tracer gate (task 1 `<verify>`) was run on `instr_smoke_stereo2` (see Deviations).

## Deviations from Plan

**1. [Rule 2 - Missing critical] `Options::gba_time_budget_s` is `std::optional<double>`**
- **Found during:** Task 2
- **Issue:** the plan's "double, +infinity" sentinel cannot tell `--gba_time_budget=inf` from "not given"; once plan 03-06 gives the library a finite default, the former could not express unbounded.
- **Fix:** optional; passed to `GlobalBaOptions` only when given; a non-number prints the usage.
- **Files modified:** examples/full_slam/full_slam_common.h, both apps
- **Commit:** 53e626d

**2. [Plan latitude] Smoke and Task 3 run lengths raised**
- The 1000-frame stereo smoke (`instr_smoke_stereo`) produced no loop, so no global BA. Phase 2 logs put the first stereo loop at about frame 2000, so I jumped to 2400 (`instr_smoke_stereo2`, and `instr_stereo` for Task 3) instead of stepping by 500; the Task 1 verify greps were run on `instr_smoke_stereo2`. Mono needs about 5000 frames for a loop, not 3000: `instr_mono` (4800) closed none, and `instr_mono_5500` was added to show the mono global BA lines. The required `instr_mono` row has exit 0 and a numeric stop_ms.

**3. [Extra test]** `MemoryUsageTest.UnknownValuesPrintNotAvailable` (pins the 'n/a' format) was added next to the planned test.

**Total deviations:** 1 auto-fixed (Rule 2), 2 plan-latitude adjustments. **Impact:** none on scope; no behaviour changed.

## Issues Encountered

- A first `pgrep -f` wait loop matched its own command line and had to be killed; not a project issue.
- The "Merge work copy memory" line did not appear in any run (no merge attempt on these corridor1 prefixes); see coverage D4.

## Known Stubs

None.

## Threat Flags

None. The only new input surface is the already-validated `--gba_time_budget` value (std::stod, usage on non-number, library rejects non-positive: T-03-09); /proc reads are optional and fall back to 'n/a' (T-03-08).

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

Plans 03-04 and 03-05 can read D-03 (iteration chi2/ms, solve ms), D-06 (setup, stop wait) and D-07 (memory marks) from app logs and `summary.tsv` without more code changes. Release apps in `build/build/Release` are current.

## Self-Check: PASSED

- Created files exist (memory_usage.h, memory_usage.cpp, memory_usage_test.cpp, this file).
- Commits c23e3b1, 53e626d, 0dc8667 are ancestors of HEAD.
- `check_all`: 100% tests passed, 0 failed out of 933 (one vocabulary test skipped as before).

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-11-17*
