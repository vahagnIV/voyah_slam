---
phase: 02-loop-closing-false-positive-rejection
plan: 08
subsystem: loop-closing
tags: [loop-closing, diagnosis, csv, dry-run, example-apps, report-tool, corridor1]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-05: MapperOptions::loop.dry_run, LoopRejected with DryRun and timestamps; plan 02-07: LoopCandidates and LoopCloserOptions::publish_candidates"
provides:
  - "full_slam::Options::loop_csv and loop_dry_run; --loop_csv <file> / --loop_csv=<file> and --loop_dry_run in both example apps"
  - "full_slam::LoopCsvWriter (inbox(), Poll(), Finish(), num_rows()): one CSV row per LoopCandidateRecord (candidate), LoopDetected (detected) and LoopRejected (rejected), 34 columns"
  - "App output lines 'Loop dry run: on', 'loop csv: N rows written to <file>', 'corrections rejected: K'"
  - "tools/corridor1_runs.sh: the token RUNDIR in an app flag is the run's directory"
  - "tools/loop_report.py: symptom-first diagnosis report (look-alikes, start room return, published loops with ref class and drift residual, normal-gate retest, per-class distributions) from loops.csv, app.log, a reference trajectory, cam0 and mocap"
affects: [02-09, 02-10, 02-12, 02-13]

actuals:
  tokens: 11500
  tasks: 3
  commits: 3
plan_head_before: 04043cecaff5d1a1e7529f5d2c1c17243d949f4d
plan_head_after: f11a960a086a8fffcdd9061b25309a840a2fcb98

tech-stack:
  added: []
  patterns:
    - "A diagnosis consumer is a plain AsyncObserver inbox on the app side (TrajectoryWriter shape); the library gained nothing for it"
    - "Rows are built by column name against one column table, so a header and its rows cannot drift apart"

key-files:
  created:
    - tools/loop_report.py
  modified:
    - examples/full_slam/full_slam_common.h
    - examples/full_slam/monocular_full_slam.cpp
    - examples/full_slam/binocular_full_slam.cpp
    - tools/corridor1_runs.sh
    - README.md
    - docs/DESIGN.md

key-decisions:
  - "D-17 (app side): the apps write every record, detection and Mapper rejection to CSV behind --loop_csv; a LoopDetected waits in the writer for the LoopCandidates of its query because the LoopCloser publishes it just before them (verified: 0 of 48 detected rows lacked timestamps on a real run)"
  - "The report classifies loops by a reference trajectory without loop closing (stereo baseline run 1): true at ref <= 1 m, false at >= 2 m, start room by the mocap intervals; accepted corrections are read from the Mapper's info lines"

patterns-established:
  - "tools/corridor1_runs.sh RUNDIR token: per-run output paths in app flags"

requirements-completed: [LOOP-01]

coverage:
  - id: D1
    description: "--loop_csv writes candidate, detected and rejected rows from a real corridor1 run in both apps; the CSV header has the 34 documented columns; an unwritable path throws naming it"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "tools/corridor1_runs.sh mono csv_smoke_mono 1 --max-frames=2000 --loop_closing --loop_csv RUNDIR/loops.csv: exit 0, header ok, 1639 candidate rows, 'loop csv: 1639 rows' in app.log; stereo dry run 5100 frames: 5617 candidate, 48 detected, 13 rejected rows"
        status: pass
    human_judgment: false
  - id: D2
    description: "--loop_dry_run sets MapperOptions::loop.dry_run: the app prints 'Loop dry run: on', no Loop corrected line, summary.tsv loops_corrected 0 and merges 0; on a 5100-frame stereo run 13 corrections were attempted and discarded as DryRun rows (corrections rejected: 13)"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "tools/corridor1_runs.sh mono dry_smoke_mono 1 --max-frames=2000 --loop_closing --loop_dry_run --loop_csv RUNDIR/loops.csv (awk on summary.tsv); stereo dry_stereo_5100 run"
        status: pass
    human_judgment: false
  - id: D3
    description: "tools/loop_report.py prints the symptom section (five look-alikes and the start room return, corrected yes/no, maps at the end), every published loop with ref distance and class, the normal-gate retest and per-class distributions; stdlib imports only"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "python3 tools/loop_report.py on csv_smoke_mono (report greps 'start room' and '2262'), on the 5100-frame stereo dry run (48 published loops, true and false classes), on a hand-made run directory (corrected, dry-run and Markdown paths)"
        status: pass
    human_judgment: false
  - id: D4
    description: "Whole suite green after the example-app change"
    verification:
      - kind: integration
        ref: "check_all: 901 tests, 0 failed (1 skipped: VocabularyEquivalenceTest.MatchesDbow2OnCorridorFrames)"
        status: pass
    human_judgment: false
  - id: D5
    description: "The 2000-frame corridor1 prefixes (mono and stereo) never reach a LoopDetected; the Mapper's dry-run path through the apps was exercised only by the 5100-frame stereo run, and the start-room return (image ~5600) by no run yet"
    verification: []
    human_judgment: true
    rationale: "The tool chain is proven on the 5100-frame dry run; the start-room return and the mono dry-run measurement are what plan 02-09 runs, with the full corridor1 sequences. Recorded for that plan, no new test (project preference)."

duration: 45min
completed: 2026-10-28
status: complete
---

# Phase 2 Plan 8: Loop CSV, Dry Run Flag and Report Tool Summary

**Both example apps now write the loop diagnosis (every candidate record, detection and Mapper rejection, with timestamps) to CSV behind `--loop_csv`, run the Mapper's dry-run measurement mode behind `--loop_dry_run`, and `tools/loop_report.py` turns the CSVs into the symptom-first report (look-alikes and start-room return corrected or not, published loops with reference class and drift residual, per-class distributions); on a 5100-frame stereo dry run it already separates the two look-alikes (outlier share 0.40 and 0.70) from the true returns (0.01 to 0.05).**

## Performance

- **Duration:** 45 min (three corridor1 smokes and one 14-minute run included)
- **Completed:** 2026-10-28
- **Tasks:** 3 (tracer, two auto)
- **Files modified:** 7 (1 created)

## Accomplishments

- **Tracer (Task 1).** `LoopCsvWriter` in `full_slam_common.h`: own `AsyncObserver` inbox subscribed to `slam.loop_closer()` and `slam.mapper()` before `Start()`, polled next to `trajectory->Poll()` and once more in `Finish()` after `Stop()`; every other event (MapTransactions) is released at each poll; an unwritable path throws `cannot write <path>`. The flag also sets `publish_candidates`. `--loop_dry_run` sets `mapper_options.loop.dry_run`. The apps print "Loop dry run: on", "loop csv: N rows written to <file>" and "corrections rejected: K". `tools/corridor1_runs.sh` replaces `RUNDIR` in app flags. **First real use of LoopCandidates under real threads: it worked** (mono 2000 frames 1639 candidate rows, stereo 2000 frames 1852, stereo 5100 frames 5617; no crash, no warning, the Mapper ignored the type).
- **Report tool (Task 2).** `tools/loop_report.py` (stdlib only): image index from cam0 (nearest within 1 ms), ref distance and rotation from the reference trajectory (within 50 ms), class true/false/between, start room from the mocap intervals, verdicts from `rejected` rows and the Mapper's info lines, distributions and (path, value) lists per class, `--markdown`, `--max-list`, several runs plus a combined section.
- **Docs and dry-run smoke (Task 3).** README flags and tools paragraph, DESIGN "Apps." paragraph (writer, columns by group, classification rules) and a decisions-log row.

## Smoke results (counts)

| run | candidate | detected | rejected (DryRun) | corrected |
|-----|-----------|----------|-------------------|-----------|
| csv_smoke_mono, 2000 frames, --loop_csv | 1639 | 0 | 0 | 0 |
| dry_smoke_mono, 2000 frames, --loop_dry_run | 1612 | 0 | 0 | 0 |
| dry_smoke_stereo, 2000 frames (extra) | 1852 | 0 | 0 | 0 |
| dry_stereo_5100, 5100 frames (extra) | 5617 | 48 | 13 | 0 (corrections rejected: 13) |

The 2000-frame prefixes stop at Ransac (1423 of 1639 mono records), NearQuery or one Projection (the true return 1779 to 1483 with 54 matches against the bar of 80), so no LoopDetected reaches the Mapper; the 2026-10-09 smoke's true return 1784 to 1411 is not found in these runs (it is, as 1784 to 1434, in the 5100-frame stereo run).

## Symptom section of the report (dry_stereo_5100, stereo, 5100 frames)

- 2215-2236 vs 692-807, 3210 to 792, 2262 to 1587: not published, not corrected (the run stops at frame 5100; none was a candidate that reached the Mapper).
- 4666 to 4029: published as 4672 to 4031, ref 22.5 m, drift 22.35 m over a 39 m path, dry run outlier share 0.396 (before 0.000) of 33428 observations.
- 5017 to 2950: published as 5024 to 2954, ref 29.8 m, drift 29.8 m over 111 m, dry run outlier share 0.700 (before 0.000) of 21092.
- Start room return: not reached (it is at image ~5600); maps at the end 1; accepted corrections 0 (dry run).
- True returns published: 1784 to 1434, 2024 to 1929, 4144 to 1896, 4210 to 1965, 4329 to 4206, 4340 to 4191, 5033 to 560 and others, dry run outlier share 0.010 to 0.050 (n = 10), drift translation at most 0.16 m. Normal gate: 3 records rejected, none of them a true return. The remaining 35 published rows have no verdict (the Mapper's recent-rejection guard ignored repeats of a dry-run-discarded region, as designed).

The reports are in the executor scratchpad (`02-08-report.txt` for csv_smoke_mono, `02-08-report-dry-stereo-5100.txt`).

## Task Commits

1. **Task 1: tracer, apps write the loop diagnosis CSV** - `082324f` (feat)
2. **Task 2: loop diagnosis report tool** - `fba966d` (feat)
3. **Task 3: docs for the CSV, dry run and report tools** - `f11a960` (docs)

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug] LoopDetected is published before its LoopCandidates**
- **Found during:** Task 1 (writing the writer)
- **Issue:** the plan takes a `detected` row's timestamps from the LoopCandidates of the same query, but the LoopCloser publishes the LoopDetected inside DetectRegions and the LoopCandidates at the end of DetectQuery, so the timestamps would always be empty if rows were written in arrival order.
- **Fix:** the writer holds a `detected` row until the LoopCandidates of its query arrive (or the end of the next `Poll()`, or `Finish()`, after which it is written with empty timestamps); the app calls `Finish()` after `Stop()` instead of a last `Poll()`.
- **Files modified:** examples/full_slam/full_slam_common.h, both apps
- **Verification:** 0 of 48 `detected` rows on the 5100-frame run lack query_t or match_t
- **Commit:** 082324f

**2. [Discretionary - interface] LoopCsvWriter is not a template**
- **Issue:** the plan names `LoopCsvWriter<TFeatureExtractor>`, but the three events it reads are not templated, so the parameter would be unused.
- **Fix:** a plain class; the apps use `full_slam::LoopCsvWriter`. The `class LoopCsvWriter` pattern of the plan's artifact check still matches.
- **Commit:** 082324f

**3. [Added verification] Extra stereo runs**
- **Issue:** both 2000-frame mono smokes produced no LoopDetected, so the `detected`/`rejected` rows and the dry-run path were not exercised.
- **Fix:** ran a 2000-frame stereo dry run (also empty) and a 5100-frame stereo dry run (48 detected, 13 DryRun rows), and ran the report on it. No code change.

**Total deviations:** 3 (1 bug in the plan's assumption, 1 interface choice, 1 added verification). **Impact:** none on the plan's goals.

## Issues Encountered

- A first start of the 5100-frame run under `run_in_background` would have hit the tool's 10-minute limit; it was stopped and restarted detached (`setsid nohup`), and the partial output directory was removed. No leftover processes.
- `SlamTest.StereoRelocalizesAfterBlackout` (known flaky) passed in `check_all`.

## Known Stubs

None.

## Threat Flags

None. T-02-18 mitigated as planned: the CSV is opened write-only from the user's path (like `--trajectory_out`), no path is built from event data, failure throws with the path. T-02-19 mitigated: the inbox is drained every frame and in `Finish()`, every event (MapTransactions included) is released at each poll; peak RSS of the 5100-frame run 1.98 GB. T-02-20 accepted (developer tool).

## Next Phase Readiness

Plan 02-09 can run the dry-run measurement with one command per mode, for example `tools/corridor1_runs.sh stereo dry_stereo 1 --loop_closing --loop_dry_run --loop_csv RUNDIR/loops.csv`, then `tools/loop_report.py <runs>/dry_stereo/run1 --dataset ... --reference <runs>/baseline_stereo/run1/trajectory.txt --mode stereo`. Early evidence for the defaults from the 5100-frame stereo run: look-alikes dry-run outlier share 0.40 and 0.70, true returns 0.01 to 0.05, with no true return rejected by the normal gate. A full sequence is needed for the start-room return and the mono measurement; a stereo run of 5100 frames takes about 14 minutes with --rate=0.

## Self-Check: PASSED

- Created file present: tools/loop_report.py
- Commits 082324f, fba966d, f11a960 are ancestors of HEAD
- Acceptance criteria: `grep -c loop_csv` 11 per app (at least 3); header line matches; loops.csv has candidate rows; `loop csv:` in app.log; imports in loop_report.py are argparse, bisect, csv, math, os, re, statistics, sys; README lists both flags; DESIGN "Apps." describes the CSV and the report tool
- Verification: `check_all` 901 tests, 0 failed
