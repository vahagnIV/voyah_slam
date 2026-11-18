---
phase: 03-multi-map-and-global-ba-hardening
plan: 04
subsystem: global-ba-measurement
tags: [global-ba, time-budget, corridor1, measurement, stop-latency, decision]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plans 03-01..03-03: time budget, in-iteration cut, per-iteration and memory log lines, tools/corridor1_runs.sh phase3 columns"
provides:
  - "DESIGN subsection 'Global BA time-budget measurement (Phase 3, M1/M2)': every corridor1 global BA run, chi2 curves, stop-wait table, candidate budgets"
  - "The user's decision: default GlobalBaOptions::time_budget_s = 30 s (D-03), recorded in DESIGN (candidate section + decisions log)"
  - "Full-configuration reference runs (gba_mono, gba_stereo) for plan 03-05"
affects: [03-05, 03-06, 03-14]

actuals:
  tokens: 14000
  tasks: 3
  commits: 2
plan_head_before: d83e95cb04835b9ca7274860599c077285ca904a
plan_head_after: 95ce2c83b927663d2309dfbb6398746e780c71cf

tech-stack:
  added: []
  patterns:
    - "A library default taken from measured per-iteration chi2 and time, chosen by the user at a checkpoint"

key-files:
  created: []
  modified:
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-03: default GlobalBaOptions::time_budget_s = 30 s (user: 'Pick 30', 2026-11-18); applied in code by plan 03-06"

requirements-completed: [GBA-01]

duration: "about 1h 40m of work plus the wait for the decision (13h 12m wall, 00:45 to 13:57 +04:00)"
completed: 2026-11-18
status: complete
---

# Phase 3 Plan 04: Global BA budget and stop-wait measurement Summary

**Six corridor1 runs (2 mono, 2 stereo, 2 stop-wait) with per-iteration chi2 and time tables, the Slam::Stop() wait measured at 0.9-2.5 s (was 6-8 s), and the user's choice of 30 s as the default global BA time budget.**

## Performance

- **Tasks:** 3 (1 tracer, 1 auto, 1 decision checkpoint)
- **Files modified:** 2 (docs/DESIGN.md, docs/TODO.md)
- **Commits:** 2 production-side doc commits (the runs themselves leave no repo files)

## Accomplishments

- M1 (D-03): four full corridor1 runs with loop closing and no budget, tabulated per global BA run (Frames, points, setup, iterations, total ms, max iteration and solve ms) and per chi2 curve (time to 90 / 95 / 99 % of the drop).
- M2 (D-06): two `stop_stereo` runs stopped while a global BA was in progress; the stop wait is 0.9-1.1 s on a stereo map of about 1150 Frames and 1.6-2.5 s on the mono map, against 6-8 s before. Stated as a measurement, not a promise.
- Candidate budgets (20 / 30 / 45 s) with the largest stereo run each implies, the chi2 share kept and the mono runs each would have rescued.
- The user's decision recorded: 30 s.

## The runs (`summary.tsv`, verified against the run directories)

| Run | Wall | Peak RSS | ATE | Maps | Global BA runs (finished / interrupted) | Longest global BA | Stop() |
|---|---|---|---|---|---|---|---|
| `gba_mono` 1 | 671 s | 2.25 GB | Sim3 0.0993 m (918 / 5836) | 1 | 1 / 2 | 42.3 s (interrupted) | 2516 ms |
| `gba_mono` 2 | 621 s | 2.25 GB | Sim3 0.1045 m (918 / 5837) | 1 | 0 / 3 | 45.9 s (interrupted) | 1654 ms |
| `gba_stereo` 1 | 1203 s | 2.74 GB | SE3 0.1057 m (1038 / 5982) | 1 | 3 / 1 | 78.5 s (interrupted) | 2.4 ms |
| `gba_stereo` 2 | 1166 s | 2.78 GB | SE3 0.1130 m (1039 / 5957) | 1 | 2 / 1 | 65.7 s (interrupted) | 107.8 ms |
| `stop_stereo` 1 | 899 s | 2.58 GB | SE3 0.0363 m (536 / 5009) | 1 | 1 / 1 | 43.6 s | 1121.5 ms |
| `stop_stereo` 2 | 871 s | 2.62 GB | SE3 0.0363 m (536 / 5010) | 1 | 2 / 1 | 20.4 s | 905.1 ms |

All six exited 0. The first four runs (`gba_mono`, `gba_stereo`) are the "full" configuration reference for plan 03-05 (ATE, maps, peak RSS above). Stereo run 1 overlapped a `check_all` run (CPU contention) and still agreed with stereo run 2 (ATE 0.1057 vs 0.1130 m, same map count, 78.5 vs 65.7 s longest global BA, both interrupted by the next correction).

## Decisions for plan 03-06

**Default `GlobalBaOptions::time_budget_s` (D-03), user decision, 2026-11-18, verbatim:**

> "Pick 30"

Context of the choice: the user first asked "It's a default, right? The parameter is configurable" and was told yes. It is only the default of `GlobalBaOptions::time_budget_s`; library users set any positive value or +infinity, and the apps override it with `--gba_time_budget=S` (`inf` = unbounded). Chosen option: the candidate **30 s**.

Why 30 s (the measured table, DESIGN "Candidate budgets"):

| Budget | Largest stereo run ends | chi2 over last, finished stereo | Mono runs cut by the next correction |
|---|---|---|---|
| none (today) | 78.5 s (interrupted, nothing published) | 0 | all three lost |
| 20 s (rejected) | <= 27 s | +0.12 % | all three published, but stereo (2, 3) keeps one iteration only, +23.67 % chi2 above where one more iteration takes it |
| **30 s (chosen)** | **<= 39 s** | +0.08 % / +0.05 % | (1, 1) and (2, 1) published, (2, 2) not (its iteration 2 is a 9.5 s solve); published chi2 within about 0.7 % of a full run |
| 45 s (rejected) | <= 53 s | +0.01 % | none rescued (the interruptions came at 39-46 s) |

Notes for plan 03-06 and later plans:
- Plan 03-06 sets the default in code; this plan changed no behaviour. DESIGN records the decision in the candidate-budgets section and the decisions log (commit `95ce2c8`).
- Risk named at the checkpoint: the measurement is corridor1 only, two runs per mode, and the same map size does not cost the same time (stereo maps of about 1150 Frames took 18.0, 20.4 and 43.6 s). Plan 03-14's acceptance runs check ATE against the Phase 2 bars for whichever value is set (T-03-11).
- A budget below the first-iteration time (14-19 s here) cannot bound a run below that time at all (D-05, D-19).

## Stop() wait

The `Slam::Stop()` wait is still 0.9-2.5 s (stereo 0.9-1.1 s, mono 1.6-2.5 s; next-correction cuts 0.7-3.3 s). The waits fell in iteration 0 or 1, in the Schur build or a linear solve, which g2o cannot stop (up to 14-17 s in iteration 0 of the interrupted runs; setup is 0.1-0.5 s and had finished). RESEARCH A10 (raise the GlobalBA stop flag before `Slam::Stop()` joins the Tracker and the LoopCloser) is recorded in `docs/TODO.md` ("Global BA iteration or size cap") as the next option, not done here. No hard latency number is promised (D-06).

## Task Commits

1. **Task 1 (tracer): M1 runs, 2 mono + 2 stereo full corridor1 runs, no budget** - no commit (no repository files, by plan); outputs under `/home/vahagn/data/voyahslam-runs/phase3/gba_mono` and `gba_stereo`
2. **Task 2: M2 stop-wait runs and the DESIGN measurement section** - `d9a3c1a` (docs; `docs/DESIGN.md`, `docs/TODO.md`)
3. **Task 3 (decision checkpoint): default budget** - decision recorded in DESIGN, commit `95ce2c8` (docs)

**Plan metadata:** the SUMMARY / STATE / ROADMAP commit that follows this file.

## Files Created/Modified

- `docs/DESIGN.md` - subsection "Global BA time-budget measurement (Phase 3, M1/M2)" (tables 1-3, "Candidate budgets"), the 30 s decision, a decisions-log row
- `docs/TODO.md` - measured stop wait and the RESEARCH A10 option; the chi2-at-start logging item

## Decisions Made

- Default global BA time budget is 30 s (D-03), by the user; set in code by plan 03-06.

## Deviations from Plan

None - plan executed exactly as written. (The DESIGN decisions-log row and the "Decision" paragraph were added in the checkpoint continuation per CLAUDE.md's rule that design decisions are recorded in DESIGN in the same change; no code changed.)

## Issues Encountered

- Stereo run 1 overlapped a `check_all` run (CPU contention); its results agree with stereo run 2, so both are kept.
- Iteration 0's starting chi2 is not logged, so the drop of iteration 0 itself is not visible in the curves (TODO item).

## Known Stubs

None.

## Threat Flags

None - documentation only.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Plan 03-05 can use `gba_mono` / `gba_stereo` as its "full" configuration.
- Plan 03-06 can set `time_budget_s` default to 30 s and wire `--gba_time_budget`.

## Self-Check: PASSED

- docs/DESIGN.md and docs/TODO.md exist and contain the measurement section and the decision.
- Commits `d9a3c1a` and `95ce2c8` are ancestors of HEAD.
- Run directories and `summary.tsv` for `gba_mono`, `gba_stereo`, `stop_stereo` exist; table values match them.
