---
phase: 02-loop-closing-false-positive-rejection
plan: 01
subsystem: testing
tags: [corridor1, baselines, ate, tum-vi, loop-closing, bash]

requires:
  - phase: 01-ownership-audit
    provides: "0.9.2 library on master (a975ee7) that the baselines are measured on"
provides:
  - "tools/corridor1_runs.sh: N sequential corridor1 runs of an example app, scored by tools/ate.py, one summary.tsv row per run"
  - "Six 0.9.2 no-loop-closing baseline runs on disk (3 mono, 3 stereo) and the D-15 bar per mode"
  - "Reference trajectory for later 'ref' distances: baseline_stereo/run1/trajectory.txt"
  - "Phase 2 decisions D-01, D-02, D-05, D-14, D-15 recorded in DESIGN, REQUIREMENTS, both roadmaps and TODO"
affects: [02-02, 02-12, phase-2-acceptance, phase-2-merge-smoke]

actuals:
  tokens: 3900
  tasks: 3
  commits: 2
plan_head_before: de6498dcd06d36202e1e8e698457df84428380ac
plan_head_after: bfe0b75061330dd214d1c2eefcdcf346565fc136

tech-stack:
  added: []
  patterns:
    - "Corridor1 gate tool: one app at a time, command line + git revision + tree state recorded per run, outputs outside the repository"

key-files:
  created:
    - tools/corridor1_runs.sh
  modified:
    - docs/DESIGN.md
    - docs/TODO.md
    - docs/ROADMAP.md
    - .planning/REQUIREMENTS.md
    - .planning/ROADMAP.md

key-decisions:
  - "D-15 bar fixed by measurement: mono Sim3 0.5845 m (worst of 0.5845 / 0.4080 / 0.3692), stereo SE3 0.1336 m (worst of 0.1076 / 0.0763 / 0.1336)"
  - "LOOP-02 moved to Out of Scope (replaced by LOOP-04, D-02); LOOP-03 and LOOP-04 both built (D-01); verify-before-publish re-chosen (D-05)"

patterns-established:
  - "Busy check by process name (pgrep -x on the 15-character comm), not by command line, so the tool cannot find the shell that started it"

requirements-completed: [LOOP-01, LOOP-02]

coverage:
  - id: D1
    description: "tools/corridor1_runs.sh runs an app on corridor1, scores it with tools/ate.py and writes one summary.tsv row per run"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "tools/corridor1_runs.sh stereo smoke_stereo 1 --max-frames=300 (exit 0, ATE 0.0216 m, 297 of 297 poses); mono smoke_mono (exit 0, ATE 0.0255 m)"
        status: pass
    human_judgment: false
  - id: D2
    description: "Six 0.9.2 baseline runs (3 mono, 3 stereo) on full corridor1 with exit 0 and numeric ATE; reference trajectory kept"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "awk over baseline_{mono,stereo}/summary.tsv (3 rows each, exit 0, numeric ATE) and test -s baseline_stereo/run1/trajectory.txt"
        status: pass
    human_judgment: false
  - id: D3
    description: "Phase 2 decisions and baselines recorded; LOOP-02 out of scope; the two roadmaps agree"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "grep checks of the plan's Task 3 verify block"
        status: pass
      - kind: integration
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (866 tests, 0 failed, 1 skipped vocabulary test)"
        status: pass
    human_judgment: false

duration: 2h
completed: 2026-10-28
status: complete
---

# Phase 2 Plan 1: Corridor1 Run Tool, 0.9.2 Baselines and Phase 2 Decisions Summary

**A committed corridor1 run tool (sequential runs, ATE scoring, summary.tsv), six re-measured 0.9.2 no-loop-closing baseline runs fixing the D-15 bar at mono Sim3 0.5845 m and stereo SE3 0.1336 m, and the user's Phase 2 decisions recorded in DESIGN, requirements and roadmaps.**

## Performance

- **Duration:** about 2 h (about 86 min of it the six full-sequence runs)
- **Started:** 2026-10-27T21:15Z
- **Completed:** 2026-10-27T23:16Z
- **Tasks:** 3
- **Files modified:** 6 in the repository (1 created), plus the run outputs under `~/data/voyahslam-runs/phase2/`

## Accomplishments

- `tools/corridor1_runs.sh <mono|stereo> <label> <count> [app flags...]`: refuses to start while a full_slam app runs, writes `cmd.txt` / `app.log` / `trajectory.txt` / `time.txt` / `ate.txt` per run and a 12-column `summary.tsv`. Checked end to end on 300 frames of each mode.
- The Release apps were rebuilt from the 0.9.2 code (the old binaries predated the merge); six full corridor1 baseline runs were measured one at a time with nothing else running.
- The baseline table sits in DESIGN "Loop Closing" next to the 2026-10-10 numbers, with the D-15 bar per mode named.
- Branch `feat/phase2-loop-rejection` created from master; LOOP-02 moved to Out of Scope; DESIGN section 8 has four 2026-10-27 rows (D-01/D-02, D-05 as `[USER DECISION] 2026-10-27`, D-14, D-15).

## Baseline table (D-14), 0.9.2, full corridor1 (5990 frames), Release, `--vocabulary`, `--rate=0`, no loop closing

| Run | ATE | Maps | Frames, points | RecentlyLost / Lost | Wall | Peak RSS |
|---|---|---|---|---|---|---|
| Mono 1 | Sim3 **0.5845 m** (917 / 5834) | 1 | 1354, 77 999 | 2 / 0 | 557 s | 885 MB |
| Mono 2 | Sim3 0.4080 m (917 / 5833) | 1 | 1562, 94 231 | 2 / 0 | 1952 s (stalled, 47 % CPU) | 965 MB |
| Mono 3 | Sim3 0.3692 m (917 / 5837) | 1 | 1595, 97 341 | 2 / 0 | 513 s | 988 MB |
| Stereo 1 | SE3 0.1076 m (1038 / 5951) | 1 | 1796, 113 457 | 2 / 0 | 1116 s | 1465 MB |
| Stereo 2 | SE3 0.0763 m (1038 / 5951) | 1 | 1776, 113 362 | 2 / 0 | 1082 s | 1462 MB |
| Stereo 3 | SE3 **0.1336 m** (1038 / 5949) | 1 | 1838, 117 536 | 2 / 0 | 1091 s | 1495 MB |

- **D-15 bar:** the worst run per mode is mono run 1 (0.5845 m) and stereo run 3 (0.1336 m). Every loop-closing run of plan 02-12 must be at most that value for its mode.
- **Losses:** two `RecentlyLost` and no `Lost` in all six runs, counted from the Tracker's `-> RecentlyLost` / `-> Lost` state-change info lines. Every run ends in `Tracking` with one map, no merge, no `terminate called`.
- **Spread:** mono 0.369-0.5845 m across identical runs, stereo 0.076-0.134 m. The 2026-10-10 numbers (mono 0.341 / 0.500, stereo 0.098 / 0.138) lie inside or just under these ranges, so the shift shows the width of the baseline, not a change. Per the prohibition, no later comparison reads it as an effect of the fix.
- **Mono run 2:** 1952 s wall at 47 % CPU against 182-183 % for runs 1 and 3, with normal user time (926 s against 938 and 1010 s). Something outside our control stalled the process for about 16 minutes. The run completed with an in-range ATE, so it stays; it is not a speed figure.
- **Revision:** all six runs are at `01eeef0` (0.9.2 library code plus the run tool); the tracked planning/docs files were being edited during the runs, which does not touch the binaries.

## Task Commits

1. **Task 1: Tracer: branch, run tool, fresh Release apps, one short run per mode** - `01eeef0` (chore). Tracer feedback gate: the end-to-end verify passed (stereo smoke ATE 0.0216 m, 297 of 297 poses; mono smoke 0.0255 m, 178 of 178), expansion continued.
2. **Task 2: D-14 baselines (3 mono, 3 stereo)** - no commit (outputs are outside the repository).
3. **Task 3: Record the baselines and the Phase 2 decisions** - `bfe0b75` (docs). `check_all` after the edit: 866 tests, 0 failed (1 vocabulary test skipped as before).

**Plan metadata:** the SUMMARY / STATE / ROADMAP commit that follows this file.

## Files Created/Modified

- `tools/corridor1_runs.sh` - the corridor1 run tool (new, executable)
- `docs/DESIGN.md` - "Baselines re-measured on 0.9.2" paragraph and table in "Loop Closing"; four decisions-log rows
- `docs/TODO.md` - "Decided 2026-10-27 (Phase 2, D-01): option 3, both"; item stays open until plan 02-12
- `docs/ROADMAP.md` - step 6 states the decision
- `.planning/REQUIREMENTS.md` - LOOP-02 struck and listed Out of Scope; traceability rows; open-decision note replaced; LOOP-03/04 wording updated
- `.planning/ROADMAP.md` - Phase 2 open-decision paragraph replaced; requirements line notes LOOP-02 out of scope

## Decisions Made

- The D-15 bar is the worst baseline run of each mode, measured: mono 0.5845 m, stereo 0.1336 m.
- Baseline runs are never overwritten; `baseline_stereo/run1/trajectory.txt` is the reference trajectory for 'ref' distances.
- Mono run 2 is kept in the baseline despite the external stall (complete, in range, and not the worst run, so the bar is unaffected).

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug] Busy check matched by process name instead of `pgrep -f '_full_slam'`**
- **Found during:** Task 1 (writing the tool)
- **Issue:** `pgrep -f` matches whole command lines, so it would also match the shell (or this tool's own caller) whose command line contains `monocular_full_slam`, and the tool would refuse to start.
- **Fix:** `pgrep -x '(monocular|binocular)_full_'` (the kernel cuts the process name at 15 characters). The behavior the plan asks for (never overlap, exit status 2) is unchanged.
- **Files modified:** `tools/corridor1_runs.sh`
- **Verification:** both smoke runs and all six baseline runs started and ran in sequence.
- **Committed in:** `01eeef0`

**2. [Documentation] Date of the baseline measurement**
- The plan names the heading date 2026-10-27; the runs were made on 2026-10-28 (system date), so the DESIGN paragraph says 2026-10-28 while the decision rows keep the decision date 2026-10-27.

---

**Total deviations:** 1 auto-fixed (Rule 1), 1 date note
**Impact on plan:** none on scope; the tool does what the plan specifies.

## Issues Encountered

- `loops_rejected` counts the string `Loop rejected:` as the plan specifies; the 0.9.2 library has no such log line yet (the rejection event arrives in later plans), so the column is 0 in every row now. The existing "Normal gate: ... rejected" debug lines are not counted in it.
- Mono run 2 was stalled externally for about 16 minutes (see above).

## Known Stubs

None.

## Threat Flags

None. The tool writes only under `$VOYAHSLAM_RUNS/<label>` (label restricted to `[A-Za-z0-9._-]`, all paths quoted, no `rm`); each run records its command line, git revision and tree state in `cmd.txt` (T-02-01, T-02-02).

## Requirements note

`requirements-completed` repeats the plan's `requirements` field as the template requires. LOOP-01 is advanced, not satisfied: its acceptance is plan 02-12. LOOP-02 is Out of Scope (D-02). `requirements mark-complete` was therefore not run, so the traceability rows stay "Pending" (LOOP-01) and "Out of Scope (D-02)" (LOOP-02).

## Next Phase Readiness

- Ready for plan 02-02. The acceptance bar, the reference trajectory and the run tool exist; later gates reuse `tools/corridor1_runs.sh` with `--loop_closing`.
- The tool prints no figure for rejected loops until the rejection log line exists; the plan that adds it should keep the text `Loop rejected:` or update the tool.

## Self-Check: PASSED

- `tools/corridor1_runs.sh` exists and is executable; `docs/DESIGN.md`, `.planning/REQUIREMENTS.md` carry the strings from the plan's verify block.
- Commits `01eeef0` and `bfe0b75` are ancestors of HEAD on `feat/phase2-loop-rejection`.
- Both baseline `summary.tsv` files hold 3 rows with exit 0 and numeric ATE; `baseline_stereo/run1/trajectory.txt` is non-empty; all six app logs contain `tracker state:` and `atlas:` and none contains `terminate called`.

---
*Phase: 02-loop-closing-false-positive-rejection*
*Completed: 2026-10-28*
