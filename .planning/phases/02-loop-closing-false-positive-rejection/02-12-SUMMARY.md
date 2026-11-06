---
phase: 02-loop-closing-false-positive-rejection
plan: 12
subsystem: loop-closing
tags: [acceptance, corridor1, look-alikes, merge-smoke, d-15, d-16]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-10 defaults, plan 02-11 merge margins, tools/corridor1_runs.sh and tools/loop_report.py"
provides:
  - "10 corridor1 runs with loop closing on at the plan 02-10 defaults: accept_mono / accept_stereo (3 each), merge_mono / merge_stereo (2 each), outside the repository"
  - "DESIGN 'Smoke, look-alike rejection (Phase 2, 0.10.0)', diagnosis section 'Acceptance', TODO ticks and the open item on the default"
affects: [02-13]

actuals:
  tokens: 15000
  tasks: 3
  commits: 1
plan_head_before: 40965153052bb402762d3c70b9a2cfa2a3049510
plan_head_after: 90d114481412616d9a40baf278703c0f2ae8f2f8

key-files:
  created: []
  modified:
    - docs/DESIGN.md
    - docs/loop-closing-diagnosis.md
    - docs/TODO.md

key-decisions:
  - "No default changed; loop closing stays off (DEC-2026-10-10-1); the numbers go to the user"
  - "Requirements LOOP-01/03/04/MERGE-01 NOT marked complete: the plan's literal criterion 'the start-room return is corrected in every M3 run' is not met in stereo (never detected); the user's agreed reading excludes it, but marking is left to the user"

requirements-completed: []

status: complete
completed: 2026-11-06
duration: "about 2.3 h of runs (12:44 to 15:02 wall) plus about 1 h of reports and documents"
---

# Phase 2 Plan 12: Acceptance on Full Corridor1 Summary

**No documented look-alike was corrected in any of 10 corridor1 runs with loop closing on; every run ended with one map, every applied merge was true, and ATE is below the worst baseline in every run (mono 0.057-0.127 m against 0.5845 m, stereo 0.108-0.116 m against 0.1336 m). The start-room return is corrected in mono where it is detected and was never detected in stereo.**

## The symptom, first

1. **Look-alikes:** none of 2215-2236 vs 692-807, 3210 to 792, 4666 to 4029, 5017 to 2950, nor the opposite-facing 2262 to 1587 was corrected (or even published to the Mapper) in any run. The drift gate rejected 4-19 records per run (translation / path 0.16-0.58 against 0.05 for the same-heading ones; rotation 180 degrees for the opposite-facing ones). The Mapper rejected nothing.
2. **Start-room return** (detection and correction reported separately; the user's agreed reading: a stereo non-detection is not a loop-rejection failure, stated plainly here): mono detected and corrected in accept runs 1-3 (5752->508, 5752->508, 5751->324) and merge run 1; mono merge run 2 did not detect it. **Stereo: not detected in any of the 5 runs** (stops at RANSAC, docs section 7.4), so the stereo return is **not corrected** and this acceptance cannot show it.
3. **ATE:** every run below its mode's bar (table).
4. **Maps / merges:** every run ends with one map; the 4 applied merges (one per M4 run) are class true (ref 0.63-0.88 m); no map lost to a false correction.

## Per-run results

Code: revision `4096515` (library code of `b805a8f`, then tests and docs only), Release rebuilt, `--rate=0 --vocabulary --loop_closing --loop_csv`, global BA on, one run at a time, nothing else running. Reports: `~/data/voyahslam-runs/phase2/reports/02-12-*.md`.

| Mode | Run | ATE (bar) | Maps | Loops corrected / merges | Rejected: drift / normal / Mapper | Look-alikes corrected | Start room detected / corrected | RecentlyLost / Lost | Wall, peak RSS |
|---|---|---|---|---|---|---|---|---|---|
| mono | accept 1 | 0.1151 (0.5845) | 1 | 3 / 0 | 6 / 0 / 0 | none | yes / yes | 2 / 0 | 570 s, 2.43 GB |
| mono | accept 2 | 0.0928 (0.5845) | 1 | 3 / 0 | 19 / 0 / 0 | none | yes / yes | 2 / 0 | 542 s, 2.39 GB |
| mono | accept 3 | 0.1265 (0.5845) | 1 | 4 / 0 | 6 / 0 / 0 | none | yes / yes | 2 / 0 | 553 s, 2.42 GB |
| stereo | accept 1 | 0.1083 (0.1336) | 1 | 4 / 0 | 6 / 0 / 0 | none | no / no | 2 / 0 | 1132 s, 2.97 GB |
| stereo | accept 2 | 0.1082 (0.1336) | 1 | 3 / 0 | 8 / 0 / 0 | none | no / no | 2 / 0 | 1132 s, 2.94 GB |
| stereo | accept 3 | 0.1118 (0.1336) | 1 | 4 / 0 | 4 / 0 / 0 | none | no / no | 2 / 0 | 1128 s, 2.93 GB |
| mono | merge 1 | 0.1062 (0.5845) | 1 | 3 / 1 merge (1782->1428, 0.76 m, true) | 9 / 0 / 0 | none | yes / yes | 3 / 1 (blackout) | 528 s, 2.41 GB |
| mono | merge 2 | 0.0569 (0.5845) | 1 | 3 / 1 merge (1782->1420, 0.88 m, true) | 6 / 0 / 0 | none | no / no | 3 / 1 | 532 s, 2.32 GB |
| stereo | merge 1 | 0.1160 (0.1336) | 1 | 4 / 1 merge (1784->1431, 0.63 m, true) | 6 / 0 / 0 | none | no / no | 3 / 1 | 1085 s, 2.89 GB |
| stereo | merge 2 | 0.1110 (0.1336) | 1 | 3 / 1 merge (1784->1426, 0.67 m, true) | 5 / 0 / 0 | none | no / no | 3 / 1 | 1079 s, 2.88 GB |

Corrected loops per run (query->match image, ref) are in the DESIGN tables. Every corrected loop has class true or "between" (stereo 4143->1893 ref 1.02 m and 5028->552 ref 1.14 m, same places mono corrects at 0.72-0.84 m); none is false (at least 2 m). Corrections took 226-2798 ms; merges 299-336 ms, weld share 0.0012-0.0020, work copy 12-14 ms. No `terminate called`, no `BA failed`, every `app.log` has `atlas:`.

## Criteria verdicts

| Criterion | Verdict |
|---|---|
| (1) no documented look-alike corrected in any run | **Pass** (0 of 10 runs) |
| (2) start-room return corrected where detected | **Pass in mono** (4 of 4 detected); **stereo never detected** (5 of 5), not counted as a rejection failure; mono missed it in 1 of 5 runs (merge 2) |
| (3) ATE no worse than the worst baseline | **Pass**, all 10 runs (mono at most 0.1265 vs 0.5845, stereo at most 0.1160 vs 0.1336) |
| (4) no map lost, no false merge | **Pass** (10 of 10 runs one map; 4 of 4 merges class true) |
| Normal-gate retest (success criterion 4) | The normal gate rejected 0 records in all runs, so 0 true returns rejected (70 mono / 178 / 188 stereo on 2026-10-09) |
| Thin mono margins (TODO) | Held: largest accepted share 0.0610 (2.1x under 0.13), true `\|log s\|` 0.1109 (4.5x under 0.5), rotation 1.09 degrees (4.6x under 5) |

Other observations for the user's decision on switching loop closing on: peak RSS is 2.4x (mono) and 2.0x (stereo) of the baselines (global BA and work copies); the 3 `merged into map` lines per merge in `summary.tsv`'s `merges` column are one merge (Mapper plus two Tracker lines); drift-gate rejections of three stereo runs include one opposite-facing view (4694-4697->634, ref 0.8-1.0 m but 174-176 degrees), not a true return; a short true mono loop (path 2.90 units, translation / path 0.007) was accepted, the first below the earlier 19.5 units (TODO floor item).

## Commits

- `90d1144` docs(02-12): corridor1 acceptance of look-alike rejection (DESIGN section and decisions-log row, diagnosis "Acceptance", TODO ticks: "First: reject same-heading look-alikes", "Drift-consistency check" (already `[x]`, numbers added), "Hypothesis-independent check for merges"; new open item: switching on by default needs the user's approval).

## Verification

`check_all`: 910 of 910 passed (137.6 s), VocabularyEquivalence skipped as before; no flaky test failed. `grep -n 'bool enabled = false' common_region.h` still matches (opt-in). `grep` for the DESIGN section and diagnosis "## Acceptance" match.

## Deviations from Plan

**1. [Reading of the criterion, reported] Stereo start-room return.** The plan's must_have says the start-room return is corrected in every M3 run. In stereo it was never detected (RANSAC, place recogniser), as documented in diagnosis 7.4 and TODO; per the user's agreed reading this is not counted as a loop-rejection failure and no checkpoint was returned, but the literal criterion is not met in stereo. Consequently `requirements-completed` is empty and no requirement was marked complete (the plan does not instruct marking either).

**2. [Tooling] The plan's `$LOGS` was not set;** reports are in `~/data/voyahslam-runs/phase2/reports/02-12-*.md`.

No code or default changed. No auth gates.

## Known Stubs

None.

## Threat Flags

None. T-02-26: all 10 runs reported, symptom first. T-02-27: runs one at a time (the tool refuses overlap), nothing else running; command lines and revisions in each `cmd.txt`.

## Self-Check: PASSED

- `90d1144` is an ancestor of HEAD; `docs/DESIGN.md` contains "Smoke, look-alike rejection (Phase 2", `docs/loop-closing-diagnosis.md` has `## Acceptance`; the 10 run directories have `summary.tsv` rows with exit 0 and numeric ATE.
