---
phase: 02-loop-closing-false-positive-rejection
plan: 09
subsystem: loop-closing
tags: [loop-closing, diagnosis, dry-run, defaults, margins, corridor1, decisions]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plan 02-08: --loop_csv, --loop_dry_run, tools/loop_report.py, tools/corridor1_runs.sh RUNDIR; plan 02-05: DryRun mode of the Mapper; plan 02-07: LoopCandidateRecord"
provides:
  - "docs/loop-closing-diagnosis.md: the rebuilt false-loop diagnosis (D-17): method, commands, revision, seven dry runs of full corridor1 (stereo 2, mono 3, merge runs 2), tables, proposals, the user's decisions with the margins of the chosen values"
  - "The user's decisions for plan 02-10 (below), each with its reasoning"
  - "Run outputs outside the repository: ~/data/voyahslam-runs/phase2/{dryrun_stereo,dryrun_mono,dryrun_mono3,dryrun_merge_stereo,dryrun_merge_mono}, reports in reports/02-09-*.md"
affects: [02-10, 02-11, 02-12, 02-13]

actuals:
  tokens: 12200
  tasks: 3
  commits: 2
plan_head_before: 3d33527bc4e2fdd854079af84ea3d50d336d8ae0
plan_head_after: 23d8148a8c050d5763cfcbcaf2a119770a4fa436

tech-stack:
  added: []
  patterns:
    - "Defaults are measured on an uncorrected map (dry run), with a margin to the nearest true and the nearest false value, and checked on a run they were not fitted on"

key-files:
  created:
    - docs/loop-closing-diagnosis.md
  modified:
    - docs/TODO.md

key-decisions:
  - "Translation drift bound, both modes: translation residual / path > 0.05 rejects; floor 0, rate 0.05"
  - "Rotation: flat 5 degrees, no rate, both modes. Scale |log s|: mono 0.25, stereo 0.05, no rate"
  - "max_outlier_share 0.13 for loops and merges in both modes; min_verification_observations 2000; merges gate the weld share at 0.13"
  - "Keep the work copy; retry TooFewObservations, keep remembering EvaluationFailed; fix the g2o _sizePoses crash (plan 02-10)"

patterns-established:
  - "One more run on new data before the defaults are finished: the third mono run moved the mono scale margin from 2.5x to 1.29x and the share margin to the true side from 1.36x to 1.19x, without crossing 1"

requirements-completed: [LOOP-01, LOOP-03, LOOP-04, MERGE-01]

coverage:
  - id: D1
    description: "Six full corridor1 dry runs (mono 2, stereo 2, mono merge 1, stereo merge 1) plus a third mono run: all exit 0, every loops.csv has DryRun rows, no app.log has a 'Loop corrected:' or 'merged into map' line"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "awk on each summary.tsv (exit 0 count = runs asked), grep '^rejected,.*DryRun' on each loops.csv, grep -c on each app.log (0 and 0); dryrun_mono3: exit 0, 518.5 s, 23 DryRun rows, 0 / 0"
        status: pass
    human_judgment: false
  - id: D2
    description: "docs/loop-closing-diagnosis.md holds the method, commands, revision, tables of true and false residuals and shares per mode, merge shares, work-copy cost, proposals with margins, the decisions and the margins of the chosen values"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "grep of 'Dry-run measurement', 'Proposed defaults', 'loop_report.py' in the document; commits 135a758, 23d8148"
        status: pass
    human_judgment: false
  - id: D3
    description: "Chosen values (translation/path 0.05, rotation 5 deg, mono scale 0.25, stereo scale 0.05, share 0.13, observations 2000) reject no true record and let no false loop pass both the drift bound and the share bar, on three mono runs and two stereo runs (third mono run as hold-out)"
    requirement: LOOP-01
    verification:
      - kind: other
        ref: "scratch margin script over the loops.csv files: mono 0 of 380 true records rejected, 0 of 51 false records pass the drift bound, 0 of 7 detected false loops pass both; stereo 0 of 1756 and 0 of 27 and 0 of 4; margins in the document section 7.3"
        status: pass
    human_judgment: false
  - id: D4
    description: "The user's decisions on the defaults and open questions are recorded verbatim for plan 02-10"
    requirement: LOOP-01
    verification: []
    human_judgment: true
    rationale: "A decision is the user's, not testable; recorded below and in the document section 7.2, and DESIGN gets them from plan 02-10."
  - id: D5
    description: "Thin mono margins: share bar 1.19x above the largest true share, scale guard 1.29x above the largest true |log s|, rotation 2.84x; the mono start room return is detected in 2 of 3 runs and the stereo one in none (place recogniser)"
    verification: []
    human_judgment: true
    rationale: "No extra tests (project preference: validation gaps are manual release-gate steps). Plan 02-12's N = 3 acceptance runs per configuration are where a true return dropped by these bounds, or an undetected start room return, would show; TODO items added."

duration: "dry runs 86 min of wall time in total (seven runs); analysis and writing not timed separately"
completed: 2026-11-03
status: complete
---

# Phase 2 Plan 9: Dry-Run Measurement, Diagnosis and Decided Defaults Summary

**Seven full corridor1 dry runs on the uncorrected map (stereo 2, mono 3, one merge run per mode) give the measured separation behind every default: translation residual / path above 0.05 rejects every false loop seen (3.0x to 5.4x below the nearest false, 3.0x to 4.0x above the largest true) and the outlier share bar 0.13 backs it up; the user decided the values below, and a third mono run checked them on data they were not fitted on without crossing a margin of 1.**

## Performance

- **Duration:** dry runs 86 min wall in total (the third mono run 8.6 min); analysis and writing not timed separately
- **Completed:** 2026-11-03
- **Tasks:** 3 (two auto, one decision checkpoint)
- **Files modified:** 2 (1 created), plus run outputs and reports outside the repository

## Accomplishments

- **Task 1 (earlier session).** Six dry runs on full corridor1 with every gate measuring only: stereo 2, mono 2, one merge run per mode (`--drop_frames 1500:1700`). All exit 0, none corrected or merged, ATE inside the 0.9.2 baseline spread, copy at most 53 ms, peak RSS 1.4x to 1.7x of the baselines.
- **Task 2 (earlier session).** `docs/loop-closing-diagnosis.md` (D-17): the problem, the rebuilt instruments, the commands, the tables, the proposals and what the numbers cannot tell. Commit `135a758`.
- **Task 3 (this session).** The user decided every item (below). The user asked for one more mono run: `dryrun_mono3`, same flags and binaries, 518.5 s, exit 0, 0 corrected, 0 merged, 23 DryRun attempts (all evaluated), ATE 0.4352 m, peak RSS 1170 MB, copy median 18.5 ms / max 47.4 ms. Margins of the chosen values were computed on all three mono runs, on run 3 alone as hold-out, and on the stereo runs. Document section 7 and the TODO items: commit `23d8148`.

## Decisions for plan 02-10

Recorded as the user gave them (walked through with the orchestrator, item by item). Plan 02-10 implements exactly these.

**(a)+(b) Translation drift bound, BOTH modes (stereo and mono): option (c) — reject when translation residual / path length > 0.05. No floor (floor 0, rate 0.05) in both modes.** The user chose the simple percentage rule over option (b)'s fitted 12-spacing floor (the floor's short-path purpose is untested by the data) and over stereo's 0.5 m + 0.01 proposal (one rule for both modes; stereo margins 4x/5.4x are ample). A TODO item was added: revisit a translation floor if short true loops are ever seen rejected.
- **Rotation: flat 5 degrees, no per-path rate, both modes.** The per-path rate would reintroduce the mono unit problem; flat 5 degrees gives 4.3x to true and 36x to opposite-facing.
- **Scale `|log s|`: mono 0.25, stereo 0.05, no rate (guards only).**

**(c) `max_outlier_share` 0.13, one bar shared by loops and merges in both modes (D-09 unchanged).**

**(d) `min_verification_observations` 2000.**

**(e) Merges: gate the weld share (`WeldWindows`' own share, before the weld removes outliers) at the same 0.13 bar.** A TODO item was added: a look-alike FIRST merge has no measured protection beyond the visual gates (no share separated the 4 look-alike merges; weld shares 0.007-0.019 inside the true range).

**(f) Keep the work copy; the undo journal stays in TODO as the fallback if Android (`voyah_jni`) memory matters.**

**(g) Option 2: RETRY `TooFewObservations` rejections (the LoopCloser must not remember them, and the Mapper's recently-rejected guard must not skip their repeats); keep REMEMBERING `EvaluationFailed` (as today).** This needs a small code change in plan 02-10.

**(h) Fix the g2o `_sizePoses > 0` crash in plan 02-10** (`run_pass` returns false when no level-0 edge touches a free pose, so the weld/merge is rejected as `EvaluationFailed`), with a `BundleAdjustTest` for the all-pairs-wrong case.

**Also:** a TODO item for the stereo start-room return not being detected (all candidates stop at RANSAC, 50-91 BoW matches; place recogniser limit, not a Phase 2 gate; plan 02-12 cannot show a corrected stereo start-room return).

**Remeasure:** the user asked for ONE MORE mono dry run (a third mono run) before finishing, to check the chosen values on new data. Done; below.

## The third mono run (hold-out) and the margins of the chosen values

Margin to true = bound / largest true value; margin to false = smallest false value / bound. Mono rows use all three runs, run 3 alone in brackets. Stereo uses the two main runs (no third stereo run was asked for). Full tables: `docs/loop-closing-diagnosis.md` section 7.3.

| component (chosen bound) | mode | largest true | smallest false | margin to true | margin to false |
| --- | --- | --- | --- | --- | --- |
| translation / path (0.05) | mono | 0.0166 (run 3: 0.0084) | same-heading 0.1617 (run 3: 0.1948); opposite-facing 0.0284 | 3.01x (run 3: 5.98x) | 3.23x (run 3: 3.90x); opposite-facing 0.57x, not rejected by translation |
| translation / path (0.05) | stereo | 0.0125 | same-heading 0.2676; opposite-facing 0.2707 | 4.01x | 5.35x; 5.41x |
| rotation (5 deg) | mono | 1.758 deg | opposite-facing 179.56 deg; same-heading 0.331 not separated | 2.84x | 35.9x |
| rotation (5 deg) | stereo | 1.171 deg | opposite-facing 179.80 deg | 4.27x | 35.96x |
| `abs(log s)` (mono 0.25, stereo 0.05) | mono | 0.1938 (runs 1-2: 0.0983) | none separates (false up to 0.1014) | 1.29x | - |
| `abs(log s)` (stereo 0.05) | stereo | exactly 0 | exactly 0 | no finite ratio | - |
| outlier share (0.13) | mono | 0.1089 | 0.1679 (run 3: 0.2006) | 1.19x | 1.29x (run 3: 1.54x) |
| outlier share (0.13) | stereo | 0.0820 | 0.4505 | 1.58x | 3.47x |
| observations (2000) | mono / stereo | smallest true attempt 4878 / 9128 | smallest false attempt 8951 / 23159 | 2.44x / 4.56x | not a separator |
| merge weld share (0.13) | mono / stereo | true max 0.0437 / 0.0404 (between 0.0564 / 0.0419) | look-alike merges 0.0067-0.0185 pass | 2.98x / 3.22x | no protection |

**Stop condition: not tripped.** On run 3 and on all runs: 0 of 380 mono true records (0 of 1756 stereo) rejected by any chosen drift value; 0 of 40 same-heading false records pass the drift bound (stereo 0 of 24); no detected false loop passes both the drift bound and the share bar (mono 0 of 7 attempts, stereo 0 of 4). Every margin to true is above 1.

**Symptom view with the chosen values.**
- Look-alikes: every detected one breaks both the drift bound and the share bar. Mono: 2215-2236 vs 692-807 (runs 1 and 3, translation/path 0.206 and 0.208, share 0.168 and 0.201), 3210 to 792 (runs 2 and 3, 0.195 and 0.196, shares 0.259 and 0.251), 5017 to 2950 (runs 1 and 2, 0.272 and 0.269, shares 0.276 and 0.324). Stereo: 4666 to 4029 (0.578 and 0.581, shares 0.472 and 0.450), 5017 to 2950 (0.269 and 0.270, shares 0.728 and 0.659). The opposite-facing 2262 to 1587 is rejected by the normal gate and, with it off, by the 5-degree rotation bound at 36x. Pairs not detected in a run have nothing to correct (listed in the document, 7.4).
- Start room return: mono detected in runs 1 and 2 (5752->486, 5751->328) and passes every chosen value (translation/path 0.0028 and 0.0032, 15.6x to 17.9x below the bar; share 0.023 and 0.021; scale 0.046 and 0.050). **Not detected in run 3** (all 64 candidate records stop at RANSAC). **Stereo: not detected in either run.**
- ATE with against without loop closing: plan 02-12.

## Carried caveats (also TODO items and document section 7.5)

- **Mono share bar: 1.19x above the largest true share (0.1089, and 0.1015 in run 3; 0.0959 in run 2), 1.29x below the smallest false.** The drift bound (3.0x to 3.2x) is the stronger separator in mono. A true loop dropped by the share bar is remembered.
- **Mono scale guard: 1.29x above the largest true `|log s|`** (0.194 on 115 m paths in run 3; 0.098 in runs 1-2): mono scale drift differs between runs. It rejects nothing measured.
- **Mono rotation: 2.84x** (was 4.6x on runs 1-2).
- **No translation floor:** the shortest true paths are 19.5 map units (mono) and 4.95 m (stereo), where the true ratio is far below 0.05; the data cannot say whether short loops would be rejected.
- **A look-alike first merge has no measured protection** beyond the visual gates. In both merge runs the first merge was true.
- **Start room return:** stereo never detected, mono in 2 of 3 runs: place-recogniser limits. Plan 02-12 can show a corrected start room return in mono only when it is detected.
- **Opposite-facing pairs are not rejected by translation/path in mono (0.57x);** rotation (36x) and the normal gate reject them.
- **One dataset, one trajectory,** a reference with its own error (about 0.1 m), mono rows resting on few distinct false places (four same-heading, two of them from run 3).
- **The retry of `TooFewObservations` and the g2o fix cannot be shown on these data:** no attempt was thin (smallest 4878 observations) and no merge had grossly wrong pairs.

## Task Commits

1. **Task 1: six dry runs** - none (run outputs outside the repository)
2. **Task 2: diagnosis document** - `135a758` (docs)
3. **Task 3: decisions, third mono run, margins, TODO items** - `23d8148` (docs)

## Deviations from Plan

### Auto-fixed Issues

None - the plan was executed as written, with the Task 3 checkpoint resolved by the user.

### Additions at the user's request

**1. [Remeasure option] A third mono dry run before finishing**
- **Reason:** the user chose to check the decided values on new data before plan 02-10 sets them.
- **Result:** `dryrun_mono3` (same flags, same binaries, new label so earlier outputs stay untouched); no margin crossed 1; three mono margins narrowed (section 7.1 of the document).

## Issues Encountered

- A background wait of 3 minutes was moved to the background by the tool; no second copy of the run was started (checked with `ps`: one run only). Nothing is left running.
- The report script keeps `__pycache__` out of `tools/` (run with `PYTHONDONTWRITEBYTECODE=1`).

## Known Stubs

None. (Documentation only; no stub patterns introduced.)

## Threat Flags

None. T-02-21 mitigated: commands, revision and per-run tables are in the document and the decisions here. T-02-22 mitigated: every one of the seven `app.log` files was checked and holds no `Loop corrected:` and no `merged into map` line.

## Next Phase Readiness

Plan 02-10 can set the defaults exactly as listed under "Decisions for plan 02-10", including the two code changes (retry `TooFewObservations`, fix the g2o crash with a `BundleAdjustTest`), and must record the decisions in DESIGN (decisions log) in the same change. Plan 02-12 should watch the thin mono margins (share 1.19x, scale 1.29x, rotation 2.84x) and expects the mono start room return in about 2 of 3 runs and the stereo one in none.

## Self-Check: PASSED

- Created file present: docs/loop-closing-diagnosis.md; reports 02-09-dryrun_{stereo,mono,mono3,merge_stereo,merge_mono}.md present under ~/data/voyahslam-runs/phase2/reports
- Commits 135a758 and 23d8148 are ancestors of HEAD
- Acceptance criteria: dryrun_mono3 `grep -c` 'Loop corrected:' and 'merged into map': 0 and 0; document contains 'Dry-run measurement', 'Proposed defaults', 'loop_report.py'
