# Loop-closing false-positive diagnosis (rebuilt)

This file replaces the lost `.superpowers/sdd/2026-10-09-loop-closing/false-loop-diagnosis.md`
(Phase 2, decision D-17). That file was never committed and is gone. Everything below can be
reproduced from the commands in section 3; nothing here depends on a file outside the repository
except the dataset and the run outputs it names.

## 1. The problem, in plain words

On TUM-VI corridor1 the same-looking stretches of corridor repeat 7 to 30 m apart with the same
heading. ORB-SLAM3's visual gates (and ours, which copy them) accept such a pair as "the same place":
the images match, the Sim3 fits, the normal gate sees equal normals. The correction then pulls two
different places together. After one such correction the next local bundle adjustment starts at
10^7 to 10^8 with 25 to 60 percent outliers and the trajectory error (ATE) ends up worse than without
loop closing (mono 0.679 / 0.669 m against 0.341 / 0.500 m; stereo 1.295 / 18.16 m against
0.098 / 0.138 m, fix-round-1 smoke, 2026-10-10). That is why loop closing is opt-in.

The user's symptom, in the order the numbers are judged in this document:

1. Are the documented look-alikes corrected? (2215-2236 vs 692-807, 3210 to 792, 4666 to 4029,
   5017 to 2950, and the opposite-facing 2262 to 1587.)
2. Is the return to the start room at the end of the run (query in the last mocap interval,
   match in the first) still found and corrected?
3. ATE with loop closing against ATE without.

This plan (02-09) measures; it corrects nothing. Items 1 and 2 are answered below as "would the
proposed bounds reject it / pass it". Item 3 is plan 02-12's acceptance.

## 2. What was lost and how it is rebuilt

The lost diagnosis found, from logs, that the false pairs pass every ORB-SLAM3 gate. What could not
be recovered is the numbers behind any bound. Phase 2 rebuilt the instruments instead of the file:

- **Records.** The LoopCloser publishes one `LoopCandidateRecord` per candidate, covisible
  confirmation and later-query confirmation (gate reached, counts, drift residual, path), opt-in
  (plan 02-07).
- **CSV.** `--loop_csv` writes candidate, detected and rejected rows with timestamps (plan 02-08).
- **Report.** `tools/loop_report.py` maps timestamps to image indices, classifies each pair against a
  reference trajectory, and prints the symptom view, the published loops and the distributions.
- **Dry run.** `--loop_dry_run` makes the Mapper attempt every loop and merge on its work copy,
  measure the outlier shares, and discard it (reason `DryRun`). Why a dry run (RESEARCH Critical
  Finding 2): after one false correction every later true return is measured in a corrupted map, so
  a bar fitted on a run that corrects is fitted on the wrong numbers. The dry run measures every
  return on the one uncorrected map.

## 3. Method and commands

- **Revision.** Branch `feat/phase2-loop-rejection` at `3d33527` (code of plan 02-08, `f11a960`);
  Release apps rebuilt from it before the runs. Every gate measures only: drift bounds infinite,
  `max_outlier_share` 1.0, `min_verification_observations` 0.
- **Dataset.** `$HOME/Downloads/dataset-corridor1_1024_16` (5990 images), vocabulary
  `$HOME/data/vocabulary/ORBvoc.bin`, `--rate=0`, one run at a time with nothing else running.
- **Runs** (output under `$HOME/data/voyahslam-runs/phase2/`):

```
tools/corridor1_runs.sh stereo dryrun_stereo 2 --loop_closing --loop_dry_run --loop_csv RUNDIR/loops.csv
tools/corridor1_runs.sh mono   dryrun_mono   2 --loop_closing --loop_dry_run --loop_csv RUNDIR/loops.csv
tools/corridor1_runs.sh stereo dryrun_merge_stereo 1 --loop_closing --loop_dry_run --loop_csv RUNDIR/loops.csv --drop_frames 1500:1700
tools/corridor1_runs.sh mono   dryrun_merge_mono   1 --loop_closing --loop_dry_run --loop_csv RUNDIR/loops.csv --drop_frames 1500:1700
# 2026-11-03, after the user's decisions (section 7): one more mono run, same flags, new label
tools/corridor1_runs.sh mono   dryrun_mono3  1 --loop_closing --loop_dry_run --loop_csv RUNDIR/loops.csv
```

The third mono run used the same Release binaries (built 2026-10-28 from the code of plan 02-08; the
branch gained only documentation commits since; its `cmd.txt` records revision `135a758`).

- **Reports** (kept under `$HOME/data/voyahslam-runs/phase2/reports/02-09-<label>.md`):

```
R=$HOME/data/voyahslam-runs/phase2; D=$HOME/Downloads/dataset-corridor1_1024_16
python3 tools/loop_report.py $R/dryrun_stereo/run1 $R/dryrun_stereo/run2 --dataset $D \
    --reference $R/baseline_stereo/run1/trajectory.txt --mode stereo --markdown
python3 tools/loop_report.py $R/dryrun_mono/run1 $R/dryrun_mono/run2 --dataset $D \
    --reference $R/baseline_stereo/run1/trajectory.txt --mode mono --markdown
# the same for dryrun_merge_stereo/run1 (--mode stereo), dryrun_merge_mono/run1 (--mode mono)
# and dryrun_mono3/run1 (--mode mono; report 02-09-dryrun_mono3.md)
```

- **Classes.** The reference trajectory is the stereo baseline run 1 (no loop closing). A pair is
  *true* if the reference poses of its two Frames are at most 1 m apart, *false* if at least 2 m
  apart, *between* otherwise. The start room return is a query in the last mocap interval
  (274.4..299.5 s) with a match in the first (0.0..26.8 s). The reference is a tracked trajectory with
  its own error (about 0.1 m ATE), which is why the classes leave a 1 to 2 m gap.
- **Which records feed the drift numbers.** Every `candidate` row of kind `Loop` with
  `has_drift = 1` (it reached the drift measurement), class true or false. A place is usually
  represented by several rows (the candidate and its covisible confirmations), so the counts below
  are records; the number of distinct place pairs (40-image buckets) is given where it matters.
  The residuals are measured on the uncorrected map (RESEARCH Pitfall 3).
- **Margin.** For a bound `B(path)` the margin to the true side is `min(B / value)` over the true
  records, and the margin to the false side is `min(value / B)` over the false records. A margin of
  8x means the bound sits 8 times above the largest true value and the smallest false value is 8
  times above the bound. Every component is computed the same way; the appendix has the code.
- **Acceptance of the runs.** None of the six `app.log` files holds a `Loop corrected:` or a `merged
  into map` line (checked with `grep -c`: 0 for each); every `loops.csv` has `DryRun` rejection rows.

## 4. Dry-run measurement (2026-10-28)

### 4.1 The six runs

| run | exit | wall s | peak RSS MB | ATE m | candidate rows | detected rows | DryRun rows | corrected / merged | maps at the end |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| dryrun_stereo run1 | 0 | 1001.8 | 2078 | 0.0609 | 6738 | 205 | 35 | 0 / 0 | 1 |
| dryrun_stereo run2 | 0 | 1003.8 | 2098 | 0.0941 | 6948 | 220 | 34 | 0 / 0 | 1 |
| dryrun_mono run1 | 0 | 553.9 | 1516 | 0.3134 | 5311 | 19 | 15 | 0 / 0 | 1 |
| dryrun_mono run2 | 0 | 553.5 | 1543 | 0.3461 | 5378 | 17 | 14 | 0 / 0 | 1 |
| dryrun_mono3 run1 (third mono run, section 7.1) | 0 | 518.5 | 1170 | 0.4352 | 4022 | 64 | 23 | 0 / 0 | 1 |
| dryrun_merge_stereo run1 | 0 | 972.0 | 2234 | 0.0531 (a) | 10169 | 275 | 29 (15 loops, 14 merges) | 0 / 0 | 2 (b) |
| dryrun_merge_mono run1 | 0 | 534.5 | 1650 | 0.0316 (a) | 8603 | 159 | 27 (11 loops, 16 merges) | 0 / 0 | 2 (b) |

(a) The ATE of the merge runs covers only the poses of the active map after the gap (502 of 4256
and 503 of 4279 matched poses); it is not comparable with the others. (b) A dry run never applies a
merge, so the two maps of a `--drop_frames` run stay two maps by design; the dry-run loop runs have
one map at the end. ATE of the loop dry runs lies inside the 0.9.2 baseline spread (stereo
0.076-0.134 m, mono 0.369-0.585 m), as it must: nothing is corrected. Tracker state changes
`-> RecentlyLost`: stereo 2 and 2 (baseline 2), mono 4, 4 and 4 (third run; baseline 2), no `-> Lost` in the loop
dry runs (the merge runs lose once, at the dropped frames); mono's two extra are timing and are
noted for plan 02-12, not read as an effect.

### 4.2 Symptom view (look-alikes and the start room return)

"Furthest gate" is the last gate any candidate record near the pair reached (`None` = passed all of
ORB-SLAM3's gates and the normal gate). "Trans / proposed bound" divides the pair's translation
residual by the bound of section 5 (stereo `0.5 m + 0.01 path`; mono option (b)
`12 spacings + 0.005 path`).

| mode | run | pair | records near it | furthest gate | published as | rot deg, trans, path, trans/path | trans / proposed bound | outlier share (DryRun) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| stereo | 1 | 2215-2236 vs 692-807 | 14 | Projection | not detected in this run | - | - | - |
| stereo | 1 | 3210 to 792 | 3 | Projection | not detected in this run | - | - | - |
| stereo | 1 | 4666 to 4029 | 14 | None | 4665->4028 | 1.26, 22.38 m, 38.7 m, 0.578 | 25x | 0.472 |
| stereo | 1 | 5017 to 2950 | 13 | None | 5019->2949, 5025->2949 | 0.75, 29.86 m, 110.9 m, 0.269 | 19x | 0.728 |
| stereo | 1 | 2262 to 1587 | 14 | Normals | not published | 179.88, 9.47 m, 34.9 m, 0.271 | 11x (and rotation 180 deg) | - |
| stereo | 1 | start room return | 20 | Ransac | not detected in this run | - | - | - |
| stereo | 2 | 2215-2236 vs 692-807 | 14 | Projection | not detected in this run | - | - | - |
| stereo | 2 | 3210 to 792 | 1 | Projection | not detected in this run | - | - | - |
| stereo | 2 | 4666 to 4029 | 17 | None | 4673->4035 | 0.98, 22.36 m, 38.5 m, 0.580 | 25x | 0.450 |
| stereo | 2 | 5017 to 2950 | 18 | None | 5017->2949, 5025->2953 | 1.20, 29.83 m, 110.3 m, 0.270 | 19x | 0.659 |
| stereo | 2 | 2262 to 1587 | 20 | Normals | not published | 179.95, 9.44 m, 34.8 m, 0.272 | 11x (and rotation 180 deg) | - |
| stereo | 2 | start room return | 15 | Ransac | not detected in this run | - | - | - |
| mono | 1 | 2215-2236 vs 692-807 | 17 | None | 2215->690 | 0.77, 7.51, 36.4, 0.206 | 8x | 0.168 |
| mono | 1 | 3210 to 792 | 10 | None | candidate passed all gates, not published | 0.33, 11.11, 56.8, 0.196 | 10x | - |
| mono | 1 | 4666 to 4029 | 1 | NearQuery | not detected in this run | - | - | - |
| mono | 1 | 5017 to 2950 | 7 | None | 5027->2957 | 1.84, 14.68, 53.9, 0.272 | 12x | 0.275 |
| mono | 1 | 2262 to 1587 | 12 | Normals | not published | 179.93, 4.80, 17.3, 0.278 | 5x (and rotation 180 deg) | - |
| mono | 1 | start room return | 77 | None | 5752->486 | 0.74, 0.38, 132.4, 0.0028 | passes, 4.2x below the bound | 0.023 |
| mono | 2 | 2215-2236 vs 692-807 | 20 | Projection | not detected in this run | - | - | - |
| mono | 2 | 3210 to 792 | 14 | None | 3213->789, 3214->789 | 0.51, 11.17, 57.3, 0.195 | 10x | 0.259 |
| mono | 2 | 4666 to 4029 | 1 | Projection | not detected in this run | - | - | - |
| mono | 2 | 5017 to 2950 | 7 | None | 5024->2949 | 2.45, 14.65, 54.5, 0.269 | 12x | 0.324 |
| mono | 2 | 2262 to 1587 | 15 | Normals | not published | 179.66, 4.80, 17.5, 0.274 | 5x (and rotation 180 deg) | - |
| mono | 2 | start room return | 101 | None | 5751->328 | 0.40, 0.43, 134.4, 0.0032 | passes, 3.8x below the bound | 0.021 |

Note (2026-11-06, phase 2 code review WR-03): the path and trans/path of the "published as" rows are
read from the report's published-loops table, which until then took the drift of the last candidate
record of the pair (usually a covisible confirmation) and not of the published Sim3 itself;
`tools/loop_report.py` now takes the Refinement record of the detection query, else its Candidate
record. Re-run over the runs of this section: rotation, translation and `|log s|` are the same
(the confirmations carry the candidate's residual); the path is 0.2 to 1 percent longer for the
look-alike rows (for example 4665->4028: 39.0 m and 0.573, not 38.7 m and 0.578; 3213->789: 0.194,
not 0.195), so the quoted ratios move in the third decimal and no reading above changes. The
defaults of section 5 and the appendix do not use that table: they are fitted on the candidate
rows (the distributions section), and the margins divide the unchanged translation residual.

Reading it:

- **Stereo.** The two look-alikes that reach the Mapper (4666 to 4029, 5017 to 2950) have translation
  residuals of 22 and 30 m over paths of 39 and 111 m and outlier shares 0.45 to 0.73. The opposite-facing
  2262 to 1587 is stopped by the normal gate in this build; its rotation residual is 180 degrees, so a
  rotation bound would stop it with the normal gate off too. 2215-2236 vs 692-807 and 3210 to 792
  never get past the Projection gate in either stereo run (not detected in these runs, nothing to
  correct). **The start room return is not detected in either stereo run:** all 20 and 15 candidate
  records of that pair stop at RANSAC (no Sim3 found; 50 to 91 BoW matches). This is not a gate of this
  phase; it is the place recogniser. It means plan 02-12 cannot show a corrected stereo start room
  return with this code.
- **Mono.** The start room return is detected in both runs as 5752->486 and 5751->328, ref 0.53 m,
  translation 0.38 and 0.43 over a path of 132 and 134, outlier share 0.023 and 0.021. The
  look-alikes that were published (2215->690, 3213->789, 5017->2950, and in run 1 3211->2225, a place
  7.7 m from the true one) have trans/path 0.16 to 0.27 and shares 0.17 to 0.43. 4666 to 4029 was not detected in mono.
- Of the pairs the Mapper attempted (DryRun rows), the *false* class has 5 loop attempts in stereo (4 in
  the main runs, 1 in the merge run) and 6 in mono (5 and 1); every one was discarded, none corrected.

### 4.3 Drift residuals per class (loops, main runs)

Records with a drift measurement, from `loop_report.py --markdown` ("Distributions for the defaults").

| mode | class | quantity | n | min | median | max |
| --- | --- | --- | --- | --- | --- | --- |
| stereo | true | rotation deg | 1756 | 0.0618 | 0.663 | 1.171 |
| stereo | true | translation m | 1756 | 0.00517 | 0.117 | 0.1915 |
| stereo | true | translation / path | 1756 | 0.000454 | 0.000679 | 0.01247 |
| stereo | true | \|log s\| | 1756 | 0 | 0 | 0 |
| stereo | false | rotation deg | 27 | 0.754 | 1.256 | 180 |
| stereo | false | translation m | 27 | 9.36 | 29.81 | 29.86 |
| stereo | false | translation / path | 27 | 0.268 | 0.270 | 0.581 |
| stereo | false | \|log s\| | 27 | 0 | 0 | 0 |
| mono | true | rotation deg | 124 | 0.114 | 0.421 | 1.078 |
| mono | true | translation (map units) | 124 | 0.0742 | 0.228 | 0.426 |
| mono | true | translation / path | 124 | 0.000653 | 0.00539 | 0.01663 |
| mono | true | \|log s\| | 124 | 0.00157 | 0.0551 | 0.0983 |
| mono | false | rotation deg | 43 | 0.331 | 1.495 | 180 |
| mono | false | translation (map units) | 43 | 1.702 | 7.51 | 14.68 |
| mono | false | translation / path | 43 | 0.0284 | 0.195 | 0.303 |
| mono | false | \|log s\| | 43 | 0.00345 | 0.0308 | 0.0915 |

Distinct place pairs behind them (40-image buckets, both runs): stereo 62 true, 6 false; mono 19
true, 14 false. The false records split into same-heading look-alikes (rotation 0.33 to 2.45
degrees; stereo 24 records, mono 32) and opposite-facing ones (rotation 179.6 to 180 degrees, stopped
by the normal gate; stereo 3, mono 11). Two things follow at once:

- **Rotation does not separate the same-heading look-alikes** (0.33 to 2.45 degrees against true 0.06
  to 1.17): the translation residual does. Rotation only catches the opposite-facing pairs.
- **Mono `|log s|` does not separate anything:** true up to 0.0983, false up to 0.0915. In the merge
  run's loops the true maximum is 0.117. Stereo `|log s|` is exactly 0 in all 1783 records.
- Mono translation in map units cannot be compared across places: the median Frame spacing of the
  same mono map goes from 0.060 (false pairs) to 0.097 (true pairs), a factor 1.6, and the map's
  absolute unit is set by its initialisation.

### 4.4 Outlier shares (D-08)

Main runs, from the dry-run rows (`share` = the share after the correction; "before" was at most 0.0032
in every row, so the increase over "before" is the share itself and carries no extra information).

| mode | kind | class | attempts | share min | median | max | observations min | max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| stereo | loop | true | 62 | 0.0072 | 0.0432 | 0.0820 | 9128 | 35145 |
| stereo | loop | between | 3 | 0.0096 | 0.0332 | 0.0551 | 20486 | 26958 |
| stereo | loop | false | 4 | 0.4505 | 0.5656 | 0.7275 | 23159 | 40763 |
| mono | loop | true | 24 | 0.0086 | 0.0352 | 0.0959 | 5744 | 33041 |
| mono | loop | false | 5 | 0.1679 | 0.2755 | 0.4331 | 11665 | 25858 |

The merge runs' loops agree (stereo false 0.6775, mono false 0.3729, true maxima unchanged).
**The share separates on its own in both modes, but thinly in mono:** mono true max 0.0959 against
mono false min 0.1679 is a gap of 1.75x. Stereo's gap is 5.5x (0.082 to 0.4505). All 154 attempts
(loops and merges, all runs) were evaluated (`evaluated = 1`); none would have been `EvaluationFailed`
or `TooFewObservations`.

### 4.5 Merges (dry run of the 1500:1700 gap)

Every merge attempt, with the four shares the Mapper logs (`Merge dry run:` lines). Class by the
reference distance of the two Frames. In the real flow only the **first** merge is a merge; once it is
applied the later pairs are loops in one map. The dry run never applies one, so it keeps offering
merges, which is why look-alike pairs show up here.

| mode | first merge | true merges (n) | weld share (true) | pre-weld (true) | post-weld (all) | before (all) | look-alike (false class) merges (n) | weld / pre-weld (false) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| stereo | 1784->1418 true, weld 0.0013 | 11 | 0.0013 - 0.0404 | 0.0047 - 0.0870 | 0.0000 | 0.0000 | 1 (4530->1370, ref 4.28 m) | 0.0138 / 0.0260 |
| mono | 1782->1418 true, weld 0.0031 | 12 | 0.0031 - 0.0437 | 0.0106 - 0.1562 | 0.0000 | 0.0000 | 3 (2954->556 ref 29.8 m, 3209->791 ref 22.3 m, 4525->1365 ref 4.9 m) | 0.0067 - 0.0185 / 0.0173 - 0.0309 |

Between-class merges (ref 1 to 2 m): stereo 4697->634 (weld 0.0044), 5286->1195 (0.0419, pre-weld
0.0997); mono 5287->1199 (0.0564, pre-weld 0.1188). The mono start room merge 5753->323 (ref 0.62 m,
true) has weld 0.0050 over 30789 observations. Observations of merges: 20789 to 30789. All 30 merge
attempts were "verdict would be accepted" at bar 1.0.

- **The post-weld share is 0.0000 in all 30 attempts:** it measures nothing (RESEARCH Pitfall 4 confirmed
  on real data).
- **No merge share separates a look-alike merge from a true one.** The four look-alike merges have weld
  0.0067 to 0.0185, inside the true range 0.0013 to 0.0437; pre-weld 0.0173 to 0.0309, inside 0.0047 to
  0.156. A weld has a free similarity, so two look-alike windows align cleanly.
- In both modes the first merge was a true one, so no run here shows a *first* merge being false.

### 4.6 Work-copy cost

| run | loop copy ms (median / max) | merge copy ms (median / max) | peak RSS MB | against baseline peak RSS |
| --- | --- | --- | --- | --- |
| dryrun_stereo run1 | 41.1 / 49.4 (35 copies) | - | 2078 | 1.42x (baselines 1465 / 1462 / 1495) |
| dryrun_stereo run2 | 40.9 / 53.1 (34) | - | 2098 | 1.43x |
| dryrun_mono run1 | 19.3 / 26.0 (15) | - | 1516 | 1.61x (baselines 885 / 965 / 988; mean 946) |
| dryrun_mono run2 | 19.8 / 27.1 (14) | - | 1543 | 1.63x |
| dryrun_merge_stereo run1 | 21.8 / 25.7 (15) | 24.6 / 27.5 (14) | 2234 | 1.52x |
| dryrun_merge_mono run1 | 15.4 / 19.8 (11) | 20.4 / 22.0 (16) | 1650 | 1.74x |
| copytime_stereo (plan 02-03, corrections committed, bar 1.0) | 15.9 - 47.5 (6) | - | 2940 | 2.0x |

The copy is at most 53 ms on a map of about 1700 Frames; a whole attempt (copy, correction, two
evaluations) takes 0.07 to 3.0 s on the Mapper thread (median 0.3 to 0.9 s). The wall time of the dry runs is *not*
longer than the baselines (stereo 1002 s against 1082-1116 s; mono 554 s against 513 and 557 s; the third baseline run stalled). The
peak-RSS excess includes, besides the transient copy, the LoopCloser's own map replica, the
candidate records and the CSV writer, which a no-loop-closing baseline does not have; the copy's own
share cannot be isolated from these runs. The copy is transient and at most one exists at a time, so
its cost is about one map (0.5 to 0.6 GB here) at the instant of an attempt.

## 5. Proposed defaults

**These are the proposals that were put in front of the user. The user decided differently on several
of them; the decided values, with their margins on three mono runs, are in section 7, which is what
plan 02-10 implements.** Sections 5 and 6 are kept as the record of what was proposed and why.

All values below are proposals for the user's decision (checkpoint of plan 02-09); plan 02-10 sets
exactly what is decided. A *margin* is defined in section 3. Each proposal shows the measured true and
false values next to it. Records: main runs, with the merge run's loops as hold-out.

### 5.1 Drift bounds (D-12, D-13)

`DriftBounds` has a floor and a rate per component: bound = floor + rate x path. Units: rotation in
radians in the option struct (degrees below), translation in map units (metres in stereo), scale in
`|log s|`.

**Stereo (`binocular_drift`).**

| component | proposal | tightest true value / bound | margin to true | false set it must reject | margin to false | hold-out (merge run) |
| --- | --- | --- | --- | --- | --- | --- |
| translation | floor 0.5 m, rate 0.01 per m of path | 0.0674 m / 0.555 m (path 5.5 m) | 8.2x | same-heading look-alikes (smallest 22.4 m over 38.7 m: bound 0.887 m) | 18.5x | true 7.5x, false 18.5x |
| rotation | floor 5 degrees, rate 0.01 degrees per m | 0.98 deg / 5.44 deg | 5.6x | opposite-facing (smallest 179.8 deg) | 33.6x | true 5.7x |
| scale | floor 0.05, rate 0 | all 1756 true records exactly 0 | (no finite ratio) | none (all 27 false also exactly 0) | - | - |

Largest true values to date: translation 0.1915 m (at a path between 120 and 300 m), rotation 1.171 degrees.
Smallest false: translation 9.36 m (opposite-facing 2262 to 1587), 22.36 m for the smallest same-heading
look-alike. The rotation bound does not reject any same-heading look-alike (their 0.75 to 1.96
degrees overlap the true 0.06 to 1.17 degrees); that work is done by the translation bound and the
outlier share.

**Mono (`monocular_drift`).** Rotation and scale as for the component table below; translation has
three unit options (RESEARCH Open Question 3), each computed on the same records:

| translation option | bound | margin to true | margin to same-heading false | margin to all false (incl. opposite-facing) | hold-out: true / same-heading false |
| --- | --- | --- | --- | --- | --- |
| (a) floor in map units | 1.0 map unit + 0.005 per unit of path | 3.3x (0.338 vs 1.1) | 3.3x | 1.57x | 2.3x / 21.4x |
| (b) floor as a multiple of the median Frame spacing (carried in the records) | 12 spacings + 0.005 per unit of path | 3.7x (0.338 vs 1.25) | 3.6x | 1.65x | 4.3x / 12.8x |
| (c) translation / path only, floor 0 | 0.05 per unit of path | 3.0x (0.338 vs 1.02) | 3.2x | 0.57x (does not reject the opposite-facing pairs; rotation does) | 4.4x / 5.4x |

| mono component | proposal | tightest true value / bound | margin to true | false set | margin to false |
| --- | --- | --- | --- | --- | --- |
| rotation | floor 5 degrees, rate 0.01 degrees per unit of path | 1.08 deg / 6.12 deg | 5.7x | opposite-facing (smallest 179.56 deg) | 31.1x |
| scale `\|log s\|` | floor 0.25, rate 0 | 0.0983 / 0.25 (merge run: 0.117) | 2.5x (hold-out 2.1x) | none separates (false up to 0.0915) | - |

Why (b) over (a) and (c): (a) spends a number that depends on the arbitrary mono map unit, and its
hold-out true margin falls to 2.3x on the other run (the units differ by about 1.6x inside one map);
(c) has no floor, so a very short path, where true residuals are not proportional to path, is
unprotected (the shortest mono true path measured is 19.5 units, so this data cannot tell); (b) is
unit-free, has the best margin both sides and the best hold-out. It needs a small code change
(the translation floor multiplied by the replica's median spacing, which `MeasurePath` already returns).
The mono margins (3.0x to 3.7x) rest on **19 distinct true and 14 false place pairs** from two runs; the
stereo margins (8x to 18x) on 62 and 6. Neither is a wide sample.

The look-alike gap for translation, in the form the bound sees it: mono true translation / path at
most 0.0166 against same-heading false at least 0.162 (9.7x); with the opposite-facing pairs
included the smallest false is 0.0284 (1.7x), which is why rotation has to be bounded as well.

### 5.2 Outlier-share bar (D-08)

| mode | largest true share | smallest false share | gap | proposal 0.13: margin to true / to false |
| --- | --- | --- | --- | --- |
| stereo loops | 0.0820 | 0.4505 | 5.5x | 1.6x / 3.5x |
| mono loops | 0.0959 | 0.1679 | 1.75x | 1.36x / 1.29x |
| merges, both modes (30 attempts, weld share) | 0.0564 (between-class) | none known to be wrong | - | 2.3x below the bar |

Proposal: `max_outlier_share = 0.13`, one bar for loops and merges in both modes (the shared bar of
D-09). The mono margin (1.3x each side) is the thinnest number in this document; the mono drift bound
(3.6x) is the stronger separator there. The absolute share does separate (the "before" share is at
most 0.0032 everywhere), so no bar on the *increase* is needed and D-08 is not amended.
An alternative, per-mode bars (stereo about 0.19, mono 0.13), would amend D-09's shared bar and buys
margin only in stereo.

### 5.3 Observation minimum (D-20)

Smallest observation count of a true attempt (all runs): 5744 (mono), 8836 (stereo, a merge-run loop).
Smallest of a false attempt: 11665 (mono), 23159 (stereo). Proposal: `min_verification_observations = 2000` (2.9x below
the smallest true attempt). It is a thin-window guard, not a separator: no false attempt had fewer
observations than a true one.

### 5.4 Which merge share to gate (RESEARCH Open Question 4)

| share | true merges | look-alike merges | verdict |
| --- | --- | --- | --- |
| weld (own, before the weld removes outliers) | 0.0013 - 0.0437 | 0.0067 - 0.0185 | smallest, defined in D-09; separates wrong point *pairs* (synthetic scene), not look-alike merges |
| pre-weld | 0.0047 - 0.156 | 0.0173 - 0.0309 | 3.6x larger and noisier on true merges; a bar above its true maximum has no power |
| post-weld | 0.0000 (all 30) | 0.0000 | useless |
| before the merge | 0.0000 (all 30) | 0.0000 | each window is healthy on its own |

Proposal: gate the **weld** share at the same bar as loops (0.13; true maximum 0.056, 2.3x below).
This does not stop a look-alike merge: no share measured here does. The merge's only protection from
a false *first* merge is then the visual gates; in these runs the first merge was always true.

### 5.5 Work copy or undo journal (D-06 note)

Measured: copy at most 53 ms; peak RSS 1.4x to 1.7x of the no-loop-closing baseline (2.0x when
corrections were committed in plan 02-03's run); wall time not longer than the baselines. Proposal: keep
the copy. The journal stays in `docs/TODO.md` as the fallback if memory on the Android target
(`voyah_jni`) matters more than the added code; a copy costs about one map of memory at the instant of an
attempt, and a map grows linearly with the run.

### 5.6 Questions carried from earlier plans

1. **Remember or retry `EvaluationFailed` / `TooFewObservations`** (plans 02-04, 02-05; today both are
   remembered and suppressed, in the LoopCloser's region memory and in the Mapper's guard). No data:
   none of 154 attempts was unevaluable or too thin. Reasoning only: `EvaluationFailed` is a property of
   the map state at that moment and a retry on the same state fails again; `TooFewObservations` is
   transient (the window grows with the map) and a retry costs one copy (20 to 50 ms).
2. **The rejection memory is not epoch-bound** (plan 02-04). In the dry runs every attempt is
   remembered, so the dry run overstates the guard. Checked: every true detection that got no verdict
   (stereo 159 and 180, mono 4 and 2, merge runs 237 and 127) lies within 120 images (query and match)
   of an earlier attempt of class true or between; none lies near an earlier *false* attempt. So no true
   return was suppressed by a look-alike's rejection in these runs, and the memory (64 entries) never
   filled (at most 35 attempts per run).
3. **The known g2o crash** (plan 02-05, `deferred-items.md`: a merge whose point pairs are all wrong
   leaves the plain BA stage without a free pose and g2o asserts `_sizePoses > 0`). No dry run hit it:
   all six exited 0 and no log shows an assertion or `BA failed`. No run had a merge with grossly wrong pairs
   either (the look-alike merges had weld shares of 0.007 to 0.019), so the absence says nothing about the fix.
4. **Peak RSS with work copies** (plan 02-03: about 2x): in the dry runs 1.4x to 1.7x, section 4.6.

## 6. What the numbers cannot tell

- **The stereo start room return is never detected** (RANSAC finds no Sim3 for any of its 35 candidate
  records), so no stereo bound has been measured on it, and plan 02-12's "start room return corrected"
  can only be shown in mono. That is a place-recognition limit, not a gate of this phase.
- **A mono floor for short paths.** The shortest true mono path measured is 19.5 units; stereo's shortest
  is 4.9 m. Whether true mono returns with a path under 19 units exist (and what their translation
  residual / path is) is not measured.
- **Small samples.** Two runs per mode; mono 19 true and 14 false distinct place pairs. The mono
  translation margin (3.0x to 3.7x) and the mono share margin (1.3x) are the numbers most likely to
  move with a third run. Plan 02-12's N = 3 runs per configuration are where this shows. (The third
  mono run was made; section 7.1 says what moved: the mono scale margin fell from 2.5x to 1.29x and
  the share margin to the true side from 1.36x to 1.19x.)
- **One dataset, one trajectory.** Every number is corridor1 only. The reference classes come from a
  tracked trajectory with its own error.
- **Look-alike merges.** No share separates them; no measurement here can say what would. The first
  merge was true in both merge dry runs, which says nothing about a run where it is not.
- **What the guard does to true returns in production.** In a dry run every attempt is remembered,
  including true ones; in production only dropped ones are. The cost of a wrongly dropped true return
  (stays suppressed for covisible queries) cannot be seen here.
- **The mono scale bound rejects nothing measured** (false scale values lie inside the true range). The
  bound is a guard against an extreme scale jump only.
- **Memory.** Peak RSS includes the LoopCloser's replica and the CSV records; the copy's own share is not
  isolated.

## 7. The user's decisions and the margins of the chosen values (2026-11-03)

The user went through sections 5 and 6 and decided the values below; plan 02-10 implements exactly
these. Before finishing, the user asked for one more mono run, to check the chosen values on data
they were not fitted on. Section 7.1 is that run, section 7.2 the decisions, section 7.3 their margins
in both modes, section 7.4 the symptom view with the chosen values, section 7.5 what stays open.

### 7.1 The third mono run (`dryrun_mono3`, hold-out)

Same flags and binaries as the other mono dry runs (section 3), run alone on the machine. Report:
`$HOME/data/voyahslam-runs/phase2/reports/02-09-dryrun_mono3.md`.

| quantity | dryrun_mono3 run1 |
| --- | --- |
| exit, wall, peak RSS | 0, 518.5 s, 1170 MB (1.24x the mono baseline mean of 946 MB) |
| ATE | 0.4352 m (inside the 0.9.2 mono baseline spread 0.369-0.585 m; nothing is corrected) |
| rows | 4022 candidate, 64 detected, 23 DryRun (all 23 evaluated, all "would be accepted" at bar 1.0) |
| corrected / merged / maps at the end | 0 / 0 (`grep -c` of `Loop corrected:` and `merged into map`: 0 and 0) / 1 |
| work copy | 23 copies, median 18.5 ms, max 47.4 ms |
| tracker | 4 `-> RecentlyLost`, no `-> Lost`; no assertion or `BA failed` line |
| drift records | 256 true, 8 same-heading false (2 places: 2217->699 and 3209->784), 0 opposite-facing |

What run 3 shows against the first two:

- **The two same-heading look-alikes that reached the Mapper are far outside every chosen bound:**
  2217->699 (the 2215-2236 vs 692-807 pair): translation/path 0.208, share 0.2006;
  3209->784 (the 3210 to 792 pair): translation/path 0.196, share 0.2510.
- **The true side moved outwards in three numbers.** True rotation reaches 1.758 degrees (5206->1108;
  runs 1-2: 1.078). True `|log s|` reaches 0.1938 on paths of about 115 m (5131->899, 5140->908; runs 1-2:
  0.0983). True outlier share reaches 0.1089 (5298->1257, ref 0.14 m) and 0.1015 (5324->1277), run 2 had
  0.0959 (5406->4699). True translation/path is *smaller* (0.0084 against 0.0166).
- **The mono start room return was not detected in run 3.** All 64 candidate records of that pair stop
  at RANSAC (70 to 85 BoW matches in the first records, no Sim3 found). In runs 1 and 2 about 95 percent
  of that pair's 77 and 101 records stopped at RANSAC too and 4 each got through. Mono detects the
  start room return in 2 of 3 runs.
- 4666 to 4029, 5017 to 2950 and 2262 to 1587 were not published in run 3 (their candidate records
  stop at NearQuery, RANSAC, and RANSAC / Projection / Optimized respectively), so there is nothing
  to correct there.

### 7.2 Decisions for plan 02-10

All values are the user's. The reasoning is summarised; `02-09-SUMMARY.md` repeats the decisions.

| item | decision | the user's reasoning |
| --- | --- | --- |
| translation drift bound, both modes (D-13) | reject when translation residual / path length > 0.05; floor 0, rate 0.05, in stereo and mono | one simple percentage rule instead of the fitted 12-spacing floor of option (b) (what the floor protects, short paths, is untested by the data) and instead of stereo's 0.5 m + 0.01 (one rule for both modes; the stereo margins 4x and 5.4x are ample) |
| rotation bound, both modes | flat 5 degrees, no per-path rate | a per-path rate would bring back the mono unit problem; flat 5 degrees gives 4.3x to true and 36x to opposite-facing (stereo; mono on three runs: 2.8x and 36x) |
| scale bound `abs(log s)` | mono 0.25 first; **amended by the user on 2026-11-03 to mono 0.5**, stereo 0.05, no rate | guards only: scale separates nothing. The amendment came after the third mono run (largest true `abs(log s)` 0.194, which left 1.29x at 0.25): 0.5 gives 2.6x and costs nothing, since no look-alike is separated by scale (false values up to 0.101) |
| `max_outlier_share` (D-08, D-09 unchanged) | 0.13, one bar shared by loops and merges in both modes | the absolute share separates; one bar keeps D-09 |
| `min_verification_observations` (D-20) | 2000 | thin-window guard, 2.4x below the smallest true attempt |
| merge share (Open Question 4) | gate the weld share (`WeldWindows`' own share, before the weld removes outliers) at the same 0.13 bar | smallest and defined in D-09; a look-alike first merge has no measured protection beyond the visual gates (TODO) |
| work copy or journal (D-06 note) | keep the work copy; the undo journal stays in TODO as the fallback if Android (`voyah_jni`) memory matters | measured cost is small (section 4.6) |
| `TooFewObservations` / `EvaluationFailed` (section 5.6 item 1) | RETRY `TooFewObservations` rejections (the LoopCloser must not remember them and the Mapper's recently-rejected guard must not skip their repeats); keep REMEMBERING `EvaluationFailed` as today | the window grows with the map, so a thin window is transient; a failed evaluation is a property of the map state. Needs a small code change in plan 02-10 |
| the g2o `_sizePoses > 0` crash (section 5.6 item 3) | fix in plan 02-10: `run_pass` returns false when no level-0 edge touches a free pose, so the weld or merge is rejected as `EvaluationFailed`; `BundleAdjustTest` for the all-pairs-wrong case | pre-existing abort; no dry run hit it, so only a unit test can show the fix |
| stereo start room return | TODO item only: all candidates stop at RANSAC (50 to 91 BoW matches), a place-recogniser limit, not a Phase 2 gate; plan 02-12 cannot show a corrected stereo start room return | out of scope for this phase |
| remeasure | one more mono run (7.1), then finish | check the chosen values on data they were not fitted on |

### 7.3 Margins of the chosen values

Margin definition as in section 3: to true is `bound / largest true value`, to false is `smallest false
value / bound`. "Same-heading" false pairs have rotation below 90 degrees, "opposite-facing" above. Mono
rows: records of all three runs (380 true, 40 same-heading false, 11 opposite-facing false), with run 3
alone (256 true, 8 same-heading false) in brackets as the hold-out. Stereo: the two main runs (1756 true,
24 same-heading false, 3 opposite-facing false); the stereo merge run is the hold-out.

**Mono (chosen: translation/path 0.05, rotation 5 degrees, `|log s|` 0.5 after the amendment of 2026-11-03 (0.25 first), share 0.13, observations 2000).**

| component | largest true value | smallest same-heading false | smallest opposite-facing false | margin to true | margin to same-heading false | margin to opposite-facing false |
| --- | --- | --- | --- | --- | --- | --- |
| translation / path, bound 0.05 | 0.0166 (run 3: 0.0084) | 0.1617 (run 3: 0.1948) | 0.0284 | 3.01x (run 3: 5.98x) | 3.23x (run 3: 3.90x) | 0.57x (does not reject them; rotation does) |
| rotation, bound 5 deg | 1.758 deg | 0.331 deg | 179.56 deg | 2.84x | not separated (0.07x) | 35.9x |
| `abs(log s)`, bound 0.5 (0.25 first: 1.29x to true) | 0.1938 | 0.0034 | 0.0148 (false values up to 0.1014) | 2.58x (runs 1-2: 5.09x) | not separated | not separated |
| outlier share, bar 0.13 (attempts) | 0.1089 (44 true attempts) | 0.1679 (7 false attempts; run 3: 0.2006) | included | 1.19x (runs 1-2: 1.36x) | 1.29x (run 3: 1.54x) | |
| observations, minimum 2000 | smallest true attempt 4878 | smallest false attempt 8951 | | 2.44x | (not a separator) | |
| merge weld share, bar 0.13 (merge run) | 0.0437 true (12), 0.0564 between (1) | look-alike merges 0.0067-0.0185 pass | | 2.98x true, 2.30x between | no protection | |

The merge run (hold-out for the drift bounds): translation/path 4.44x to true and 5.36x to false;
rotation 5.54x; `|log s|` 2.14x (true maximum 0.117).

**Stereo (chosen: translation/path 0.05, rotation 5 degrees, `|log s|` 0.05, share 0.13, observations 2000).**

| component | largest true value | smallest same-heading false | smallest opposite-facing false | margin to true | margin to same-heading false | margin to opposite-facing false |
| --- | --- | --- | --- | --- | --- | --- |
| translation / path, bound 0.05 | 0.0125 (merge run: 0.0128) | 0.2676 | 0.2707 | 4.01x (merge run 3.92x) | 5.35x | 5.41x |
| rotation, bound 5 deg | 1.171 deg (merge run: 0.951) | 0.754 deg | 179.80 deg | 4.27x (merge run 5.26x) | not separated | 35.96x |
| `abs(log s)`, bound 0.05 | exactly 0 in all 1756 records | exactly 0 | exactly 0 | no finite ratio | not separated | not separated |
| outlier share, bar 0.13 (attempts) | 0.0820 (62 true attempts) | 0.4505 (4 false attempts) | included | 1.58x | 3.47x | |
| observations, minimum 2000 | smallest true attempt 9128 | smallest false 23159 | | 4.56x | (not a separator) | |
| merge weld share, bar 0.13 (merge run) | 0.0404 true (11), 0.0419 between (2) | the look-alike merge 0.0138 passes | | 3.22x true, 3.11x between | no protection | |

**The stop condition of the continuation was checked and did not trip:** no true record is rejected
by any chosen drift value (0 of 380 mono, 0 of 1756 stereo), no same-heading false record passes the
drift bound (0 of 40 mono, 0 of 24 stereo), and no detected false loop passes both the drift bound and
the share bar (0 of 7 mono attempts across three runs, 0 of 4 stereo). Every margin to true is above 1.
Two are thin and are named in 7.5: mono share (1.19x) and mono rotation (2.84x); the mono scale margin was 1.29x at 0.25 and is 2.58x at the adopted 0.5.

### 7.4 The symptom with the chosen values

1. **Look-alikes (a detected pair is rejected when it breaks the drift bound or the share bar):**

| pair | mono | stereo |
| --- | --- | --- |
| 2215-2236 vs 692-807 | detected in runs 1 and 3 (2215->690, 2217->699): translation/path 0.206 and 0.208 (4.1x above the bar), share 0.168 and 0.201: **rejected by both**; run 2 stops at Projection | never past the Projection gate in either run |
| 3210 to 792 | detected in runs 2 and 3 (3213->789, 3209->784): translation/path 0.195 and 0.196, share 0.259 and 0.251: **rejected by both**; run 1 passed every gate as a candidate but was not published | never past the Projection gate |
| 4666 to 4029 | not detected in any mono run | detected in both runs (4665->4028, 4673->4035): translation/path 0.578 and 0.581 (11.6x above the bar), share 0.472 and 0.450: **rejected by both** |
| 5017 to 2950 | detected in runs 1 and 2 (5027->2957, 5024->2949): translation/path 0.272 and 0.269, share 0.276 and 0.324: **rejected by both**; run 3 stops at RANSAC | detected in both runs (5019->2949 and 5017->2949, with 5025 neighbours): translation/path 0.269 and 0.270 (5.4x), share 0.728 and 0.659: **rejected by both** |
| 2262 to 1587 (opposite-facing) | stopped by the normal gate in runs 1-2 (rotation 179.7-179.9 degrees: the 5-degree bound rejects it 36x with the normal gate off too); run 3 stops at RANSAC / Projection / Optimized | stopped by the normal gate (rotation 180 degrees, 36x) |
| other mono look-alike seen (run 1: 3211->2225, 7.7 m from the true place) | translation/path 0.163 (3.3x), share 0.433: rejected by both | - |

2. **The start room return** (query in the last mocap interval, match in the first):
   - Mono: detected in runs 1 and 2 (5752->486, 5751->328), **both pass every chosen value**:
     translation/path 0.0028 and 0.0032 (17.9x and 15.6x below the bar), rotation 0.74 and 0.40 degrees
     (6.8x, 12.5x), `|log s|` 0.046 and 0.050 (5.4x, 5.0x), share 0.023 and 0.021 (5.7x, 6.3x), observations
     24368 and 27238. **Not detected in run 3** (all 64 records stop at RANSAC). The mono merge run's start
     room merge (5753->323, weld 0.0050) also passes.
   - Stereo: **not detected** in any of the two main runs (35 records, all stop at RANSAC). No bound has
     been measured on it, and plan 02-12 cannot show a corrected stereo start room return with this code.
3. **ATE with loop closing against without:** not measured here (nothing was corrected); plan 02-12.

### 7.5 What stays open

- **Mono share bar: 1.19x above the true maximum, 1.29x below the smallest false.** The third run
  moved the true tail from 0.0959 to 0.1089 (and 0.1015); another run may exceed 0.13. A true loop
  dropped by the share bar is remembered (suppressed for covisible queries). The drift bound (3.0x
  to 3.2x) is the stronger separator in mono; the share is the second line. Plan 02-12's three runs per
  configuration are where a true return rejected by the bar would show.
- **Mono scale guard: 2.58x above the true maximum at the adopted 0.5** (1.29x at the first choice
  of 0.25, which is why the user raised it). True `|log s|` was at most 0.098 in runs 1-2 and
  0.194 in run 3 (paths of about 115 m), so mono scale drift differs between runs. The guard rejects
  nothing measured; a true loop with `|log s|` above 0.5 would be dropped.
- **Mono rotation: 2.84x above the true maximum** (it was 4.6x on runs 1-2). Opposite-facing pairs
  are far away (36x).
- **No floor on the translation bound.** The shortest true paths are 19.5 units (mono) and 4.95 m (stereo)
  and the true translation/path there is still far below 0.05. A short true loop rejected by the 0.05
  rule would be the sign to add a floor (TODO).
- **The mono translation margin to false (3.2x) rests on 4 same-heading false places** (two in run 3).
  Opposite-facing pairs are not rejected by translation/path in mono (0.57x); rotation and the normal
  gate reject them.
- **A look-alike first merge has no measured protection** beyond the visual gates: the four look-alike
  merges had weld shares of 0.007 to 0.019, inside the true range 0.0013 to 0.0437.
- **Place-recogniser limits, not Phase 2 gates:** the stereo start room return is never detected, and the
  mono one only in 2 of 3 runs.
- **One dataset, one trajectory,** and a reference with its own error (about 0.1 m).
- **The retry of `TooFewObservations` is untested on data:** no attempt of any run had too few
  observations (smallest 4878), so the retry only matters on thin windows.

## Defaults adopted (plan 02-10, 2026-11-03)

The values below are in the code (`common_region.h`, `mapper.h`) with these numbers in their comments,
and pinned by `LoopCloserOptionsTest.OrbSlam3Defaults` and `MapperOptionsTest.LoopVerificationDefaults`.
They are the user's decisions of section 7.2 with one amendment: **the mono scale guard is 0.5, not
0.25** (2026-11-03, after the third mono run).

| option | mono | stereo |
| --- | --- | --- |
| translation residual / path (`translation_floor`, `translation_rate`) | 0 and 0.05 | 0 and 0.05 |
| rotation (`rotation_floor_rad`, `rotation_rate_rad`) | 5 degrees, rate 0 | 5 degrees, rate 0 |
| `abs(log s)` (`scale_floor`, `scale_rate`) | 0.5, rate 0 | 0.05, rate 0 |
| `LoopCorrectionOptions::max_outlier_share` (loops and merges; merges gate the weld share) | 0.13 | 0.13 |
| `LoopCorrectionOptions::min_verification_observations` | 2000 | 2000 |

Other adopted decisions: the work copy is kept; `TooFewObservations` rejections are retried (neither
the LoopCloser nor the Mapper's recently-rejected guard remembers them), `EvaluationFailed` stays
remembered; `BundleAdjust` fails instead of aborting when no active edge touches a free pose. The
margins are in section 7.3. Loop closing itself stays off by default (`LoopCloserOptions::enabled`).

What the synthetic runs showed at these defaults (not tuned): the synthetic displaced look-alike (40 m
over about 200 m, ratio 0.2) and the opposite-facing region are rejected by the drift defaults at every
return Frame, mono and stereo, seeds 1-5. The synthetic integration scenes hold 1400-2100 observations
per loop window, below the corridor1 minimum of 2000, so the loop and merge integration runs set the
minimum to 0 (a test-side override). In the synthetic stereo seed 3 one true loop (Frame 18 with Frame 0)
is dropped by the 0.13 bar (share 0.1714 of 1266 observations, before 0.0040) and the next loop
corrects; plan 02-12's corridor1 runs are where a true return lost to the bar would show.

## 8. Held-out data: corridor3 and magistrale1 at the adopted defaults (2026-11-05)

A check of the defaults on data they were not fitted to: TUM-VI `dataset-corridor3_512_16` and
`dataset-magistrale1_512_16`, one dry run per mode each (`--loop_closing --loop_dry_run --loop_csv`,
commit 76e66f7, runs under `~/data/voyahslam-runs/phase2/{corridor3,magistrale1}_dryrun_{mono,stereo}`).
Both have mocap only at the start and the end, so a candidate in the middle has no ground-truth label.

| run | Frames tracked | maps | ATE (start/end segments) | dry-run verdicts |
| --- | --- | --- | --- | --- |
| corridor3 stereo | all | 3 (two tracking losses) | n/a (the largest map has no mocap) | 14 accepted, share 0.009-0.078; 2 merges accepted |
| corridor3 mono | all | 1 | 0.151 m | 3 accepted, share 0.016-0.085 |
| magistrale1 stereo | 8161 of 15447 (see below) | 1 | 0.033 m (start only) | 36 accepted (0.020-0.129), 18 above the bar (0.132-0.250) |
| magistrale1 mono | all | 2 | 0.037 m | 36 accepted, share 0.008-0.086; merges accepted |

**corridor3.** Stereo found a long revisit (images 3880-4012 against 1970-2108) at 0.3 % of the path in
translation and 1.2-1.8 degrees, which every gate passes with wide room. The scaled mono trajectory puts
those places 19.5 m apart, but the stereo map (metric, no scale drift, both ends in map 2) puts them
0.5 m apart, and the mono map's own `|log s|` reaches 0.27-0.31: mono scale drift on the out-and-back
explains the 19.5 m, so the revisit is read as true (the images show the same office through a door;
offices there look alike, so this is a reading, not a label). Mono's drift gate rejected the same revisit
(translation / path 0.15-0.18 against 0.05): the known mono trade-off, seen on new data. Stereo's merge
of its end map into its start map (the start-room return) would have been accepted.

**magistrale1.** Both modes independently matched the same walkway stretch (walk at 194-253 s against
80-139 s). The drift gate passes it (stereo translation / path 0.023-0.026, rotation about 2 degrees;
mono 0.037-0.043, 1.2x room under 0.05). Whether it is true is not known: the offset between the passes
is horizontal (not another floor) and grows from 3.2 m to 6.7 m along the walking direction, which fits
along-track drift and also fits matching a repetitive walkway at a shifting place. On this one revisit the
stereo outlier share swings 0.02-0.25 and crosses 0.13 back and forth; with correction on, the first
attempt (0.06) would pass.

**Not loop rejection.** magistrale1 stereo: the app fed all 15447 frames but the Tracker had handled 8161
(408 s of 772 s) when the input ended; the backlog was dropped without a warning, so the run never reaches
the return. corridor3 stereo lost tracking twice. Both are in `docs/TODO.md`.

**Outcome (user decision 2026-11-05):** the defaults stay unchanged; nothing here shows a look-alike passing
the gates. Follow-ups in `docs/TODO.md`: the app's dropped backlog, stereo throughput, and the share bar's
spread on far geometry.

## Acceptance (plan 02-12, 2026-11-06)

**The symptom, first.** On full corridor1 with loop closing on and the plan 02-10 defaults, none of the
five documented look-alikes (2215-2236 vs 692-807, 3210 to 792, 4666 to 4029, 5017 to 2950, and the
opposite-facing 2262 to 1587) was corrected in any of 10 runs; the start-room return was corrected in
mono in every run where it was detected (4 of 5) and was never detected in stereo (5 of 5; it stops at
RANSAC, a place-recogniser limit, so the stereo return is not corrected and this acceptance cannot show
it); and the ATE with loop closing is below the worst 0.9.2 baseline in every run (mono 0.0928-0.1265 m
against 0.5845 m, stereo 0.1082-0.1118 m against 0.1336 m). Every run ends with one map and no applied
merge is false.

- **Setup.** Branch `feat/phase2-loop-rejection` at `4096515` (library code of `b805a8f`, then tests and
  documents only), Release apps rebuilt, `--rate=0 --vocabulary --loop_closing --loop_csv`, global BA on,
  one run at a time with nothing else running. Commands:

```
tools/corridor1_runs.sh mono   accept_mono   3 --loop_closing --loop_csv RUNDIR/loops.csv
tools/corridor1_runs.sh stereo accept_stereo 3 --loop_closing --loop_csv RUNDIR/loops.csv
tools/corridor1_runs.sh mono   merge_mono    2 --loop_closing --drop_frames 1500:1700 --loop_csv RUNDIR/loops.csv
tools/corridor1_runs.sh stereo merge_stereo  2 --loop_closing --drop_frames 1500:1700 --loop_csv RUNDIR/loops.csv
python3 tools/loop_report.py <run dirs> --dataset $D --reference $R/baseline_stereo/run1/trajectory.txt --mode <mode> --markdown
```

  Reports: `$HOME/data/voyahslam-runs/phase2/reports/02-12-{accept,merge}_{mono,stereo}[_run<N>].md`.

| run | ATE (bar) | maps | corrected loops / merges | drift-gate rejections | normal gate | Mapper rejections | look-alikes corrected | start room: detected / corrected |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| accept mono 1 | 0.1151 m (0.5845) | 1 | 3 | 6 | 0 | 0 | none | yes / yes (5752->508) |
| accept mono 2 | 0.0928 m (0.5845) | 1 | 3 | 19 | 0 | 0 | none | yes / yes (5752->508) |
| accept mono 3 | 0.1265 m (0.5845) | 1 | 4 | 6 | 0 | 0 | none | yes / yes (5751->324) |
| accept stereo 1 | 0.1083 m (0.1336) | 1 | 4 | 6 | 0 | 0 | none | no / no |
| accept stereo 2 | 0.1082 m (0.1336) | 1 | 3 | 8 | 0 | 0 | none | no / no |
| accept stereo 3 | 0.1118 m (0.1336) | 1 | 4 | 4 | 0 | 0 | none | no / no |
| merge mono 1 | 0.1062 m (0.5845) | 1 | 3 loops + 1 merge | 9 | 0 | 0 | none | yes / yes (5752->508) |
| merge mono 2 | 0.0569 m (0.5845) | 1 | 3 loops + 1 merge | 6 | 0 | 0 | none | no / no |
| merge stereo 1 | 0.1160 m (0.1336) | 1 | 4 loops + 1 merge | 6 | 0 | 0 | none | no / no |
| merge stereo 2 | 0.1110 m (0.1336) | 1 | 3 loops + 1 merge | 5 | 0 | 0 | none | no / no |

Wall time and peak RSS: mono 528-570 s, 2.32-2.43 GB; stereo 1079-1132 s, 2.88-2.97 GB (baselines: mono
513-557 s and 0.89-0.99 GB, stereo 1082-1116 s and 1.46-1.50 GB). Every `app.log` has an `atlas:` line and
no `terminate called` and no `BA failed`.

### Look-alikes
The drift gate stopped the same-heading look-alikes before the verification: translation / path 0.16 to
0.58 against the bar 0.05 (3.2x to 11.6x), for example mono 2211-2226 -> 690-791 (15 m, 0.20), 3204-3215 ->
783-791 (22 m, 0.20), 3504-3507 -> 698-704 (30 m, 0.22), stereo 5017-5028 -> 2947-2962 (30 m, 0.27),
4669-4730 -> 4032-4094 (22 m, 0.57-0.58), 3429 -> 1362 (23 m, 0.23). The opposite-facing pairs
(2262-2269 -> 1587-1590, 4525-4530 -> 1365-1367, 3880-3882 -> 3131-3269, 3747 -> 3507) stop at
rotation 180 degrees (bound 5). One drift-gate rejection in each of three stereo runs
(4694-4697 -> 634) is a place the reference puts 0.8-1.0 m apart but the camera faces 174-176 degrees
away: opposite-facing, not a true return. The Mapper rejected no correction, so no share was ever needed
against a look-alike in these runs. "Between" class corrections (ref 1.0-1.14 m: stereo 4143->1893,
5028->552) are not look-alikes (false is at least 2 m); mono corrects the same places at 0.72-0.84 m.

### Start room return
Mono: corrected in accept runs 1-3 and merge run 1 (query 5751-5752, match 324-508), with translation /
path 0.000, rotation 0.64-0.84 degrees, share 0.022-0.034; not detected in merge mono run 2 (no record of
the pair passes RANSAC, no rejection either). Stereo: not detected in any of the 5 runs, as in the dry
runs (section 7.4). Nothing in the gates stops it.

### Margins of section 7 on the acceptance runs
No true correction was rejected by a bound or the share bar. The largest accepted share is 0.0610 (mono)
and 0.0630 (stereo), 2.1x under 0.13 (section 7.3: 1.19x on the dry runs, which counted attempts not
gated by the drift bound); the largest true `|log s|` 0.1109 (bar 0.5, 4.5x), rotation 1.09 degrees (bar
5, 4.6x), translation / path 0.0066 on 22 m and 0.007 on a short path of 2.90 map units (bar 0.05, 7x:
the first short true loop seen, accepted). The thin mono margins did not bite in five mono runs; the
largest true share of the dry runs (0.1089) did not recur.

### Merges
Each M4 run lost map 1 to the blackout (3 RecentlyLost, 1 Lost) and merged map 2 into map 1 about 4 s
(wall) later: mono 1782->1428 and 1782->1420 (0.76 and 0.88 m on the reference, weld share 0.0019 and
0.0012), stereo 1784->1431 and 1784->1426 (0.63 and 0.67 m, weld 0.0020 and 0.0020); 229-336 ms each,
work copy 12-14 ms. All four are class true (no false merge). The surviving map is the only map, so the
default ATE is its ATE (0.0569-0.1160 m; 2026-10-11: 0.448 / 0.664 m mono and 20 m stereo after a false
loop). `summary.tsv` counts 3 `merged into map` lines per merge (Mapper and two Tracker lines); the atlas
reports 1 merge per run.

### Normal gate retest
The normal gate rejected no record in any of the 10 runs, so its rejections of true returns are 0
(70 mono, 178 and 188 stereo on 2026-10-09, after a false correction). The gate is unchanged.

### Not shown here
A look-alike first merge still has no measured protection (section 7.5); the stereo start-room return is
not detected; loop closing stays off by default (DEC-2026-10-10-1).

## Appendix: the margin computation

The margins of section 5 come from this computation over the `loops.csv` files (it imports
`tools/loop_report.py` for the reference classification). It is a scratch script, not a tool of the
repository.

```python
# records: candidate rows, kind Loop, has_drift == 1, class true or false by ref distance
def margins(records, bound, key, false_set):
    T = [r for r in records if r['cls'] == 'true' and r[key] > 0]
    F = [r for r in records if r['cls'] == 'false' and false_set(r)]
    to_true = min(bound(r) / r[key] for r in T)    # how far the bound sits above the true values
    to_false = min(r[key] / bound(r) for r in F)   # how far the false values sit above the bound
    return to_true, to_false
# r['path'] = path_length, r['spacing'] = median_spacing, r['rot'] = rotation_deg,
# r['tr'] = translation, r['ls'] = abs(log_scale)
# bounds: stereo translation 0.5 + 0.01 * path; mono (b) 12 * spacing + 0.005 * path;
#         rotation 5 + 0.01 * path (degrees); same-heading false = rot < 90, opposite-facing = rot >= 90
```

Section 7.3 uses the same function with the chosen bounds: translation `0.05 * path`, rotation 5 degrees,
scale 0.25 (mono) or 0.05 (stereo), share 0.13, observations 2000; the share and observation margins
are taken over the evaluated DryRun rows by class. The records are `candidate` rows of kind `Loop`
with `has_drift = 1`.

The balanced optimum searched on a log grid of (floor, rate) pairs gave stereo translation 9.6x at
floor 0.59 and rate 0.0109 (all false) and mono (b) 3.65x at 12.1 spacings and 0.0046 (same-heading
false); the proposals are rounded values near those optima.

## Status (0.10.0)

Phase 2 shipped this analysis as package version 0.10.0: the drift gate (DESIGN "Loop
Closing", drift consistency, LOOP-04) with the bounds of section 7, and verify-before-publish in
the Mapper (DESIGN "Verify before publish", LOOP-03, MERGE-01) with the share bar 0.13 and the
observation minimum 2000. The acceptance on 10 full corridor1 runs is the "Acceptance" section
above and DESIGN "Smoke, look-alike rejection (Phase 2, 0.10.0)": no documented look-alike was
corrected, every run ended with one map, every applied merge was true. Loop closing is still off
by default (user decision 2026-11-06). Open: the stereo start-room return is never detected
(section 7.4, the place recogniser), the thin mono share margin (2.1x in the acceptance runs),
and a look-alike first merge has no measured protection beyond the visual gates (TODO).
