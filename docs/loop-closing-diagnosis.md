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
```

- **Reports** (kept under `$HOME/data/voyahslam-runs/phase2/reports/02-09-<label>.md`):

```
R=$HOME/data/voyahslam-runs/phase2; D=$HOME/Downloads/dataset-corridor1_1024_16
python3 tools/loop_report.py $R/dryrun_stereo/run1 $R/dryrun_stereo/run2 --dataset $D \
    --reference $R/baseline_stereo/run1/trajectory.txt --mode stereo --markdown
python3 tools/loop_report.py $R/dryrun_mono/run1 $R/dryrun_mono/run2 --dataset $D \
    --reference $R/baseline_stereo/run1/trajectory.txt --mode mono --markdown
# the same for dryrun_merge_stereo/run1 (--mode stereo) and dryrun_merge_mono/run1 (--mode mono)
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
| dryrun_merge_stereo run1 | 0 | 972.0 | 2234 | 0.0531 (a) | 10169 | 275 | 29 (15 loops, 14 merges) | 0 / 0 | 2 (b) |
| dryrun_merge_mono run1 | 0 | 534.5 | 1650 | 0.0316 (a) | 8603 | 159 | 27 (11 loops, 16 merges) | 0 / 0 | 2 (b) |

(a) The ATE of the merge runs covers only the poses of the active map after the gap (502 of 4256
and 503 of 4279 matched poses); it is not comparable with the others. (b) A dry run never applies a
merge, so the two maps of a `--drop_frames` run stay two maps by design; the dry-run loop runs have
one map at the end. ATE of the loop dry runs lies inside the 0.9.2 baseline spread (stereo
0.076-0.134 m, mono 0.369-0.585 m), as it must: nothing is corrected. Tracker state changes
`-> RecentlyLost`: stereo 2 and 2 (baseline 2), mono 4 and 4 (baseline 2), no `-> Lost` in the loop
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
  move with a third run. Plan 02-12's N = 3 runs per configuration are where this shows.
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

The balanced optimum searched on a log grid of (floor, rate) pairs gave stereo translation 9.6x at
floor 0.59 and rate 0.0109 (all false) and mono (b) 3.65x at 12.1 spacings and 0.0046 (same-heading
false); the proposals are rounded values near those optima.
