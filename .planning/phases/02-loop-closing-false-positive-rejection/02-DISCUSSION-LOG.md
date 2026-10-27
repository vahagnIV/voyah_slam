# Phase 2: Loop-Closing False-Positive Rejection - Discussion Log

> **Audit trail only.** Do not use as input to planning, research, or execution agents.
> Decisions are captured in CONTEXT.md — this log preserves the alternatives considered.

**Date:** 2026-10-27
**Phase:** 02-loop-closing-false-positive-rejection
**Areas discussed:** Loop mechanism, Where verification runs, Drift bounds & mono scale, Acceptance protocol

---

## Loop mechanism

| Question | Options | Selected |
|---|---|---|
| Which checks for loops? | Drift check + verify / Drift check only / Measure first, then decide | Drift check + verify |
| LOOP-04 vs LOOP-02 | LOOP-04 replaces LOOP-02 / Keep both as separate gates | LOOP-04 replaces LOOP-02 |
| When the drift check runs | Per candidate / Once, before publishing / You decide | Per candidate |
| Normal-consistency gate | Keep it, retest / Retest, then decide here | Keep it, retest |

---

## Where verification runs

| Question | Options | Selected |
|---|---|---|
| Location | Mapper, on the scratch state / LoopCloser, before LoopDetected / Mapper, after commit, with an undo | Mapper, on the scratch state |
| On rejection | A rejection event / Nothing, just a log / You decide | A rejection event |
| Metric | Outlier share in the window / Local-BA initial cost / Both, either fails | Outlier share in the window |
| Merges | Same check, before the merge commits / Same check, separate merge bar | Same check, before the merge commits |

---

## Drift bounds & mono scale

| Question | Options | Selected |
|---|---|---|
| Bound shape | Floor + per metre / Per metre only / Fixed absolute bounds | Floor + per metre |
| Path length | Trajectory length by Frame order / Spanning-tree path / You decide | Trajectory length by Frame order |
| Mono | Relative translation + scale bound / Mono: rotation + scale only | Relative translation + scale bound |
| Defaults | Measured on corridor1 + margin / From the literature, then check | Measured on corridor1 + margin |

---

## Acceptance protocol

| Question | Options | Selected |
|---|---|---|
| Baseline | Re-measure on current master / Use the recorded numbers | Re-measure on current master |
| "No worse" | Each LC run ≤ worst no-LC run / Mean LC ≤ mean no-LC / Each LC run ≤ best no-LC run | Each LC run ≤ worst no-LC run |
| Merge margins | Scenario fix + 2x Frame margin (ratio ≤ 1.25) / Scenario fix only / Set numbers during planning | Scenario fix + 2x Frame margin |
| Candidate data | Optional candidate CSV in the apps / Log lines only | Optional candidate CSV in the apps |

## Claude's Discretion

- Rejection event and candidate-record names/fields; how the LoopCloser remembers rejected regions; CSV columns and flag name.

## Deferred Ideas

- Removing the normal gate if redundant (later phase, on numbers).
- Flipping the loop-closing default (needs explicit user approval).
- RGB-D / D415 support.
