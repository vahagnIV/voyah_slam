---
phase: 03-multi-map-and-global-ba-hardening
plan: 05
subsystem: memory-measurement
tags: [memory, peak-rss, loop-closing, global-ba, corridor1, measurement, decision]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plan 03-03 memory marks; plan 03-04 full-configuration reference runs gba_mono / gba_stereo"
provides:
  - "DESIGN subsection 'Memory split with loop closing (Phase 3, M3)': peak RSS per configuration and the extra memory attributed to its components"
  - "DESIGN subsection 'Reductions worth a decision (D-08)': R1, R2, R3 with savings and risks"
  - "The user's decision: no memory budget in Phase 3, the measured peaks are a regression baseline, R1-R3 go to Phase 5"
affects: [03-06, 03-07, 03-14]

actuals:
  tokens: 14000
  tasks: 3
  commits: 2
plan_head_before: 2c7615f76426364bee2b03cc8faaf8cf462abe88
plan_head_after: af698ee

tech-stack:
  added: []
  patterns:
    - "A memory figure attributed by differences of controlled configurations plus in-process marks, each number with the runs it comes from"

key-files:
  created: []
  modified:
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-07: no memory budget in Phase 3; the corridor1 peaks (mono 2.36 GB, stereo 2.87-2.92 GB) are a regression baseline, not a limit (user, 2026-11-24)"
  - "D-08: none of R1, R2, R3 is done in Phase 3; all three go to Phase 5 with the real targets"

requirements-completed: []  # GBA-01 is declared by plans 03-01..03-06 and is not complete until 03-06 (shared-ID gate)

coverage:
  - id: D1
    description: "Twelve controlled corridor1 runs: no loop closing, --loop_dry_run and --no_global_ba, 2 per mode, plus 03-04's full runs"
    requirement: GBA-01
    verification:
      - kind: other
        ref: "tools/corridor1_runs.sh mem_{base,dry,nogba}_{mono,stereo} 2; summary.tsv of each label: two rows of exit 0 with a numeric max_rss_kb"
        status: pass
    human_judgment: false
  - id: D2
    description: "Memory split and reduction list in DESIGN, each component value naming its runs or marks"
    requirement: GBA-01
    verification:
      - kind: other
        ref: "grep -n 'Memory split with loop closing (Phase 3' docs/DESIGN.md; grep -n 'Reductions worth a decision (D-08)' docs/DESIGN.md; grep -n 'mem_nogba' docs/DESIGN.md"
        status: pass
    human_judgment: false
  - id: D3
    description: "The user's memory-budget and reduction decision (D-07, D-08)"
    requirement: GBA-01
    verification: []
    human_judgment: true
    rationale: "A product decision by the user, recorded verbatim; no automation can confirm it"

duration: "about 4 h of work (runs 14:00-17:20 on 2026-11-18, DESIGN commit 2026-11-19 12:40) plus the wait for the decision (to 2026-11-24)"
completed: 2026-11-24
status: complete
---

# Phase 3 Plan 05: Memory split with loop closing Summary

**Twelve corridor1 runs attribute loop closing's extra peak memory (mono +1623 MB, stereo +1474 MB over the baseline) to the g2o problem, the GlobalBA, the LoopCloser replica and the verification copy; the user decided on no memory budget in Phase 3, a regression baseline instead, and R1-R3 deferred to Phase 5.**

## Performance

- **Tasks:** 3 (1 tracer, 1 auto, 1 decision checkpoint)
- **Files modified:** 2 (`docs/DESIGN.md`, `docs/TODO.md`)
- **Commits:** 2 documentation commits (the runs leave no repository files)

## Accomplishments

- M3 (D-07): twelve runs, 2 per mode for each of three configurations (`mem_base_*`, `mem_dry_*`, `mem_nogba_*`); the full configuration is plan 03-04's `gba_mono` / `gba_stereo` (same code, `d83e95c`). All twelve exited 0 with a numeric peak RSS.
- The extra memory attributed per component in DESIGN (table 2): the GlobalBA in all 1095 / 1206 MB (mono / stereo), of which the g2o problem 482 / 545 MB; a LoopCloser replica about 401 / 467 MB (about 270 KB per Frame); the Phase 2 verification work copy 125 / 180 MB; duplicated BoW and FeatureVector about 64 / 69 MB (computed). The marks cannot separate replica growth, a transient copy and allocator slack; DESIGN says so.
- D-08: reductions R1 (FrameDatabase's second BowVector, about 122 / 132 MB), R2 (read-only sharing through `MapTransaction`, about 160 / 174 MB) and R3 (`malloc_trim`, about 750 MB of RSS between runs, about 0 at the peak) listed with savings and risks; none was built or measured.
- The user decided: no memory budget now (see "Decisions for plan 03-06").

## Peak RSS per configuration (`max_rss_kb`, run 1 / run 2; Frames at the end)

| Mode | no loop closing (`mem_base_*`) | `--loop_dry_run` (`mem_dry_*`) | `--no_global_ba` (`mem_nogba_*`) | full (`gba_*`) |
|---|---|---|---|---|
| mono | 769780 / 777804 kB (1277 / 1297) | 1159932 / 1161472 (1186 / 1143) | 1289916 / 1289624 (1463 / 1487) | 2358892 / 2358744 (1454 / 1450) |
| stereo | 1438536 / 1475140 (1719 / 1779) | 2126588 / 2080032 (1749 / 1710) | 1733036 / 1703036 (1585 / 1582) | 2871568 / 2920176 (1573 / 1576) |

Wall times of three runs are unusable because the laptop was suspended during them (journalctl `PM: suspend`): `mem_base_stereo` run 1, `mem_dry_mono` run 2 and `mem_dry_stereo` run 1. Their memory figures stand (a suspend does not change peak RSS). The other wall times are in DESIGN's setup list.

## Task Commits

1. **Task 1: M3 runs (baseline, dry-run, no-global-BA, 2 per mode)** - no repository commit (outputs under `~/data/voyahslam-runs/phase3/mem_*` and `03-05-memory.tsv`)
2. **Task 2: Memory split and reduction list in DESIGN** - `c17b9cf` (docs)
3. **Task 3: User decision recorded in DESIGN's decisions log** - `af698ee` (docs)

**Plan metadata:** the commit that adds this SUMMARY, STATE.md and ROADMAP.md (docs: complete plan)

## Files Created/Modified

- `docs/DESIGN.md` - split section, reduction list, the user's decision (note after the proposed budget and a decisions-log row)
- `docs/TODO.md` - the "Memory, about 1 MB per Frame" item records the measured split and points to DESIGN

## Decisions for plan 03-06

**Memory budget (D-07) and reductions R1-R3 (D-08), user decision, 2026-11-24, verbatim:**

> "I don't think we need budgeting the memory now. Don't you think?"

and, after the orchestrator proposed the record below:

> "go. No budget"

Decision as agreed:

- **D-07: no memory budget in Phase 3.** The binding limit is device memory, which is Phase 5. The measured corridor1 peaks of the full configuration (`--loop_closing`, global BA on, no time budget) become a **regression baseline, not a limit**: mono 2358892 / 2358744 kB (2.36 GB), stereo 2871568 / 2920176 kB (2.87 / 2.92 GB), labels `gba_mono`, `gba_stereo`.
- **D-08: none of R1, R2, R3 is done in Phase 3.** All three go to Phase 5 together with the real targets (the g2o problem and the two map replicas, about 1.3-1.4 GB). Plan 03-06 therefore has no R1/R2/R3 work; it only adds the Phase 5 TODO items for them.

Consequences for plan 03-14:

1. **Acceptance bar.** Instead of "within the user's memory budget", the bar is "peak RSS no higher than the 03-05 baseline plus about 10 % noise": about 2.59 GB mono and about 3.21 GB stereo (the larger run of each mode times 1.1), judged on the full-configuration corridor1 runs at 03-14.
2. **`AtlasOptions::max_old_maps` default.** Not derived from a budget. Plan 03-14 derives it from the measured memory per kept map (about 270 KB per Frame per replica and about 1 MB of live process heap per Frame in total, from DESIGN's split) so that a corridor1-size atlas stays at or below the baseline peak, never below 1, and records the reasoning with the number in DESIGN. Plan 03-07's default of 4 is the unmeasured placeholder until then.

The decision is also in DESIGN's decisions log (`[USER DECISION] 2026-11-24`) and in the note after "Proposed memory budget", which it supersedes.

## Decisions Made

- The proposed budget (mono 2.6 GB, stereo 3.2 GB without reductions) is not adopted; its figures survive as the baseline plus 10 % bar above.
- The stereo dry-run peak above the no-global-BA peak is a difference of maps (the corrected run keeps 8 % fewer Frames), not a negative cost of correcting.

## Deviations from Plan

None - plan executed exactly as written. The decision option taken is the plan's `budget-only` shape with the budget itself waived by the user; the plan's text "the user sets the memory budget" was answered with "no budget" and the two consequences above.

## Issues Encountered

- The laptop was suspended during three runs (wall times unusable, memory figures valid), as noted above.
- The mono baseline peak is 12 % below the Phase 2 record (0.77-0.78 against 0.88-0.99 GB), not investigated; the other anchors agree within 4 %.

## Known Stubs

None. This plan changed documentation only.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Plan 03-06 can start: default `time_budget_s` = 30 s (03-04), no R1-R3 implementation (this plan), Phase 5 TODO items to add. GBA-01 is declared by 03-06 as well and stays open until then.
- Plan 03-14 carries the baseline bar and the `max_old_maps` derivation above.

## Self-Check: PASSED

- DESIGN has the split, the reduction list, `mem_nogba` labels and the user's decision row (grep checks of the plan's `<verify>` and the decisions log).
- Commits `c17b9cf` and `af698ee` are on `feat/phase3-gba-atlas`.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-11-24*
