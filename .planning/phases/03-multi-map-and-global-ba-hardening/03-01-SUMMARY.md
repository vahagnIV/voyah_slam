---
phase: 03-multi-map-and-global-ba-hardening
plan: 01
subsystem: global-ba
tags: [bundle-adjustment, g2o, time-budget, levenberg-marquardt, global-ba]

requires:
  - phase: 02-loop-rejection
    provides: GlobalBundleAdjuster / RunGlobalBa / Mapper::MergeGlobalBa as merged in 0.10.0
provides:
  - "BundleAdjustmentOptions::budget_exhausted / on_iteration, BaIterationStats, BaResult::budget_reached / iteration_stats"
  - "GlobalBaOptions::time_budget_s (default +infinity), GlobalBaCallbacks, GlobalBaSolution::budget_reached / iterations"
  - "GlobalBundleAdjuster::num_runs_budget_reached(), per-iteration info log lines (D-03 measurement input)"
  - "branch feat/phase3-gba-atlas (all Phase 3 work lands here)"
affects: [03-02 in-iteration cut, 03-03 measurement lines, 03-04 corridor1 data, 03-06 default budget]

actuals:
  tokens: 13500
  tasks: 2
  commits: 2
plan_head_before: 1a396b79f4fd5853fe69272bb36fce7e6e792468
plan_head_after: 267a86e09d5d18d6c166b4acfa6ff7912a05d710

tech-stack:
  added: []
  patterns:
    - "Budget as a callback evaluated after a finished LM iteration, after should_stop; separate interrupted / budget_reached flags"
    - "Per-iteration chi2 read inside the g2o post-iteration action via computeActiveErrors + activeChi2 (never G2OBatchStatistics)"

key-files:
  created: []
  modified:
    - libs/algs/include/voyahslam/optimization/bundle_adjustment.h
    - libs/algs/src/optimization/bundle_adjustment.cpp
    - libs/slam/include/voyahslam/global_ba/global_ba.h
    - libs/slam/src/global_ba/global_ba.cpp
    - libs/slam/include/voyahslam/global_ba/global_bundle_adjuster.h
    - libs/slam/src/global_ba/global_bundle_adjuster.cpp
    - libs/algs/tests/optimization/bundle_adjustment_test.cpp
    - libs/slam/tests/global_ba/global_ba_test.cpp
    - libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-01: GlobalBaOptions::time_budget_s bounds a global BA run; default +infinity until chosen from data (D-03)"
  - "D-02: a budget-reached run publishes its last finished iteration as a normal GlobalBAFinished; stopped or superseded runs still publish nothing"
  - "D-05: the budget is evaluated only after a finished iteration, so one iteration always completes"
  - "D-19: the budget clock starts at the first statement of GlobalBundleAdjuster::Run()"

patterns-established:
  - "Precedence at one evaluation: stop request, then superseded, then budget"

requirements-completed: [GBA-01]

duration: 20 min
completed: 2026-11-17
status: complete
---

# Phase 3 Plan 01: Global BA time budget Summary

**A global BA run is bounded by `GlobalBaOptions::time_budget_s` (default unbounded) and, when it reaches the budget, publishes the poses and points of its last finished LM iteration as a normal `GlobalBAFinished`; stopped or superseded runs still publish nothing.**

## Performance

- **Duration:** 20 min
- **Started:** 2026-11-17T18:51:00Z
- **Completed:** 2026-11-17T19:11:00Z
- **Tasks:** 2
- **Files modified:** 11

## Accomplishments

- Budget path through every layer: `BundleAdjust` (`budget_exhausted`, `on_iteration`, `budget_reached`, `iteration_stats`), `RunGlobalBa` (`GlobalBaCallbacks`, solution `budget_reached` / `iterations`), `GlobalBundleAdjuster` (clock at the start of `Run()`, `num_runs_budget_reached()`, constructor validation).
- Each finished global BA iteration is logged at info ("iteration k chi2 x in y ms"), the measurement input for D-03; the budget-reached line is "budget reached after k iterations".
- Edges pinned by tests at each layer (adjacency, precedence, empty callbacks, invalid budget, defaults); DESIGN has the "Time budget (GBA-01, Phase 3)" paragraph and four decisions-log rows; TODO item updated (kept open for the default and the in-iteration cut).

## Task Commits

1. **Task 1 (tracer): budget keeps its partial result** - `3f1da20` (feat). RED first: the behaviour test `BudgetReachedPublishesFirstIteration` failed to compile (log `03-01-red.log`):
   `error: 'voyahslam::global_ba::GlobalBaOptions' has no non-static data member named 'time_budget_s'` and `error: class ... GlobalBundleAdjuster<...OrbFeatureExtractor> has no member named 'num_runs_budget_reached'`.
2. **Task 2: budget edges, defaults, DESIGN, TODO** - `267a86e` (test/docs)

**Plan metadata:** committed after this file (docs: complete plan)

## Tracer feedback gate

The tracer's `<verify>` is automated only (interactive `end-of-phase` mode, no human-check): it was re-run end to end after the commit and passed (`BudgetReachedPublishesFirstIteration`, every `GlobalBa*`, `GlobalBundleAdjuster*`, `MapperGlobalBa*` and `BundleAdjust*` case green), so expansion (Task 2) proceeded.

## Where the per-iteration chi2 is read

`IterationCheck::operator()` in `libs/algs/src/optimization/bundle_adjustment.cpp` (class at line 124; `optimizer_->computeActiveErrors()` at line 160, `optimizer_->activeChi2()` at line 164), inside the g2o post-iteration action. g2o's batch statistics stay off (a process-wide static shared with the Mapper's concurrent local BA). `computeActiveErrors` there is safe for the LM path: each `solve()` begins with its own `computeActiveErrors`, so the estimates are bitwise those of a run without callbacks (asserted by `OnIterationReportsEveryFinishedIteration`).

## Decisions Made

- `BaResult::iteration_stats` is recorded only when `should_stop`, `budget_exhausted` or `on_iteration` is set (the chi2 costs one error evaluation per iteration); the local BA and every other caller see no change and an empty vector. Documented in the header.
- A budget that fires on the final scheduled iteration still counts as budget reached (the budget fired); the result is identical to a full run.

## Deviations from Plan

### Auto-fixed / test-design notes

**1. [Rule 3 - Test design] `SupersededRunWithBudgetPublishesNothing` uses a new map, not a newer correction**
- **Found during:** Task 2
- **Issue:** the plan's wording (a newer loop-edge transaction injected at the poll after the first iteration, "nothing published") cannot hold: a newer correction of the same map supersedes the run but starts a new run, which itself reaches its budget and publishes.
- **Fix:** the named test injects a new map (`SendMap(map 2)`) at poll 2, which supersedes the run and drops the pending run: nothing published, `num_runs_interrupted() == 1`, `num_runs_budget_reached() == 0`. The newer-correction case is kept as `NewerCorrectionSupersedesBudgetRun` (the epoch 1 run publishes nothing, the epoch 2 run publishes its budget-reached result).
- **Files modified:** libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp
- **Committed in:** 267a86e

**2. [Test additions beyond the list]** `BundleAdjustTest.BudgetInRobustStageSkipsPlainStage`, `BundleAdjustTest.UnreachedBudgetIsAFullRun`, `GlobalBundleAdjusterTest.StoppedRunWithBudgetPublishesNothing`, `GlobalBundleAdjusterTest.UnreachedBudgetIsAFullRun` cover the stage transition, the adjacency case "all iterations finish before the budget", and the stop-at-publish path of T-03-01.

**Note on RED for Task 2:** all Task 2 behaviour tests passed on their first run, because Task 1's implementation already satisfied them (the plan anticipated this: failures would have pointed at a Task 1 defect). No Task 1 source fix was needed.

---

**Total deviations:** 1 test-design correction (Rule 3), 4 extra tests. **Impact:** none on scope or behaviour.

## Issues Encountered

None. No new compiler warning (the plan's build log `03-01-build.log` has 0 `warning:` lines).

## Known Stubs

None.

## Threat Flags

None. `time_budget_s` is validated in the constructor (T-03-03); a stopped or superseded run cannot publish (T-03-01, tests `SupersededRunWithBudgetPublishesNothing`, `StoppedRunWithBudgetPublishesNothing`, `StopWinsOverBudget`, `StopRequestWithBudgetReturnsNothing`).

## Verification

- `check_all`: 100% tests passed, 0 failed out of 925 (160 s; 1 skipped vocabulary test, as before). CLAUDE.md still says 869 / 910 tests; the counts are now higher (not edited here).
- Acceptance greps: `time_budget_s` follows `level_scale` in `global_ba.h`; `budget_exhausted` follows `should_stop` in `bundle_adjustment.h`; branch is `feat/phase3-gba-atlas`; DESIGN has "Time budget (GBA-01, Phase 3)", "bounded by a time budget (D-01)" and "(D-19)".

## Next Phase Readiness

Ready for 03-02 (the cut inside an iteration, D-04, D-06) and 03-03 / 03-04 (measurement lines and corridor1 data). The default budget stays +infinity until the user's D-03 choice. All Phase 3 commits stay on `feat/phase3-gba-atlas`; nothing is merged or pushed until the user types "merge and push".

## Self-Check: PASSED

- Files modified exist (11 of 11 verified with `git diff --stat`).
- Commits `3f1da20` and `267a86e` are ancestors of HEAD.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-11-17*
