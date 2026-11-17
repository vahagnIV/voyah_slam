---
phase: 03-multi-map-and-global-ba-hardening
plan: 02
subsystem: global-ba
tags: [bundle-adjustment, g2o, levenberg-marquardt, cooperative-abort, global-ba, threadsanitizer]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plan 03-01: budget_exhausted / on_iteration / iteration_stats, GlobalBaCallbacks, the post-iteration action"
provides:
  - "BundleAdjustmentOptions::abort_poll_edges: should_stop and (after one finished iteration) budget_exhausted polled inside LM iterations"
  - "Private AbortToken, AbortableLinearSolver<MatrixType>, per-iteration estimate snapshot in bundle_adjustment.cpp"
  - "global_ba::kGlobalBaAbortPollEdges (1024), set by RunGlobalBa"
  - "BaIterationStats::solve_milliseconds filled when iterations are cut-enabled (time inside the linear solver)"
affects: [03-03 measurement lines, 03-04 corridor1 Stop() wait measurement, 03-06 default budget]

actuals:
  tokens: 9800
  tasks: 2
  commits: 2
plan_head_before: 02188aea5dc2145fe28173e416a11338a5012af9
plan_head_after: ace1f062416e69c536787a6f3be51e6e8322ce0b

tech-stack:
  added: []
  patterns:
    - "Cooperative abort of a g2o LM iteration without patching g2o: edges raise the force-stop flag on the optimizer's own thread and a LinearSolver decorator fails the trial, so g2o's own check ends the run"
    - "Result of a cut is a snapshot taken in the post-iteration action of the last finished iteration, never the vertices"

key-files:
  created: []
  modified:
    - libs/algs/include/voyahslam/optimization/bundle_adjustment.h
    - libs/algs/src/optimization/bundle_adjustment.cpp
    - libs/algs/tests/optimization/bundle_adjustment_test.cpp
    - libs/slam/include/voyahslam/global_ba/global_ba.h
    - libs/slam/src/global_ba/global_ba.cpp
    - libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "D-04/D-06: the stop request and the budget cut an LM iteration (abort_poll_edges polls every N edge evaluations and before each linear solve); no number is promised for the remaining Stop() wait, plan 03-04 measures it"
  - "The local BA keeps iteration-granular stops: abort_poll_edges defaults to 0 and only RunGlobalBa sets it"
  - "No exception, no cross-thread bool* into g2o, third_party/g2o untouched"

requirements-completed: [GBA-01]

duration: 38 min
completed: 2026-11-17
status: complete
---

# Phase 3 Plan 02: Cut a global BA iteration on stop or budget Summary

**A global BA run now stops inside an LM iteration on a stop request or an expired budget: our own edges and a `g2o::LinearSolver` decorator raise g2o's force-stop flag and fail the trial, and the result is exactly the last finished iteration, with g2o unpatched and no exception through its frames.**

## Performance

- **Duration:** 38 min
- **Started:** 2026-11-17T19:12:00Z (approximate)
- **Completed:** 2026-11-17T19:50:00Z
- **Tasks:** 2
- **Files modified:** 8

## Accomplishments

- `BundleAdjustmentOptions::abort_poll_edges` (appended, default 0). With it set and a predicate present, `AbortToken` is polled by `EdgePixelProjection` / `EdgeStereoProjection` (`computeError`, `linearizeOplus`, every N-th call) and by `AbortableLinearSolver` before each solve. A trigger raises g2o's force-stop flag on the optimizer's thread; polled edge calls then return at once (zero error, cleared Jacobians) and the decorator's `solve` returns false without factorizing, so g2o's LM treats the trial as failed, pops it and stops through its own check.
- The token is armed only inside `SparseOptimizer::optimize`, so `BundleAdjust`'s own cost loops and the post-iteration bookkeeping are never cut. The budget is polled inside an iteration only once an iteration has finished (D-05); the stop request from the first iteration on.
- A cut result is a snapshot copied in the post-iteration action of the last uncut iteration (the input when none), written back into the vertices before the existing final chi2 / inlier loop. A budget cut sets `budget_reached` and is published as a normal result; a stop cut sets `interrupted` and publishes nothing. `iterations` and `iteration_stats` count finished iterations only.
- `RunGlobalBa` sets `abort_poll_edges = kGlobalBaAbortPollEdges` (1024). DESIGN has the "Cut inside an iteration (D-04, D-06)" paragraph and two decisions rows; the TODO item stays open until plan 03-06.

## Task Commits

1. **Task 1 (tracer): cut an iteration through g2o's force-stop flag** - `90e4d5e` (feat). RED first (log `03-02-red.log` in the scratchpad): with the option declared but unimplemented, `BundleAdjustTest.BudgetInsideIterationKeepsLastFinishedIteration` failed, B ran a third iteration:
   `Expected equality of these values: a.keyframe_poses[k].translation() Which is: { 1.0934833247265896, 0.15615094807404789, 0.20722761472161466 }  b.keyframe_poses[k].translation() Which is: { 1.2771473584742385, 0.45394841881930581, 0.16962030614815038 }  keyframe 1` (and the same for the points; `[  FAILED  ]`).
2. **Task 2: every poll site tested, GlobalBA wired, TSan, DESIGN** - `ace1f06` (feat)

**Plan metadata:** committed after this file (docs: complete plan)

## Tracer feedback gate

The tracer's `<verify>` is automated only (interactive `end-of-phase` mode, no `<human-check>`, no `gate="blocking-human"`): it was re-run after the commit (`BundleAdjustTest.*`, 27 tests, then 31 with Task 2) and passed, so expansion proceeded. The abort-test evidence required by the plan's last truth holds: every poll site gives the last finished iteration and TSan reports nothing, so the research fallback (iteration-granular stops) was not needed.

## Verification

- `BundleAdjustTest.*`: 31 passed. `GlobalBa*:GlobalBundleAdjuster*:MapperGlobalBa*`: 40 passed.
- `check_all`: 100% tests passed, 0 failed out of 931 (161 s; 1 skipped vocabulary test, as before).
- **ThreadSanitizer** (`cmake-build-tsan`, `setarch -R`, full runs, no partial logs): `BundleAdjustTest.*` 31 passed; `GlobalBa*:GlobalBundleAdjuster*:Mapper*:-*DeathTest*` 146 passed; integration `SlamTest.MonoClosesLoop`, `StereoClosesLoop`, `GlobalBaCreatedOnlyWithLoopClosing`, `MonoGlobalBaRefinesLoop`, `StereoGlobalBaRefinesLoop` 5 passed. Zero "ThreadSanitizer" lines in all three logs.
- **ASan:** not runnable (PLAT-01): `cmake-build-asan/.../voyah_algs_tests --gtest_filter='BundleAdjustTest.*'` aborts with "bad-free" in g2o's `Solver::~Solver()` (`free_aligned`) on the first test, `RecoversPerturbedNoiseFree`, which uses no cut.
- Acceptance: `git diff --stat master -- third_party/` prints nothing; `abort_poll_edges` follows `on_iteration` in the header; `kGlobalBaAbortPollEdges` appears twice in `global_ba.cpp`; DESIGN has the paragraph and both rows.

## Decisions Made

- Jacobians are cleared inside `linearizeOplus` on a cut (they are `Eigen::Map`s into g2o's workspace, set up per call, so a constructor cannot do it): the Hessian of a cut iteration stays finite.
- Per-iteration solve time: `AbortableLinearSolver` times each delegated solve into `BaIterationStats::solve_milliseconds` (the Cholesky only; the Schur complement stays outside it and uninterruptible). The field is filled only on the cut-enabled path.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug] Constructor `setZero` on the edge Jacobians crashed**
- **Found during:** Task 1 (first test run, segfault in `EdgePixelProjection::EdgePixelProjection`)
- **Issue:** `_jacobianOplusXi` / `Xj` are maps into g2o's Jacobian workspace, null until `linearizeOplus(JacobianWorkspace&)`; my first draft cleared them in the edge constructors.
- **Fix:** cleared them in the cut branch of `linearizeOplus` instead.
- **Files modified:** libs/algs/src/optimization/bundle_adjustment.cpp
- **Verification:** all 27, then 31, BundleAdjustTest cases pass; TSan clean.
- **Committed in:** 90e4d5e

**2. [Test-design notes]** (a) `AbortAtEachPollSiteKeepsLastFinishedIteration` also asserts `cut.chi2 == reference.chi2`. Probing sites 5 and 6 (temporary, not kept) also passed: iteration index 2 of this scene has rejected LM trials, so it polls more than four times (a debug count gave 9 polls in that bucket); the four named positions are the first four. (b) Two existing GlobalBundleAdjuster test comments ("poll after the first iteration") were reworded: poll 2 is now the solver poll inside the first iteration; their assertions are unchanged and pass.

---

**Total deviations:** 1 auto-fixed (Rule 1), 2 test notes. **Impact:** none on scope.

## Issues Encountered

None beyond the Jacobian-constructor crash above. The TSan build prints 46 existing `-Wtsan` warnings about `std::atomic_thread_fence` (not from this plan's files).

## Known Stubs

None.

## Threat Flags

None. T-03-04 (cut estimates), T-03-05 (force-stop flag race, written only by `AbortToken` on the optimizer's thread; TSan clean) and T-03-06 (no exception; the forced trial failure is g2o's normal failure path) are covered by the tests and gates above.

## Next Phase Readiness

Ready for 03-03 / 03-04: the remaining `Stop()` wait (Schur complement, `buildStructure` in iteration 0, one residual or linearization chunk) is to be measured on corridor1; `solve_milliseconds` is available per iteration for that. The default budget stays +infinity until the user's D-03 choice. All Phase 3 commits stay on `feat/phase3-gba-atlas`; nothing is merged or pushed.

## Self-Check: PASSED

- Modified files exist (8 of 8 in `git diff --stat`); `.planning/phases/03-multi-map-and-global-ba-hardening/03-02-SUMMARY.md` written.
- Commits `90e4d5e` and `ace1f06` are ancestors of HEAD.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-11-17*
