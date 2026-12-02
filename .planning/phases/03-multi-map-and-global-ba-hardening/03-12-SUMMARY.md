---
phase: 03-multi-map-and-global-ba-hardening
plan: 12
subsystem: relocalization
tags: [mlpnp, pnp, ransac, relocalization, d-15, timing]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "multi-map Relocalize with the candidate cap (03-09), the Tracker's inactive-map relocalization and handshake (03-10), the app blackout flags (03-11)"
provides:
  - "geometry::SolveMlpnp and geometry::BearingCovariance (MLPnP written from the paper)"
  - "geometry::PnpSolver { LambdaTwistP3P, Mlpnp } and PnpOptions::solver; tracking::RelocalizationOptions::pnp_solver (default P3P)"
  - "wall time of every relocalization attempt in the Tracker's two debug lines ('in X ms')"
affects: [03-13, 03-14, 03-15]

actuals:
  tokens: 11900
  tasks: 3
  commits: 3
plan_head_before: f68174fe485a8a00baad22563c1cd0f145982248
plan_head_after: fb8eae44a01a84a657dbf2054468c87de53a280b

tech-stack:
  added: []
  patterns:
    - "appended option with an unchanged default (the PnP solver), so every existing result stays bit for bit"
    - "centre and scale the world points before a linear solve; sign of a homogeneous solution fixed by positive depth"

key-files:
  created:
    - libs/algs/include/voyahslam/geometry/mlpnp.h
    - libs/algs/src/geometry/mlpnp.cpp
    - libs/algs/tests/geometry/mlpnp_test.cpp
  modified:
    - libs/algs/include/voyahslam/geometry/pnp.h
    - libs/algs/src/geometry/pnp.cpp
    - libs/algs/CMakeLists.txt
    - libs/algs/tests/CMakeLists.txt
    - libs/slam/include/voyahslam/tracking/relocalizer.h
    - libs/slam/src/tracking/relocalizer.cpp
    - libs/slam/src/tracking/tracker.cpp
    - libs/slam/tests/tracking/relocalization_test.cpp
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "MLPnP is written from the paper only (no ORB-SLAM3 or OpenGV code); mlpnp.cpp cites the paper and carries no third-party notice (T-03-29, RESEARCH A4)"
  - "P3P stays the default; PnpOptions::solver and RelocalizationOptions::pnp_solver are appended, so nothing changes unless a caller chooses Mlpnp"
  - "MLPnP RANSAC samples 6 points and the adaptive iteration count uses w^6; fewer than 6 points fail immediately for Mlpnp (4 for P3P as before)"
  - "The refinement residual is the angular null-space residual (divided by the depth), so points at different depths are comparable under the bearing covariance"

patterns-established:
  - "A solver option is proven to reach the RANSAC by a mutation of the solver (one RED, P3P tests unchanged)"

requirements-completed: [ATLAS-01]

coverage:
  - id: D1
    description: "geometry::SolveMlpnp written from the paper: exact on exact data (general and planar), rejects degenerate input"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/algs/tests/geometry/mlpnp_test.cpp#MlpnpTest.ExactDataRecoversPose"
        status: pass
      - kind: unit
        ref: "libs/algs/tests/geometry/mlpnp_test.cpp#MlpnpTest.PlanarSceneRecoversPose"
        status: pass
      - kind: unit
        ref: "libs/algs/tests/geometry/mlpnp_test.cpp#MlpnpTest.DegenerateInputFails"
        status: pass
    human_judgment: false
  - id: D2
    description: "MLPnP accuracy under noise against P3P RANSAC plus OptimizePose, and the effect of the covariance weights"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/algs/tests/geometry/mlpnp_test.cpp#MlpnpTest.NoisyAccuracyComparableToP3P"
        status: pass
      - kind: unit
        ref: "libs/algs/tests/geometry/mlpnp_test.cpp#MlpnpTest.CovarianceWeightsMatter"
        status: pass
    human_judgment: false
  - id: D3
    description: "MLPnP selectable inside SolvePnPRansac and the relocalizer; the default is unchanged"
    requirement: ATLAS-01
    verification:
      - kind: unit
        ref: "libs/algs/tests/geometry/mlpnp_test.cpp#MlpnpTest.RansacWithMlpnpRecoversPose"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationMlpnpTest.RelocalizesIntoSameMapWithMlpnp"
        status: pass
      - kind: unit
        ref: "libs/slam/tests/tracking/relocalization_test.cpp#RelocalizationOptionsTest.SpecDefaults"
        status: pass
      - kind: integration
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (980 tests, 0 failed)"
        status: pass
    human_judgment: false
  - id: D4
    description: "every relocalization attempt's wall time in the Tracker's debug lines"
    requirement: ATLAS-01
    verification: []
    human_judgment: true
    rationale: "The lines are debug logs with no test reading them; plan 03-13's smoke run reads them on corridor1 (its automated check greps 'relocaliz.* in N ms')"

duration: 15 min
completed: 2026-12-02
status: complete
---

# Phase 03 Plan 12: MLPnP as a PnP option and per-attempt relocalization timing Summary

**MLPnP written from the paper (bearing covariances, null-space equations, planar case, SVD rotation, Gauss-Newton), selectable in the PnP RANSAC and the relocalizer with Lambda Twist P3P still the default, and every relocalization attempt timed in the Tracker's debug lines.**

## Performance

- **Duration:** about 15 min (check_all 165 s of it)
- **Started:** 2026-12-02T06:57:48Z
- **Completed:** 2026-12-02T07:13Z
- **Tasks:** 3
- **Files modified:** 13 (3 created, 10 modified)

## Accomplishments

- `geometry::SolveMlpnp(world, bearings, covariances)` and `geometry::BearingCovariance(camera, pixel, sigma_px)`: from the paper only. Points are centred and scaled; planar (4 points) or general (6 points) is decided from the eigenvalues of the points' covariance; the 2x2 null-space covariance weights the equations; the smallest eigenvector of the weighted normal matrix is the linear solution (sign chosen by positive depth); R comes from the SVD, t from the singular values' mean; Gauss-Newton on the angular null-space residuals polishes it (a step only if the cost falls).
- `PnpOptions::solver` selects the minimal solver in `SolvePnPRansac`: MLPnP draws 6 points, uses their bearings and covariances, adaptive count with w^6. The P3P path draws and scores exactly as before (same random draws), so the default is unchanged: all 11 pre-existing and new algs PnP tests pass, and 980 of 980 tests pass in `check_all`.
- `RelocalizationOptions::pnp_solver` (appended, default `LambdaTwistP3P`) set in the relocalizer's rounds; the Tracker times each attempt with `steady_clock` around `Relocalize` and appends `in X ms` to both debug lines.
- Measured on synthetic data (fisheye, 100 points, 1 px, 20 seeds, `MlpnpTest.NoisyAccuracyComparableToP3P`): median rotation error **MLPnP 0.04398 deg vs 0.05522 deg** for P3P RANSAC + `OptimizePose`; median centre error **1.743 mm vs 1.885 mm** (ratio 0.80 and 0.92, the bar was 1.5x). With sigmas of 0.3 px and 8 px alternating (`CovarianceWeightsMatter`, 40 seeds) the weights cut the mean rotation error from 0.3706 to 0.0285 deg and the mean centre error from 13.6 to 1.05 mm. These are synthetic numbers; the study of plan 03-13 decides on real data.

## What plan 03-13 needs from this plan

- **Solver option:** `tracker_options.relocalization.pnp_solver = geometry::PnpSolver::Mlpnp` (or `LambdaTwistP3P`); header `voyahslam/tracking/relocalizer.h`, enum in `voyahslam/geometry/pnp.h`. The apps do not have the flag yet (plan 03-13 adds `--pnp_solver`).
- **Per-attempt time, exact debug-line formats** (Tracker, `log_->debug`; one line per attempt, only for attempts that run `Relocalize`):
  - `relocalization failed: {N} candidates ({M} before the cap), {K} with BoW matches, {H} hypotheses, best {B} inliers in {X.XX} ms`
  - `relocalization: map {M} Frame {F}, {N} inliers ({C} candidates, {D} before the cap) in {X.XX} ms`
  The time is the wall time of `Relocalize` only (candidates, matching, RANSAC, verification); it does not include `SearchableMaps()` or the local-map step after a success. Plan 03-13's check `grep -q 'relocaliz.* in [0-9.]* ms'` matches both. The plan text quoted the success line as 'relocalization: Frame F, N inliers in X ms'; the real line carries the map id and the candidate counts before ` in X ms` (they were already there since plan 03-10).
- **Default unchanged:** a run without the option is identical to 0.10.0/03-11 behaviour; nothing in 03-13 needs to guard that.

## Task Commits

1. **Task 1 (tracer): MLPnP chosen in the PnP RANSAC recovers a pose end to end** - `9ab738c` (feat)
2. **Task 2: MLPnP's accuracy, planar case and degenerate inputs** - `011e607` (test)
3. **Task 3: relocalizer solver option, attempt timing, DESIGN and TODO, full suite** - `fb8eae4` (feat)

**Plan metadata:** the docs commit that follows this file (SUMMARY), then the STATE/ROADMAP commit.

## TDD evidence

- **Task 1 RED:** `/tmp/claude-1000/-home-vahagn-git-voyah-slam/df9e0f52-fc13-4c48-a82f-4066afbb5b98/scratchpad/logs/03-12-red.log`. The header, the option and the RANSAC wiring existed with `SolveMlpnp` a stub returning none; `MlpnpTest.RansacWithMlpnpRecoversPose` compiled, ran and failed on `ASSERT_TRUE(result.success)` (mlpnp_test.cpp:118), the planned behaviour. Semantic assessment is appended to the log (not a syntax, discovery or fixture fault). GREEN replaced the stub. Test passes; tracer gate: `<verify>` re-run end to end (6 tests, all pass) before Task 2.
- **Task 2:** the five tests passed on the first run (the solver of Task 1 already met them), so there was no RED and no solver change (the plan allowed "fix where they fail"). To prove the tests have teeth the refinement was switched off once (`kMaxRefinementIterations = 0`, restored): `RansacWithMlpnpRecoversPose` and `NoisyAccuracyComparableToP3P` then failed (MLPnP median centre 3.43 mm without refinement). Output: `.../logs/03-12-task2-tests.log` (final run, 11 tests passed).
- **Task 3 RED:** `.../logs/03-12-task3-red.log`. The option and its one-line wiring were written before the test, so the RED is a mutation of the solver (`SolveMlpnp` returning none at its top, restored): `RelocalizationMlpnpTest.RelocalizesIntoSameMapWithMlpnp` fails (relocalization_test.cpp:108, :223) while every P3P-default relocalization test passes; this shows that the option reaches the RANSAC and that the default is untouched. `check_all`: `.../logs/03-12-check_all.log` (980 tests, 0 failed, 1 skipped vocabulary test that needs `$VOYAHSLAM_ORBVOC`).

## Files Created/Modified

- `libs/algs/include/voyahslam/geometry/mlpnp.h`, `libs/algs/src/geometry/mlpnp.cpp` - the solver and the bearing covariance (paper cited in the header comment; no third-party notice)
- `libs/algs/include/voyahslam/geometry/pnp.h`, `libs/algs/src/geometry/pnp.cpp` - `PnpSolver`, `PnpOptions::solver`, the Mlpnp branch of `SolvePnPRansac`
- `libs/algs/CMakeLists.txt`, `libs/algs/tests/CMakeLists.txt` - sources and test
- `libs/algs/tests/geometry/mlpnp_test.cpp` - six `MlpnpTest` tests
- `libs/slam/include/voyahslam/tracking/relocalizer.h`, `libs/slam/src/tracking/relocalizer.cpp` - `pnp_solver`
- `libs/slam/src/tracking/tracker.cpp` - attempt timing in both debug lines
- `libs/slam/tests/tracking/relocalization_test.cpp` - `RelocalizationMlpnpTest`, `pnp_solver` in `SpecDefaults`
- `docs/DESIGN.md` - "MLPnP (D-15 study)" paragraph and the decisions-log row; `docs/TODO.md` - the MLPnP item updated

## Decisions Made

- The covariance weights enter both the linear step and the refinement; the refinement residual is angular (divided by the depth of R X + t) because the bearing covariance is angular. This is an implementation choice of this file, documented in its header; the paper's exact weighting of the linear step was not available offline, so the plan's description (bearing covariance propagated through the unprojection, null-space weights) was followed.
- Planar and collinear detection by the eigenvalue shares of the centred points' covariance (1e-6 of the variance, i.e. 1e-3 of the spread in length); a near-planar but noisy scene stays on the 12-unknown system.
- MLPnP in RANSAC needs 6 points (a smaller input fails immediately, empty `inlier` as for any invalid input), where P3P needs 4.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 3 - Blocking] Fixture and test name of the relocalizer MLPnP test**
- **Found during:** Task 3
- **Issue:** the plan names `RelocalizationTest.RelocalizesIntoSameMapWithMlpnp`; the Tracker's options are fixed in the fixture's constructor, so a test inside `RelocalizationTest` cannot choose the solver, and a new fixture whose name does not start with "Relocalization" would fall outside the plan's `Relocalization*` gtest filter.
- **Fix:** `RelocalizationTest`'s constructor takes the solver (default P3P) and a subclass `RelocalizationMlpnpTest` passes `Mlpnp`; the test is `RelocalizationMlpnpTest.RelocalizesIntoSameMapWithMlpnp` (matches `Relocalization*`).
- **Files modified:** `libs/slam/tests/tracking/relocalization_test.cpp`
- **Verification:** the plan's filter `Relocalization*:Tracker*` runs 67 tests, all pass.
- **Committed in:** fb8eae4

**2. Plan wording: the success debug line.** The plan describes 'relocalization: Frame F, N inliers in X ms'; the existing line has the map id and the candidate counts, and `in X ms` was appended at its end (see above). Not a behaviour deviation.

---

**Total deviations:** 1 auto-fixed (Rule 3), 1 wording note
**Impact on plan:** none on scope; the test name differs from the plan's artifact list.

## Issues Encountered

- None blocking. The synthetic-data MLPnP comparison came out better than P3P + `OptimizePose` (ratio 0.80 / 0.92), so the "keep the measured ratio and report" clause of Task 2 was not needed. This is not evidence for corridor1; the plan 03-13 comparison decides.
- `SlamTest.MonoRelocalizesAfterBlackout` (known timing flake under parallel load, TODO) passed in `check_all`; no blackout test failed, so no isolated reruns were needed.

## Authentication Gates

None.

## Known Stubs

None. (The Task 1 stub of `SolveMlpnp` existed only until the GREEN step; no stub remains.)

## Threat Flags

None new: no network endpoint, auth path or schema change. T-03-29 (GPL code) mitigated: written from the paper, `mlpnp.cpp` and `mlpnp.h` contain no ORB-SLAM3 reference or licence text (`grep` clean). T-03-30 (NaN poses) mitigated: none on rank deficiency, a non-finite value or a non-positive-definite covariance (`MlpnpTest.DegenerateInputFails`); the 50-inlier verification after the RANSAC is unchanged.

## Next Phase Readiness

- Plan 03-13 can add `--pnp_solver=p3p|mlpnp` to the apps and run the corridor1 blackout comparison; the per-attempt `in X ms` lines are in place. Its checkpoint (keep P3P, adopt MLPnP, remove it) is a user decision, `gate="blocking-human"`.
- Nothing outstanding from this plan. `docs/TODO.md` keeps the MLPnP item open until 03-13.

## Self-Check: PASSED

- Created files exist: `mlpnp.h`, `mlpnp.cpp`, `mlpnp_test.cpp` found.
- Commits `9ab738c`, `011e607`, `fb8eae4` are ancestors of HEAD; `git rev-list --count` of the plan's range is 3 (`plan_head_before` recorded above).
- `grep -n pnp_solver relocalizer.h` prints line 83, after `max_candidates` (line 77); `grep -c 'in {:.2f} ms' tracker.cpp` prints 2; `grep -n 'MLPnP is implemented from the paper' docs/DESIGN.md` prints the decisions row.
- `check_all`: 980 tests, 0 failed.
