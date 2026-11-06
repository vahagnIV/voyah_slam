# Deferred items (Phase 2)

## From plan 02-03

- **Flaky `SlamTest.StereoRelocalizesAfterBlackout`.** One failure in seven `check_all` runs on 2026-10-28:
  `libs/slam/tests/integration/slam_test.cpp:962`, `Expected: (error) <= (max_error), actual: 0.063268 vs 0.03255`
  (log `RecentlyLost -> Tracking` after the blackout). The test runs without loop closing, so plan 02-03's
  code (only `Mapper::OnLoopDetected`) is not executed in it. 40 repeats in isolation: 0 failures. Looks like a
  timing dependence under the parallel ctest load (the recovery frame, hence the error bound, shifts with thread
  scheduling). Not fixed in Phase 2; look at it when the relocalization tests are next touched.

## From plan 02-05

- **`BundleAdjust` aborts (Debug assert in g2o) when the plain stage keeps only edges of fixed Frames.**
  `g2o/core/block_solver.hpp:63: _sizePoses > 0 && "allocating with wrong size"`, reached from
  `BundleAdjust` -> `run_pass("plain")` -> `Mapper::WeldWindows`. Reproduced in a throwaway test (not committed)
  with a merge whose point pairs were all matched to wrong points (a cyclic shift of the match points): the
  robust stage then deactivates every edge of the free window's Frames, the plain stage has no free pose block,
  and g2o asserts (Release has no assert; behavior there is undefined). It is pre-existing (the weld already
  ran this BundleAdjust before plan 02-05) and not caused by the verification, but a false merge with
  grossly wrong pairs is exactly the case the verification is for. Fix idea: in `run_pass`, return false
  when no level-0 edge touches a free pose, so the weld reports "BA failed" and the merge is rejected as
  EvaluationFailed. Needs a `BundleAdjustTest` for it; the same guard likely applies to the loop's
  global/local BA callers. Not fixed here (outside plan 02-05's files).

## From plan 02-10

- **`SlamTest.StereoGlobalBaRefinesLoop` fails with the default outlier-share bar 0.13 (seed 3), repeatably under
  `check_all`; needs a user decision.** The synthetic stereo seed 3 true loop (Frame 18 with Frame 0) is dropped by
  the bar: share after the correction 0.1391 and 0.1714 (before 0.0000-0.0040) of 1265-1266 observations. A later
  loop (Frame 20/21 with Frame 5) is corrected, so `StereoClosesLoop` and `StereoMergesMaps` still pass, but it comes
  too late for the global BA the test expects (`global_ba_runs_started` 0 vs 1, then `points_rms` and `end_error`).
  Standalone the same test passed once (the share of that loop varies between runs, below 0.13 once). Seeds 1 and 2
  of every synthetic loop test are corrected with shares 0.02-0.09. Not tuned away (plan 02-10 prohibition: no
  adjusting a synthetic scene to a chosen default): this is the mono-style thin-share-margin warning of
  `docs/loop-closing-diagnosis.md` 7.5 showing up on synthetic data. Options for the user: (a) raise
  `max_outlier_share` (corridor1 mono smallest false share 0.1679, stereo 0.4505, so up to about 0.16 would still
  stop every measured false loop in stereo but not in mono), (b) set a test-side bar for this scene, (c) leave
  the bar and move the test to a scene whose true loop is below it.
- **Integration loop and merge runs set `min_verification_observations` to 0.** The synthetic scenes (700 points)
  give loop windows of 1265-2073 observations and merge windows of 4600-4900, below the corridor1 minimum 2000 for
  loops. Test-side override in `RunLoop` / `RunMerge` (`WithoutObservationMinimum` (renamed `WithoutVerificationBars` in the 02-10 fix-up)), documented there; the minimum
  itself is pinned by `MapperOptionsTest.LoopVerificationDefaults` and the `*FewObservationsTest`s.
- **No Mapper-level test for the g2o fix.** A merge with every point pair shifted on a far-off similarity was still
  welded (BA absorbed it), so the all-edges-deactivated case is only reproduced by the BundleAdjustTest.
