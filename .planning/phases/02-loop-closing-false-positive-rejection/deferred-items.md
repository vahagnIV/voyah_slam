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
