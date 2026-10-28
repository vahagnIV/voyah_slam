# Deferred items (Phase 2)

## From plan 02-03

- **Flaky `SlamTest.StereoRelocalizesAfterBlackout`.** One failure in seven `check_all` runs on 2026-10-28:
  `libs/slam/tests/integration/slam_test.cpp:962`, `Expected: (error) <= (max_error), actual: 0.063268 vs 0.03255`
  (log `RecentlyLost -> Tracking` after the blackout). The test runs without loop closing, so plan 02-03's
  code (only `Mapper::OnLoopDetected`) is not executed in it. 40 repeats in isolation: 0 failures. Looks like a
  timing dependence under the parallel ctest load (the recovery frame, hence the error bound, shifts with thread
  scheduling). Not fixed in Phase 2; look at it when the relocalization tests are next touched.
