---
phase: 03-multi-map-and-global-ba-hardening
review: 03-REVIEW.md
fix_report: 03-REVIEW-FIX.md
recorded: 2026-12-04
---

# Phase 03 code review disposition

The user chose "fix all" on 2026-12-04. check_all passed 987 of 987 after the fixes.

| Finding | Severity | Disposition | Commit |
|---|---|---|---|
| CR-01 Late reactivation leaves the Tracker Lost forever | Critical | fixed (re-announce final loss, as FollowMerge) | 760f5f0 |
| WR-01 mallinfo2 locks every malloc arena | Warning | fixed (RSS from /proc/self/statm) | 306d5bf |
| IN-01 Coalescing drops FrameTracked for a rejected request | Info | fixed (Mapper::CanReactivate shared test); residual in-batch case recorded in DESIGN | 9c44d13 |
| IN-02 AbortToken::Poll unsafe with g2o OpenMP | Info | fixed (#error on G2O_OPENMP) | 0817792 |
| IN-03 --gba_time_budget accepts trailing garbage | Info | fixed (strict ParseTimeBudget) | 0f970d4 |
| IN-04 max_candidates == 0 unchecked in free functions | Info | fixed (std::invalid_argument) | 7290ae0 |
