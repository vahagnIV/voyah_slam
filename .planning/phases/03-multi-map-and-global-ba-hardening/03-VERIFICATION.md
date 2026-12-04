---
phase: 03-multi-map-and-global-ba-hardening
verified: 2026-12-04T10:00:00Z
status: passed
score: 4/4 must-haves verified (criterion 3 is moot by roadmap; criterion 2 carried as PASSED (override))
covered_files:
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-01-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-01-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-02-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-02-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-03-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-03-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-04-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-04-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-05-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-05-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-06-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-06-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-07-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-07-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-08-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-08-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-09-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-09-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-10-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-10-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-11-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-11-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-12-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-12-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-13-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-13-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-14-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-14-SUMMARY.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-15-PLAN.md"
  - ".planning/phases/03-multi-map-and-global-ba-hardening/03-15-SUMMARY.md"
  - "libs/algs/src/optimization/bundle_adjustment.cpp"
  - "libs/slam/include/voyahslam/global_ba/global_ba.h"
  - "libs/slam/include/voyahslam/mapping/mapper.h"
  - "libs/slam/src/global_ba/global_bundle_adjuster.cpp"
  - "libs/slam/src/mapping/mapper.cpp"
  - "libs/slam/src/tracking/relocalizer.cpp"
  - "libs/slam/src/tracking/tracker.cpp"
  - "libs/slam/tests/integration/slam_test.cpp"
covered_digest: "v3:sha256:893a3818cf6c9770ecee20602340b84e37f2c56551c4fee668560ef1337779fa"
behavior_unverified: 0
overrides_applied: 2
overrides:
  - must_have: "Stereo corridor1 peak RSS with loop closing and global BA is re-measured and the extra memory is reduced or bounded by a stated budget"
    reason: "User decision 2026-12-03: no memory budget is needed now. Memory is re-measured and logged (RSS), not reduced; 'bounded' is the Atlas cap max_old_maps = 4 (plus keep_lost_maps off by default). Reductions R1-R3 deferred to Phase 5."
    accepted_by: "user (2026-12-03)"
    accepted_at: "2026-12-03T00:00:00Z"
  - must_have: "Regression guard: stereo ATE on TUM-VI corridor no worse than the recorded baseline (0.1336 m)"
    reason: "Bar missed in 3 of 5 acceptance runs; accepted by the user as run-to-run spread of stereo (TODO 'Stereo accuracy'), no change of the bar, not claimed as met."
    accepted_by: "user (2026-12-03)"
    accepted_at: "2026-12-03T00:00:00Z"
---

# Phase 3: Multi-Map and Global BA Hardening Verification Report

**Phase Goal:** With false positives rejected, the global BA and Atlas stack is bounded in time and memory, and a Tracker that is lost can relocalize into an older map instead of only the active one.
**Verified:** 2026-12-04
**Status:** passed
**Re-verification:** No, initial verification

## Goal Achievement

### Observable Truths

| # | Truth (ROADMAP success criterion) | Status | Evidence |
|---|-----------------------------------|--------|----------|
| 1 | A global BA run is bounded by a cap or time budget; stereo corridor1 runs no longer take up to 85 s; `Slam::Stop()` no longer waits 6-8 s | VERIFIED | `GlobalBaOptions::time_budget_s = 30.0` (`libs/slam/include/voyahslam/global_ba/global_ba.h:41`); the constructor rejects NaN, zero and negative (`global_bundle_adjuster.h:113`); `Run()` passes `budget_exhausted = elapsed_s() >= time_budget_s` (`global_bundle_adjuster.cpp:160`); `bundle_adjustment.cpp` cuts an LM iteration in progress through g2o's force-stop flag (`setForceStopFlag`, line 448) and `abort_poll_edges`. Measured on corridor1 (DESIGN, 22 acceptance runs, plan 03-14): longest global BA 30.5-32.2 s mono, 32.7-35.3 s stereo (bound 39 s) against up to 85 s; `Stop()` 1.1-172.5 ms in 9 of 10 loop-closing runs and 2.9 s in the tenth, against 6-8 s. Unit tests for the budget, the abort and the stop precedence are in the 943-test `check` run (just re-run: 943/943 passed). |
| 2 | Stereo corridor1 peak RSS re-measured; the extra memory is reduced or bounded by a stated budget | PASSED (override) | Re-measured (plan 03-05 M3 split; peak RSS with loop closing 2.18-2.29 GB mono and 2.84-2.99 GB stereo against 0.94-0.97 GB and 1.47-1.48 GB without; DESIGN "Memory split with loop closing"). Marks are logged through `CurrentMemoryUsage()` (RSS, peak RSS). Not reduced, no byte budget: user decision, see overrides. The stated bound is `AtlasOptions::max_old_maps = 4` (`mapper.h:134`, enforced with and without loop closing, base map protected, tests in `mapper_test.cpp`). Override: user decision 2026-12-03, "maybe the memory budget is not needed at all". |
| 3 | A dropped `GlobalBAFinished` is retried | VERIFIED (moot) | Struck through in the ROADMAP: Phase 1 D-25 publishes it unbounded, so it is never dropped. Nothing to verify in Phase 3. |
| 4 | After a blackout, a Tracker lost in the active map relocalizes into an inactive Atlas map in a synthetic scenario; the corridor1 `--drop_frames` smoke is unchanged otherwise | VERIFIED | `SlamTest.MonoRelocalizesIntoInactiveMap` and `SlamTest.StereoRelocalizesIntoInactiveMap` (`slam_test.cpp:1946`, `:1965`) run the real Slam stack (Tracker, Mapper, no LoopCloser) and assert: exactly one `RelocalizedInMap`-driven reactivation request from map 2 for map 1, one reactivation, no merge, map 1 active at the end, first frame after the blackout tracked in map 1 at stage Relocalization, every later frame in map 1, max centre error bounded (0.1454 m mono, 0.0148 m stereo, times 1.5). I ran both in this verification: 2 of 2 passed (17.8 s). Wiring read: `Tracker` publishes `RelocalizedInMap` (`tracker.cpp:593,713`), `Mapper::OnRelocalizedInMap` / `CanReactivate` (`mapper.cpp:139,254-268`) reactivate in one `MapTransaction`; multi-map `Relocalize` with a global candidate cut (`relocalizer.cpp`, `max_candidates = 16`); scale-distance gate in `SearchFromFrame`. Corridor1 smoke unchanged: one true merge per run, one map at the end, every finished global BA merged (plan 03-14, 22 runs). |

**Score:** 4/4 truths verified (one by override, one moot). 0 present-but-behavior-unverified: the state-transition and cleanup invariants of the Tracker/Mapper protocol have named tests (for example `TrackerAtlasTest.LostTrackerReannouncesLossAfterLateReactivation`, `MapperReactivationTest.RejectedRequestKeepsQueuedFrameTrackedOfActiveMap`, `MapperReactivationTest.ReannouncedLossAfterLateReactivationRestartsInitialization`), all inside the passing `check` run.

### Requirements Coverage

| Requirement | Source Plans | Description | Status | Evidence |
|-------------|--------------|-------------|--------|----------|
| GBA-01 | 03-01 to 03-06, 03-14, 03-15 | Global BA bounded and cheap enough to leave on; memory re-measured; budgets specced | SATISFIED | Time budget 30 s (user pick, D-03), measured bound 35.3 s, `Stop()` at most 2.9 s. Memory re-measured, not reduced by user decision (override on criterion 2). |
| ATLAS-01 | 03-07 to 03-14 | A lost Tracker relocalizes into an inactive Atlas map; MLPnP option, candidate cap, scale-distance gate | SATISFIED | Synthetic Slam-level tests pass; `max_candidates` 16, scale-distance gate, MLPnP opt-in (`PnpSolver::Mlpnp`, P3P default after the M6 comparison). |

No orphaned requirements: REQUIREMENTS.md maps only GBA-01 and ATLAS-01 to Phase 3, both claimed by the plans.

### Key Link Verification

| From | To | Via | Status |
|------|----|-----|--------|
| `GlobalBundleAdjuster::Run` | `RunGlobalBa` / `BundleAdjust` | `GlobalBaCallbacks{budget_exhausted, on_iteration}`, clock started at the top of `Run()` | WIRED |
| `BundleAdjust` | g2o `setForceStopFlag` | `AbortToken` / `IterationCheck`, flag polled every `abort_poll_edges` (1024) edges | WIRED |
| `Tracker` | `Mapper` | `RelocalizedInMap` event, answered by a reactivation `MapTransaction` | WIRED |
| `Slam` apps | library options | `--gba_time_budget`, `--keep_lost_maps`, `--max_old_maps`, `--reloc_max_candidates`, `--pnp_solver` flow into `GlobalBaOptions` / `AtlasOptions` / `RelocalizationOptions` (`monocular_full_slam.cpp:71-80`, `binocular_full_slam.cpp:75-84`) | WIRED |

### Behavioral Spot-Checks

| Behavior | Command | Result | Status |
|----------|---------|--------|--------|
| All unit tests (943) incl. budget, abort, atlas cap, reactivation, tracker handshake | `cmake --build cmake-build-debug/build/Debug --target check` | 943/943 passed | PASS |
| Relocalization into an inactive map, Slam level | `voyah_integration_tests --gtest_filter='SlamTest.*RelocalizesIntoInactiveMap'` | 2/2 passed | PASS |
| Full suite after review fixes (reported by the orchestrator and `03-REVIEW-FIX.md`, not re-run here) | `check_all` | 987/987 | accepted as stated |

### Anti-Patterns Found

Scan of files changed since `master` under `libs/`, `examples/`, `tools/` for `TBD|FIXME|XXX`: none. Review (`03-REVIEW.md`): 1 critical (CR-01), 1 warning, 4 info; all 6 fixed in commits 760f5f0..9c44d13 with regression tests (CR-01 and IN-01 tests shown to fail without the fix per `03-REVIEW-FIX.md`).

### Accepted Scope Notes (recorded, not gaps)

- Memory: not reduced and no byte budget (user decision 2026-12-03); with loop closing peak RSS is about 2.3x (mono) and 2x (stereo) of a run without it; old maps of corridor1 size cost about 1.45 GB (mono) / 1.73 GB (stereo) each, so `max_old_maps = 4` is a count bound, not a byte bound. Reductions R1-R3 deferred to Phase 5.
- Stereo ATE bar 0.1336 m missed in 3 of 5 acceptance runs: accepted as run-to-run spread (TODO "Stereo accuracy").
- About half of the 1.5 s corridor1 blackouts are not recovered: TODO item.
- Rejoin into an older map was not shown on corridor1 (0 reactivations in 8 runs: the Tracker correctly relocalized into the active map); the older-map path is covered by the synthetic Slam tests and the Tracker/Mapper unit tests.
- Old-map relocalization is opt-in (`keep_lost_maps` default false; loop closing also off by default), documented in DESIGN decisions log row 2026-12-03 (0.11.0). The phase goal says "can relocalize", which holds when enabled.
- `03-VALIDATION.md` frontmatter still says `status: draft` / `nyquist_compliant: false` (never updated by validate-phase). Bookkeeping only, no code effect.

### Human Verification Required

None blocking. Optional: `03-REVIEW-FIX.md` marks CR-01's fix (a Lost Tracker that adopts a map through a late reactivation re-announces a final `TrackingLost`) as "a human should confirm the semantics". It is covered by three regression tests and is consistent with the existing `FollowMerge` pattern; treat it as a review note for the merge, not a gate.

### Gaps Summary

No gaps. Time and count bounds are implemented, wired, measured on real data and tested; relocalization into an inactive map works end to end in the synthetic Slam scenarios and passes here. The deviations (no memory budget, stereo ATE spread) are explicit user decisions carried as overrides.

---

_Verified: 2026-12-04_
_Verifier: Claude (gsd-verifier)_
