---
phase: "3"
slug: "multi-map-and-global-ba-hardening"
# status lifecycle: draft (seeded by plan-phase) → validated (set by validate-phase §6)
status: draft
nyquist_compliant: false
wave_0_complete: false
created: "2026-11-06"
---

# Phase 3 — Validation Strategy

> Per-phase validation contract for feedback sampling during execution.
> Source: `03-RESEARCH.md` § Validation Architecture.

---

## Test Infrastructure

| Property | Value |
|----------|-------|
| **Framework** | GoogleTest via `gtest_discover_tests` + `ctest`; labels `unit`, `integration`, `vocabulary` |
| **Config file** | `cmake/VoyahTests.cmake`; `libs/<lib>/tests/CMakeLists.txt` |
| **Quick run command** | `cmake --build cmake-build-debug/build/Debug --target check` |
| **Full suite command** | `cmake --build cmake-build-debug/build/Debug --target check_all` |
| **Estimated runtime** | ~10 s quick (plus build), ~140 s full |

---

## Sampling Rate

- **After every task commit:** the touched test binary with `--gtest_filter`, then `--target check`
- **After every plan wave:** `--target check_all`
- **After every GlobalBA, Mapper-lifecycle or Tracker-protocol change:** TSan in `cmake-build-tsan` (0 `WARNING: ThreadSanitizer`)
- **Before `/gsd-verify-work`:** full suite green, manual gates M1–M7 recorded in `docs/DESIGN.md`
- **Max feedback latency:** 140 seconds

---

## Per-Task Verification Map

Filled by the planner per task; the requirement-to-test map it draws from:

| Requirement | Behavior | Test Type | Automated Command | File Exists | Status |
|-------------|----------|-----------|-------------------|-------------|--------|
| GBA-01 | `BundleAdjust` budget predicate: k iterations, `budget_reached`, not `interrupted`, at least one iteration | unit | `voyah_algs_tests --gtest_filter='BundleAdjust*Budget*'` | extend `bundle_adjustment_test.cpp` | ⬜ pending |
| GBA-01 | `should_stop` wins over the budget | unit | same filter | extend | ⬜ pending |
| GBA-01 | In-iteration abort restores last finished iteration | unit | `voyah_algs_tests --gtest_filter='BundleAdjust*Abort*'` | ❌ W0 | ⬜ pending |
| GBA-01 | `RunGlobalBa` returns a solution on budget stop, nullopt on stop request | unit | `voyah_slam_tests --gtest_filter='GlobalBaProblemTest.*Budget*'` | extend `global_ba_test.cpp` | ⬜ pending |
| GBA-01 | Budget-reached result published as normal `GlobalBAFinished`, counted apart; Mapper merges it | unit | `voyah_slam_tests --gtest_filter='GlobalBundleAdjusterTest.*Budget*:MapperGlobalBa*'` | extend | ⬜ pending |
| GBA-01 | `Stop()` during a run returns promptly, publishes nothing | unit | `voyah_slam_tests --gtest_filter='GlobalBundleAdjusterTest.Stop*'` | ✅ | ⬜ pending |
| GBA-01 | `GlobalBaOptions` defaults pinned | unit | `voyah_slam_tests --gtest_filter='*GlobalBaOptions*'` | ❌ W0 | ⬜ pending |
| ATLAS-01 | Scale-distance gate in `SearchFromFrame` | unit | `voyah_slam_tests --gtest_filter='SearchFromFrameTest.*'` | extend `projection_matcher_test.cpp` | ⬜ pending |
| ATLAS-01 | Multi-replica `Relocalize`: winner's `map_id`, global cut, `max_candidates` | unit | `voyah_slam_tests --gtest_filter='Relocalization*'` | extend `relocalization_test.cpp` | ⬜ pending |
| ATLAS-01 | Mapper old-map cap, base map, `keep_lost_maps` | unit | `voyah_slam_tests --gtest_filter='Mapper*Atlas*:Mapper*Cap*'` | extend `mapper_test.cpp` | ⬜ pending |
| ATLAS-01 | Mapper reactivation: stale request ignored, empty-part transaction, correct Frame slot | unit | `voyah_slam_tests --gtest_filter='Mapper*Reactivat*'` | ❌ W0 | ⬜ pending |
| ATLAS-01 | Tracker handshake: request, no attempts while awaiting, adopt B, timeout to Lost | unit | `voyah_slam_tests --gtest_filter='Tracker*Atlas*:Tracker*Reactivat*'` | extend `tracker_test.cpp` | ⬜ pending |
| ATLAS-01 | Synthetic criterion-4 scenario at Slam level | integration | `voyah_integration_tests --gtest_filter='SlamTest.*RelocalizesIntoInactiveMap*'` | ❌ W0 (second blackout in `RunSetup`) | ⬜ pending |
| ATLAS-01 | New event plain-data conventions and exhaustive no-op groups | unit | `voyah_events_tests`, `voyahviz_tests --gtest_filter='SceneStateTest.*'` | follow `LoopRejected` | ⬜ pending |

*Status: ⬜ pending · ✅ green · ❌ red · ⚠️ flaky*

---

## Wave 0 Requirements

- [ ] Per-iteration chi2/ms in `BaResult`, setup timers, heap/RSS marks, stop-latency log lines
- [ ] `slam_test.cpp` `RunSetup` support for two blackouts
- [ ] `MapperTestAccess` seam for reactivation and the cap
- [ ] Abort-by-exception spike result recorded before D-04/D-06 are implemented

---

## Manual-Only Verifications

These need the real corridor1 dataset and minutes of wall time, so they are release-gate steps run by hand with `tools/corridor1_runs.sh` under `${VOYAHSLAM_RUNS:-$HOME/data/voyahslam-runs}/phase3`, recorded in `docs/DESIGN.md`.

| Behavior | Requirement | Why Manual | Test Instructions |
|----------|-------------|------------|-------------------|
| M1 Budget data, user picks the default | GBA-01 | Only the real map has the right size and loop structure | 2 mono + 2 stereo full runs `--loop_closing`, no budget; tabulate chi2 vs time per iteration |
| M2 Stop latency | GBA-01 | A large-map stop can't be built in a unit test | stereo `--loop_closing --max-frames=<after a corrected loop>`; record stop ms against 6–8 s before |
| M3 Memory split, user sets the budget | GBA-01 | Needs real map sizes | baseline / `--loop_dry_run` / `--no_global_ba` / full, 2 each mode, plus heap marks |
| M4 Map loss and budget effect | GBA-01 | Full-dataset ATE | 3 mono + 3 stereo with chosen budget; ATE within Phase 2 bars, no stereo run near 85 s |
| M5 `--drop_frames` smoke unchanged | ATLAS-01 | Real blackout behaviour | `--drop_frames 1500:1700`, 2 mono + 2 stereo, with and without loop closing |
| M6 MLPnP study | ATLAS-01 | Comparison on real blackouts | success rate and ms per attempt for each solver |
| M7 TSan + release packaging | both | Separate build trees and conan profiles | TSan pass; `conan create` static/shared/android; binocular FrameTracked bar |

---

## Validation Sign-Off

- [ ] All tasks have `<automated>` verify or Wave 0 dependencies
- [ ] Sampling continuity: no 3 consecutive tasks without automated verify
- [ ] Wave 0 covers all MISSING references
- [ ] No watch-mode flags
- [ ] Feedback latency < 140s
- [ ] `nyquist_compliant: true` set in frontmatter

**Approval:** pending
