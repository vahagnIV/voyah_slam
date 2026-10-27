---
phase: 01-api-ownership-and-lifetime-contracts
verified: 2026-10-27T18:00:00Z
status: passed
score: 7/7 must-haves verified
covered_files:
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-01-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-01-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-02-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-02-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-03-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-03-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-04-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-04-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-05-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-05-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-06-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-06-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-07-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-07-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-08-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-08-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-09-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-09-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-10-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-10-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-11-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-11-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-12-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-12-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-13-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-13-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-14-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-14-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-15-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-15-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-16-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-16-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-17-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-17-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-18-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-18-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-19-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-19-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-20-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-20-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-21-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-21-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-22-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-22-SUMMARY.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-23-PLAN.md
  - .planning/phases/01-api-ownership-and-lifetime-contracts/01-23-SUMMARY.md
  - CMakeLists.txt
  - conanfile.py
  - examples/full_slam/binocular_full_slam.cpp
  - examples/full_slam/monocular_full_slam.cpp
  - libs/algs/src/features/orb/image_pyramid.cpp
  - libs/algs/src/features/orb_feature_extractor.cpp
  - libs/algs/tests/features/feature_extractor_levels_test.cpp
  - libs/common/include/voyahslam/features/orb/image_pyramid.h
  - libs/common/include/voyahslam/features/orb_feature_extractor.h
  - libs/common/include/voyahslam/images/image.h
  - libs/common/tests/images/image_test.cpp
  - libs/events/include/voyahslam/events/event_node.h
  - libs/events/include/voyahslam/events/worker_thread.h
  - libs/events/src/events/worker_thread.cpp
  - libs/events/tests/events/lifecycle_test.cpp
  - libs/events/tests/events/probe_event.h
  - libs/slam/include/voyahslam/global_ba/global_bundle_adjuster.h
  - libs/slam/include/voyahslam/loop_closing/loop_closer.h
  - libs/slam/include/voyahslam/mapping/mapper.h
  - libs/slam/include/voyahslam/tracking/relocalizer.h
  - libs/slam/include/voyahslam/tracking/tracker.h
  - libs/slam/src/global_ba/global_bundle_adjuster.cpp
  - libs/slam/src/loop_closing/loop_closer.cpp
  - libs/slam/src/mapping/map_follower.cpp
  - libs/slam/src/mapping/mapper.cpp
  - libs/slam/src/slam/slam.cpp
  - libs/slam/src/tracking/tracker.cpp
  - libs/slam/tests/features/projection_matcher_test.cpp
  - libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp
  - libs/slam/tests/integration/slam_test.cpp
  - libs/slam/tests/loop_closing/loop_closer_test.cpp
  - libs/slam/tests/mapping/mapper_test.cpp
  - libs/slam/tests/test_access.h
  - libs/slam/tests/thread_affinity_test.cpp
  - libs/slam/tests/tracking/tracker_test.cpp
  - libs/slam/tests/tracking/tracker_test_fixture.h
covered_digest: "v3:sha256:42e762957911e1aeabb1b8b46ab9c19b1783b3fc5c7f0b61a2eba49834b763c5"
behavior_unverified: 0
overrides_applied: 0
re_verification:
  previous_status: gaps_found
  previous_score: 6/7
  gaps_closed:
    - "Gap 1: Stop() on a component's own worker thread throws UsageError in every RunState (WR-01 deadlock under a concurrent Stop())"
    - "Gap 2: ProcessPending() of Tracker, Mapper, LoopCloser and GlobalBundleAdjuster is private (IN-07)"
  gaps_remaining: []
  regressions: []
gaps: []
deferred: []
advisory:
  - finding: "WR-07: OrbFeatureExtractor accepts more than 255 levels; levels are stored as uint8_t downstream, so levels 256 and up wrap onto levels 0..43, and a huge level count escapes as std::length_error / std::bad_alloc instead of std::invalid_argument."
    category: other
    reason: "Configuration validation (an argument range), not declaration order, destruction order, lifetime or wrong-thread use. Needs a caller who passes a level count above 255 (the defaults are 8) together with an image of about 1300 px or more. Outside the Phase 1 goal and OWN-05 (concurrency), the same classification as CR-01. Not in docs/TODO.md yet. Recommend one line in ValidatedScaleFactor plus a test, or record it in TODO."
    evidence_status: "read (01-REVIEW.md re-review and orb_feature_extractor.cpp:300-312), not executed"
  - finding: "WR-08: Image::operator[] builds views through the private constructor without the bounds check, so an out-of-range index yields a view that aliases memory outside the buffer."
    category: other
    reason: "An indexing bug in the caller, not an ownership or lifetime defect: the view still shares the parent's buffer by shared_ptr. OWN-07's acceptance (view-correct Convert/operator*/operator*=, non-const Set, documented aliasing, default init) is met, and the view constructor and CopyTo are now checked in every build. At/Set stay unchecked by design (DESIGN row 2026-10-21). Note the header says operator[] is deliberately unchecked, so this is a stated trade-off, not an omission. Not in docs/TODO.md yet (the existing operator[] TODO item is about shape-dependent semantics). Recommend a one-compare check or record in TODO."
    evidence_status: "read (image.h:82-90), not executed"
  - finding: "A component thread that calls Stop() on a different component is not refused; two callbacks that stop each other's component can deadlock."
    category: other
    reason: "Recorded as an open item in docs/TODO.md and DESIGN section 4, and in the message to the voyah_jni session; Slam::Stop() refuses every component thread. It needs two callbacks on two component threads stopping each other at the same moment, which the documented rule (do not stop components from callbacks) forbids. Not the own-thread case that Gap 1 named, and not reproduced."
    evidence_status: "read, TODO item; not reproduced"
  - finding: "WR-02..WR-05 (worker loop has no try/catch; MapFollower thread ownership assert-only; connect-versus-Start check-then-act; Slam rollback with a throwing Stop())."
    category: other
    reason: "Unchanged from the first verification: each is pre-existing, accepted by explicit requirement wording (WR-03), or needs a failure or interleaving normal operation does not produce. All four are tracked in docs/TODO.md (lines 1076-1090). Not goal gaps."
    evidence_status: "read; carried forward"
  - finding: "IN-08: LifecycleTest.StopFromWorkerThreadWhileAnotherThreadStopsThrows ignores the result of its 10 s wait for Stopping, so on an extremely loaded machine it can pass without taking the Stopping path."
    category: other
    reason: "Vacuous only under a 10 s stall, never flaky-failing. 200 repeats on this machine all passed, and the test hangs into the watchdog on the old code. Recommend storing the WaitFor result in an atomic and asserting it."
    evidence_status: "read; 200 repeats green"
---

# Phase 1: API Ownership and Lifetime Contracts Verification Report

**Phase Goal:** A library consumer whose objects die in any order (the Java/JNI binding in `../voyah_jni`, or any C++ app) cannot crash the library through declaration order, destruction order or calls from the wrong thread: every type owns or shares what it points to after a call returns, and every required ordering is removed or enforced by an assert or an error.
**Verified:** 2026-10-27 (master `cd059e2` source state, docs commit `1701538`; 0.9.2 merge `a975ee7`)
**Status:** passed
**Re-verification:** Yes, after gap closure (previous status `gaps_found`, 6/7)

## Goal Achievement

Both gaps from the 2026-10-15 report are closed in code, and I re-ran the tests that prove it. Gap 1 (an own-thread `Stop()` that deadlocked while another thread was inside `Stop()`) is fixed in `EventNode::StopWith`, which now asks an own-thread predicate before it reads the state. Gap 2 (public `ProcessPending()`) is fixed by making it private behind the `*TestAccess` friends, with a compile-time guard. The other five success criteria were checked again for regressions and hold. The two new review warnings (WR-07, WR-08) are argument and index validation. I classified them as advisory, the same way CR-01 and CR-02 were classified last time, and they are recorded below with a recommendation.

### Observable Truths

| #   | Truth | Status | Evidence |
| --- | ----- | ------ | -------- |
| SC1 | An event, `Listener` or `AsyncObserver` that outlives its producer stays valid and is freed once; events are `shared_ptr<const T>`; pools, `global_ba_` invariant and `StopAll` gone | VERIFIED | Unchanged since the first report (no commit touches `event_types.h`, `observable.h`, `inbox_core.h`). `voyah_events_tests` 83/83 pass, including `EventLifetimeTest.*` and `AllOrders/DestructionOrderTest.AnyOrderIsSafe/*` (24 orders). `SlamTest.EventsOutliveSlam` passes. 01-23 gate: removed-symbol grep empty. |
| SC2 | Observer destroyed before its producer is never notified; connect/disconnect while running throws; examples do not depend on viewer/TrajectoryWriter declaration order | VERIFIED (accepted residual unchanged) | `SubscriptionTest.*`, `SlamTest.ObserverDestroyedWhileSlamRunsIsSafe`, `AddObserverWhileRunningThrows` pass. The residual from the first report stands: a `Subscription` destroyed while its producer runs logs and terminates (user decisions D-07/D-23), so the examples declare `subscriptions` before `slam`; since 0.9.2 the `MapFollower` is declared before both (SECURITY T-01-05). Enforced, loud and documented. |
| SC3 | "Mapper thread only"/"never while running" accessors cannot be reached from an app thread while running; apps have a supported way to read the map | VERIFIED (previous minor gap closed) | `ProcessPending()` is now in the `private:` section of all four components: `tracker.h:210-217`, `mapper.h:256-262`, `loop_closer.h:114-122`, `global_bundle_adjuster.h:96-104`, each with `friend struct <X>TestAccess`. `thread_affinity_test.cpp:78-87` adds a `HasProcessPending` concept and four `static_assert(!HasProcessPending<...>)`, so the test binary does not build if one becomes public again (it built). `git grep '\.ProcessPending()'` outside `test_access.h` finds nothing. `ThreadAffinityTest.*`, `MapFollowerTest.*`: 11/11 pass. Both examples now call `follower.Update()` each frame (`binocular_full_slam.cpp:113`, `monocular_full_slam.cpp:104`) and print the count applied after `Stop()`. |
| SC4 | Invalid lifecycle transitions (`AddObserver` while running, `Start` twice, `Start` after `Stop`, `Track()` after `Stop()`) throw `UsageError`; `Track()` before `Start()` queues; Stopped terminal and documented | VERIFIED | `LifecycleTest.*` 14/14 pass; `SlamTest.Lifecycle*`, `TrackerTest.TrackBeforeStartQueues`, `TrackAfterStopThrows` pass. |
| SC4b | (01-12 must-have, T-01-21) `Stop()` on a component's own worker thread throws `UsageError` instead of self-joining, in every state | VERIFIED (previous FAILED) | `event_node.h:103-105`: `StopWith(stop_worker, on_worker_thread)` evaluates `on_worker_thread()` as its first statement and throws `UsageError` before `observable_.state()` is read, so Starting and Stopping no longer reach `WaitWhileState`. It is the only `StopWith` definition (no one-argument overload). All four components pass `[this]{ return worker_.OnWorkerThread(); }` (`tracker.cpp:65`, `mapper.cpp:62`, `loop_closer.cpp:39`, `global_bundle_adjuster.cpp:41`). `WorkerThread::OnWorkerThread()` reads an atomic id the worker stores as its first action and clears on exit, so only the worker can see its own id and a refused call mutates nothing. For GlobalBA the refusal happens before the lambda, so `stop_requested_` is untouched. The exact failing scenario is now a test: `LifecycleTest.StopFromWorkerThreadWhileAnotherThreadStopsThrows` (worker parks until `run_state()==Stopping`, then calls `Stop()`; main `Stop()` runs under a watchdog that `_Exit(1)`s on a hang) passes, ended `Stopped` and joined; `StopFromWorkerThreadWhileStartingThrows` passes; `SlamTest.LifecycleComponentStopOnItsThreadWhileSlamStopsThrows` passes. I repeated the two `LifecycleTest.StopFromWorker*` tests 200 times against the rebuilt `libvoyah_events.a`: 200 of 200 runs passed, no DEADLOCK line. The fixture is the same shape as my first-report repro program (worker waits for Stopping, then calls Stop()), which exited 42 on the 0.9.0 code. |
| SC5 | Two threads may call `DetectAndExtract` concurrently; `Logger::Initialize` re-targets earlier loggers; default `Image` empty; view ops honour `offset_`/`stride_` | VERIFIED | `OrbExtractorWorkspaceTest.*` 5/5, `LoggerTest.*` 6/6, `ImageTest.*` 18/18 pass (up from 14: `ViewOutsideParentThrows`, `ViewsInsideTheBoundsAreAccepted`, `ViewOfAnEmptyImage`, `CopyToSizeMismatchThrows`). `OrbExtractorGoldenTest.Corridor1OutputUnchanged` (in `voyah_algs_dataset_tests`) ran and passed, so the 0.9.2 level-size helper did not change the extractor output. The two review defects that touched this criterion are fixed: `Image` view constructor and `CopyTo` throw in every build (CR-02), `OrbFeatureExtractor` constructor and `DetectAndExtract` throw `std::invalid_argument` below 66 px per level and for `levels == 0` or a bad scale (CR-01); `OrbInputTest.*` 4/4 pass. |
| SC6 | Each item has a DESIGN decisions-log entry; `check_all` green; TSan clean; Conan packages recreated with a version the voyah_jni session is told about | VERIFIED | I ran `check_all` in the Debug tree: `ctest -L 'unit\|integration'` reports "100% tests passed, 0 tests failed out of 865"; the 866th, `VocabularyEquivalenceTest`, is skipped (ORBvoc absent), matching the 01-23 gate. `CMakeLists.txt` and `conanfile.py` carry 0.9.2. 01-23 SUMMARY records the TSan, ASan, golden, example and three `conan create` gates plus the voyah_jni message; I did not re-run TSan, ASan or Conan (the gate logs were lost with the scratchpad, see 01-23 SUMMARY). 01-SECURITY.md is 44/44 closed. |

**Score:** 7/7 truths verified (6 roadmap criteria plus the 01-12 own-thread must-have; 0 present-but-behavior-unverified)

### Behavior-dependent truths

SC4b is a cancellation/ordering invariant. It is VERIFIED on behavior, not on presence: the concurrent test above fails (hangs into the watchdog) on the old code and passes now, 200 of 200 repeats. SC2's destruction orders are likewise exercised by the 24-permutation test.

### Required Artifacts

| Artifact | Expected | Status | Details |
| -------- | -------- | ------ | ------- |
| `libs/events/include/voyahslam/events/event_node.h` | `StopWith` with an own-thread predicate | VERIFIED | lines 103-105; required second argument, no overload without it |
| `libs/events/tests/events/lifecycle_test.cpp` | concurrent and Starting own-thread tests | VERIFIED | lines 266 and 279; both pass |
| `libs/slam/tests/integration/slam_test.cpp` | Slam-level own-thread test | VERIFIED | `LifecycleComponentStopOnItsThreadWhileSlamStopsThrows` passes |
| `libs/slam/tests/test_access.h` | `ProcessPending` wrappers in the four `*TestAccess` structs | VERIFIED | lines 38, 171, 198, 239 |
| `libs/slam/tests/thread_affinity_test.cpp` | compile-time guard | VERIFIED | lines 78-87 |
| `libs/common/include/voyahslam/images/image.h` | checked view constructor and `CopyTo` | VERIFIED | `CheckedViewOffset`, `std::out_of_range`; `ImageTest.*` 18/18 |
| `libs/algs/src/features/orb_feature_extractor.cpp` | constructor and image-size validation | VERIFIED | lines 292-331 and call at the top of `DetectAndExtract`; `OrbInputTest.*` 4/4 |
| `examples/full_slam/*_full_slam.cpp` | follower drained per frame | VERIFIED | `follower.Update()` in the frame loop and after `Stop()` |

### Key Link Verification

| From | To | Via | Status | Details |
| ---- | -- | --- | ------ | ------- |
| `tracker.cpp`, `mapper.cpp`, `loop_closer.cpp`, `global_bundle_adjuster.cpp` | `event_node.h` | `StopWith(..., [this]{ return worker_.OnWorkerThread(); })` | WIRED | grep shows all four call sites |
| `test_access.h` | the four component headers | `friend struct *TestAccess` reaches private `ProcessPending` | WIRED | tests compile and pass through the wrappers |
| `orb_feature_extractor.cpp` | `orb/image_pyramid.cpp` | one shared `LevelSize` helper | WIRED | the size check and `Initialize` cannot disagree; golden test unchanged |
| `image_pyramid.cpp` | `image.h` | `CopyTo` (size-checked) | WIRED | |
| `CMakeLists.txt` | `conanfile.py` | version 0.9.2 on both | WIRED | |

### Data-Flow Trace (Level 4)

Not applicable to the 0.9.2 diff: it adds argument checks, an access restriction and a lifecycle guard, with no new rendered or derived data. The example apps' map-follower count comes from `MapFollower::Update()`'s return value and `num_transactions_applied()`.

### Behavioral Spot-Checks

| Behavior | Command | Result | Status |
| -------- | ------- | ------ | ------ |
| Events layer incl. 24 destruction orders | `voyah_events_tests` | 83 passed | PASS |
| Lifecycle, own-thread Stop in every state | `voyah_events_tests --gtest_filter='LifecycleTest.*'` | 14 passed | PASS |
| Own-thread Stop under concurrent Stop, repeated | `--gtest_filter='LifecycleTest.StopFromWorker*' --gtest_repeat=200` | 200 of 200 passed, no DEADLOCK | PASS |
| Image and Logger | `voyah_common_tests --gtest_filter='ImageTest.*:LoggerTest.*'` | 24 passed (18 image, 6 logger) | PASS |
| ORB input validation and concurrent extraction | `voyah_algs_tests` filter `OrbInputTest.*:OrbExtractorWorkspaceTest.*` | 9 passed | PASS |
| Extractor output unchanged | `voyah_algs_dataset_tests --gtest_filter='OrbExtractorGoldenTest.*'` | 1 passed (ran, not skipped) | PASS |
| Thread affinity, follower, tracker queueing | `voyah_slam_tests` filter `ThreadAffinityTest.*:MapFollowerTest.*:TrackerTest.TrackBeforeStartQueues:TrackerTest.TrackAfterStopThrows` | 11 passed | PASS |
| Slam-level lifetime and lifecycle | `voyah_integration_tests` filter `SlamTest.Lifecycle*:EventsOutliveSlam:ObserverDestroyedWhileSlamRunsIsSafe:AddObserverWhileRunningThrows:MapFollowerMirrorsMapper:StuckObserver*` | 14 passed | PASS |
| Whole suite | `cmake --build cmake-build-debug/build/Debug --target check_all` and `ctest -L 'unit\|integration'` | 865 of 865 run passed, 1 skipped (vocabulary), 866 total | PASS |

The Debug targets were rebuilt from the current sources before the runs.

### Probe Execution

Step 7c: SKIPPED. No `scripts/*/tests/probe-*.sh` exists and no plan declares a probe.

### Requirements Coverage

| Requirement | Source Plan(s) | Description | Status | Evidence |
| ----------- | -------------- | ----------- | ------ | -------- |
| OWN-01 | 01-01..01-07, 01-23 | shared_ptr events, pools, `global_ba_` invariant and `StopAll` removed | SATISFIED | SC1 |
| OWN-02 | 01-01..01-07, 01-23 | RAII `Subscription`, loud failure on connect/disconnect while running | SATISFIED | SC2 |
| OWN-03 | 01-08..01-11, 01-21, 01-23 | Thread-affine accessors enforced; supported map read path | SATISFIED | SC3; the `ProcessPending()` residual is closed |
| OWN-04 | 01-12..01-14, 01-21, 01-23 | Lifecycle state machine, errors on invalid transitions, restart decided | SATISFIED | SC4 and SC4b; the own-thread refusal now holds in every state |
| OWN-05 | 01-15, 01-22, 01-23 | `DetectAndExtract` concurrency-safe via caller workspace | SATISFIED | SC5 (plus input validation from 01-22) |
| OWN-06 | 01-16..01-17, 01-23 | Logger re-targets earlier loggers, sinks protected | SATISFIED | SC5 |
| OWN-07 | 01-18..01-20, 01-22, 01-23 | `Image` default init, view-correct ops, non-const `Set`, aliasing documented | SATISFIED | SC5; views now also bounds-checked |

All seven IDs appear in the plan frontmatter (01-21 declares OWN-03 and OWN-04; 01-22 declares OWN-05 and OWN-07; 01-23 declares all seven) and in REQUIREMENTS.md lines 16-22, all marked `[x]` and "Complete" in the traceability table (lines 85-91). No orphaned requirements: the table maps exactly OWN-01..OWN-07 to Phase 1.

### Anti-Patterns Found

| File | Line | Pattern | Severity | Impact |
| ---- | ---- | ------- | -------- | ------ |
| `libs/algs/src/features/orb_feature_extractor.cpp` | 300-312 | no upper bound on `levels` (uint8_t downstream) | Warning, out of phase scope | advisory WR-07 |
| `libs/common/include/voyahslam/images/image.h` | 82-90 | `operator[]` builds views without a bounds check | Warning, out of phase scope | advisory WR-08 |

A scan of the files changed since the first verification (the list in `covered_files`) found no `TBD`, `FIXME` or `XXX` marker and no stub or placeholder in the new code. The 2026-10-15 anti-patterns are resolved: `event_node.h` (own-thread check), `tracker.h`/`mapper.h` (public driver), the example follower inbox (WR-06), CR-01 and CR-02.

### Human Verification Required

None new. The validation strategy's manual-only items G1..G8 were accepted by the user on 2026-10-15; G1 (removed-symbol grep), G3/G4 (binocular run, golden test) and G8 (voyah_jni message, updated for 0.9.2) are covered by the evidence above and the 01-23 record. G5 (lock-freedom read) and G6 (aliasing documentation) remain reviewer-judgement items already accepted as manual-only. The TSan, ASan and Conan gates of 01-23 were not re-run by this verification; they are recorded in 01-23 SUMMARY and 01-SECURITY.md, and the 0.9.2 source has not changed since the gate head (the commits after `a975ee7` are docs only).

### Gaps Summary

No gaps. Both previous gaps are closed with code and test evidence, and no regression was found in the five criteria that passed before.

Decision on the two new review warnings: **WR-07** (more than 255 ORB levels wrap a `uint8_t`) and **WR-08** (`Image::operator[]` unchecked) are advisory, not gaps. The goal is about declaration order, destruction order, wrong-thread calls and ownership after a call returns. WR-07 is a configuration range check and needs a non-default level count above 255 plus a very large image; WR-08 is an out-of-range index by the caller into a view that still shares its parent's buffer, and the header documents `operator[]` as an unchecked per-pixel path next to `At` and `Set`. Both are real hardening items for a JNI caller, so I recommend recording them in `docs/TODO.md` (neither is there yet) or adding them to the next gap-closure release; deferring them does not contradict the stated goal. If you read the goal as "no input of any kind can crash the library", promote both to gaps. The open item "a component thread stopping another component can deadlock" is tracked in `docs/TODO.md` and DESIGN section 4, is not the case Gap 1 named, and is also advisory.

---

_Verified: 2026-10-27_
_Verifier: Claude (gsd-verifier)_
