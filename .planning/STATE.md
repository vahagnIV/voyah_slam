---
gsd_state_version: "1.0"
current_phase: 3
current_phase_name: Multi-Map and Global BA Hardening
status: planning
stopped_at: Phase 02 complete, ready to plan Phase 3
last_updated: "2026-11-06T14:46:29.648Z"
last_activity: 2026-11-06
last_activity_desc: Phase 02 complete, transitioned to Phase 3
state_head: 4c788b758055db4c40f34f34533d6f81bc839585
progress:
  total_phases: 7
  completed_phases: 2
  total_plans: 36
  completed_plans: 36
  percent: 29
---

# Project State

## Project Reference

See: .planning/PROJECT.md (updated 2026-10-12)

**Core value:** ORB-SLAM3-class accuracy on real sequences (TUM-VI corridor, mono and stereo) delivered through a lock-free, replica-per-thread, event-only architecture.
**Current focus:** Phase 02 — Loop-Closing False-Positive Rejection

## Current Position

Phase: 3 — Multi-Map and Global BA Hardening
Plan: Not started
Status: Ready to plan
Last activity: 2026-11-06 — Phase 02 complete, transitioned to Phase 3

Progress: [███░░░░░░░] 29%

## Performance Metrics

**Velocity:**
- Total plans completed: 36
- Average duration: -
- Total execution time: 0.0 hours

**By Phase:**

| Phase | Plans | Total | Avg/Plan |
|-------|-------|-------|----------|
| 01 | 23 | - | - |
| 02 | 13 | - | - |

**Recent Trend:**
- Last 5 plans: -
- Trend: -

*Updated after each plan completion*
**Per-Plan Metrics:**

| Plan | Duration | Tasks | Files |
|------|----------|-------|-------|
| Phase 01 P01 | 6 min | 2 tasks | 20 files |
| Phase 01 P02 | 5 min | 3 tasks | 22 files |
| Phase 01 P03 | 7 min | 2 tasks | 5 files |
| Phase 01 P04 | 5 min | 2 tasks | 8 files |
| Phase 01 P05 | 13 min | 2 tasks | 10 files |
| Phase 01 P06 | 10 min | 2 tasks | 7 files |
| Phase 01 P07 | ~30min | 3 tasks | 0 files |
| Phase 01 P08 | 40 min | 2 tasks | 8 files |
| Phase 01 P09 | 15 min | 2 tasks | 13 files |
| Phase 01 P10 | 14 min | 2 tasks | 12 files |
| Phase 01 P11 | gates x2 + regression fix | 3 tasks | 0 files |
| Phase 01 P12 | 80 min | 2 tasks | 20 files |
| Phase 01 P13 | 25 min | 2 tasks | 8 files |
| Phase 01 P14 | gates x2 + option (a) change + merge | 3 tasks | 14 files |
| Phase 01 P15 | 35 min | 3 tasks | 15 files |
| Phase 01 P16 | gates + merge | 3 tasks | 0 files |
| Phase 01 P17 | 15 min | 3 tasks | 11 files |
| Phase 01 P18 | gates + merge | 3 tasks | 0 files |
| Phase 01 P19 | 45 min | 3 tasks | 10 files |
| Phase 01 P20 | gates + merge | 3 tasks | 0 files |
| Phase 01 P21 | 35 min | 3 tasks | 25 files |
| Phase 01 P22 | 13 min | 3 tasks | 14 files |
| Phase 01 P23 | gates + merge | 3 tasks | 0 files |
| Phase 02 P01 | 2h | 3 tasks | 6 files |
| Phase 02 P02 | 15min | 2 tasks | 9 files |
| Phase 02 P03 | 70min | 3 tasks | 7 files |
| Phase 02 P04 | 50 min | 3 tasks | 9 files |
| Phase 02 P05 | 65min | 3 tasks | 8 files |
| Phase 02 P06 | 65 min | 3 tasks | 7 files |
| Phase 02 P07 | 50min | 3 tasks | 14 files |
| Phase 02 P08 | 45 min | 3 tasks | 7 files |
| Phase 02 P09 | 86min dry runs | 3 tasks | 2 files |
| Phase 02 P10 | 3h | 3 tasks | 14 files |
| Phase 02 P11 | 2h | 3 tasks | 3 files |
| Phase 02 P12 | 3.3h (runs 2.3h) | 3 tasks | 3 files |
| Phase 02 P13 | gates 1.5h | 2 tasks | 7 files |

## Accumulated Context

### Decisions

Locked decisions are in PROJECT.md `<decisions>`; the full set is `docs/DESIGN.md` section 8 (214 entries in `.planning/intel/decisions.md`).
Recent decisions affecting current work:

- [2026-10-10]: Loop closing is opt-in and off by default (user decision); do not flip without explicit approval.
- [2026-10-27]: Both look-alike mechanisms are built (LOOP-04 drift check, LOOP-03 verify-before-publish); LOOP-04 replaces LOOP-02 (Out of Scope). Decided in `/gsd-discuss-phase 2` (D-01, D-02, D-05).
- [2026-10-12]: Object pools grow on overflow (0.3.0); `MapTransaction` must never be dropped.
- [2026-10-12]: The voyah_jni ownership audit is Phase 1 (user decision); loop-closing look-alike rejection moved to Phase 2, later phases renumbered.
- [Roadmap]: Step 6 split: look-alike rejection is Phase 2, remaining TUM-VI tuning is Phase 7 (last).
- [Phase 01]: 01-01: ~Observable stores RunState::Stopped so a Subscription outliving a producer is always a no-op
- [Phase 01]: 01-01: tests push through Observable::Notify (AsyncObserver has no Push); negative compile checks use concepts, not bare requires
- [Phase 01]: Slam::subscriptions_ is the last member and the apps' Subscription vector is declared before slam; ~Slam stops every producer first, so StopAll is not needed (D-04, D-23)
- [Phase 01]: Mapper::CreateTransaction() returns shared_ptr<MapTransaction>; LoopDetected and GlobalBAFinished are published unbounded, max_events_in_flight removed (D-02, D-25)
- [Phase 01]: 01-03: Probe-style sync observers (ctx on the test stack) keep their Subscription as a local declared after the Probe; fixture-ctx handlers go into the fixture subscriptions_ vector
- [Phase 01]: 01-03: MapperTest.PooledMapTransactionIsReset deleted; it tested only the removed ObjectPool slot reuse and reset (ObjectPool keeps its own tests)
- [Phase 01]: Plan 01-04: LoopCloser/GlobalBA test harnesses keep pool_size as a weak_ptr-based in-flight limit and hold published events as EventPtr; MapViewer tests check release via weak_ptr
- [Phase 01]: ProtocolRecorder owns its Subscriptions; Slam-level tests declare the Subscription holder before the Slam (D-23) — Unwinding destroys the holder after ~Slam has stopped every producer; executed by SlamTest.UnwindPastSubscriptionHolderDoesNotTerminate
- [Phase 01]: -Werror=unused-result on every test binary and both example apps (GNU/Clang) — A discarded [[nodiscard]] Subscription disconnects at once; error in tests and apps, package build unaffected
- [Phase 01]: Package version 0.4.0 (SOVERSION 0.4); DESIGN 6.1 rewritten as the shared-ownership lifecycle, decisions-log rows R1 implemented and Package version 0.4.0 — Every audit item is an API break for the voyah_jni binding; DESIGN must describe the code as merged (CLAUDE.md)
- [Phase 01]: R1 (0.4.0) merged to master as 33a270f on user's 'merge and push'; origin/master == master
- [Phase 01]: MapFollower: Update()/atlas()/Snapshot() thread-affine (debug assert from first Update()); Snapshot is immutable shared_ptr<const MapSnapshot>; Update counts only admitted transactions
- [Phase 01]: 01-09: Tracker/LoopCloser/GlobalBA replicas and LoopCloser stats private behind *TestAccess in tests/test_access.h; GlobalBA run counters atomic — D-14/D-26: same hazard class as the Mapper accessors; ThreadAffinityTest concepts fail the build if one becomes public
- [Phase 01]: 01-10: Mapper's twelve Mapper-thread accessors private behind MapperTestAccess in tests/test_access.h; ThreadAffinityTest concept checks; version 0.5.0 — OWN-03 enforced by types for all four components; D-14, D-26 recorded in DESIGN decisions log
- [Phase 01]: [01-11] MapFollower defined in the library (INSTANTIATE_CLASS) so -O0 consumers do not override optimized library code; binocular app gate bar: >=36 FrameTracked, >=3 Frames on corridor1 40 frames
- [Phase 01]: 01-12: GlobalBA stop_requested_ is not reset in Start() (Stopped is terminal); it is raised inside the stop lambda and restored if a self-stop is refused
- [Phase 01]: 01-12: a Slam::Stop() refused by a component's own thread restores the Slam state and rethrows; a later Stop() from another thread completes it
- [Phase 01]: Stop() then Start() is not supported: Stopped is terminal for Slam and its components, a new session is a new Slam; WorkerThread and MapViewer stay restartable (01-13)
- [Phase 01]: Slam::Stop() from a component's own thread is a documented gap (DESIGN 4, TODO), options left for the user; package version 0.6.0 (01-13)
- [Phase 01]: R3 (0.6.0) merged to master as 124a668 on user's 'merge and push'; option (a) chosen by user: Slam::Stop() from a component thread throws UsageError and changes nothing, ~Slam there terminates, Slam::run_state() added
- [Phase 01]: 01-15: OrbFeatureExtractor pyramid moved into a caller-owned Workspace (chosen over non-const method and thread_local); Workspace re-initialises on a new image size, level count or scale factor (ImagePyramid::Fits); version 0.7.0 on branch refactor/extractor-workspace (merge pending)
- [Phase 01]: R4 (0.7.0) merged to master as 823470d on user's 'merge and push'; one shared OrbFeatureExtractor with one Workspace per extraction thread; branch kept
- [Phase 01]: R5 (0.8.0): all loggers share one function-local spdlog dist_sink_mt; Logger::Initialize re-targets via set_sinks, level is atomic, CreateLogger serialized; logcat default stays in PLAT-01
- [Phase 01]: R5 (0.8.0) merged to master as 93c00ce on user's 'merge and push'; Logger::Initialize re-targets existing loggers, branch kept
- [Phase 01]: Plan 01-19: images::Image fixed in place (no ImageView type, D-20); operator[] 1x1 channel indexing kept and pinned; Image(width, height) throws std::length_error on size_t overflow; version 0.9.0 on fix/image-views (merge pending)
- [Phase 01]: R6 (0.9.0) merged to master as 9e57bfa on user's 'merge and push'; images::Image views, overflow guard, empty default; branch kept
- [Phase 01]: 01-21: EventNode::StopWith takes a required own-thread predicate and checks it before the state switch; no one-argument overload — The refusal held only from Running; Starting/Stopping waited for the thread joining the caller (deadlock, WR-01)
- [Phase 01]: 01-21: ProcessPending() of the four components is private behind *TestAccess (compile-time), not a run-time UsageError — Only tests call it; D-14 pattern; a run-time check is check-then-act against Start() (WR-04 class)
- [Phase 01]: 01-21: example apps call follower.Update() every frame and once more after Stop() (amends D-26 example detail, user decision 2026-10-21) — Undrained follower held every MapTransaction until Stop(): binocular corridor1 5 of 5 before, 0 of 5 after
- [Phase 01]: 01-22: argument-value errors throw std::invalid_argument / std::out_of_range / std::length_error in every build; UsageError stays for call sequences; Image per-pixel accessors stay unchecked
- [Phase 01]: 01-22: OrbFeatureExtractor rejects any pyramid level below 66 px (235 px with defaults) and invalid configurations with std::invalid_argument via shared ImagePyramid::LevelSize; package version 0.9.2, SOVERSION 0.9
- [Phase 01]: Plan 01-23: 0.9.2 merged to master as a975ee7 on the user's literal 'merge and push'; branch fix/phase1-gaps kept
- [Phase 02]: 02-01: D-15 bar measured on 0.9.2: mono Sim3 0.5845 m, stereo SE3 0.1336 m (worst of 3 baseline runs per mode); reference trajectory baseline_stereo/run1 — Mono varies 0.369-0.5845 m across identical runs, stereo 0.076-0.134 m; the 2026-10-10 numbers lie inside the ranges
- [Phase 02]: 02-01: both look-alike mechanisms built (LOOP-04 drift check, LOOP-03 verify-before-publish); LOOP-02 Out of Scope (D-01, D-02, D-05, user decision 2026-10-27) — LOOP-04 covers LOOP-02's bound and rotation; merges need verify-before-publish anyway
- [Phase 02]: D-07: LoopRejected is a new plain-data event type before TrackingLost (ABI change, 0.10.0 with SOVERSION bump per D-19)
- [Phase 02]: D-06: copy-and-swap WorkingCopy for loop verification (undo journal kept as fallback)
- [Phase 02]: D-08: outlier share by evaluate-only BundleAdjust over query and match windows; bar exclusive, default 1.0
- [Phase 02]: D-20: unevaluable verification fails closed (EvaluationFailed)
- [Phase 02]: D-07 LoopCloser side: rejected regions remembered as (kind, match map, match Frame window, rejected query) in a FIFO of max_rejected_regions (256), not tied to the map epoch; candidates suppressed for the rejected query and Frames covisible with it — A look-alike persists over many consecutive queries, so a single (query, match) pair would be found again; whether two places look alike is a property of the world, not of the correction state
- [Phase 02]: D-09: merges verified on copies of both maps; gated value is the weld's own outlier share before it removes its outliers (provisional until plan 02-09 decides Open Question 4)
- [Phase 02]: D-20: verdict order not evaluated, too few observations, share above the bar; dry run discards are counted and remembered by the Mapper's recently-rejected guard
- [Phase 02]: Open for plan 02-09 review: should EvaluationFailed / TooFewObservations rejections be remembered (suppressed) or retried later?
- [Phase 02]: D-10/D-12 (02-06): drift residual E = M^-1 o S_query_match; rotation acos clamped, translation, |log scale|; rejected when strictly above floor + rate x Frame-order path; non-finite fails closed; bounds infinite until 02-10
- [Phase 02]: D-03/D-04 (02-06): drift gate at candidate, covisible confirmation and refinement sites, loops only, before the normal gate; normal gate unchanged (add alongside, removal deferred)
- [Phase 02]: D-17/D-21: the LoopCloser records every candidate, covisible confirmation and later-query refinement as plain data (gates reached, normals, drift residual with path, timestamps, rejecting LoopGate) and publishes them as one opt-in events::LoopCandidates per query (LoopCloserOptions::publish_candidates, false by default); EventType::LoopCandidates sits after LoopRejected, before TrackingLost
- [Phase 02]: D-17 app side: apps write the loop diagnosis CSV (--loop_csv); LoopDetected rows wait for their query's LoopCandidates (published just after it) for timestamps
- [Phase 02]: loop_report.py classifies by the stereo baseline run 1 reference: true ref <= 1 m, false >= 2 m, start room by mocap intervals; 5100-frame stereo dry run: look-alike outlier share 0.40/0.70 vs true returns 0.01-0.05
- [Phase 02]: [02-09] Drift bounds both modes: translation residual / path > 0.05 (no floor); rotation flat 5 deg; scale mono 0.25, stereo 0.05 (guards only). Margins on 3 mono / 2 stereo dry runs in docs/loop-closing-diagnosis.md section 7
- [Phase 02]: [02-09] max_outlier_share 0.13 shared by loops and merges (merges gate the weld share), min_verification_observations 2000; keep the work copy; retry TooFewObservations, remember EvaluationFailed; fix g2o _sizePoses crash (all in plan 02-10)
- [Phase 02]: 02-10: drift defaults translation 0.05 of path, rotation 5 deg, scale mono 0.5 (amended from 0.25) / stereo 0.05; share bar 0.13; min observations 2000
- [Phase 02]: 02-10: TooFewObservations retried (not remembered), EvaluationFailed remembered; BundleAdjust fails instead of aborting with no free pose
- [Phase 02]: 02-11: merge tests use MergeMapperOptions (ratio_stereo 1.0, ratio_mono 0.93, no redundancy culling): map 1 holds 24-55 Frames at the loss; ratio bar stays 1.5 (1.25 not met: mono seed 3 1.262, stereo seed 5 1.299)
- [Phase 02]: 02-12: acceptance on corridor1 (10 runs): no look-alike corrected, one map each, 4 of 4 merges true, mono ATE 0.057-0.127 m (bar 0.5845), stereo 0.108-0.116 m (bar 0.1336); stereo start-room return never detected (not a gate); defaults unchanged, loop closing stays off; requirements not marked complete pending user
- [Phase 02]: 02-13: package version 0.10.0 (SOVERSION 0.10), TrackingLost enumerator 5 to 7; all release gates green (check_all 910/910, TSan 0 warnings, three conan packages); loop closing stays off by default; nothing merged, branch awaits the user's literal 'merge and push'

### Pending Todos

None in `.planning/todos/`. Pending work is tracked in `docs/TODO.md` (about 193 open items), which stays the tracker.

### Blockers/Concerns

- [Phase 2] Merge integration margins (02-11): map 1 now 24-55 Frames at the loss (asserted >= 20); the 1.25 ratio target is not reached (mono seed 3 1.262, stereo seed 5 1.299), bar stays 1.5; the merge tests added about 110 s to check_all (docs/TODO.md).
- [Phase 2] The false-loop diagnosis file cited in TODO (`.superpowers/sdd/2026-10-09-loop-closing/false-loop-diagnosis.md`) is git-excluded and absent from the working tree.
- [Phase 6] LATE-01 contradicts the locked "no late joining" decision (DEC-2026-10-10-8) and needs explicit user approval.
- [Phases 3-6] Their order and grouping are a planning proposal built from TODO items, not a user decision. Not yet in `docs/ROADMAP.md`; keep the two roadmaps in sync once agreed.
- [Phase 1] Every audit item is an API break for voyah_jni: bump the minor version, recreate the Conan packages (linux-gcc13 static + shared, android-arm64) and tell the voyah_jni session.
- [All] Acceptance bars are "to be specced" for most pending requirements; were invented.
- [All] Flaky tests on record: `GeometryTest.SquaredSampsonErrorScaleIndependent` (unseeded random matrix), `GlobalBundleAdjusterTest.StopInterruptsRunningBa` (test-only hang, now has 5 s deadlines). ASan runs abort in g2o (PLAT-01).
- [All] No `.planning/config.json` existed: standard granularity and sequential phase ids were assumed.
- 02-10: SlamTest.StereoGlobalBaRefinesLoop (synthetic stereo seed 3) fails at the default share bar 0.13 (true loop share 0.139-0.171); user decision needed on bar or scene (deferred-items.md)

## Deferred Items

Items acknowledged and deferred at milestone close, most recent first:

| Category | Item | Status | Deferred At | Milestone |
|----------|------|--------|-------------|-----------|
| *(none)* | | | | |

## Session Continuity

Last session: 2026-11-06T13:56:55.023Z
Stopped at: Phase 02 complete, ready to plan Phase 3
Resume file: None
