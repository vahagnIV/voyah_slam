---
gsd_state_version: "1.0"
current_phase: "03.2"
current_phase_name: gRPC Event Observer
status: verifying
stopped_at: Phase 03.1 complete, ready to plan Phase 4
last_updated: "2026-12-16T16:27:20.688Z"
last_activity: 2026-12-17
last_activity_desc: Phase 03.2 execution started
state_head: f205b49b18ee799e81f834215d1b77fbcb93a1ee
progress:
  total_phases: 9
  completed_phases: 3
  total_plans: 63
  completed_plans: 63
  percent: 33
---

# Project State

## Project Reference

See: .planning/PROJECT.md (updated 2026-11-06)

**Core value:** ORB-SLAM3-class accuracy on real sequences (TUM-VI corridor, mono and stereo) delivered through a lock-free, replica-per-thread, event-only architecture.
**Current focus:** Phase 03.2 — gRPC Event Observer

## Current Position

Phase: 03.2 (gRPC Event Observer) — EXECUTING
Plan: 10 of 10
Status: Phase complete — ready for verification
Last activity: 2026-12-16 — Phase 03.2 execution started

Progress: [███░░░░░░░] 33%

## Performance Metrics

**Velocity:**
- Total plans completed: 53
- Average duration: -
- Total execution time: 0.0 hours

**By Phase:**

| Phase | Plans | Total | Avg/Plan |
|-------|-------|-------|----------|
| 01 | 23 | - | - |
| 02 | 13 | - | - |
| 03 | 15 | - | - |
| 03.1 | 2 | - | - |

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
| Phase 03 P01 | 20 min | 2 tasks | 11 files |
| Phase 03 P02 | 38 min | 2 tasks | 8 files |
| Phase 03 P03 | 53 min | 3 tasks | 15 files |
| Phase 03 P04 | 1h 40m active (13h wall incl. decision wait) | 3 tasks | 2 files |
| Phase 03 P05 | about 4h (+ wait for decision) | 3 tasks | 2 files |
| Phase 03 P06 | 87 min | 3 tasks | 4 files |
| Phase 03 P07 | 20 min | 3 tasks | 10 files |
| Phase 03 P08 | 18 min | 3 tasks | 13 files |
| Phase 03 P09 | 13 min | 3 tasks | 9 files |
| Phase 03 P10 | 53 min | 3 tasks | 7 files |
| Phase 03 P11 | 53 min | 3 tasks | 8 files |
| Phase 03 P12 | 15 min | 3 tasks | 13 files |
| Phase 03 P13 | 181 min | 3 tasks | 6 files |
| Phase 03 P14 | 9h 20m | 3 tasks | 7 files |
| Phase 03 P15 | 1h 20m active (7h 54m wall incl. a 6.6h suspend) | 3 tasks | 7 files |
| Phase 03.1 P01 | 11 min | 3 tasks | 7 files |
| Phase 03.1 P02 | 8 min | 3 tasks | 8 files |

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
- [Phase 02]: Both look-alike mechanisms built: drift gate (LOOP-04, loops only) and verify-before-publish on a map copy (LOOP-03, MERGE-01, loops and merges); LOOP-02 dropped; rejects announced by `LoopRejected`, places remembered (user decisions 2026-10-27)
- [Phase 02]: Measured defaults: drift translation 5% of path, rotation 5 deg, scale mono 0.5 / stereo 0.05; outlier share 0.13, min 2000 observations; merge ratio bar stays 1.5
- [Phase 02]: Acceptance on corridor1 (10 runs): no look-alike corrected, 4 of 4 merges true, ATE inside the bars; LOOP-01/03/04 and MERGE-01 complete under "start-room return corrected wherever detected" (stereo never detects it, place recogniser, `docs/TODO.md`) (user 2026-11-06)
- [Phase 02]: Loop closing stays off by default (user 2026-11-06; peak RSS about 2x with it); 0.10.0 (SOVERSION 0.10, `TrackingLost` enumerator 5 to 7); full log in PROJECT.md Key Decisions
- [Phase 03]: D-01/D-02/D-05/D-19: global BA time budget (GlobalBaOptions::time_budget_s, default unbounded) keeps its partial result; clock starts at Run(); one iteration always completes; stop > superseded > budget
- [Phase 03]: D-04/D-06: stop request and budget cut an LM iteration via abort_poll_edges (edges + LinearSolver decorator raise g2o's force-stop flag); result = last finished iteration snapshot; g2o unpatched
- [Phase 03]: Local BA keeps iteration-granular stops: abort_poll_edges defaults to 0, only RunGlobalBa sets it (1024)
- [Phase 03]: 03-03: --gba_time_budget is std::optional<double> in the apps (explicit inf stays distinct from 'not given'); memory marks are process-wide readings, attribution by subtraction in plan 03-05
- [Phase 03]: D-03: default GlobalBaOptions::time_budget_s = 30 s (user: 'Pick 30', 2026-11-18); set in code by plan 03-06
- [Phase 03]: D-07: no memory budget in Phase 3; corridor1 peaks (mono 2.36 GB, stereo 2.87-2.92 GB) are a regression baseline, plan 03-14 bar = baseline + about 10 % (user, 2026-11-24)
- [Phase 03]: D-08: R1, R2, R3 (memory reductions) all deferred to Phase 5; max_old_maps derived from memory per kept map in 03-14, never below 1 (user, 2026-11-24)
- [Phase 03]: D-03 implemented: GlobalBaOptions::time_budget_s default 30 s in code (plan 03-06), pinned by SpecDefaults; corridor1 stereo run with the default: one map, largest global BA 32.7 s
- [Phase 03]: 03-06: no memory reduction implemented (user D-07/D-08, 2026-11-24); R1, R2, R3 recorded as open Phase 5 (Android memory) TODO items with measured savings
- [Phase 03]: D-13/D-14/D-18 implemented: AtlasOptions::keep_lost_maps (opt-in, off = 0.10.0) and max_old_maps (default 4, unmeasured placeholder, 0 throws); smallest non-base map evicted, ties lowest MapId; base map protected, inherited by a merge target; discarded base map leaves none protected
- [Phase 03]: D-17 (user, 2026-11-07): dedicated plain-data RelocalizedInMap event before TrackingLost; ABI change released as 0.11.0 with SOVERSION bump
- [Phase 03]: D-12 (Mapper side): lost map set aside by today's rule via SetAsideActive(incoming); the target counts as active for the cap and is never evicted
- [Phase 03]: Slot padding in AddKeyFrame: a Frame of a reactivated map gets its slot, ids in between stay empty (Pitfall 4)
- [Phase 03]: D-11: relocalization groups of all maps are cut and ranked globally; only the first max_candidates (10, unmeasured until 03-14) are verified; equal scores keep the list order
- [Phase 03]: D-15: SearchFromFrame has ORB-SLAM3's scale-distance gate (scale_slack, inclusive bounds)
- [Phase 03]: D-16 [USER DECISION 2026-11-07]: a young active map opens the RecentlyLost window when an inactive map is searchable (strictly more than min_map_frames_to_relocalize Frames); the young map is not searched
- [Phase 03]: Tracker handshake (plan 03-10): after RelocalizedInMap no relocalization attempt until the active map changes, the awaited map leaves the Atlas, or recently_lost_seconds elapse; no local-map check before the request (Open Question 5)
- [Phase 03]: 03-11: mono second blackout frames 300-307, stereo 242-249; a short blackout starting before about mono frame 276 ends in the active map 2 (designed: higher-scoring recent Frames), so the position is chosen from measurements
- [Phase 03]: 03-11: app flags --keep_lost_maps, --max_old_maps=N, --reloc_max_candidates=N, repeatable --drop_frames; corridor1_runs.sh column reactivations (21 columns); smoke atlas_smoke_stereo discarded an 8-Frame map 1, no reactivation (plan 03-14 needs a later first blackout)
- [Phase 03]: 03-12 D-15: MLPnP written from the paper (no ported code) as geometry::SolveMlpnp; PnpOptions::solver and RelocalizationOptions::pnp_solver appended, P3P stays the default until the 03-13 corridor1 study and the user decide; Tracker relocalization debug lines end with 'in X ms'
- [Phase 03]: D-15 [USER DECISION] 2026-12-02: keep P3P as the default PnP solver; MLPnP stays as an opt-in option (RelocalizationOptions::pnp_solver, apps' --pnp_solver). Measured on corridor1: recoveries P3P 20/37, MLPnP 22/37 (equal within run-to-run spread), MLPnP ~3 ms slower per failing RANSAC attempt, ATE equal. — No gain from MLPnP on corridor1; the failures happen before the solver (1-2 candidates, no BoW match). Plan 03-14 acceptance runs use P3P.
- [Phase 03]: [USER DECISION] 2026-12-03: close Phase 3 with the stereo ATE bar missed in 3 of 7 stereo runs (accepted as stereo run-to-run spread, no further measurement, no bar change); max_old_maps stays 4; max_candidates 16
- [Phase 03]: No speculative measurement: open questions are parked in docs/TODO.md until real use shows a problem (user, 2026-12-03)
- [Phase 03]: 0.11.0 (SOVERSION 0.11) is the first release under GPL-3.0-or-later; EventType::RelocalizedInMap before TrackingLost (7 to 8) — ABI change for voyah_jni; licence from the user's commit e0dae1c; branch ready, no merge or push until the user's literal merge and push
- [Phase 03.1]: D-07: masked keypoints dropped per level after the quadtree distribution, before orientation and descriptors; no backfill, no redistribution — Result = unmasked result minus masked columns; accepted edge consequence logged in TODO
- [Phase 03.1]: Mask API: two new DetectAndExtract overloads (mask, mask_margin=0), existing two unchanged; margin = square level-0 window — No mangled-name change for built consumers (voyah_jni); options struct deferred until a third mask option
- [Phase 03.1]: Version 0.11.1 (patch, SOVERSION 0.11 unchanged): additive mask overloads keep binaries built against 0.11.0 loading

### Pending Todos

None in `.planning/todos/`. Pending work is tracked in `docs/TODO.md` (about 193 open items), which stays the tracker.

### Blockers/Concerns

- [Phase 2] Merge integration margins (02-11): map 1 now 24-55 Frames at the loss (asserted >= 20); the 1.25 ratio target is not reached (mono seed 3 1.262, stereo seed 5 1.299), bar stays 1.5; the merge tests added about 110 s to check_all (docs/TODO.md).
- [Phase 2] The false-loop diagnosis file cited in TODO (`.superpowers/sdd/2026-10-09-loop-closing/false-loop-diagnosis.md`) is git-excluded and absent from the working tree.
- [Phase 02]: 0.10.0 merged to master as 1fbe99c on the user's literal 'merge and push' (2026-11-06), pushed; branch feat/phase2-loop-rejection kept
- [Phase 2] Held-out runs (docs/loop-closing-diagnosis.md section 8, `docs/TODO.md`): stereo Tracker backlog dropped on long runs (magistrale1), outlier-share bar noisy on far geometry (0.02-0.25), a probably-true corridor3 mono revisit rejected by the drift gate; corridor1 only is accepted.
- [Phase 6] LATE-01 contradicts the locked "no late joining" decision (DEC-2026-10-10-8) and needs explicit user approval.
- [Phases 3-6] Their order and grouping are a planning proposal built from TODO items, not a user decision. Not yet in `docs/ROADMAP.md`; keep the two roadmaps in sync once agreed.
- [Phase 1] Every audit item is an API break for voyah_jni: bump the minor version, recreate the Conan packages (linux-gcc13 static + shared, android-arm64) and tell the voyah_jni session.
- [All] Acceptance bars are "to be specced" for most pending requirements; were invented.
- [All] Flaky tests on record: `GeometryTest.SquaredSampsonErrorScaleIndependent` (unseeded random matrix), `GlobalBundleAdjusterTest.StopInterruptsRunningBa` (test-only hang, now has 5 s deadlines). ASan runs abort in g2o (PLAT-01).
- [All] No `.planning/config.json` existed: standard granularity and sequential phase ids were assumed.
- 02-10: SlamTest.StereoGlobalBaRefinesLoop (synthetic stereo seed 3) fails at the default share bar 0.13 (true loop share 0.139-0.171); user decision needed on bar or scene (deferred-items.md)
- 03-15 gate (resolved 2026-12-03): SlamTest.StereoRelocalizesAfterBlackout failed in 4 full check_all runs right after a 6.5 h suspend; a quiet re-run at 4623d9d passed 981 of 981. Timing sensitivity stays a TODO item.

### Quick Tasks Completed

| # | Description | Date | Commit | Directory |
|---|-------------|------|--------|-----------|
| 261214-dpk | Refresh PointReference distance with the normal (D-18), release 0.12.0 | 2026-12-16 | 280a250 | [261214-dpk-refresh-pointreference-distance-with-the](./quick/261214-dpk-refresh-pointreference-distance-with-the/) |
| 261217-mrd | Drop map points left with fewer than 2 weighted observations (one rule for BA/weld outliers and Frame culling), release 0.12.2 with the Android gRPC build fix; corridor1 mono rule (b) missed by 1.5 mm, accepted by the user (B) | 2026-12-17 | 2dfea02 | [261217-mrd-drop-map-points-left-with-a-single-obser](./quick/261217-mrd-drop-map-points-left-with-a-single-obser/) |

### Roadmap Evolution

- Phase 3.1 inserted after Phase 3: Feature mask for real-world projects (lawnmower grass, other cars); real-world-first priority (URGENT)
- Phase 3.2 inserted after Phase 3.1: gRPC event observer (one-way, snapshot on connect, C++ client, optional voyah_grpc)

## Deferred Items

Items acknowledged and deferred at milestone close, most recent first:

| Category | Item | Status | Deferred At | Milestone |
|----------|------|--------|-------------|-----------|
| *(none)* | | | | |

## Session Continuity

Last session: 2026-12-04T10:39:41.557Z
Stopped at: Phase 03.1 complete, ready to plan Phase 4
Resume file: None
