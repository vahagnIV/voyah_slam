# Roadmap: voyahslam

## Overview

voyahslam is already implemented: tracking, mapping, relocalization, loop closing, global BA and map merging are merged (ROADMAP steps 0-5). What is left is `docs/ROADMAP.md` step 6, whose first item is rejecting same-heading look-alike loops so loop closing, global BA and merging can be switched on for TUM-VI corridor1 without making ATE worse, plus the strategic open items of `docs/TODO.md`. The journey: first finish the in-flight API hardening for library consumers, so every ownership and lifetime rule is enforced by the types (Phase 1, the `voyah_jni` ownership audit), then make loop closing trustworthy (Phase 2), harden what sits on top of it (Phase 3), improve the feature front-end and geometry (Phase 4), make the library fit an Android/JNI consumer under load (Phase 5), open the architecture to remote components and mixed camera maps (Phase 6), and finish with TUM-VI tuning and a second real dataset (Phase 7), keeping ATE on the corridor sequences no worse than the recorded baselines and `check_all` green throughout.

**Sync rule:** this file is derived from `docs/ROADMAP.md` ("API hardening" is Phase 1; step 6 is split across Phase 2 and Phase 7) and `docs/TODO.md` (Phases 3-6). Those two files remain the project's source of truth. When `docs/ROADMAP.md` changes, update this file and the traceability in `.planning/REQUIREMENTS.md` in the same change.

**Regression guard for every phase:** ATE on TUM-VI corridor (mono Sim3, stereo SE3) no worse than the baselines in `.planning/PROJECT.md` "Success Metric", and `check_all` (about 773 tests) green. Nothing is merged or pushed without the user's explicit "merge and push".

<details>
<summary>Shipped before this roadmap (docs/ROADMAP.md steps 0-5, not phased here)</summary>

- Tracking against the map, camera model (raw-pixel residuals), keyframes and map growth (merged b93fcf4)
- Step 0 restructure into four libraries with fast tests (7426697, 2026-10-07)
- Step 1 map quality: `MapTransaction`, fusion, culling, interruptible local BA (9da7081)
- Step 2 own OpenCV-free DBoW2 (6fb863a)
- Step 3 relocalization and reference-Frame tracking (6afacc7, 2026-10-08)
- Step 4a+4b loop detection and correction, opt-in and off by default (merged 2026-10-10; corridor1 Musts missed, carried into Phase 2)
- Step 4c global BA (9245f92, 2026-10-10)
- Step 5 map merging / multi-map Atlas (9326160, 2026-10-11)
- Later hardening: OpenCV-free libraries and own FAST, Conan package, Android profile, shared distortion models (0.2.0), growing object pools (0.3.0)

</details>

## Phases

**Phase Numbering:**
- Integer phases (1, 2, 3): Planned milestone work
- Decimal phases (2.1, 2.2): Urgent insertions (marked with INSERTED)

Decimal phases appear between their surrounding integers in numeric order.

- [x] **Phase 1: API Ownership and Lifetime Contracts** - Finish the voyah_jni ownership audit: self-owning `shared_ptr<const T>` events (pools removed) and RAII observer subscriptions first, then thread affinity, lifecycle, extractor, logger and image fixes (ROADMAP "API hardening", inserted 2026-10-12) (completed 2026-10-27)
- [x] **Phase 2: Loop-Closing False-Positive Rejection** - Reject same-heading look-alike loops and false merges so loop closing and merging stop worsening corridor1 (ROADMAP step 6, first item) (completed 2026-11-06)
- [x] **Phase 3: Multi-Map and Global BA Hardening** - Bound global BA time and memory and let a lost Tracker relocalize into inactive maps (completed 2026-12-04)
- [x] **Phase 3.1: Feature Mask** (INSERTED) - Per-frame caller mask per camera drops masked keypoints (lawnmower grass, other cars) (completed 2026-12-04)
- [ ] **Phase 3.2: gRPC Event Observer** (INSERTED) - Async observer streams serialized events over gRPC; snapshot on connect; C++ client library
- [ ] **Phase 4: Feature Front-End and Geometry Robustness** - Per-level FAST extractor, 5-point solver and full-FOV rays, descriptor-traits layering, own vocabulary
- [ ] **Phase 5: Consumer Runtime and Platform Readiness** - Lossy delivery for display observers, storage and pool sizing, Tracker measurement policy, arm64/Android validation
- [ ] **Phase 6: Remote Components and Mixed-Camera Maps** - Serialization and remote viewer, component late joining, mono and stereo keyframes in one map
- [ ] **Phase 7: TUM-VI Tuning and Dataset Validation** - Tune the flagged thresholds on corridor1 512 and validate on EuRoC (ROADMAP step 6, "at the very end")

## Phase Details

### Phase 1: API Ownership and Lifetime Contracts

**Goal**: A library consumer whose objects die in any order (the Java/JNI binding in `../voyah_jni`, or any C++ app) cannot crash the library through declaration order, destruction order or calls from the wrong thread: every type owns or shares what it points to after a call returns, and every required ordering is removed or enforced by an assert or an error.
**Depends on**: Nothing (in flight: audit items #1 and #4 are merged as 0.2.0 and 0.3.0)
**Requirements**: OWN-01, OWN-02, OWN-03, OWN-04, OWN-05, OWN-06, OWN-07
**Success Criteria** (what must be TRUE):
  1. An event, `Listener` or `AsyncObserver` that outlives the component that published it stays valid and is freed exactly once (a test destroys the producer before the consumer releases); events are `std::shared_ptr<const T>` and `ObjectPool` / `Recyclable` are gone (decision 2026-10-13); and the `global_ba_` ordering invariant in `slam.h` and the apps' `StopAll` guard are gone.
  2. An observer destroyed before its producer is never notified again (a test), and connecting or disconnecting while a component runs fails loudly; the examples no longer depend on declaring the viewer and `TrajectoryWriter` before `Slam`.
  3. The "Mapper thread only" / "never while running" accessors cannot be reached from an app thread while running (test access or a debug thread assert), and apps have a supported way to read the map from their own thread.
  4. Invalid lifecycle transitions (`AddObserver` while running, `Start` twice, `Start` after `Stop`, `Track()` after `Stop()`) throw `UsageError`; `Track()` before `Start()` queues (D-12); and whether `Stop()` then `Start()` is supported is decided (it is not: Stopped is terminal) and documented.
  5. Two threads may call `DetectAndExtract` concurrently, or the API makes that impossible to do by mistake; `Logger::Initialize` also re-targets loggers created before it; a default-constructed `Image` is empty and view operations honour `offset_` / `stride_`.
  6. Each item has a DESIGN decisions-log entry, `check_all` is green, ThreadSanitizer is clean on the event and Slam tests, and the Conan packages (linux-gcc13 static and shared, android-arm64) are recreated with a version the voyah_jni session is told about.

**Plans**: 23/23 plans complete (six releases plus the gap-closure release 0.9.2, sequential; each release ends with the user's "merge and push")

Plans:
**Wave 1**
- [x] 01-01-PLAN.md — R1 tracer: voyah_events delivery layer (EventPtr, InboxCore, Subscription, UsageError), destruction-order matrix, TSan/ASan

**Wave 2** *(blocked on Wave 1 completion)*
- [x] 01-02-PLAN.md — R1: voyah_slam, voyahviz and the apps on make_shared events and Subscriptions; pools, drop-limits, global_ba_ invariant and StopAll removed

**Wave 3** *(blocked on Wave 2 completion)*
- [x] 01-03-PLAN.md — R1: Tracker and Mapper test migration

**Wave 4** *(blocked on Wave 3 completion)*
- [x] 01-04-PLAN.md — R1: LoopCloser, GlobalBA, replica, matcher and voyahviz test migration; delivery-while-held tests

**Wave 5** *(blocked on Wave 4 completion)*
- [x] 01-05-PLAN.md — R1: slam_test migration, Slam-level lifetime/wiring tests, pools deleted, -Werror=unused-result, check_all

**Wave 6** *(blocked on Wave 5 completion)*
- [x] 01-06-PLAN.md — R1: DESIGN §6.1 rewrite, exception policy, TODO/ROADMAP/README, version 0.4.0

**Wave 7** *(blocked on Wave 6 completion)*
- [x] 01-07-PLAN.md — R1 release gates, "merge and push" checkpoint, merge, voyah_jni message (0.4.0)

**Wave 8** *(blocked on Wave 7 completion)*
- [x] 01-08-PLAN.md — R2 tracer: MapFollower and MapSnapshot, examples' PrintAtlas on the follower

**Wave 9** *(blocked on Wave 8 completion)*
- [x] 01-09-PLAN.md — R2: Tracker/LoopCloser/GlobalBA accessors (incl. LoopCloser stats) private behind TestAccess, GlobalBA counters atomic

**Wave 10** *(blocked on Wave 9 completion)*
- [x] 01-10-PLAN.md — R2: Mapper accessors private behind MapperTestAccess; docs; version 0.5.0

**Wave 11** *(blocked on Wave 10 completion)*
- [x] 01-11-PLAN.md — R2 release gates, checkpoint, merge (0.5.0)

**Wave 12** *(blocked on Wave 11 completion)*
- [x] 01-12-PLAN.md — R3 tracer: CAS lifecycle in EventNode and the Tracker; Mapper/LoopCloser/GlobalBA/Slam

**Wave 13** *(blocked on Wave 12 completion)*
- [x] 01-13-PLAN.md — R3: lifecycle docs (Stopped is terminal), version 0.6.0, TSan stress

**Wave 14** *(blocked on Wave 13 completion)*
- [x] 01-14-PLAN.md — R3 release gates, checkpoint, merge (0.6.0)

**Wave 15** *(blocked on Wave 14 completion)*
- [x] 01-15-PLAN.md — R4: extractor Workspace, concurrency tests, examples, docs, version 0.7.0

**Wave 16** *(blocked on Wave 15 completion)*
- [x] 01-16-PLAN.md — R4 release gates (incl. ORB golden digests), checkpoint, merge (0.7.0)

**Wave 17** *(blocked on Wave 16 completion)*
- [x] 01-17-PLAN.md — R5: logger shared dist sink, atomic level, docs, version 0.8.0

**Wave 18** *(blocked on Wave 17 completion)*
- [x] 01-18-PLAN.md — R5 release gates, checkpoint, merge (0.8.0)

**Wave 19** *(blocked on Wave 18 completion)*
- [x] 01-19-PLAN.md — R6: Image view fixes and overflow guard, docs, version 0.9.0

**Wave 20** *(blocked on Wave 19 completion)*
- [x] 01-20-PLAN.md — R6 release gates, checkpoint, merge (0.9.0)

**Wave 21** *(gap closure, 0.9.2; blocked on Wave 20 completion)*
- [x] 01-21-PLAN.md — own-thread Stop() refused in every state (gap 1, WR-01), ProcessPending() private (gap 2, IN-07), examples drain the MapFollower (WR-06)

**Wave 22** *(blocked on Wave 21 completion)*
- [x] 01-22-PLAN.md — Image views and CopyTo checked (CR-02), ORB extractor input validation (CR-01), argument-error policy, version 0.9.2

**Wave 23** *(blocked on Wave 22 completion)*
- [x] 01-23-PLAN.md — 0.9.2 release gates (G1-G8), checkpoint, merge, voyah_jni message and API handover update

**Cross-cutting constraints:**
- Nothing is merged into master or pushed until the user types 'merge and push' (D-21, project rule)
- check_all is green, both example apps build, and a 40-frame corridor1 run of each app exits 0 (D-21)
- AddressSanitizer is clean on voyah_events_tests

**Notes**: Source: `../voyah_jni/docs/voyah_slam_ownership_audit.md` (TODO "Ownership audit"). Order agreed earlier: #3 with #2 first (designed together), then #5, #6, #7, #8, #9. Each item is its own branch, merged on the user's explicit "merge and push" with a minor version bump. Takes OQ 25 (event pool lifetime) from MEM-01; 2026-10-13 the pools are removed instead (events are coarse, allocation cost negligible).

### Phase 2: Loop-Closing False-Positive Rejection

**Goal**: Loop closing and map merging can be enabled on TUM-VI corridor1 without making the result worse, because same-heading look-alike loops and false merges are rejected while true returns are kept.
**Depends on**: Nothing in code (sequencing: after Phase 1)
**Requirements**: LOOP-01, LOOP-03, LOOP-04, MERGE-01 (LOOP-02 is out of scope, D-02)
**Success Criteria** (what must be TRUE):
  1. On corridor1 (Release, `--vocabulary --loop_closing`, full sequence, mono and stereo, two runs each as in the recorded smoke) the documented same-heading look-alikes (2215-2236 vs 692-807, 3210 to 792, 4666 to 4029, 5017 to 2950) and the opposite-facing 2262 to 1587 loop are not corrected, and the true return to the start room at the end of the run is still corrected.
  2. ATE with loop closing on is no worse than with it off, mono Sim3 0.341 / 0.500 m and stereo SE3 0.098 / 0.138 m (recorded no-loop-closing runs); no map is lost to a false correction.
  3. The merge smoke (`--drop_frames` on corridor1) shows no false merge, and the thin merge integration margins are wider than today (map 1 holds 10-11 Frames against the keep threshold 10; stereo whole-run ratio 1.33-1.40 against the 1.5 bar).
  4. The normal-consistency gate is retested after the fix and no longer rejects true returns (in the 2026-10-09 smoke it rejected 178 stereo and 70 mono return candidates after a false correction), and the synthetic `SlamTest.{Mono,Stereo}ClosesLoop` / `*MergesMaps` integration tests still pass.

**Plans**: 13/13 plans complete (sequential; one release, voyahslam 0.10.0 on branch `feat/phase2-loop-rejection`, merged only on the user's "merge and push")

Plans:
**Wave 1**
- [x] 02-01-PLAN.md — corridor1 run tool; D-14 baselines on 0.9.2 (3 mono, 3 stereo); phase decisions recorded; LOOP-02 to Out of Scope

**Wave 2** *(blocked on Wave 1 completion)*
- [x] 02-02-PLAN.md — LoopRejected event (D-07) wired through the event layer, MapReplica and the viewer; DESIGN row

**Wave 3** *(blocked on Wave 2 completion)*
- [x] 02-03-PLAN.md — tracer: verify-before-publish for loops on a work copy of the map, outlier share, evaluate-only BA check; corridor1 copy cost

**Wave 4** *(blocked on Wave 3 completion)*
- [x] 02-04-PLAN.md — LoopCloser consumes LoopRejected: bounded, validated rejected-region memory

**Wave 5** *(blocked on Wave 4 completion)*
- [x] 02-05-PLAN.md — merges verified on copies of both maps (MERGE-01), fail closed on thin windows, dry-run mode, recently-rejected guard

**Wave 6** *(blocked on Wave 5 completion)*
- [x] 02-06-PLAN.md — drift-consistency gate (LOOP-04) at candidates, confirmations and refinements

**Wave 7** *(blocked on Wave 6 completion)*
- [x] 02-07-PLAN.md — per-candidate records and the opt-in LoopCandidates event (D-17, D-21)

**Wave 8** *(blocked on Wave 7 completion)*
- [x] 02-08-PLAN.md — apps write the loop CSV (--loop_csv, --loop_dry_run); tools/loop_report.py

**Wave 9** *(blocked on Wave 8 completion)*
- [x] 02-09-PLAN.md — M2 dry-run measurement on corridor1, docs/loop-closing-diagnosis.md, user decides the defaults

**Wave 10** *(blocked on Wave 9 completion)*
- [x] 02-10-PLAN.md — measured defaults set and pinned (D-13, D-08, D-20)

**Wave 11** *(blocked on Wave 10 completion)*
- [x] 02-11-PLAN.md — wider merge integration margins (D-16)

**Wave 12** *(blocked on Wave 11 completion)*
- [x] 02-12-PLAN.md — acceptance on corridor1 (M3 3+3 runs, M4 merge smoke), symptom first

**Wave 13** *(blocked on Wave 12 completion)*
- [x] 02-13-PLAN.md — version 0.10.0 (D-19), release docs and gates (check_all, TSan, apps, conan)

**Decided 2026-10-27** (`/gsd-discuss-phase 2`, D-01, D-02): both mechanisms are built, a drift-consistency check in the LoopCloser (LOOP-04) and verify-before-publish in the Mapper (LOOP-03); LOOP-04 replaces LOOP-02 (Out of Scope in `.planning/REQUIREMENTS.md`). A drift check cannot apply to merges (two maps share no world), so MERGE-01 uses verify-before-publish only.
**Notes**: Loop closing stays opt-in; flipping its default needs the user's explicit approval (DEC-2026-10-10-1). Re-run ThreadSanitizer after any loop-closing change. The false-loop diagnosis file cited in TODO is not in the working tree.

### Phase 3: Multi-Map and Global BA Hardening

**Goal**: With false positives rejected, the global BA and Atlas stack is bounded in time and memory, and a Tracker that is lost can relocalize into an older map instead of only the active one.
**Depends on**: Phase 2 (map loss after loop corrections can only be re-measured once look-alikes are rejected)
**Requirements**: GBA-01, ATLAS-01
**Success Criteria** (what must be TRUE):
  1. A global BA run is bounded by a cap or time budget (value set in the phase spec): stereo corridor1 runs no longer take up to 85 s, and `Slam::Stop()` no longer waits 6-8 s for a run to finish.
  2. Stereo corridor1 peak RSS with loop closing and global BA is re-measured against the recorded figures (4.23 GB before measurement sharing, 2.28 GB without global BA) and the extra memory is reduced or bounded by a stated budget.
  3. ~~A dropped `GlobalBAFinished` is retried~~ — moot since 2026-10-13: Phase 1 (D-25) publishes it unbounded, so it is never dropped (a Phase 1 test shows a result delivered while an earlier one is held).
  4. After a blackout, a Tracker lost in the active map relocalizes into an inactive Atlas map in a synthetic scenario, and the corridor1 `--drop_frames` smoke is unchanged otherwise.

**Plans**: 15/15 plans complete (sequential: shared DESIGN/TODO and machine-exclusive corridor1 runs; one release, voyahslam 0.11.0 on branch `feat/phase3-gba-atlas`, merged only on the user's "merge and push")

Plans:
**Wave 1**
- [x] 03-01-PLAN.md — tracer: global BA time budget keeps its partial result (D-01, D-02, D-05, D-19); branch created

**Wave 2** *(blocked on Wave 1 completion)*
- [x] 03-02-PLAN.md — cut an LM iteration on stop or budget through g2o's force-stop flag, g2o unpatched (D-04, D-06)

**Wave 3** *(blocked on Wave 2 completion)*
- [x] 03-03-PLAN.md — measurement lines: memory marks, setup, stop wait, per-iteration solve time; app budget flag; run tool columns

**Wave 4** *(blocked on Wave 3 completion)*
- [x] 03-04-PLAN.md — M1/M2 corridor1 runs; user picks the default budget (D-03); stop wait recorded (D-06)

**Wave 5** *(blocked on Wave 4 completion)*
- [x] 03-05-PLAN.md — M3 memory split; user sets the memory budget and the reductions (D-07, D-08)

**Wave 6** *(blocked on Wave 5 completion)*
- [x] 03-06-PLAN.md — default budget set and confirmed; approved memory reductions, the rest to Phase 5

**Wave 7** *(blocked on Wave 6 completion)*
- [x] 03-07-PLAN.md — keep_lost_maps without loop closing, old-map cap, protected base map (D-13, D-14, D-18)

**Wave 8** *(blocked on Wave 7 completion)*
- [x] 03-08-PLAN.md — RelocalizedInMap event; the Mapper reactivates a kept map, slot padding (D-12, D-17)

**Wave 9** *(blocked on Wave 8 completion)*
- [x] 03-09-PLAN.md — relocalization over several maps with a global cut and candidate cap; scale-distance gate (D-11, D-15)

**Wave 10** *(blocked on Wave 9 completion)*
- [x] 03-10-PLAN.md — the Tracker searches old maps while recently lost, asks and waits (D-10, D-12, D-16)

**Wave 11** *(blocked on Wave 10 completion)*
- [x] 03-11-PLAN.md — Slam-level relocalization into an inactive map (criterion 4); app Atlas flags, repeatable blackouts

**Wave 12** *(blocked on Wave 11 completion)*
- [x] 03-12-PLAN.md — MLPnP from the paper as a relocalization solver option; attempt timing (D-15)

**Wave 13** *(blocked on Wave 12 completion)*
- [x] 03-13-PLAN.md — M6 MLPnP against P3P on corridor1 blackouts; user decides (D-15)

**Wave 14** *(blocked on Wave 13 completion)*
- [x] 03-14-PLAN.md — measured cap defaults; M4/M5 acceptance on corridor1, symptom first

**Wave 15** *(blocked on Wave 14 completion)*
- [x] 03-15-PLAN.md — version 0.11.0 (D-17), release docs and gates (check_all, TSan, apps, conan)

### Phase 03.1: Feature Mask (INSERTED)

**Goal:** The caller can hand a per-frame mask with every image (one per camera for stereo) and no keypoint whose centre lies in the masked area reaches tracking or mapping, so a lawnmower can ignore grass and a car can ignore other cars.
**Depends on:** Phase 3
**Requirements**: MASK-01
**Success Criteria** (what must be TRUE):
  1. A frame passed with a mask yields no keypoints whose centre lies in the masked area; an optional margin also drops keypoints whose descriptor patch overlaps the mask.
  2. Stereo takes one mask per camera (left and right); a frame without a mask behaves exactly as today (ORB golden digests unchanged).
  3. The mask is supplied by the caller (the app runs its own segmentation); the library does not segment, and no keypoint budget is redistributed.
  4. `check_all` is green.

**Plans:** 2/2 plans complete (sequential; one release, voyahslam 0.11.1 on the phase's feature branch, merged only on the user's "merge and push")
**Notes**: Real-world-first priority (lawnmower, car projects), agreed 2026-12-03; answers in memory "feature-mask".

Plans:
**Wave 1**
- [x] 03.1-01-PLAN.md — tracer: caller's mask drops keypoints whose centre is masked (filter after the quadtree, D-07); margin as a square window (D-06); robustness tests and corridor1 zero-mask identity; DESIGN and TODO record

**Wave 2** *(blocked on Wave 1 completion)*
- [x] 03.1-02-PLAN.md — version 0.11.1 (SOVERSION 0.11) and README mask section; MASK-01 traced; release docs; gates (check_all, apps, conan static, shared and android)

### Phase 03.2: gRPC Event Observer (INSERTED)

**Goal:** A remote process can watch a running SLAM over gRPC: an asynchronous observer serializes the events and streams them to any number of clients, a client that connects mid-run (or falls behind) first receives a full-map snapshot and then the live events, and a C++ client library rebuilds the events on the other side.
**Depends on:** Phase 3.1
**Requirements**: REMOTE-01 (part), LATE-01 (this observer only); GRPC-01, GRPC-02, GRPC-03, GRPC-04, GRPC-05
**Success Criteria** (what must be TRUE):
  1. SLAM runs a gRPC server inside a new optional library (`voyah_grpc`, Conan option `with_grpc`, off by default); the core package and the Android build do not depend on gRPC or protobuf.
  2. A client calls a server-streaming subscribe RPC and receives every event type as a serialized message; the C++ client library rebuilds them into the library's event types, equal to the originals (round-trip tests for every event type).
  3. A client that connects mid-run first receives a full-map snapshot of the Atlas (all live maps, active map), then the live events; its rebuilt Atlas ends equal to the Tracker's replica (a test compares them). A client that falls too far behind is brought back in sync by a new snapshot, not disconnected; slow clients never stall SLAM.
  4. What is sent is configurable per client (default everything, including measurements, descriptors and BoW); several clients at once; `check_all` green.

**Plans:** 10/10 plans executed
**Notes**: One-way only (SLAM to listeners); remote components publishing back into SLAM, a remote viewer app and other languages' clients are later work (the .proto allows them). User decisions 2026-12-13.

Plans:
**Wave 1**
- [x] 03.2-01-PLAN.md — tracer: TrackingLost from the observer inbox to a C++ client behind with_grpc; Attach, loopback default, client cap, lifecycle; gRPC-free default/Android graphs; DESIGN record; GRPC-01..05 minted (precondition: the D-18 distance fix is merged)

**Wave 2** *(blocked on Wave 1 completion)*
- [x] 03.2-02-PLAN.md — codec for every event type and both measurement variants (explicit NewFrame timestamp, D-18 distances); malformed wire data rejected

**Wave 3** *(blocked on Wave 2 completion)*
- [x] 03.2-03-PLAN.md — snapshot on connect from the observer's Atlas copy; AtlasMirror; exact equality; no gap, no duplicate at the join

**Wave 4** *(blocked on Wave 3 completion)*
- [x] 03.2-04-PLAN.md — per-client options: types and source groups, payload omits with timestamp stubs, encode once per key, map-and-poses preset

**Wave 5** *(blocked on Wave 4 completion)*
- [x] 03.2-05-PLAN.md — slow clients: byte-bounded queues, snapshot resync, Gap for live-only clients, stats, stop under stall

**Wave 6** *(blocked on Wave 5 completion)*
- [x] 03.2-06-PLAN.md — camera images: PublishImage, SubscribeImages on the client's own channel, image worker, latest-only, every Nth, box downscale (default 2)

**Wave 7** *(blocked on Wave 6 completion)*
- [x] 03.2-07-PLAN.md — PNG/JPEG encoded once per key, hardened client decoding, ImageStore timestamp lookups

**Wave 8** *(blocked on Wave 7 completion)*
- [x] 03.2-08-PLAN.md — real-run integration tests: remote Atlas equals the Tracker's replica, several clients, slow-client resync, stalled streams delay nothing, images match frames

**Wave 9** *(blocked on Wave 8 completion)*
- [x] 03.2-09-PLAN.md — apps serve the observer with --grpc and publish images; console monitor example; no-gRPC app path

**Wave 10** *(blocked on Wave 9 completion)*
- [x] 03.2-10-PLAN.md — release 0.12.1: voyah_grpc package component, docs, deferred items, gates (check_all, apps, conan matrix, graph re-check)

### Phase 4: Feature Front-End and Geometry Robustness

**Goal**: Feature extraction and two-view geometry have no known blind spots or per-frame allocations, descriptor-specific code no longer leaks into the lowest layer, and the project controls its own vocabulary.
**Depends on**: Phase 2 (sequencing only; no code dependency)
**Requirements**: EXTR-01, GEOM-01, LAYR-01, VOCAB-01
**Success Criteria** (what must be TRUE):
  1. A corner on a cell border is detected (no 6-px undetectable strip), extraction allocates nothing per frame in steady state, and the new ORB golden digests are recorded with the output change stated; extraction time is re-profiled and reported against the OQ 21 profile (cell-based FAST was 57 % of extraction time).
  2. Narrow-FOV two-view initialization recovers the pose through a 5-point solver, and refinement no longer locks onto an initial inlier set (shown by synthetic scenes that are rejected or weak today).
  3. A fisheye feature beyond 85 degrees off axis is kept and triangulates correctly, and a `rational_polynomial` camera projects and unprojects round trip.
  4. Code that links only `voyah_common` and calls `DetectAndExtract` fails at compile time, `voyah_common` no longer declares `OrbFeatureExtractor`, and `check_all` is green.
  5. A vocabulary trained by the project's own tool loads and serves relocalization and loop detection on corridor1 with ATE no worse than with `ORBvoc.txt` (bar to be specced), and the `ORBvoc.txt` licence position is recorded.

**Plans**: TBD
**Notes**: Re-record the ORB golden digests deliberately (`VOYAHSLAM_RECORD_ORB_GOLDEN=1`); the extractor and geometry changes shift what Phase 7 tunes, which is why tuning comes last. Sub-items of GEOM-01 may be scoped down at spec time.

### Phase 5: Consumer Runtime and Platform Readiness

**Goal**: An Android/JNI (or any embedded) consumer can run the library under load and on arm64 without unbounded memory growth, with the platform paths actually validated.
**Depends on**: Phase 1 (event ownership and subscriptions; lossy delivery builds on them)
**Requirements**: EVT-01, MEM-01, TRKR-01, PLAT-01
**Success Criteria** (what must be TRUE):
  1. A stalled display-only observer using lossy delivery no longer grows its inbox (and the events it holds) without bound, and `MapTransaction` replicas and the Mapper's `FrameTracked` input never use lossy delivery (shown by a test).
  2. The `MapPointStorage` growth/compaction question (OQ 2) is decided in the DESIGN decisions log and implemented (event pool sizing, OQ 14, and lifetime, OQ 25, disappear with the pools in Phase 1).
  3. The Tracker's behaviour when it falls behind (track in order or skip to the newest) is chosen and tested, and `Tracker::Stop()` drains or discards queued measurements as documented.
  4. The FAST NEON path is bit-exact against the arm64 reference and timed with `fast_benchmark` on real arm64 hardware, `test_package` runs on a device, and an Android logcat sink exists.
  5. The package has a real licence in place of the placeholder, shared builds have symbol visibility, ASan runs no longer abort in g2o, and `check_all` also builds the apps.

**Plans**: TBD
**Notes**: Builds on Phase 1 (event ownership, subscriptions, lifecycle). Event pools are removed in Phase 1 (OWN-01, 2026-10-13); the Android logcat sink here pairs with OWN-06 (logger initialization order).

### Phase 6: Remote Components and Mixed-Camera Maps

**Goal**: SLAM, the viewer and pluggable components can run in separate processes or machines, and a single map can hold keyframes from both monocular and binocular measurements.
**Depends on**: Phase 1 and Phase 5 (event ownership, subscriptions and delivery modes underpin a transport)
**Requirements**: REMOTE-01, LATE-01, MIXED-01
**Success Criteria** (what must be TRUE):
  1. A viewer in a separate process receives serialized events over a chosen transport and shows the same scene as the in-process viewer, built only from event contents (references are serialized as values).
  2. The viewer shows inactive Atlas maps, receives the camera image on a separate flow, and renders a large map without per-frame immediate-mode cost.
  3. A component started mid-run (GlobalBA, LoopCloser or a remote one) builds its replica from a full-map snapshot and then follows transactions, ending equal to a replica that started with the run (a test compares them).
  4. A mono-then-stereo and a stereo-then-mono sequence run in one map without tracking loss (behaviour and bars to be designed and specced).

**Plans**: TBD
**UI hint**: yes
**Notes**: LATE-01 amends the locked user decision DEC-2026-10-10-8 and needs the user's explicit approval; MIXED-01 settles OQ 17. The UI is the Pangolin desktop viewer, not a web frontend. This is the farthest-out phase and the first candidate to defer to v2.

### Phase 7: TUM-VI Tuning and Dataset Validation

**Goal**: Every threshold flagged for TUM-VI tuning is tuned on corridor1 512 with a recorded before/after, and the library is validated on a second real dataset family, ending with ATE no worse than the recorded baselines.
**Depends on**: Phase 2, Phase 4, Phase 5 (extractor, geometry and Tracker policy change what is tuned); Phase 6 is independent but runs earlier so tuning is last, as `docs/ROADMAP.md` says ("at the very end")
**Requirements**: TUNE-01, DATA-01
**Success Criteria** (what must be TRUE):
  1. Each flagged item has a before/after result on `dataset-corridor1_512_16` for mono and stereo: local-map inlier gate (30 against 20), initialization acceptance and parallax, rescale before init BA, stereo depth cap (about 17 m), mono translation accuracy at default init, and `ShouldCreateFrame` parameters. A change is adopted only where ATE is no worse than the recorded baselines.
  2. Final ATE on the corridor sequences (mono Sim3, stereo SE3), with and without loop closing, is no worse than the recorded baselines, and `check_all` is green (the project success metric).
  3. EuRoC MH_01 runs end to end in mono and stereo (Brown-Conrady) with tracking, maps and ATE (`tools/ate.py`) reported, and TUM-VI 512x512 is benchmarked.
  4. CLAHE is available as app-side preprocessing, and the tuned defaults are recorded in the DESIGN decisions log with the baseline tables in `docs/ROADMAP.md` updated.

**Plans**: TBD
**Notes**: The recorded baselines were taken on corridor1 (reference `dataset-corridor1_1024_16`); record a 512 baseline first if the 512 numbers differ. Acceptance bars for individual thresholds are to be specced when the phase starts.

## Progress

**Execution Order:**
Phases execute in numeric order: 1 → 2 → 3 → 4 → 5 → 6 → 7 (decimal insertions in between if needed)

| Phase | Plans Complete | Status | Completed |
|-------|----------------|--------|-----------|
| 1. API Ownership and Lifetime Contracts | 23/23 | Complete    | 2026-10-27 |
| 2. Loop-Closing False-Positive Rejection | 13/13 | Complete    | 2026-11-06 |
| 3. Multi-Map and Global BA Hardening | 15/15 | Complete    | 2026-12-04 |
| 4. Feature Front-End and Geometry Robustness | 0/TBD | Not started | - |
| 5. Consumer Runtime and Platform Readiness | 0/TBD | Not started | - |
| 6. Remote Components and Mixed-Camera Maps | 0/TBD | Not started | - |
| 7. TUM-VI Tuning and Dataset Validation | 0/TBD | Not started | - |
