# Phase 2: Loop-Closing False-Positive Rejection - Research

**Researched:** 2026-10-27
**Domain:** Visual SLAM loop/merge verification inside an existing C++20 lock-free, event-driven codebase (no new external libraries)
**Confidence:** HIGH on code paths and conventions (all read this session); MEDIUM on thresholds and cost (nothing was measured, and the corridor1 data work is the plan's first job)

<user_constraints>
## User Constraints (from CONTEXT.md)

### Locked Decisions

### Loop rejection mechanism
- **D-01:** Build **both** the drift-consistency check (LOOP-04) and verify-before-publish (LOOP-03). This is option 3 of `docs/TODO.md` "TUM-VI tuning". The drift check catches the diagnosed look-alikes cheaply. Verify-before-publish catches whatever the drift check lets through, and merges need it anyway (D-09), so most of its code is shared. — **Reversibility:** reversible — both are gates with options.
- **D-02:** LOOP-04 **replaces** LOOP-02. LOOP-04 compares the Sim3 with the map's own relative pose, which covers LOOP-02's distance-against-drift bound and also catches rotation mismatches. Move LOOP-02 to Out of Scope in `.planning/REQUIREMENTS.md`, giving that reason.
- **D-03:** The drift check runs **on every candidate**: right after its Sim3 is optimized, next to the normal-consistency gate, and again on every covisible confirmation and every later query's confirmation. A look-alike must never collect confirmations or hold the pending slot. Count rejections in the LoopCloser stats (`CommonRegionStats`) the same way normal-gate rejections are counted.
- **D-04:** Keep the normal-consistency gate (`max_normal_disagreement`) **unchanged**. Retest it on corridor1 after the fix, as success criterion 4 requires. Any decision to remove it belongs to a later phase and must rest on numbers.
- **D-05:** LOOP-03 reopens an option rejected for the first round on 2026-10-09 (DEC-2026-10-09-15). The user re-chose it here. Record this in the DESIGN decisions log as `[USER DECISION] 2026-10-27`.

### Where verify-before-publish runs
- **D-06:** Verification runs **in the Mapper, on the scratch correction state**: after `CorrectWindow` / `FuseLoopPoints` / `OptimizeGraph` and before `FinishCorrection` publishes the `MapTransaction`. On failure the scratch state is dropped, nothing is committed, and no replica ever sees the bad correction. No undo or rollback transaction is needed. Cost: the Mapper stays paused while it verifies. The Mapper remains the only writer (PRINCIPLE-3).
- **D-07:** On a rejection the Mapper publishes a new **plain-data rejection event**, for example `LoopRejected { map_id, query, match, kind (loop | merge), reason, measured value }`. The header follows the "one event type per header" rule in `libs/events/include/voyahslam/events/`. The LoopCloser consumes it and drops that region, so it does not publish the same look-alike again. The event must stay plain data (DEC-2026-10-10-9, gRPC-pluggable). — **Reversibility:** costly — a new event type in the public API (version bump, voyah_jni sees it).
- **D-08:** Metric: the **share of outlier observations**. Count the observations in the corrected query window and the match window that fail the local BA's chi² test (raw distorted pixels, sigma = `sigma_px * level_scale^level`, DEC-2026-10-05-9). Reject above a bar measured on corridor1 (true loops against look-alikes, see D-14). This metric does not depend on scale or point count, so loops and merges share it. Context: bad corrections left the next local BA starting at 10⁷–10⁸ with 25–60 % outliers.
- **D-09:** MERGE-01 uses **the same check**. `MergeLocal` (`libs/slam/src/mapping/mapper_merge.cpp`) runs it on its scratch state after the welding step and before commit. It shares one bar with loops and publishes the same rejection event with `kind = merge`.

### Drift bounds and mono scale
- **D-10:** Bound shape: **floor + rate · path length**, applied separately to rotation and translation. These are new `LoopCloserOptions` fields, documented in the same comment style as the existing ones.
- **D-11:** Path length: the **trajectory length in Frame order**, the sum of distances between consecutive surviving Frames (by `FrameId`) from the match to the query, taken from the LoopCloser's replica poses.
- **D-12:** Mono: bound translation **relative to the path length** (unitless). Add a scale bound `|log s| ≤ floor + rate · path length`. Stereo uses the same formula with s = 1, so the code path is shared and only the options differ.
- **D-13:** Defaults are **measured on corridor1 and given a margin**. Log every candidate's drift residuals (rotation, translation, scale against path length) in mono and stereo. Set each default between the true returns and the look-alikes with a documented margin, and record the table in `docs/DESIGN.md`. Phase 7 may refine the defaults.
- **Acceptance anchor (from LOOP-04):** the diagnosed 2262→1587 must be rejected. The map puts the two Frames 9.2 m and 176° apart, the Sim3 claims 0.2 m and 6°, and stereo drift is about 0.1 m.

### Acceptance protocol
- **D-14:** **Re-measure the no-loop-closing baselines on current master (0.9.2) first**, before any change: full corridor1, mono and stereo, Release, `--vocabulary`. Record them next to the 2026-10-10 numbers (mono Sim3 0.341 / 0.500 m, stereo SE3 0.098 / 0.138 m). A shift in the baseline must not be read as an effect of the fix.
- **D-15:** "No worse" means running each configuration N times (about 3). **Every run with loop closing must be ≤ the worst baseline run** of the same mode. No run may lose a map to a false correction. The look-alikes listed in success criterion 1 must not be corrected, and the true return to the start room must still be corrected.
- **D-16:** Merge margins in the synthetic integration tests (`SlamTest.*MergesMaps`):
  - Change the scenario (blackout placement or a longer first segment) so that map 1 holds **≥ 2 × `atlas.min_frames_to_keep`** Frames at the loss.
  - The error ratio must be **≤ 1.25**, which is at least 20 % below the 1.5 bar, across several seeds.
  - If the one-seam structure (TODO "One merge seam leaves the absorbed map's drift open") prevents that ratio, record it in `docs/TODO.md`. Do not loosen the bar.
  - The corridor1 `--drop_frames` merge smoke must show no false merge.
- **D-17:** Rebuild the lost diagnosis with tooling:
  - The LoopCloser exposes **per-candidate records as plain data**: query, match, outcome of each gate, drift residuals, path length.
  - The Mapper exposes the outlier share of each correction it attempts.
  - The example apps (`examples/full_slam/`) write the records to CSV behind an optional flag.
  - The resulting diagnosis document is **committed under `docs/`**. The old one in `.superpowers/` was excluded from git and is lost.

### Process rules carried forward (locked)
- Loop closing stays opt-in. Flipping the default needs the user's explicit approval.
- Re-run ThreadSanitizer after every loop-closing change.
- Record each new decision in the DESIGN decisions log in the same change.
- Bump the package version for the API addition (D-07, D-17) and tell the voyah_jni side.
- Nothing is merged without the user's literal "merge and push".

### Claude's Discretion
- The exact names and fields of the rejection event and the candidate record.
- How the LoopCloser remembers rejected regions (by Frame pair or by window), and for how long.
- The exact CSV columns and the app flag name.

### Deferred Ideas (OUT OF SCOPE)
- Removing the normal-consistency gate if the drift check makes it redundant: decide in a later phase, on corridor1 numbers (D-04).
- Flipping loop closing on by default: needs the user's explicit approval after this phase (DEC-2026-10-10-1).
- RGB-D / D415 support (raised 2026-10-21): not part of this phase, not yet on the roadmap.
</user_constraints>

<phase_requirements>
## Phase Requirements

| ID | Description | Research Support |
|----|-------------|------------------|
| LOOP-01 | corridor1 outcome: look-alikes (2215-2236 vs 692-807; 3210→792; 4666→4029; 5017→2950) and opposite-facing 2262→1587 not corrected, true returns still corrected, ATE no worse than the recorded no-loop baselines (mono Sim3 0.341 / 0.500 m, stereo SE3 0.098 / 0.138 m); normal gate retested | Manual release gate (corridor1 runs). Tooling (D-17), dry-run measurement mode and the baseline re-measure (D-14) are the enabling work. See "Validation Architecture", "Back-of-envelope separation". |
| LOOP-02 | Drift-bound gate (candidate 1) | **Dropped by D-02**: subsumed by LOOP-04. The plan must move it to "Out of Scope" in `.planning/REQUIREMENTS.md` (reason: LOOP-04 compares against the map's own relative pose and also catches rotation) and fix the traceability row; keep `.planning/ROADMAP.md` and `docs/ROADMAP.md` in sync. |
| LOOP-03 | Verify-before-publish | Mapper-side check after `OptimizeGraph`, before `FinishCorrection`. **Key finding: the Mapper has no droppable scratch state; a correction edits the live map in place** (see "Critical Finding 1"). Outlier share via the existing `optimization::BundleAdjust` chi² test run with zero iterations. |
| LOOP-04 | Drift-consistency check | Pure function of (Sim3, two replica poses, path length) placed next to `Disagrees` in `common_region.cpp`; three call sites (candidate, covisible confirmation, `RefineCommonRegion`). Conventions and the exact residual formula are in "Pattern 1". |
| MERGE-01 | Hypothesis-independent false-merge check; margins widened | Same outlier-share check inside `OnMergeDetected` after the weld (note the weld removes the outliers it finds, see Pitfall 4); merge test margins via blackout/Frame-density knobs (see "Merge integration test scenarios"). |
</phase_requirements>

## Project Constraints (from CLAUDE.md)

- Read `docs/DESIGN.md` first; update it in the same change as any design decision (decisions log plus the relevant section). Pending work lives in `docs/TODO.md`; add items there whenever something is deferred.
- No locks on map data. Threads communicate only through events; each thread owns a map replica. The Mapper is the only map writer; Tracker and LoopCloser never mutate map objects.
- Frame IDs are never reused within a run; map point IDs are never reused within a map; `(map_id, id)` identifies a point.
- Google-style naming: `PascalCase` types and functions, `snake_case` variables, `snake_case_` members, `out_` prefix for non-const reference parameters.
- Layout: four libraries under `libs/<lib>/{include,src,tests}`; `voyah_events` and `voyah_algs` depend on `voyah_common` only; `voyah_slam` depends on all three. A lower layer cannot include an upper one.
- Build and test: Debug `cmake --build cmake-build-debug/build/Debug -j8`; fast loop `--target check` (825 unit tests); end of task `--target check_all` (866 tests); Release `cmake --build build/build/Release -j8`. A test taking more than 1 s goes in `libs/slam/tests/integration/`.
- Project memory (user feedback): judge work by the user's symptom first (are look-alikes corrected, is the start-room return corrected, ATE with against without); do not add extra Nyquist tests for gaps found after a phase, record them as manual release-gate steps and explain each gap in plain words.
- Process rules from CONTEXT: ThreadSanitizer after every loop-closing change; loop closing stays opt-in; nothing merged without the user's literal "merge and push".

## Summary

The mechanism the user locked in (drift check in the LoopCloser, outlier-share verification in the Mapper, a plain-data rejection event the LoopCloser consumes) fits the existing architecture cleanly: the Mapper's observable already delivers to the LoopCloser's inbox, so the new event needs no new wiring in `Slam`, and every other consumer (Tracker, GlobalBA, MapFollower, voyah_jni) already ignores event types it does not know. The drift check is a small pure function placed next to the normal gate, called at the three sites where the normal gate is already called.

One premise of D-06 is wrong and changes the plan's shape. The Mapper has no scratch copy of the map: `CorrectWindow`, `FuseLoopPoints` and `OptimizeGraph` edit the live `MapState` in place (poses, point positions, observations, removed points), and `OnMergeDetected` even moves the absorbed map into the target and erases it from `maps_` before the weld. "Drop the scratch state" therefore needs a real mechanism. The lowest-risk one is to run the whole correction on a **copy of the `MapState`** that `Active()` is temporarily redirected to, and to swap it in only if the check passes. All private Mapper functions and the existing `MapperTestAccess` tests keep working unchanged because they go through `Active()`.

The second structural fact is ordering: the bars for the drift check (D-13) and the outlier share (D-08) must be measured on a map that false corrections have not corrupted, because after the first false correction the later true returns look different (the 2026-10-09 smoke shows this). A log-only run of today's pipeline cannot give that. A **dry-run measurement mode** (detect, attempt the correction on the work copy, record the outlier share, always discard) on the uncorrected baseline map does. Plan order: build tooling and the dry run, re-measure baselines (D-14, can run beside the coding), run dry-run measurements mono and stereo, set defaults with margin, then implement and enable the gates, then the merge-margin work, then acceptance runs, docs, version bump and ThreadSanitizer.

**Primary recommendation:** Implement verification as "work on a `MapState` copy, commit by swap", measure every default in a dry-run on the uncorrected corridor1 map before enabling any gate, and treat the mono translation bound and the healthy-correction outlier share as the two numbers most likely to have thin margins.

## Architectural Responsibility Map

| Capability | Primary Tier | Secondary Tier | Rationale |
|------------|-------------|----------------|-----------|
| Drift-consistency check (LOOP-04) | LoopCloser (`voyah_slam`, `loop_closing/common_region.cpp`) | `voyah_common` Sim3/pose types | Needs the replica's poses and the candidate Sim3; cheap, so it runs before anything is published (D-03). |
| Path length along Frames in id order (D-11) | LoopCloser replica (`tracking::MapReplica`) | — | Replica holds `keyframes_` as a `std::map<FrameId, ...>` ordered by id; it needs a range accessor (only `keyframe_ids()`, a full copy, exists today). |
| Outlier-share verification (LOOP-03, MERGE-01) | Mapper (`mapper_loop.cpp`, `mapper_merge.cpp`) | `voyah_algs` `optimization::BundleAdjust` | Only the Mapper writes the map and only it sees the corrected poses/points before publication (D-06). |
| Rollback of a rejected correction | Mapper (work copy of `MapState`) | — | Corrections edit live state; copy-and-swap keeps the Mapper the only writer and publishes nothing for a rejection. |
| Rejection event (`LoopRejected`) | `voyah_events` header; produced by Mapper, consumed by LoopCloser | Tracker/GlobalBA/followers ignore it | Plain data, one type per header, gRPC-pluggable (DEC-2026-10-10-9). |
| Remembering rejected regions | LoopCloser (private state) | Mapper (guard against repeats already queued) | Prevents republishing the same look-alike; see Pitfall 9. |
| Candidate records / outlier share for CSV | LoopCloser and Mapper publish plain data | Example apps write CSV | Apps read only event contents (architecture rule); no pointers into map objects. |
| Merge test margins | `libs/slam/tests/integration/slam_test.cpp` scenario knobs | `KeyFrameOptions` | Scenario change only; no production-code change. |

## Standard Stack

No new external libraries. Everything needed is in the repository already. [VERIFIED: code read this session]

### Core (in-repo components to reuse)
| Component | Location | Purpose | Why standard |
|-----------|----------|---------|--------------|
| `optimization::BundleAdjust` | `libs/algs/include/voyahslam/optimization/bundle_adjustment.h` | chi² outlier test used by local BA, merge weld and global BA | The same threshold and sigma model as the local BA, as D-08 requires. Defaults quoted below. |
| `detail::BaObservationOf` | `libs/slam/src/mapping/mapper_internal.h:44-60` | Builds a `BaObservation` (distorted pixel, sigma = sigma_px · level_scale^level, right_x for stereo) | Same builder the local BA and the weld use. |
| `geometry::Sim3`, `Compose`, `Inverse` | `libs/common/include/voyahslam/geometry/sim3.h` | Sim3 algebra | Convention quoted below. |
| `CommonRegionStats` / `NormalRejection` | `libs/slam/include/voyahslam/loop_closing/common_region.h:106-123` | Pattern for gate-rejection records and counters | New drift rejections mirror them. |
| `events::EventNode::AddObserver` | `libs/events/include/voyahslam/events/event_node.h` | Event wiring | Mapper to LoopCloser already wired in `slam.cpp:34`. |
| `tools/ate.py` | `tools/ate.py` | ATE of a `--trajectory_out` file against TUM-VI mocap, `--align sim3|se3`, `--map ID` | The tool behind every recorded number. |

**Verbatim values** (needed by the plan; each read this session):

- `bundle_adjustment.h:26-27`: `double huber_chi2 = 5.991;    ///< Mono kernel delta^2 and outlier test (2 dof, 95 %).` and `double stereo_chi2 = 7.815;   ///< The same for stereo (u_l, v_l, u_r) (3 dof, 95 %).`
- `bundle_adjustment.h:58`: `/// chi2 <= huber_chi2 (mono) / stereo_chi2 (stereo) && depth > 0 (stereo: in both cameras).` (the meaning of `BaResult::inlier`)
- `mapper_quality.cpp:417-422`: the local BA sets only `ba_options.robust_iterations = options.ba_robust_iterations;`, `ba_options.iterations = options.ba_iterations;` and `ba_options.should_stop = ...`; it does **not** override `huber_chi2` / `stereo_chi2`, so the BA defaults above are the local BA's outlier test. Sigma comes from `options_.fuse.sigma_px, options_.fuse.level_scale` (`mapper_quality.cpp:395-397`; `fuse_matcher.h:32-33`: `double sigma_px = 1.0;` and `double level_scale = 1.2;`).
- `common_region.h:59`: `double max_normal_disagreement = 0.5;`; `common_region.h:63-64`: `size_t required_coincidences = 3;` and `size_t max_unconfirmed_queries = 2;`; `common_region.h:27`: `size_t min_map_frames = 12;`.
- `mapper.h:68`: `size_t min_frames_to_keep = 10;`; `mapper.h:70`: `size_t merge_window = 25;`.
- `event_types.h:10-17`:
  ```
  enum class EventType : uint8_t {
      MapTransaction,  // every Mapper change (map_transaction.h)
      LoopDetected,
      FrameTracked,
      InitializationMeasurement,
      GlobalBAFinished,
      TrackingLost,  // keep last: consumers size per-type tables by it
  };
  ```
- `sim3.h:10-11`: `/// Similarity transform S_ab: maps points from frame b to frame a, x_a = scale · R · x_b + t.`; `Compose(a, b)` is `Sim3{a.scale * b.scale, a.R * b.R, a.scale * (a.R * b.t) + a.t}` ("applies b first, then a", `sim3.h:22-25`).
- `rigid_transformation.h`: `T_ab` maps frame b to frame a; `operator*` is "this ∘ other: applies other first".
- Version: `CMakeLists.txt:2` `project(voyah_slam VERSION 0.9.2)`; `conanfile.py:21` `version = "0.9.2"`; `README.md` lines 126, 142, 203 mention `voyahslam/0.9.2`.

### Supporting
| Component | Purpose | When to use |
|-----------|---------|-------------|
| `TrajectoryWriter` (`examples/full_slam/full_slam_common.h:~185-225`) | Pattern for an app-side event consumer: own `AsyncObserver` inbox, `Poll()` on the main thread each frame, wire before `Start()` | Model for the CSV writer (D-17). |
| `MapperTestAccess` / `LoopCloserTestAccess` (`libs/slam/tests/test_access.h`) | Tests reach private state | All new test hooks go here, not into public headers. |
| `LoopScene` / `MergeScene` / `Harness` (`libs/slam/tests/loop_closing/loop_closer_test.cpp`) | Synthetic scenes with `Revisit::Opposite`, drift `Sim3`, `WithoutNormalGate()` helper | Extend with a same-heading look-alike revisit and `WithoutDriftGate()`. |
| `MapperLoopTest` / `MapperMergeTest` (`libs/slam/tests/mapping/mapper_test.cpp`, ~3517-3880 and ~4551-4990) | Mapper correction and merge scenes with `ExpectReplicaConsistent()` | Base for rejection tests. |

### Alternatives Considered
| Instead of | Could Use | Tradeoff |
|------------|-----------|----------|
| Work copy of `MapState` | Undo journal of poses, positions, observations, removed points | Journal is cheaper in memory but `Replace`/`RemovePoint`/`covisibility.Remove` edit many structures (`mapper_quality.cpp:177-199`); error-prone. Use the copy; fall back to a journal only if the measured copy cost is unacceptable. |
| Zero-iteration `BundleAdjust` for the outlier share | Hand-written reprojection loop with `ProjectPixel` | Hand-rolling risks drifting from the local BA's test (stereo right row, depth gate, sigma). Reuse the BA. |
| One new Mapper event with an `accepted` flag (a "verdict") | `LoopRejected` only | D-07 names a rejection event; a verdict event would also let apps see the outlier share of accepted corrections (D-17). See Open Question 1. |

**Installation:** none.

## Package Legitimacy Audit

No external packages are installed or recommended by this phase. Audit not applicable. `slopcheck`/`package-legitimacy` not run because there is nothing to check.

**Packages removed due to [SLOP] verdict:** none
**Packages flagged as suspicious [SUS]:** none

## Architecture Patterns

### Critical Finding 1: corrections edit the live map in place

[VERIFIED: libs/slam/src/mapping/mapper_loop.cpp:157-189, 192-220, 251-343; mapper_merge.cpp:86-104, 176-234; mapper_quality.cpp:177-199]

- `CorrectWindow` writes `Active().map_points.Position(point) = ...` and `FindKeyFrame(...)->mutable_pose() = ...` directly (`mapper_loop.cpp:182-186`).
- `FuseLoopPoints` calls `Replace` / `FuseInto`, which remove points and change `Active().covisibility` and counters.
- `OptimizeGraph` overwrites every Frame pose and every point position (`mapper_loop.cpp:327-342`).
- `OnLoopDetected` also does `corrected->map_epoch = ++Active().map_epoch;` (line 62) before any of it.
- "Scratch state" in the code means only `added_keys_`, `replaced_`, `losers_`, `touched_` (`ResetTransactionScratch`, `mapper.cpp:623-628`), the bookkeeping of one transaction, not a copy of the map.
- `OnMergeDetected` is worse: `AbsorbMap` moves the absorbed map's Frames into the target (`mapper_merge.cpp:209`: `slot = std::move(state->keyframes[i]);`), then `maps_.erase(absorbed_id); active_ = target_id; active_state_ = &target;` (lines 101-103).

Consequence: D-06's "scratch state is dropped, nothing is committed" has to be built. Recommended mechanism:

1. Before the first mutation in `OnLoopDetected`, make `MapState work = Active();` (copy; `Frame` has defaulted copy, `mapper.h`'s `MapState` is an aggregate of standard containers, `MapPointStorage` has no user-declared special members, measurements are `shared_ptr<const ...>`: [VERIFIED: frame.h:25-34, map_point_storage.h:16-60]).
2. Point `active_state_` at `work` (a small RAII guard that restores it on every exit path). Every Mapper function goes through `Active()` (`mapper.h:343-350`), so `CorrectWindow`, `FuseLoopPoints`, `OptimizeGraph`, `FinishCorrection` and all `MapperTestAccess` callers are unchanged.
3. After `OptimizeGraph` (and before `AddLoopEdge`/`FinishCorrection`, or right after it; both are before `Notify`), compute the verdict. Accept: move `work` into the live state (`*live = std::move(work)`), restore the pointer, publish as today. Reject: let `work` die, publish `LoopRejected`, and undo the one external side effect, `num_transactions_built_` (see Pitfall 2).
4. For merges copy both `absorbed` (the active map) and the target, run `AbsorbMap(work_absorbed, work_target)` on the copies, run steps 2-6 with `active_state_ = &work_target`, and only on accept `target_it->second = std::move(work_target); maps_.erase(absorbed_id); active_ = target_id; active_state_ = &target_it->second; current_map_id_.store(...)`. `num_keyframes(target_id)` / `num_target_points` (lines 97-99) must be read before the swap.

Cost is O(map) per attempt: a copy of Frames (each holds a `BowVector` and `FeatureVector`; the DESIGN notes about 22 KB of `BowVector` per Frame: docs/TODO.md "FrameDatabase duplicates each Frame's BowVector"), points and the covisibility index. It is paid only on a published loop or merge (rare; corrections already take 229-2452 ms, DESIGN smoke tables). Whether the copy is acceptable (time and a transient memory peak on a 1800-Frame stereo map, where peak RSS with global BA is already 4.23 GB) is **unmeasured** [ASSUMED]; the plan must time it on a full corridor1 map before committing to the design, with the journal as the fallback.

### Critical Finding 2: measure in a dry run, not by logging the current pipeline

[CITED: docs/DESIGN.md "Smoke, fix round 1" bullets, lines ~2888-2900]. After the first false correction the map is rotated and the later true returns are measured in a corrupted map (the normal gate then rejected 70-188 true-return candidates per run). Drift residuals and outlier shares of true loops and look-alikes must therefore be recorded on the **uncorrected** map. Recommended measurement mode (a Mapper option, off by default): on every `LoopDetected` run the correction on the work copy, record the outlier share (before and after), and **always discard**; the LoopCloser keeps detecting on the unchanged map, so every true return and every look-alike produces a record. The dry-run verdict must not feed the LoopCloser's rejected-region memory (or the true returns would be suppressed), so give it its own reason value or a `dry_run` flag and let the LoopCloser ignore it. This mode is the only way to get D-08's "bar measured on corridor1 (true loops against look-alikes)" cleanly.

### System Architecture Diagram

```
 Tracker ──FrameTracked──► Mapper ──MapTransaction──► Tracker / LoopCloser replica / GlobalBA / apps
                              ▲   │
                              │   └─(NEW) LoopRejected ──────────────► LoopCloser inbox (others ignore it)
                              │                                          │ drops region, remembers it
   LoopDetected (loop or      │                                          ▼
   merge; plain data) ◄───────┴──── LoopCloser ◄── MapTransactions applied on receipt to its AtlasReplica
                                         │
                                         ▼ per query: DetectNBestCandidates → DetectCommonRegion
        for each candidate (loop: same map; merge: other map)
          BoW ≥20 → RANSAC ≥15 → coarse proj ≥50 → OptimizeSim3 ≥20 → proj ≥80
             → (NEW) DRIFT GATE [loops only] → normal gate [loops only]
             → covisible confirmations (each: proj ≥30, (NEW) drift, normals)
          ConfirmPending on later queries: RefineCommonRegion → (NEW) drift → normals
          3 confirmations → PublishLoop → LoopDetected
                                         │
   Mapper.OnLoopDetected / OnMergeDetected (Mapper thread, the only writer)
          guards (active map, Frames alive, Sim3 valid, not already closed)
          work = copy of MapState(s)  ◄── (NEW)
          CorrectWindow → FuseLoopPoints → [merge: ReRoot, Weld, MoveRest] → OptimizeGraph
          (NEW) outlier share over query + match windows, chi² from BundleAdjust
              ├─ share ≤ bar → swap work in, AddLoopEdge, FinishCorrection, publish MapTransaction
              └─ share > bar → drop work, publish LoopRejected, undo transaction count
```

### Recommended Project Structure (touch points)

```
libs/events/include/voyahslam/events/
  loop_rejected.h            # NEW, one type per header (loop_detected.h is the model)
  event_types.h              # add enumerator BEFORE TrackingLost
  events.h                   # include the new header
libs/slam/include/voyahslam/loop_closing/common_region.h
                             # LoopCloserOptions: drift bounds; DriftResidual, DriftRejection,
                             #   CandidateRecord; CommonRegionStats::drift_rejections
libs/slam/src/loop_closing/common_region.cpp   # MeasureDrift next to Disagrees; 3 call sites
libs/slam/src/loop_closing/loop_closer.cpp     # LogDriftRejections; LoopRejected handling; memory
libs/slam/include/voyahslam/tracking/map_replica.h
                             # a range/path accessor over keyframes_ (and -Wswitch case for the new type)
libs/slam/src/mapping/mapper_loop.cpp          # work copy + verification in OnLoopDetected
libs/slam/src/mapping/mapper_merge.cpp         # same in OnMergeDetected (after WeldWindows)
libs/slam/include/voyahslam/mapping/mapper.h   # LoopCorrectionOptions: outlier-share bar, dry run
vizualization/src/scene_state.cpp              # -Wswitch: new case (no behaviour)
examples/full_slam/full_slam_common.h + 2 apps # CSV flag and writer
docs/DESIGN.md, docs/TODO.md, docs/ROADMAP.md, README.md, CLAUDE.md (test counts), version files
```

### Pattern 1: drift residual (LOOP-04)

**What:** Compare the Sim3 the loop claims with the pose the map already holds. `S_query_match` has x_query = S · x_match in camera coordinates (`loop_detected.h`; `PublishLoop` builds it as `Compose(region.S_last_world, ToSim3(match_keyframe->T_cw.Inverse()))`, `loop_closer.cpp:242`). The map's own relative pose is `M = T_cw(query) · T_cw(match)⁻¹` (scale 1, maps the match camera to the query camera). The residual in the match camera's frame is `E = M⁻¹ ∘ S_query_match`.

Algebra (derived this session from `Compose`'s definition; unit test it): with `Compose(a, b).t = a.scale·a.R·b.t + a.t`, `E.R = R_Mᵀ R_qm`, `E.scale = s` and `E.t = R_Mᵀ (t_qm − t_M)`. So `‖E.t‖ = ‖t_qm − t_M‖`: how far apart the loop and the map place the match camera, in query-camera coordinates and the query map's units. `acos((trace(E.R) − 1)/2)` is the rotation disagreement, `|log E.scale|` the scale disagreement (0 for stereo, where `FixesScale` sets scale 1: `common_region_internal.h:20-23`, `common_region.cpp:219-221`).

**When to use:** loops only (`replica.map_id() == match_replica.map_id()`), the same guard `Disagrees` uses (`common_region.cpp:147`). A merge relates two unrelated worlds, so no drift check applies to it (matches `docs/TODO.md` line 729-730).

```cpp
// Source: derived from geometry/sim3.h and rigid_transformation.h (read this session); unit-test before use.
struct DriftResidual {
    double rotation_rad = 0.0;   // angle of E.R
    double translation = 0.0;    // ||E.t||, query map units
    double log_scale = 0.0;      // |log s|, 0 for stereo
    double path_length = 0.0;    // map units, Frame order (D-11)
};

DriftResidual MeasureDrift(const geometry::Sim3& S_query_match,
                           const geometry::RigidTransformation& T_cw_query,
                           const geometry::RigidTransformation& T_cw_match, double path_length) {
    const geometry::RigidTransformation M = T_cw_query * T_cw_match.Inverse();
    const geometry::Sim3 E = geometry::Compose(ToSim3(M.Inverse()), S_query_match);
    const double c = std::clamp((E.R.trace() - 1.0) / 2.0, -1.0, 1.0);
    return {std::acos(c), E.t.norm(), std::abs(std::log(E.scale)), path_length};
}
// bound (D-10): residual <= floor + rate * path_length, separately for rotation and translation;
// D-12 adds |log s| <= floor + rate * path_length (stereo: always 0, same code path).
```

**Where it is called (D-03).** Next to each `Disagrees(...)` call in `common_region.cpp`, so a rejected candidate does `continue` and the next candidate can still win:
1. `VerifyCandidates`, step 4 (`:445-450`), with `optimized->S_12` as `S_query_match`.
2. Each covisible confirmation (`:471-476`). **Redundancy note:** a neighbour's Sim3 is `T_neighbour,query` conjugated onto the query's, so its rotation angle and `|log s|` equal the candidate's and its translation differs only by lever arm; this call is nearly free and rarely changes the outcome, but D-03 asks for it and it keeps rejection counts uniform.
3. `RefineCommonRegion` after the refined Sim3 (`:552-566`): this one is not redundant (the Sim3 is re-optimized on new matches).

Rejections are collected like `normal_rejections` (`CommonRegionStats::normal_rejections`, logged by `LogNormalRejections`, `loop_closer.cpp:226-232`): add `drift_rejections` and a `LogDriftRejections`.

**Path length (D-11).** Sum of camera-centre distances (`T_cw.Inverse().translation()`) between consecutive Frames with ids in `[min(match, query), max(match, query)]` in the query's replica map. The replica stores `std::map<map::FrameId, ReplicaKeyFrame> keyframes_` (`map_replica.h:183`), so a `lower_bound` walk is natural; the only existing accessor, `keyframe_ids()`, copies every id (`map_replica.h:110-115`). Add a small range accessor rather than calling it per candidate. Caveats, both [ASSUMED] to be harmless but to be stated in DESIGN: (a) after a merge the two maps' Frame ids interleave (`mapper.h:317-321` comment), so id order is no longer trajectory order in the merged map and the sum over-counts (a looser bound, i.e. the safe direction for true loops); (b) culled Frames shorten the polyline (a stricter bound).

**Mono units.** In mono the map's unit is arbitrary, so a floor in metres is meaningless; D-12 makes translation relative to path length. Open Question 3 asks how to express the mono floor.

### Pattern 2: outlier share by an evaluate-only BundleAdjust (LOOP-03, MERGE-01)

`BundleAdjust` computes `chi2` and `inlier` for every edge at the end, and with `robust_iterations = 0` and `iterations = 0` both passes return early (`run_pass` returns true when `iterations == 0`, `bundle_adjustment.cpp:319-323`), so the result holds the chi² of the input estimates, with no optimization [VERIFIED by reading `bundle_adjustment.cpp:339-409`; not executed: confirm with a unit test in the first measuring wave]. All keyframes can be marked `fixed`; `IsValid` does not require a free Frame (`:152-191`).

Build the problem exactly like `WeldWindows` (`mapper_merge.cpp:289-368`) but with: frames = query window (`correction.frames`) ∪ match window (`MatchWindow(match)`); points = alive points observed by those Frames; observations = those Frames' observations only, via `detail::BaObservationOf(measurement, feature, k, p, options_.fuse.sigma_px, options_.fuse.level_scale)`. Share = `count(!inlier) / observations.size()`. Because it is the BA's own flag, a stereo observation (`right_x` set) uses 7.815 and a mono one 5.991.

```cpp
// Source: bundle_adjustment.h:22-32 (options), mapper_merge.cpp:289-368 (problem build pattern).
optimization::BundleAdjustmentOptions evaluate_only;
evaluate_only.robust_iterations = 0;
evaluate_only.iterations = 0;
const optimization::BaResult r = optimization::BundleAdjust(problem, evaluate_only);
if (!r.success) { /* treat as "cannot verify": policy decision, see Open Question 5 */ }
size_t outliers = std::count(r.inlier.begin(), r.inlier.end(), false);
const double share = static_cast<double>(outliers) / static_cast<double>(r.inlier.size());
```

Two cautions the plan must carry:
- **Healthy windows already have outliers.** The DESIGN smoke table gives a healthy next-local-BA initial cost median of 1.4-1.8·10⁴ against 10⁷-10⁸ for bad corrections [CITED: docs/DESIGN.md:2863-2864, TODO.md:693]. The healthy per-observation share has never been recorded, and a sum that large over a few thousand observations suggests a non-trivial baseline [ASSUMED]. Record the share **before** the correction (same windows, live map) and **after**, and decide the bar from both; an absolute bar is only safe if the dry run shows clean separation.
- **The merge weld removes its own outliers.** `WeldWindows` deactivates outlier edges after its robust stage and removes those observations (`mapper_merge.cpp:351-364`). A share computed after the weld under-reports. For merges, use the weld's own `num_outliers / observed.size()` (both already computed there; return them from `WeldWindows`), or evaluate once before the weld. D-09 says "after the welding step"; this is the way to do that and still measure something.

### Pattern 3: the rejection event and the LoopCloser's memory

Event conventions [VERIFIED: loop_detected.h, event_types.h, global_ba_finished.h, events.h]:
- One struct per header under `libs/events/include/voyahslam/events/`, deriving from `Event`, constructor passes its `EventType`; plain data only; no virtuals (`Event`'s destructor is protected, non-virtual). `Event::map_id` is set by the producer before `Notify`.
- Add the enumerator **before `TrackingLost`** (`event_types.h:16` "keep last: consumers size per-type tables by it"); `vizualization/include/voyahviz/scene_state.h:92-93` sizes its table as `static_cast<size_t>(EventType::TrackingLost) + 1`.
- Exhaustive switches with no `default` that will warn (`-Wswitch`) and need a case: `MapReplica::Apply` (`map_replica.h:205-216`) and `SceneState` (`vizualization/src/scene_state.cpp:21-44`). Switches with a `default` need nothing: `Mapper::ApplyEvent` (`mapper.cpp:115-145`), and voyah_jni's `DeliverEvent` ends `default: break;  // other event types are marshalled by later plans` (`../voyah_jni/native/src/event_marshal.cpp:401-402`), so the binding is unaffected until it chooses to marshal the type.
- Add the include to `events.h`.
- No new wiring: `Slam` already has `mapper_.AddObserver(loop_closer_.inbox())` (`slam.cpp:34`), so `LoopRejected` reaches the LoopCloser. The same publication also lands in the Tracker, GlobalBA, follower and viewer inboxes, all of which filter on `MapTransaction` (`tracker.cpp:110`, `global_bundle_adjuster.cpp:71`, `map_follower.cpp:28`, `loop_closer.cpp:80`) or ignore other types; the LoopCloser's `ApplyEvent` filter (`loop_closer.cpp:80`) is where to add the new case.
- Suggested fields (names are discretionary): `query_map_id`, `match_map_id`, `query_frame`, `match_frame`, `kind` (`Loop` | `Merge`), `reason` (`OutlierShare`, plus a `DryRun` value or flag), `measured` (share), `bar`, `num_observations`.

LoopCloser memory (discretionary; recommendation): on `LoopRejected`, store the pair as sets, not a single (query, match) pair, because a look-alike persists over many consecutive queries (2215-2236 against 692-807) and each new query would otherwise rebuild three confirmations and republish. Suppress a candidate when `candidate.match ∈ window(rejected match)` and `candidate.query ∈ {rejected query} ∪ Covisible(rejected query)` (evaluated on the replica at test time). Apply it in `DetectRegions` by `erase_if` on `candidates.loop` / `candidates.merge` before `DetectPending`, which also skips the RANSAC work. Do not tie it to the map epoch: whether a place pair is a look-alike is a property of the world, not of the correction state, and `LoopDetected` already carries no epoch (docs/TODO.md:646-648, "geometrically sound" ruling 2026-10-11). Bound the memory (a FIFO of a few hundred entries) so a long run cannot grow it without limit. Also reset `last_loop_epoch_` on a rejection: it exists so that a repeat found at the same epoch is published with `priority = false` (`loop_closer.cpp:260-262`); after a rejection nothing changed and the next loop is not a repeat of an applied one.

### Pattern 4: tooling for D-17

- LoopCloser: today `CommonRegionStats` holds the **maximum per gate across all candidates of a detection** (`common_region.h:114-123`; `VerifyCandidates` takes `std::max` per gate, `common_region.cpp:375, 412, 424, 431, 441`), not a per-candidate record. D-17 needs a per-candidate record, so `VerifyCandidates` and `RefineCommonRegion` must build one `CandidateRecord` per candidate or confirmation: query, match, match map, kind, stage reached (first failing gate), `bow_matches`, `ransac_inliers`, `coarse`, `optimized`, `projection`, normal share and pairs, `DriftResidual`, outcome. Plain data, no pointers.
- Frame ids are **not** image indices. `next_frame_id_` advances once per created Frame (`mapper.cpp:541`), so FrameId 700 is not image 700. The DESIGN smoke table is in dataset image indices ("Loop frames are dataset frame indices (query → match)", DESIGN:2858-2859). Include the Frames' **timestamps** (`keyframe->measurement()` timestamp) in the records and let the app map a timestamp to the image index (the reader has `reader.timestamp(i)`), or the success criteria cannot be checked against the records.
- Publication: the architecture reads the map only through events. Recommended: an opt-in diagnostic event or option on the LoopCloser (default off, so no cost and no events to the Mapper's inbox unless enabled) and the Mapper's `LoopRejected` (plus the outlier share in the existing `Loop corrected:` / `Map ... merged` info log lines for accepted attempts, `mapper_loop.cpp:95-100`, `mapper_merge.cpp:164-172`). Whether to also publish a verdict for accepted corrections is Open Question 1.
- App side: copy `TrajectoryWriter`'s shape (own `AsyncObserver`, `Poll()` each frame, wired before `Start()` with `slam.loop_closer().AddObserver(...)` / `slam.mapper().AddObserver(...)`; `Slam` exposes `loop_closer()` and `mapper()`, `slam.h:77-79`). Flag plumbing: `Options` struct, `ParseOptions` (arg loop and the usage string) in `full_slam_common.h:36-137`; both apps parse through it. A mapper subscription delivers every `MapTransaction`; the writer must release them each poll (the follower and the viewer already subscribe to the Mapper the same way).

### Merge integration test scenarios (D-16)

[VERIFIED: libs/slam/tests/integration/slam_test.cpp:1477-1502, 1541-1570, 1655-1713, 1751-1781]
- Scenario: `MergeLoopOptions()` = `LoopOptions()` with `turn_deg = 600.0` and `num_frames = 401` (1.5° per frame, 20 Hz). `constexpr Blackout kMergeBlackout{.begin = 140, .end = 165};` (`:1493`). Tracker `recently_lost_seconds = 1.0` (`MergeTrackerOptions`). Runs are `lock_step`.
- The bar: `EXPECT_LE(merged.frames_rms, 1.5 * baseline.frames_rms);` (`:1686`) over seeds 1-3 in both tests (`:1754`, `:1771`).
- Why map 1 is thin: Frames come from `KeyFrameOptions`, whose first member is `double max_interval = 1.0;  ///< Seconds since the last Frame that force a candidate.` (`keyframe_decision.h:10`); at 20 Hz that is one Frame per ~13 frames in this scene, so 140 frames give 10-11 Frames. `MapperOptions::keyframe` is the knob (`mapper.h:75`).
- Knobs to get map 1 ≥ 20 Frames at the loss (D-16), **none yet tried**: (a) lower `mapper_options.keyframe.max_interval` (more Frames in both maps, same blackout); (b) a later blackout together with a longer sequence/more turn so map 2 still reaches `min_map_frames` (12) and still revisits map 1's area (the prior attempt at 160-185 gave ratios up to 4.84 mono and 1.61 stereo, DESIGN:2733-2738, because map 2's own open-loop drift is not closed); (c) both. Sweep a handful of (interval, blackout) points over seeds 1-5 before fixing the constants; the test already records `frames_before`, `frames_after`, `rms_ratio` as properties (`:1695-1711`). The 1.25 target may be blocked by the one-seam structure (TODO:632-638); D-16 says record it in `docs/TODO.md` and do not loosen the bar.
- These tests use `PlaceVocabulary()` and the real threaded `Slam`; they are integration tests (> 1 s) and belong in `libs/slam/tests/integration/`.

### Anti-Patterns to Avoid
- **Re-running the correction on the live map and "undoing" it with a compensating transaction.** D-06 forbids it and it is wrong for replicas that already applied the first one.
- **Measuring defaults in a normal (correcting) run.** Corrupted maps pollute later records (Critical Finding 2).
- **Skipping `num_transactions_built_` bookkeeping.** `mapper.h:223-225` documents "every one is published"; `slam_test.cpp:1865-1872` compares it to the stuck observer's pending count.
- **Putting the drift check in the Mapper.** It would run after the LoopCloser has spent three confirmations and a published event on a look-alike; D-03 wants it in the LoopCloser.
- **Making rejection depend on the map epoch.** See Pattern 3.

## Don't Hand-Roll

| Problem | Don't Build | Use Instead | Why |
|---------|-------------|-------------|-----|
| chi² outlier test of reprojection | Own projection/residual loop | `optimization::BundleAdjust` with zero iterations | Same thresholds (5.991 mono, 7.815 stereo), same depth gate, same stereo right-row, same sigma model as local BA (D-08). |
| BA observation construction | Own pixel/sigma/right-x extraction | `detail::BaObservationOf` (`mapper_internal.h:44-60`) | Shared by local BA, weld and global BA. |
| Sim3 algebra | Own composition/inverse | `geometry::Compose`, `Inverse`, `Apply` | Convention already tested; the residual formula depends on it. |
| Rollback of a rejected correction | A journal of every edit | Copy of `MapState`, swap on accept | `Replace`, `RemovePoint`, `covisibility.Remove`, `AddLoopEdge`, re-parenting all edit live structures. |
| Event delivery and wiring | A callback or shared flag from Mapper to LoopCloser | A plain-data event over the existing Mapper→LoopCloser subscription | Principle: threads talk only via events; gRPC-pluggable (DEC-2026-10-10-9). |
| Rotation angle from two rotations | Euler decomposition | `acos((trace(R) − 1)/2)` of the relative rotation (clamped) | Gimbal-free; one scalar is all the bound needs. |
| CSV/diagnostic table in the apps | A second logging path | A `TrajectoryWriter`-style event consumer | Apps read events only. |

**Key insight:** the phase is gating and measuring, not new geometry. Every numerical primitive already exists; the risk is in placement, rollback and calibration.

## Common Pitfalls

### Pitfall 1: "scratch state" is the live map
**What goes wrong:** Verification hook is added after `OptimizeGraph` as D-06 says, a reject path returns early, and the Mapper keeps a half-corrected map that no replica has seen (poses moved, points fused, epoch incremented); the next transaction publishes deltas on top of state the replicas do not have.
**Why it happens:** `OnLoopDetected` increments `Active().map_epoch` and every step writes through `Active()`.
**How to avoid:** work on a `MapState` copy via `active_state_` redirection and swap on accept (Critical Finding 1). Test: after a rejection the live `MapState` equals its pre-attempt content (poses, positions, epoch, observation counts).
**Warning signs:** `ExpectReplicaConsistent()` failing after a rejected attempt; replicas disagreeing with the Mapper.

### Pitfall 2: the transaction counter and the epoch
**What goes wrong:** `CreateTransaction()` increments `num_transactions_built_` (`mapper.cpp:413`) and `OnLoopDetected` creates the transaction before the steps. A dropped one breaks "every one is published" (`mapper.h:223-225`) and tests that compare it to the delivered count (`slam_test.cpp:1865-1872`).
**How to avoid:** on reject `num_transactions_built_.fetch_sub(1)` (or create the transaction after the verdict and fill it from the work copy); the live `map_epoch` is untouched if the increment happened on the copy.

### Pitfall 3: measuring on a corrupted map
**What goes wrong:** defaults set from a normal corridor1 run, whose later records come from a map a false loop already broke, put the bounds in the wrong place (DESIGN:2894-2897).
**How to avoid:** dry-run mode (Critical Finding 2); never set a default from a run in which a correction was committed.

### Pitfall 4: the weld erases the evidence
**What goes wrong:** a post-weld outlier share of a false merge looks clean because `WeldWindows` already removed the outlier observations (`mapper_merge.cpp:351-364`).
**How to avoid:** use the weld's pre-removal share (return it from `WeldWindows`), or evaluate-only before the weld; verify on corridor1 with a known false merge (the bar for merges is shared with loops by D-09, so check it holds for the weld's quantity too).

### Pitfall 5: the healthy outlier share is unknown
**What goes wrong:** a bar chosen from the "25-60 %" bad-correction figure rejects true loops whose windows already carry 10-20 % outliers [ASSUMED], or admits bad ones.
**How to avoid:** log the share before and after for every attempt in the dry run; prefer a bar on the increase if the absolute values overlap; keep the bar an option.

### Pitfall 6: rotation does not catch same-heading look-alikes
**What goes wrong:** the look-alikes keep their heading, so their rotation residual is small and only the translation (and, weakly, the scale) separates them. In mono the translation bound is the only discriminator and its units are arbitrary.
**How to avoid:** expect translation/path to carry the decision; the opposite-facing 2262→1587 is caught by rotation (176° against 6°). See the separation table; treat mono as the risky half.

### Pitfall 7: Frame ids are not image indices
**What goes wrong:** CSV columns in `FrameId` cannot be compared with the documented look-alike pairs (image indices).
**How to avoid:** timestamps (and the image index in the app) in every record.

### Pitfall 8: synthetic loops have a large relative drift
**What goes wrong:** defaults tuned to corridor1 (small drift per metre, long paths) reject the true synthetic loops of `SlamTest.{Mono,Stereo}ClosesLoop` and the unit scenes (path about one lap of a 1.5 m circle, about 9.4 m; the Mapper test scene drifts about 0.5 m and 4° over its loop; `mapper_test.cpp:3548-3550`, DESIGN:2837-2840 gives mono scale drift 0.7-5.5 %).
**How to avoid:** the floor terms must admit these (the floor dominates for short paths); run `SlamTest.*ClosesLoop` and `LoopCloserTest.DetectsLoopAfterThreeConfirmations` with the default options after setting defaults; add the new options to `LoopCloserOptionsTest.OrbSlam3Defaults` (`loop_closer_test.cpp:1640-1670`) under a "not ORB-SLAM3" comment.

### Pitfall 9: rejection storms
**What goes wrong:** the LoopCloser needs only ~55 ms per query (DESIGN:2537) while a rejected correction costs the Mapper seconds (copy + correction + BA evaluation). While the Mapper verifies, the LoopCloser keeps detecting the same look-alike, publishes again after three more queries, and `IsClosedLoop` (`mapper_loop.cpp:129-155`) does not dedupe a loop that was never closed, so each queued repeat repeats the whole expensive rejection.
**How to avoid:** the LoopCloser memory (Pattern 3) and a small Mapper-side "recently rejected" check at the top of `OnLoopDetected`/`OnMergeDetected` (query ∈ rejected query's covisible set, match ∈ rejected match window) before any copy; bound both.

### Pitfall 10: ids of merged maps
**What goes wrong:** D-11's id-ordered path length over-counts after a merge (ids interleave). Harmless in direction (looser) but it should be stated, and a test of path length on an interleaved map avoids a surprise.

### Pitfall 11: new `EventType` consequences
**What goes wrong:** placing the enumerator after `TrackingLost` breaks `SceneState`'s table size; forgetting a case in `MapReplica::Apply` / `SceneState` is a `-Wswitch` build break; viewer tests that count event types may need a line.
**How to avoid:** insert before `TrackingLost`; build all targets (`check_all` plus the viz tests) after the header change.

### Pitfall 12: version and ABI
**What goes wrong:** new fields in `LoopCloserOptions` / `LoopCorrectionOptions` and a new enumerator change struct layout and enum values; DESIGN's own rule says only "an additive or behavior-only change gets a patch version" and justified 0.9.2 by "No class layout changes" (DESIGN:3590), and also says "the next minor is reserved".
**How to avoid:** ask the user (Open Question 6) before the version task; update `CMakeLists.txt:2`, `conanfile.py:21`, `README.md` (3 places), `docs/DESIGN.md` layout/decisions rows, CLAUDE.md test counts, and tell the voyah_jni side (`../voyah_jni/docs/voyahslam-0.9-api.md`).

### Pitfall 13: timing sensitivity of corridor1 runs
**What goes wrong:** the Mapper is threaded and the apps run with `--rate=0`; results vary run to run (the recorded numbers are two runs each). Running several apps at once changes the pace.
**How to avoid:** D-15's N≈3 runs per configuration, one at a time for any number that goes in DESIGN; record the command line.

## Code Examples

### Work-copy guard (sketch)
```cpp
// Source: design for this phase; Active() is mapper.h:343-350, active_state_ is mapper.h:758.
class ScratchMap {
public:
    ScratchMap(MapState*& out_active_state) : slot_(out_active_state), live_(out_active_state), work_(*out_active_state) {
        slot_ = &work_;                       // every Active() caller now sees the copy
    }
    ~ScratchMap() { slot_ = live_; }          // also on exceptions and early returns
    void Commit() { *live_ = std::move(work_); }
    MapState& work() { return work_; }
private:
    MapState*& slot_;
    MapState* live_;
    MapState work_;
};
```
(For merges: two copies, then on commit `maps_.erase(absorbed_id)` and the pointer/id updates listed in Critical Finding 1.)

### Event skeleton (names discretionary)
```cpp
// Source: model is libs/events/include/voyahslam/events/loop_detected.h
enum class LoopRejectionKind : uint8_t { Loop, Merge };
enum class LoopRejectionReason : uint8_t { OutlierShare, DryRun };

struct LoopRejected : Event {
    map::MapId query_map_id{0};
    map::MapId match_map_id{0};
    map::FrameId query_frame{};
    map::FrameId match_frame{};
    LoopRejectionKind kind = LoopRejectionKind::Loop;
    LoopRejectionReason reason = LoopRejectionReason::OutlierShare;
    double measured = 0.0;   // outlier share
    double bar = 0.0;
    uint32_t num_observations = 0;
    LoopRejected() : Event(EventType::LoopRejected) {}
};
```

### Back-of-envelope separation (stereo), to be replaced by measurements
Distances are the "ref" column of the DESIGN smoke tables (the map's own distance between the two frames on the no-loop trajectory, image indices); path length assumes walking speed 1 m/s at 20 Hz [ASSUMED: corridor1 is about 300 s long and about 300 m, giving about 1 m/s; not checked against the dataset].

| Pair (query→match) | Truth | Map distance | Frames apart | Path (assumed) | Translation / path |
|---|---|---|---|---|---|
| 2215-2236 vs 692-807 | false | 14.9 m | ~1500 | ~76 m | ~0.20 |
| 3210→792 | false | 22.2 m | 2418 | ~121 m | ~0.18 |
| 4666→4029 | false | 22.2 m | 637 | ~32 m | ~0.69 |
| 5017→2950 | false | 30.1 m | 2067 | ~103 m | ~0.29 |
| 3216→2223 (mono) | false | 7.6 m | 993 | ~50 m | ~0.15 |
| 1784→1411 | true | 1.1 m | 373 | ~19 m | ≤ ~0.06 |
| 4145→1895 | true | 1.0 m | 2250 | ~112 m | ≤ ~0.01 |
| 2026→1931 | true | 0.5 m | 95 | ~5 m | ≤ ~0.10 |

Source of distances: docs/DESIGN.md:2872-2878 [CITED]. The ratios say stereo has roughly a 3× gap between the weakest false pair (~0.15) and the strongest true pair (~0.06 for the 19 m path), and that short true loops are where a floor term matters. Mono true-loop references are not in the table (scales 0.314-1.774 were reported for nearby mono loops after corrections), so the mono margin is **not** established.

## State of the Art

| Old Approach | Current Approach | When Changed | Impact |
|--------------|------------------|--------------|--------|
| ORB-SLAM3 visual-inertial guard on the loop's world correction | Same idea visual-only, bounded by path length | This phase | ORB's guard: `if (fabs(phi(0))<0.008f && fabs(phi(1))<0.008f && fabs(phi(2))<0.349f)` else `cout << "BAD LOOP!!!"; bGoodLoop = false;` on `g2oSww_new = g2oTwc*mg2oLoopScw`, inside `if(mpCurrentKF->GetMap()->IsInertial())` [VERIFIED: /home/vahagn/git/ORB_SLAM3/src/LoopClosing.cc:232-260]. Its `Sww` is the query's world correction `T_wq · S_qw`, which is a conjugate of this phase's `E` (`Sww = T_q⁻¹ E T_q` by the algebra above), so the rotation angle is the same quantity; ORB's per-axis roll/pitch/yaw split needs gravity from the IMU, which a visual-only system does not have, hence one total angle. |
| Reject at detection only (normal gate) | Detection-time drift gate plus Mapper-side verification | This phase | Verification catches what geometry-only gates miss and applies to merges. |

**Deprecated/outdated:** none relevant. The false-loop diagnosis `.superpowers/sdd/2026-10-09-loop-closing/false-loop-diagnosis.md` is not in the tree (`.superpowers/sdd` holds only a `.gitignore`; confirmed this session); D-17 rebuilds it.

## Assumptions Log

| # | Claim | Section | Risk if Wrong |
|---|-------|---------|---------------|
| A1 | Copying one or two `MapState`s per published loop/merge costs well under the correction's own 0.25-2.5 s and a transient memory bump that fits (peak RSS with global BA is already 4.23 GB) | Critical Finding 1 | Mapper pauses longer or memory spikes; fallback is an undo journal. Measure first. |
| A2 | Healthy corrected windows have a low enough outlier share to separate from 25-60 % | Pattern 2, Pitfall 5 | The absolute bar overlaps; need a before/after delta bar. |
| A3 | Mono translation/path separates true returns from look-alikes with margin | Pitfall 6, separation table | Mono cannot be enabled safely by the drift check alone; verification carries more weight; user may have to accept a mono-specific outcome. |
| A4 | Walking speed about 1 m/s so path ≈ frames/20 | Separation table | Ratios shift by a constant factor; conclusions about ordering hold. |
| A5 | `BundleAdjust` with `robust_iterations = 0`, `iterations = 0` returns a valid chi²/inlier vector | Pattern 2 | Read from code, not run; if wrong, use `robust = false` with one iteration or compute chi² via `ProjectPixel`. A unit test settles it. |
| A6 | Id-ordered path length is harmless after merges (over-count) and after culling (under-count) | Pattern 1 | Bounds slightly mis-calibrated in merged maps; corridor1 has one merge in the `--drop_frames` smoke only. |
| A7 | Wall times: mono about 10 min, stereo about 18.5 min per full corridor1 run | Validation Architecture | Schedule estimate only (DESIGN:2754-2758 merge-run wall times). |
| A8 | Lowering `KeyFrameOptions::max_interval` and/or moving the blackout can reach ≥ 20 Frames in map 1 with ratio ≤ 1.25 | Merge scenarios | One-seam structure may block it; D-16 already says record in TODO. |
| A9 | The healthy mono true-loop scale values are modest; the 0.314-1.774 mono scales in the smoke came after bad corrections | separation table | Mono scale bound too tight or too loose; the dry run decides. |
| A10 | The user wants a patch bump (0.9.3) rather than a minor (0.10.0) for the new event/options | Pitfall 12 | Wrong version reaches voyah_jni; ask. |

## Open Questions

1. **Does the Mapper publish an event for accepted corrections too?**
   - What we know: D-07 specifies a rejection event; D-17 says "the Mapper exposes the outlier share of each correction it attempts", and the apps are to write CSV from plain data.
   - What's unclear: accepted attempts have no event carrying the share (only the info log).
   - Recommendation: keep `LoopRejected` as locked and add the share to the existing "Loop corrected" / "merged" info log lines for accepted attempts (the old diagnosis was built from logs). If the user wants a CSV row per accepted attempt, rename to a verdict event with an `accepted` flag; that is one event type either way, but it widens D-07's wording, so ask.

2. **How do per-candidate LoopCloser records leave the thread?**
   - What we know: the architecture forbids pointers into map objects and wants plain data; `LoopCloserTestAccess` keeps state private; apps can subscribe to `slam.loop_closer()`.
   - What's unclear: one diagnostic event per query, or a record list inside `LoopDetected`-adjacent event.
   - Recommendation: one opt-in event type per query (a `vector<CandidateRecord>`), published only when a `LoopCloserOptions` flag is set, so the Mapper's inbox sees nothing by default. Two new event types in total (this and `LoopRejected`); both before `TrackingLost`.

3. **Mono translation floor units.**
   - What we know: D-12 bounds mono translation relative to path length, unitless; D-10 wants "floor + rate·path". A floor in map units has no meaning in mono.
   - Recommendation: in mono express the floor as a fraction of the path (or as a multiple of the replica's median inter-Frame spacing, a length in map units); stereo uses metres. Same code path, different option values. Decide when the dry-run numbers are in.

4. **Which outlier share for merges (pre-weld, weld's, or post-weld)?**
   - Recommendation: the weld's pre-removal share; confirm on a known false merge.

5. **Policy when `BundleAdjust` fails or there are too few observations.**
   - Recommendation: accept (do not block corrections on a failed measurement) but log it; or reject when fewer than a minimum number of observations; ask in the dry-run review.

6. **Version number.**
   - What we know: DESIGN:3590 says additive or behavior-only changes get a patch (0.9.1/0.9.2) and "the next minor is reserved"; this phase adds a public event type and new option fields (layout change).
   - Recommendation: ask the user for 0.9.3 against 0.10.0 (and SOVERSION) before the version task.

7. **Do not-yet-published look-alike candidates need to be counted in the LoopCloser's stats for the CSV, or only rejections?** Recommendation: the candidate record covers both, rejections are a subset (`outcome`).

## Environment Availability

| Dependency | Required By | Available | Version | Fallback |
|------------|------------|-----------|---------|----------|
| cmake | all builds (CLAUDE.md: CLion bundle or any ≥ 3.23) | ✓ | 4.0.3 (`/home/vahagn/.local/bin/cmake`) | — |
| conan | `conan create` release gate | ✓ | 2.18.1 | — |
| g++ | build | ✓ | 13.3.0 | — |
| python3 | `tools/ate.py` (pure Python, no numpy) | ✓ | 3.12.3 | — |
| setarch | TSan runs (`setarch -R`) | ✓ | util-linux 2.39.3 | — |
| Debug tree with tests | `check`, `check_all` | ✓ | `cmake-build-debug/build/Debug`, `voyah_slam_tests` and `voyah_integration_tests` present | — |
| TSan tree | ThreadSanitizer gate | ✓ | `cmake-build-tsan` (`CMAKE_CXX_FLAGS=-fsanitize=thread -fno-omit-frame-pointer`, tests ON, examples OFF) | — |
| Release tree | corridor1 runs | ✓ but **stale**: `monocular_full_slam` dated Oct 21 11:03, `binocular_full_slam` dated Oct 12 14:46, before 0.9.2's merge | rebuild with `cmake --build build/build/Release -j8` before D-14 | — |
| corridor1 dataset | all manual gates | ✓ | `/home/vahagn/Downloads/dataset-corridor1_1024_16` (5990 images, `mav0/mocap0/data.csv` present) | — |
| ORB vocabulary | `--vocabulary` | ✓ | `/home/vahagn/data/vocabulary/ORBvoc.bin` | — |
| Android NDK for `conan create` android-arm64 | release gate (if the version bump ships) | ✓ directory present | `~/Android/Sdk/ndk/30.0.16248370` (matches `profiles/android-arm64`) | not exercised here |
| `.superpowers/sdd` old diagnosis | reference only | ✗ | lost (confirmed) | rebuilt by D-17 |
| 12 GB free RAM | stereo run with global BA peaks about 4.2 GB | ✓ | 30 GB total, ~18 GB available at probe time, 22 cores | run one app at a time |

**Missing dependencies with no fallback:** none.
**Missing dependencies with fallback:** none blocking. The Release tree must be rebuilt first.

## Validation Architecture

`workflow.nyquist_validation` is absent from `.planning/config.json` (verified: the file holds only `workflow._auto_chain_active`), so this section applies. Per the project memory, no tests are added merely to fill post-phase gaps; tests below are the TDD tests of the new code itself, and corridor1 gates stay manual release-gate steps.

### Test Framework
| Property | Value |
|----------|-------|
| Framework | GoogleTest via `gtest_discover_tests` + `ctest`; labels `unit`, `integration`, `vocabulary` |
| Config file | `cmake/VoyahTests.cmake`; per-library `libs/<lib>/tests/CMakeLists.txt` |
| Quick run command | `cmake --build cmake-build-debug/build/Debug --target check` (825 unit tests, about 10 s plus build) |
| Full suite command | `cmake --build cmake-build-debug/build/Debug --target check_all` (866 tests, about 30 s) |
| Targeted | `cmake-build-debug/build/Debug/libs/slam/tests/voyah_slam_tests --gtest_filter='LoopCloser*:MapperLoop*:MapperMerge*'`; integration: `.../voyah_integration_tests --gtest_filter='SlamTest.*ClosesLoop:SlamTest.*MergesMaps'` |
| Sanitizer | TSan tree, each binary under `setarch -R` (else "unexpected memory mapping"); death tests excluded (`-*DeathTest*`) |

### Phase Requirements → Test Map
| Req ID | Behavior | Test Type | Automated Command | File Exists? |
|--------|----------|-----------|-------------------|-------------|
| LOOP-04 | Residual formula: known drift gives known (rotation, translation, log s); stereo log s = 0 | unit | `voyah_slam_tests --gtest_filter='LoopCloser*Drift*'` | ❌ Wave 0 (`loop_closer_test.cpp`) |
| LOOP-04 | A displaced same-heading look-alike (same descriptors, 15 m apart in the map) is rejected as candidate, as covisible confirmation, and as a later query's refinement; counted in `drift_rejections`; `NumCoincidences` stays 0 (no pending slot held); mono and stereo, seeds 1-5 | unit | `--gtest_filter='LoopCloserTest.*LookAlike*'` | ❌ Wave 0 (needs a `Revisit::LookAlike` scene next to `Revisit::Opposite`) |
| LOOP-04 | Opposite-facing region is also rejected by rotation with the normal gate off (anchor 2262→1587: 176° against 6°) | unit | same filter | ❌ Wave 0 |
| LOOP-04 | True drifted returns still found: `DetectsLoopAfterThreeConfirmations`, `StereoLoopKeepsUnitScale`, `LoopCloserMergeTest.*` (merges not gated; `AcceptsMergeAcrossRotatedWorlds` still passes) | unit | `--gtest_filter='LoopCloserTest.*:LoopCloserMergeTest.*'` | ✅ exists |
| LOOP-04 | Defaults pinned | unit | `LoopCloserOptionsTest.OrbSlam3Defaults` (extend) | ✅ exists, extend |
| LOOP-04 | Path length: Frame order, culled Frames skipped, interleaved ids after a merge | unit | new test on the replica accessor | ❌ Wave 0 |
| LOOP-03 | A correction from a wrong Sim3 (a look-alike) is rejected: no `MapTransaction`, one `LoopRejected` with the measured share above the bar; live map identical to before (poses, positions, epoch, observations); `num_transactions_built()` unchanged | unit | `voyah_slam_tests --gtest_filter='MapperLoopTest.*Reject*'` | ❌ Wave 0 (`mapper_test.cpp`) |
| LOOP-03 | A true correction still passes and publishes as today (all existing `MapperLoopTest.*`) | unit | `--gtest_filter='MapperLoopTest.*:MapperLoopCullingTest.*'` | ✅ exists |
| LOOP-03 | Evaluate-only `BundleAdjust` returns the input's chi² and inlier flags (A5) | unit | `voyah_algs_tests --gtest_filter='BundleAdjust*'` | ❌ Wave 0 (`libs/algs/tests/...`) |
| LOOP-03 | LoopCloser consumes `LoopRejected`: that region is not published again; a different region is; dry-run verdict is ignored | unit | `--gtest_filter='LoopCloserTest.*Rejected*'` | ❌ Wave 0 |
| LOOP-03 | Event plain-data conventions; new enumerator sits before `TrackingLost`; viewer table size | unit | `voyah_events_tests`, `SceneStateTest.*` | ❌ small additions |
| MERGE-01 | A bad merge (wrong Sim3 between two real maps) is rejected: both maps live, active map unchanged, `LoopRejected(kind = Merge)`, `num_merges()` unchanged | unit | `--gtest_filter='MapperMergeTest.*Reject*'` | ❌ Wave 0 |
| MERGE-01 | Existing merge behaviour intact (`BuildsWindows`, `WeldMovesOnlyCurrentWindow`, `PublishesOneMergeTransaction`, `ChainedMergesThreeMaps`, ...) | unit | `--gtest_filter='MapperMergeTest.*'` | ✅ exists |
| MERGE-01 / D-16 | Map 1 holds ≥ 20 Frames at the loss; whole-run ratio ≤ 1.25 over seeds (target 1-5) | integration | `voyah_integration_tests --gtest_filter='SlamTest.MonoMergesMaps:SlamTest.StereoMergesMaps'` | ✅ exists; scenario and bar edited |
| LOOP-01 / success 4 | `SlamTest.{Mono,Stereo}ClosesLoop` unchanged and green with the new gates on at default values | integration | `--gtest_filter='SlamTest.*ClosesLoop:SlamTest.*GlobalBaRefinesLoop'` | ✅ exists |
| Concurrency | Event delivery and the new Mapper→LoopCloser flow race-free | TSan | see Sampling Rate | ✅ tree exists |

### Manual release-gate steps (corridor1; not automatable in CI, per project memory recorded as manual gates, with a plain-words reason)
| # | Gate | Why manual | Command shape |
|---|------|------------|---------------|
| M1 | D-14 baselines: full corridor1 mono and stereo, no loop closing, N≈3 each, ATE | Needs the 5990-frame dataset and 10-20 minutes per run | `build/build/Release/examples/full_slam/{monocular,binocular}_full_slam ~/Downloads/dataset-corridor1_1024_16 --rate=0 --vocabulary ~/data/vocabulary/ORBvoc.bin --trajectory_out X.txt`, then `python3 tools/ate.py X.txt ~/Downloads/dataset-corridor1_1024_16/mav0/mocap0/data.csv --align sim3|se3` |
| M2 | Dry-run measurement: candidates and outlier shares for true returns and look-alikes, mono and stereo (feeds D-13 and D-08) | Same dataset; the output is the table that sets the defaults | as M1 plus `--loop_closing` and the new CSV flag |
| M3 | Acceptance: loop closing on, N≈3 per mode: the listed look-alikes and 2262→1587 not corrected, the start-room return corrected, no lost map, every run's ATE ≤ the worst baseline run (D-15), normal gate retested (how many true returns it rejected) | Same | as M1 plus `--loop_closing` |
| M4 | Merge smoke: `--loop_closing --drop_frames 1500:1700`, mono and stereo, 2 runs each; check no false merge against the default stereo trajectory (SE3 0.064 m, DESIGN:2747-2750) | Same | as M1 plus `--loop_closing --drop_frames 1500:1700`, `ate.py --map ID` for the surviving map |
| M5 | ThreadSanitizer after every loop-closing change (see below) | Separate sanitizer tree, `setarch -R` | see below |
| M6 | Release packaging if the version is bumped: `conan create . --build=missing -pr profiles/linux-gcc13` (static, then `-o shared=True`) and `-pr:h profiles/android-arm64 -pr:b default` | Takes minutes, uses the local cache | Phase 1 release gate |

### Sampling Rate
- **Per task commit:** the touched test binary with `--gtest_filter`, then `--target check`.
- **Per wave merge:** `--target check_all`.
- **TSan (after every loop-closing change):** in `cmake-build-tsan`, each under `setarch -R`: `voyah_events_tests`; `voyah_slam_tests --gtest_filter='Tracker*:Mapper*:Slam*:GlobalBundle*:LoopCloser*:MapFollower*:-*DeathTest*'`; `voyah_integration_tests --gtest_filter='-*DeathTest*'`; expect 0 `WARNING: ThreadSanitizer` [CITED: .planning/phases/01-.../01-VALIDATION.md gate G2].
- **Phase gate:** `check_all` green, M1-M5 recorded in `docs/DESIGN.md`, the user's literal "merge and push".

### Wave 0 Gaps
- [ ] `Revisit::LookAlike` scene (same descriptors, displaced in the map) and `WithoutDriftGate()` helper in `loop_closer_test.cpp`.
- [ ] A bad-Sim3 helper in `MapperLoopTest` and `MapperMergeTest` and a "state unchanged" comparison via `MapperTestAccess`.
- [ ] Evaluate-only `BundleAdjust` unit test in `libs/algs/tests`.
- [ ] A way to compare the Mapper's live `MapState` before/after (a `MapperTestAccess` accessor; nothing public).
- [ ] Release tree rebuilt from 0.9.2 master; scratch output directory for trajectories and CSV (use the session scratchpad, not the repo).
- No new framework install.

## Security Domain

`security_enforcement` is not set in `.planning/config.json` (absent = enabled). The phase adds no network surface, authentication or cryptography; the relevant controls are input validation on events and resource bounds.

### Applicable ASVS Categories
| ASVS Category | Applies | Standard Control |
|---------------|---------|-----------------|
| V2 Authentication | no | — |
| V3 Session Management | no | — |
| V4 Access Control | no | — (in-process; the Mapper stays the only writer) |
| V5 Input Validation | yes | The Mapper already validates `LoopDetected` ids and Sim3 (`mapper_loop.cpp:37-52`, `IsValidSim3`); the LoopCloser must likewise treat `LoopRejected` as untrusted-in-future (gRPC): ignore unknown maps/Frames, finite `measured`, bounded vectors. |
| V6 Cryptography | no | — |
| V12 Files | marginal | The CSV flag writes to a user-given path like `--trajectory_out`; open for write only, no reading, no path joining from event data. |

### Known Threat Patterns for this stack
| Pattern | STRIDE | Standard Mitigation |
|---------|--------|---------------------|
| Unbounded rejected-region memory in the LoopCloser/Mapper on a long run or a hostile event stream | Denial of service | Fixed-size FIFO of remembered regions. |
| A flood of `LoopDetected` forcing repeated full-map copies | Denial of service | Mapper-side recently-rejected check before the copy (Pitfall 9); events are unbounded by design (Phase 1), so the guard is the control. |
| Transient memory doubling from the work copy while global BA also holds a replica | Denial of service | Measure the peak (A1); copy only on a published loop/merge, never per query. |
| Event with invalid ids or non-finite numbers from a remote producer (future) | Tampering | Validate on receipt, as `OnLoopDetected` does. |

## Sources

### Primary (HIGH confidence): read this session
- `libs/slam/src/loop_closing/loop_closer.cpp`, `common_region.cpp`, `common_region_internal.h`; `libs/slam/include/voyahslam/loop_closing/loop_closer.h`, `common_region.h`
- `libs/slam/src/mapping/mapper_loop.cpp`, `mapper_merge.cpp`, `mapper_quality.cpp:290-460`, `mapper.cpp:1-160, 400-430, 530-560, 620-630`, `mapper_internal.h`; `libs/slam/include/voyahslam/mapping/mapper.h`
- `libs/algs/include/voyahslam/optimization/bundle_adjustment.h`, `libs/algs/src/optimization/bundle_adjustment.cpp:130-421`
- `libs/events/include/voyahslam/events/{loop_detected,event_types,global_ba_finished,events,event_node}.h`; `libs/slam/src/slam/slam.cpp:1-80`; `libs/slam/include/voyahslam/tracking/map_replica.h`; `vizualization/include/voyahviz/scene_state.h`, `vizualization/src/scene_state.cpp`
- `libs/common/include/voyahslam/geometry/sim3.h`, `rigid_transformation.h`, `map/frame.h`, `map/map_point_storage.h`
- `libs/slam/tests/integration/slam_test.cpp` (merge/loop scenarios), `libs/slam/tests/test_access.h`, `loop_closer_test.cpp`, `mapper_test.cpp` (test names)
- `examples/full_slam/full_slam_common.h`, `binocular_full_slam.cpp`; `tools/ate.py` (header)
- `docs/DESIGN.md` §Loop Closing, §Decisions Log rows, `docs/TODO.md` (merge and TUM-VI tuning items), `.planning/REQUIREMENTS.md`, `.planning/ROADMAP.md`, `.planning/STATE.md`, `.planning/phases/01-.../01-VALIDATION.md`
- `/home/vahagn/git/ORB_SLAM3/src/LoopClosing.cc:222-262` (the visual-inertial BAD LOOP guard)
- `../voyah_jni/native/src/event_marshal.cpp:310-405` (unknown event types ignored)

### Secondary (MEDIUM)
- Environment probes (tool versions, dataset and tree timestamps) from this machine, 2026-10-27.

### Tertiary (LOW)
- Literature cited by `docs/TODO.md` (HuMemSLAM arXiv 2609.17168, ROVER, ORB-SLAM3 issue #394) was not re-fetched; used only as pointers. No web research was needed: the phase is internal.

## Metadata

**Confidence breakdown:**
- Standard stack: HIGH, no new libraries; every reused primitive read in source.
- Architecture: HIGH for hook points, event conventions and the in-place-mutation finding; MEDIUM for the copy cost and the exact event set (Open Questions 1, 2).
- Pitfalls: HIGH for structural ones (1, 2, 4, 7, 9, 11); MEDIUM for calibration ones (3, 5, 6, 8) until the dry run.

**Research date:** 2026-10-27
**Valid until:** 2026-11-26 for code references (until the repository changes the cited files); the calibration numbers are valid only after the dry-run measurements the plan produces.
