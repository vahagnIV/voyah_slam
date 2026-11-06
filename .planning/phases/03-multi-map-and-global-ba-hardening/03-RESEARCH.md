# Phase 3: Multi-Map and Global BA Hardening - Research

**Researched:** 2026-11-06
**Domain:** C++20 SLAM library internals: g2o-based global bundle adjustment (time budget, fast stop, memory), Atlas multi-map lifecycle in the Mapper, relocalization across maps in the Tracker.
**Confidence:** HIGH for what the live code does today (every in-repo claim below was read this session); MEDIUM for the two mechanisms that need a spike before they are locked (cutting g2o inside an iteration, the Tracker-to-Mapper reactivation protocol); the memory split is deliberately unmeasured (D-07 makes measuring a task of the phase).

<user_constraints>
## User Constraints (from CONTEXT.md)

### Locked Decisions

### Global BA time limit
- **D-01:** A run is bounded by a **time budget** (a `GlobalBaOptions` field, user-settable), not an
  iteration cap by map size.
- **D-02:** When the budget expires, the run **keeps its partial result**: the poses and points after the
  last finished LM iteration are published as a normal `GlobalBAFinished` and merged by the Mapper as
  today. The log and a counter mark the run as "budget reached" (distinct from interrupted runs, which
  still publish nothing).
- **D-03:** The **default budget is chosen from data**, as in Phase 2: the phase logs the error
  (chi2) after each iteration and the time per iteration on corridor1, mono and stereo, and the user picks
  the default at a checkpoint.
- **D-04:** The budget expiring **mid-iteration cuts the iteration off** (same mechanism as D-06) and the
  result after the last finished iteration is published.
- **D-05:** **At least one iteration always completes** under the budget (the budget may overshoot by
  one iteration on huge maps). This applies to the budget only; a stop request still cuts immediately.

### Fast stop
- **D-06:** The stop request and the time budget are wired into **g2o's force-stop flag**, so they are
  checked between LM trial steps, not only between iterations. The remaining `Slam::Stop()` wait while a
  run is active is **measured on corridor1 and recorded**; no hard latency number is promised up front.
  `Stop()` keeps its Phase 1 semantics (returning means no component thread runs; D-10/D-11 of Phase 1).

### Memory
- **D-07:** **Measure the split first:** attribute the extra peak memory of loop closing to global BA's
  replica, the g2o problem during a run, the Phase 2 verification work copies and the duplicated
  BowVectors (FrameDatabase keeps a second copy, about 22 KB per Frame). Record the numbers (DESIGN), then
  the user sets the memory budget from them.
- **D-08:** If the split shows a clear win from **easy reductions within current rules** (for example
  the duplicated BowVector, freeing optimizer data right after a run) or from **read-only sharing of
  immutable data between replicas** (descriptors, BoW vectors; keeps the "each component owns its
  replica" rule, as shared measurements already do), a **user checkpoint** decides whether to do it in
  Phase 3; otherwise it is recorded for Phase 5 (Android memory).
- **D-09:** The **undo journal** instead of the work copy is **not** in this phase (user did not pick it;
  the 2026-11-03 decision to keep the work copy stands).

### Relocalization into old maps
- **D-10:** Old maps are searched **during the existing "recently lost" window** (5 s), together with the
  active map, before the Tracker gives up. No search after a new map has started.
- **D-11:** **All maps are queried together**; candidates from every map are ranked by place-recognition
  score and **only the top N are verified** (a `RelocalizationOptions` cap, default chosen by the
  planner from data). This also covers the TODO "cap the relocalization candidates".
- **D-12:** On a match in an old map, **that map becomes active again**. The map the Tracker was lost in
  is set aside by **today's rule** (kept inactive if it has at least `min_frames_to_keep` Frames,
  discarded otherwise); the loop closer can later merge it. Reactivating a kept map needs a new
  Mapper-side path (today there is no event or transaction for it; the active map comes only from
  `active_map`, DEC-2026-10-10-6). — **Reversibility:** costly — a new event type or transaction field
  changes the event ABI read by the voyah_jni binding (minor version bump and a binding note, as 0.10.0).
- **D-13:** The feature **also works without loop closing** through a **new opt-in option** (keep lost
  maps; off by default). With it off and loop closing off, behaviour and memory are unchanged (lost maps
  discarded, as today).
- **D-14:** **One cap on the number of old maps**, applied in **both** modes (with and without loop
  closing). The **first map of the session (the base station) is never discarded** by the cap; when the
  first map is merged with another, the merged map inherits the protection. When the cap is reached, the
  **smallest (fewest Frames) of the other old maps** is discarded.
- **D-15:** In scope: the **scale-distance gate** in `SearchFromFrame` (reject matches at implausible
  viewing distances, as ORB-SLAM3) and an **MLPnP comparison** against the current P3P (success rate and
  time on blackout runs; a study that may change nothing).

### Claude's Discretion
- Exact option names and defaults other than those the user picks from data (budget D-03, memory budget
  D-07): the relocalization candidate cap (D-11) and the old-map cap (D-14) default from measurement.
- How the Mapper reactivates a kept map (event vs transaction field), within the event-only and
  Mapper-only-writer rules.
- Synthetic test scenario for relocalization into an inactive map (ROADMAP criterion 4) and the
  corridor1 `--drop_frames` checks.

### Deferred Ideas (OUT OF SCOPE)
- Undo journal instead of the verification work copy (not picked; fallback stays in `docs/TODO.md`).
- Memory reductions not approved at the D-08 checkpoint go to Phase 5 (Android memory).
- Turning loop closing on by default stays a separate user decision (DEC-2026-10-10-1).
</user_constraints>

<phase_requirements>
## Phase Requirements

| ID | Description | Research Support |
|----|-------------|------------------|
| GBA-01 | Global BA bounded and cheap enough to leave on: time budget (D-01..D-06), `Slam::Stop()` fast, memory re-measured and reduced or bounded (D-07..D-09), map loss after loop corrections re-measured once look-alikes are rejected. ROADMAP criterion 3 (dropped `GlobalBAFinished`) is moot (Phase 1 D-25). | "Global BA budget and abort" (Pattern 1), g2o force-stop finding (Pitfall 1), measurement plan (Pattern 3), Validation gates M1-M4. |
| ATLAS-01 | A Tracker lost in the active map can relocalize into an inactive Atlas map; candidate cap; scale-distance gate in `SearchFromFrame`; MLPnP comparison. | "Relocalization across maps" (Pattern 4), Mapper reactivation path and slot-padding hazard (Pitfall 4), reactivation protocol (Pattern 5), scale gate formula (Pattern 6), MLPnP study (Pattern 7). |
</phase_requirements>

## Summary

Nothing in this phase needs a new third-party package. All of it is changes to code that exists: `BundleAdjust` / `RunGlobalBa` / `GlobalBundleAdjuster` (algs + slam), `Mapper::OnTrackingLost` and a new reactivation path, `Relocalize` and the Tracker's RecentlyLost handling, and `SearchFromFrame`. The phase has three measure-then-decide checkpoints for the user (budget default D-03, memory budget D-07/D-08, and, optionally, MLPnP adoption D-15), so the plan must put instrumentation first and the data-dependent defaults last.

Three findings change how the CONTEXT decisions should be implemented. (1) **g2o's force-stop flag cannot cut inside an LM iteration.** The flag is already wired in `BundleAdjust` today (`optimizer.setForceStopFlag(stop_check.Flag())`), but g2o reads it only at the top of each outer iteration and in the LM retry loop after a *rejected* trial step; a normal iteration (build system, Cholesky solve, update, residuals) is not interruptible. So D-04/D-06 as worded gives no sub-iteration cut on the common path, and `Slam::Stop()` would still wait up to one iteration (1-7 s on large maps). Making the cut real needs a cooperative abort inside our own edge code (an atomic-free counter-polled check that throws, caught in `BundleAdjust`, result taken from a snapshot of the last finished iteration); a custom `LinearSolver` decorator can cover the solve. This is the first thing to spike. (2) **Reactivating an old map needs no new transaction field**: an ordinary `MapTransaction` with `map_id = B`, `active_map = B` and every other part empty is already applied correctly by `AtlasReplica::Apply`; `Mapper::CreateTransaction()` fills exactly that after `active_` is switched. What *is* new is the Tracker-to-Mapper request ("I relocalized in map B") and the Mapper's activate/set-aside logic; the only ABI-changing piece is that request event (recommended: one small plain-data event, minor bump 0.11.0, as D-12 anticipates). (3) **`Mapper::AddKeyFrame` asserts that a map's Frame slots are contiguous with the global next id** (`assert(id.value == Active().first_slot.value + Active().keyframes.size())`); the first Frame created in a reactivated older map breaks that (assert in Debug, wrong slot in Release). The slot vector must be padded with empty slots up to the new id.

Memory: recorded anchors (decimal GB, from the Phase 2 `summary.tsv` files): stereo baseline 1.46-1.49, `--loop_dry_run` (LoopCloser replica + work copies, no global BA) 2.08-2.10, full loop closing with global BA 2.93-2.97; mono 0.88-0.99 / 1.52-1.54 / 2.39-2.43. By subtraction global BA (its replica plus the g2o problem) accounts for roughly 0.85-0.9 GB in both modes and the LoopCloser replica plus work copies for about 0.6 GB. These are derived, not measured per component; D-07's task is to measure them directly. The duplicated BowVector (about 22 KB per Frame per copy, 2 copies per replica, 4 replicas with loop closing) is on the order of 0.3 GB at 1700 Frames and so is a partial win at best.

**Primary recommendation:** Build in this order: (a) instrumentation (per-iteration chi2 and ms, heap/RSS marks, stop-latency log) plus the TDD seams; (b) budget + partial-result publishing + cooperative abort (spike the exception abort first); (c) Atlas options, old-map cap with base-map protection, `keep_lost_maps`, Mapper reactivation with slot padding; (d) multi-map `Relocalize` with candidate cap, then the Tracker protocol; (e) scale-distance gate; (f) MLPnP study last; stop at the three user checkpoints with measured numbers; release as 0.11.0 with a voyah_jni note.

## Project Constraints (from CLAUDE.md)

- Read `docs/DESIGN.md` first; keep it current: every design decision made or changed goes into DESIGN (decisions log + relevant section) in the same change. Add deferred work to `docs/TODO.md`. The ordered plan is `docs/ROADMAP.md`.
- No locks on map data. Threads communicate only via events; each thread owns a map replica. Mapper is the only map writer; Tracker and LoopCloser never mutate map objects.
- Frame IDs are never reused within a run. Map point IDs are never reused within a map (append-only), restart per map, `(map_id, id)` identifies a point.
- Google style naming: `PascalCase` types/functions, `snake_case` variables, `snake_case_` members, `out_` prefix for non-const reference parameters.
- Layout: `voyah_common`; `voyah_events` and `voyah_algs` (each on common only); `voyah_slam` (on all three). A lower layer cannot include an upper one. `BundleAdjust` lives in algs (`libs/algs/.../optimization/`); `RunGlobalBa` / `GlobalBundleAdjuster` / Mapper / Tracker / relocalizer live in slam.
- Build/test: fast loop `cmake --build cmake-build-debug/build/Debug --target check` (869 unit tests, about 10 s plus build); end of a task `--target check_all` (910 tests, about 140 s); Release `cmake --build build/build/Release -j8`. Apps and tests build only with `VOYAHSLAM_BUILD_EXAMPLES` / `VOYAHSLAM_BUILD_TESTS`.
- Project memory: no extra Nyquist tests for gaps found after the fact; record manual-only checks as release-gate steps and explain them in plain words; judge work by the user's reported symptom (here: stereo global BA taking up to 85 s, `Stop()` waiting 6-8 s, RSS doubling with loop closing, a lost Tracker unable to rejoin an older map).

## Architectural Responsibility Map

The tiers of this library are components with their own threads and replicas, not web tiers.

| Capability | Primary component | Secondary | Rationale |
|------------|-------------------|-----------|-----------|
| Global BA time budget, partial result, abort | GlobalBA thread (`GlobalBundleAdjuster::Run`) | algs `BundleAdjust` (mechanism) | The run, its clock and its counters belong to the GlobalBA thread; the abort mechanism has to sit in the optimizer loop in algs. |
| Merge of a partial result | Mapper (`MergeGlobalBa`) | none | Mapper is the only map writer; the merge already propagates Frames and points added since the snapshot, so a partial result needs no change. |
| `Slam::Stop()` latency | Slam / each component's `Stop()` | GlobalBA (the long pole) | Stop order and join semantics stay as in Phase 1 (D-06). |
| Old-map cap, base-map protection, keep-lost-maps option | Mapper (`OnTrackingLost`, new set-aside helper) | Slam (`MapperOptionsFor`) | Only the Mapper decides keep/discard and publishes `removed_maps`. |
| Reactivation of a kept map | Mapper (swap `active_`, publish an empty-part transaction with `active_map = B`) | Tracker (sends the request), all replicas (apply by the existing replica rule) | Active map comes only from `active_map` (DEC-2026-10-10-6); Mapper owns the Atlas. |
| Cross-map candidate search and verification | Tracker thread (`Relocalize` over the Tracker's `AtlasReplica`) | relocalizer in slam | Tracker already holds every map (inactive ones too); no new data path. |
| Scale-distance gate | algs `features::SearchFromFrame` | none | A matcher-level gate, same formula as `FuseMatches` / `SearchBySim3Projection`. |
| MLPnP comparison | algs `geometry` (benchmark/option) | relocalizer | A solver swap inside RANSAC; study first, library only if adopted. |
| Memory measurement | GlobalBA, Mapper, apps (logging) | tools/corridor1_runs.sh (peak RSS) | Needs in-process marks; the script already records peak RSS. |

## Standard Stack

No new libraries. The stack is what the repo already pins.

### Core
| Library | Version | Purpose | Why standard |
|---------|---------|---------|--------------|
| g2o (vendored, Conan `g2o/20241228.1@voyah/stable`) | tag `20241228_git`, commit `eec325a1da1273e87bc97887d49e70570f28570c` [VERIFIED: third_party/README.md:5-7, "Vendored pristine in `third_party/g2o/src/` (no local edits; keep it that way)."] | LM bundle adjustment (`BlockSolver_6_3`, `LinearSolverEigen`) | Already used by `BundleAdjust`; **must stay unpatched**, so every cut mechanism lives in our code. |
| Eigen 3.4.0 | via Conan | linear algebra, `SimplicialLLT` + `AMDOrdering` inside g2o's `LinearSolverEigen` [VERIFIED: third_party/g2o/src/g2o/solvers/eigen/linear_solver_eigen.h:59 `Eigen::SimplicialLLT<SparseMatrix, Eigen::Upper>`, :162 `Eigen::AMDOrdering<SparseMatrix::StorageIndex>`] | existing | |
| GoogleTest | existing | unit and integration tests | existing harness (`check`, `check_all`) |
| spdlog via `Logger` | existing | the per-iteration and memory log lines | existing |

### Supporting
| Tool | Version | Purpose | When to use |
|------|---------|---------|-------------|
| `tools/corridor1_runs.sh` | repo | Release runs, `time -v` peak RSS, `summary.tsv`, ATE | every acceptance / measurement gate |
| `tools/ate.py` | repo | ATE (mono Sim3, stereo SE3) | acceptance bars |
| `cmake-build-tsan` tree | exists in repo root | ThreadSanitizer after GBA / Mapper changes (Phase 2 shape: each binary under `setarch -R`, death tests excluded, expect 0 `WARNING: ThreadSanitizer`) | after every GlobalBA or Mapper/Tracker threading change |
| glibc `mallinfo2()` / `/proc/self/status` (`VmRSS`, `VmHWM`) | system | in-process live-heap and RSS marks | D-07 split measurement |

### Alternatives Considered
| Instead of | Could use | Tradeoff |
|------------|-----------|----------|
| Cooperative abort in our edges (throw) | Patch g2o to poll inside `solve()` | Forbidden: vendored pristine. |
| Cooperative abort in our edges | Write the stop flag from the stopping thread into g2o's `bool*` | The write is cross-thread and g2o's read is a plain read: a data race, so not ThreadSanitizer-clean (the phase's regression guard), and it still only reaches the LM retry loop. |
| New tiny request event for reactivation | Reuse `FrameTracked{stage=Relocalization, map_id=B}` | ABI-free but overloads a heavy event that today means "tracked in the active map"; the Mapper currently counts any FrameTracked of a non-active map as skipped (`other_map_skipped`). D-12 already accepts an ABI bump, and the project pattern for new Mapper inputs/outputs is a dedicated plain-data event (`LoopRejected`). |
| `std::function<bool()>` budget predicate in algs | `std::chrono` deadline in `BundleAdjustmentOptions` | Predicate keeps tests deterministic (count polls, like the existing `should_stop` tests) and keeps algs free of wall-clock policy. |

**Installation:** none.

**Version verification:** not applicable (no packages added). g2o and Eigen versions confirmed from the vendored README and source read above.

## Package Legitimacy Audit

No external packages are installed by this phase. `gsd-tools query package-legitimacy check` was not run because there is nothing to check.

| Package | Registry | Age | Downloads | Source Repo | Verdict | Disposition |
|---------|----------|-----|-----------|-------------|---------|-------------|
| (none) | - | - | - | - | - | - |

**Packages removed due to [SLOP] verdict:** none
**Packages flagged as suspicious [SUS]:** none

MLPnP (D-15) is *not* to be added as a package. If it is implemented, it is written in `voyah_algs`; see Assumption A4 on licensing before porting any code from ORB-SLAM3's `MLPnPsolver.cpp`.

## Architecture Patterns

### System Architecture Diagram

```
                       GLOBAL BA (GBA-01)
 Mapper --MapTransaction(loop edge)--> GlobalBA thread
                                         | drain inbox, run_pending_
                                         v
                              Run(): clock starts here (budget)
                                         |
                      RunGlobalBa: build BaProblem snapshot  (uninterruptible setup)
                                         |
                      BundleAdjust: build g2o graph, buildStructure
                                         |
        +--------------------------------+---------------------------------+
        | per LM iteration k (post-iteration action):                       |
        |   log chi2_k, ms_k; snapshot estimates (last finished iteration)  |
        |   stop request / superseded (ApplyArrived) -> interrupted=true    |
        |   k>=1 and budget_exhausted() -> budget_reached=true              |
        +-----------+--------------------------------------+---------------+
                    | inside an iteration (edge code, every N edges):
                    |   stop request -> throw BaAborted (restore snapshot)
                    |   budget gone and k>=1 -> throw BaAborted (restore snapshot)
                    v
        result: interrupted -> nullopt, publish nothing (as today)
                budget_reached -> solution of last finished iteration,
                                  log "budget reached", counter++ , Publish
                else -> full solution, Publish
                                         |
 Mapper <--GlobalBAFinished(priority)----+   MergeGlobalBa unchanged

                    RELOCALIZATION ACROSS MAPS (ATLAS-01)
 measurement -> Tracker (RecentlyLost, window 5 s, any map size rule below)
        | BoW transform once
        v
  for each live map in the Tracker's AtlasReplica (>= min frames):
        database().Query -> hits -> RelocalizationCandidates(group in that map)
        |
  merge groups of all maps, global 0.75*best cut, rank by group score,
  keep top N (RelocalizationOptions cap)           <- D-11
        |
  per candidate: SearchByBoW, P3P RANSAC rounds, OptimizeMatchedPose, SearchFromFrame
  (each candidate carries its own MapReplica pointer; FrameIds are global-unique)
        |
   winner in ACTIVE map  -> TrackLocalMap as today -> Tracking
   winner in OLD map B   -> (optional local-map check in B) ->
        publish "reactivate B" request (Map id of the loss + B)   [new event]
        Tracker: no more attempts until active map == B / B gone / timeout
                          |
                          v
   Mapper.OnReactivate: stale? (active != lost-in map) ignore
        SetAside(active A): keep if >= min_frames_to_keep else discard
        enforce old-map cap (base map protected)
        active_ = B, active_state_ = &maps_[B], pad slot vector lazily
        publish MapTransaction{map_id=B, map_epoch=B.epoch, active_map=B,
                               removed_maps = [A if discarded, evicted...]}
                          |
   every replica: AtlasReplica::Apply (existing rule) -> Tracker AdoptMap(B)
   Tracker still RecentlyLost -> next measurement relocalizes in B -> Tracking
```

### Recommended Project Structure

No new directories. Touch points:

```
libs/algs/include/voyahslam/optimization/bundle_adjustment.h   # budget predicate, abort, per-iteration stats in BaResult
libs/algs/src/optimization/bundle_adjustment.cpp               # StopCheck extension, abort token, snapshot, decorator
libs/slam/include/voyahslam/global_ba/global_ba.h              # GlobalBaOptions::time_budget (append last), GlobalBaSolution stats
libs/slam/src/global_ba/global_ba.cpp                          # RunGlobalBa: partial result is not nullopt
libs/slam/src/global_ba/global_bundle_adjuster.cpp             # clock, budget log/counter, per-iteration log, stop-latency log
libs/slam/include/voyahslam/mapping/mapper.h                   # AtlasOptions (keep_lost_maps, max_old_maps), base map, SetAside, Reactivate
libs/slam/src/mapping/mapper.cpp                               # OnTrackingLost, reactivation, slot padding in AddKeyFrame
libs/slam/src/slam/slam.cpp                                    # MapperOptionsFor honors keep_lost_maps
libs/slam/include/voyahslam/tracking/relocalizer.h             # RelocalizationOptions::max_candidates (append last), multi-map Relocalize
libs/slam/src/tracking/relocalizer.cpp                         # per-candidate replica, global ranking, cap
libs/slam/src/tracking/tracker.cpp                             # old-map result handling, awaiting-reactivation state, RecentlyLost entry rule
libs/events/include/voyahslam/events/                          # one new plain-data event (recommended), before TrackingLost
libs/algs/include/voyahslam/features/projection_matcher.h      # scale-distance gate in SearchFromFrame
examples/full_slam/                                            # flags for the new options (budget, keep_lost_maps, cap)
docs/DESIGN.md, docs/TODO.md, conanfile.py + CMakeLists.txt    # decisions log, TODO moves, version 0.11.0 / SOVERSION
```

### Pattern 1: Budget, partial result and abort in `BundleAdjust`

**What:** Extend `BundleAdjustmentOptions` with a second predicate next to `should_stop`, evaluated only *after* an iteration has finished (so D-05's "at least one iteration" holds by construction), and make `BaResult` say why it ended.
**When to use:** global BA only; local BA leaves both fields empty (no behaviour change).

Facts the design rests on, read this session:
- `GlobalBaOptions` today: [VERIFIED: libs/slam/include/voyahslam/global_ba/global_ba.h:21,23] `bool enabled = true;` and `int iterations = 10;` (then `sigma_px`, `level_scale`). New fields must be **appended** (the apps use designated initializers, `GlobalBaOptions{.enabled = options.global_ba}`; TODO already warns about inserting into option aggregates).
- `StopCheck` is a `g2o::HyperGraphAction` that runs `should_stop` once before the first iteration and in the post-iteration action; `initializeOptimization` also fires it with iteration -1, which the code already skips (`iteration->iteration >= 0`) [VERIFIED: libs/algs/src/optimization/bundle_adjustment.cpp, StopCheck::operator()].
- `RunGlobalBa` returns `std::nullopt` when `result.interrupted` [VERIFIED: libs/slam/src/global_ba/global_ba.cpp, `if (!result.success || result.interrupted) { return std::nullopt; }`]. A budget stop must **not** set `interrupted`: add `bool budget_reached` to `BaResult` and have `RunGlobalBa` return the solution when `budget_reached && !interrupted`.
- `BundleAdjust` already returns "the estimates reached so far" on interruption (`success` true if finite) [VERIFIED: bundle_adjustment.h doc comment on `BundleAdjust`]; vertex estimates after a finished g2o iteration are consistent (LM applies the accepted step and `discardTop`s the saved state).

Sketch (algs, names are suggestions):
```cpp
// bundle_adjustment.h (append at the end of each struct)
struct BundleAdjustmentOptions {
    /* ...existing... */
    /// Evaluated after every finished LM iteration k >= 0 (so at least one iteration always
    /// completes under it); true ends the run with budget_reached = true and the estimates of
    /// the iteration that just finished. A should_stop that also fires wins.
    std::function<bool()> budget_exhausted;
};
struct BaResult {
    /* ...existing... */
    bool budget_reached = false;
    std::vector<double> iteration_chi2;   // plain chi2 after each finished iteration (D-03)
    std::vector<double> iteration_ms;     // wall time of each iteration (D-03)
};
```
Per-iteration measurement for D-03 goes into the same post-iteration action: `activeChi2()` is valid there (the LM step that was accepted left its errors computed), but after a *rejected* last trial the errors are stale, so call `optimizer.computeActiveErrors()` first (one residual pass, small against a multi-second iteration) [VERIFIED: sparse_optimizer.h:163 declares `double activeChi2() const;` and :169 `activeRobustChi2()`]. Time stamps use `std::chrono::steady_clock` between consecutive post-iteration calls.

### Pattern 2: Cutting inside an iteration (D-04, D-06) - what g2o actually gives

**What g2o does** [VERIFIED by reading the vendored source]:
- `SparseOptimizer::optimize` loops `for (int i = 0; i < iterations && !terminate() && ok; i++)` (sparse_optimizer.cpp:415): the flag is read at the top of each outer iteration only.
- The LM `solve()` reads it in `} while (rho < 0 && qmax < _maxTrialsAfterFailure->value() && !_optimizer->terminate());` (optimization_algorithm_levenberg.cpp:146-147): only between *rejected* trial steps (`rho < 0`). An accepted first trial exits the loop without looking at the flag.
- `buildSystem`, the linear solve and the residual passes contain no check.
- `terminate()` is `_forceStopFlag ? (*_forceStopFlag) : false` over a plain `bool*` (sparse_optimizer.h:183).

**Consequence:** the existing wiring (flag set only inside `StopCheck::Check`, i.e. on the optimizer's own thread between iterations) already is "g2o's force-stop flag". Pointing the same flag at something another thread can write changes little (retry trials only) and is a data race for TSan. So:

**Recommendation (to spike first, before locking D-04/D-06):** a cooperative abort token owned by `BundleAdjust`, polled from our own edge classes (`EdgePixelProjection::computeError`/`linearizeOplus`, `EdgeStereoProjection`) every N-th call via a plain counter (single optimizer thread), reading the stop predicate (atomics already) and the budget predicate (only when `iterations_done >= 1`). On trigger it throws a private `BaAborted`; `BundleAdjust` catches it around `optimizer.optimize(...)` and builds the result from a **snapshot of the estimates after the last finished iteration**, taken in the post-iteration action (about 2.4 MB of point vertices at 100k points, cheap). For the Cholesky solve (not reachable from edges), add a `g2o::LinearSolver` decorator that checks the token before delegating `solve()`; the vendored `LinearSolver::solve(const SparseBlockMatrix&, double*, double*)` is virtual [VERIFIED: third_party/g2o/src/g2o/core/linear_solver.h, `virtual bool solve(...) = 0`], and the same decorator can time `solve()` to give the Jacobian-vs-solve split. Worst-case stop latency then becomes about one linear solve plus the uninterruptible setup (problem build, edge allocation, `buildStructure`), to be **measured and recorded** as D-06 asks; no number is promised.

Why exceptions are plausible: the project already throws (`UsageError`), g2o is built without OpenMP here (`G2O_USE_OPENMP` option defaults OFF in the vendored CMakeLists) so no exception crosses a parallel region, and after a throw the optimizer is destroyed (it owns vertices, edges and the algorithm). Treat this as `[ASSUMED]` until the spike shows no leak/UB under ASan/TSan (Assumption A1). Fallback if the spike fails: keep iteration-granular cuts (budget and stop wait at most one iteration) and say so in DESIGN; `Slam::Stop()` can additionally hide part of the wait by raising the GlobalBA stop flag before joining the Tracker and LoopCloser (new non-blocking API; optional, Assumption A10).

### Pattern 3: Measure first (D-03, D-06, D-07)

Instrumentation to land before any behaviour change, all at `info`/`debug`, no event changes:
1. **Per-iteration lines** from `BundleAdjust` for global BA: `k, chi2_k, ms_k`, and the per-phase split from the `LinearSolver` decorator (`solve` ms). Run mono and stereo corridor1 with `--loop_closing`, grep `app.log`, produce the table the user chooses the default budget from (D-03).
2. **Setup phases** in `GlobalBundleAdjuster::Run`: ms to build `BaProblem` / g2o graph / structure, so the uninterruptible prefix of the stop wait is known.
3. **Stop latency:** log from `GlobalBundleAdjuster::Stop()` the time between raising `stop_requested_` and the join when a run was active ("Global BA stopped a running run in X ms"), and have the app print `slam.Stop()` wall time. For a repeatable stop-while-running case use the Phase 2 trick `--max-frames=N` placed just after a known loop correction (stereo run `accept_stereo/run1` corrected loops at Frames 728, 1481, 1939, 2020; the 4th global BA ran 47.8 s) rather than relying on luck.
4. **Memory marks** (D-07): `mallinfo2().uordblks` (live heap) and `VmRSS` / `VmHWM` logged at: Mapper before/after `WorkingCopy` construction; GlobalBA before `RunGlobalBa`, after `BaProblem` built, after g2o graph built, after solve, after run finished; after Slam start/stop. Controlled runs for attribution (peak RSS from `corridor1_runs.sh`): baseline (no loop closing), `--loop_closing --loop_dry_run` (LoopCloser replica + work copies, no GBA), `--loop_closing --no_global_ba`, `--loop_closing`. Recorded anchors are above; the incremental differences are what to report.
5. **Re-measure map loss after loop corrections** (GBA-01): at least three mono and three stereo full-sequence runs with global BA on and the budget set; record `maps` and `RecentlyLost/Lost` counts from `summary.tsv`. Phase 2 acceptance already shows one map in all six runs with global BA on [VERIFIED: accept_mono / accept_stereo summary.tsv, `maps` column = 1 in all], so this is a confirmation, not a hunt.

### Pattern 4: Relocalization across maps (D-10, D-11)

Facts [VERIFIED by reading code]:
- `Relocalize(const MapReplica&, ...)` takes one replica: Frame database query, `RelocalizationCandidates` grouping with that replica's covisibility, per-candidate `SearchByBoW`, RANSAC rounds, `OptimizeMatchedPose(replica, ...)`, `SearchFromFrame(..., replica, ...)` (relocalizer.cpp). `RelocalizationOptions` has no candidate cap [VERIFIED: relocalizer.h; fields end at `second_pass_max_distance`], and its documented behaviour is "every candidate group at >= 0.75 x best is kept".
- `FrameDatabase::Query` applies `min_common_ratio` relative to *that database's* best common-word count [VERIFIED: libs/algs/include/voyahslam/bow/frame_database.h, `max_common` then `threshold = min_common_ratio * max_common`], and returns `score` = L1 BoW score, comparable across databases.
- `AtlasReplica` exposes `map_ids()` and `map(id)` [VERIFIED: atlas_replica.h]; `Tracker::map_replica()` returns the active map only, and every Tracker step (`TrackLocalMap`, `OptimizeAndDropOutliers`, `BuildLocalMap`) uses `map_replica()` [VERIFIED: tracker.h/.cpp].
- Frame ids are unique across maps (merges keep ids), so a candidate Frame identifies its map unambiguously.
- With corridor1 as the data: failed relocalization attempts logged 0 candidates 101 times, 1: 38, 2: 20, 3: 6, 4: 1, 5: 1 (two Phase 2 runs, `merge_stereo/run1` and `accept_mono/run1`; grep of `app.log`) [VERIFIED: app.log grep]. A cap of 10 (the TODO's "for example the top 10 groups") would not bind on one map; with several maps it bounds cost. Default `max_candidates = 10` is `[ASSUMED]` until the multi-map run data is in (A5).

Design:
- Add an overload `Relocalize` over a list of `(map_id, const MapReplica*)` (or over the `AtlasReplica`); keep the single-replica form for the existing tests (they call `Relocalize` directly via `RelocalizeDirectly`).
- Step 1: one `vocabulary.Transform` (already once per attempt). Step 2: per map, `Query` then `RelocalizationCandidates` (grouping uses that map's covisibility). Merge the per-map group lists, apply the 0.75 cut against the **global** best group score, sort by group score, truncate to `max_candidates` (D-11). The `Candidate` struct gains a replica pointer and map id; steps 3-6 use it instead of the single `replica`. `RelocalizationResult` gains `map::MapId map_id` (the winner's map).
- Which maps are searched: all live maps with more than `min_map_frames_to_relocalize` Frames; the Tracker's own active map always.
- **Entry rule gap (decision for the planner/user):** today `TrackMeasurement` enters `RecentlyLost` only when `map_replica().num_keyframes() > min_map_frames_to_relocalize` (10), else final `Lost` at once [VERIFIED: tracker.cpp, `TrackMeasurement`]. The commonest loss after a blackout is a *young* map 2 with few Frames; it goes straight to Lost, so old maps are never searched and D-10 would help only a Tracker lost in an already large second map. Recommended: enter `RecentlyLost` also when any old map is large enough to search (the tiny active map is simply skipped as a search target). This is consistent with D-10's wording ("during the existing window ... before the Tracker gives up") but widens when the window opens; ask the user (Open Question 1).

### Pattern 5: Reactivation protocol (D-12) - Mapper path and Tracker handshake

Mapper side, facts [VERIFIED by reading]:
- The Mapper already holds every map (`std::map<map::MapId, MapState> maps_`, node-based so pointers are stable; `active_`, cached `active_state_`) and `MergeWorkingCopy` already swaps `active_` / `active_state_` [VERIFIED: mapper.h].
- `CreateTransaction()` sets `map_id = *active_`, `map_epoch = Active().map_epoch`, `active_map = active_` [VERIFIED: mapper.cpp:408-419]. After the swap, calling it yields a correct reactivation transaction with every part empty.
- `AtlasReplica::Apply` applies a transaction of a live map (no-op for empty parts), then drops `removed_maps`, then takes `active_map` [VERIFIED: atlas_replica.h `Apply`]. So a replica needs no new field. Every other consumer (LoopCloser, GlobalBA, MapFollower, viewer `SceneState`) uses the same rule or a documented no-op; the GlobalBA already drops a pending run when the active map changes (`active != previous`).
- `OnTrackingLost` keeps a lost map iff `num_frames >= options_.atlas.min_frames_to_keep` and publishes `removed_maps` otherwise [VERIFIED: mapper.cpp:213-235]. Factor this into one `SetAside(lost)` used by the final-loss path and the reactivation path, and put the old-map cap and the base-map rule there.
- `Slam::MapperOptionsFor` forces `min_frames_to_keep = SIZE_MAX` without a loop closer [VERIFIED: libs/slam/src/slam/slam.cpp:17 `if (!has_loop_closer) options.atlas.min_frames_to_keep = SIZE_MAX;`]. D-13's opt-in must bypass this: `if (!has_loop_closer && !options.atlas.keep_lost_maps)`. A disabled `LoopCloser` holds no replica (it drops events when `!enabled`) [VERIFIED: loop_closer.cpp:58], so without loop closing the replicas are Mapper + Tracker (+ the app's `MapFollower`).

New Mapper input: a request from the Tracker. Event contract recommendation (plain data, per DEC-2026-10-10-9): `Event::map_id` = the map the Tracker was lost in (same staleness convention as `TrackingLost`), plus `target_map`, `timestamp`. Place the enumerator **before `TrackingLost`** (it must stay last: "keep last: consumers size per-type tables by it" [VERIFIED: libs/events/include/voyahslam/events/event_types.h:18]), which shifts `TrackingLost`'s value: an ABI change, so version 0.11.0 + SOVERSION + a voyah_jni note, exactly as 0.10.0 did for `LoopRejected`/`LoopCandidates`. Update `MapReplica::Apply` / `SceneState::Apply` no-op groups (no `default` there, the exhaustive switches are the guard).

Mapper handler: ignore if `!IsActive(event.map_id)` (stale: the Tracker's own final loss may already have been processed); ignore if the target is not live or is the active map; else `SetAside(active)`, swap `active_`/`active_state_`, update `current_map_id_`, `num_keyframes_`, `num_map_points_`, keep `state_ == Mapping`, publish the empty-part transaction (with `removed_maps` for a discarded old active map and any map evicted by the cap).

Tracker side (handshake, to avoid the in-flight race): after sending the request, the Tracker sets `awaiting_reactivation_ = B`, makes **no further relocalization attempts**, and only checks the timeout. It clears the flag when (a) its replica's active map becomes B (`ApplyEvent` -> `AdoptMap(B)`; state stays `RecentlyLost`, so the next measurement relocalizes inside B by the normal path), (b) B disappears from its atlas (removed by a merge, cap, or discard), or (c) `recently_lost_seconds` elapses (final `Lost` exactly as today). This closes the hazard where a normal recovery in map A after the request would be followed by the Mapper switching to B under a Tracker that is `Tracking` (`AdoptMap` clears `last_frame_`, velocity and reference, which would make the next frame fail). Optional extra safety: run `TrackLocalMap`-style verification against B's replica before sending the request (requires `BuildLocalMap(replica, ...)` parameterised by replica, currently fed `map_replica()`), so a weak match never costs the active map its place.

### Pattern 6: Scale-distance gate in `SearchFromFrame` (D-15)

ORB-SLAM3's gate in `SearchByProjection(Frame&, KeyFrame*, ...)` is `if(dist3D<minDistance || dist3D>maxDistance) continue;` with `GetMinDistanceInvariance() = 0.8f * mfMinDistance` and `GetMaxDistanceInvariance() = 1.2f * mfMaxDistance`, `mfMaxDistance = dist*levelScaleFactor`, `mfMinDistance = mfMaxDistance/pFrame->mvScaleFactors[nLevels-1]` [VERIFIED: /home/vahagn/git/ORB_SLAM3/src/MapPoint.cc:105-109 and 502-512, src/ORBmatcher.cc:1889+]. The repo already implements the same formula elsewhere (`FuseMatches`, `SearchBySim3Projection`): `max_distance = reference.distance * level_scale^reference.level`, `min_distance = max_distance / level_scale^max_level`, accept `distance` in `[(1 - scale_slack) * min_distance, (1 + scale_slack) * max_distance]`, with `ProjectionMatcherOptions::scale_slack = 0.2` and `max_level = 7` [VERIFIED: projection_matcher.h:36 `double scale_slack = 0.2;`, fuse_matcher.h:126-131]. `SearchFromFrame` today documents "there is no viewing-angle or scale-distance gate" and computes the camera `centre` and `reference` already, so the gate is a few lines before `PredictLevel` plus tests in `projection_matcher_test.cpp` (`SearchFromFrameTest`: one point at (0,0,5), level 0; add a point just inside and just outside the window, and a mutant check that a too-near point is rejected).

### Pattern 7: MLPnP comparison (D-15)

A study that may change nothing. Current solver: Lambda Twist P3P inside `SolvePnPRansac` (pnp.h), followed by `OptimizeMatchedPose`. MLPnP uses bearing-vector covariances and needs no minimal-solver disambiguation (TODO). Plan it as: an experimental `RelocalizationOptions` switch or a benchmark, implemented in `voyah_algs` from the paper (Urban et al. 2016) and OpenGV, run on the corridor1 blackout runs (`--drop_frames`) for success rate and time per attempt (DESIGN smoke: about 10 ms per attempt today). Adopt only on a clear win and at a user checkpoint; otherwise record the numbers in DESIGN and close the TODO item. Licensing of any ported code: Assumption A4.

### Pattern 8: Old-map cap and the base map (D-14)

Add `AtlasOptions::max_old_maps` (default chosen from data; Assumption A5) and `keep_lost_maps` (D-13), appended after `merge_window` [VERIFIED: mapper.h:107-113 `min_frames_to_keep = 10; ... merge_window = 25;`]. The Mapper keeps `std::optional<map::MapId> base_map_` set when the first map is created. **A merge absorbs the *active (query)* map into the match map** [VERIFIED: mapper_merge.cpp:38-40 `absorbed_id = event.query_map_id; target_id = event.match_map_id;`], and after reactivation the active map can be the base map, so the base map *can* be the absorbed one: on a merge, `if (absorbed == base_map_) base_map_ = target` (D-14 "inherits the protection"). When the cap is exceeded, evict the map with the fewest Frames among old maps other than the base map (Open Question 3 on whether the just-lost map is a candidate). The eviction is one more id in the same `removed_maps` of the loss/reactivation transaction.

### Anti-Patterns to Avoid
- **Using `G2OBatchStatistics` / `setComputeBatchStatistics(true)` in production code.** The "global stats" pointer is a plain `static G2OBatchStatistics* _globalStats` [VERIFIED: third_party/g2o/src/g2o/core/batch_stats.h:81, batch_stats.cpp:34], shared by every optimizer in the process: the Mapper's local BA and the GlobalBA run concurrently, so enabling it for the global BA makes the other optimizer write into its record (race, wrong numbers). Use the post-iteration action and the solver decorator instead.
- **Publishing a "budget reached" result through the interrupted path** (or the reverse). `RunGlobalBa` and `GlobalBundleAdjuster::Run` treat `interrupted` as "publish nothing"; budget and interruption need separate flags and separate counters.
- **Writing the active map from the Tracker.** The Tracker must ask; only the Mapper changes `active_map`.
- **Re-deriving candidate scores per map.** Keep the cut and the cap global; per-map cuts would let a poor map contribute candidates the best map's score would have excluded.

## Don't Hand-Roll

| Problem | Don't build | Use instead | Why |
|---------|-------------|-------------|-----|
| Reactivation transaction | A new transaction field or a new apply path in every consumer | `Mapper::CreateTransaction()` right after switching `active_`, empty parts, `active_map = B` | `AtlasReplica::Apply` already applies it; fewer ABI changes. |
| Per-iteration chi2 / timing | `G2OBatchStatistics` | the existing `StopCheck` post-iteration action + `computeActiveErrors()` | Global static, not thread-safe (Anti-pattern 1). |
| Scale-distance bounds | A new formula | the `FuseMatches` / `SearchBySim3Projection` formula with `scale_slack` | Same values as ORB-SLAM3's `0.8 * min`, `1.2 * max`. |
| Candidate grouping across maps | A new grouping | `RelocalizationCandidates` per map, then a global merge by group score | Already tested; frame ids are globally unique. |
| Deterministic budget tests | A mocked clock | a `std::function<bool()>` predicate that counts polls | Matches the existing `should_stop` tests. |
| Heap attribution | A custom allocator | `mallinfo2()` marks + peak RSS runs | Cheap, enough for a D-07 split. |

**Key insight:** every piece of this phase has an existing seam (post-iteration action, `removed_maps`/`active_map`, replica rule, scale formula, candidate grouping); the work is wiring plus the two mechanisms called out (in-iteration abort, reactivation handshake).

## Common Pitfalls

### Pitfall 1: Assuming g2o's force-stop flag cuts an iteration
**What goes wrong:** D-06 is implemented as "point the flag at the stop request" and `Slam::Stop()` still waits 5-7 s on a full stereo map.
**Why it happens:** the flag is polled only at the top of `optimize()`'s loop and between rejected LM trials (see Pattern 2). The existing `StopCheck` already feeds it.
**How to avoid:** measure per-phase iteration time first; implement the cooperative abort token and the `LinearSolver` decorator; record the measured remaining wait as D-06 asks.
**Warning signs:** `Stop()` time unchanged after the change; "interrupted after" in the log still lands at an iteration boundary.

### Pitfall 2: A plain `bool*` flag written from another thread
**What goes wrong:** TSan reports a race (the phase's guard is "TSan after GBA changes"), and g2o can in theory cache the read.
**How to avoid:** keep stop/budget state in `std::atomic` predicates read by our own code; never hand g2o a cross-thread-written `bool*`.

### Pitfall 3: Budget result confused with an interrupted result
**What goes wrong:** the partial result is dropped (nullopt) or, worse, an interrupted/superseded run publishes a half-optimized map.
**How to avoid:** distinct `budget_reached` vs `interrupted`; `GlobalBundleAdjuster::Run` must still drain the inbox at each poll (`ApplyArrived`) so arriving transactions are released, and a **superseded** run (newer correction, active map changed) still publishes nothing even if the budget also expired. Precedence: stop request, then superseded, then budget.

### Pitfall 4: The first Frame in a reactivated map breaks the slot invariant
**What goes wrong:** `Mapper::AddKeyFrame` asserts `id.value == Active().first_slot.value + Active().keyframes.size()` [VERIFIED: libs/slam/src/mapping/mapper.cpp:330, quoted]. Frame ids are global and never reset, so in a reactivated older map the next id is far beyond `first_slot + size`. Debug asserts; Release `emplace_back`s into the wrong slot and `FindRecordIn` (index = id - first_slot) returns wrong or null records.
**Why it happens:** the invariant "the active map holds the newest Frame" held until now; merges keep it because the absorbed (active) map holds the newest Frame.
**How to avoid:** before `emplace_back`, `Active().keyframes.resize(id.value - Active().first_slot.value)` (empty `std::optional` slots), then add; `ConnectToParent` already picks the previous newest *alive* Frame by reverse search, and culling treats empty slots as culled. Cost is one empty `optional<KeyFrameRecord>` per skipped id (a few hundred KB for 1500 skipped ids, `[ASSUMED]` size). Add a Mapper unit test that reactivates a kept map and creates a Frame in it (and a Debug-build assert that the slot index equals the id offset).

### Pitfall 5: Stale and in-flight reactivation requests
**What goes wrong:** the Mapper reactivates B after the Tracker already recovered in A or already went `Lost`; the Tracker is then `Tracking` or `Lost` with an adopted map it never asked for (`Lost` forwards `InitializationMeasurement`s to a Mapper that is no longer `Initializing`, and the Tracker stays stuck).
**How to avoid:** the Mapper ignores a request whose `Event::map_id` is not the active map (same rule as `TrackingLost`); the Tracker stops attempting relocalization while a request is outstanding (Pattern 5). Test both orders.

### Pitfall 6: A young map never searches old maps
**What goes wrong:** a Tracker lost in a 5-Frame map 2 goes straight to final `Lost` because `min_map_frames_to_relocalize` is 10 [VERIFIED: relocalizer.h:31], so ATLAS-01 never triggers in the most common case.
**How to avoid:** decide the entry rule explicitly (Open Question 1). Note that the integration and relocalization unit tests set `min_map_frames_to_relocalize = 0` (TODO "Synthetic maps make few Frames"), so they would hide the gap; the new tests should use the real default for at least one case.

### Pitfall 7: `MapperOptionsFor` silently discards
**What goes wrong:** `keep_lost_maps = true` without loop closing still discards because `MapperOptionsFor` overwrites `min_frames_to_keep`. **How to avoid:** condition the override on the new option; test with the existing `LostMapsDiscardedWithoutLoopClosing` shape (default stays discard; option keeps).

### Pitfall 8: Base-map protection lost in a merge or by size
**What goes wrong:** the first map is absorbed (after reactivation it can be the query map) and the merged map is no longer protected, or the first map is discarded by the 10-Frame rule while still marked base. **How to avoid:** update `base_map_` on every merge; define what happens when the base map itself is discarded by `min_frames_to_keep` (Open Question 3).

### Pitfall 9: Freed memory does not lower peak RSS
**What goes wrong:** D-08's "free optimizer data right after a run" shows no RSS change. **Why:** with glibc, many small freed blocks (g2o edges, vertices) go back to the heap, not the OS (`[ASSUMED]`, A3); peak RSS is set during the run anyway. **How to avoid:** judge reductions by `mallinfo2().uordblks` marks and by peak RSS; use `malloc_trim(0)` only if the live-heap numbers show a real drop that RSS hides; Android's bionic allocator behaves differently (Phase 5).

### Pitfall 10: Option aggregates and the ABI
**What goes wrong:** inserting a field in `GlobalBaOptions`, `RelocalizationOptions` or `AtlasOptions` shifts designated-initializer users and the layout the binding was built against (TODO already records `RelocalizationOptions::enabled` was inserted first). **How to avoid:** append new fields at the end; bump to 0.11.0 + SOVERSION; write the voyah_jni note (event enumerator shift, new options, new counter accessors).

### Pitfall 11: The merge integration tests are the slowest part of `check_all`
**What goes wrong:** a new Slam-level relocalization test with loop closing on adds minutes. **How to avoid:** D-13 makes a no-loop-closing Slam test possible (no LoopCloser/GlobalBA threads); keep the cross-map logic mostly in Tracker-fixture unit tests (`TrackerMergeTest`-style multi-map fixtures already exist) and add one lock-step Slam test.

## Code Examples

Verified patterns from the repo (the new code follows them).

### Reactivation transaction (Mapper), shape only
```cpp
// Source: libs/slam/src/mapping/mapper.cpp CreateTransaction (lines 408-419), OnTrackingLost (213-235)
// After SetAside(active) and switching active_ / active_state_ to `target`:
auto transaction = CreateTransaction();      // map_id = target, map_epoch = target.epoch, active_map = target
if (discarded_previous) transaction->removed_maps.push_back(previous);
for (const map::MapId evicted : evicted_by_cap) transaction->removed_maps.push_back(evicted);
observable_.Notify(std::move(transaction));  // every replica applies it by the existing rule
```

### The loss path it generalizes
```cpp
// Source: libs/slam/src/mapping/mapper.cpp:213-235 (OnTrackingLost), values quoted
const bool keep = num_frames >= options_.atlas.min_frames_to_keep;
auto transaction = CreateTransaction();
if (!keep) { transaction->removed_maps.push_back(lost); }
transaction->active_map.reset();
```

### Existing scale-distance formula to reuse
```cpp
// Source: libs/algs/include/voyahslam/features/fuse_matcher.h:126-131 (same in SearchBySim3Projection)
const double max_distance = point.reference.distance * std::pow(options.level_scale, point.reference.level);
const double min_distance = max_distance / max_level_scale;
if (distance < (1.0 - options.scale_slack) * min_distance ||
    distance > (1.0 + options.scale_slack) * max_distance) { continue; }
```

### Existing deterministic poll-count test shape for BundleAdjust
```cpp
// Source: libs/algs/tests/optimization/bundle_adjustment_test.cpp:742-753
// should_stop is evaluated once before the first iteration (call 1) and after every LM iteration.
options.should_stop = [&calls] { return ++calls >= 3; };
// -> the budget predicate test is the same with budget_exhausted: expect exactly k iterations,
//    budget_reached true, interrupted false, cost below the input cost.
```

## State of the Art

| Old approach | Current approach | Changed | Impact |
|--------------|------------------|---------|--------|
| Global BA runs to completion or is interrupted at an iteration boundary and loses all work | Time budget with partial result (this phase) | Phase 3 | Mono runs interrupted by the next correction after 22-40 s (Phase 2 `accept_mono` logs: "interrupted after 40398.6 ms", "32652.0", "22925.9") no longer discard everything once the budget is below that. |
| Lost maps kept only with loop closing, active-map-only relocalization (DEC-2026-10-10-23) | Optional keep-lost-maps without loop closing, relocalization into inactive maps | Phase 3 | ORB-SLAM3 itself relocalizes in the current map only; this goes beyond it by design (ATLAS-01). |
| `SearchFromFrame` with no scale gate | ORB-SLAM3's min/max invariance distance check | Phase 3 | Fewer wrong projections at implausible depth during relocalization verification. |

**Deprecated/outdated:** the TODO item "Relocalization into inactive maps (after map merging, step 5): `RecentlyLost` searches only the active map" is superseded by this phase; the "cap the relocalization candidates", "scale-distance gate" and "MLPnP" TODO items close with it. Move them in `docs/TODO.md` with the change.

## Assumptions Log

| # | Claim | Section | Risk if Wrong |
|---|-------|---------|---------------|
| A1 | A cooperative abort that throws out of our edge `computeError`/`linearizeOplus` and is caught around `optimizer.optimize()` is safe with the vendored g2o (no leak/UB after destroying the optimizer; no OpenMP region) | Pattern 2 | The in-iteration cut (D-04/D-06) cannot be delivered; fall back to iteration-granular stop and say so in DESIGN. Needs a spike under ASan/TSan before locking. |
| A2 | The superlinear growth of global BA time (stereo: 544 Frames 4.9 s, 1162 Frames 17.2 s, 1489 Frames 36.8 s, 1527 Frames 47.8 s, from `accept_stereo/run1/app.log`) is dominated by the sparse Cholesky fill-in, not the Jacobians | Pattern 3 | If Jacobians dominate, the abort check in edges covers most of an iteration and the `LinearSolver` decorator matters less; the measurement in Pattern 3 decides. |
| A3 | glibc does not return freed small blocks to the OS, so freeing g2o data right after a run lowers live heap but not necessarily RSS | Pitfall 9 | D-08's "free right after a run" might look like a win or a non-win depending on allocator; measure with `mallinfo2`. |
| A4 | A port of MLPnP written from the paper and OpenGV (BSD) avoids the GPL entanglement of ORB-SLAM3's `MLPnPsolver.cpp`, whose file header carries both the GPLv3 ORB-SLAM3 notice and Steffen Urban's BSD-style notice (read this session) | Pattern 7 | A licence problem if code is copied; the project has an open licence item (VOCAB-01). Needs the user's call before any port. |
| A5 | Defaults `RelocalizationOptions::max_candidates = 10` and a small `max_old_maps` (the cap number is unmeasured) | Patterns 4, 8 | Too low a cap hurts recall; too high leaves memory unbounded. Both are "default from measurement" per CONTEXT; the number above is a starting point only. |
| A6 | Global BA's share of the loop-closing memory is about 0.85-0.9 GB and the LoopCloser replica plus work copies about 0.6 GB (subtraction of recorded peak RSS: baseline 1.46-1.49 / `--loop_dry_run` 2.08-2.10 / full 2.93-2.97 stereo; mono 0.88-0.99 / 1.52-1.54 / 2.39-2.43) | Summary | The per-component split is inferred, not measured; D-07's job. The dry run discards corrections, so it may not exercise every copy a full run does. |
| A7 | A new dedicated request event is preferable to reusing `FrameTracked` for the reactivation request | Pattern 5 | If the user prefers no ABI change, the `FrameTracked` route works but overloads its meaning and carries a heavy payload. User-visible: minor version 0.11.0 either way if any option/event layout changes. |
| A8 | The package version for this phase is 0.11.0 with a SOVERSION bump | Pitfall 10 | Phase 2 used a minor for new event type plus option fields (0.10.0); a patch would be wrong for an enumerator shift. User decides at the release step as before. |
| A9 | An empty `std::optional<KeyFrameRecord>` slot costs a few hundred bytes, so slot padding in a reactivated map is negligible | Pitfall 4 | If slots are much larger, padding thousands of ids costs MBs; switch the slot store to an offset map. |
| A10 | Raising the GlobalBA stop flag before joining the Tracker and LoopCloser in `Slam::Stop()` shortens the wait without breaking Phase 1 semantics | Pattern 2 | The stop order `Tracker, LoopCloser, GlobalBA, Mapper` is a documented convention; changing it needs a DESIGN note and a new non-blocking API. Optional. |

## Open Questions

1. **When does the RecentlyLost window open?**
   - What we know: only maps with more than 10 Frames enter `RecentlyLost`; D-10 searches old maps "during the existing window".
   - What's unclear: a young map 2 (the usual case after a blackout) goes straight to `Lost`, so old maps are never searched for it.
   - Recommendation: open the window also when any searchable old map exists (the young map is skipped as a target). Needs the user's confirmation because it changes when `TrackingLost(final=false)` is published.

2. **Request event vs. no ABI change for the reactivation request.** Recommendation in Pattern 5 (new event, 0.11.0). The fallback is `FrameTracked` reuse. D-12 pre-approves the cost; confirm at plan review.

3. **Cap semantics.** D-14: "the smallest of the other old maps is discarded". Is the map that was just set aside a candidate for eviction (it may be the smallest), or only the maps that were already old? And what happens if the base map itself is discarded by the 10-Frame rule (is protection void, or does it pass to the next first map)? Recommendation: the just-set-aside map is a candidate; protection is void if the base map no longer exists. Confirm.

4. **Where does the global-BA time budget clock start?** Recommendation: at the start of `GlobalBundleAdjuster::Run` (includes problem build), so the budget is a wall-clock promise; D-05's "at least one iteration" then may overshoot by the setup plus one iteration on huge maps. Confirm.

5. **Should the Tracker verify in the old map before requesting reactivation?** Recommended (cheap local-map check in B's replica) but requires making `BuildLocalMap`/`OptimizeAndDropOutliers` replica-parameterised. Optional scope; decide in planning.

6. **What default budget and caps?** By design they come from the data steps and user checkpoints (D-03, D-07/D-08, D-11, D-14); nothing to decide now except the checkpoint order (below).

## Environment Availability

| Dependency | Required By | Available | Version | Fallback |
|------------|------------|-----------|---------|----------|
| CMake (CLion bundle or >= 3.23) | build, `check`, `check_all` | yes | `/home/vahagn/.local/bin/cmake` (version not queried) | CLion bundle |
| Ninja | builds | yes | `/usr/bin/ninja` | Makefiles (Debug tree has a Makefile) |
| Debug / TSan / ASan build trees | tests, sanitizer gates | yes | `cmake-build-debug`, `cmake-build-tsan`, `cmake-build-asan` present in repo root | recreate with `conan install ... -o with_tests=True` |
| Release tree with apps | corridor1 measurements | yes | `build/build/Release/examples/full_slam/{binocular,monocular}_full_slam` (built 2026-11-06 17:51; verify it matches the commit under test before runs) | rebuild Release |
| corridor1 dataset | all corridor1 gates | yes | `~/Downloads/dataset-corridor1_1024_16` | none |
| ORB vocabulary (binary) | relocalization, loop closing | yes | `~/data/vocabulary/ORBvoc.bin` | none (no vocabulary, no relocalization) |
| `/usr/bin/time`, python3 | `corridor1_runs.sh`, `ate.py` | yes | system | none |
| valgrind | optional heap analysis | yes | `/usr/bin/valgrind` (too slow for full corridor1 runs) | `mallinfo2` marks |
| `perf` | profiling the BA iteration | **no** (unusable) | `/proc/sys/kernel/perf_event_paranoid` = 4 [VERIFIED: cat] | in-process timers via the `LinearSolver` decorator and post-iteration timing |
| heaptrack | heap profiling | no | not installed | `mallinfo2` marks + peak RSS runs |
| Machine | run timing | 22 cores, 30 GB RAM [VERIFIED: nproc, free -g] | | Runs are timing-sensitive: never run builds/tests during a corridor1 run (`corridor1_runs.sh` refuses to start while an app runs) |

**Missing dependencies with no fallback:** none.
**Missing dependencies with fallback:** `perf`, heaptrack (use in-process timers and heap marks).

## Validation Architecture

(`workflow.nyquist_validation` is not set to false in `.planning/config.json`; the key is absent, so this section is included. Per project memory, no tests are added only to fill post-phase gaps: the unit tests below are the TDD tests of the new code, and the corridor1 gates are manual release-gate steps.)

### Test Framework
| Property | Value |
|----------|-------|
| Framework | GoogleTest via `gtest_discover_tests` + `ctest`; labels `unit`, `integration`, `vocabulary` |
| Config file | `cmake/VoyahTests.cmake`; `libs/<lib>/tests/CMakeLists.txt` |
| Quick run command | `cmake --build cmake-build-debug/build/Debug --target check` (about 10 s plus build; 869 tests) |
| Full suite command | `cmake --build cmake-build-debug/build/Debug --target check_all` (about 140 s; 910 tests) |
| Targeted | `cmake-build-debug/build/Debug/libs/<lib>/tests/voyah_<lib>_tests --gtest_filter='...'` (integration binary: `voyah_integration_tests`) |

### Phase Requirements -> Test Map
| Req ID | Behavior | Test Type | Automated Command | File Exists? |
|--------|----------|-----------|-------------------|-------------|
| GBA-01 | `BundleAdjust` with a budget predicate that fires after poll k: exactly k iterations, `budget_reached` true, `interrupted` false, cost below input, at least one iteration even when the predicate is true at once (D-05) | unit | `voyah_algs_tests --gtest_filter='BundleAdjust*Budget*'` | extend `libs/algs/tests/optimization/bundle_adjustment_test.cpp` (stop tests at lines 717-790) |
| GBA-01 | `should_stop` wins over the budget; interrupted still returns an interrupted result | unit | same filter | extend same file |
| GBA-01 | In-iteration abort restores the last finished iteration's estimates (the spike's contract), no leak under ASan | unit | `voyah_algs_tests --gtest_filter='BundleAdjust*Abort*'` | Wave 0, same file |
| GBA-01 | `RunGlobalBa` returns a solution on a budget stop, nullopt on a stop request | unit | `voyah_slam_tests --gtest_filter='GlobalBaProblemTest.*Budget*'` | extend `libs/slam/tests/global_ba/global_ba_test.cpp` (`InterruptedReturnsNothing` at 304) |
| GBA-01 | `GlobalBundleAdjuster` publishes a budget-reached result as a normal `GlobalBAFinished`, counts it apart from interrupted, publishes nothing when superseded in the same run; Mapper merges it unchanged | unit | `voyah_slam_tests --gtest_filter='GlobalBundleAdjusterTest.*Budget*:MapperGlobalBa*'` | extend `libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp`, `mapper_test.cpp` |
| GBA-01 | `Stop()` while a run is active returns promptly and publishes nothing (existing contract kept) | unit | `voyah_slam_tests --gtest_filter='GlobalBundleAdjusterTest.Stop*'` | exists (lines 479, 507) |
| GBA-01 | Defaults pinned (`GlobalBaOptions` budget default, option order appended) | unit | `voyah_slam_tests --gtest_filter='*GlobalBaOptions*'` | Wave 0 |
| ATLAS-01 | Scale-distance gate: a point inside / just outside `[(1-slack) min, (1+slack) max]` | unit | `voyah_slam_tests --gtest_filter='SearchFromFrameTest.*'` | extend `libs/slam/tests/features/projection_matcher_test.cpp` (class at line 441) |
| ATLAS-01 | `Relocalize` over two replicas returns the winner's `map_id`, honours the global 0.75 cut and `max_candidates`, single-replica behaviour unchanged | unit | `voyah_slam_tests --gtest_filter='Relocalization*'` | extend `libs/slam/tests/tracking/relocalization_test.cpp` |
| ATLAS-01 | Mapper: old-map cap evicts the smallest non-base map; base map survives; base protection follows a merge; `keep_lost_maps` keeps without loop closing; default still discards | unit | `voyah_slam_tests --gtest_filter='Mapper*Atlas*:Mapper*Cap*'` | extend `libs/slam/tests/mapping/mapper_test.cpp`; `SlamTest.LostMapsDiscardedWithoutLoopClosing` (line 1757) stays |
| ATLAS-01 | Mapper: reactivation ignores a stale request, sets the active map aside by today's rule, publishes the empty-part transaction with `active_map = B`, and a Frame created in the reactivated map gets the right slot (Pitfall 4) | unit | `voyah_slam_tests --gtest_filter='Mapper*Reactivat*'` | Wave 0, `mapper_test.cpp` |
| ATLAS-01 | Tracker: RecentlyLost in the active map relocalizes into an inactive map's scene (request published, no attempts while awaiting, adopts B, then Tracking), timeout falls back to final `Lost`, normal recovery in the active map unaffected | unit | `voyah_slam_tests --gtest_filter='Tracker*Atlas*:Tracker*Reactivat*'` | extend `libs/slam/tests/tracking/tracker_test.cpp` (multi-map fixtures: `TrackerMergeTest` at 1224) |
| ATLAS-01 | ROADMAP criterion 4, synthetic scenario at Slam level: scene A, blackout (map 1 kept), scene B grows map 2 past 10 Frames, short second blackout (RecentlyLost), return to scene A: relocalizes into map 1, map 2 set aside; run without loop closing using `keep_lost_maps` | integration | `voyah_integration_tests --gtest_filter='SlamTest.*RelocalizesIntoInactiveMap*'` | Wave 0: `RunSetup` has one optional `Blackout`; it needs a second one (lines 576-600 of `libs/slam/tests/integration/slam_test.cpp`) |
| ATLAS-01 | New event: plain-data conventions, enumerator before `TrackingLost`, no-op groups in `MapReplica::Apply` and `SceneState::Apply` | unit | `voyah_events_tests`, `voyahviz_tests --gtest_filter='SceneStateTest.*'` | follow the Phase 2 `LoopRejected` pattern |
| GBA-01/ATLAS-01 | Option defaults pinned (`RelocalizationOptions`, `AtlasOptions`) | unit | `voyah_slam_tests --gtest_filter='*OptionsTest*'` | extend `RelocalizationOptionsTest.SpecDefaults` (relocalization_test.cpp:100) |

### Sampling Rate
- **Per task commit:** the touched test binary with `--gtest_filter`, then `--target check`.
- **Per wave merge / end of a task:** `--target check_all`.
- **After every GlobalBA, Mapper-lifecycle or Tracker-protocol change:** TSan in `cmake-build-tsan` (each binary under `setarch -R`, `--gtest_filter` excluding `*DeathTest*`), expect 0 `WARNING: ThreadSanitizer`; ASan for the abort spike (note: ASan runs abort in g2o today, PLAT-01, so an ASan result on the abort needs the Eigen-malloc workaround or is recorded as not runnable).
- **Phase gate:** `check_all` green, manual gates below recorded in `docs/DESIGN.md`, before `/gsd-verify-work`.

### Wave 0 Gaps
- [ ] Per-iteration chi2/ms (`BaResult::iteration_chi2` / `iteration_ms`), setup-phase timers, heap/RSS marks, stop-latency log lines: needed before the data checkpoints.
- [ ] `libs/slam/tests/integration/slam_test.cpp`: `RunSetup` support for two blackouts (or a second scene) for the criterion 4 scenario.
- [ ] Mapper test seam for reactivation and the cap through `MapperTestAccess` (`libs/slam/tests/test_access.h`, existing struct at line 35); accessors stay private behind it.
- [ ] Spike result for A1 (abort-by-exception) recorded before D-04/D-06 are implemented.

### Manual release-gate steps (not tests; record in DESIGN)
Plain words for each: these need the real dataset and minutes of wall time, so they are run by hand with `tools/corridor1_runs.sh <mode> <label> <n> [flags]` under `${VOYAHSLAM_RUNS:-$HOME/data/voyahslam-runs}/phase3` (new label per run set; the tool refuses an older `summary.tsv` layout).
- **M1 Budget data (D-03, user checkpoint):** 2 mono + 2 stereo full corridor1 runs with `--loop_closing`, no budget; read the per-iteration chi2 and ms from `app.log`; tabulate chi2 fall per iteration against time; the user picks the default budget. *Why manual:* the real map is the only one with the right size and loop structure.
- **M2 Stop latency (D-06):** stereo with `--loop_closing --max-frames=<just after a corrected loop>`; read "Global BA stopped a running run in X ms" and the app's `Stop()` time; record against the before figure (6-8 s). *Why manual:* a deterministic large-map stop cannot be built in a unit test.
- **M3 Memory split (D-07, user checkpoint):** baseline, `--loop_dry_run`, `--loop_closing --no_global_ba`, `--loop_closing` (mono and stereo, 2 each) plus the in-process heap marks; report each component's share against the anchors; the user sets the memory budget and decides D-08.
- **M4 Map loss and budget effect:** 3 mono + 3 stereo full runs with `--loop_closing` and the chosen budget; ATE no worse than the Phase 2 bars (mono Sim3 0.5845 m, stereo SE3 0.1336 m), one map, `RecentlyLost/Lost` counts, peak RSS, per-run global BA durations (target: stereo no run near 85 s, `Stop()` wait recorded).
- **M5 `--drop_frames` smoke:** `--loop_closing --drop_frames 1500:1700`, 2 mono + 2 stereo, as `merge_*` in Phase 2 (map 1 lost, kept, map 2 merged; 1 merge per run) and also without loop closing but with the keep-lost-maps option; behaviour otherwise unchanged (no false merge, ATE inside the bars). *Note:* this blackout loses map 1 for good and the Tracker then starts map 2, which is exactly the "unchanged otherwise" case; the new path needs the second-map loss of the synthetic test.
- **M6 MLPnP study (D-15):** blackout runs with each solver; record success rate and ms per attempt; closes the TODO item even with no change.
- **M7 TSan pass** (above) and **release gates of Phase 2's shape:** `conan create` for linux-gcc13 static and shared and android-arm64 (the voyah_jni binding needs the 0.11.0 packages and the note), binocular FrameTracked app bar from `01-11` (at least 36 FrameTracked and at least 3 Frames on the 40-frame run) unchanged.

## Security Domain

`security_enforcement` is not set in `.planning/config.json` (absent = enabled); the surface is small because this is an in-process library with no network, auth or file parsing in this phase.

### Applicable ASVS Categories

| ASVS Category | Applies | Standard Control |
|---------------|---------|-----------------|
| V2 Authentication | no | none in scope |
| V3 Session Management | no | none in scope |
| V4 Access Control | no | thread-affinity of Mapper/Tracker state is enforced by `*TestAccess` types (existing pattern); keep new accessors private behind it |
| V5 Input Validation | yes | validate option values at the API boundary the way Phase 1 did (`std::invalid_argument` for argument values; `UsageError` stays for call sequences): negative or non-finite time budget, `max_candidates` 0 with candidates present, `max_old_maps` 0 with a base map |
| V6 Cryptography | no | none |

### Known Threat Patterns for this stack

| Pattern | STRIDE | Standard Mitigation |
|---------|--------|---------------------|
| Unbounded work on adversarial/pathological maps (denial of service by a huge BA or candidate explosion) | Denial of service | the time budget, the candidate cap and the old-map cap are themselves the mitigations; each has a hard upper bound by design |
| Data race on a cross-thread flag read by g2o | Tampering / undefined behaviour | atomics read only by our own code; TSan gate; no cross-thread `bool*` into g2o |
| Event ABI mismatch with the voyah_jni binding (shifted enumerator) | Tampering / information disclosure through a misread event | SOVERSION bump so a 0.10 binding cannot load 0.11 by soname; voyah_jni note; compare enumerators, never stored numbers |
| Exception thrown across library frames (abort token) | Denial of service | catch at the one `optimizer.optimize` call site; never let `BaAborted` leave `BundleAdjust` |
| Stale protocol messages (reactivation request after the world moved on) | Spoofing-like confusion | staleness check on `Event::map_id` against the active map, as `TrackingLost` does |

## Sources

### Primary (HIGH confidence) - code and data read this session
- `/home/vahagn/git/voyah_slam/libs/algs/src/optimization/bundle_adjustment.cpp`, `libs/algs/include/voyahslam/optimization/bundle_adjustment.h` - `StopCheck`, force-stop wiring, interrupted semantics
- `third_party/g2o/src/g2o/core/sparse_optimizer.cpp:415`, `optimization_algorithm_levenberg.cpp:143-148`, `sparse_optimizer.h:163-183`, `batch_stats.h:77-81`, `batch_stats.cpp:34`, `linear_solver.h`, `solvers/eigen/linear_solver_eigen.h:59,162`, `third_party/README.md` - g2o behaviour and pristine-vendoring rule
- `libs/slam/include/voyahslam/global_ba/global_ba.h`, `global_bundle_adjuster.h`, `src/global_ba/{global_ba,global_bundle_adjuster}.cpp`, `src/mapping/mapper_global_ba.cpp`
- `libs/slam/src/mapping/mapper.cpp` (213-235, 242-260, 322-342, 408-419), `mapper.h` (MapState, AtlasOptions, working copies, members), `mapper_merge.cpp:38-125, 195-260`, `src/slam/slam.cpp:14-43`
- `libs/slam/include/voyahslam/tracking/{tracker,relocalizer,atlas_replica,map_replica}.h`, `src/tracking/{tracker,relocalizer}.cpp`, `libs/algs/include/voyahslam/bow/frame_database.h`, `features/projection_matcher.h`, `features/fuse_matcher.h`
- `libs/events/include/voyahslam/events/{event_types,map_transaction,tracking_lost,global_ba_finished}.h`
- `/home/vahagn/git/ORB_SLAM3/src/MapPoint.cc`, `src/ORBmatcher.cc`, `src/MLPnPsolver.cpp` (header) - scale-distance gate and MLPnP provenance
- `~/data/voyahslam-runs/phase2/*/summary.tsv` and `app.log` (global BA durations, peak RSS, relocalization candidate counts, `--drop_frames` logs)
- `docs/DESIGN.md` (2026-10-10 smoke table, Phase 2 smoke, decisions log), `docs/TODO.md` (Global BA, Relocalization, Work-copy cost), `docs/ROADMAP.md`, `.planning/{PROJECT,REQUIREMENTS,STATE}.md`, Phase 1 and 2 contexts and validation files
- Environment probes: `cat /proc/sys/kernel/perf_event_paranoid` (4), `nproc`, `free -g`, `which`

### Secondary (MEDIUM confidence)
- none beyond the above (no web research was needed; every question is answered by the repo and its vendored sources)

### Tertiary (LOW confidence)
- Training knowledge flagged `[ASSUMED]` in the Assumptions Log (glibc allocator behaviour, MLPnP/OpenGV licensing, empty-slot size, exception safety through g2o)

## Metadata

**Confidence breakdown:**
- Standard stack: HIGH - no new dependencies; versions read from the vendored tree.
- Architecture: MEDIUM-HIGH - the existing seams are verified in code; the abort mechanism and the reactivation handshake are designs that still need their spike/tests.
- Pitfalls: HIGH for 1, 4, 6, 7, 10 (read in code); MEDIUM for 5, 8, 9 (reasoned from the code, not yet exercised).
- Memory split: LOW by design (anchors only; D-07 measures it).

**Research date:** 2026-11-06
**Valid until:** about 30 days; invalidated early by any change to `Mapper` slot handling, the event enum, or the vendored g2o.
