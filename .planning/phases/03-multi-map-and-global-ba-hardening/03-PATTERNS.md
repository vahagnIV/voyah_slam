# Phase 3: Multi-Map and Global BA Hardening - Pattern Map

**Mapped:** 2026-11-07
**Files analyzed:** 22 (new or modified)
**Analogs found:** 22 / 22 (one new event type has an exact Phase 2 analog; MLPnP has only a partial one)

All paths below were checked with `git ls-files` (tracked). Line numbers are from live source on 2026-11-07.

## File Classification

| New/Modified File | Role | Data Flow | Closest Analog | Match |
|-------------------|------|-----------|----------------|-------|
| `libs/events/include/voyahslam/events/<reactivate_map>.h` (new, name by planner) | event (plain data) | pub-sub | `libs/events/include/voyahslam/events/loop_rejected.h` | exact |
| `libs/events/include/voyahslam/events/event_types.h` | config (enum) | pub-sub | same file, the `LoopRejected`/`LoopCandidates` insertion | exact |
| `libs/slam/include/voyahslam/tracking/map_replica.h` (`Apply` switch ~l.208-220) | model | event-driven | same switch, `LoopRejected` no-op group | exact |
| `vizualization/src/scene_state.cpp` (switch ~l.38-50) | model | event-driven | same switch, `LoopRejected` no-op group | exact |
| `libs/events/tests/events/event_system_test.cpp` | test | pub-sub | `LoopRejectedTypeTag` / `LoopCandidatesTypeTag` (l.210-275) | exact |
| `libs/algs/include/voyahslam/optimization/bundle_adjustment.h` + `libs/algs/src/optimization/bundle_adjustment.cpp` | utility (optimizer) | batch | `StopCheck` in bundle_adjustment.cpp l.115-150 | exact |
| `libs/slam/include/voyahslam/global_ba/global_ba.h`, `src/global_ba/global_ba.cpp` | service | batch | itself (`RunGlobalBa`, l.60-90) | exact |
| `libs/slam/src/global_ba/global_bundle_adjuster.cpp` (+ `.h` counters) | service (thread) | event-driven | itself (`Run`, l.104-155) | exact |
| `libs/slam/include/voyahslam/mapping/mapper.h` (`AtlasOptions`, `base_map_`, handlers) | service/config | event-driven | `AtlasOptions` l.107-113; `OnTrackingLost` decl l.527 | exact |
| `libs/slam/src/mapping/mapper.cpp` (`ApplyEvent`, `OnTrackingLost` -> `SetAside`, reactivation, slot padding in `AddKeyFrame`) | service | event-driven | `OnTrackingLost` l.212-235, `ApplyEvent` l.113-135 | exact |
| `libs/slam/src/mapping/mapper_merge.cpp` (base-map inheritance) | service | event-driven | itself (absorbed/target ids l.38-40) | exact |
| `libs/slam/src/slam/slam.cpp` (`MapperOptionsFor`) | config | request-response | itself l.14-19 | exact |
| `libs/slam/include/voyahslam/tracking/relocalizer.h`, `src/tracking/relocalizer.cpp` | service | request-response | itself (`Relocalize`, `RelocalizationOptions`) | exact |
| `libs/slam/src/tracking/tracker.cpp` (+ `tracker.h`): entry rule, `TryRelocalize`, `ProcessRecentlyLost`, awaiting-reactivation | service (state machine) | event-driven | itself l.310-350, l.495-515 | exact |
| `libs/algs/include/voyahslam/features/projection_matcher.h` (`SearchFromFrame` gate) | utility | transform | `FuseMatches` / `SearchBySim3Projection` gate in `fuse_matcher.h` ~l.126-131 | role-match |
| MLPnP study (`voyah_algs` geometry, new or benchmark) | utility | transform | `SolvePnPRansac` in `pnp.h` | partial |
| `examples/full_slam/full_slam_common.h` (flags) | config | request-response | existing `LoopRejected` / option flags in the same file | exact |
| `libs/slam/tests/test_access.h` | test helper | request-response | `MapperTestAccess` (l.35+) | exact |
| `libs/slam/tests/mapping/mapper_test.cpp` (`MapperAtlas*`, reactivation, slot) | test | event-driven | `MapperGlobalBa*` and loss tests in same file; event capture at l.65-180 | exact |
| `libs/slam/tests/global_ba/global_ba_test.cpp`, `global_bundle_adjuster_test.cpp` | test | batch | same files (`should_stop` poll-counting, `num_runs_interrupted` checks l.293-518) | exact |
| `libs/slam/tests/features/projection_matcher_test.cpp` | test | transform | `SearchFromFrameTest` l.441-485 | exact |
| `libs/slam/tests/integration/slam_test.cpp` | test | event-driven | `ExpectRelocalizesAfterBlackout` l.925-966 + `RunSetup`/`Blackout` l.573-600 | exact |
| `conanfile.py`, `CMakeLists.txt`, `README.md`, `docs/DESIGN.md`, `docs/TODO.md`, `docs/ROADMAP.md` | config/docs | n/a | commit `344f418` (0.10.0 release) | exact |

## Pattern Assignments

### New reactivation request event (event, pub-sub)

**Analog:** `libs/events/include/voyahslam/events/loop_rejected.h` (whole file, 45 lines)

Header guard + includes + plain data only (no pointer/callback), constructor sets the type tag:
```cpp
#ifndef VOYAHSLAM_EVENTS_LOOP_REJECTED_H
#define VOYAHSLAM_EVENTS_LOOP_REJECTED_H
#include <cstdint>
#include <voyahslam/events/event_types.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/map/map_id.h>
namespace voyahslam::events {
// <comment: who publishes, who consumes, "Plain data only: ... can cross a process boundary.">
struct LoopRejected : Event {
    map::MapId query_map_id{0};
    ...
    LoopRejected() : Event(EventType::LoopRejected) {}
};
}
```
For the new event: `Event::map_id` = the map the Tracker was lost in (staleness convention of `TrackingLost`), plus `map::MapId target_map{0}` and `double timestamp = 0.0`.

**Enum insertion** (`event_types.h` l.10-20): add the enumerator after `LoopCandidates`, before `TrackingLost`; keep the `// keep last` comment on `TrackingLost`:
```cpp
    LoopRejected,    // the Mapper dropped a correction (loop_rejected.h)
    LoopCandidates,  // opt-in per-query diagnosis records of the LoopCloser (loop_candidates.h)
    TrackingLost,  // keep last: consumers size per-type tables by it
```

**No-op groups** (there is no `default`, so `-Wswitch` finds every place): add the new enumerator to the no-op group in
- `libs/slam/include/voyahslam/tracking/map_replica.h` l.213-219 (`case EventType::FrameTracked: ... case EventType::LoopCandidates: break;`)
- `vizualization/src/scene_state.cpp` l.42-49 (`case EventType::MapTransaction: ... case EventType::LoopCandidates: break;`)
- Mapper `ApplyEvent` (mapper.cpp l.113-135) gets a real `case` instead (see Mapper below). Grep `EventType::LoopRejected` for any other exhaustive switch (also `full_slam_common.h`, loop_closer.cpp).

**Test** (`event_system_test.cpp` l.210-275): copy `LoopRejectedTypeTag` (static_asserts on enum order, `make_shared` default checks) and the round-trip test at l.286-312; replace the existing `static_assert` that says `LoopCandidates < TrackingLost` as needed.

---

### `bundle_adjustment.{h,cpp}` (optimizer, batch): budget, partial result, abort

**Analog:** `StopCheck` in `libs/algs/src/optimization/bundle_adjustment.cpp` l.115-150, used at l.219 (`StopCheck stop_check(options.should_stop);`, flag wired via `optimizer.setForceStopFlag(stop_check.Flag())`).

Post-iteration action pattern to extend (budget check, per-iteration chi2 and ms, snapshot):
```cpp
class StopCheck : public g2o::HyperGraphAction {
public:
    explicit StopCheck(const std::function<bool()>& should_stop) : should_stop_(should_stop) {}
    bool Check() { if (!stop_) { stop_ = should_stop_(); } return stop_; }
    bool Stopped() const { return stop_; }
    bool* Flag() { return &stop_; }
    // initializeOptimization also fires the post-iteration actions, with iteration -1.
    g2o::HyperGraphAction* operator()(const g2o::HyperGraph*, Parameters* parameters) override {
        const auto* iteration = dynamic_cast<const ParametersIteration*>(parameters);
        if (iteration != nullptr && iteration->iteration >= 0) { Check(); }
        return this;
    }
private:
    const std::function<bool()>& should_stop_;   // held by reference: keep the caller's std::function alive
    bool stop_ = false;
};
```
Rules to keep: skip iteration -1; new `BundleAdjustmentOptions` / `BaResult` fields are appended last (research Pattern 1); budget predicate evaluated only after a finished iteration (D-05); precedence stop, then superseded, then budget. No `G2OBatchStatistics`.

### `global_ba.cpp` `RunGlobalBa` (service, batch)

**Analog:** itself, l.60-90. Interrupted publishes nothing; budget must not:
```cpp
    ba_options.robust = false;
    ba_options.robust_iterations = 0;
    ba_options.iterations = options.iterations;
    ba_options.should_stop = should_stop;
    const optimization::BaResult result = optimization::BundleAdjust(problem, ba_options);
    if (!result.success || result.interrupted) {
        return std::nullopt;
    }
```
Add `ba_options.budget_exhausted = ...` and keep `budget_reached && !interrupted` returning the solution. `GlobalBaOptions` (global_ba.h l.19-28: `enabled`, `iterations`, `sigma_px`, `level_scale`): append the time-budget field last (apps use designated initializers).

### `global_bundle_adjuster.cpp` `Run` (thread, event-driven)

**Analog:** itself l.104-155. Reuse its sticky-`interrupted` poll, counters and log style:
```cpp
    bool interrupted = false;
    const std::function<bool()> should_stop = [&] {
        if (interrupted) return true;
        if (poll_hook_) poll_hook_();
        interrupted = stop_requested() || ApplyArrived(map_id, map_epoch);
        return interrupted;
    };
    const auto start = std::chrono::steady_clock::now();   // D-19: the budget clock starts here, at the start of Run()
    ...
    if (interrupted) {
        num_runs_interrupted_.fetch_add(1, std::memory_order_acq_rel);
        log_->info("Global BA of map {} at epoch {} interrupted after {:.1f} ms", map_id.value, map_epoch, ms);
        return;
    }
    ...
    log_->info("Global BA of map {} at epoch {}: {} Frames, {} points in {:.1f} ms, result {:.2f} MB", ...);
    if (stop_requested()) { /* num_runs_interrupted_++ ; "discarded: stop requested"; return; */ }
    Publish(map_id, map_epoch, std::move(*solution));
```
Add a `num_runs_budget_reached_` atomic counter beside `num_runs_interrupted_` (accessor like `num_runs_interrupted()`; summary line at l.36 `"Global BA: {} runs, {} interrupted"` gets the new count). Tests: copy the `num_runs_interrupted()` assertions at `global_bundle_adjuster_test.cpp` l.293-518 and the poll-counting `should_stop` style from `global_ba_test.cpp`.

---

### `mapper.cpp` / `mapper.h`: SetAside, old-map cap, base map, reactivation (service, event-driven)

**Analog:** `Mapper::OnTrackingLost`, mapper.cpp l.212-235 (copy and factor into `SetAside(lost)`):
```cpp
    if (!event.final) return;                 // recently lost
    if (!IsActive(event.map_id)) return;      // stale: an older map
    const map::MapId lost = *active_;
    const size_t num_frames = num_keyframes_.load(std::memory_order_relaxed);
    const bool keep = num_frames >= options_.atlas.min_frames_to_keep;
    auto transaction = CreateTransaction();
    if (!keep) { transaction->removed_maps.push_back(lost); }
    transaction->active_map.reset();
    log_->info("Map {} lost with {} Frames: {}", lost.value, num_frames, keep ? "kept inactive" : "discarded");
    Deactivate();
    if (!keep) { maps_.erase(lost); }
    initializer_.Reset();
    SetState(MapperState::Initializing);
    observable_.Notify(std::move(transaction));
```
New request handler: same two early-outs (`!IsActive(event.map_id)` stale; target not live or already active). Dispatch: add a `case` in `ApplyEvent` (l.113-135) next to `case events::EventType::TrackingLost: OnTrackingLost(static_cast<const events::TrackingLost&>(event)); return;`, and mirror the batch pre-scan at mapper.cpp l.92-110 if the new event must supersede queued `FrameTracked` of the old active map. Declare the handler beside `void OnTrackingLost(const events::TrackingLost& event);` (mapper.h l.527). Reactivation transaction: switch `active_`/`active_state_`, then `CreateTransaction()` (mapper.cpp ~l.408-419; fills `map_id`, `map_epoch`, `active_map`), push `removed_maps` for a discarded set-aside map and cap evictions, `observable_.Notify(...)`.

`AtlasOptions` (mapper.h l.107-113): append `keep_lost_maps = false` and `max_old_maps` after `merge_window`:
```cpp
struct AtlasOptions {
    size_t min_frames_to_keep = 10;
    size_t merge_window = 25;
};
```

**Slot padding** (Pitfall 4): `AddKeyFrame` asserts `id.value == Active().first_slot.value + Active().keyframes.size()` (~mapper.cpp l.330); resize `Active().keyframes` with empty optionals to `id.value - first_slot.value` before `emplace_back`.

**Base map** (D-14/D-18): `std::optional<map::MapId> base_map_` set on first map creation; cleared if that map is discarded by the 10-Frame rule; in `mapper_merge.cpp` l.38-40 (`absorbed_id = event.query_map_id; target_id = event.match_map_id;`) do `if (absorbed_id == base_map_) base_map_ = target_id`.

### `slam.cpp` `MapperOptionsFor` (config)

**Analog:** slam.cpp l.14-19:
```cpp
mapping::MapperOptions MapperOptionsFor(mapping::MapperOptions options, bool has_loop_closer) {
    if (!has_loop_closer) options.atlas.min_frames_to_keep = SIZE_MAX;
    return options;
}
```
Change the condition to `!has_loop_closer && !options.atlas.keep_lost_maps` (D-13); update the comment above it.

---

### Tracker and relocalizer (service, request-response / event-driven)

**Analog (Tracker):** `tracker.cpp` l.310-350. Entry rule to change (D-16) is the condition in `TrackMeasurement`:
```cpp
    if (vocabulary_ && options_.relocalization.enabled &&
        map_replica().num_keyframes() > options_.relocalization.min_map_frames_to_relocalize) {
        recently_lost_since_ = timestamp;
        SetState(TrackerState::RecentlyLost);
        PublishTrackingLost(timestamp, /*final=*/false);
    } else {
        SetState(TrackerState::Lost);
        PublishTrackingLost(timestamp, /*final=*/true);
    }
```
(state first, then publish: "whoever observes TrackingLost also observes the new state"). Add `|| AnyOldMapLargeEnough()`.

`ProcessRecentlyLost` (l.338-352) is where the awaiting-reactivation handshake goes: while `awaiting_reactivation_` is set make no attempts, only the timeout branch:
```cpp
    if (std::optional<PoseResult> pose = TryRelocalize(measurement)) { ... SetState(TrackerState::Tracking); AcceptPose(...); return; }
    if (timestamp - recently_lost_since_ >= options_.relocalization.recently_lost_seconds) {
        SetState(TrackerState::Lost);
        PublishTrackingLost(timestamp, /*final=*/true);
    }
```
`TryRelocalize` (l.495-515) calls `Relocalize(map_replica(), measurement, *vocabulary_, options_.relocalization, Refinement(), options_.matcher)`; change to the multi-map form and branch on `relocalized.map_id` (active: existing path; old: publish the new request event, set `awaiting_reactivation_`). Publish via the same helper style as `PublishTrackingLost`. Clear the flag in the replica-apply path where `AdoptMap` runs.

**Analog (relocalizer):** `relocalizer.h` l.22-60 `RelocalizationOptions` (append `max_candidates` last, fields documented with ORB-SLAM3 origin) and l.143-150 signature:
```cpp
template <typename TFeatureExtractor>
[[nodiscard]] RelocalizationResult Relocalize(const MapReplica<TFeatureExtractor>& replica,
    const features::TMeasurement<TFeatureExtractor>& measurement, const bow::Vocabulary<TFeatureExtractor>& vocabulary,
    const RelocalizationOptions& options, const PoseRefinement& refinement,
    const features::ProjectionMatcherOptions& matcher);
```
Keep this single-replica form (tests call it via `RelocalizeDirectly`); add an overload over the Tracker's `AtlasReplica` (`map_ids()`, `map(id)`), global 0.75 cut and top-N cap, and a `map::MapId map_id` on `RelocalizationResult`. Read `relocalizer.cpp` itself for the per-candidate steps (not excerpted here; not needed to plan the overload).

### `SearchFromFrame` scale-distance gate (utility, transform)

**Target:** `projection_matcher.h` l.356+ (header doc at l.341-355 says "there is no viewing-angle or scale-distance gate": update it). Insertion point is just before `PredictLevel`, where `centre` and `reference` already exist:
```cpp
        const auto& reference = points.Reference(id);
        if (!reference) continue;
        const geometry::TPoint3DF X = points.Position(id);
        const std::optional<geometry::TPoint2DF> uv = gate.Project(T_cw.Transform(X));
        if (!uv) continue;
        const int level = detail::PredictLevel(*reference, (X - centre).norm(), options.level_scale, options.max_level);
```
**Formula analog** (copy, do not reinvent): `fuse_matcher.h` ~l.126-131 and `ProjectionMatcherOptions::scale_slack = 0.2`, `max_level = 7`: `max_distance = reference.distance * level_scale^reference.level`, `min_distance = max_distance / level_scale^max_level`, accept `(X - centre).norm()` in `[(1 - scale_slack) * min_distance, (1 + scale_slack) * max_distance]`. (Name the local `max_distance` differently: `SearchFromFrame` already has a parameter `max_distance` for the descriptor distance.)

**Test analog:** `libs/slam/tests/features/projection_matcher_test.cpp` l.441-485 (`SearchFromFrameTest`: one point at (0,0,5), `Search(MakeMeasurement({...}))`, `EXPECT_EQ(matches[0], 0)`, `CountMatches`). Add points just inside and just outside the window.

### MLPnP study (utility, transform) - partial analog

No MLPnP code exists. Closest: `SolvePnPRansac` (P3P) in `pnp.h` (grep `libs/algs/include/voyahslam/geometry/pnp.h`) and the `RelocalizationOptions` RANSAC fields (l.51+). Use RESEARCH Pattern 7: experimental switch or benchmark in `voyah_algs`, results to DESIGN. Check licensing (research A4) before porting from ORB-SLAM3.

---

### Tests

**`MapperTestAccess`** (`libs/slam/tests/test_access.h` l.35+): `friend`-style struct of static templated wrappers; add new entries in the same shape, e.g.
```cpp
struct MapperTestAccess {
    template <typename TFeatureExtractor>
    [[nodiscard]] static bool ProcessPending(Mapper<TFeatureExtractor>& out_mapper) { return out_mapper.ProcessPending(); }
    template <typename TFeatureExtractor>
    static void PublishLoopEdge(Mapper<TFeatureExtractor>& out_mapper, map::FrameId a, map::FrameId b) {
        auto event = out_mapper.CreateTransaction();
        out_mapper.AddLoopEdge(a, b, *event);
        out_mapper.observable_.Notify(std::move(event));
    }
```
(`out_` prefix for non-const reference parameters; the Mapper declares `friend struct MapperTestAccess`.) Use it for reactivation and slot-padding tests, driving `ProcessPending()` on the test thread.

**Mapper tests**: `mapper_test.cpp` l.65-180 shows the published-event capture helper (`MapTransaction` or `LoopRejected` captured into a record); extend it to record the new event type and the reactivation transaction (`removed_maps`, `active_map`).

**Slam-level relocalization into an old map**: `slam_test.cpp` l.576-600:
```cpp
struct Blackout { size_t begin = 0; size_t end = 0; };
struct RunSetup {
    tracking::TrackerOptions tracker_options;
    std::shared_ptr<const OrbSlam::TMapper::TVocabulary> vocabulary;
    std::optional<Blackout> blackout;
    loop_closing::LoopCloserOptions loop_closer_options;
    global_ba::GlobalBaOptions global_ba_options;
    mapping::MapFollower<features::OrbFeatureExtractor>* follower = nullptr;
```
and the body shape at l.925-966 (`ExpectRelocalizesAfterBlackout`: `Blackout blackout{.begin = 31, .end = 50}`, `tracker_options.relocalization.min_map_frames_to_relocalize = 0`, `RunSequence(sequence, init_frames, mapper_options, recorder, counts, {.tracker_options = ..., .vocabulary = RootVocabulary(), .blackout = blackout})`, assertions on `recorder.map_created`, `recorder.tracking_lost(_final)`, `recorder.frame_tracked`, `TrackingStage::Relocalization`, `MaxCentreError`). Add a scenario with `keep_lost_maps = true` and no loop closer (cheap; Pitfall 11) and at least one case at the real default `min_map_frames_to_relocalize` (Pitfall 6). `LostMapsDiscardedWithoutLoopClosing` in the same file is the model for the "default stays discard, option keeps" test. Merge scenarios use `kMergeBlackout{.begin = 140, .end = 165}` (l.1528) and `RunMerge` (l.1578).

### Apps and release files

- `examples/full_slam/full_slam_common.h`: add flags for time budget, `keep_lost_maps`, `max_old_maps`, `max_candidates` in the style of the existing option flags (read the file for the flag-parsing idiom; it also references `LoopRejected`, so check its event handling).
- Release: copy `git show 344f418` (0.10.0): `CMakeLists.txt` `project(voyah_slam VERSION 0.10.0)` and `conanfile.py` `version = "0.10.0"` -> 0.11.0 (SOVERSION follows the version, 0.11), README references, DESIGN "Package version" row (API additions, shifted `TrackingLost`, behaviour changes), TODO and ROADMAP updates, and the voyah_jni note.

## Shared Patterns

### Append-only option fields
**Apply to:** `GlobalBaOptions`, `RelocalizationOptions`, `AtlasOptions`, `BundleAdjustmentOptions`, `BaResult`. New fields go last (apps use designated initializers; the TODO records an earlier mid-struct insertion mistake with `RelocalizationOptions::enabled`). Document each field with the ORB-SLAM3 origin or the decision id.

### Exhaustive event switches (no `default`)
**Source:** `map_replica.h` l.208-220, `scene_state.cpp` l.38-50. A new `EventType` produces `-Wswitch` warnings that mark every consumer to update.

### Stale-event guard (Mapper)
**Source:** `mapper.cpp` `OnTrackingLost`: `if (!IsActive(event.map_id)) return;  // stale: an older map`. Apply to the new reactivation handler.

### Counter plus log line for every run outcome
**Source:** `global_bundle_adjuster.cpp` l.129-151: `num_runs_*_.fetch_add(1, std::memory_order_acq_rel)` and `log_->info(...)`. Budget-reached gets its own counter and log, distinct from interrupted.

### Lock-free replica rules
**Source:** CLAUDE.md and `AtlasReplica::Apply` (no new transaction field needed for reactivation): Tracker asks by event, only the Mapper changes `active_map`; atomics only for cross-thread state; TSan run (`cmake-build-tsan`) after every GlobalBA or Mapper/Tracker threading change.

### Naming and tests
`PascalCase` functions/types, `snake_case` variables, `snake_case_` members, `out_` for non-const reference params. TDD per the research: deterministic predicates (poll counting) rather than clocks.

## No Analog Found

| File | Role | Data Flow | Reason |
|------|------|-----------|--------|
| In-iteration cooperative abort (throwing token in edge classes, `g2o::LinearSolver` decorator) in `bundle_adjustment.cpp` | utility | batch | Nothing in the repo aborts g2o mid-iteration; the existing `StopCheck` only acts between iterations. Use RESEARCH Pattern 2 and spike first (ASan/TSan). |
| MLPnP solver | utility | transform | Only P3P exists. Use the paper (Urban et al. 2016) and OpenGV per RESEARCH Pattern 7. |
| Memory marks (`mallinfo2`, `VmRSS`) | utility | n/a | No existing in-process memory logging; `tools/corridor1_runs.sh` records peak RSS only. |

## Metadata

**Analog search scope:** `libs/events`, `libs/algs/{include,src}`, `libs/slam/{include,src,tests}`, `vizualization`, `examples/full_slam`, commit `344f418`.
**Files scanned:** about 25 read or excerpted; `relocalizer.cpp`, `tracker.h`, `mapper_merge.cpp`, `fuse_matcher.h`, `pnp.h` and `full_slam_common.h` were not read this session (line references for them come from RESEARCH.md or grep; the planner should read them when assigning tasks).
**Pattern extraction date:** 2026-11-07
