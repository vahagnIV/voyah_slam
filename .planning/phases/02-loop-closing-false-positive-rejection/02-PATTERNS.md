# Phase 2: Loop-Closing False-Positive Rejection - Pattern Map

**Mapped:** 2026-10-27
**Files analyzed:** 12 (new/modified)
**Analogs found:** 11 / 12
Tracked-source check: all analog paths below come from `git ls-files`.

## File Classification

| New/Modified File | Role | Data Flow | Closest Analog | Match |
|---|---|---|---|---|
| `libs/events/include/voyahslam/events/loop_rejected.h` (new) | event | pub-sub | `events/loop_detected.h` | exact |
| `libs/events/include/voyahslam/events/loop_candidates.h` (new, D-21 opt-in per-query records) | event | pub-sub | `events/loop_detected.h`, `global_ba_finished.h` | exact |
| `libs/events/include/voyahslam/events/event_types.h` (mod) | enum | - | itself | exact |
| `libs/slam/include/voyahslam/loop_closing/common_region.h` (mod: drift options, `CommonRegionStats` drift rejections, candidate record) | config/model | transform | same file, `max_normal_disagreement` + `normal_rejections` | exact |
| `libs/slam/src/loop_closing/common_region.cpp` (mod: drift gate) | service | transform | same file, `CompareNormals`/`Disagrees` | exact |
| `libs/slam/src/loop_closing/loop_closer.cpp` (mod: consume LoopRejected, rejected-region memory, publish records) | service | event-driven | itself | exact |
| `libs/slam/src/mapping/mapper_loop.cpp` (mod: verify before `FinishCorrection`) | service | event-driven | itself (OnLoopDetected) | exact |
| `libs/slam/src/mapping/mapper_merge.cpp` (mod: same hook in `MergeLocal`) | service | event-driven | `mapper_loop.cpp` | role-match |
| `vizualization/src/scene_state.cpp` and `libs/slam/include/voyahslam/tracking/map_replica.h` (mod: new switch cases) | consumer | event-driven | existing switches | exact |
| `examples/full_slam/full_slam_common.h` (+ 2 apps) (mod: candidate CSV writer) | utility | file-I/O | `TrajectoryWriter` | exact |
| `libs/slam/tests/test_access.h` (mod: expose verify/outlier share) | test | - | `MapperTestAccess` | exact |
| `libs/slam/tests/integration/slam_test.cpp` (mod: merge scenario D-16) | test | - | `kMergeBlackout` scenario | exact |
| `docs/` diagnosis document | doc | - | none | no analog |

## Pattern Assignments

### `events/loop_rejected.h` and `loop_candidates.h` (event, pub-sub)

**Analog:** `libs/events/include/voyahslam/events/loop_detected.h` (whole file, 1-33).
Header guard `VOYAHSLAM_EVENTS_<NAME>_H`, include `<voyahslam/events/event_types.h>`, plain data only, constructor sets the type:
```cpp
namespace voyahslam::events {
struct LoopDetected : Event {
    map::MapId query_map_id{0};
    map::FrameId query_frame{};
    ...
    LoopDetected() : Event(EventType::LoopDetected) {}
};
}
```
Copy: a comment block above the struct says who publishes and what each field means. `LoopRejected` fields (D-07): `query_map_id`, `match_map_id`, `query_frame`, `match_frame`, `kind` (enum class loop|merge), `reason` (enum), `measured` (double). Event `map_id` is set by the producer before Notify. For the records event use `std::vector<Record>` (events must own memory in standard containers; see the `Event` comment in `event_types.h` 22-31). Priority and unbounded delivery: follow how `LoopDetected` and `GlobalBAFinished` are published (Phase 1 made them unbounded); check `global_ba_finished.h` for the model.

### `event_types.h` (enum)

Lines 11-18. Add new enumerators BEFORE `TrackingLost`, which is marked "keep last: consumers size per-type tables by it":
```cpp
    GlobalBAFinished,
    TrackingLost,  // keep last: consumers size per-type tables by it
```
Then update every exhaustive switch (no default, `-Wswitch` flags misses):
- `vizualization/src/scene_state.cpp` 41-45: add the new cases to the `case EventType::MapTransaction: ... GlobalBAFinished: break;` group.
- `libs/slam/include/voyahslam/tracking/map_replica.h` 208-215: same list of no-op cases in `MapReplica::Apply`.
- Grep for any other `EventType::GlobalBAFinished` use (per-type tables) before finishing.

### `common_region.h` options and stats (config/model)

**Analog:** `libs/slam/include/voyahslam/loop_closing/common_region.h` lines 52-59 (the `LoopCloserOptions` comment style) and 114-123 (`CommonRegionStats`).
```cpp
    // Normal consistency (an addition to ORB-SLAM3, user decision
    // 2026-10-09; loops only, not merges, ruling 2026-10-10): a candidate, a
    // covisible confirmation or a later query's confirmation of a loop is
    // rejected when more than this share ...  Opposite-facing
    // false loops measured >= 0.89 on corridor1, true loops <= 0.05.
    double max_normal_disagreement = 0.5;
```
Copy: the comment states where the gate applies, who decided, and the measured numbers on corridor1 behind the default (D-13). New fields: rotation floor/rate, translation floor/rate, scale floor/rate, plus the bool that enables the D-21 records event. In `CommonRegionStats` add a `std::vector<DriftRejection>` next to `normal_rejections` (`{query_frame, candidate, measured}` shape, see `common_region.cpp` 448: `push_back({query_frame, candidate, normals})`). The test at `loop_closer_test.cpp` 1643 pins default values (`EXPECT_DOUBLE_EQ(options.max_normal_disagreement, 0.5)`); add one for each new default.

### `common_region.cpp` drift gate (transform)

**Analog:** same file, `CompareNormals` + `Disagrees` (120-148) and its three call sites (445-450 candidate, ~471-474 covisible confirmation, ~558-565 later query).
```cpp
const NormalAgreement normals = CompareNormals(replica, query_points, match_replica, matches);
if (Disagrees(normals, replica, match_replica, options)) {
    result.stats.normal_rejections.push_back({query_frame, candidate, normals});
    continue;
}
```
Copy: a free function in the anonymous/internal namespace taking replicas + options, returning a measurement struct, plus a predicate; gate at all three sites (D-03), `continue` on reject, count into stats. Loop-only vs merge: `Disagrees` skips when `replica.map_id() != match_replica.map_id()` (the normal gate is loops only). The drift gate for a merge has no common map, so decide explicitly (merge has no map-relative pose; MERGE-01 relies on verify-before-publish). Path length: sum of distances between consecutive surviving Frames by `FrameId` from the replica poses (D-11). Declaration goes in `common_region_internal.h` if that is where `CompareNormals` is declared for tests.

### `loop_closer.cpp` (service, event-driven)

**Analog:** itself: `DetectRegions`, `ConfirmPending`, `DetectPending`, `LogNormalRejections`, `PublishLoop`. Mirror `LogNormalRejections` for drift rejections and the records (read it before editing; not excerpted here). Subscribe to `LoopRejected` the way the loop closer already consumes MapTransaction (see its event dispatch). Rejected-region memory is at Claude's discretion.

### `mapper_loop.cpp` verify hook (service, event-driven)

**Analog:** `libs/slam/src/mapping/mapper_loop.cpp` 55-100 (`OnLoopDetected`).
```cpp
auto corrected = CreateTransaction();
corrected->map_epoch = ++Active().map_epoch;
...
const WindowCorrection correction = CorrectWindow(window, S_query_world);
FuseLoopPoints(correction, event.matched_points, ..., *corrected);
OptimizeGraph(correction, match, fix_scale, *corrected);
AddLoopEdge(query, match, *corrected);
FinishCorrection(*corrected);          // line 93: the verify hook goes before this
log_->info("Loop corrected: ... {:.1f} ms", ...);   // add outlier share here (D-18)
```
Note (CONTEXT D-06 note): these steps write the live `MapState` (`Active()`), including `++Active().map_epoch` on line 63. The verify hook needs a copy-and-swap of the MapState (or undo journal); this is not an existing pattern, so design it and time it first. Early-return-with-debug-log style for rejections: lines 55-58 (`log_->debug("LoopDetected {} -> {}: loop already closed, ignored", ...)`; return). Publish rejections via `observable_.Notify(std::move(event))` as `MapperTestAccess::PublishLoopEdge` does (`CreateTransaction` then `out_mapper.observable_.Notify`). Fail closed (D-20). Template instantiation list at the file bottom (lines ~383-392, macro with `template ... Mapper<FE>::X(...)`) must get any new member.

### `mapper_merge.cpp` (service)

**Analog:** `mapper_loop.cpp` above. `MergeLocal` calls the same sequence at lines 114-156 (`CorrectWindow` 114, `FuseLoopPoints` 126, `FinishCorrection` 156); the hook goes before 156, after the welding step; `kind = merge`. Merges move the absorbed map (line ~413 rigid move), so the copy-and-swap covers two maps.

### Candidate CSV writer in `examples/full_slam/full_slam_common.h` (utility, file-I/O)

**Analog:** `TrajectoryWriter`, lines 190-217:
```cpp
template <...> class TrajectoryWriter {
public:
    explicit TrajectoryWriter(const std::filesystem::path& path) : out_(path), inbox_("TrajectoryWriter") {
        if (!out_) throw std::runtime_error("cannot write " + path.string());
        out_ << std::fixed;
    }
    events::AsyncObserver& inbox() { return inbox_; }      // before the Tracker starts
    void Poll() {
        while (events::EventPtr event = listener_.GetNextEvent()) {
            if (event->type != events::EventType::FrameTracked) continue;
            const auto& tracked = *static_cast<const events::FrameTracked<TFeatureExtractor>*>(event.get());
            ...
```
Copy: inbox plus listener, `Poll()` drains, filter by `event->type`, `static_cast` to the concrete event, throw on unopenable path. Add the optional flag in both apps (`monocular_full_slam.cpp`, `binocular_full_slam.cpp`) the same way the trajectory path flag is parsed.

### `test_access.h` (test)

**Analog:** `MapperTestAccess` (35-60): static templates that forward to private members (`out_mapper.CorrectWindow(...)`, `ProcessPending`). Add forwarders for the verification and outlier-share functions; `LoopCloserTestAccess` (195) for the candidate-record/drift functions.

### `slam_test.cpp` merge scenario (test)

**Analog:** `libs/slam/tests/integration/slam_test.cpp` line 1493 `constexpr Blackout kMergeBlackout{.begin = 140, .end = 165};`, used at 1666 `RunMerge(sequence, init_frames, monocular, mapper_options, kMergeBlackout)` and 1728/1739. Change blackout placement (or sequence length) so map 1 holds >= 2 x `atlas.min_frames_to_keep` Frames; assert error ratio <= 1.25 across seeds (D-16). Slow tests stay in `tests/integration/`.

## Shared Patterns

- **Naming/structure:** one event type per header; `*TestAccess` for internals; Google naming with `out_` prefix.
- **Exhaustive switches over EventType:** no `default`, rely on `-Wswitch` (scene_state.cpp comment, line ~20).
- **Gate shape:** measurement struct, predicate, stats record `{query, candidate, measurement}`, `continue` (common_region.cpp 445-450).
- **Option comments:** state scope, decision date, measured corridor1 numbers.
- **Logging:** `log_->info/debug` with `{:.1f} ms` via `detail::MillisecondsSince(start)`.
- **Docs:** record decisions in `docs/DESIGN.md` log (`[USER DECISION] 2026-10-27` for D-05), version 0.10.0 bump (D-19), TODO.md updates.

## No Analog Found

| File | Role | Reason |
|---|---|---|
| MapState copy-and-swap / scratch state in Mapper (D-06 note) | service | Mapper has no droppable scratch state today |
| Outlier-share metric function | utility | Chi-square test lives inside local BA; reuse its threshold, no standalone share function exists (locate it in the Mapper local BA code) |
| Diagnosis document under `docs/` | doc | Old one was in `.superpowers/` and lost |

## Metadata

**Analog search scope:** `libs/events`, `libs/slam/{include,src,tests}`, `vizualization`, `examples/full_slam`
**Pattern extraction date:** 2026-10-27
