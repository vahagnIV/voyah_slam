#ifndef VOYAHSLAM_GLOBAL_BA_GLOBAL_BA_H
#define VOYAHSLAM_GLOBAL_BA_GLOBAL_BA_H

#include <cstddef>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>
#include <voyahslam/defs.h>
#include <voyahslam/geometry/rigid_transformation.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/map/map_point_id.h>
#include <voyahslam/optimization/bundle_adjustment.h>
#include <voyahslam/tracking/map_replica.h>

namespace voyahslam::global_ba {

// Global bundle adjustment after a loop correction (ORB-SLAM3
// Optimizer::GlobalBundleAdjustemnt with bRobust = false).
struct GlobalBaOptions {
    // Takes effect only when loop closing is on.
    bool enabled = true;
    // LM iterations of the single plain stage (ORB-SLAM3 runs 10).
    int iterations = 10;
    // Observation sigma at pyramid level 0 and the level scale: sigma =
    // sigma_px * level_scale^level (the defaults of MapperOptions::fuse).
    double sigma_px = 1.0;
    double level_scale = 1.2;
    // Wall-clock bound of one run in seconds, counted from the start of
    // GlobalBundleAdjuster::Run() so building the problem and the graph count
    // too (D-19). It is evaluated after each finished LM iteration only, so at
    // least one iteration always completes (D-05) and a run may overshoot by
    // its setup plus one iteration. A run that reaches it keeps the estimates
    // of its last finished iteration and publishes them as a normal result
    // (D-02). Must be > 0 (GlobalBundleAdjuster throws std::invalid_argument
    // otherwise); infinity = unbounded. The default, 30 s, was chosen by the
    // user on 2026-11-18 from the corridor1 measurement in DESIGN "Global BA
    // time-budget measurement (Phase 3, M1/M2)" (D-03); the apps override it
    // with --gba_time_budget.
    double time_budget_s = 30.0;
};

// What RunGlobalBa reports back during a run, beyond the stop poll.
struct GlobalBaCallbacks {
    // Evaluated after each finished LM iteration (never before the first);
    // true ends the run with its estimates (GlobalBaSolution::budget_reached).
    // Empty = no budget.
    std::function<bool()> budget_exhausted;
    // Called after each finished LM iteration.
    std::function<void(const optimization::BaIterationStats&)> on_iteration;
};

// The optimized map: the pose (T_cw) of every Frame and the world position of
// every point of the problem, and the Frame that was held fixed (its pose is
// the input pose, bitwise).
struct GlobalBaSolution {
    std::vector<std::pair<map::FrameId, geometry::RigidTransformation>> frame_poses;
    std::vector<std::pair<map::MapPointId, geometry::TPoint3DF>> point_positions;
    map::FrameId fixed_frame{};
    // A budget ended the run: the poses and points are those of its last
    // finished iteration.
    bool budget_reached = false;
    // LM iterations performed.
    int iterations = 0;
};

// Bundle-adjusts every Frame of `replica` and every alive point with at
// least one observation, with all their observations (mono and stereo), in
// one plain stage of options.iterations: no robust kernel, no outlier
// removal, residuals in raw pixels. Gauge: the spanning tree's root (the
// oldest Frame without a parent; after a merge it need not be the oldest
// Frame), else the oldest surviving Frame, is fixed; mono poses are SE3, with
// no scale variable. `should_stop` is polled before the first iteration, after
// every iteration and inside every iteration (every kGlobalBaAbortPollEdges
// edge evaluations and before each linear solve); a trigger cuts the running
// iteration off. `callbacks.budget_exhausted` is evaluated after every
// finished iteration, after should_stop and only if that did not fire, and
// inside iterations once one has finished (D-04, D-05): when it ends the run
// the solution of the last finished iteration is returned with
// budget_reached set. nullopt if interrupted (also when the budget was reached
// at the same poll), on a map without Frames, points or observations, or on a
// non-finite result. Reads the replica only,
// and only before the first should_stop poll: the problem is a self-contained
// snapshot, so the replica may change once should_stop is first called (the
// GlobalBundleAdjuster applies arriving transactions there).
template <typename TFeatureExtractor>
std::optional<GlobalBaSolution> RunGlobalBa(const tracking::MapReplica<TFeatureExtractor>& replica,
                                            const GlobalBaOptions& options,
                                            const std::function<bool()>& should_stop,
                                            const GlobalBaCallbacks& callbacks = {});

} // namespace voyahslam::global_ba

#endif // VOYAHSLAM_GLOBAL_BA_GLOBAL_BA_H
