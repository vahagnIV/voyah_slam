// The Mapper's loop correction (loop-closing spec section 3; ORB-SLAM3
// LoopClosing::CorrectLoop, SearchAndFuse and the visual
// Optimizer::OptimizeEssentialGraph): one LoopDetected becomes one
// MapTransaction at the next correction epoch.
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>
#include <voyahslam/features/instantiation.h>
#include <voyahslam/geometry/sim3.h>
#include <voyahslam/logging/memory_usage.h>
#include <voyahslam/map/point_statistics.h>
#include <voyahslam/mapping/mapper.h>
#include <voyahslam/optimization/bundle_adjustment.h>
#include <voyahslam/optimization/essential_graph.h>
#include "mapping/mapper_internal.h"

namespace voyahslam::mapping {
using detail::ToPose;
using detail::ToSim3;

template <typename TFeatureExtractor>
void Mapper<TFeatureExtractor>::OnLoopDetected(const events::LoopDetected& event) {
    const auto start = std::chrono::steady_clock::now();
    const map::FrameId query = event.query_frame;
    const map::FrameId match = event.match_frame;
    // Review Focus 3: a loop of another map (inactive or removed: the
    // LoopCloser's replica was behind a final TrackingLost or a merge) is not
    // ours. One across maps is a merge and never reaches here (ApplyEvent).
    if (!IsActive(event.query_map_id) || !IsActive(event.match_map_id)) {
        log_->debug("LoopDetected {} -> {} of maps {} / {}: not the active map {}, ignored", query.value,
                    match.value, event.query_map_id.value, event.match_map_id.value,
                    active_.value_or(map::MapId{0}).value);
        return;
    }
    // Review Focus 1: the query or the match was culled since the detection.
    const KeyFrameRecord* query_record = FindRecord(query);
    if (query_record == nullptr || FindRecord(match) == nullptr || query == match) {
        log_->debug("LoopDetected {} -> {}: a Frame is no longer in the map, ignored", query.value, match.value);
        return;
    }
    if (!detail::IsValidSim3(event.S_query_match)) {
        log_->debug("LoopDetected {} -> {}: invalid similarity, ignored", query.value, match.value);
        return;
    }
    // Review Focus 2: the LoopCloser finds the place again until the
    // correction reaches its replica.
    if (IsClosedLoop(query, match)) {
        log_->debug("LoopDetected {} -> {}: loop already closed, ignored", query.value, match.value);
        return;
    }
    // The LoopCloser may have published this place pair again before it saw the
    // Mapper reject it: no copy for a repeat.
    if (RecentlyRejected(event)) {
        log_->debug("LoopDetected {} -> {}: region rejected recently, ignored", query.value, match.value);
        return;
    }
    const bool fix_scale = detail::BinocularOf<TFeatureExtractor>(query_record->frame.measurement()) != nullptr;

    // 1. The window: the query and its connected Frames (CorrectLoop calls
    // GetVectorCovisibleKeyFrames after UpdateConnections). The verified
    // Frames are those and the match's window.
    std::vector<map::FrameId> window = {query};
    for (const map::FrameId frame : Connected(query)) {
        window.push_back(frame);
    }
    std::vector<map::FrameId> verified = window;
    const std::vector<map::FrameId> match_window = MatchWindow(match);
    for (const map::FrameId frame : match_window) {
        if (std::find(verified.begin(), verified.end(), frame) == verified.end()) {
            verified.push_back(frame);
        }
    }

    // Verify before publish (LOOP-03, D-06): the correction edits the map in
    // place, so it runs on a copy that Active() is redirected to. Accepted, the
    // copy becomes the map; dropped, the live map is exactly as it was.
    // D-07: the process's memory before the work copy, right after it and after the verdict.
    const MemoryUsage memory_before = CurrentMemoryUsage();
    std::optional<WorkingCopy> work;
    work.emplace(*this);
    const double copy_ms = work->copy_ms();
    const MemoryUsage memory_copied = CurrentMemoryUsage();
    auto corrected = CreateTransaction();
    corrected->map_epoch = ++Active().map_epoch;
    const size_t num_points_before = Active().map_points.size();
    const CorrectionCheck before = MeasureOutliers(verified);

    // 2.-3. Window poses and points.
    const geometry::Sim3 S_query_world =
        geometry::Compose(event.S_query_match, ToSim3(FindKeyFrame(match)->pose()));
    const WindowCorrection correction = CorrectWindow(window, S_query_world);
    // 4. Loop fusion.
    FuseLoopPoints(correction, event.matched_points, [&] {
        std::vector<map::MapPointId> points;
        std::unordered_set<uint32_t> seen;
        for (const map::FrameId frame : MatchWindow(match)) {
            for (const map::MapPointId point : Active().covisibility.Points(frame)) {
                if (Active().map_points.IsValid(point) && seen.insert(point.value).second) {
                    points.push_back(point);
                }
            }
        }
        return points;
    }(), *corrected);
    // 5.-6. Loop connections and the essential graph.
    OptimizeGraph(correction, match, fix_scale, *corrected);

    // The verdict. A correction that cannot be evaluated fails closed (D-20).
    const CorrectionCheck after = MeasureOutliers(verified);
    const auto timestamp_of = [this](map::FrameId frame) {
        return std::visit([](const auto& measurement) { return measurement.timestamp(); },
                          FindKeyFrame(frame)->measurement());
    };
    const double max_share = options_.loop.max_outlier_share;
    const std::optional<events::LoopRejectionReason> verdict = Verdict(after);
    log_->info("Loop work copy memory: before {}, copied {}, verified {}", ToString(memory_before),
               ToString(memory_copied), ToString(CurrentMemoryUsage()));
    const bool dry_run = options_.loop.dry_run;
    if (verdict || dry_run) {
        // Dropped, or only measured (a dry run discards whatever the verdict was).
        const events::LoopRejectionReason reason = dry_run ? events::LoopRejectionReason::DryRun : *verdict;
        // Nothing of it was published: the copy goes, the transaction is not
        // one that was built (num_transactions_built() counts published ones).
        const double query_timestamp = timestamp_of(query);
        const double match_timestamp = timestamp_of(match);
        work.reset();
        num_transactions_built_.fetch_sub(1, std::memory_order_acq_rel);
        ResetTransactionScratch();
        PublishRejection(event, events::LoopKind::Loop, reason, after, before, query_timestamp, match_timestamp);
        // Too thin to judge says nothing about the place: more Frames add
        // observations, so a repeat is attempted again (plan 02-09 decision g).
        if (reason != events::LoopRejectionReason::TooFewObservations) {
            RememberRejection(event, match_window);
        }
        if (dry_run) {
            log_->info(
                "Loop dry run: Frame {} (t={:.3f}) with Frame {} (t={:.3f}): verdict {}, outlier share {:.4f} "
                "(before {:.4f}) of {} observations, bar {:.4f}, minimum {} observations, work copy {:.1f} ms, "
                "{:.1f} ms total",
                query.value, query_timestamp, match.value, match_timestamp, detail::VerdictText(verdict),
                after.outlier_share, before.outlier_share, after.num_observations, max_share,
                options_.loop.min_verification_observations, copy_ms, detail::MillisecondsSince(start));
        } else {
            log_->info(
                "Loop rejected: Frame {} (t={:.3f}) with Frame {} (t={:.3f}): {}, outlier share {:.4f} (before "
                "{:.4f}) of {} observations, bar {:.4f}, work copy {:.1f} ms, {:.1f} ms total",
                query.value, query_timestamp, match.value, match_timestamp, detail::VerdictText(verdict),
                after.outlier_share, before.outlier_share, after.num_observations, max_share, copy_ms,
                detail::MillisecondsSince(start));
        }
        return;
    }

    // 7. The loop edge.
    AddLoopEdge(query, match, *corrected);
    // 8. One transaction.
    FinishCorrection(*corrected);
    const size_t num_merged = losers_.size();
    work->Commit();
    num_map_points_.store(Active().map_points.size(), std::memory_order_release);
    log_->info(
        "Loop corrected: Frame {} (t={:.3f}) with Frame {} (t={:.3f}) (scale {:.3f}, fixed scale {}), window {} "
        "Frames, {} pairs, {} points merged, {} -> {} points, outlier share {:.4f} (before {:.4f}) of {} "
        "observations, work copy {:.1f} ms, epoch {}, {:.1f} ms",
        query.value, timestamp_of(query), match.value, timestamp_of(match), event.S_query_match.scale, fix_scale,
        window.size(), event.matched_points.size(), num_merged, num_points_before, Active().map_points.size(),
        after.outlier_share, before.outlier_share, after.num_observations, copy_ms, Active().map_epoch,
        detail::MillisecondsSince(start));
    observable_.Notify(std::move(corrected));
}

template <typename TFeatureExtractor>
auto Mapper<TFeatureExtractor>::MeasureOutliers(const std::vector<map::FrameId>& frames) const -> CorrectionCheck {
    // The same observations the local BA tests: raw pixels, sigma_px *
    // level_scale^level, chi-square 5.991 mono / 7.815 stereo, a depth <= 0 an
    // outlier. No iteration: every Frame stays at its pose, every point at its
    // position, and BundleAdjust only reports each observation's chi2 and
    // inlier flag.
    std::vector<map::FrameId> alive;
    std::unordered_map<uint32_t, size_t> frame_index;
    for (const map::FrameId frame : frames) {
        if (FindKeyFrame(frame) != nullptr && frame_index.emplace(frame.value, alive.size()).second) {
            alive.push_back(frame);
        }
    }
    std::vector<map::MapPointId> points;
    std::unordered_set<uint32_t> seen;
    for (const map::FrameId frame : alive) {
        for (const map::MapPointId point : Active().covisibility.Points(frame)) {
            if (Active().map_points.IsValid(point) && seen.insert(point.value).second) {
                points.push_back(point);
            }
        }
    }
    optimization::BaProblem problem;
    for (const map::FrameId frame : alive) {
        const TKeyFrame& keyframe = *FindKeyFrame(frame);
        problem.keyframe_poses.push_back(keyframe.pose());
        problem.keyframe_fixed.push_back(true);
        problem.keyframe_cameras.push_back(detail::LeftOf<TFeatureExtractor>(keyframe.measurement()).camera());
        problem.keyframe_stereo.push_back(detail::BaStereoOf<TFeatureExtractor>(keyframe.measurement()));
    }
    problem.points.resize(3, static_cast<Eigen::Index>(points.size()));
    for (size_t p = 0; p < points.size(); ++p) {
        problem.points.col(static_cast<Eigen::Index>(p)) = Active().map_points.Position(points[p]);
        for (const map::PointObservation& observation : Active().covisibility.Observations(points[p])) {
            const auto k = frame_index.find(observation.frame.value);
            if (k == frame_index.end()) {
                continue;  // an observer outside the Frames
            }
            problem.observations.push_back(detail::BaObservationOf<TFeatureExtractor>(
                FindKeyFrame(observation.frame)->measurement(), observation.feature, k->second, p,
                options_.fuse.sigma_px, options_.fuse.level_scale));
        }
    }
    CorrectionCheck check;
    if (points.empty() || problem.observations.empty()) {
        return check;
    }
    optimization::BundleAdjustmentOptions ba_options;
    ba_options.robust_iterations = 0;
    ba_options.iterations = 0;
    const optimization::BaResult result = optimization::BundleAdjust(problem, ba_options);
    if (!result.success || result.inlier.size() != problem.observations.size()) {
        return check;
    }
    check.num_observations = problem.observations.size();
    check.num_outliers = static_cast<size_t>(std::count(result.inlier.begin(), result.inlier.end(), false));
    check.outlier_share = static_cast<double>(check.num_outliers) / static_cast<double>(check.num_observations);
    check.evaluated = true;
    return check;
}

template <typename TFeatureExtractor>
std::optional<events::LoopRejectionReason> Mapper<TFeatureExtractor>::Verdict(const CorrectionCheck& check) const {
    if (!check.evaluated) {
        return events::LoopRejectionReason::EvaluationFailed;
    }
    if (check.num_observations < options_.loop.min_verification_observations) {
        return events::LoopRejectionReason::TooFewObservations;
    }
    if (check.outlier_share > options_.loop.max_outlier_share) {
        return events::LoopRejectionReason::OutlierShare;
    }
    return std::nullopt;
}

template <typename TFeatureExtractor>
bool Mapper<TFeatureExtractor>::RecentlyRejected(const events::LoopDetected& event) const {
    if (recent_rejections_.empty()) {
        return false;
    }
    // The query's covisible Frames, looked up once if a rejection needs them.
    std::optional<std::set<map::FrameId>> query_covisible;
    for (const RecentRejection& rejected : recent_rejections_) {
        if (rejected.query_map != event.query_map_id || rejected.match_map != event.match_map_id ||
            !rejected.match_window.contains(event.match_frame)) {
            continue;
        }
        if (rejected.query == event.query_frame) {
            return true;
        }
        if (!query_covisible) {
            query_covisible.emplace();
            for (const auto& [frame, shared] :
                 Active().covisibility.Covisible(event.query_frame, std::numeric_limits<size_t>::max())) {
                query_covisible->insert(frame);
            }
        }
        if (query_covisible->contains(rejected.query)) {
            return true;
        }
    }
    return false;
}

template <typename TFeatureExtractor>
void Mapper<TFeatureExtractor>::RememberRejection(const events::LoopDetected& event,
                                                  const std::vector<map::FrameId>& match_window) {
    const size_t capacity = options_.loop.max_recent_rejections;
    if (capacity == 0) {
        return;
    }
    recent_rejections_.push_back({event.query_map_id, event.match_map_id, event.query_frame,
                                  std::set<map::FrameId>(match_window.begin(), match_window.end())});
    while (recent_rejections_.size() > capacity) {
        recent_rejections_.pop_front();
    }
}

template <typename TFeatureExtractor>
void Mapper<TFeatureExtractor>::PublishRejection(const events::LoopDetected& event, events::LoopKind kind,
                                                 events::LoopRejectionReason reason, const CorrectionCheck& after,
                                                 const CorrectionCheck& before, double query_timestamp,
                                                 double match_timestamp) {
    auto rejected = std::make_shared<events::LoopRejected>();
    rejected->map_id = event.query_map_id;
    rejected->priority = false;
    rejected->query_map_id = event.query_map_id;
    rejected->match_map_id = event.match_map_id;
    rejected->query_frame = event.query_frame;
    rejected->match_frame = event.match_frame;
    rejected->query_timestamp = query_timestamp;
    rejected->match_timestamp = match_timestamp;
    rejected->kind = kind;
    rejected->reason = reason;
    rejected->outlier_share = after.outlier_share;
    rejected->outlier_share_before = before.outlier_share;
    rejected->max_outlier_share = options_.loop.max_outlier_share;
    rejected->num_observations = static_cast<uint32_t>(after.num_observations);
    rejected->evaluated = after.evaluated;
    num_corrections_rejected_.fetch_add(1, std::memory_order_acq_rel);
    observable_.Notify(std::move(rejected));
}

template <typename TFeatureExtractor>
std::vector<map::FrameId> Mapper<TFeatureExtractor>::Connected(const MapState& state, map::FrameId frame) const {
    const auto covisible = state.covisibility.Covisible(frame, std::numeric_limits<size_t>::max());
    std::vector<map::FrameId> connected;
    for (const auto& [other, shared] : covisible) {
        if (shared < options_.loop.min_connection_weight) {
            break;  // sorted by shared points
        }
        connected.push_back(other);
    }
    if (connected.empty() && !covisible.empty()) {
        connected.push_back(covisible.front().first);
    }
    return connected;
}

template <typename TFeatureExtractor>
std::vector<map::FrameId> Mapper<TFeatureExtractor>::MatchWindow(map::FrameId frame) const {
    std::vector<map::FrameId> window = {frame};
    for (const auto& [other, shared] : Active().covisibility.Covisible(frame, options_.loop.num_covisibles)) {
        window.push_back(other);
    }
    return window;
}

template <typename TFeatureExtractor>
bool Mapper<TFeatureExtractor>::IsClosedLoop(map::FrameId query, map::FrameId match) const {
    // A correction fuses the two sides, so a repeat finds the match's window
    // covisible with the query, or else linked to the query's window by the
    // loop edge. Both checks are a few covisibility lookups.
    std::set<map::FrameId> query_covisible = {query};
    for (const auto& [frame, shared] : Active().covisibility.Covisible(query, std::numeric_limits<size_t>::max())) {
        query_covisible.insert(frame);
    }
    const std::vector<map::FrameId> match_window = MatchWindow(match);
    const std::set<map::FrameId> match_side(match_window.begin(), match_window.end());
    for (const map::FrameId frame : match_window) {
        if (query_covisible.contains(frame)) {
            return true;
        }
    }
    std::vector<map::FrameId> query_window = Connected(query);
    query_window.push_back(query);
    for (const map::FrameId frame : query_window) {
        for (const map::FrameId partner : FindRecord(frame)->loop_edges) {
            if (match_side.contains(partner)) {
                return true;
            }
        }
    }
    return false;
}

template <typename TFeatureExtractor>
auto Mapper<TFeatureExtractor>::CorrectWindow(const std::vector<map::FrameId>& window,
                                              const geometry::Sim3& S_query_world) -> WindowCorrection {
    assert(!window.empty());
    // A correction is one transaction: FuseLoopPoints and FinishCorrection
    // build on this scratch state.
    ResetTransactionScratch();
    WindowCorrection correction;
    correction.frames = window;
    const geometry::RigidTransformation T_world_query = FindKeyFrame(window.front())->pose().Inverse();
    for (const map::FrameId frame : window) {
        const geometry::RigidTransformation& T_iw = FindKeyFrame(frame)->pose();
        correction.non_corrected.push_back(T_iw);
        // g2oCorrectedSiw = g2oSic * mg2oLoopScw, Sic from the uncorrected poses.
        correction.corrected.push_back(geometry::Compose(ToSim3(T_iw * T_world_query), S_query_world));
        correction.previous_connected.push_back(Connected(frame));
    }
    for (size_t i = 0; i < window.size(); ++i) {
        // Project with the uncorrected pose, back with the corrected one. The
        // product S_corrected^-1 S_old is the same for every window Frame (the
        // query's), so the point moves alike whichever Frame takes it.
        const geometry::Sim3 S_correction =
            geometry::Compose(geometry::Inverse(correction.corrected[i]), ToSim3(correction.non_corrected[i]));
        for (const map::MapPointId point : Active().covisibility.Points(window[i])) {
            if (correction.corrected_reference.emplace(point.value, window[i]).second) {
                Active().map_points.Position(point) =
                    geometry::Apply(S_correction, Active().map_points.Position(point));
            }
        }
        FindKeyFrame(window[i])->mutable_pose() = ToPose(correction.corrected[i]);
    }
    return correction;
}

template <typename TFeatureExtractor>
void Mapper<TFeatureExtractor>::FuseLoopPoints(
    const WindowCorrection& correction,
    const std::vector<std::pair<map::MapPointId, map::MapPointId>>& matched_points,
    const std::vector<map::MapPointId>& loop_points, events::MapTransaction<TFeatureExtractor>& out_event) {
    // CorrectLoop: each matched query feature's point is replaced by its
    // loop point. A query feature without a point is not carried by
    // LoopDetected; SearchAndFuse below gives most of them their loop point.
    const map::FrameId query = correction.frames.front();
    for (auto [query_point, match_point] : matched_points) {
        query_point = Resolve(query_point);
        match_point = Resolve(match_point);
        if (query_point == match_point || !Active().map_points.IsValid(query_point) ||
            !Active().map_points.IsValid(match_point) || !Active().covisibility.Contains(query, query_point)) {
            continue;
        }
        Replace(query_point, match_point, out_event);
    }
    // SearchAndFuse: the loop points, as they stand after the previous
    // Frames' replacements, into each window Frame at its corrected pose.
    for (const map::FrameId frame : correction.frames) {
        std::vector<map::MapPointId> points;
        for (const map::MapPointId point : loop_points) {
            if (Active().map_points.IsValid(point)) {
                points.push_back(point);
            }
        }
        FuseInto(*FindKeyFrame(frame), points, out_event, /*loop=*/true);
    }
}

template <typename TFeatureExtractor>
std::vector<std::pair<map::FrameId, map::FrameId>> Mapper<TFeatureExtractor>::LoopConnections(
    const WindowCorrection& correction, map::FrameId match) const {
    const LoopCorrectionOptions& options = options_.loop;
    const map::FrameId query = correction.frames.front();
    const std::set<map::FrameId> window(correction.frames.begin(), correction.frames.end());
    // Each window Frame's covisible Frames after the fusion, at any weight
    // (GetConnectedKeyFrames), minus its connected Frames before it
    // (GetVectorCovisibleKeyFrames) and the window; strong ones only, but the
    // query's with the match.
    std::vector<std::pair<map::FrameId, map::FrameId>> connections;
    for (size_t i = 0; i < correction.frames.size(); ++i) {
        const map::FrameId frame = correction.frames[i];
        const std::vector<map::FrameId>& previous = correction.previous_connected[i];
        for (const auto& [other, shared] : Active().covisibility.Covisible(frame, std::numeric_limits<size_t>::max())) {
            if (window.contains(other) ||
                std::find(previous.begin(), previous.end(), other) != previous.end()) {
                continue;
            }
            if (shared < options.min_essential_weight && !(frame == query && other == match)) {
                continue;
            }
            connections.emplace_back(frame, other);
        }
    }
    return connections;
}

template <typename TFeatureExtractor>
void Mapper<TFeatureExtractor>::OptimizeGraph(const WindowCorrection& correction, map::FrameId match,
                                              bool fix_scale,
                                              events::MapTransaction<TFeatureExtractor>& out_event) {
    const LoopCorrectionOptions& options = options_.loop;
    const map::FrameId query = correction.frames.front();

    // The vertices: every Frame, by id.
    optimization::EssentialGraphProblem problem;
    std::unordered_map<uint32_t, size_t> index;
    for (const std::optional<KeyFrameRecord>& record : Active().keyframes) {
        if (!record) {
            continue;
        }
        index.emplace(record->frame.id().value, problem.frames.size());
        problem.frames.push_back(record->frame.id());
        problem.T_cw.push_back(record->frame.pose());
        problem.corrected_S_cw.emplace_back();
    }
    for (size_t i = 0; i < correction.frames.size(); ++i) {
        const size_t v = index.at(correction.frames[i].value);
        problem.T_cw[v] = correction.non_corrected[i];
        problem.corrected_S_cw[v] = correction.corrected[i];
    }
    // 5. The loop connections.
    const auto loop_connections = LoopConnections(correction, match);
    const size_t num_loop_connections = loop_connections.size();
    for (const auto& [frame, other] : loop_connections) {
        problem.loop_connections.emplace_back(index.at(frame.value), index.at(other.value));
    }

    // 6. The spanning tree, the loop edges and the strong covisibility edges
    // (not with the parent or a child), each once from its newer Frame;
    // OptimizeEssentialGraph drops a pair already among the loop connections.
    for (const std::optional<KeyFrameRecord>& record : Active().keyframes) {
        if (!record) {
            continue;
        }
        const map::FrameId frame = record->frame.id();
        const size_t v = index.at(frame.value);
        if (record->parent) {
            problem.edges.emplace_back(v, index.at(record->parent->value));
        }
        for (const map::FrameId partner : record->loop_edges) {
            if (partner < frame) {
                problem.edges.emplace_back(v, index.at(partner.value));
            }
        }
        for (const auto& [other, shared] : Active().covisibility.Covisible(frame, std::numeric_limits<size_t>::max())) {
            if (shared < options.min_essential_weight) {
                break;  // sorted by shared points
            }
            if (other < frame && other != record->parent && !record->children.contains(other)) {
                problem.edges.emplace_back(v, index.at(other.value));
            }
        }
    }
    problem.fixed = index.at(match.value);
    problem.fix_scale = fix_scale;
    problem.iterations = options.essential_iterations;

    const optimization::EssentialGraphResult result = optimization::OptimizeEssentialGraph(problem);
    if (!result.success) {
        // The window keeps its rigid correction.
        log_->warn("Loop of Frame {}: essential graph failed ({} Frames, {} edges, {} loop connections)",
                   query.value, problem.frames.size(), problem.edges.size(), num_loop_connections);
        for (const map::FrameId frame : correction.frames) {
            out_event.updated_poses.emplace_back(frame, FindKeyFrame(frame)->pose());
        }
        return;
    }
    log_->debug("Loop of Frame {}: essential graph of {} Frames, {} edges, {} loop connections", query.value,
                problem.frames.size(), problem.edges.size(), num_loop_connections);

    // Poses: [R t/s]. Points: into their reference Frame with the pose they
    // were placed with (the corrected one if CorrectWindow moved them), back
    // with its optimized similarity.
    for (size_t v = 0; v < problem.frames.size(); ++v) {
        FindKeyFrame(problem.frames[v])->mutable_pose() = ToPose(result.S_cw[v]);
        out_event.updated_poses.emplace_back(problem.frames[v], ToPose(result.S_cw[v]));
    }
    for (uint32_t p = 0; p < Active().map_points.num_ids(); ++p) {
        const map::MapPointId point{p};
        if (!Active().map_points.IsValid(point)) {
            continue;
        }
        const auto moved = correction.corrected_reference.find(p);
        const bool was_moved = moved != correction.corrected_reference.end();
        const size_t v = index.at(was_moved ? moved->second.value : Active().references[p]->keyframe.value);
        const geometry::Sim3 S_start = was_moved ? *problem.corrected_S_cw[v] : ToSim3(problem.T_cw[v]);
        Active().map_points.Position(point) = geometry::Apply(
            geometry::Inverse(result.S_cw[v]), geometry::Apply(S_start, Active().map_points.Position(point)));
    }
}

template <typename TFeatureExtractor>
void Mapper<TFeatureExtractor>::FinishCorrection(events::MapTransaction<TFeatureExtractor>& out_event) {
    ResolveObservationRecords(out_event);
    std::unordered_set<uint32_t> touched;
    for (const map::MapPointId point : touched_) {
        touched.insert(Resolve(point).value);
    }
    // Every point moved: ORB-SLAM3 UpdateNormalAndDepth; the descriptors of
    // the points whose observations changed (ComputeDistinctiveDescriptors).
    std::vector<map::MapPointId> points;
    points.reserve(Active().map_points.size());
    for (uint32_t p = 0; p < Active().map_points.num_ids(); ++p) {
        const map::MapPointId point{p};
        if (!Active().map_points.IsValid(point)) {
            continue;
        }
        if (touched.contains(p)) {
            UpdatePointStatistics(point);
        } else {
            std::vector<geometry::TPoint3DF> centres;
            for (const map::PointObservation& observation : Active().covisibility.Observations(point)) {
                centres.push_back(FindKeyFrame(observation.frame)->pose().Inverse().translation());
            }
            Active().map_points.Normal(point) = map::MeanViewingDirection(Active().map_points.Position(point), centres);
        }
        points.push_back(point);
    }
    WriteUpdatedPoints(points, out_event);
    out_event.new_points_start_id = map::MapPointId{Active().map_points.num_ids()};
}

// Mapper is explicitly instantiated in mapper.cpp; the members defined here
// are instantiated here.
#define INSTANTIATE_MAPPER_LOOP(FE)                                                                       \
    template void Mapper<FE>::OnLoopDetected(const events::LoopDetected&);                                \
    template std::vector<map::FrameId> Mapper<FE>::Connected(const MapState&, map::FrameId) const;        \
    template std::vector<map::FrameId> Mapper<FE>::MatchWindow(map::FrameId) const;                       \
    template bool Mapper<FE>::IsClosedLoop(map::FrameId, map::FrameId) const;                             \
    template Mapper<FE>::WindowCorrection Mapper<FE>::CorrectWindow(const std::vector<map::FrameId>&,     \
                                                                    const geometry::Sim3&);               \
    template void Mapper<FE>::FuseLoopPoints(                                                             \
        const WindowCorrection&, const std::vector<std::pair<map::MapPointId, map::MapPointId>>&,         \
        const std::vector<map::MapPointId>&, events::MapTransaction<FE>&);                                \
    template std::vector<std::pair<map::FrameId, map::FrameId>> Mapper<FE>::LoopConnections(              \
        const WindowCorrection&, map::FrameId) const;                                                     \
    template void Mapper<FE>::OptimizeGraph(const WindowCorrection&, map::FrameId, bool,                  \
                                            events::MapTransaction<FE>&);                                 \
    template void Mapper<FE>::FinishCorrection(events::MapTransaction<FE>&);                              \
    template Mapper<FE>::CorrectionCheck Mapper<FE>::MeasureOutliers(const std::vector<map::FrameId>&)    \
        const;                                                                                            \
    template std::optional<events::LoopRejectionReason> Mapper<FE>::Verdict(const CorrectionCheck&)       \
        const;                                                                                            \
    template bool Mapper<FE>::RecentlyRejected(const events::LoopDetected&) const;                        \
    template void Mapper<FE>::RememberRejection(const events::LoopDetected&,                              \
                                                const std::vector<map::FrameId>&);                        \
    template void Mapper<FE>::PublishRejection(const events::LoopDetected&, events::LoopKind,             \
                                               events::LoopRejectionReason, const CorrectionCheck&,       \
                                               const CorrectionCheck&, double, double);

INSTANTIATE_MAPPER_LOOP(features::OrbFeatureExtractor)

} // namespace voyahslam::mapping
