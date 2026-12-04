#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <utility>
#include <variant>
#include <voyahslam/errors.h>
#include <voyahslam/features/bow_matcher.h>
#include <voyahslam/features/instantiation.h>
#include <voyahslam/mapping/mapper.h>
#include <voyahslam/tracking/tracker.h>

namespace voyahslam::tracking {
namespace {

const char* ToString(events::TrackingStage stage) {
    switch (stage) {
        case events::TrackingStage::MotionModel: return "motion model";
        case events::TrackingStage::ZeroMotion: return "zero motion";
        case events::TrackingStage::ReferenceFrame: return "reference Frame";
        case events::TrackingStage::Relocalization: return "relocalization";
    }
    return "?";
}

const char* ToString(TrackerState state) {
    switch (state) {
        case TrackerState::WaitingForMap: return "WaitingForMap";
        case TrackerState::Tracking: return "Tracking";
        case TrackerState::RecentlyLost: return "RecentlyLost";
        case TrackerState::Lost: return "Lost";
    }
    return "?";
}

template <typename TMeasurement>
double TimestampOf(const TMeasurement& measurement) {
    return std::visit([](const auto& m) { return m.timestamp(); }, measurement);
}

using features::LeftOf;

size_t CountMatches(const std::vector<int64_t>& matches) {
    size_t count = 0;
    for (const int64_t id : matches) {
        count += id >= 0 ? 1 : 0;
    }
    return count;
}

} // namespace

template <typename TFeatureExtractor>
Tracker<TFeatureExtractor>::~Tracker() {
    Stop();
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::Start() {
    StartWith([this] { worker_.Start([this] { return ProcessPending(); }); });
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::Stop() {
    StopWith([this] { worker_.Stop(); }, [this] { return worker_.OnWorkerThread(); });
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::Track(TMonocularMeasurement measurement) {
    ThrowIfStopped();
    measurements_.enqueue(TMeasurement(std::move(measurement)));
    wake_signal().Notify();
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::Track(TBinocularMeasurement measurement) {
    ThrowIfStopped();
    measurements_.enqueue(TMeasurement(std::move(measurement)));
    wake_signal().Notify();
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::ThrowIfStopped() const {
    const events::RunState state = run_state();
    if (state == events::RunState::Stopping || state == events::RunState::Stopped) {
        throw UsageError("Track() after Stop()");
    }
}

template <typename TFeatureExtractor>
bool Tracker<TFeatureExtractor>::ProcessPending() {
    bool processed = false;
    while (events::EventPtr event = inbox_listener_.GetNextEvent()) {
        processed = true;
        ApplyEvent(*event);
    }

    TMeasurement measurement;
    if (measurements_.try_dequeue(measurement)) {
        processed = true;
        ProcessMeasurement(measurement);
        num_processed_.fetch_add(1, std::memory_order_acq_rel);
    }
    return processed;
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::ApplyEvent(const events::Event& event) {
    // Only the Mapper's transactions build the Atlas.
    if (event.type != events::EventType::MapTransaction) {
        return;
    }
    const auto& transaction = static_cast<const events::MapTransaction<TFeatureExtractor>&>(event);
    // A loop correction of the active map, or a merge of the active map into
    // another (map-merging spec section 4): the anchors' poses before it, to
    // follow after it. A merged Frame keeps its id in the target map.
    const std::optional<map::MapId> previous = atlas_.active_map();
    const bool merge = previous && transaction.absorbed_map == previous && transaction.map_id != *previous;
    const bool correction = merge || (!transaction.new_map && previous == transaction.map_id &&
                                      transaction.map_epoch > map_replica().map_epoch());
    std::vector<FramePose> anchors;
    if (correction) anchors = AnchorsBeforeCorrection();
    if (!atlas_.Apply(transaction)) {
        return;  // an unknown or removed map's
    }
    const std::optional<map::MapId> active = atlas_.active_map();
    // The answer to a reactivation request: whatever the active map became, or
    // the awaited map is gone, the wait is over (the Tracker acts on the new
    // active map below, or attempts relocalization again).
    if (awaiting_reactivation_ && (active != previous || atlas_.map(*awaiting_reactivation_) == nullptr)) {
        log_->info("Reactivation of map {} no longer awaited: active map is {}", awaiting_reactivation_->value,
                   active ? static_cast<int64_t>(active->value) : -1);
        awaiting_reactivation_.reset();
    }
    if (merge && active == transaction.map_id) {
        FollowMerge(*previous);
    } else if (active && active != previous) {
        const bool reactivation = !transaction.new_map && state() == TrackerState::Lost;
        AdoptMap(*active);
        if (reactivation) {
            // The reactivation overtook the final TrackingLost of the map this
            // Tracker gave up (its wait for the answer timed out): the Mapper
            // read the request first, made the target active, and ignored
            // that loss as stale. It is announced again for the map adopted
            // now, as after a merge, or nothing would end the loss.
            log_->info("Lost when map {} was reactivated: final loss announced again", active->value);
            PublishTrackingLost(final_lost_at_, /*final=*/true);
        }
    } else if (merge) {
        // A merge of the active map that leaves no map active (the Mapper
        // never sends one): nothing is followed; the last frame's ids are M's,
        // which is gone, so nothing tracked against it is kept.
        AdoptMap(transaction.map_id);
    }
    if (active != transaction.map_id) {
        return;  // not the active map's
    }
    if (correction) FollowCorrection(anchors);
    OnMapTransaction(transaction);
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::AdoptMap(map::MapId map_id) {
    log_->debug("Adopting map {} (was {})", map_id.value, current_map_id().value);
    current_map_id_.store(map_id, std::memory_order_release);
    last_frame_ = {};
    velocity_.reset();
    reference_frame_id_.reset();
    tracked_frames_ = 0;
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::FollowMerge(map::MapId absorbed) {
    const map::MapId target = *atlas_.active_map();
    log_->info("Map {} merged into map {} ({})", absorbed.value, target.value, ToString(state()));
    current_map_id_.store(target, std::memory_order_release);
    size_t unmatched = 0;
    for (int64_t& match : last_frame_.matches) {
        if (match < 0) continue;
        const std::optional<map::MapPointId> point =
            atlas_.TranslatePoint(absorbed, map::MapPointId{static_cast<uint32_t>(match)});
        match = point ? static_cast<int64_t>(point->value) : -1;
        unmatched += point ? 0 : 1;
    }
    log_->debug("Map {} merged into map {}: last frame {} matches, {} unmatched", absorbed.value, target.value,
                CountMatches(last_frame_.matches), unmatched);
    if (state() == TrackerState::Lost) {
        // The merge overtook the final TrackingLost of `absorbed` in the
        // Mapper, which ignores that loss (the map is removed; had it read the
        // loss first, it would have rejected the merge): the loss is
        // announced again for the map followed now, or nothing would end it.
        log_->info("Lost when map {} was merged into map {}: final loss announced again", absorbed.value,
                   target.value);
        PublishTrackingLost(final_lost_at_, /*final=*/true);
    }
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::AnchorsBeforeCorrection() const -> std::vector<FramePose> {
    std::vector<FramePose> anchors;
    if (state() != TrackerState::Tracking) {
        return anchors;  // no last frame: nothing follows
    }
    if (reference_frame_id_) {
        if (const auto* reference = map_replica().keyframe(*reference_frame_id_)) {
            anchors.push_back({reference->id, reference->T_cw});
        }
    }
    for (const auto& [frame, count] : detail::FramesObservingMatches(map_replica(), last_frame_.matches)) {
        if (!reference_frame_id_ || frame != *reference_frame_id_) {
            anchors.push_back({frame, map_replica().keyframe(frame)->T_cw});
        }
    }
    return anchors;
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::FollowCorrection(const std::vector<FramePose>& anchors) {
    for (const FramePose& anchor : anchors) {
        if (const auto* frame = map_replica().keyframe(anchor.frame)) {
            // T_cw convention: T_last * T_ref^-1 (the last camera relative to
            // the reference) is unchanged.
            last_frame_.T_cw = last_frame_.T_cw * anchor.T_cw.Inverse() * frame->T_cw;
            log_->debug("Correction (epoch {}): last frame follows Frame {}",
                        map_replica().map_epoch(), anchor.frame.value);
            return;
        }
    }
    if (state() == TrackerState::Tracking) {
        log_->warn("Correction (epoch {}): no Frame of the last frame left; last frame not moved",
                   map_replica().map_epoch());
    }
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::OnMapTransaction(
    const events::MapTransaction<TFeatureExtractor>& transaction) {
    if (transaction.new_map) {
        if (!transaction.start_frame) {
            log_->warn("New map {} without a start Frame", transaction.map_id.value);
        } else if (state() != TrackerState::Tracking) {  // else a duplicate
            StartTracking(*transaction.start_frame);
        }
    }
    for (const events::NewFrame<TFeatureExtractor>& frame : transaction.added_frames) {
        MergeOwnFrame(frame);
    }
    if (transaction.replaced_points.empty() && transaction.removed_points.empty()) {
        return;
    }
    // Loser -> winner; the Mapper resolves chains, so one lookup suffices.
    std::unordered_map<uint32_t, uint32_t> winners;
    winners.reserve(transaction.replaced_points.size());
    for (const events::ReplacedPoint& replaced : transaction.replaced_points) {
        winners.emplace(replaced.loser.value, replaced.winner.value);
    }
    for (int64_t& match : last_frame_.matches) {
        if (match < 0) continue;
        if (const auto it = winners.find(static_cast<uint32_t>(match)); it != winners.end()) {
            match = static_cast<int64_t>(it->second);
        }
        // The replica has dropped the removed points (and a winner removed in
        // the same transaction).
        if (!map_replica().IsAlive(map::MapPointId{static_cast<uint32_t>(match)})) match = -1;
    }
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::StartTracking(map::FrameId start_frame) {
    // The start Frame is the last frame; its observations are its matches.
    last_frame_ = {};
    if (const auto* keyframe = map_replica().keyframe(start_frame)) {
        last_frame_.measurement = keyframe->shared_measurement;
        last_frame_.T_cw = keyframe->T_cw;
        last_frame_.matches.assign(static_cast<size_t>(LeftOf<TFeatureExtractor>(keyframe->measurement())
                                                           .points()
                                                           .cols()),
                                   -1);
        for (const auto& [feature, point] : keyframe->observations) {
            if (feature < last_frame_.matches.size()) {
                last_frame_.matches[feature] = static_cast<int64_t>(point.value);
            }
        }
    } else {
        log_->warn("New map {}: start Frame {} is not in the replica", current_map_id().value,
                   start_frame.value);
    }
    velocity_.reset();
    reference_frame_id_ = start_frame;
    relocalized_at_.reset();
    tracked_frames_ = 0;
    SetState(TrackerState::Tracking);
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::MergeOwnFrame(const events::NewFrame<TFeatureExtractor>& frame) {
    if (last_frame_.matches.empty() ||
        TimestampOf(*frame.measurement) != TimestampOf(*last_frame_.measurement)) {
        return;
    }
    const size_t num = std::min(frame.observed_features.size(), frame.observed_points.size());
    for (size_t i = 0; i < num; ++i) {
        const uint32_t feature = frame.observed_features[i];
        if (feature < last_frame_.matches.size()) {
            last_frame_.matches[feature] = static_cast<int64_t>(frame.observed_points[i].value);
        }
    }
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::ProcessMeasurement(TMeasurement& measurement) {
    if (auto* binocular = std::get_if<TBinocularMeasurement>(&measurement)) {
        binocular->SetStereoMatches(
            features::MatchStereo<TFeatureExtractor>(*binocular, options_.stereo_matcher));
    }

    switch (state()) {
        case TrackerState::WaitingForMap:
        case TrackerState::Lost:
            PublishInitializationMeasurement(measurement);
            return;
        case TrackerState::RecentlyLost:
            ProcessRecentlyLost(measurement);
            return;
        case TrackerState::Tracking:
            TrackMeasurement(measurement);
            return;
    }
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::TrackMeasurement(TMeasurement& measurement) {
    std::optional<PoseResult> pose = TrackFrame(measurement);
    if (pose) {
        velocity_ = pose->T_cw * last_frame_.T_cw.Inverse();
        AcceptPose(measurement, std::move(*pose));
        return;
    }

    last_frame_ = {};
    velocity_.reset();
    const double timestamp = TimestampOf(measurement);
    // State first: whoever observes TrackingLost also observes the new state.
    // RecentlyLost when the active map is worth searching, or (D-16) when it is
    // young but an old map is: the young map then waits, unsearched, for the
    // old one to be found.
    if (vocabulary_ && options_.relocalization.enabled &&
        (map_replica().num_keyframes() > options_.relocalization.min_map_frames_to_relocalize ||
         AnySearchableOldMap())) {
        recently_lost_since_ = timestamp;
        SetState(TrackerState::RecentlyLost);
        PublishTrackingLost(timestamp, /*final=*/false);
    } else {
        SetState(TrackerState::Lost);
        PublishTrackingLost(timestamp, /*final=*/true);
    }
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::ProcessRecentlyLost(TMeasurement& measurement) {
    // While the Mapper's answer to a request is awaited, no attempt: it could
    // relocalize elsewhere and race the reactivation (RESEARCH Pitfall 5).
    if (!awaiting_reactivation_) {
        if (std::optional<PoseResult> pose = TryRelocalize(measurement)) {
            relocalized_at_ = TimestampOf(measurement);
            velocity_.reset();
            SetState(TrackerState::Tracking);
            AcceptPose(measurement, std::move(*pose));
            return;
        }
    }
    const double timestamp = TimestampOf(measurement);
    if (timestamp - recently_lost_since_ >= options_.relocalization.recently_lost_seconds) {
        awaiting_reactivation_.reset();
        SetState(TrackerState::Lost);
        PublishTrackingLost(timestamp, /*final=*/true);
    }
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::AcceptPose(TMeasurement& measurement, PoseResult pose) {
    // The tracked measurement becomes immutable and shared from here on.
    last_frame_.measurement = std::make_shared<const TMeasurement>(std::move(measurement));
    last_frame_.T_cw = pose.T_cw;
    last_frame_.matches = std::move(pose.matches);
    if (pose.reference_frame_id) {
        reference_frame_id_ = pose.reference_frame_id;
    }
    ++tracked_frames_;
    PublishFrameTracked(pose);

    const auto now = std::chrono::steady_clock::now();
    if (now - last_info_log_ >= std::chrono::seconds(1)) {
        last_info_log_ = now;
        log_->info("Tracking: frame {}, {} inliers", tracked_frames_, pose.num_inliers);
    }
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::TrackFrame(const TMeasurement& measurement)
    -> std::optional<PoseResult> {
    const TrackingOptions& tracking = options_.tracking;
    const double window = std::holds_alternative<TBinocularMeasurement>(measurement)
                              ? tracking.window_stereo_px
                              : tracking.window_mono_px;
    std::optional<PoseResult> pose;
    if (velocity_) {
        pose = TrackFromLastFrame(measurement, *velocity_ * last_frame_.T_cw, window,
                                  events::TrackingStage::MotionModel);
    }
    if (!pose) {
        // A wide window at zero motion.
        pose = TrackFromLastFrame(measurement, last_frame_.T_cw,
                                  window * tracking.fallback_window_scale,
                                  events::TrackingStage::ZeroMotion);
    }
    if (!pose && vocabulary_) {
        pose = TrackReferenceFrame(measurement);
    }
    if (!pose) {
        return std::nullopt;
    }
    return TrackLocalMap(measurement, std::move(*pose));
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::TrackFromLastFrame(const TMeasurement& measurement,
                                                    const geometry::RigidTransformation& predicted,
                                                    double window_px, events::TrackingStage stage)
    -> std::optional<PoseResult> {
    const TrackingOptions& tracking = options_.tracking;
    const char* step = ToString(stage);
    if (last_frame_.measurement == nullptr) {
        // No last frame (its start Frame was missing): nothing to match.
        log_->debug("{} failed: 0 matches (< {})", step, tracking.min_motion_matches);
        return std::nullopt;
    }
    const auto& current = LeftOf<TFeatureExtractor>(measurement);
    const auto& last = LeftOf<TFeatureExtractor>(*last_frame_.measurement);
    const auto search = [&](double radius_px) {
        return features::SearchFromLastFrame<TFeatureExtractor>(
            current, predicted, last, last_frame_.matches, map_replica(), radius_px, options_.matcher);
    };

    std::vector<int64_t> matches = search(window_px);
    size_t num_matches = CountMatches(matches);
    if (num_matches < tracking.min_motion_matches) {
        matches = search(2.0 * window_px);
        num_matches = CountMatches(matches);
    }
    if (num_matches < tracking.min_motion_matches) {
        log_->debug("{} failed: {} matches (< {})", step, num_matches, tracking.min_motion_matches);
        return std::nullopt;
    }

    PoseResult pose = OptimizeAndDropOutliers(measurement, predicted, std::move(matches));
    const size_t min_inliers = stage == events::TrackingStage::MotionModel
                                   ? tracking.min_motion_model_inliers
                                   : tracking.min_motion_inliers;
    if (pose.num_inliers < min_inliers) {
        log_->debug("{} failed: {} matches, {} inliers (< {})", step, pose.num_matches,
                    pose.num_inliers, min_inliers);
        return std::nullopt;
    }
    log_->debug("{}: {} matches, {} inliers", step, pose.num_matches, pose.num_inliers);
    pose.stage = stage;
    return pose;
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::TrackReferenceFrame(const TMeasurement& measurement)
    -> std::optional<PoseResult> {
    const TrackingOptions& tracking = options_.tracking;
    const auto* reference =
        reference_frame_id_ ? map_replica().keyframe(*reference_frame_id_) : nullptr;
    if (reference == nullptr) {
        log_->debug("reference Frame failed: no reference Frame");
        return std::nullopt;
    }
    const auto& current = LeftOf<TFeatureExtractor>(measurement);
    const auto& frame = LeftOf<TFeatureExtractor>(reference->measurement());
    bow::BowVector current_bow;
    bow::FeatureVector current_features;
    // The Mapper's levels: the Frames' and the current frame's FeatureVectors
    // must be comparable.
    vocabulary_->Transform(current.descriptors(), mapping::Mapper<TFeatureExtractor>::kBowLevelsUp,
                           current_bow, current_features);

    // The Frame's live points, per (left) feature.
    std::vector<std::optional<map::MapPointId>> frame_points(
        static_cast<size_t>(frame.points().cols()));
    for (const auto& [feature, point] : reference->observations) {
        if (feature < frame_points.size() && map_replica().IsAlive(point)) {
            frame_points[feature] = point;
        }
    }
    features::BowMatchOptions bow_options;
    bow_options.nn_ratio = tracking.reference_frame_nn_ratio;
    const std::vector<std::optional<map::MapPointId>> found = features::SearchByBoW<TFeatureExtractor>(
        frame, reference->features, frame_points, current, current_features, bow_options);

    std::vector<int64_t> matches(found.size(), -1);
    size_t num_matches = 0;
    for (size_t i = 0; i < found.size(); ++i) {
        if (found[i]) {
            matches[i] = static_cast<int64_t>(found[i]->value);
            ++num_matches;
        }
    }
    if (num_matches < tracking.min_reference_frame_matches) {
        log_->debug("reference Frame failed: {} matches (< {})", num_matches,
                    tracking.min_reference_frame_matches);
        return std::nullopt;
    }

    PoseResult pose = OptimizeAndDropOutliers(measurement, last_frame_.T_cw, std::move(matches));
    if (pose.num_inliers < tracking.min_reference_frame_inliers) {
        log_->debug("reference Frame failed: {} matches, {} inliers (< {})", pose.num_matches,
                    pose.num_inliers, tracking.min_reference_frame_inliers);
        return std::nullopt;
    }
    log_->debug("reference Frame: {} matches, {} inliers", pose.num_matches, pose.num_inliers);
    pose.stage = events::TrackingStage::ReferenceFrame;
    return pose;
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::SearchableMaps() const -> std::vector<RelocalizationMap<TFeatureExtractor>> {
    const size_t min_frames = options_.relocalization.min_map_frames_to_relocalize;
    std::vector<RelocalizationMap<TFeatureExtractor>> maps;
    const std::optional<map::MapId> active = atlas_.active_map();
    if (active && atlas_.map(*active)->num_keyframes() > min_frames) {
        maps.push_back({*active, atlas_.map(*active)});
    }
    for (const map::MapId id : atlas_.map_ids()) {  // ascending
        if (id != active && atlas_.map(id)->num_keyframes() > min_frames) {
            maps.push_back({id, atlas_.map(id)});
        }
    }
    return maps;
}

template <typename TFeatureExtractor>
bool Tracker<TFeatureExtractor>::AnySearchableOldMap() const {
    const size_t min_frames = options_.relocalization.min_map_frames_to_relocalize;
    for (const map::MapId id : atlas_.map_ids()) {
        if (id != atlas_.active_map() && atlas_.map(id)->num_keyframes() > min_frames) {
            return true;
        }
    }
    return false;
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::TryRelocalize(const TMeasurement& measurement)
    -> std::optional<PoseResult> {
    if (!vocabulary_ || !options_.relocalization.enabled) {
        return std::nullopt;
    }
    const std::vector<RelocalizationMap<TFeatureExtractor>> maps = SearchableMaps();
    if (maps.empty()) {
        return std::nullopt;
    }
    ++num_relocalization_attempts_;
    const auto attempt_start = std::chrono::steady_clock::now();
    RelocalizationResult relocalized = Relocalize(maps, measurement, *vocabulary_, options_.relocalization,
                                                  Refinement(), options_.matcher);
    // Wall time of the whole attempt (candidates, matching, RANSAC, verification), the
    // time-per-attempt input of the PnP solver comparison (D-15, plan 03-13).
    const double attempt_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - attempt_start).count();
    // The counts before and after the max_candidates cap are what plan 03-14
    // derives the cap from.
    if (!relocalized.success) {
        log_->debug("relocalization failed: {} candidates ({} before the cap), {} with BoW matches, "
                    "{} hypotheses, best {} inliers in {:.2f} ms",
                    relocalized.num_candidates, relocalized.num_candidates_before_cap,
                    relocalized.num_matched_candidates, relocalized.num_hypotheses,
                    relocalized.best_verified_inliers, attempt_ms);
        return std::nullopt;
    }
    log_->debug("relocalization: map {} Frame {}, {} inliers ({} candidates, {} before the cap) in {:.2f} ms",
                relocalized.map_id.value, relocalized.frame.value, relocalized.inliers,
                relocalized.num_candidates, relocalized.num_candidates_before_cap, attempt_ms);
    if (relocalized.map_id != atlas_.active_map()) {
        // The place is in an old map: only the Mapper makes it active again. The
        // local-map check runs after the reactivation, inside that map.
        log_->info("Relocalized in map {} (Frame {}, {} inliers) while lost in map {}: asked the Mapper to "
                   "reactivate it",
                   relocalized.map_id.value, relocalized.frame.value, relocalized.inliers,
                   current_map_id().value);
        PublishRelocalizedInMap(relocalized, TimestampOf(measurement));
        awaiting_reactivation_ = relocalized.map_id;
        return std::nullopt;
    }
    PoseResult pose;
    pose.T_cw = relocalized.T_cw;
    pose.matches = std::move(relocalized.matches);
    pose.num_matches = relocalized.inliers;
    pose.num_inliers = relocalized.inliers;
    pose.stage = events::TrackingStage::Relocalization;
    std::optional<PoseResult> tracked = TrackLocalMap(measurement, std::move(pose));
    if (tracked) {
        tracked->reference_frame_id = relocalized.frame;
    }
    return tracked;
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::TrackLocalMap(const TMeasurement& measurement, PoseResult pose)
    -> std::optional<PoseResult> {
    const TrackingOptions& tracking = options_.tracking;
    LocalMap local = BuildLocalMap(map_replica(), pose.matches, tracking.local_neighbours,
                                   tracking.max_local_frames);
    std::vector<map::MapPointId> visible;
    const size_t added = features::SearchFromLocalMap<TFeatureExtractor>(
        LeftOf<TFeatureExtractor>(measurement), pose.T_cw,
        LocalPointSource<TFeatureExtractor>(map_replica(), local), pose.matches, tracking.local_map_th,
        options_.matcher, &visible);
    PoseResult result = OptimizeAndDropOutliers(measurement, pose.T_cw, std::move(pose.matches));
    // Stricter right after a relocalization, the relocalized measurement
    // included (ORB-SLAM3's 50 within mMaxFrames of mnLastRelocFrameId).
    const RelocalizationOptions& relocalization = options_.relocalization;
    const bool after_relocalization =
        pose.stage == events::TrackingStage::Relocalization ||
        (relocalized_at_ &&
         TimestampOf(measurement) - *relocalized_at_ < relocalization.post_relocalization_seconds);
    const size_t min_inliers = after_relocalization ? relocalization.post_relocalization_min_inliers
                                                    : tracking.min_local_map_inliers;
    if (result.num_inliers < min_inliers) {
        log_->debug("local map failed: {} matches ({} new), {} inliers (< {})", result.num_matches,
                    added, result.num_inliers, min_inliers);
        return std::nullopt;
    }
    log_->debug("local map: {} matches ({} new), {} inliers", result.num_matches, added,
                result.num_inliers);
    result.stage = pose.stage;  // the initial pose's source
    result.local_frames = std::move(local.frames);
    result.visible_points = std::move(visible);
    result.reference_frame_id = ReferenceFrame(map_replica(), result.matches);
    return result;
}

template <typename TFeatureExtractor>
auto Tracker<TFeatureExtractor>::OptimizeAndDropOutliers(
    const TMeasurement& measurement, const geometry::RigidTransformation& initial_T_cw,
    std::vector<int64_t> matches) const -> PoseResult {
    MatchedPose optimized =
        OptimizeMatchedPose(map_replica(), measurement, initial_T_cw, std::move(matches), Refinement());
    PoseResult pose;
    pose.T_cw = optimized.T_cw;
    pose.matches = std::move(optimized.matches);
    pose.num_matches = optimized.num_matches;
    pose.num_inliers = optimized.num_inliers;
    return pose;
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::SetState(TrackerState state) {
    const TrackerState previous = state_.exchange(state, std::memory_order_acq_rel);
    log_->info("{} -> {} (map {})", ToString(previous), ToString(state), current_map_id().value);
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::PublishInitializationMeasurement(TMeasurement& measurement) {
    auto event = std::make_shared<events::InitializationMeasurement<TFeatureExtractor>>();
    event->map_id = map::MapId{0};
    event->priority = false;
    event->measurement = std::move(measurement);
    observable_.Notify(std::move(event));
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::PublishFrameTracked(const PoseResult& pose) {
    auto event = std::make_shared<events::FrameTracked<TFeatureExtractor>>();
    event->map_id = current_map_id();
    event->priority = false;
    event->timestamp = TimestampOf(*last_frame_.measurement);
    event->pose = last_frame_.T_cw;
    event->measurement = last_frame_.measurement;
    for (size_t feature = 0; feature < last_frame_.matches.size(); ++feature) {
        const int64_t point = last_frame_.matches[feature];
        if (point >= 0) {
            event->observed_features.push_back(static_cast<uint32_t>(feature));
            event->observed_points.push_back(map::MapPointId{static_cast<uint32_t>(point)});
        }
    }
    event->visible_points = pose.visible_points;
    event->reference_frame_id = pose.reference_frame_id;
    event->local_frames = pose.local_frames;
    event->stage = pose.stage;
    event->num_matches = static_cast<uint32_t>(pose.num_matches);
    event->num_inliers = static_cast<uint32_t>(pose.num_inliers);
    event->urgent = options_.tracking.IsUrgent(pose.num_inliers);
    event->priority = event->urgent;
    event->map_epoch = map_replica().map_epoch();
    observable_.Notify(std::move(event));
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::PublishTrackingLost(double timestamp, bool final) {
    auto event = std::make_shared<events::TrackingLost>();
    event->map_id = current_map_id();
    event->priority = false;
    event->timestamp = timestamp;
    event->final = final;
    if (final) final_lost_at_ = timestamp;
    observable_.Notify(std::move(event));
}

template <typename TFeatureExtractor>
void Tracker<TFeatureExtractor>::PublishRelocalizedInMap(const RelocalizationResult& relocalized,
                                                         double timestamp) {
    auto event = std::make_shared<events::RelocalizedInMap>();
    event->map_id = current_map_id();
    event->priority = false;
    event->target_map = relocalized.map_id;
    event->frame = relocalized.frame;
    event->timestamp = timestamp;
    event->num_inliers = static_cast<uint32_t>(relocalized.inliers);
    num_reactivation_requests_.fetch_add(1, std::memory_order_acq_rel);
    observable_.Notify(std::move(event));
}

INSTANTIATE_CLASS(Tracker)

} // namespace voyahslam::tracking
