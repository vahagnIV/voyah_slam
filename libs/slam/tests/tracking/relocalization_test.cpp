#include <gtest/gtest.h>
#include "tracking/tracker_test_fixture.h"
#include <support/synthetic_sequence.h>
#include <support/test_measurements.h>
#include <support/trajectory_error.h>
#include <voyahslam/bow/frame_database.h>
#include <voyahslam/features/stereo_matcher.h>
#include <voyahslam/map/covisibility_index.h>
#include <voyahslam/tracking/relocalizer.h>
#include <voyahslam/tracking/tracker.h>

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace voyahslam::tracking {
namespace {

constexpr size_t kMappedFrames = 20;   // frames 0..19 build the map
constexpr size_t kBlackout = 10;       // frames 20..29 arrive empty
constexpr size_t kResumeFrame = kMappedFrames + kBlackout;

test::SyntheticStereoSequence LongStereoSequence(uint32_t seed = 1) {
    test::SyntheticStereoSequenceOptions options;
    options.trajectory.num_points = 600;
    options.trajectory.num_frames = kResumeFrame + 5;
    options.trajectory.seed = seed;
    return test::MakeSyntheticStereoSequence(options);
}

// The synthetic stereo sequence makes few Frames (3 by frame 20), so any map
// may relocalize; otherwise the default relocalization options.
TrackerOptions RelocalizingOptions(geometry::PnpSolver pnp_solver = geometry::PnpSolver::LambdaTwistP3P) {
    TrackerOptions options;
    options.relocalization.min_map_frames_to_relocalize = 0;
    options.relocalization.pnp_solver = pnp_solver;
    return options;
}

// The root vocabulary of the Tracker tests: SearchByBoW compares every
// feature pair.
class RelocalizationTest : public TrackerTest {
protected:
    explicit RelocalizationTest(mapping::MapperOptions mapper_options = {},
                                geometry::PnpSolver pnp_solver = geometry::PnpSolver::LambdaTwistP3P)
        : TrackerTest(std::move(mapper_options), RelocalizingOptions(pnp_solver), MakeRootVocabulary()) {}

    // Tracks frames 0..kMappedFrames-1 of `sequence`, then loses tracking
    // with kBlackout empty measurements at the next frames' timestamps.
    void MapThenBlackOut(const test::SyntheticStereoSequence& sequence) {
        ASSERT_EQ(InitializeStereo(sequence, 0), 0u);
        for (size_t k = 1; k < kMappedFrames; ++k) {
            const auto captured = Feed(sequence.frames[k].measurement);
            ASSERT_EQ(captured.size(), 1u) << "frame " << k;
            ASSERT_EQ(captured[0].type, events::EventType::FrameTracked) << "frame " << k;
        }
        ASSERT_GE(TrackerTestAccess::MapReplica(tracker_).num_keyframes(), 2u);
        for (size_t k = kMappedFrames; k < kResumeFrame; ++k) {
            const auto captured = Feed(test::MakeBinocular(0, FrameTimestamp(k)));
            if (k == kMappedFrames) {
                ASSERT_EQ(captured.size(), 1u);
                EXPECT_EQ(captured[0].type, events::EventType::TrackingLost);
                EXPECT_FALSE(captured[0].final);
            } else {
                EXPECT_TRUE(captured.empty()) << "frame " << k;
            }
            ASSERT_EQ(tracker_.state(), TrackerState::RecentlyLost);
        }
    }

    static double FrameTimestamp(size_t k) { return static_cast<double>(k) * kFrameInterval; }

    // Relocalize() on the Tracker's replica with the Tracker's options; a
    // binocular measurement is stereo-matched first, as the Tracker does on
    // dequeue.
    RelocalizationResult RelocalizeDirectly(features::TMeasurement<Extractor> measurement) const {
        const TrackerOptions options = RelocalizingOptions();
        StereoMatch(measurement, options);
        const PoseRefinement refinement{options.pose_optimization, options.sigma_px, options.level_scale};
        return Relocalize(TrackerTestAccess::MapReplica(tracker_), measurement, *MakeRootVocabulary(), options.relocalization,
                          refinement, options.matcher);
    }

    // The list form over `maps`, with `relocalization` instead of the
    // default options.
    static RelocalizationResult RelocalizeIn(const std::vector<RelocalizationMap<Extractor>>& maps,
                                             features::TMeasurement<Extractor> measurement,
                                             const RelocalizationOptions& relocalization) {
        TrackerOptions options = RelocalizingOptions();
        options.relocalization = relocalization;
        StereoMatch(measurement, options);
        const PoseRefinement refinement{options.pose_optimization, options.sigma_px, options.level_scale};
        return Relocalize(maps, measurement, *MakeRootVocabulary(), options.relocalization, refinement,
                          options.matcher);
    }

    static void StereoMatch(features::TMeasurement<Extractor>& measurement, const TrackerOptions& options) {
        if (auto* binocular = std::get_if<features::TBinocularMeasurement<Extractor>>(&measurement)) {
            binocular->SetStereoMatches(features::MatchStereo<Extractor>(*binocular, options.stereo_matcher));
        }
    }

    void ExpectRelocalized(const std::vector<Captured>& captured, const test::SyntheticStereoSequence& sequence,
                           size_t frame) {
        ASSERT_EQ(captured.size(), 1u);
        ASSERT_EQ(captured[0].type, events::EventType::FrameTracked);
        EXPECT_EQ(captured[0].map_id, map::MapId{1});
        EXPECT_EQ(tracker_.current_map_id(), map::MapId{1});
        EXPECT_EQ(tracker_.state(), TrackerState::Tracking);
        ExpectTrackedThroughLocalMap(captured[0], frame, events::TrackingStage::Relocalization);
        const test::MapAlignment alignment(sequence.frames[0].T_cw);
        EXPECT_LT(alignment.RotationErrorDeg(captured[0].pose, sequence.frames[frame].T_cw), 0.5);
        EXPECT_LT(alignment.CentreError(captured[0].pose, sequence.frames[frame].T_cw), 0.01);
    }
};

// Another map: a Mapper and a Tracker driven synchronously, as in TrackerTest,
// mapping the first kMappedFrames frames of `sequence`. Its replica is what a
// list Relocalize searches next to the fixture's.
class MappedScene {
public:
    explicit MappedScene(const test::SyntheticStereoSequence& sequence)
        : mapper_({}, MakeRootVocabulary()), tracker_(RelocalizingOptions(), MakeRootVocabulary()) {
        subscriptions_.push_back(mapper_.AddObserver(tracker_.inbox()));
        subscriptions_.push_back(tracker_.AddObserver(mapper_.inbox()));
        for (size_t k = 0; k < kMappedFrames; ++k) {
            tracker_.Track(sequence.frames[k].measurement);
            Drain();
        }
    }

    ~MappedScene() {
        tracker_.Stop();
        Drain();
    }

    MappedScene(const MappedScene&) = delete;
    MappedScene& operator=(const MappedScene&) = delete;

    [[nodiscard]] const MapReplica<Extractor>& replica() const { return TrackerTestAccess::MapReplica(tracker_); }
    [[nodiscard]] TrackerState state() const { return tracker_.state(); }

private:
    void Drain() {
        bool processed = true;
        while (processed) {
            processed = false;
            while (TrackerTestAccess::ProcessPending(tracker_)) processed = true;
            while (mapping::MapperTestAccess::ProcessPending(mapper_)) processed = true;
        }
    }

    TMapper mapper_;
    TTracker tracker_;
    std::vector<events::Subscription> subscriptions_;
};

TEST(RelocalizationOptionsTest, SpecDefaults) {
    const RelocalizationOptions options;
    EXPECT_DOUBLE_EQ(options.min_common_words_ratio, 0.8);
    EXPECT_EQ(options.group_neighbours, 10u);
    EXPECT_DOUBLE_EQ(options.min_group_score_ratio, 0.75);
    EXPECT_DOUBLE_EQ(options.nn_ratio, 0.75);
    EXPECT_EQ(options.min_bow_matches, 15u);
    EXPECT_EQ(options.ransac_max_iterations, 300);
    EXPECT_DOUBLE_EQ(options.ransac_confidence, 0.99);
    EXPECT_EQ(options.ransac_min_inliers, 10u);
    EXPECT_EQ(options.ransac_iterations_per_round, 5);
    EXPECT_EQ(options.min_refined_inliers, 10u);
    EXPECT_EQ(options.min_inliers, 50u);
    EXPECT_EQ(options.min_second_pass_inliers, 30u);
    EXPECT_DOUBLE_EQ(options.first_pass_window, 10.0);
    EXPECT_DOUBLE_EQ(options.first_pass_max_distance, 100.0);
    EXPECT_DOUBLE_EQ(options.second_pass_window, 3.0);
    EXPECT_DOUBLE_EQ(options.second_pass_max_distance, 64.0);
    EXPECT_EQ(options.max_candidates, 16u);
    EXPECT_EQ(options.pnp_solver, geometry::PnpSolver::LambdaTwistP3P);
    EXPECT_DOUBLE_EQ(options.post_relocalization_seconds, 1.0);
    EXPECT_EQ(options.post_relocalization_min_inliers, 50u);
}

TEST_F(RelocalizationTest, RelocalizesIntoSameMap) {
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const size_t num_frames = mapper_.num_keyframes();

    const auto captured = Feed(sequence.frames[kResumeFrame].measurement);

    ExpectRelocalized(captured, sequence, kResumeFrame);
    // The Mapper kept its map throughout.
    EXPECT_EQ(mapper_.current_map_id(), map::MapId{1});
    EXPECT_GE(mapper_.num_keyframes(), num_frames);

    // Tracking goes on from the relocalized pose.
    const auto next = Feed(sequence.frames[kResumeFrame + 1].measurement);
    ASSERT_EQ(next.size(), 1u);
    EXPECT_EQ(next[0].type, events::EventType::FrameTracked);
    EXPECT_EQ(next[0].map_id, map::MapId{1});
}

// The same scenario with MLPnP as the RANSAC's minimal solver (D-15).
class RelocalizationMlpnpTest : public RelocalizationTest {
protected:
    RelocalizationMlpnpTest() : RelocalizationTest({}, geometry::PnpSolver::Mlpnp) {}
};

TEST_F(RelocalizationMlpnpTest, RelocalizesIntoSameMapWithMlpnp) {
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const size_t num_frames = mapper_.num_keyframes();

    const auto captured = Feed(sequence.frames[kResumeFrame].measurement);

    ExpectRelocalized(captured, sequence, kResumeFrame);
    EXPECT_EQ(mapper_.current_map_id(), map::MapId{1});
    EXPECT_GE(mapper_.num_keyframes(), num_frames);

    // Tracking goes on from the relocalized pose.
    const auto next = Feed(sequence.frames[kResumeFrame + 1].measurement);
    ASSERT_EQ(next.size(), 1u);
    EXPECT_EQ(next[0].type, events::EventType::FrameTracked);
    EXPECT_EQ(next[0].map_id, map::MapId{1});
}

TEST_F(RelocalizationTest, RelocalizesInInactiveMap) {
    // Map B (id 1) is the fixture's map, from which the measurement comes;
    // map A (id 2) maps another scene the measurement does not see.
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const MappedScene scene_a(LongStereoSequence(/*seed=*/2));
    ASSERT_EQ(scene_a.state(), TrackerState::Tracking);
    ASSERT_GE(scene_a.replica().num_keyframes(), 2u);
    const MapReplica<Extractor>& map_a = scene_a.replica();
    const MapReplica<Extractor>& map_b = TrackerTestAccess::MapReplica(tracker_);
    const RelocalizationOptions options = RelocalizingOptions().relocalization;
    const auto& measurement = sequence.frames[kResumeFrame].measurement;

    // Searched together, in either order, the place is found in B.
    const test::MapAlignment alignment(sequence.frames[0].T_cw);
    for (const auto& maps : {std::vector<RelocalizationMap<Extractor>>{{map::MapId{2}, &map_a}, {map::MapId{1}, &map_b}},
                             std::vector<RelocalizationMap<Extractor>>{{map::MapId{1}, &map_b}, {map::MapId{2}, &map_a}}}) {
        const RelocalizationResult result = RelocalizeIn(maps, measurement, options);
        ASSERT_TRUE(result.success);
        EXPECT_EQ(result.map_id, map::MapId{1});
        EXPECT_NE(map_b.keyframe(result.frame), nullptr);
        EXPECT_GE(result.inliers, options.min_inliers);
        EXPECT_LT(alignment.RotationErrorDeg(result.T_cw, sequence.frames[kResumeFrame].T_cw), 0.5);
        EXPECT_LT(alignment.CentreError(result.T_cw, sequence.frames[kResumeFrame].T_cw), 0.01);
    }

    // A alone does not hold it.
    const RelocalizationResult in_a = RelocalizeIn({{map::MapId{2}, &map_a}}, measurement, options);
    EXPECT_FALSE(in_a.success);
}

TEST_F(RelocalizationTest, CapVerifiesTopGroupsAcrossMaps) {
    // The map of the place is listed second, so the cap is not the first
    // map's candidates; its group scores best over both maps.
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const MappedScene scene_a(LongStereoSequence(/*seed=*/2));
    const MapReplica<Extractor>& map_a = scene_a.replica();
    const MapReplica<Extractor>& map_b = TrackerTestAccess::MapReplica(tracker_);
    const std::vector<RelocalizationMap<Extractor>> maps = {{map::MapId{2}, &map_a}, {map::MapId{1}, &map_b}};
    const auto& measurement = sequence.frames[kResumeFrame].measurement;
    RelocalizationOptions options = RelocalizingOptions().relocalization;
    options.min_group_score_ratio = 0.0;  // every group passes the cut

    // Uncapped: every group of both maps goes to verification.
    const RelocalizationResult uncapped = RelocalizeIn(maps, measurement, options);
    ASSERT_TRUE(uncapped.success);
    EXPECT_GE(uncapped.num_candidates_before_cap, 2u);
    EXPECT_EQ(uncapped.num_candidates, uncapped.num_candidates_before_cap);

    options.max_candidates = 1;
    const RelocalizationResult capped = RelocalizeIn(maps, measurement, options);
    EXPECT_EQ(capped.num_candidates_before_cap, uncapped.num_candidates_before_cap);
    EXPECT_EQ(capped.num_candidates, 1u);
    ASSERT_TRUE(capped.success);
    EXPECT_EQ(capped.map_id, map::MapId{1});
}

TEST_F(RelocalizationTest, ZeroMaxCandidatesThrows) {
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const MapReplica<Extractor>& replica = TrackerTestAccess::MapReplica(tracker_);
    RelocalizationOptions options = RelocalizingOptions().relocalization;
    options.max_candidates = 0;
    EXPECT_THROW(RelocalizeIn({{map::MapId{1}, &replica}}, sequence.frames[kResumeFrame].measurement, options),
                 std::invalid_argument);
}

// The left features of `frame` (the mapped appearance) as a monocular
// measurement at `timestamp`: the first `num_consistent` features of scene
// points keep their keypoints, the next `num_moved` take each other's
// keypoints (a cyclic shift: every one lands at another point's projection),
// and the rest are left out.
features::TMeasurement<Extractor> Aliased(const test::SyntheticStereoSequenceFrame& frame, size_t num_consistent,
                                          size_t num_moved, double timestamp) {
    const auto& left = frame.measurement.left();
    std::vector<Eigen::Index> scene;  // features of scene points
    for (size_t i = 0; i < frame.point_of_feature.size(); ++i) {
        if (frame.point_of_feature[i] >= 0) scene.push_back(static_cast<Eigen::Index>(i));
    }
    EXPECT_GE(scene.size(), num_consistent + num_moved);
    const auto n = static_cast<Eigen::Index>(num_consistent + num_moved);
    geometry::TPoints2DF points(2, n);
    geometry::TRowVectorF angles(n);
    test::TestImageFeatures::TDescriptors descriptors(Extractor::DescriptorSize, n);
    features::TLevels levels(n);
    for (Eigen::Index k = 0; k < n; ++k) {
        const Eigen::Index feature = scene[static_cast<size_t>(k)];
        Eigen::Index keypoint = feature;
        if (k >= static_cast<Eigen::Index>(num_consistent)) {
            const auto moved = static_cast<Eigen::Index>(num_moved);
            const Eigen::Index shifted = (k - static_cast<Eigen::Index>(num_consistent) + moved / 2) % moved;
            keypoint = scene[static_cast<size_t>(static_cast<Eigen::Index>(num_consistent) + shifted)];
        }
        points.col(k) = left.distorted_points().col(keypoint);
        angles[k] = left.angles()[feature];
        descriptors.col(k) = left.descriptors().col(feature);
        levels[k] = left.levels()[feature];
    }
    return features::TMonocularMeasurement<Extractor>(
        test::TestImageFeatures(std::move(points), geometry::TRowVectorF::Ones(n), std::move(angles),
                                std::move(descriptors), std::move(levels)),
        test::SyntheticStereoIntrinsics(), nullptr, timestamp);
}

// The Mapper's post-relocalization guard on any map size, as on a real map of
// more than 20 Frames: after a relocalization the Tracker sees the map as it
// was, so the inlier counts below do not depend on new Frames.
class PostRelocalizationTest : public RelocalizationTest {
protected:
    PostRelocalizationTest() : RelocalizationTest(GuardedMapperOptions()) {}

    static mapping::MapperOptions GuardedMapperOptions() {
        mapping::MapperOptions options;
        options.keyframe.relocalization_guard_min_frames = 0;
        return options;
    }
};

TEST_F(PostRelocalizationTest, StricterGateAfterRelocalization) {
    // A monocular view of a frame through 75 of its features: about 40
    // local-map inliers, between min_local_map_inliers (30) and
    // post_relocalization_min_inliers (50).
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const auto weak = [&](size_t frame, double timestamp) {
        return std::get<features::TMonocularMeasurement<Extractor>>(
            Aliased(sequence.frames[frame], 75, 0, timestamp));
    };
    const double first = FrameTimestamp(kResumeFrame);
    ExpectRelocalized(Feed(sequence.frames[kResumeFrame].measurement), sequence, kResumeFrame);

    // Within post_relocalization_seconds: 50 inliers needed, so it is lost.
    auto captured = Feed(weak(kResumeFrame + 1, first + 0.999));
    ASSERT_EQ(captured.size(), 1u);
    EXPECT_EQ(captured[0].type, events::EventType::TrackingLost);
    EXPECT_FALSE(captured[0].final);
    EXPECT_EQ(tracker_.state(), TrackerState::RecentlyLost);

    // Relocalized again; post_relocalization_seconds later the usual gate.
    const double second = FrameTimestamp(kResumeFrame + 2);
    ExpectRelocalized(Feed(sequence.frames[kResumeFrame + 2].measurement), sequence,
                      kResumeFrame + 2);
    captured = Feed(weak(kResumeFrame + 3, second + 1.0));
    ASSERT_EQ(captured.size(), 1u);
    ASSERT_EQ(captured[0].type, events::EventType::FrameTracked);
    EXPECT_GE(captured[0].num_inliers, TrackingOptions{}.min_local_map_inliers);
    EXPECT_LT(captured[0].num_inliers, RelocalizationOptions{}.post_relocalization_min_inliers);
    EXPECT_EQ(tracker_.state(), TrackerState::Tracking);
}

TEST_F(RelocalizationTest, UnmappedPlaceDoesNotRelocalize) {
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const auto& resume = sequence.frames[kResumeFrame];
    const double timestamp = FrameTimestamp(kResumeFrame);
    const size_t min_inliers = RelocalizationOptions{}.min_inliers;

    // Another scene (other points, other descriptors): no candidate has
    // enough SearchByBoW matches.
    const auto elsewhere = LongStereoSequence(/*seed=*/2);
    RelocalizationResult result = RelocalizeDirectly(elsewhere.frames[kResumeFrame].measurement);
    EXPECT_FALSE(result.success);
    EXPECT_GT(result.num_candidates, 0u);
    EXPECT_EQ(result.num_matched_candidates, 0u);

    // The mapped appearance at the wrong place: 200 features, all moved.
    // SearchByBoW matches them; no RANSAC pose explains 10 of them.
    const auto all_moved = Aliased(resume, 0, 200, timestamp);
    result = RelocalizeDirectly(all_moved);
    EXPECT_FALSE(result.success);
    EXPECT_GT(result.num_matched_candidates, 0u);
    EXPECT_EQ(result.num_hypotheses, 0u);

    // 40 features consistent with the mapped place (about half of them
    // matched to the candidate Frame), 40 moved: RANSAC and the refinement
    // find the consistent ones, the projection passes find nothing more (the
    // Frame's other points land on features of other descriptors), and the
    // 50-inlier verification rejects them.
    const auto partly_moved = Aliased(resume, 40, 40, timestamp);
    result = RelocalizeDirectly(partly_moved);
    EXPECT_FALSE(result.success);
    EXPECT_GT(result.num_hypotheses, 0u);
    EXPECT_GE(result.best_verified_inliers, RelocalizationOptions{}.min_refined_inliers);
    EXPECT_LT(result.best_verified_inliers, min_inliers);
    // Control: 200 consistent features (more of them observed by the
    // candidate Frame) pass the same verification.
    EXPECT_TRUE(RelocalizeDirectly(Aliased(resume, 200, 40, timestamp)).success);

    // The Tracker stays RecentlyLost and publishes nothing.
    EXPECT_TRUE(Feed(elsewhere.frames[kResumeFrame].measurement).empty());
    EXPECT_TRUE(Feed(std::get<features::TMonocularMeasurement<Extractor>>(all_moved)).empty());
    EXPECT_TRUE(Feed(std::get<features::TMonocularMeasurement<Extractor>>(partly_moved)).empty());
    EXPECT_EQ(tracker_.state(), TrackerState::RecentlyLost);
    EXPECT_EQ(mapper_.current_map_id(), map::MapId{1});
}

TEST_F(RelocalizationTest, SkipsFrameRemovedMidRecovery) {
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const RelocalizationResult first = RelocalizeDirectly(sequence.frames[kResumeFrame].measurement);
    ASSERT_TRUE(first.success);
    ASSERT_NE(TrackerTestAccess::MapReplica(tracker_).keyframe(first.frame), nullptr);

    // The Mapper removes the Frame relocalization would match while the
    // Tracker is RecentlyLost.
    auto transaction = std::make_shared<events::MapTransaction<Extractor>>();
    transaction->map_id = map::MapId{1};
    transaction->active_map = map::MapId{1};  // as the Mapper
    transaction->removed_frames = {first.frame};
    injector_.Notify(std::move(transaction));
    Drain();
    ASSERT_EQ(TrackerTestAccess::MapReplica(tracker_).keyframe(first.frame), nullptr);
    ASSERT_FALSE(TrackerTestAccess::MapReplica(tracker_).database().Contains(first.frame));

    const RelocalizationResult second = RelocalizeDirectly(sequence.frames[kResumeFrame].measurement);
    ASSERT_TRUE(second.success);
    EXPECT_NE(second.frame, first.frame);
    EXPECT_NE(TrackerTestAccess::MapReplica(tracker_).keyframe(second.frame), nullptr);

    const auto captured = Feed(sequence.frames[kResumeFrame].measurement);
    ExpectRelocalized(captured, sequence, kResumeFrame);
    EXPECT_EQ(captured[0].frame_id, second.frame);  // the reference is the matched Frame
    for (const map::FrameId frame : captured[0].local_frames) EXPECT_NE(frame, first.frame);
}

TEST_F(RelocalizationTest, EmptyMeasurementsAdvanceTimeout) {
    const auto sequence = LongStereoSequence();
    MapThenBlackOut(sequence);
    const double lost_at = FrameTimestamp(kMappedFrames);

    // Empty measurements are relocalized (and fail) without stopping the clock.
    EXPECT_FALSE(RelocalizeDirectly(test::MakeBinocular(0, lost_at + 1.0)).success);
    for (const double dt : {1.0, 4.99}) {
        EXPECT_TRUE(Feed(test::MakeBinocular(0, lost_at + dt)).empty()) << dt;
        EXPECT_EQ(tracker_.state(), TrackerState::RecentlyLost) << dt;
    }
    const auto captured = Feed(test::MakeBinocular(0, lost_at + 5.0));
    ASSERT_EQ(captured.size(), 1u);
    EXPECT_EQ(captured[0].type, events::EventType::TrackingLost);
    EXPECT_TRUE(captured[0].final);
    EXPECT_EQ(tracker_.state(), TrackerState::Lost);
}

TEST(RelocalizationCandidatesTest, CandidateGroupingPrefersCovisibleCluster) {
    // Cluster X: Frames 1, 2, 3, all covisible (group score 0.65, best 1).
    // Cluster Y: Frames 10, 11 (group score 0.55, best 10): kept, after X,
    // although Frame 10 is the best single hit. Frame 20 alone (0.3) is below
    // 0.75 x 0.65; its covisible Frame 21 is not a hit and adds nothing.
    map::CovisibilityIndex covisibility;
    const auto observe = [&](uint32_t frame, uint32_t point) {
        covisibility.Add(map::FrameId{frame}, point, map::MapPointId{point});
    };
    for (const uint32_t frame : {1u, 2u, 3u}) observe(frame, 0);
    for (const uint32_t frame : {10u, 11u}) observe(frame, 5);
    for (const uint32_t frame : {20u, 21u}) observe(frame, 9);
    const std::vector<bow::DatabaseHit> hits = {
        {map::FrameId{10}, 5, 0.45}, {map::FrameId{20}, 5, 0.3}, {map::FrameId{1}, 5, 0.25},
        {map::FrameId{2}, 5, 0.2},   {map::FrameId{3}, 5, 0.2},  {map::FrameId{11}, 5, 0.1},
    };

    const std::vector<map::FrameId> candidates = RelocalizationCandidates(hits, covisibility, 10, 0.75);

    EXPECT_EQ(candidates, (std::vector<map::FrameId>{map::FrameId{1}, map::FrameId{10}}));
}

TEST(RelocalizationCandidatesTest, NeighboursBeyondTheLimitDoNotCount) {
    // Frames 1 and 2 share one point; each shares two with a Frame that is
    // not a hit (4 and 6), its top covisible Frame. With one neighbour 1 and
    // 2 do not count each other, so Frame 5 alone (0.35) is the best group
    // and 1's (0.3) falls below 0.9 x 0.35.
    map::CovisibilityIndex covisibility;
    const auto share = [&](uint32_t a, uint32_t b, uint32_t point) {
        covisibility.Add(map::FrameId{a}, point, map::MapPointId{point});
        covisibility.Add(map::FrameId{b}, point, map::MapPointId{point});
    };
    share(1, 4, 0);
    share(1, 4, 1);
    share(2, 6, 3);
    share(2, 6, 4);
    share(1, 2, 2);
    const std::vector<bow::DatabaseHit> hits = {
        {map::FrameId{5}, 5, 0.35}, {map::FrameId{1}, 5, 0.3}, {map::FrameId{2}, 5, 0.1}};

    EXPECT_EQ(RelocalizationCandidates(hits, covisibility, 1, 0.9),
              (std::vector<map::FrameId>{map::FrameId{5}}));
    // With two neighbours, 1's group (0.4) wins.
    EXPECT_EQ(RelocalizationCandidates(hits, covisibility, 2, 0.9),
              (std::vector<map::FrameId>{map::FrameId{1}}));
}

TEST(RelocalizationCandidatesTest, GlobalCutDropsWeakMapGroups) {
    // The weak map's groups lead their own map (0.5 is at least 0.75 x 0.5)
    // but fall below 0.75 x the strong map's best (1.0); the strong map's
    // second group, at exactly 0.75, is kept.
    const std::vector<std::vector<RelocalizationGroup>> per_map = {
        {{map::FrameId{1}, 1.0}, {map::FrameId{2}, 0.75}},
        {{map::FrameId{10}, 0.5}, {map::FrameId{11}, 0.25}},
    };

    const RelocalizationSelection selection = SelectRelocalizationCandidates(per_map, 0.75, 100);

    ASSERT_EQ(selection.candidates.size(), 2u);
    EXPECT_EQ(selection.candidates[0].map_index, 0u);
    EXPECT_EQ(selection.candidates[0].frame, map::FrameId{1});
    EXPECT_EQ(selection.candidates[1].frame, map::FrameId{2});
    EXPECT_EQ(selection.num_before_cap, 2u);
    // The same groups alone in their map keep their leader.
    const RelocalizationSelection weak_alone = SelectRelocalizationCandidates({per_map[1]}, 0.75, 100);
    ASSERT_EQ(weak_alone.candidates.size(), 1u);
    EXPECT_EQ(weak_alone.candidates[0].frame, map::FrameId{10});
}

TEST(RelocalizationCandidatesTest, ExactlyMaxCandidatesAllKept) {
    // N groups above the cut (scores 1.0 down to 0.75, the last at exactly
    // 0.75 x the best) over two maps.
    const auto groups = [](size_t n) {
        std::vector<std::vector<RelocalizationGroup>> per_map(2);
        for (size_t i = 0; i < n; ++i) {
            per_map[i % 2].push_back({map::FrameId{static_cast<uint32_t>(i + 1)},
                                      1.0 - 0.25 * static_cast<double>(i) / static_cast<double>(n - 1)});
        }
        return per_map;
    };
    const size_t n = 4;

    // max_candidates == N: all N, by score.
    RelocalizationSelection selection = SelectRelocalizationCandidates(groups(n), 0.75, n);
    ASSERT_EQ(selection.candidates.size(), n);
    EXPECT_EQ(selection.num_before_cap, n);
    for (size_t i = 0; i < n; ++i) {
        EXPECT_EQ(selection.candidates[i].frame, map::FrameId{static_cast<uint32_t>(i + 1)});
    }
    EXPECT_DOUBLE_EQ(selection.candidates.back().score, 0.75);  // exactly at the cut: kept

    // N + 1 groups with max_candidates N: the lowest-scoring one is dropped.
    selection = SelectRelocalizationCandidates(groups(n + 1), 0.75, n);
    ASSERT_EQ(selection.candidates.size(), n);
    EXPECT_EQ(selection.num_before_cap, n + 1);
    EXPECT_EQ(selection.candidates.back().frame, map::FrameId{static_cast<uint32_t>(n)});

    // A cap of 1 keeps the best group only.
    selection = SelectRelocalizationCandidates(groups(n), 0.75, 1);
    ASSERT_EQ(selection.candidates.size(), 1u);
    EXPECT_EQ(selection.candidates[0].frame, map::FrameId{1});
    EXPECT_EQ(selection.num_before_cap, n);
}

TEST(RelocalizationCandidatesTest, EqualScoresKeepListOrder) {
    // Equal scores: the maps in list order, then each map's groups in order.
    const std::vector<std::vector<RelocalizationGroup>> per_map = {
        {{map::FrameId{5}, 0.5}, {map::FrameId{6}, 0.5}},
        {{map::FrameId{1}, 0.5}, {map::FrameId{2}, 0.5}},
    };

    const RelocalizationSelection selection = SelectRelocalizationCandidates(per_map, 0.75, 3);

    ASSERT_EQ(selection.candidates.size(), 3u);
    EXPECT_EQ(selection.candidates[0].frame, map::FrameId{5});
    EXPECT_EQ(selection.candidates[1].frame, map::FrameId{6});
    EXPECT_EQ(selection.candidates[2].frame, map::FrameId{1});
    EXPECT_EQ(selection.candidates[2].map_index, 1u);
    EXPECT_EQ(selection.num_before_cap, 4u);
}

// IN-04 of the Phase 3 review: the free functions enforce the documented "> 0" too.
TEST(RelocalizationCandidatesTest, ZeroMaxCandidatesThrows) {
    const std::vector<std::vector<RelocalizationGroup>> per_map = {{{map::FrameId{1}, 1.0}}};
    EXPECT_THROW(SelectRelocalizationCandidates(per_map, 0.75, 0), std::invalid_argument);
    EXPECT_EQ(SelectRelocalizationCandidates(per_map, 0.75, 1).candidates.size(), 1u);
}

TEST(TrackerOptionsTest, ZeroMaxCandidatesThrows) {
    TrackerOptions options;
    options.relocalization.max_candidates = 0;
    EXPECT_THROW(TTracker{options}, std::invalid_argument);
    options.relocalization.max_candidates = 1;
    EXPECT_NO_THROW(TTracker{options});
}

} // namespace
} // namespace voyahslam::tracking
