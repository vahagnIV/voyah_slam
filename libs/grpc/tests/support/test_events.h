#ifndef VOYAHSLAM_REMOTE_TESTS_SUPPORT_TEST_EVENTS_H
#define VOYAHSLAM_REMOTE_TESTS_SUPPORT_TEST_EVENTS_H

// Test-only builders of events and measurements filled with distinct, non-default
// values, so a swapped or dropped field fails a round trip.

#include <cstdint>
#include <memory>
#include <utility>
#include <vector>
#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/events/global_ba_finished.h>
#include <voyahslam/events/initialization_measurement.h>
#include <voyahslam/events/loop_candidates.h>
#include <voyahslam/events/loop_detected.h>
#include <voyahslam/events/loop_rejected.h>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/events/relocalized_in_map.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/features/measurement.h>
#include <voyahslam/geometry/distortion_models/brown_conrady_distortion_model.h>
#include <voyahslam/geometry/distortion_models/dummy_distortion_model.h>
#include <voyahslam/geometry/distortion_models/kannala_brandt_distortion_model.h>

#include <support/test_measurements.h>

#include "event_equality.h"

namespace voyahslam::remote_test {

inline geometry::RigidTransformation MakePose(double angle, const geometry::TVector3DF& translation) {
    const geometry::TMatrix33F rotation =
        Eigen::AngleAxisd(angle, geometry::TVector3DF(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
    return geometry::RigidTransformation(rotation, translation);
}

inline geometry::distortion_models::TDistortionModelPtr MakeBrownConrady() {
    return std::make_shared<const geometry::distortion_models::BrownConradyDistortionModel>(
        0.1, -0.05, 0.001, -0.002, 0.01);
}

// A Kannala-Brandt model with its lookup table, as a calibrated camera has it.
inline geometry::distortion_models::TDistortionModelPtr MakeKannalaBrandtWithLookup() {
    auto model = std::make_shared<geometry::distortion_models::KannalaBrandtDistortionModel>(
        std::vector<precision_t>{0.05, -0.01, 0.002, -0.0005});
    geometry::TMatrix33F K = test::TestIntrinsics();
    model->PrecomputeInitialGuessLookup(K, 640, 480);
    return model;
}

inline TestMono MakeMono(size_t num_features, double timestamp,
                         geometry::distortion_models::TDistortionModelPtr model = nullptr) {
    return TestMono(test::MakeImageFeatures(num_features), test::TestIntrinsics(), std::move(model),
                    timestamp);
}

inline std::shared_ptr<TestTransaction> MakeTestMapTransaction() {
    auto t = std::make_shared<TestTransaction>();
    t->map_id = map::MapId{3};
    t->priority = true;
    t->new_map = true;
    t->start_frame = map::FrameId{10};

    events::NewFrame<TestExtractor>& first = t->added_frames.emplace_back();
    first.id = map::FrameId{10};
    first.T_cw = MakePose(0.3, geometry::TVector3DF(1.5, -2.5, 0.75));
    first.measurement = test::Share<TestExtractor>(MakeMono(50, 12.5, MakeBrownConrady()));
    first.observed_features = {4, 2, 9, 7};
    first.observed_points = {map::MapPointId{3}, map::MapPointId{1}, map::MapPointId{0},
                             map::MapPointId{2}};
    first.bow.entries = {{5, 0.5}, {17, 0.25}, {99, 0.25}};
    first.features.nodes = {2, 5, 9};
    first.features.offsets = {0, 2, 3, 5};
    first.features.features = {1, 6, 8, 11, 20};

    events::NewFrame<TestExtractor>& second = t->added_frames.emplace_back();
    second.id = map::FrameId{11};
    second.T_cw = MakePose(-0.2, geometry::TVector3DF(-0.5, 0.25, 4.0));
    second.measurement = test::Share<TestExtractor>(MakeMono(5, 13.5));
    second.parent = map::FrameId{10};

    t->new_points_start_id = map::MapPointId{0};
    t->ResizeNewPoints(4);
    t->new_positions.matrix().setRandom();
    t->new_normals.matrix().setRandom();
    t->new_distances.matrix() << 1.5, 2.5, 3.5, 0.0;
    t->new_descriptors.matrix().setRandom();

    for (uint32_t i = 0; i < 6; ++i) {
        events::TransactionObservation observation;
        observation.frame = map::FrameId{10 + i % 2};
        observation.feature = 3 * i + 1;
        observation.point = map::MapPointId{(i * 5) % 4};
        if (i == 1 || i == 4) {
            observation.depth = 2.75 + i;
            observation.right_index = static_cast<int16_t>(7 + i);
        }
        t->added_observations.push_back(observation);
    }

    t->ResizeUpdatedPoints(2);
    t->updated_ids = {map::MapPointId{2}, map::MapPointId{0}};
    t->updated_positions.matrix().setRandom();
    t->updated_normals.matrix().setRandom();
    t->updated_distances.matrix() << 4.25, 5.5;
    t->updated_descriptors.matrix().setRandom();

    t->removed_observations = {{map::FrameId{10}, map::MapPointId{3}}};
    t->replaced_points = {{map::MapPointId{3}, map::MapPointId{1}}};
    t->removed_points = {map::MapPointId{3}};
    t->updated_poses = {{map::FrameId{9}, MakePose(0.7, geometry::TVector3DF(0.1, 0.2, 0.3))}};
    t->removed_frames = {map::FrameId{7}};
    t->parent_changes = {{map::FrameId{10}, map::FrameId{9}}, {map::FrameId{11}, map::FrameId{10}}};
    t->added_loop_edges = {{map::FrameId{11}, map::FrameId{4}}, {map::FrameId{10}, map::FrameId{2}}};
    t->map_epoch = 7;
    t->active_map = map::MapId{3};
    t->removed_maps = {map::MapId{1}};
    t->absorbed_map = map::MapId{2};
    return t;
}

// A measurement without features.
inline TestMono MakeEmptyMono(double timestamp) {
    using TFeatures = test::TestImageFeatures;
    TFeatures features(geometry::TPoints2DF::Zero(2, 0), geometry::TRowVectorF::Zero(0),
                       geometry::TRowVectorF::Zero(0),
                       TFeatures::TDescriptors::Zero(TestExtractor::DescriptorSize, 0),
                       features::TLevels(0));
    return TestMono(std::move(features), test::TestIntrinsics(), nullptr, timestamp);
}

// A stereo pair; with `matched` every third left feature has no right partner.
inline TestBino MakeBinocularMeasurement(
    size_t num_features, double timestamp, bool matched,
    geometry::distortion_models::TDistortionModelPtr left_model = nullptr,
    geometry::distortion_models::TDistortionModelPtr right_model = nullptr) {
    features::StereoRig rig;
    rig.K_left = test::TestIntrinsics();
    rig.K_right = test::TestIntrinsics();
    rig.K_right(0, 0) = 505.5;
    rig.K_right(1, 2) = 241.25;
    rig.T_rl = MakePose(0.01, geometry::TVector3DF(-0.12, 0.001, 0.002));
    rig.baseline = 0.12000125;
    rig.distortion_left = std::move(left_model);
    rig.distortion_right = std::move(right_model);
    TestBino measurement(test::MakeImageFeatures(num_features), test::MakeImageFeatures(num_features),
                         rig, timestamp);
    if (matched) {
        const Eigen::Index n = measurement.left().points().cols();
        features::StereoMatches matches;
        matches.right_indices = Eigen::VectorXi::Constant(n, -1);
        matches.depths = geometry::TRowVectorF::Constant(n, -1.0);
        for (Eigen::Index i = 0; i < n; ++i) {
            if (i % 3 == 0) continue;
            matches.right_indices(i) = static_cast<int>(n - 1 - i);
            matches.depths(i) = 1.0 + 0.25 * static_cast<double>(i);
            ++matches.num_matches;
        }
        measurement.SetStereoMatches(std::move(matches));
    }
    return measurement;
}

inline std::shared_ptr<events::TrackingLost> MakeTestTrackingLost() {
    auto lost = std::make_shared<events::TrackingLost>();
    lost->map_id = map::MapId{9};
    lost->priority = true;
    lost->timestamp = 33.0625;
    lost->final = false;
    return lost;
}

inline std::shared_ptr<TestFrameTracked> MakeTestFrameTracked() {
    auto tracked = std::make_shared<TestFrameTracked>();
    tracked->map_id = map::MapId{4};
    tracked->priority = true;
    tracked->timestamp = 21.125;
    tracked->pose = MakePose(-0.4, geometry::TVector3DF(0.5, 1.5, -2.5));
    tracked->measurement = test::Share<TestExtractor>(
        MakeBinocularMeasurement(40, 21.125, true, MakeBrownConrady(), MakeBrownConrady()));
    tracked->observed_features = {5, 3, 8, 13};
    tracked->observed_points = {map::MapPointId{40}, map::MapPointId{12}, map::MapPointId{99},
                                map::MapPointId{7}};
    tracked->visible_points = {map::MapPointId{99}, map::MapPointId{7}, map::MapPointId{41},
                               map::MapPointId{40}, map::MapPointId{12}};
    tracked->reference_frame_id = map::FrameId{12};
    tracked->local_frames = {map::FrameId{12}, map::FrameId{9}, map::FrameId{4}};
    tracked->stage = events::TrackingStage::Relocalization;
    tracked->num_matches = 31;
    tracked->num_inliers = 27;
    tracked->urgent = true;
    tracked->map_epoch = 3;
    return tracked;
}

inline std::shared_ptr<TestInitialization> MakeTestInitialization(bool binocular) {
    auto init = std::make_shared<TestInitialization>();
    init->map_id = map::MapId{binocular ? 6u : 5u};
    init->priority = binocular;
    if (binocular) {
        init->measurement = MakeBinocularMeasurement(30, 4.5, true, nullptr, MakeBrownConrady());
    } else {
        init->measurement = MakeMono(30, 3.5, MakeBrownConrady());
    }
    return init;
}

inline std::shared_ptr<events::GlobalBAFinished> MakeTestGlobalBA() {
    auto ba = std::make_shared<events::GlobalBAFinished>();
    ba->map_id = map::MapId{5};
    ba->map_epoch = 9;
    ba->frame_poses = {{map::FrameId{3}, MakePose(0.1, geometry::TVector3DF(1, 2, 3))},
                       {map::FrameId{1}, MakePose(-0.2, geometry::TVector3DF(-1, 0.5, 8))},
                       {map::FrameId{2}, MakePose(0.9, geometry::TVector3DF(0, 0, -7.25))}};
    ba->point_positions = {{map::MapPointId{70}, geometry::TPoint3DF(1.5, -2.5, 3.5)},
                           {map::MapPointId{5}, geometry::TPoint3DF(0.25, 0.125, 100.0)},
                           {map::MapPointId{6}, geometry::TPoint3DF(-9.0, 8.0, -7.0)}};
    return ba;
}

inline std::shared_ptr<events::LoopDetected> MakeTestLoopDetected() {
    auto loop = std::make_shared<events::LoopDetected>();
    loop->map_id = map::MapId{2};
    loop->priority = true;
    loop->query_map_id = map::MapId{2};
    loop->match_map_id = map::MapId{4};
    loop->query_frame = map::FrameId{100};
    loop->match_frame = map::FrameId{7};
    loop->S_query_match.scale = 1.0000001;
    loop->S_query_match.R = MakePose(0.6, geometry::TVector3DF::Zero()).rotation();
    loop->S_query_match.t = geometry::TVector3DF(0.75, -1.25, 2.0);
    loop->matched_points = {{map::MapPointId{9}, map::MapPointId{200}},
                            {map::MapPointId{3}, map::MapPointId{150}},
                            {map::MapPointId{11}, map::MapPointId{1}}};
    return loop;
}

inline std::shared_ptr<events::LoopRejected> MakeTestLoopRejected(events::LoopKind kind,
                                                                  events::LoopRejectionReason reason) {
    auto rejected = std::make_shared<events::LoopRejected>();
    rejected->map_id = map::MapId{3};
    rejected->query_map_id = map::MapId{3};
    rejected->match_map_id = map::MapId{kind == events::LoopKind::Merge ? 5u : 3u};
    rejected->query_frame = map::FrameId{58};
    rejected->match_frame = map::FrameId{13};
    rejected->query_timestamp = 58.5;
    rejected->match_timestamp = 13.25;
    rejected->kind = kind;
    rejected->reason = reason;
    rejected->outlier_share = 0.375;
    rejected->outlier_share_before = 0.0625;
    rejected->max_outlier_share = 0.25;
    rejected->num_observations = 812;
    rejected->evaluated = reason != events::LoopRejectionReason::EvaluationFailed;
    return rejected;
}

// Three records: a candidate (loop, drift measured), a covisible confirmation
// (merge, no drift) and a refinement (loop, drift). The gates run through the
// enumeration, starting at `gate`, so a loop over every gate meets each value on
// each site.
inline std::shared_ptr<events::LoopCandidates> MakeTestLoopCandidates(events::LoopGate gate) {
    auto candidates = std::make_shared<events::LoopCandidates>();
    candidates->map_id = map::MapId{3};
    candidates->query_map_id = map::MapId{3};
    candidates->query_frame = map::FrameId{58};
    candidates->query_timestamp = 58.5;
    const int num_gates = static_cast<int>(events::LoopGate::Normals) + 1;
    const events::LoopCandidateSite sites[] = {events::LoopCandidateSite::Candidate,
                                               events::LoopCandidateSite::CovisibleConfirmation,
                                               events::LoopCandidateSite::Refinement};
    for (int i = 0; i < 3; ++i) {
        events::LoopCandidateRecord record;
        record.match_map_id = map::MapId{i == 1 ? 8u : 3u};
        record.match_frame = map::FrameId{13u + 7u * static_cast<uint32_t>(i)};
        record.match_timestamp = 13.25 + i;
        record.confirming_frame = map::FrameId{58u - static_cast<uint32_t>(i)};
        record.kind = i == 1 ? events::LoopKind::Merge : events::LoopKind::Loop;
        record.site = sites[i];
        record.rejected_by = static_cast<events::LoopGate>((static_cast<int>(gate) + i) % num_gates);
        record.bow_matches = 100 + i;
        record.ransac_inliers = 50 + i;
        record.coarse_projection = 40 + i;
        record.optimized_inliers = 30 + i;
        record.projection_matches = 20 + i;
        record.normal_pairs = 15 + i;
        record.normal_disagreement = 0.125 * (i + 1);
        record.has_drift = i != 1;
        if (record.has_drift) {
            record.rotation_rad = 0.015625 * (i + 1);
            record.translation = 1.25 + i;
            record.log_scale = -0.0078125 * (i + 1);
            record.map_distance = 10.5 + i;
            record.claimed_distance = 11.5 + i;
            record.path_length = 40.25 + i;
            record.median_spacing = 0.5 + 0.125 * i;
            record.path_frames = 80 + static_cast<uint32_t>(i);
        }
        record.sim3_scale = i == 1 ? 1.0 : 0.96875;
        candidates->records.push_back(record);
    }
    return candidates;
}

inline std::shared_ptr<events::RelocalizedInMap> MakeTestRelocalizedInMap() {
    auto relocalized = std::make_shared<events::RelocalizedInMap>();
    relocalized->map_id = map::MapId{7};
    relocalized->priority = true;
    relocalized->target_map = map::MapId{2};
    relocalized->frame = map::FrameId{321};
    relocalized->timestamp = 77.75;
    relocalized->num_inliers = 64;
    return relocalized;
}

}  // namespace voyahslam::remote_test

#endif  // VOYAHSLAM_REMOTE_TESTS_SUPPORT_TEST_EVENTS_H
