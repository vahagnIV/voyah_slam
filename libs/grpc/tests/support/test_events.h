#ifndef VOYAHSLAM_REMOTE_TESTS_SUPPORT_TEST_EVENTS_H
#define VOYAHSLAM_REMOTE_TESTS_SUPPORT_TEST_EVENTS_H

// Test-only builders of events and measurements filled with distinct, non-default
// values, so a swapped or dropped field fails a round trip.

#include <cstdint>
#include <memory>
#include <utility>
#include <voyahslam/events/map_transaction.h>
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

}  // namespace voyahslam::remote_test

#endif  // VOYAHSLAM_REMOTE_TESTS_SUPPORT_TEST_EVENTS_H
