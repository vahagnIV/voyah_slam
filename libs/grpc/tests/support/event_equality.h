#ifndef VOYAHSLAM_REMOTE_TESTS_SUPPORT_EVENT_EQUALITY_H
#define VOYAHSLAM_REMOTE_TESTS_SUPPORT_EVENT_EQUALITY_H

// Test-only: field-by-field equality of events and measurements. Doubles compare
// by bit pattern (so -0.0, denormals and NaN payloads count); the one exception
// is a tolerance for the points a measurement derives from its distortion model.

#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <variant>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/features/measurement.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/geometry/distortion_models/brown_conrady_distortion_model.h>
#include <voyahslam/geometry/distortion_models/dummy_distortion_model.h>
#include <voyahslam/geometry/distortion_models/kannala_brandt_distortion_model.h>

namespace voyahslam::remote_test {

using TestExtractor = features::OrbFeatureExtractor;
using TestMono = features::TMonocularMeasurement<TestExtractor>;
using TestBino = features::TBinocularMeasurement<TestExtractor>;
using TestMeasurement = features::TMeasurement<TestExtractor>;
using TestTransaction = events::MapTransaction<TestExtractor>;

inline void ExpectBitEqual(double actual, double expected, const char* what = "") {
    EXPECT_EQ(std::bit_cast<uint64_t>(actual), std::bit_cast<uint64_t>(expected))
        << what << ": " << actual << " vs " << expected;
}

// Equal sizes and equal elements; doubles by bit pattern, within `tolerance` if
// it is not zero.
template <typename TA, typename TB>
void ExpectMatrixBitEqual(const Eigen::MatrixBase<TA>& actual, const Eigen::MatrixBase<TB>& expected,
                          const char* what = "", double tolerance = 0.0) {
    ASSERT_EQ(actual.rows(), expected.rows()) << what;
    ASSERT_EQ(actual.cols(), expected.cols()) << what;
    for (Eigen::Index col = 0; col < actual.cols(); ++col) {
        for (Eigen::Index row = 0; row < actual.rows(); ++row) {
            const auto a = actual(row, col);
            const auto b = expected(row, col);
            if constexpr (std::is_floating_point_v<std::decay_t<decltype(a)>>) {
                if (tolerance > 0.0) {
                    EXPECT_NEAR(a, b, tolerance) << what << " (" << row << "," << col << ")";
                } else {
                    EXPECT_EQ(std::bit_cast<uint64_t>(static_cast<double>(a)),
                              std::bit_cast<uint64_t>(static_cast<double>(b)))
                        << what << " (" << row << "," << col << "): " << a << " vs " << b;
                }
            } else {
                EXPECT_EQ(a, b) << what << " (" << row << "," << col << ")";
            }
        }
    }
}

inline void ExpectRigidEqual(const geometry::RigidTransformation& actual,
                             const geometry::RigidTransformation& expected, const char* what = "") {
    ExpectMatrixBitEqual(actual.rotation(), expected.rotation(), what);
    ExpectMatrixBitEqual(actual.translation(), expected.translation(), what);
}

inline void ExpectModelEqual(const geometry::distortion_models::DistortionModel* actual,
                             const geometry::distortion_models::DistortionModel* expected) {
    using namespace geometry::distortion_models;
    if (expected == nullptr) {
        EXPECT_EQ(actual, nullptr);
        return;
    }
    ASSERT_NE(actual, nullptr);
    if (const auto* e = dynamic_cast<const BrownConradyDistortionModel*>(expected)) {
        const auto* a = dynamic_cast<const BrownConradyDistortionModel*>(actual);
        ASSERT_NE(a, nullptr) << "expected a Brown-Conrady model";
        for (size_t i = 0; i < e->GetCoefficients().size(); ++i) {
            ExpectBitEqual(a->GetCoefficients()[i], e->GetCoefficients()[i], "brown-conrady");
        }
    } else if (const auto* e = dynamic_cast<const KannalaBrandtDistortionModel*>(expected)) {
        const auto* a = dynamic_cast<const KannalaBrandtDistortionModel*>(actual);
        ASSERT_NE(a, nullptr) << "expected a Kannala-Brandt model";
        ASSERT_EQ(a->GetCoefficients().size(), e->GetCoefficients().size());
        for (size_t i = 0; i < e->GetCoefficients().size(); ++i) {
            ExpectBitEqual(a->GetCoefficients()[i], e->GetCoefficients()[i], "kannala-brandt");
        }
    } else {
        EXPECT_NE(dynamic_cast<const DummyDistortionModel*>(actual), nullptr)
            << "expected a Dummy model";
    }
}

// The features of one image. `normalized_tolerance` applies to the points the
// measurement derives (undistorted pixels, normalized rays); the raw keypoints
// and everything else stay bit-exact.
inline void ExpectMonocularEqual(const TestMono& actual, const TestMono& expected,
                                 double normalized_tolerance = 0.0) {
    ExpectMatrixBitEqual(actual.distorted_points(), expected.distorted_points(), "distorted_points");
    ExpectMatrixBitEqual(actual.points(), expected.points(), "points", normalized_tolerance);
    ExpectMatrixBitEqual(actual.normalized_points(), expected.normalized_points(), "normalized_points",
                         normalized_tolerance);
    ExpectMatrixBitEqual(actual.strengths(), expected.strengths(), "strengths");
    ExpectMatrixBitEqual(actual.angles(), expected.angles(), "angles");
    ASSERT_EQ(actual.descriptors().cols(), expected.descriptors().cols());
    EXPECT_EQ(0, std::memcmp(actual.descriptors().data(), expected.descriptors().data(),
                             static_cast<size_t>(expected.descriptors().size())))
        << "descriptors";
    ExpectMatrixBitEqual(actual.levels(), expected.levels(), "levels");
    ExpectMatrixBitEqual(actual.K(), expected.K(), "K");
    ExpectBitEqual(actual.timestamp(), expected.timestamp(), "timestamp");
    ExpectModelEqual(actual.camera().distortion.get(), expected.camera().distortion.get());
}

inline void ExpectMeasurementEqual(const TestMeasurement& actual, const TestMeasurement& expected,
                                   double normalized_tolerance = 0.0) {
    ASSERT_EQ(actual.index(), expected.index());
    if (const auto* e = std::get_if<TestMono>(&expected)) {
        ExpectMonocularEqual(std::get<TestMono>(actual), *e, normalized_tolerance);
        return;
    }
    const auto& a = std::get<TestBino>(actual);
    const auto& e = std::get<TestBino>(expected);
    ExpectMonocularEqual(a.left(), e.left(), normalized_tolerance);
    ExpectMonocularEqual(a.right(), e.right(), normalized_tolerance);
    ExpectMatrixBitEqual(a.rig().K_left, e.rig().K_left, "rig.K_left");
    ExpectMatrixBitEqual(a.rig().K_right, e.rig().K_right, "rig.K_right");
    ExpectRigidEqual(a.rig().T_rl, e.rig().T_rl, "rig.T_rl");
    ExpectBitEqual(a.rig().baseline, e.rig().baseline, "rig.baseline");
    ExpectModelEqual(a.rig().distortion_left.get(), e.rig().distortion_left.get());
    ExpectModelEqual(a.rig().distortion_right.get(), e.rig().distortion_right.get());
    EXPECT_EQ(a.stereo_matched(), e.stereo_matched());
    ExpectMatrixBitEqual(a.depths(), e.depths(), "depths");
    ExpectMatrixBitEqual(a.right_indices(), e.right_indices(), "right_indices");
}

template <typename TBuffer>
void ExpectColumnsEqual(const TBuffer& actual, const TBuffer& expected, const char* what) {
    ExpectMatrixBitEqual(actual.matrix(), expected.matrix(), what);
}

inline void ExpectNewFrameEqual(const events::NewFrame<TestExtractor>& actual,
                                const events::NewFrame<TestExtractor>& expected) {
    EXPECT_EQ(actual.id, expected.id);
    ExpectRigidEqual(actual.T_cw, expected.T_cw, "T_cw");
    ASSERT_TRUE(actual.measurement);
    ASSERT_TRUE(expected.measurement);
    ExpectMeasurementEqual(*actual.measurement, *expected.measurement);
    EXPECT_EQ(actual.observed_features, expected.observed_features);
    EXPECT_EQ(actual.observed_points, expected.observed_points);
    ASSERT_EQ(actual.bow.entries.size(), expected.bow.entries.size());
    for (size_t i = 0; i < expected.bow.entries.size(); ++i) {
        EXPECT_EQ(actual.bow.entries[i].first, expected.bow.entries[i].first);
        ExpectBitEqual(actual.bow.entries[i].second, expected.bow.entries[i].second, "bow weight");
    }
    EXPECT_EQ(actual.features.nodes, expected.features.nodes);
    EXPECT_EQ(actual.features.offsets, expected.features.offsets);
    EXPECT_EQ(actual.features.features, expected.features.features);
    EXPECT_EQ(actual.parent, expected.parent);
}

inline void ExpectTransactionEqual(const TestTransaction& actual, const TestTransaction& expected) {
    EXPECT_EQ(actual.new_map, expected.new_map);
    EXPECT_EQ(actual.start_frame, expected.start_frame);
    ASSERT_EQ(actual.added_frames.size(), expected.added_frames.size());
    for (size_t i = 0; i < expected.added_frames.size(); ++i) {
        ExpectNewFrameEqual(actual.added_frames[i], expected.added_frames[i]);
    }
    EXPECT_EQ(actual.new_points_start_id, expected.new_points_start_id);
    ExpectColumnsEqual(actual.new_positions, expected.new_positions, "new_positions");
    ExpectColumnsEqual(actual.new_normals, expected.new_normals, "new_normals");
    ExpectColumnsEqual(actual.new_distances, expected.new_distances, "new_distances");
    ExpectColumnsEqual(actual.new_descriptors, expected.new_descriptors, "new_descriptors");
    ASSERT_EQ(actual.added_observations.size(), expected.added_observations.size());
    for (size_t i = 0; i < expected.added_observations.size(); ++i) {
        const auto& a = actual.added_observations[i];
        const auto& e = expected.added_observations[i];
        EXPECT_EQ(a.frame, e.frame);
        EXPECT_EQ(a.feature, e.feature);
        EXPECT_EQ(a.point, e.point);
        ExpectBitEqual(a.depth, e.depth, "observation depth");
        EXPECT_EQ(a.right_index, e.right_index);
    }
    EXPECT_EQ(actual.updated_ids, expected.updated_ids);
    ExpectColumnsEqual(actual.updated_positions, expected.updated_positions, "updated_positions");
    ExpectColumnsEqual(actual.updated_normals, expected.updated_normals, "updated_normals");
    ExpectColumnsEqual(actual.updated_distances, expected.updated_distances, "updated_distances");
    ExpectColumnsEqual(actual.updated_descriptors, expected.updated_descriptors,
                       "updated_descriptors");
    ASSERT_EQ(actual.removed_observations.size(), expected.removed_observations.size());
    for (size_t i = 0; i < expected.removed_observations.size(); ++i) {
        EXPECT_EQ(actual.removed_observations[i].frame, expected.removed_observations[i].frame);
        EXPECT_EQ(actual.removed_observations[i].point, expected.removed_observations[i].point);
    }
    ASSERT_EQ(actual.replaced_points.size(), expected.replaced_points.size());
    for (size_t i = 0; i < expected.replaced_points.size(); ++i) {
        EXPECT_EQ(actual.replaced_points[i].loser, expected.replaced_points[i].loser);
        EXPECT_EQ(actual.replaced_points[i].winner, expected.replaced_points[i].winner);
    }
    EXPECT_EQ(actual.removed_points, expected.removed_points);
    ASSERT_EQ(actual.updated_poses.size(), expected.updated_poses.size());
    for (size_t i = 0; i < expected.updated_poses.size(); ++i) {
        EXPECT_EQ(actual.updated_poses[i].first, expected.updated_poses[i].first);
        ExpectRigidEqual(actual.updated_poses[i].second, expected.updated_poses[i].second,
                         "updated pose");
    }
    EXPECT_EQ(actual.removed_frames, expected.removed_frames);
    EXPECT_EQ(actual.parent_changes, expected.parent_changes);
    EXPECT_EQ(actual.added_loop_edges, expected.added_loop_edges);
    EXPECT_EQ(actual.map_epoch, expected.map_epoch);
    EXPECT_EQ(actual.active_map, expected.active_map);
    EXPECT_EQ(actual.removed_maps, expected.removed_maps);
    EXPECT_EQ(actual.absorbed_map, expected.absorbed_map);
}

// The two events must be of the same type with every field equal. A type
// without a comparator fails the test, so a new event type cannot pass unchecked.
inline void ExpectEventEqual(const events::Event& actual, const events::Event& expected,
                             double normalized_tolerance = 0.0) {
    ASSERT_EQ(actual.type, expected.type);
    EXPECT_EQ(actual.map_id, expected.map_id);
    EXPECT_EQ(actual.priority, expected.priority);
    switch (expected.type) {
        case events::EventType::MapTransaction:
            ExpectTransactionEqual(static_cast<const TestTransaction&>(actual),
                                   static_cast<const TestTransaction&>(expected));
            return;
        case events::EventType::TrackingLost: {
            const auto& a = static_cast<const events::TrackingLost&>(actual);
            const auto& e = static_cast<const events::TrackingLost&>(expected);
            ExpectBitEqual(a.timestamp, e.timestamp, "timestamp");
            EXPECT_EQ(a.final, e.final);
            return;
        }
        case events::EventType::LoopDetected:
        case events::EventType::FrameTracked:
        case events::EventType::InitializationMeasurement:
        case events::EventType::GlobalBAFinished:
        case events::EventType::LoopRejected:
        case events::EventType::LoopCandidates:
        case events::EventType::RelocalizedInMap:
            break;
    }
    (void)normalized_tolerance;
    ADD_FAILURE() << "no comparator for event type " << static_cast<int>(expected.type);
}

}  // namespace voyahslam::remote_test

#endif  // VOYAHSLAM_REMOTE_TESTS_SUPPORT_EVENT_EQUALITY_H
