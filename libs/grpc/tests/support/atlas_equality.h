#ifndef VOYAHSLAM_REMOTE_TESTS_SUPPORT_ATLAS_EQUALITY_H
#define VOYAHSLAM_REMOTE_TESTS_SUPPORT_ATLAS_EQUALITY_H

// Test-only: exact equality of two Atlases (DESIGN "Late joining", D-06, D-18).
//
// Equal means: the same live map ids and active map; per map the same epoch,
// num_points() and Frame id set; per Frame the same pose, measurement, BoW
// data, parent, children, loop edges and observation set (compared sorted: the
// internal order is insertion order); the same alive point slots, each with
// equal position, normal, descriptor and Reference (keyframe, feature, level
// and distance, by bit pattern). Excluded: the contents of dead slots and the
// AtlasReplica's private absorption and removed-map history.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>
#include <utility>
#include <vector>
#include <voyahslam/tracking/atlas_replica.h>

#include "event_equality.h"

namespace voyahslam::remote_test {

using TestAtlas = tracking::AtlasReplica<TestExtractor>;
using TestMapReplica = tracking::MapReplica<TestExtractor>;

inline std::vector<std::pair<uint32_t, uint32_t>> SortedObservations(
    const tracking::ReplicaKeyFrame<TestExtractor>& keyframe) {
    std::vector<std::pair<uint32_t, uint32_t>> sorted;
    sorted.reserve(keyframe.observations.size());
    for (const auto& [feature, point] : keyframe.observations) sorted.emplace_back(feature, point.value);
    std::sort(sorted.begin(), sorted.end());
    return sorted;
}

inline void ExpectKeyFrameEqual(const tracking::ReplicaKeyFrame<TestExtractor>& actual,
                                const tracking::ReplicaKeyFrame<TestExtractor>& expected) {
    EXPECT_EQ(actual.id, expected.id);
    ExpectRigidEqual(actual.T_cw, expected.T_cw, "T_cw");
    ASSERT_TRUE(actual.shared_measurement);
    ASSERT_TRUE(expected.shared_measurement);
    ExpectMeasurementEqual(*actual.shared_measurement, *expected.shared_measurement);
    EXPECT_EQ(SortedObservations(actual), SortedObservations(expected));
    ASSERT_EQ(actual.bow.entries.size(), expected.bow.entries.size());
    for (size_t i = 0; i < expected.bow.entries.size(); ++i) {
        EXPECT_EQ(actual.bow.entries[i].first, expected.bow.entries[i].first);
        ExpectBitEqual(actual.bow.entries[i].second, expected.bow.entries[i].second, "bow weight");
    }
    EXPECT_EQ(actual.features.nodes, expected.features.nodes);
    EXPECT_EQ(actual.features.offsets, expected.features.offsets);
    EXPECT_EQ(actual.features.features, expected.features.features);
    EXPECT_EQ(actual.parent, expected.parent);
    EXPECT_EQ(actual.children, expected.children);
    EXPECT_EQ(actual.loop_edges, expected.loop_edges);
}

inline void ExpectMapReplicaEqual(const TestMapReplica& actual, const TestMapReplica& expected) {
    EXPECT_EQ(actual.map_id(), expected.map_id());
    EXPECT_EQ(actual.map_epoch(), expected.map_epoch());
    ASSERT_EQ(actual.num_points(), expected.num_points());
    ASSERT_EQ(actual.keyframe_ids(), expected.keyframe_ids());
    for (const map::FrameId id : expected.keyframe_ids()) {
        SCOPED_TRACE("frame " + std::to_string(id.value));
        ExpectKeyFrameEqual(*actual.keyframe(id), *expected.keyframe(id));
    }
    for (uint32_t index = 0; index < expected.num_points(); ++index) {
        const map::MapPointId point{index};
        SCOPED_TRACE("point " + std::to_string(index));
        ASSERT_EQ(actual.IsAlive(point), expected.IsAlive(point));
        if (!expected.IsAlive(point)) continue;  // a dead slot's contents are not compared
        ExpectMatrixBitEqual(actual.Position(point), expected.Position(point), "position");
        ExpectMatrixBitEqual(actual.Normal(point), expected.Normal(point), "normal");
        const auto actual_descriptor = actual.Descriptor(point);
        const auto expected_descriptor = expected.Descriptor(point);
        EXPECT_EQ(0, std::memcmp(actual_descriptor.data(), expected_descriptor.data(),
                                 static_cast<size_t>(expected_descriptor.size())))
            << "descriptor";
        const auto& actual_reference = actual.Reference(point);
        const auto& expected_reference = expected.Reference(point);
        ASSERT_EQ(actual_reference.has_value(), expected_reference.has_value());
        if (!expected_reference) continue;
        EXPECT_EQ(actual_reference->keyframe, expected_reference->keyframe);
        EXPECT_EQ(actual_reference->feature, expected_reference->feature);
        EXPECT_EQ(actual_reference->level, expected_reference->level);
        // The distance is compared too (D-18): the rebuilt Atlas holds the value
        // the source holds, to the last bit.
        ExpectBitEqual(actual_reference->distance, expected_reference->distance,
                       "reference distance");
    }
}

inline void ExpectAtlasEqual(const TestAtlas& actual, const TestAtlas& expected) {
    ASSERT_EQ(actual.map_ids(), expected.map_ids());
    EXPECT_EQ(actual.active_map(), expected.active_map());
    for (const map::MapId id : expected.map_ids()) {
        SCOPED_TRACE("map " + std::to_string(id.value));
        ASSERT_NE(actual.map(id), nullptr);
        ExpectMapReplicaEqual(*actual.map(id), *expected.map(id));
    }
}

}  // namespace voyahslam::remote_test

#endif  // VOYAHSLAM_REMOTE_TESTS_SUPPORT_ATLAS_EQUALITY_H
