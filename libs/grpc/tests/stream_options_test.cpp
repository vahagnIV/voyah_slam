// StreamOptionsTest: the public per-client options (D-07, D-08, D-08a, D-19).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <span>
#include <vector>
#include <voyahslam/remote/stream_options.h>

using namespace voyahslam;
using events::EventType;
using remote::SourceGroup;
using remote::StreamOptions;

namespace {

constexpr std::array kAllTypes{
    EventType::MapTransaction,   EventType::LoopDetected,     EventType::FrameTracked,
    EventType::InitializationMeasurement, EventType::GlobalBAFinished, EventType::LoopRejected,
    EventType::LoopCandidates,   EventType::RelocalizedInMap, EventType::TrackingLost};

constexpr std::array kAllGroups{SourceGroup::Tracking, SourceGroup::Mapping, SourceGroup::LoopClosing,
                                SourceGroup::GlobalBA};

bool Contains(std::span<const EventType> types, EventType type) {
    return std::ranges::find(types, type) != types.end();
}

}  // namespace

// A client that sends no options gets everything.
TEST(StreamOptionsTest, DefaultIsEverything) {
    EXPECT_EQ(StreamOptions::Everything(), StreamOptions{});
    const StreamOptions options = StreamOptions::Everything();
    for (const EventType type : kAllTypes) EXPECT_TRUE(options.Selects(type));
    EXPECT_TRUE(options.WantsSnapshot());
    EXPECT_FALSE(options.omit_measurements);
    EXPECT_FALSE(options.omit_descriptors);
    EXPECT_FALSE(options.omit_bow);
    EXPECT_FALSE(options.omit_observations);
    EXPECT_FALSE(options.omit_snapshot);
}

// The four groups cover the nine types exactly once (the build also checks it).
TEST(StreamOptionsTest, GroupsPartitionEventTypes) {
    for (const EventType type : kAllTypes) {
        int groups_with_type = 0;
        for (const SourceGroup group : kAllGroups) {
            if (Contains(remote::TypesOf(group), type)) ++groups_with_type;
        }
        EXPECT_EQ(groups_with_type, 1) << static_cast<int>(type);
    }
    size_t total = 0;
    for (const SourceGroup group : kAllGroups) {
        EXPECT_FALSE(remote::TypesOf(group).empty());
        total += remote::TypesOf(group).size();
    }
    EXPECT_EQ(total, kAllTypes.size());
    EXPECT_EQ(remote::TypesOf(SourceGroup::Mapping).size(), 1u);
    EXPECT_TRUE(Contains(remote::TypesOf(SourceGroup::Tracking), EventType::RelocalizedInMap));
    EXPECT_TRUE(Contains(remote::TypesOf(SourceGroup::GlobalBA), EventType::GlobalBAFinished));
}

// D-19: a rejected loop is a loop-closing event, and selectable on its own.
TEST(StreamOptionsTest, LoopRejectedIsLoopClosing) {
    EXPECT_TRUE(Contains(remote::TypesOf(SourceGroup::LoopClosing), EventType::LoopRejected));
    StreamOptions only_rejected;
    only_rejected.types = {EventType::LoopRejected};
    for (const EventType type : kAllTypes) {
        EXPECT_EQ(only_rejected.Selects(type), type == EventType::LoopRejected);
    }
    StreamOptions loops;
    loops.groups = {SourceGroup::LoopClosing};
    EXPECT_TRUE(loops.Selects(EventType::LoopRejected));
    EXPECT_TRUE(loops.Selects(EventType::LoopDetected));
    EXPECT_TRUE(loops.Selects(EventType::LoopCandidates));
    EXPECT_FALSE(loops.Selects(EventType::GlobalBAFinished));
}

TEST(StreamOptionsTest, TypesAndGroupsUnion) {
    StreamOptions options;
    options.types = {EventType::LoopDetected};
    options.groups = {SourceGroup::GlobalBA};
    for (const EventType type : kAllTypes) {
        EXPECT_EQ(options.Selects(type),
                  type == EventType::LoopDetected || type == EventType::GlobalBAFinished)
            << static_cast<int>(type);
    }
    // Normalization expands, sorts and drops duplicates; groups are gone.
    options.types = {EventType::TrackingLost, EventType::LoopDetected, EventType::LoopDetected};
    const StreamOptions normalized = options.Normalized();
    EXPECT_TRUE(normalized.groups.empty());
    EXPECT_EQ(normalized.types,
              (std::vector<EventType>{EventType::LoopDetected, EventType::GlobalBAFinished,
                                      EventType::TrackingLost}));
}

TEST(StreamOptionsTest, MapAndPosesSelectsMappingAndTracking) {
    const StreamOptions light = StreamOptions::MapAndPoses();
    for (const EventType type : kAllTypes) {
        const bool expected = Contains(remote::TypesOf(SourceGroup::Mapping), type) ||
                              Contains(remote::TypesOf(SourceGroup::Tracking), type);
        EXPECT_EQ(light.Selects(type), expected) << static_cast<int>(type);
    }
    EXPECT_TRUE(light.omit_measurements);
    EXPECT_TRUE(light.omit_descriptors);
    EXPECT_TRUE(light.omit_bow);
    EXPECT_FALSE(light.omit_observations);
    EXPECT_FALSE(light.omit_snapshot);
    EXPECT_TRUE(light.WantsSnapshot());
}

// D-08a: only a client that receives MapTransactions gets a snapshot.
TEST(StreamOptionsTest, WantsSnapshotOnlyWithMapTransaction) {
    StreamOptions tracking;
    tracking.groups = {SourceGroup::Tracking};
    EXPECT_FALSE(tracking.WantsSnapshot());

    StreamOptions by_type;
    by_type.types = {EventType::MapTransaction};
    EXPECT_TRUE(by_type.WantsSnapshot());

    StreamOptions live_only = by_type;
    live_only.omit_snapshot = true;
    EXPECT_FALSE(live_only.WantsSnapshot());

    // omit_snapshot is cleared in the effective options when it cannot matter.
    tracking.omit_snapshot = true;
    EXPECT_FALSE(tracking.Normalized().omit_snapshot);
    EXPECT_TRUE(live_only.Normalized().omit_snapshot);
}
