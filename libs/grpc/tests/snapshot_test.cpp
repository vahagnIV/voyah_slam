// SnapshotTest: BuildSnapshot turns an Atlas into synthetic MapTransactions and a
// fresh AtlasReplica that applies them holds an equal Atlas (D-03, D-06, D-18).
// Every snapshot here also goes through the wire codec (serialize, parse,
// decode), so the shapes are checked on what a client really receives.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/observer_server.h>

#include "event_codec.h"
#include "measurement_codec.h"
#include "snapshot_builder.h"
#include "support/atlas_equality.h"
#include "support/transaction_script.h"

using namespace voyahslam;
using remote_test::ExpectAtlasEqual;
using remote_test::TestAtlas;
using remote_test::TransactionScript;

namespace {

struct Rebuilt {
    TestAtlas atlas;
    std::vector<remote::detail::SnapshotTransactionPtr> transactions;
};

// The snapshot of `source`, encoded, serialized, parsed, decoded and applied to
// a fresh Atlas.
Rebuilt Rebuild(const TestAtlas& source, const remote::detail::SnapshotOptions& options = {}) {
    Rebuilt rebuilt;
    rebuilt.transactions = remote::detail::BuildSnapshot(source, options);
    remote::detail::DistortionModelCache cache;
    for (const auto& transaction : rebuilt.transactions) {
        remote::v1::Event wire;
        remote::detail::EncodeEvent(*transaction, 7, wire);
        std::string bytes;
        EXPECT_TRUE(wire.SerializeToString(&bytes));
        remote::v1::Event parsed;
        EXPECT_TRUE(parsed.ParseFromString(bytes));
        const events::EventPtr event = remote::detail::DecodeEvent(parsed, cache);
        EXPECT_EQ(event->type, events::EventType::MapTransaction);
        EXPECT_TRUE(rebuilt.atlas.Apply(static_cast<const remote_test::TestTransaction&>(*event)));
    }
    return rebuilt;
}

// Applies the transactions script.history()[from, ...) to `atlas`.
void ApplyHistory(const TransactionScript& script, size_t from, TestAtlas& out_atlas) {
    for (size_t i = from; i < script.history().size(); ++i) out_atlas.Apply(*script.history()[i]);
}

}  // namespace

TEST(SnapshotTest, SingleMapRebuildsEqual) {
    TransactionScript script;
    script.NewMap(1, 3, 30);
    script.AddKeyframe(1);
    script.AddPoints(1, 12);
    script.UpdatePoints(1, {0, 7, 31});
    script.UpdatePoses(1);  // epoch 1
    const Rebuilt rebuilt = Rebuild(script.reference());
    ExpectAtlasEqual(rebuilt.atlas, script.reference());
    ASSERT_NE(rebuilt.atlas.map(map::MapId{1}), nullptr);
    EXPECT_EQ(rebuilt.atlas.map(map::MapId{1})->map_epoch(), 1u);
    // Frames first, then points, then observations, then the graph.
    ASSERT_GE(rebuilt.transactions.size(), 4u);
    EXPECT_TRUE(rebuilt.transactions.front()->new_map);
    EXPECT_EQ(rebuilt.transactions.front()->added_frames.size(), 4u);
}

TEST(SnapshotTest, DeadSlotsKeepPointIds) {
    TransactionScript script;
    script.NewMap(1, 2, 30);
    // Points removed in the middle and at the end: the slots stay.
    script.RemovePoints(1, {5, 6, 28, 29});
    const Rebuilt rebuilt = Rebuild(script.reference());
    const auto* source = script.reference().map(map::MapId{1});
    const auto* map = rebuilt.atlas.map(map::MapId{1});
    ASSERT_NE(map, nullptr);
    EXPECT_EQ(source->num_points(), 30u);
    EXPECT_EQ(map->num_points(), 30u);
    for (const uint32_t dead : {5u, 6u, 28u, 29u}) {
        EXPECT_FALSE(map->IsAlive(map::MapPointId{dead})) << dead;
    }
    EXPECT_TRUE(map->IsAlive(map::MapPointId{27}));
    ExpectAtlasEqual(rebuilt.atlas, script.reference());
}

TEST(SnapshotTest, MergeAfterJoinStaysEqual) {
    TransactionScript script;
    script.NewMap(1, 2, 20);
    script.RemovePoints(1, {19});  // a dead trailing slot
    script.NewMap(2, 2, 15);
    script.RemovePoints(2, {3, 14});
    script.SetActive(1, 1);
    Rebuilt rebuilt = Rebuild(script.reference());
    ExpectAtlasEqual(rebuilt.atlas, script.reference());

    // The merge and what follows reach both replicas; the absorbed points must
    // get the same ids on both (the id rule counts dead slots).
    const size_t joined_at = script.history().size();
    script.Merge(1, 2);
    script.AddPoints(1, 5);
    script.RemovePoints(1, {0});
    ApplyHistory(script, joined_at, rebuilt.atlas);
    ASSERT_NE(script.reference().map(map::MapId{1}), nullptr);
    EXPECT_EQ(script.reference().map(map::MapId{2}), nullptr);
    ExpectAtlasEqual(rebuilt.atlas, script.reference());
    EXPECT_EQ(rebuilt.atlas.map(map::MapId{1})->num_points(),
              script.reference().map(map::MapId{1})->num_points());
}

TEST(SnapshotTest, ReferencesSurviveRemovedObservations) {
    TransactionScript script;
    script.NewMap(1, 3, 20);  // points observed by Frames 0, 1, 2; reference Frame 0
    const map::FrameId f0{0};
    const map::FrameId f1{1};
    const map::FrameId f2{2};
    // Points whose reference is not their smallest Frame: Frame 2 observed first.
    script.AddPoints(1, 10, {f2, f1, f0});
    // Their references move to Frame 1, with the distance to it.
    for (const uint32_t point : {1u, 4u, 7u}) script.RemoveObservation(1, f0, point);
    // A later removal moves some of them again, to Frame 2.
    script.RemoveKeyframe(1, f1);
    const Rebuilt rebuilt = Rebuild(script.reference());
    ExpectAtlasEqual(rebuilt.atlas, script.reference());

    const auto* source = script.reference().map(map::MapId{1});
    const auto* map = rebuilt.atlas.map(map::MapId{1});
    for (const uint32_t point : {1u, 4u, 7u}) {
        const auto& expected = source->Reference(map::MapPointId{point});
        const auto& actual = map->Reference(map::MapPointId{point});
        ASSERT_TRUE(expected && actual) << point;
        EXPECT_EQ(expected->keyframe, f2) << point;  // the reference did move
        EXPECT_EQ(actual->keyframe, expected->keyframe) << point;
        EXPECT_EQ(actual->feature, expected->feature) << point;
        EXPECT_EQ(actual->level, expected->level) << point;
        remote_test::ExpectBitEqual(actual->distance, expected->distance, "distance");
    }
    // Points added after the first ones keep a reference that is not the smallest
    // Frame (Frame 2, though Frame 0 observes them too): observations applied in
    // Frame order would have changed it.
    const auto& late = source->Reference(map::MapPointId{20});
    ASSERT_TRUE(late);
    EXPECT_EQ(late->keyframe, f2);
}

TEST(SnapshotTest, SeveralMapsAndActiveMap) {
    TransactionScript script;
    script.NewMap(1, 2, 10);
    script.NewMap(2, 2, 10);
    script.NewMap(3, 3, 12);
    script.NewMap(4, 2, 8);
    script.RemoveMap(2);
    script.SetActive(3, 3);
    ASSERT_EQ(script.reference().map_ids(),
              (std::vector<map::MapId>{map::MapId{1}, map::MapId{3}, map::MapId{4}}));
    const Rebuilt rebuilt = Rebuild(script.reference());
    EXPECT_EQ(rebuilt.atlas.map_ids(), script.reference().map_ids());
    EXPECT_EQ(rebuilt.atlas.active_map(), map::MapId{3});
    ExpectAtlasEqual(rebuilt.atlas, script.reference());

    // Per map in ascending id; every transaction names the Atlas's active map.
    uint32_t last_map = 0;
    for (const auto& transaction : rebuilt.transactions) {
        EXPECT_GE(transaction->map_id.value, last_map);
        last_map = transaction->map_id.value;
        EXPECT_EQ(transaction->active_map, map::MapId{3});
        EXPECT_NE(transaction->map_id.value, 2u);
    }
}

TEST(SnapshotTest, ActiveMapNoneStaysNone) {
    TransactionScript script;
    script.NewMap(1, 2, 10);
    script.NewMap(2, 2, 10);
    script.SetActive(1, std::nullopt);
    ASSERT_FALSE(script.reference().active_map().has_value());
    const Rebuilt rebuilt = Rebuild(script.reference());
    EXPECT_FALSE(rebuilt.atlas.active_map().has_value());
    EXPECT_EQ(rebuilt.atlas.map_ids().size(), 2u);
    for (const auto& transaction : rebuilt.transactions) {
        EXPECT_FALSE(transaction->active_map.has_value());
    }
    ExpectAtlasEqual(rebuilt.atlas, script.reference());
}

TEST(SnapshotTest, EmptyAtlasSendsMarkersOnly) {
    // No live map, no transaction: also after a map was removed.
    EXPECT_TRUE(remote::detail::BuildSnapshot(TestAtlas(), {}).empty());
    TransactionScript script;
    script.NewMap(1, 2, 5);
    script.RemoveMap(1);
    EXPECT_TRUE(remote::detail::BuildSnapshot(script.reference(), {}).empty());

    // Over gRPC: a client that connects to a server that saw nothing gets
    // SnapshotBegin(0) and SnapshotEnd(0) with no event between.
    remote::ObserverServer server;
    server.Start();
    std::atomic<int> begins{0};
    std::atomic<int> ends{0};
    std::atomic<size_t> events_seen{0};
    std::atomic<size_t> events_at_end{99};
    std::atomic<uint64_t> begin_position{99};
    std::atomic<uint64_t> end_position{99};
    remote::ObserverClient client(server);
    remote::EventHandlers handlers;
    handlers.on_snapshot_begin = [&](uint64_t position) {
        begin_position.store(position);
        begins.fetch_add(1);
    };
    handlers.on_event = [&](events::EventPtr) { events_seen.fetch_add(1); };
    handlers.on_snapshot_end = [&](uint64_t position) {
        end_position.store(position);
        events_at_end.store(events_seen.load());
        ends.fetch_add(1);
    };
    client.Subscribe(std::move(handlers));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (ends.load() == 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    client.Stop();
    EXPECT_EQ(begins.load(), 1);
    EXPECT_EQ(ends.load(), 1);
    EXPECT_EQ(begin_position.load(), 0u);
    EXPECT_EQ(end_position.load(), 0u);
    EXPECT_EQ(events_at_end.load(), 0u);
}

TEST(SnapshotTest, SmallChunksStillRebuildEqual) {
    TransactionScript script(/*seed=*/3, /*features_per_keyframe=*/320);
    script.NewMap(1, 6, 300);
    script.RemovePoints(1, {10, 11, 299});
    script.AddLoopEdge(1, map::FrameId{0}, map::FrameId{5});
    constexpr size_t kBudget = 4096;
    remote::detail::SnapshotOptions options;
    options.max_chunk_bytes = kBudget;
    const Rebuilt rebuilt = Rebuild(script.reference(), options);
    EXPECT_GE(rebuilt.transactions.size(), 10u);
    for (const auto& transaction : rebuilt.transactions) {
        const size_t estimate = remote::detail::EstimateTransactionBytes(*transaction);
        if (transaction->added_frames.size() > 1) {
            EXPECT_LE(estimate, kBudget);  // only a lone Frame may be larger
        } else if (transaction->added_frames.empty()) {
            EXPECT_LE(estimate, kBudget);
            remote::v1::Event wire;
            remote::detail::EncodeEvent(*transaction, 1, wire);
            EXPECT_LE(wire.ByteSizeLong(), 2 * kBudget);  // the estimate is about right
        }
    }
    ExpectAtlasEqual(rebuilt.atlas, script.reference());

    // The default budget needs far fewer transactions for the same Atlas.
    const Rebuilt whole = Rebuild(script.reference());
    EXPECT_LT(whole.transactions.size(), rebuilt.transactions.size());
    ExpectAtlasEqual(whole.atlas, script.reference());
}

TEST(SnapshotTest, ParentsAndLoopEdgesRebuild) {
    TransactionScript script;
    script.NewMap(1, 5, 10);                        // Frames 0..4, each the child of the one before
    script.AddKeyframe(1, map::FrameId{0});         // Frame 5, a second child of Frame 0
    script.ChangeParent(1, map::FrameId{1}, map::FrameId{5});  // a parent with a larger id
    script.AddLoopEdge(1, map::FrameId{0}, map::FrameId{4});
    script.AddLoopEdge(1, map::FrameId{4}, map::FrameId{0});  // the same pair, the other way
    script.AddLoopEdge(1, map::FrameId{2}, map::FrameId{5});
    script.AddLoopEdge(1, map::FrameId{3}, map::FrameId{5});
    script.RemoveKeyframe(1, map::FrameId{3});  // had a child (Frame 4) and a loop partner
    const auto* source = script.reference().map(map::MapId{1});
    ASSERT_NE(source, nullptr);
    ASSERT_EQ(source->keyframe(map::FrameId{3}), nullptr);
    ASSERT_EQ(source->parent(map::FrameId{1}), map::FrameId{5});

    const Rebuilt rebuilt = Rebuild(script.reference());
    const auto* map = rebuilt.atlas.map(map::MapId{1});
    ASSERT_NE(map, nullptr);
    EXPECT_EQ(map->keyframe(map::FrameId{3}), nullptr);
    EXPECT_EQ(map->parent(map::FrameId{1}), map::FrameId{5});
    EXPECT_EQ(map->parent(map::FrameId{4}), source->parent(map::FrameId{4}));
    EXPECT_EQ(map->loop_edges(map::FrameId{0}), source->loop_edges(map::FrameId{0}));
    EXPECT_EQ(map->loop_edges(map::FrameId{5}), source->loop_edges(map::FrameId{5}));
    EXPECT_TRUE(map->CheckConsistency());
    ExpectAtlasEqual(rebuilt.atlas, script.reference());
}
