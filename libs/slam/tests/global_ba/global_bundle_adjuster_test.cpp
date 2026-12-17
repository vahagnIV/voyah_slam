#include <gtest/gtest.h>
#include <support/test_measurements.h>
#include <test_access.h>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/events.h>
#include <voyahslam/events/observable.h>
#include <voyahslam/global_ba/global_bundle_adjuster.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace voyahslam::global_ba {
namespace {

using Extractor = test::TestExtractor;
using TTransaction = events::MapTransaction<Extractor>;
using geometry::RigidTransformation;
using geometry::TPoint3DF;

constexpr size_t kNumFrames = 6;
constexpr map::MapId kMap{1};

// A deterministic scene (as GlobalBaTest's): a 7 x 5 grid of points at
// depths 5 and 7 m in front of a camera moving 0.2 m to the right and turning
// 0.02 rad per Frame.
struct Scene {
    std::vector<TPoint3DF> points;
    std::vector<RigidTransformation> poses;  // T_cw
};

const Scene& TheScene() {
    static const Scene scene = [] {
        Scene s;
        for (const double z : {5.0, 7.0}) {
            for (int ix = -3; ix <= 3; ++ix) {
                for (int iy = -2; iy <= 2; ++iy) {
                    s.points.emplace_back(0.5 * ix, 0.5 * iy, z);
                }
            }
        }
        for (size_t k = 0; k < kNumFrames; ++k) {
            const double step = static_cast<double>(k);
            const Eigen::Matrix3d R_wc = Eigen::AngleAxisd(0.02 * step, Eigen::Vector3d::UnitY()).toRotationMatrix();
            const RigidTransformation T_wc(R_wc.cast<precision_t>(),
                                           Eigen::Vector3d(0.2 * step, 0.0, 0.0).cast<precision_t>());
            s.poses.push_back(T_wc.Inverse());
        }
        return s;
    }();
    return scene;
}

// The exact monocular measurement of every scene point by a camera at T_cw:
// feature i is point i.
features::TMeasurement<Extractor> Measure(const RigidTransformation& T_cw) {
    const Scene& scene = TheScene();
    const auto n = static_cast<Eigen::Index>(scene.points.size());
    const geometry::TMatrix33F K = test::TestIntrinsics();
    geometry::TPoints2DF pixels(2, n);
    for (Eigen::Index i = 0; i < n; ++i) {
        pixels.col(i) = (K * T_cw.Transform(scene.points[static_cast<size_t>(i)])).hnormalized();
    }
    return features::TMonocularMeasurement<Extractor>(
        test::TestImageFeatures(geometry::TPoints2DF(pixels), geometry::TRowVectorF::Ones(n),
                                geometry::TRowVectorF::Zero(n),
                                test::TestImageFeatures::TDescriptors::Zero(Extractor::DescriptorSize, n),
                                features::TLevels::Zero(n)),
        K, nullptr, 0.0);
}

// What a GlobalBAFinished carried.
struct Result {
    map::MapId map_id;
    uint32_t map_epoch = 0;
    std::vector<uint32_t> frames;  // sorted
    std::vector<uint32_t> points;  // sorted
    bool priority = false;
    std::vector<std::pair<map::FrameId, RigidTransformation>> frame_poses;  // as published
    std::vector<std::pair<map::MapPointId, TPoint3DF>> point_positions;
};

std::vector<uint32_t> Range(uint32_t n) {
    std::vector<uint32_t> values(n);
    for (uint32_t i = 0; i < n; ++i) values[i] = i;
    return values;
}

// A GlobalBundleAdjuster fed hand-built MapTransactions in place of the
// Mapper.
class Harness {
public:
    // `pool_size`: the MapTransactions this harness may have alive at once.
    explicit Harness(GlobalBaOptions options = {}, size_t pool_size = 16)
        : pool_size_(pool_size), global_ba_(options) {
        subscriptions_.push_back(mapper_.ConnectAsync(global_ba_.inbox()));
        subscriptions_.push_back(global_ba_.AddObserver(capture_));
    }
    // The inbox holds this harness's events and capture_ the GlobalBA's: both
    // are emptied before anything is destroyed.
    ~Harness() {
        global_ba_.Stop();
        while (global_ba::GlobalBundleAdjusterTestAccess::ProcessPending(global_ba_)) {
        }
        Take();
    }

    // Publishes a new map `map_id` at `map_epoch`: the scene's Frames at
    // their true poses, each observing every point (exactly), the points
    // slightly off.
    void SendMap(map::MapId map_id, uint32_t map_epoch = 0) {
        Send(map_id, map_epoch, [](TTransaction& transaction) {
            const Scene& scene = TheScene();
            transaction.new_map = true;
            transaction.start_frame = map::FrameId{0};
            for (size_t k = 0; k < kNumFrames; ++k) {
                events::NewFrame<Extractor>& added = transaction.added_frames.emplace_back();
                added.id = {static_cast<uint32_t>(k)};
                added.T_cw = scene.poses[k];
                added.measurement = test::Share(Measure(scene.poses[k]));
                if (k > 0) added.parent = map::FrameId{static_cast<uint32_t>(k - 1)};
                for (size_t i = 0; i < scene.points.size(); ++i) {
                    added.observed_features.push_back(static_cast<uint32_t>(i));
                    added.observed_points.push_back({static_cast<uint32_t>(i)});
                }
            }
            transaction.new_points_start_id = {0};
            transaction.ResizeNewPoints(static_cast<uint32_t>(scene.points.size()));
            for (size_t i = 0; i < scene.points.size(); ++i) {
                const auto col = static_cast<Eigen::Index>(i);
                // Off by up to 5 cm (deterministic): the BA iterates.
                const double offset = 0.05 * (static_cast<double>(i % 5) - 2.0) / 2.0;
                transaction.new_positions.col(col) = scene.points[i] + TPoint3DF(offset, -offset, offset);
                transaction.new_descriptors.col(col).setZero();
                transaction.new_normals.col(col) = TPoint3DF(0, 0, -1);
                // Every Frame observes every point: the reference is Frame 0.
                transaction.new_distances.col(col)(0) =
                    (TPoint3DF(transaction.new_positions.col(col)) - scene.poses[0].Inverse().translation()).norm();
            }
        });
    }

    // An ordinary transaction: no change.
    void SendOrdinary(map::MapId map_id, uint32_t map_epoch) {
        Send(map_id, map_epoch, [](TTransaction&) {});
    }

    // A transaction of map 1 at epoch 1 that culls Frame 5 and points 3 and
    // 4, and moves Frame 2.
    void SendEdit() {
        Send(kMap, 1, [](TTransaction& transaction) {
            transaction.removed_frames.push_back(map::FrameId{5});
            transaction.removed_points = {{3}, {4}};
            transaction.updated_poses.emplace_back(map::FrameId{2}, TheScene().poses[0]);
        });
    }

    // The Mapper's answer to a final loss of map `map_id`: removed, none active.
    void SendRemoval(map::MapId map_id) {
        Send(map_id, 0, [&](TTransaction& transaction) {
            transaction.removed_maps.push_back(map_id);
            transaction.active_map.reset();
        });
    }

    // The Mapper's answer to a final loss of map `map_id` large enough to
    // keep: kept inactive, none active.
    void SendDeactivation(map::MapId map_id) {
        Send(map_id, 0, [](TTransaction& transaction) { transaction.active_map.reset(); });
    }

    // A loop correction of map `map_id` at `map_epoch` naming `active` as the
    // active map: of an inactive map if they differ (the Mapper never
    // publishes one).
    void SendCorrectionOf(map::MapId map_id, map::MapId active, uint32_t map_epoch) {
        Send(map_id, map_epoch, [&](TTransaction& transaction) {
            transaction.added_loop_edges.emplace_back(map::FrameId{0}, map::FrameId{kNumFrames - 2});
            transaction.active_map = active;
        });
    }

    // A loop correction at `map_epoch`: a loop edge between Frames a and b.
    void SendCorrection(map::MapId map_id, uint32_t map_epoch, uint32_t a = 0, uint32_t b = kNumFrames - 2) {
        Send(map_id, map_epoch, [&](TTransaction& transaction) {
            transaction.added_loop_edges.emplace_back(map::FrameId{a}, map::FrameId{b});
        });
    }

    // Runs the GlobalBA until it is idle; returns what it published, or
    // nothing while held.
    std::vector<Result> Run() {
        while (global_ba::GlobalBundleAdjusterTestAccess::ProcessPending(global_ba_)) {
        }
        if (hold_) {
            // The consumer keeps what was published, unacknowledged (legal: holding costs memory only).
            while (events::EventPtr event = listener_.GetNextEvent()) {
                held_.push_back(std::move(event));
            }
            return {};
        }
        return Take();
    }

    // While held, the consumer keeps every published event until Take().
    void set_hold(bool hold) { hold_ = hold; }

    // Takes (and acknowledges) everything published, held events first.
    std::vector<Result> Take() {
        std::vector<Result> results;
        std::vector<events::EventPtr> events = std::exchange(held_, {});
        while (events::EventPtr event = listener_.GetNextEvent()) events.push_back(std::move(event));
        for (const events::EventPtr& event : events) {
            if (event->type != events::EventType::GlobalBAFinished) continue;
            const auto& finished = static_cast<const events::GlobalBAFinished&>(*event);
            Result& result = results.emplace_back();
            result.map_id = finished.map_id;
            result.map_epoch = finished.map_epoch;
            result.priority = finished.priority;
            result.frame_poses = finished.frame_poses;
            result.point_positions = finished.point_positions;
            for (const auto& [id, pose] : finished.frame_poses) result.frames.push_back(id.value);
            for (const auto& [id, position] : finished.point_positions) result.points.push_back(id.value);
            std::sort(result.frames.begin(), result.frames.end());
            std::sort(result.points.begin(), result.points.end());
        }
        return results;
    }

    GlobalBundleAdjuster<Extractor>& global_ba() { return global_ba_; }
    // Sends that found pool_size transactions still alive (none was published).
    [[nodiscard]] size_t num_exhausted() const { return num_exhausted_; }
    [[nodiscard]] size_t num_sent() const { return num_sent_; }

private:
    template <typename TFill>
    void Send(map::MapId map_id, uint32_t map_epoch, TFill fill) {
        std::erase_if(in_flight_, [](const std::weak_ptr<TTransaction>& weak) { return weak.expired(); });
        if (in_flight_.size() >= pool_size_) {
            ++num_exhausted_;
            return;
        }
        auto transaction = std::make_shared<TTransaction>();
        in_flight_.push_back(transaction);
        ++num_sent_;
        transaction->map_id = map_id;
        transaction->map_epoch = map_epoch;
        transaction->active_map = map_id;  // as the Mapper: the map it builds
        fill(*transaction);
        mapper_.Notify(std::move(transaction));
    }

    // Declaration order: the subscriptions are declared before the producers
    // and the GlobalBA they connect; the GlobalBA outlives capture_.
    std::vector<events::Subscription> subscriptions_;
    size_t pool_size_;  // the transactions this harness may have alive at once
    std::vector<std::weak_ptr<TTransaction>> in_flight_;  // every transaction sent; alive until the GlobalBA drops it
    std::vector<events::EventPtr> held_;  // published events the consumer keeps while set_hold(true)
    events::Observable mapper_;
    GlobalBundleAdjuster<Extractor> global_ba_;
    events::AsyncObserver capture_;
    events::Listener listener_ = capture_.GetListener();
    bool hold_ = false;
    size_t num_exhausted_ = 0;
    size_t num_sent_ = 0;
};

// Ordinary transactions start nothing; a correction starts one run whose
// result covers every Frame and point at the correction's epoch, and is
// urgent for the Mapper.
TEST(GlobalBundleAdjusterTest, StartsOnlyOnLoopEdge) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendOrdinary(kMap, 0);
    harness.SendOrdinary(kMap, 0);
    EXPECT_TRUE(harness.Run().empty());
    EXPECT_EQ(harness.global_ba().num_runs_started(), 0u);
    ASSERT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).num_keyframes(), kNumFrames);

    harness.SendCorrection(kMap, 3);
    const std::vector<Result> results = harness.Run();
    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_id, kMap);
    EXPECT_EQ(results[0].map_epoch, 3u);
    EXPECT_TRUE(results[0].priority);
    EXPECT_EQ(results[0].frames, Range(kNumFrames));
    EXPECT_EQ(results[0].points, Range(static_cast<uint32_t>(TheScene().points.size())));
    EXPECT_EQ(harness.global_ba().num_runs_started(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);

    // Transactions after the correction start nothing.
    harness.SendOrdinary(kMap, 3);
    EXPECT_TRUE(harness.Run().empty());
    EXPECT_EQ(harness.global_ba().num_runs_started(), 1u);
}

// A newer correction waiting in the inbox interrupts the run of epoch N
// (nothing is published for it) and is optimized once applied.
TEST(GlobalBundleAdjusterTest, NewerCorrectionInterruptsRun) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    bool sent = false;
    harness.global_ba().set_run_hook([&] {
        if (!sent) {
            harness.SendCorrection(kMap, 2, 1, 4);
            sent = true;
        }
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_run_hook({});

    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_epoch, 2u);
    EXPECT_EQ(harness.global_ba().num_runs_started(), 2u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 1u);
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_epoch(), 2u);
}

// Transactions without a loop edge, even at a newer epoch, leave the run be.
TEST(GlobalBundleAdjusterTest, OrdinaryTransactionDoesNotInterruptRun) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    harness.global_ba().set_run_hook([&] {
        harness.SendOrdinary(kMap, 1);
        harness.SendOrdinary(kMap, 2);
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_run_hook({});

    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_epoch, 1u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_epoch(), 2u);  // applied after the run
}

// A new map clears the replica and drops the pending run, whether it comes
// before the run (in the same drain) or while it runs.
TEST(GlobalBundleAdjusterTest, NewMapClearsAndDropsRun) {
    for (const bool during_run : {false, true}) {
        SCOPED_TRACE(during_run ? "during the run" : "before the run");
        Harness harness;
        harness.SendMap(kMap);
        harness.SendCorrection(kMap, 1);
        if (during_run) {
            harness.global_ba().set_run_hook([&] { harness.SendMap(map::MapId{2}); });
        } else {
            harness.SendMap(map::MapId{2});
        }
        EXPECT_TRUE(harness.Run().empty());
        harness.global_ba().set_run_hook({});

        EXPECT_EQ(harness.global_ba().num_runs_started(), during_run ? 1u : 0u);
        EXPECT_EQ(harness.global_ba().num_runs_interrupted(), during_run ? 1u : 0u);
        EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_id(), map::MapId{2});
        EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_epoch(), 0u);
        EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).num_keyframes(), kNumFrames);
    }
}

// The Mapper dropping the map (a final loss) drops the pending run, whether
// it comes before the run (in the same drain) or while it runs.
TEST(GlobalBundleAdjusterTest, RemovedMapDropsRun) {
    for (const bool during_run : {false, true}) {
        SCOPED_TRACE(during_run ? "during the run" : "before the run");
        Harness harness;
        harness.SendMap(kMap);
        harness.SendCorrection(kMap, 1);
        if (during_run) {
            harness.global_ba().set_run_hook([&] { harness.SendRemoval(kMap); });
        } else {
            harness.SendRemoval(kMap);
        }
        EXPECT_TRUE(harness.Run().empty());
        harness.global_ba().set_run_hook({});

        EXPECT_EQ(harness.global_ba().num_runs_started(), during_run ? 1u : 0u);
        EXPECT_EQ(harness.global_ba().num_runs_interrupted(), during_run ? 1u : 0u);
        EXPECT_FALSE(GlobalBundleAdjusterTestAccess::Atlas(harness.global_ba()).active_map().has_value());
        EXPECT_TRUE(GlobalBundleAdjusterTestAccess::Atlas(harness.global_ba()).map_ids().empty());
    }
}

// A loop correction of an inactive live map (fed by hand: the Mapper never
// publishes one) is applied to its map but neither starts nor interrupts a
// run, which is the active map's only.
TEST(GlobalBundleAdjusterTest, InactiveMapLeavesGlobalBaIdle) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendDeactivation(kMap);
    harness.SendMap(map::MapId{2});
    harness.SendCorrectionOf(kMap, map::MapId{2}, 5);
    EXPECT_TRUE(harness.Run().empty());
    EXPECT_EQ(harness.global_ba().num_runs_started(), 0u);
    const auto& atlas = GlobalBundleAdjusterTestAccess::Atlas(harness.global_ba());
    EXPECT_EQ(atlas.map_ids(), (std::vector<map::MapId>{kMap, map::MapId{2}}));
    EXPECT_EQ(atlas.active_map(), map::MapId{2});
    ASSERT_NE(atlas.map(kMap), nullptr);
    EXPECT_EQ(atlas.map(kMap)->map_epoch(), 5u);  // applied to its map
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_epoch(), 0u);

    // Nor does one arriving while the active map's run polls (sent once: a
    // GlobalBA that ran on it would otherwise loop).
    harness.SendCorrection(map::MapId{2}, 1);
    bool sent = false;
    harness.global_ba().set_run_hook([&] {
        if (!sent) harness.SendCorrectionOf(kMap, map::MapId{2}, 9);
        sent = true;
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_run_hook({});
    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_id, map::MapId{2});
    EXPECT_EQ(results[0].map_epoch, 1u);
    EXPECT_EQ(harness.global_ba().num_runs_started(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);
    EXPECT_EQ(atlas.map(kMap)->map_epoch(), 9u);
}

// The Mapper keeping a lost map inactive (no active map, not removed) drops
// the pending run, whether it comes before the run (in the same drain) or
// while it runs; the map stays live.
TEST(GlobalBundleAdjusterTest, DeactivatedMapDropsRun) {
    for (const bool during_run : {false, true}) {
        SCOPED_TRACE(during_run ? "during the run" : "before the run");
        Harness harness;
        harness.SendMap(kMap);
        harness.SendCorrection(kMap, 1);
        if (during_run) {
            harness.global_ba().set_run_hook([&] { harness.SendDeactivation(kMap); });
        } else {
            harness.SendDeactivation(kMap);
        }
        EXPECT_TRUE(harness.Run().empty());
        harness.global_ba().set_run_hook({});

        EXPECT_EQ(harness.global_ba().num_runs_started(), during_run ? 1u : 0u);
        EXPECT_EQ(harness.global_ba().num_runs_interrupted(), during_run ? 1u : 0u);
        EXPECT_FALSE(GlobalBundleAdjusterTestAccess::Atlas(harness.global_ba()).active_map().has_value());
        EXPECT_EQ(GlobalBundleAdjusterTestAccess::Atlas(harness.global_ba()).map_ids(), std::vector<map::MapId>{kMap});
    }
}

// Events of a removed map (and of map 0) neither start nor interrupt a run.
TEST(GlobalBundleAdjusterTest, IgnoresRemovedMap) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendRemoval(kMap);
    harness.SendMap(map::MapId{2});
    harness.SendCorrection(kMap, 5);
    harness.SendCorrection(map::MapId{0}, 5);
    EXPECT_TRUE(harness.Run().empty());
    EXPECT_EQ(harness.global_ba().num_runs_started(), 0u);
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_id(), map::MapId{2});
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_epoch(), 0u);

    harness.SendCorrection(map::MapId{2}, 1);
    harness.global_ba().set_run_hook([&] {
        harness.SendCorrection(kMap, 9);
        harness.SendMap(kMap, 9);
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_run_hook({});
    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_id, map::MapId{2});
    EXPECT_EQ(results[0].map_epoch, 1u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_id(), map::MapId{2});
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).map_epoch(), 1u);
}

// Review Focus 4: Stop() interrupts a running BA on the worker thread; it
// returns and nothing is published.
TEST(GlobalBundleAdjusterTest, StopInterruptsRunningBa) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    std::atomic<bool> in_run{false};
    GlobalBundleAdjuster<Extractor>& global_ba = harness.global_ba();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    global_ba.set_run_hook([&] {
        in_run.store(true);
        while (!global_ba.stop_requested() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::yield();
        }
    });
    global_ba.Start();
    while (!in_run.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::yield();
    }
    if (!in_run.load()) ADD_FAILURE() << "the run never started within 5 s";
    global_ba.Stop();
    global_ba.set_run_hook({});

    EXPECT_TRUE(harness.Take().empty());
    EXPECT_EQ(global_ba.num_runs_started(), 1u);
    EXPECT_EQ(global_ba.num_runs_interrupted(), 1u);
}

// A Stop() requested after the run's last poll, before the publish: nothing is
// published.
TEST(GlobalBundleAdjusterTest, StopAfterLastPollPublishesNothing) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    GlobalBundleAdjuster<Extractor>& global_ba = harness.global_ba();
    global_ba.set_publish_hook([&] { global_ba.Stop(); });
    const std::vector<Result> results = harness.Run();
    global_ba.set_publish_hook({});

    EXPECT_TRUE(results.empty());
    EXPECT_EQ(global_ba.num_runs_started(), 1u);
    EXPECT_EQ(global_ba.num_runs_interrupted(), 1u);
}

// GlobalBAFinished is never dropped. Until 2026-10-13 the next result was
// dropped and counted while an earlier one was held by the consumer
// (in-flight limit of 1); events now own their memory (D-25), so holding the
// first result only costs memory and every correction yields a published result.
TEST(GlobalBundleAdjusterTest, DeliversResultWhileEarlierResultIsHeld) {
    Harness harness;
    harness.SendMap(kMap);
    harness.set_hold(true);
    harness.SendCorrection(kMap, 1);
    EXPECT_TRUE(harness.Run().empty());
    harness.SendCorrection(kMap, 2, 1, 4);
    EXPECT_TRUE(harness.Run().empty());
    EXPECT_EQ(harness.global_ba().num_runs_started(), 2u);

    harness.set_hold(false);
    const std::vector<Result> results = harness.Take();
    ASSERT_EQ(results.size(), 2u);
    EXPECT_EQ(results[0].map_epoch, 1u);
    EXPECT_EQ(results[1].map_epoch, 2u);
}

// A run applies (and so releases) each transaction it finds at a poll: the
// Mapper's pool never waits for the run to end. 2 transactions per poll from a
// pool of 4 run out by the third poll if they are held.
TEST(GlobalBundleAdjusterTest, RunReleasesTransactionsAtEachPoll) {
    constexpr size_t kPool = 4;
    Harness harness({}, kPool);
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 2);
    size_t polls = 0;
    harness.global_ba().set_poll_hook([&] {
        ++polls;
        harness.SendOrdinary(kMap, 2);
        harness.SendOrdinary(kMap, 2);
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_poll_hook({});

    ASSERT_GT(polls, kPool);  // more sent during the run than the pool holds
    EXPECT_EQ(harness.num_exhausted(), 0u);
    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_epoch, 2u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);
}

// A newer correction that arrives after the BA started iterating (at its
// second poll, inside the first iteration since D-04) interrupts it too.
TEST(GlobalBundleAdjusterTest, NewerCorrectionInterruptsBetweenIterations) {
    Harness harness;
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    size_t polls = 0;
    harness.global_ba().set_poll_hook([&] {
        if (++polls == 2) harness.SendCorrection(kMap, 2, 1, 4);
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_poll_hook({});

    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_epoch, 2u);
    EXPECT_EQ(harness.global_ba().num_runs_started(), 2u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 1u);
}

// RunGlobalBa's contract: it optimizes the replica as it stood at its first
// poll. A transaction applied during the run (culling a Frame and points,
// moving another Frame) changes neither the problem nor the published result,
// which carries the run's map id and epoch.
TEST(GlobalBundleAdjusterTest, ChangesDuringRunDoNotAffectResult) {
    std::vector<Result> undisturbed;
    {
        Harness harness;
        harness.SendMap(kMap);
        harness.SendCorrection(kMap, 1);
        undisturbed = harness.Run();
    }
    ASSERT_EQ(undisturbed.size(), 1u);

    Harness harness;
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    size_t polls = 0;
    harness.global_ba().set_poll_hook([&] {
        if (++polls == 1) harness.SendEdit();
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_poll_hook({});

    ASSERT_GT(polls, 1u);  // the edit was applied before the run ended
    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_id, kMap);
    EXPECT_EQ(results[0].map_epoch, 1u);
    EXPECT_EQ(results[0].frames, Range(kNumFrames));
    EXPECT_EQ(results[0].points, Range(static_cast<uint32_t>(TheScene().points.size())));
    ASSERT_EQ(results[0].frame_poses.size(), undisturbed[0].frame_poses.size());
    for (size_t i = 0; i < results[0].frame_poses.size(); ++i) {
        EXPECT_EQ(results[0].frame_poses[i].first, undisturbed[0].frame_poses[i].first);
        EXPECT_EQ(results[0].frame_poses[i].second.rotation(), undisturbed[0].frame_poses[i].second.rotation());
        EXPECT_EQ(results[0].frame_poses[i].second.translation(),
                  undisturbed[0].frame_poses[i].second.translation());
    }
    EXPECT_EQ(results[0].point_positions, undisturbed[0].point_positions);
    EXPECT_EQ(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()).num_keyframes(), kNumFrames - 1);
}

// D-04, D-06: the run's should_stop (here the poll hook, the stop atomic and the inbox drain) is
// also polled inside the LM iterations (before each linear solve and every
// kGlobalBaAbortPollEdges edge evaluations). With 2 iterations the between-iteration polls
// alone are 3 (before the start, after each iteration); the run still publishes its full result,
// equal to RunGlobalBa's on the same replica.
TEST(GlobalBundleAdjusterTest, PollsInsideIterations) {
    const GlobalBaOptions options{.iterations = 2};
    Harness harness(options);
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    size_t polls = 0;
    harness.global_ba().set_poll_hook([&] { ++polls; });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_poll_hook({});

    EXPECT_GT(polls, 3u);
    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);
    EXPECT_EQ(harness.global_ba().num_runs_budget_reached(), 0u);

    const std::optional<GlobalBaSolution> reference =
        RunGlobalBa(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()), options,
                    [] { return false; });
    ASSERT_TRUE(reference.has_value());
    ASSERT_EQ(results[0].frame_poses.size(), reference->frame_poses.size());
    for (size_t i = 0; i < results[0].frame_poses.size(); ++i) {
        EXPECT_EQ(results[0].frame_poses[i].first, reference->frame_poses[i].first);
        EXPECT_EQ(results[0].frame_poses[i].second.rotation(), reference->frame_poses[i].second.rotation());
        EXPECT_EQ(results[0].frame_poses[i].second.translation(), reference->frame_poses[i].second.translation());
    }
    ASSERT_EQ(results[0].point_positions.size(), reference->point_positions.size());
    for (size_t i = 0; i < results[0].point_positions.size(); ++i) {
        EXPECT_EQ(results[0].point_positions[i].first, reference->point_positions[i].first);
        EXPECT_EQ(results[0].point_positions[i].second, reference->point_positions[i].second);
    }
}

// GBA-01 tracer (D-01, D-02, D-05): a run whose time budget is reached keeps the
// poses and points of its last finished LM iteration and publishes them as a
// normal GlobalBAFinished. A budget of 1e-9 s is reached after the first
// iteration (at least one always completes), so the result is bitwise the
// solution of a one-iteration run without a budget (same input, one thread, same
// LM path); it is counted as budget reached, never as interrupted.
TEST(GlobalBundleAdjusterTest, BudgetReachedPublishesFirstIteration) {
    Harness harness(GlobalBaOptions{.time_budget_s = 1e-9});
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    const std::vector<Result> results = harness.Run();

    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_id, kMap);
    EXPECT_EQ(results[0].map_epoch, 1u);
    EXPECT_TRUE(results[0].priority);
    EXPECT_EQ(harness.global_ba().num_runs_started(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_budget_reached(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);

    const std::optional<GlobalBaSolution> reference =
        RunGlobalBa(GlobalBundleAdjusterTestAccess::MapReplica(harness.global_ba()), GlobalBaOptions{.iterations = 1},
                    [] { return false; });
    ASSERT_TRUE(reference.has_value());
    ASSERT_EQ(results[0].frame_poses.size(), reference->frame_poses.size());
    for (size_t i = 0; i < results[0].frame_poses.size(); ++i) {
        EXPECT_EQ(results[0].frame_poses[i].first, reference->frame_poses[i].first);
        EXPECT_EQ(results[0].frame_poses[i].second.rotation(), reference->frame_poses[i].second.rotation());
        EXPECT_EQ(results[0].frame_poses[i].second.translation(), reference->frame_poses[i].second.translation());
    }
    ASSERT_EQ(results[0].point_positions.size(), reference->point_positions.size());
    for (size_t i = 0; i < results[0].point_positions.size(); ++i) {
        EXPECT_EQ(results[0].point_positions[i].first, reference->point_positions[i].first);
        EXPECT_EQ(results[0].point_positions[i].second, reference->point_positions[i].second);
    }
}

// Precedence stop > superseded > budget (T-03-01): a run whose budget is reached at the poll
// that also finds its map replaced by a new map in the inbox publishes nothing and is counted
// as interrupted only, and no run follows. The new map arrives at poll 2 (before the first
// linear solve, since D-04); the 1e-9 s budget cannot fire before an iteration has finished.
TEST(GlobalBundleAdjusterTest, SupersededRunWithBudgetPublishesNothing) {
    Harness harness(GlobalBaOptions{.time_budget_s = 1e-9});
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    size_t polls = 0;
    harness.global_ba().set_poll_hook([&] {
        if (++polls == 2) harness.SendMap(map::MapId{2});
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_poll_hook({});

    EXPECT_TRUE(results.empty());
    EXPECT_EQ(polls, 2u);
    EXPECT_EQ(harness.global_ba().num_runs_started(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_budget_reached(), 0u);
}

// The same with a newer correction of the run's map: the run of epoch 1 is superseded (nothing
// for it); the run it starts next, epoch 2, reaches its budget after its first iteration and
// publishes that.
TEST(GlobalBundleAdjusterTest, NewerCorrectionSupersedesBudgetRun) {
    Harness harness(GlobalBaOptions{.time_budget_s = 1e-9});
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    size_t polls = 0;
    harness.global_ba().set_poll_hook([&] {
        if (++polls == 2) harness.SendCorrection(kMap, 2, 1, 4);
    });
    const std::vector<Result> results = harness.Run();
    harness.global_ba().set_poll_hook({});

    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].map_epoch, 2u);
    EXPECT_EQ(harness.global_ba().num_runs_started(), 2u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_budget_reached(), 1u);
}

// A stop at the publish step discards a budget-reached run as well, and it is not counted as reached.
TEST(GlobalBundleAdjusterTest, StoppedRunWithBudgetPublishesNothing) {
    Harness harness(GlobalBaOptions{.time_budget_s = 1e-9});
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    GlobalBundleAdjuster<Extractor>& global_ba = harness.global_ba();
    global_ba.set_publish_hook([&] { global_ba.Stop(); });
    const std::vector<Result> results = harness.Run();
    global_ba.set_publish_hook({});

    EXPECT_TRUE(results.empty());
    EXPECT_EQ(global_ba.num_runs_interrupted(), 1u);
    EXPECT_EQ(global_ba.num_runs_budget_reached(), 0u);
}

// An unreached budget is a full run: more than one iteration, not counted as reached.
TEST(GlobalBundleAdjusterTest, UnreachedBudgetIsAFullRun) {
    Harness harness(GlobalBaOptions{.time_budget_s = 3600.0});
    harness.SendMap(kMap);
    harness.SendCorrection(kMap, 1);
    const std::vector<Result> results = harness.Run();

    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(harness.global_ba().num_runs_budget_reached(), 0u);
    EXPECT_EQ(harness.global_ba().num_runs_interrupted(), 0u);
}

TEST(GlobalBundleAdjusterTest, RejectsInvalidTimeBudget) {
    for (const double budget : {std::numeric_limits<double>::quiet_NaN(), 0.0, -1.0,
                                -std::numeric_limits<double>::infinity()}) {
        SCOPED_TRACE(budget);
        EXPECT_THROW(GlobalBundleAdjuster<Extractor>(GlobalBaOptions{.time_budget_s = budget}),
                     std::invalid_argument);
    }
    EXPECT_NO_THROW(GlobalBundleAdjuster<Extractor>(GlobalBaOptions{.time_budget_s =
                                                                        std::numeric_limits<double>::infinity()}));
    EXPECT_NO_THROW(GlobalBundleAdjuster<Extractor>(GlobalBaOptions{.time_budget_s = 0.5}));
    EXPECT_NO_THROW(GlobalBundleAdjuster<Extractor>{});
}

} // namespace
} // namespace voyahslam::global_ba
