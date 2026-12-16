// GrpcObserverTest: the gRPC observer on a real SLAM run, watched over loopback
// TCP (DESIGN "gRPC Event Observer", Testing). The run is the synthetic stereo
// sequence of SlamTest.MapFollowerMirrorsMapper; no dataset is used. A remote
// client's AtlasMirror is compared with the Tracker's own replica
// (TrackerTestAccess::Atlas), the exact equality of D-06.
//
// Label integration: run by check_all, `ctest -L integration -R GrpcObserver`.
// No mutex anywhere in these tests: results cross threads through atomics and
// moodycamel queues.

#include <test_access.h>

#include <gtest/gtest.h>

#include <concurrentqueue.h>

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>
#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/remote/atlas_mirror.h>
#include <voyahslam/remote/image_store.h>
#include <voyahslam/remote/image_types.h>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/remote/stream_options.h>

#include "image_downscale.h"
#include "remote_run.h"
#include "support/atlas_equality.h"
#include "support/event_equality.h"

using namespace voyahslam;

namespace {

using remote_test::FrameIndexOf;
using remote_test::RemoteRun;
using remote_test::RemoteRunOptions;
using remote_test::WaitUntil;
using TrackedEvent = events::FrameTracked<features::OrbFeatureExtractor>;
using TransactionEvent = events::MapTransaction<features::OrbFeatureExtractor>;
using std::chrono::milliseconds;
using std::chrono::seconds;
using std::chrono::steady_clock;

int64_t NowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(steady_clock::now().time_since_epoch())
        .count();
}

remote::StreamOptions TrackingOnly() {
    remote::StreamOptions options;
    options.groups = {remote::SourceGroup::Tracking};
    return options;
}

// What one remote client does in these tests: an ObserverClient over TCP whose
// handlers feed an AtlasMirror, count what arrives, optionally collect the events
// (a queue the test drains after Stop()) and run a tap on the reader thread. Its
// event handler and image handler can each be held: a held handler stops reading,
// which is how gRPC flow control slows the server's writer for this client only.
// The destructor releases both and stops the client, so a failed assertion leaves
// no thread stuck. The client is the last member: its reader threads end first.
class WatchingClient {
public:
    using EventTap = std::function<void(const events::EventPtr&)>;
    using ImageSink = std::function<void(remote::ReceivedImage&&)>;

    struct Config {
        remote::StreamOptions stream = remote::StreamOptions::Everything();
        bool collect = false;
        EventTap tap;
    };

    explicit WatchingClient(const std::string& target) : WatchingClient(target, Config{}) {}
    WatchingClient(const std::string& target, Config config)
        : collect_(config.collect), tap_(std::move(config.tap)), client_(remote::ObserverClientOptions{.target = target}) {
        remote::EventHandlers handlers;
        handlers.on_hello = [this](const remote::ServerHello&) { hellos_.fetch_add(1); };
        handlers.on_snapshot_begin = [this](uint64_t) { begins_.fetch_add(1); };
        handlers.on_snapshot_end = [this](uint64_t position) {
            end_position_.store(position);
            ends_.fetch_add(1);
        };
        handlers.on_gap = [this](uint64_t, uint64_t) { gaps_.fetch_add(1); };
        handlers.on_closed = [this](const remote::StreamStatus& status) {
            status_code_.store(status.code);
            closed_.store(true);
        };
        // Runs after the mirror applied the event (AtlasMirror::MakeHandlers).
        handlers.on_event = [this](events::EventPtr event) {
            events_.fetch_add(1);
            if (mirror_.in_sync()) {
                // The mirror's position is k + 1 after the first live event.
                if (live_events_.fetch_add(1) == 0) first_live_position_.store(mirror_.stream_position());
            }
            if (tap_) tap_(event);
            if (collect_) queue_.enqueue(std::move(event));
            while (hold_events_.load()) std::this_thread::sleep_for(milliseconds(1));
        };
        client_.Subscribe(mirror_.MakeHandlers(std::move(handlers)), std::move(config.stream));
    }

    ~WatchingClient() {
        hold_events_.store(false);
        hold_images_.store(false);
        client_.Stop();
    }
    WatchingClient(const WatchingClient&) = delete;
    WatchingClient& operator=(const WatchingClient&) = delete;

    // Opens the image stream; `sink` runs on the image reader thread, after the
    // image handler was released (see HoldImages).
    void SubscribeImages(remote::ImageStreamOptions options, ImageSink sink = {}) {
        remote::ImageHandlers handlers;
        handlers.on_image = [this, sink = std::move(sink)](remote::ReceivedImage&& image) {
            while (hold_images_.load()) std::this_thread::sleep_for(milliseconds(1));
            const uint64_t bits = std::bit_cast<uint64_t>(image.timestamp);
            if (sink) sink(std::move(image));
            last_image_bits_.store(bits);
            images_.fetch_add(1);
        };
        handlers.on_closed = [this](const remote::StreamStatus&) { images_closed_.store(true); };
        client_.SubscribeImages(std::move(handlers), std::move(options));
    }

    void HoldEvents(bool hold) { hold_events_.store(hold); }
    void HoldImages(bool hold) { hold_images_.store(hold); }
    // Cancels both streams and joins the reader threads: the mirror and the
    // collected events may be read afterwards.
    void Stop() { client_.Stop(); }

    [[nodiscard]] remote::AtlasMirror& mirror() { return mirror_; }
    [[nodiscard]] int hellos() const { return hellos_.load(); }
    [[nodiscard]] int begins() const { return begins_.load(); }
    [[nodiscard]] int ends() const { return ends_.load(); }
    [[nodiscard]] int gaps() const { return gaps_.load(); }
    [[nodiscard]] uint64_t end_position() const { return end_position_.load(); }
    [[nodiscard]] size_t events() const { return events_.load(); }
    [[nodiscard]] size_t live_events() const { return live_events_.load(); }
    [[nodiscard]] uint64_t first_live_position() const { return first_live_position_.load(); }
    [[nodiscard]] bool closed() const { return closed_.load(); }
    [[nodiscard]] size_t images() const { return images_.load(); }
    [[nodiscard]] uint64_t last_image_bits() const { return last_image_bits_.load(); }

    // The collected events in arrival order; the reader thread has ended.
    std::vector<events::EventPtr> TakeEvents() {
        std::vector<events::EventPtr> taken;
        events::EventPtr event;
        while (queue_.try_dequeue(event)) taken.push_back(std::move(event));
        return taken;
    }

private:
    const bool collect_;
    const EventTap tap_;
    remote::AtlasMirror mirror_;
    moodycamel::ConcurrentQueue<events::EventPtr> queue_;
    std::atomic<bool> hold_events_{false};
    std::atomic<bool> hold_images_{false};
    std::atomic<int> hellos_{0};
    std::atomic<int> begins_{0};
    std::atomic<int> ends_{0};
    std::atomic<int> gaps_{0};
    std::atomic<uint64_t> end_position_{0};
    std::atomic<size_t> events_{0};
    std::atomic<size_t> live_events_{0};
    std::atomic<uint64_t> first_live_position_{0};
    std::atomic<bool> closed_{false};
    std::atomic<int> status_code_{-1};
    std::atomic<size_t> images_{0};
    std::atomic<uint64_t> last_image_bits_{0};
    std::atomic<bool> images_closed_{false};
    remote::ObserverClient client_;
};

// Until the server has registered `count` event streams (so a client is attached
// before SLAM starts and sees the run from its first event).
bool WaitForClients(RemoteRun& run, uint32_t count) {
    return WaitUntil([&] { return run.server().stats().clients >= count; });
}

// Mirror and replica both hold something worth comparing.
void ExpectNonTrivialAtlas(const tracking::AtlasReplica<features::OrbFeatureExtractor>& atlas) {
    ASSERT_FALSE(atlas.map_ids().empty());
    size_t keyframes = 0;
    for (const map::MapId id : atlas.map_ids()) keyframes += atlas.map(id)->num_keyframes();
    EXPECT_GT(keyframes, 0u);
}

// The tracer: one client, default options, from before the first frame to the end
// of a real run. D-06: its Atlas equals the Tracker's replica exactly, the
// reference distance of every point included.
TEST(GrpcObserverTest, RemoteClientMirrorsTrackerAtlas) {
    RemoteRun run;
    run.StartServer();
    WatchingClient client(run.target());
    ASSERT_TRUE(WaitForClients(run, 1));
    run.StartSlam();

    ASSERT_TRUE(run.FeedAll());
    ASSERT_TRUE(run.StopAndDrain());
    ASSERT_TRUE(run.WaitForCatchUp(client.mirror()));
    client.Stop();

    const auto& tracker_atlas = tracking::TrackerTestAccess::Atlas(run.slam().tracker());
    ExpectNonTrivialAtlas(tracker_atlas);
    ExpectNonTrivialAtlas(client.mirror().atlas());
    remote_test::ExpectAtlasEqual(client.mirror().atlas(), tracker_atlas);
    // The run grew a map: more than the initial keyframe, every frame processed.
    const map::MapId active = *tracker_atlas.active_map();
    EXPECT_GT(tracker_atlas.map(active)->num_keyframes(), 2u);
    EXPECT_EQ(run.slam().tracker().num_processed(), run.options().num_frames);
    std::printf("[ info ] %zu keyframes, %u points, %zu events seen by the client, stream position %llu\n",
                static_cast<size_t>(tracker_atlas.map(active)->num_keyframes()),
                static_cast<unsigned>(tracker_atlas.map(active)->num_points()), client.events(),
                static_cast<unsigned long long>(run.server().stats().stream_position));
    EXPECT_EQ(client.begins(), 1);  // the snapshot of the attach (empty map), no resync
    EXPECT_EQ(run.server().stats().resyncs, 0u);
}

}  // namespace
