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
#include <spdlog/sinks/ringbuffer_sink.h>
#include <support/test_measurements.h>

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
#include <voyahslam/events/observable.h>
#include <voyahslam/events/subscription.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/logging/logger.h>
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

// Timestamp of a measurement of either kind.
double TimestampOf(const features::TMeasurement<features::OrbFeatureExtractor>& measurement) {
    return std::visit([](const auto& m) { return m.timestamp(); }, measurement);
}

// Features of the (left) image of a measurement of either kind, and its descriptor columns.
struct StubShape {
    Eigen::Index points = 0;
    Eigen::Index descriptors = 0;
};
StubShape ShapeOf(const features::TMeasurement<features::OrbFeatureExtractor>& measurement) {
    if (const auto* mono = std::get_if<remote_test::TestMono>(&measurement)) {
        return {mono->points().cols(), mono->descriptors().cols()};
    }
    const auto& left = std::get<remote_test::TestBino>(measurement).left();
    return {left.points().cols(), left.descriptors().cols()};
}

size_t Count(const std::vector<events::EventPtr>& events, events::EventType type) {
    return static_cast<size_t>(std::count_if(events.begin(), events.end(),
                                             [type](const events::EventPtr& event) { return event->type == type; }));
}

// Four clients in one run: A from the start, D (tracking only) from the start,
// C (map and poses) at frame 20 and B (everything) at frame 40, each joining a
// run that is already going (the later two get a snapshot, D-03).
TEST(GrpcObserverTest, SeveralClientsDuringARun) {
    RemoteRun run;
    run.StartServer();
    WatchingClient a(run.target(), {.collect = true});
    WatchingClient d(run.target(), {.stream = TrackingOnly(), .collect = true});
    ASSERT_TRUE(WaitForClients(run, 2));
    run.StartSlam();

    std::unique_ptr<WatchingClient> b;
    std::unique_ptr<WatchingClient> c;
    ASSERT_TRUE(run.FeedAll([&](size_t i) {
        if (i == 20) {
            c = std::make_unique<WatchingClient>(
                run.target(), WatchingClient::Config{.stream = remote::StreamOptions::MapAndPoses(), .collect = true});
            EXPECT_TRUE(WaitUntil([&] { return c->ends() >= 1; })) << "no snapshot for C";
        }
        if (i == 40) {
            b = std::make_unique<WatchingClient>(run.target());
            EXPECT_TRUE(WaitUntil([&] { return b->ends() >= 1; })) << "no snapshot for B";
        }
    }));
    ASSERT_NE(b, nullptr);
    ASSERT_NE(c, nullptr);
    ASSERT_TRUE(run.StopAndDrain());
    ASSERT_TRUE(run.WaitForCatchUp(a.mirror()));
    ASSERT_TRUE(run.WaitForCatchUp(b->mirror()));
    // C and D read no mirror position: wait until their last frame arrived.
    const uint64_t final_position = run.server().stats().stream_position;
    ASSERT_TRUE(WaitUntil([&] { return d.events() > 0 && c->events() > 0; }));
    a.Stop();
    b->Stop();
    c->Stop();
    d.Stop();

    const auto& tracker_atlas = tracking::TrackerTestAccess::Atlas(run.slam().tracker());
    ExpectNonTrivialAtlas(tracker_atlas);
    EXPECT_EQ(run.server().stats().resyncs, 0u);

    // A (from the start) and B (mid-run, snapshot of the live Atlas) both end equal to
    // the Tracker's replica (D-03, D-06).
    remote_test::ExpectAtlasEqual(a.mirror().atlas(), tracker_atlas);
    remote_test::ExpectAtlasEqual(b->mirror().atlas(), tracker_atlas);

    // LATE-01 adjacency: B's snapshot says "the server's first k events"; its first live
    // event is the server's k + 1 (the mirror's position after it) and every later one
    // follows: the live events it saw are exactly the server's events k + 1 .. n.
    EXPECT_EQ(b->begins(), 1);
    EXPECT_EQ(b->ends(), 1);
    const uint64_t k = b->end_position();
    EXPECT_GT(k, 0u);
    EXPECT_EQ(b->first_live_position(), k + 1);
    EXPECT_EQ(b->live_events(), final_position - k);
    // A saw every event; B saw the snapshot's transactions and then the live ones.
    EXPECT_EQ(a.live_events(), final_position);

    // C (map and poses): MapTransactions and FrameTracked as stubs without descriptors,
    // with the measurement's timestamp (D-08).
    const std::vector<events::EventPtr> got_c = c->TakeEvents();
    EXPECT_EQ(c->begins(), 1);
    size_t transactions = 0;
    size_t stub_frames = 0;
    size_t nonzero_timestamps = 0;
    size_t tracked_c = 0;
    for (const events::EventPtr& event : got_c) {
        if (event->type == events::EventType::MapTransaction) {
            ++transactions;
            for (const auto& frame : static_cast<const TransactionEvent&>(*event).added_frames) {
                ASSERT_TRUE(frame.measurement);
                const double timestamp = TimestampOf(*frame.measurement);
                const size_t index = FrameIndexOf(timestamp);
                ASSERT_LT(index, run.sequence().frames.size());
                remote_test::ExpectBitEqual(timestamp, run.sequence().frames[index].measurement.timestamp(),
                                            "NewFrame timestamp");
                const StubShape shape = ShapeOf(*frame.measurement);
                EXPECT_EQ(shape.points, 0);
                EXPECT_EQ(shape.descriptors, 0);
                ++stub_frames;
                if (timestamp != 0.0) ++nonzero_timestamps;
            }
        } else if (event->type == events::EventType::FrameTracked) {
            ++tracked_c;
            const auto& tracked = static_cast<const TrackedEvent&>(*event);
            ASSERT_TRUE(tracked.measurement);
            const size_t index = FrameIndexOf(tracked.timestamp);
            ASSERT_LT(index, run.sequence().frames.size());
            remote_test::ExpectBitEqual(TimestampOf(*tracked.measurement), tracked.timestamp, "FrameTracked stub");
            remote_test::ExpectBitEqual(tracked.timestamp, run.sequence().frames[index].measurement.timestamp(),
                                        "FrameTracked timestamp");
            const StubShape shape = ShapeOf(*tracked.measurement);
            EXPECT_EQ(shape.points, 0);
            EXPECT_EQ(shape.descriptors, 0);
        } else {
            ADD_FAILURE() << "C received a " << static_cast<int>(event->type) << " it did not select";
        }
    }
    EXPECT_GE(transactions, 1u);
    EXPECT_GE(stub_frames, 1u);
    EXPECT_GE(nonzero_timestamps, 1u);  // frame 0 has the timestamp 0; later keyframes do not
    EXPECT_GT(tracked_c, 0u);

    // D (tracking only): the FrameTracked events of the whole run, no MapTransaction and
    // no snapshot (D-08a).
    const std::vector<events::EventPtr> got_d = d.TakeEvents();
    const std::vector<events::EventPtr> got_a = a.TakeEvents();
    EXPECT_EQ(d.begins(), 0);
    EXPECT_EQ(d.ends(), 0);
    EXPECT_EQ(Count(got_d, events::EventType::MapTransaction), 0u);
    EXPECT_GT(Count(got_d, events::EventType::FrameTracked), 0u);
    EXPECT_EQ(Count(got_d, events::EventType::FrameTracked), Count(got_a, events::EventType::FrameTracked));
    EXPECT_EQ(Count(got_d, events::EventType::TrackingLost), Count(got_a, events::EventType::TrackingLost));
    for (const events::EventPtr& event : got_d) {
        EXPECT_TRUE(event->type == events::EventType::FrameTracked || event->type == events::EventType::TrackingLost ||
                    event->type == events::EventType::InitializationMeasurement ||
                    event->type == events::EventType::RelocalizedInMap)
            << "D received type " << static_cast<int>(event->type);
    }
    std::printf("[ info ] B joined at stream position %llu of %llu; C saw %zu transactions, %zu FrameTracked; "
                "D saw %zu FrameTracked\n",
                static_cast<unsigned long long>(k), static_cast<unsigned long long>(final_position), transactions,
                tracked_c, Count(got_d, events::EventType::FrameTracked));
}

// Captures the warnings of the "ObserverServer" logger while it lives (the
// overflow warning names the bytes the client's queue held).
class LogCapture {
public:
    LogCapture()
        : sink_(std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(64)),
          logger_(Logger::CreateLogger("ObserverServer")) {
        logger_->sinks().push_back(sink_);
    }
    ~LogCapture() { logger_->sinks().pop_back(); }
    LogCapture(const LogCapture&) = delete;
    LogCapture& operator=(const LogCapture&) = delete;

    [[nodiscard]] std::vector<std::string> Warnings() const {
        std::vector<std::string> lines;
        for (const auto& message : sink_->last_raw(64)) {
            if (message.level == spdlog::level::warn) lines.emplace_back(message.payload.begin(), message.payload.end());
        }
        return lines;
    }

private:
    std::shared_ptr<spdlog::sinks::ringbuffer_sink_mt> sink_;
    std::shared_ptr<spdlog::logger> logger_;
};

// A FrameTracked of a few hundred KiB (a measurement of 1500 features per camera)
// that only adds bytes to the stream: the Tracker's replica and the mirror ignore
// it (a stalled client of a real, longer run falls behind with the same kind of
// traffic: MapTransactions of a loop correction).
std::shared_ptr<TrackedEvent> MakeBallast(size_t index) {
    auto ballast = std::make_shared<TrackedEvent>();
    ballast->map_id = map::MapId{1};
    ballast->timestamp = 1.0e6 + static_cast<double>(index);
    ballast->measurement = test::Share<features::OrbFeatureExtractor>(test::MakeBinocular(1500, ballast->timestamp));
    return ballast;
}

// A client whose handler is held for frames 10 to 30 falls behind the server's
// byte bound: the server resyncs it with a fresh snapshot (D-05) and it still ends
// equal to the Tracker's replica; SLAM processes every frame.
//
// The synthetic run's whole stream is 4.5 MB (139 events, the largest 70 KB), and
// gRPC's flow-control windows and the kernel's socket buffers absorb that much
// from a client that stopped reading, whatever bound the server holds (measured:
// at 512 KiB, no queue builds up; even at 512 bytes it overflows in about one run
// in five, by a race between the observer and the writer). So the stall is
// filled with ballast events (MakeBallast) published into the server's inbox
// next to the run's own events, until the server counts an overflow.
TEST(GrpcObserverTest, SlowClientResyncsAndEndsEqual) {
    RemoteRunOptions options;
    options.server.max_pending_bytes = uint64_t{512} << 10;
    LogCapture capture;
    RemoteRun run(options);
    run.StartServer();
    events::Observable ballast_source;
    const events::Subscription ballast_subscription = ballast_source.ConnectAsync(run.server().inbox());
    WatchingClient slow(run.target());
    ASSERT_TRUE(WaitForClients(run, 1));
    run.StartSlam();

    size_t ballast_published = 0;
    ASSERT_TRUE(run.FeedAll([&](size_t i) {
        if (i == 10) {
            slow.HoldEvents(true);
            // The client's reader stops after the event it holds; gRPC and the
            // kernel absorb some megabytes before the server's writer blocks, so
            // keep publishing (bounded) until the server counts the overflow.
            while (run.server().stats().dropped_messages == 0 && ballast_published < 400) {
                for (size_t k = 0; k < 10; ++k) ballast_source.Notify(MakeBallast(ballast_published++));
                EXPECT_TRUE(WaitUntil([&] { return run.server().inbox().size_approx() == 0; }));
            }
        }
        if (i == 30) slow.HoldEvents(false);
    }));
    ASSERT_TRUE(run.StopAndDrain());
    ASSERT_TRUE(run.WaitForCatchUp(slow.mirror()));
    slow.Stop();

    const remote::ObserverStats stats = run.server().stats();
    std::printf("[ info ] max_pending_bytes %llu, %zu ballast events: resyncs %llu, gaps %llu, dropped messages %llu, "
                "snapshots seen %d\n",
                static_cast<unsigned long long>(options.server.max_pending_bytes), ballast_published,
                static_cast<unsigned long long>(stats.resyncs), static_cast<unsigned long long>(stats.gaps),
                static_cast<unsigned long long>(stats.dropped_messages), slow.begins());
    for (const std::string& warning : capture.Warnings()) std::printf("[ info ] server: %s\n", warning.c_str());
    // Every frame was processed whatever the stalled client did (D-05).
    EXPECT_EQ(run.slam().tracker().num_processed(), run.options().num_frames);
    EXPECT_GE(stats.resyncs, 1u);
    EXPECT_GE(slow.begins(), 2);
    EXPECT_EQ(slow.gaps(), 0);  // a client with snapshots is resynced, never sent a Gap

    const auto& tracker_atlas = tracking::TrackerTestAccess::Atlas(run.slam().tracker());
    ExpectNonTrivialAtlas(tracker_atlas);
    remote_test::ExpectAtlasEqual(slow.mirror().atlas(), tracker_atlas);
}

// While one client's image stream is stalled (its image handler is blocked) and
// raw 1024 x 1024 RGB images are published every frame, and another client's event
// stream is stalled too, SLAM and the healthy clients are not delayed (D-05, D-15,
// D-23): the stalled client's own event stream keeps flowing (every FrameTracked
// arrives within 1 s of its Track() call), and Slam::Stop() and
// ObserverServer::Stop() return in bounded time with both streams still stalled.
TEST(GrpcObserverTest, StalledStreamsDelayNothing) {
    RemoteRunOptions options;
    options.num_frames = 60;
    options.publish_images = true;  // raw 1024 x 1024 RGB, every frame
    RemoteRun run(options);
    run.StartServer();
    const size_t n = options.num_frames;
    std::vector<std::atomic<int64_t>> track_ns(n);
    std::vector<std::atomic<int64_t>> arrival_ns(n);  // client H
    std::atomic<size_t> reference_tracked{0};         // client G
    std::atomic<size_t> reference_lost{0};
    const auto arrival_tap = [&](const events::EventPtr& event) {
        if (event->type != events::EventType::FrameTracked) return;
        const size_t index = FrameIndexOf(static_cast<const TrackedEvent&>(*event).timestamp);
        if (index < n) arrival_ns[index].store(NowNs());
    };

    // H: tracking events, and a raw image stream whose handler never returns.
    WatchingClient h(run.target(), {.stream = TrackingOnly(), .tap = arrival_tap});
    h.HoldImages(true);
    h.SubscribeImages({.downscale = 1, .format = remote::ImageFormat::Raw});
    // G: a healthy reference for what the Tracker published.
    WatchingClient g(run.target(), {.stream = TrackingOnly(), .tap = [&](const events::EventPtr& event) {
                                        if (event->type == events::EventType::FrameTracked) reference_tracked.fetch_add(1);
                                        if (event->type == events::EventType::TrackingLost) reference_lost.fetch_add(1);
                                    }});
    // S: every event, and an event handler that never returns.
    WatchingClient s(run.target());
    s.HoldEvents(true);
    ASSERT_TRUE(WaitForClients(run, 3));
    ASSERT_TRUE(WaitUntil([&] { return run.server().stats().image_clients >= 1; }));
    run.StartSlam();

    const auto feed_start = steady_clock::now();
    for (size_t i = 0; i < n; ++i) {
        track_ns[i].store(NowNs());
        ASSERT_TRUE(run.FeedFrame(i)) << "frame " << i;
    }
    const auto feed_time = steady_clock::now() - feed_start;

    // SLAM stops promptly although a stream of each kind is stalled (D-05).
    const auto stop_start = steady_clock::now();
    run.slam().Stop();
    const auto slam_stop_time = steady_clock::now() - stop_start;
    EXPECT_LT(slam_stop_time, seconds(5));
    ASSERT_TRUE(run.DrainAfterStop());

    // H and G got every FrameTracked of the run: the frames after the init frame, less
    // those the Tracker lost.
    ASSERT_TRUE(WaitUntil([&] {
        return h.events() > 0 && g.events() > 0 && reference_tracked.load() + reference_lost.load() >= n - options.init_frames;
    })) << "tracked " << reference_tracked.load() << " lost " << reference_lost.load();
    ASSERT_TRUE(WaitUntil([&] { return h.events() == g.events(); }));
    EXPECT_EQ(reference_tracked.load() + reference_lost.load(), n - options.init_frames);
    EXPECT_GT(reference_tracked.load(), 0u);

    // D-23: the stalled image stream did not hold the events up.
    int64_t max_latency_ns = 0;
    size_t received = 0;
    for (size_t i = 0; i < n; ++i) {
        const int64_t arrival = arrival_ns[i].load();
        if (arrival == 0) continue;
        ++received;
        const int64_t latency = arrival - track_ns[i].load();
        max_latency_ns = std::max(max_latency_ns, latency);
        EXPECT_LT(latency, int64_t{1'000'000'000}) << "FrameTracked of frame " << i << " arrived " << latency / 1'000'000 << " ms after Track()";
    }
    EXPECT_EQ(received, reference_tracked.load());

    // The stalls were real: no image reached H, and the server replaced the images
    // its stalled handler never took; the intake took every image, none dropped.
    const remote::ObserverStats stats = run.server().stats();
    EXPECT_EQ(h.images(), 0u);
    EXPECT_EQ(stats.image_intake_pushed, n);
    EXPECT_GT(stats.image_replaced, 0u);
    EXPECT_EQ(stats.image_intake_dropped, 0u);
    EXPECT_EQ(stats.resyncs, 0u);

    // The server stops promptly with both streams still stalled (D-15).
    const auto server_stop_start = steady_clock::now();
    run.server().Stop();
    const auto server_stop_time = steady_clock::now() - server_stop_start;
    EXPECT_LT(server_stop_time, seconds(3));
    std::printf("[ info ] %zu frames fed in %lld ms; max FrameTracked latency %.1f ms over %zu events; images "
                "replaced %llu; Slam::Stop %lld ms, ObserverServer::Stop %lld ms\n",
                n, static_cast<long long>(std::chrono::duration_cast<milliseconds>(feed_time).count()),
                static_cast<double>(max_latency_ns) / 1e6, received, static_cast<unsigned long long>(stats.image_replaced),
                static_cast<long long>(std::chrono::duration_cast<milliseconds>(slam_stop_time).count()),
                static_cast<long long>(std::chrono::duration_cast<milliseconds>(server_stop_time).count()));

    // The clients are released and destroyed (in reverse order) with the test.
    h.HoldImages(false);
    s.HoldEvents(false);
}

void ExpectPixelsEqual(const remote::ReceivedImage& received, const images::Image<uint8_t, 3>& expected) {
    ASSERT_TRUE((std::holds_alternative<images::Image<uint8_t, 3>>(received.image)));
    const auto& actual = std::get<images::Image<uint8_t, 3>>(received.image);
    ASSERT_EQ(actual.Width(), expected.Width());
    ASSERT_EQ(actual.Height(), expected.Height());
    size_t different = 0;
    for (unsigned y = 0; y < expected.Height(); ++y) {
        for (unsigned x = 0; x < expected.Width(); ++x) {
            for (unsigned c = 0; c < 3; ++c) different += actual.At(y, x, c) != expected.At(y, x, c) ? 1 : 0;
        }
    }
    EXPECT_EQ(different, 0u) << "samples that differ";
}

// In a real run with images published next to Track() under the measurement's
// timestamp, a client's ImageStore finds the image of a FrameTracked and of a
// keyframe by exact timestamp, and the pixels are the downscaled published image
// (D-17).
TEST(GrpcObserverTest, ImagesMatchFramesByTimestamp) {
    RemoteRunOptions options;
    options.num_frames = 60;
    options.publish_images = true;
    options.image_width = 320;
    options.image_height = 240;
    RemoteRun run(options);
    run.StartServer();
    const size_t n = options.num_frames;

    // Index() runs on the event reader thread, Add() on the image reader thread
    // (the store's hand-over is lock-free); the lookups run on the test thread
    // after both threads ended.
    remote::ImageStore store;
    WatchingClient client(run.target(), {.collect = true, .tap = [&](const events::EventPtr& event) { store.Index(*event); }});
    client.SubscribeImages({}, [&](remote::ReceivedImage&& image) { store.Add(std::move(image)); });
    ASSERT_TRUE(WaitForClients(run, 1));
    ASSERT_TRUE(WaitUntil([&] { return run.server().stats().image_clients >= 1; }));
    run.StartSlam();

    ASSERT_TRUE(run.FeedAll());
    ASSERT_TRUE(run.StopAndDrain());
    ASSERT_TRUE(run.WaitForCatchUp(client.mirror()));
    // The newest image is always delivered (latest-only replaces older ones only).
    const uint64_t last_timestamp_bits = std::bit_cast<uint64_t>(run.sequence().frames[n - 1].measurement.timestamp());
    ASSERT_TRUE(WaitUntil([&] { return client.last_image_bits() == last_timestamp_bits; }));
    client.Stop();
    EXPECT_GT(client.images(), 0u);

    // The last FrameTracked and the newest keyframe of the event stream.
    const std::vector<events::EventPtr> got = client.TakeEvents();
    const TrackedEvent* last_tracked = nullptr;
    const events::NewFrame<features::OrbFeatureExtractor>* newest_keyframe = nullptr;
    for (const events::EventPtr& event : got) {
        if (event->type == events::EventType::FrameTracked) last_tracked = static_cast<const TrackedEvent*>(event.get());
        if (event->type == events::EventType::MapTransaction) {
            const auto& transaction = static_cast<const TransactionEvent&>(*event);
            if (!transaction.added_frames.empty()) newest_keyframe = &transaction.added_frames.back();
        }
    }
    ASSERT_NE(last_tracked, nullptr);
    ASSERT_NE(newest_keyframe, nullptr);

    // FrameTracked: its timestamp is the last frame's, so its image is the newest one.
    const size_t tracked_index = FrameIndexOf(last_tracked->timestamp);
    ASSERT_EQ(tracked_index, n - 1) << "the run ended with a frame that was not tracked";
    const remote::ReceivedImage* tracked_image = store.ImageFor(*last_tracked);
    ASSERT_NE(tracked_image, nullptr);
    EXPECT_EQ(tracked_image->camera, remote::Camera::Left);
    EXPECT_EQ(tracked_image->downscale, 2u);
    EXPECT_EQ(tracked_image->source_width, options.image_width);
    EXPECT_EQ(tracked_image->source_height, options.image_height);
    remote_test::ExpectBitEqual(tracked_image->timestamp, last_tracked->timestamp, "image timestamp");
    ExpectPixelsEqual(*tracked_image, remote::detail::BoxDownscale<3>(
                                          remote_test::SyntheticImage(tracked_index, options.image_width, options.image_height), 2));

    // The newest keyframe: through its Frame id (the index filled by Index()). The
    // image stream is latest-only, so its image may not be there any more: then the
    // lookup is a plain nullptr (D-17, Pitfall 15), and when it is there it is the
    // frame's own.
    const double keyframe_timestamp = TimestampOf(*newest_keyframe->measurement);
    const size_t keyframe_index = FrameIndexOf(keyframe_timestamp);
    ASSERT_LT(keyframe_index, n);
    const bool keyframe_image_held = store.Find(keyframe_timestamp, remote::Camera::Left) != nullptr;
    const remote::ReceivedImage* keyframe_image = store.ImageForFrame(newest_keyframe->id);
    EXPECT_EQ(keyframe_image != nullptr, keyframe_image_held);
    if (keyframe_image != nullptr) {
        remote_test::ExpectBitEqual(keyframe_image->timestamp, keyframe_timestamp, "keyframe image timestamp");
        ExpectPixelsEqual(*keyframe_image,
                          remote::detail::BoxDownscale<3>(
                              remote_test::SyntheticImage(keyframe_index, options.image_width, options.image_height), 2));
    }
    std::printf("[ info ] %zu images delivered of %zu; newest keyframe is frame %zu (image %s)\n", client.images(), n,
                keyframe_index, keyframe_image_held ? "held" : "replaced by a newer one");
}

}  // namespace
