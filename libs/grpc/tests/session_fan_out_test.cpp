// SessionFanOutTest: the join boundary of a late client, without sockets. The
// tests drive the EventHub (the observer's side) and RunEventSession (the
// handler's side) directly, the way ObserverServer does, with a collecting write
// function in place of gRPC. They prove that a client that registers at any
// moment gets a snapshot of exactly the events up to its join position k and
// then exactly the events k + 1 onward: no gap, no duplicate (D-03, D-04).

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <new>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/observable.h>
#include <voyahslam/events/subscription.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/events/worker_thread.h>
#include <voyahslam/remote/atlas_mirror.h>
#include <voyahslam/remote/stream_options.h>

#include "event_codec.h"
#include "event_hub.h"
#include "measurement_codec.h"
#include "support/atlas_equality.h"
#include "support/test_events.h"
#include "support/transaction_script.h"

using namespace voyahslam;
using remote_test::ExpectAtlasEqual;
using remote_test::TestAtlas;
using remote_test::TransactionScript;

namespace {

using std::chrono::milliseconds;

constexpr size_t kTransactions = 150;
constexpr size_t kTrackingLost = 50;
constexpr size_t kEvents = kTransactions + kTrackingLost;

// Polls `condition` until it holds or the deadline passes (no fixed sleep as
// synchronization).
template <typename Condition>
bool WaitUntil(Condition condition, milliseconds timeout = milliseconds(5000)) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!condition()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::yield();
    }
    return true;
}

// One valid, Mapper-like step on a live map; deterministic in `rng`.
void RandomStep(TransactionScript& script, std::mt19937& rng, std::vector<uint32_t>& live,
                size_t step) {
    if (step == 20) {
        script.NewMap(2, 2, 12);
        live.push_back(2);
        return;
    }
    if (step == 110) {
        script.Merge(1, 2);
        live.erase(std::find(live.begin(), live.end(), 2u));
        return;
    }
    const uint32_t map = live[rng() % live.size()];
    const auto& replica = *script.reference().map(map::MapId{map});
    std::vector<uint32_t> alive;
    for (uint32_t p = 0; p < replica.num_points(); ++p) {
        if (replica.IsAlive(map::MapPointId{p})) alive.push_back(p);
    }
    const auto pick = [&]() { return alive[rng() % alive.size()]; };
    const std::vector<map::FrameId> frames = replica.keyframe_ids();
    switch (alive.empty() ? 2 : rng() % 10) {
        case 0:
        case 1:
            script.AddKeyframe(map);
            return;
        case 2:
        case 3:
        case 4:
            script.AddPoints(map, 3 + static_cast<uint32_t>(rng() % 4));
            return;
        case 5:
        case 6:
            script.UpdatePoints(map, {pick(), pick()});
            return;
        case 7: {
            const uint32_t point = pick();
            const auto& observations = replica.covisibility().Observations(map::MapPointId{point});
            script.RemoveObservation(map, observations[rng() % observations.size()].frame, point);
            return;
        }
        case 8:
            script.RemovePoints(map, {pick()});
            return;
        default:
            if (frames.size() >= 2 && rng() % 2 == 0) {
                const size_t a = rng() % frames.size();
                const size_t b = (a + 1 + rng() % (frames.size() - 1)) % frames.size();
                script.AddLoopEdge(map, frames[a], frames[b]);
            } else {
                script.UpdatePoses(map);
            }
            return;
    }
}

// kEvents events: kTransactions script transactions with a TrackingLost after
// every third; `script` ends holding the state after all of them.
std::vector<events::EventPtr> MakeStream(TransactionScript& script, uint32_t seed) {
    std::mt19937 rng(seed);
    std::vector<uint32_t> live{1};
    std::vector<events::EventPtr> stream;
    script.NewMap(1, 3, 40);
    stream.push_back(script.history().back());
    for (size_t step = 1; step < kTransactions; ++step) {
        RandomStep(script, rng, live, step);
        stream.push_back(script.history().back());
        if (step % 3 == 0) {
            auto lost = std::make_shared<events::TrackingLost>();
            lost->map_id = map::MapId{1};
            lost->timestamp = static_cast<double>(step);
            stream.push_back(std::move(lost));
        }
    }
    // Pad with TrackingLost up to kEvents.
    while (stream.size() < kEvents) {
        auto lost = std::make_shared<events::TrackingLost>();
        lost->map_id = map::MapId{1};
        stream.push_back(std::move(lost));
    }
    return stream;
}

// The Atlas after the first `count` events of `stream`.
TestAtlas ReferenceAt(const std::vector<events::EventPtr>& stream, size_t count) {
    TestAtlas atlas;
    for (size_t i = 0; i < count; ++i) {
        if (stream[i]->type == events::EventType::MapTransaction) {
            atlas.Apply(static_cast<const remote_test::TestTransaction&>(*stream[i]));
        }
    }
    return atlas;
}

// What one handler thread wrote, as a client would see it.
struct ClientRun {
    std::shared_ptr<remote::detail::EventSession> session;
    remote::AtlasMirror mirror;
    remote::detail::DistortionModelCache cache;
    // Written by the handler thread; read after it was joined (except the atomics).
    int hellos = 0;
    int begins = 0;
    int ends = 0;
    uint64_t begin_position = 0;
    uint64_t end_position = 0;
    uint32_t end_count = 0;
    std::vector<uint64_t> snapshot_positions;
    std::vector<uint64_t> live_positions;
    std::vector<remote::v1::Event> snapshot_events;  // the wire messages of the snapshot
    std::unique_ptr<TestAtlas> snapshot_atlas;  // the mirror at SnapshotEnd
    bool ordered = true;                        // Hello, Begin, events, End, events
    std::atomic<uint64_t> last_position{0};
    std::atomic<bool> snapshot_done{false};
    remote::detail::SessionEnd end = remote::detail::SessionEnd::PeerGone;
    std::thread thread;

    ~ClientRun() {
        if (thread.joinable()) thread.join();
    }

    bool Write(const remote::v1::ServerMessage& message) {
        switch (message.payload_case()) {
            case remote::v1::ServerMessage::kHello:
                ordered = ordered && hellos == 0 && begins == 0;
                ++hellos;
                break;
            case remote::v1::ServerMessage::kSnapshotBegin:
                ordered = ordered && hellos == 1 && begins == 0;
                ++begins;
                begin_position = message.snapshot_begin().stream_position();
                mirror.OnSnapshotBegin(begin_position);
                break;
            case remote::v1::ServerMessage::kEvent: {
                const uint64_t position = message.event().stream_position();
                const events::EventPtr event = remote::detail::DecodeEvent(message.event(), cache);
                if (begins > ends) {
                    snapshot_positions.push_back(position);
                    snapshot_events.push_back(message.event());
                } else {
                    ordered = ordered && ends == 1;
                    live_positions.push_back(position);
                    last_position.store(position, std::memory_order_release);
                }
                mirror.OnEvent(event);
                break;
            }
            case remote::v1::ServerMessage::kSnapshotEnd:
                ordered = ordered && begins == 1 && ends == 0;
                ++ends;
                end_position = message.snapshot_end().stream_position();
                end_count = message.snapshot_end().num_transactions();
                mirror.OnSnapshotEnd(end_position);
                snapshot_atlas = std::make_unique<TestAtlas>(mirror.atlas());
                last_position.store(end_position, std::memory_order_release);
                snapshot_done.store(true, std::memory_order_release);
                break;
            case remote::v1::ServerMessage::PAYLOAD_NOT_SET:
                ordered = false;
                break;
        }
        return true;
    }
};

// The observer's side (a hub and its inbox) plus the handler threads. The
// destructor stops everything, so a failed assertion leaves no thread behind.
class FanOutHarness {
public:
    explicit FanOutHarness(uint32_t max_events_per_pass)
        : hub_(remote::detail::EventHubOptions{max_events_per_pass}, inbox_.wake_signal()),
          subscription_(source_.ConnectAsync(inbox_)) {
        hello_.mutable_hello()->set_schema_version(remote::detail::kSchemaVersion);
    }
    ~FanOutHarness() { Shutdown(); }

    remote::detail::EventHub& hub() { return hub_; }
    events::AsyncObserver& inbox() { return inbox_; }

    void Publish(events::EventPtr event) { source_.Notify(std::move(event)); }

    // Registers a session and starts its handler thread (any thread).
    std::unique_ptr<ClientRun> Join(
        const remote::StreamOptions& options = remote::StreamOptions::Everything()) {
        auto run = std::make_unique<ClientRun>();
        run->session = hub_.Register(options);
        ClientRun* raw = run.get();
        run->thread = std::thread([this, raw] {
            raw->end = remote::detail::RunEventSession(
                *raw->session, hello_, stopping_,
                [raw](const remote::v1::ServerMessage& message) { return raw->Write(message); },
                [] { return false; });
        });
        return run;
    }

    // Starts the observer on a real worker thread (as ObserverServer does).
    void StartObserver() {
        observer_ = std::make_unique<events::WorkerThread>(inbox_.wake_signal());
        observer_->Start([this] { return hub_.ProcessPending(inbox_); });
    }

    void Shutdown() {
        if (observer_) observer_->Stop();
        stopping_.store(true, std::memory_order_seq_cst);
        hub_.CloseAll();
    }

private:
    // Declared in the order they are needed: the inbox before the hub that waits
    // on its signal, the source's subscription last.
    events::AsyncObserver inbox_{"SessionFanOutTest"};
    remote::detail::EventHub hub_;
    events::Observable source_;
    events::Subscription subscription_;
    remote::v1::ServerMessage hello_;
    std::atomic<bool> stopping_{false};
    std::unique_ptr<events::WorkerThread> observer_;
};

// The invariants of one client that joined at `join_position` of `stream`.
void ExpectClientCorrect(ClientRun& run, uint64_t join_position,
                         const std::vector<events::EventPtr>& stream) {
    SCOPED_TRACE("join position " + std::to_string(join_position));
    EXPECT_EQ(run.hellos, 1);
    EXPECT_EQ(run.begins, 1);
    EXPECT_EQ(run.ends, 1);
    EXPECT_TRUE(run.ordered);
    EXPECT_EQ(run.begin_position, join_position);
    EXPECT_EQ(run.end_position, join_position);
    // Every snapshot transaction carries the join position, and the end marker
    // counts them.
    EXPECT_EQ(run.end_count, run.snapshot_positions.size());
    for (const uint64_t position : run.snapshot_positions) EXPECT_EQ(position, join_position);
    // Then exactly the events join_position + 1 ... n, each once, in order.
    std::vector<uint64_t> expected;
    for (uint64_t position = join_position + 1; position <= stream.size(); ++position) {
        expected.push_back(position);
    }
    EXPECT_EQ(run.live_positions, expected);
    // The snapshot is the Atlas after exactly join_position events, and the whole
    // stream ends in the Atlas of all of them.
    ASSERT_NE(run.snapshot_atlas, nullptr);
    ExpectAtlasEqual(*run.snapshot_atlas, ReferenceAt(stream, join_position));
    EXPECT_TRUE(run.mirror.in_sync());
    EXPECT_EQ(run.mirror.stream_position(), stream.size());
    ExpectAtlasEqual(run.mirror.atlas(), ReferenceAt(stream, stream.size()));
}

}  // namespace

// Six clients register at seeded random points of a stream of 150 transactions
// and 50 TrackingLost, while the test thread drives the observer one event at a
// time. Each gets a snapshot of the events before it and every later event once.
TEST(SessionFanOutTest, LateJoinersSeeNoGapNoDuplicate) {
    TransactionScript script(/*seed=*/5, /*features_per_keyframe=*/400);
    const std::vector<events::EventPtr> stream = MakeStream(script, /*seed=*/11);
    ASSERT_EQ(stream.size(), kEvents);

    std::mt19937 rng(2024);
    std::vector<size_t> joins;
    for (int i = 0; i < 6; ++i) joins.push_back(rng() % (kEvents + 1));
    joins.push_back(kEvents);  // also one after the last event
    std::sort(joins.begin(), joins.end());

    // The clients are declared first, so the harness (which closes the sessions)
    // is destroyed before their threads are joined, also when an assertion fails.
    std::vector<std::pair<std::unique_ptr<ClientRun>, uint64_t>> clients;
    FanOutHarness harness(/*max_events_per_pass=*/1);
    size_t next_join = 0;
    for (size_t position = 0; position <= kEvents; ++position) {
        // Registered now: the events processed so far are exactly `position`.
        ASSERT_EQ(harness.hub().stream_position(), position);
        while (next_join < joins.size() && joins[next_join] == position) {
            clients.emplace_back(harness.Join(), position);
            ++next_join;
        }
        if (position == kEvents) break;
        harness.Publish(stream[position]);
        ASSERT_TRUE(harness.hub().ProcessPending(harness.inbox()));
    }
    // Admits a client that registered after the last event.
    harness.hub().ProcessPending(harness.inbox());
    ASSERT_EQ(clients.size(), joins.size());

    for (auto& entry : clients) {
        ClientRun& run = *entry.first;
        ASSERT_TRUE(WaitUntil([&] { return run.last_position.load() == kEvents; }))
            << "client of position " << entry.second << " stopped at " << run.last_position.load();
    }
    harness.Shutdown();
    for (auto& entry : clients) {
        ClientRun& run = *entry.first;
        run.thread.join();
        EXPECT_EQ(run.end, remote::detail::SessionEnd::Stopped);
        ExpectClientCorrect(run, entry.second, stream);
    }
}

// Twenty clients register from a second thread while the observer thread (a real
// WorkerThread, 64 events per pass) processes the stream. Each session's join
// position is whatever the observer made it; the snapshot must be the Atlas after
// exactly that many events and the live events must follow without a gap.
TEST(SessionFanOutTest, RegistrationRacingProcessPending) {
    TransactionScript script(/*seed=*/6, /*features_per_keyframe=*/400);
    const std::vector<events::EventPtr> stream = MakeStream(script, /*seed=*/12);
    constexpr size_t kClients = 20;

    std::vector<std::unique_ptr<ClientRun>> clients;  // before the harness, see above
    FanOutHarness harness(/*max_events_per_pass=*/64);
    std::atomic<bool> registrar_done{false};
    harness.StartObserver();
    std::thread registrar([&] {
        for (size_t i = 0; i < kClients; ++i) {
            // Spread over the stream: the i-th client waits for the observer to
            // pass the i-th twentieth of it.
            const uint64_t target = i * kEvents / kClients;
            while (harness.hub().stream_position() < target) std::this_thread::yield();
            clients.push_back(harness.Join());
        }
        registrar_done.store(true, std::memory_order_release);
    });
    for (const events::EventPtr& event : stream) {
        harness.Publish(event);
        std::this_thread::yield();
    }
    registrar.join();
    ASSERT_TRUE(registrar_done.load());
    ASSERT_EQ(clients.size(), kClients);
    for (auto& run : clients) {
        ASSERT_TRUE(WaitUntil([&] { return run->last_position.load() == kEvents; }))
            << "client stopped at " << run->last_position.load();
    }
    harness.Shutdown();
    std::vector<uint64_t> joined_at;
    for (auto& run : clients) {
        run->thread.join();
        EXPECT_EQ(run->end, remote::detail::SessionEnd::Stopped);
        const uint64_t join_position = run->session->join_position.load();
        joined_at.push_back(join_position);
        ExpectClientCorrect(*run, join_position, stream);
    }
    // The clients joined at different points: the boundary was exercised, not
    // the same position twenty times.
    std::sort(joined_at.begin(), joined_at.end());
    joined_at.erase(std::unique(joined_at.begin(), joined_at.end()), joined_at.end());
    EXPECT_GT(joined_at.size(), 1u);
}

// A client that registers before the observer saw any event gets an empty
// snapshot (begin 0, end 0, nothing between) and then every event live.
TEST(SessionFanOutTest, JoinBeforeAnyMapGetsEverythingLive) {
    TransactionScript script(/*seed=*/7, /*features_per_keyframe=*/400);
    const std::vector<events::EventPtr> stream = MakeStream(script, /*seed=*/13);

    std::unique_ptr<ClientRun> run;  // before the harness, see above
    FanOutHarness harness(/*max_events_per_pass=*/64);
    run = harness.Join();
    harness.hub().ProcessPending(harness.inbox());  // admits it at position 0
    ASSERT_TRUE(WaitUntil([&] { return run->snapshot_done.load(std::memory_order_acquire); }));
    EXPECT_EQ(run->begin_position, 0u);
    EXPECT_EQ(run->end_position, 0u);
    EXPECT_EQ(run->end_count, 0u);
    EXPECT_TRUE(run->snapshot_positions.empty());
    EXPECT_TRUE(run->snapshot_atlas->map_ids().empty());

    for (const events::EventPtr& event : stream) harness.Publish(event);
    while (harness.hub().stream_position() < stream.size()) {
        harness.hub().ProcessPending(harness.inbox());
    }
    ASSERT_TRUE(WaitUntil([&] { return run->last_position.load() == kEvents; }));
    harness.Shutdown();
    run->thread.join();
    ExpectClientCorrect(*run, 0, stream);
}

namespace {

// The Event messages a session has queued, in order.
std::vector<remote::detail::MessagePtr> Drain(remote::detail::EventSession& session) {
    std::vector<remote::detail::MessagePtr> messages;
    remote::detail::QueuedItem item;
    while (session.queue.try_dequeue(item)) {
        session.queued_bytes.fetch_sub(item.bytes);
        messages.push_back(std::move(item.message));
    }
    return messages;
}

}  // namespace

// Pattern 4: an event is encoded once per distinct normalized payload key among
// the sessions that selected its type, and sessions with the same key share the
// one message. Two clients that differ only in a flag the event does not carry
// share too.
TEST(SessionFanOutTest, EqualOptionsShareOneEncoding) {
    events::AsyncObserver inbox("EqualOptionsShareOneEncoding");
    remote::detail::EventHub hub(remote::detail::EventHubOptions{1000}, inbox.wake_signal());
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(inbox);

    remote::StreamOptions omit_bow;
    omit_bow.omit_bow = true;
    const auto first = hub.Register();
    const auto second = hub.Register();
    const auto light = hub.Register(remote::StreamOptions::MapAndPoses());
    const auto no_bow = hub.Register(omit_bow);
    EXPECT_TRUE(hub.ProcessPending(inbox));  // admits the four

    TransactionScript script(/*seed=*/3, /*features_per_keyframe=*/50);
    constexpr size_t kEach = 10;
    for (size_t i = 0; i < kEach; ++i) {
        source.Notify(i == 0 ? script.NewMap(1, 2, 12) : script.AddKeyframe(1));
        source.Notify(remote_test::MakeTestFrameTracked());
        source.Notify(remote_test::MakeTestTrackingLost());
    }
    while (hub.ProcessPending(inbox)) {}
    ASSERT_EQ(hub.stream_position(), 3 * kEach);

    // MapTransaction: three keys (default, light, no BoW); FrameTracked: two
    // (omit_bow does not split it); TrackingLost: one.
    EXPECT_EQ(hub.encodes_for_testing(), 3 * kEach + 2 * kEach + 1 * kEach);

    const auto a = Drain(*first);
    const auto b = Drain(*second);
    const auto l = Drain(*light);
    const auto n = Drain(*no_bow);
    ASSERT_EQ(a.size(), 3 * kEach);
    ASSERT_EQ(b.size(), 3 * kEach);
    ASSERT_EQ(l.size(), 3 * kEach);  // Tracking and Mapping groups: all three types
    ASSERT_EQ(n.size(), 3 * kEach);
    for (size_t i = 0; i < a.size(); ++i) {
        SCOPED_TRACE("message " + std::to_string(i));
        EXPECT_EQ(a[i].get(), b[i].get());
        const auto body = a[i]->event().body_case();
        if (body == remote::v1::Event::kMapTransaction) {
            EXPECT_NE(a[i].get(), l[i].get());
            EXPECT_NE(a[i].get(), n[i].get());
            EXPECT_NE(l[i].get(), n[i].get());
        } else if (body == remote::v1::Event::kFrameTracked) {
            EXPECT_NE(a[i].get(), l[i].get());
            EXPECT_EQ(a[i].get(), n[i].get());  // omit_bow is irrelevant to it
        } else {
            EXPECT_EQ(a[i].get(), l[i].get());
            EXPECT_EQ(a[i].get(), n[i].get());
        }
    }
}

// A session that selects nothing of an event costs no encoding of it.
TEST(SessionFanOutTest, UnselectedEventsAreNotEncoded) {
    events::AsyncObserver inbox("UnselectedEventsAreNotEncoded");
    remote::detail::EventHub hub(remote::detail::EventHubOptions{1000}, inbox.wake_signal());
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(inbox);
    remote::StreamOptions only_loops;
    only_loops.groups = {remote::SourceGroup::LoopClosing};
    const auto session = hub.Register(only_loops);
    (void)hub.ProcessPending(inbox);
    // No snapshot wanted: the session went straight to Live.
    EXPECT_EQ(session->state.load(), remote::detail::EventSession::State::Live);

    source.Notify(remote_test::MakeTestTrackingLost());
    source.Notify(remote_test::MakeTestFrameTracked());
    while (hub.ProcessPending(inbox)) {}
    EXPECT_EQ(hub.stream_position(), 2u);
    EXPECT_EQ(hub.encodes_for_testing(), 0u);
    EXPECT_TRUE(Drain(*session).empty());
}

// A light client's snapshot carries stub measurements, no descriptors and no
// BoW, and it still rebuilds a usable Atlas (stubs are never null).
TEST(SessionFanOutTest, SnapshotRespectsPayloadOptions) {
    TransactionScript script(/*seed=*/9, /*features_per_keyframe=*/60);
    FanOutHarness harness(/*max_events_per_pass=*/64);
    harness.StartObserver();
    harness.Publish(script.NewMap(1, 3, 20));
    harness.Publish(script.AddKeyframe(1));
    ASSERT_TRUE(WaitUntil([&] { return harness.hub().stream_position() == 2; }));

    const auto light = harness.Join(remote::StreamOptions::MapAndPoses());
    const auto full = harness.Join();
    ASSERT_TRUE(WaitUntil([&] { return light->snapshot_done.load() && full->snapshot_done.load(); }));
    harness.Shutdown();

    ASSERT_FALSE(light->snapshot_events.empty());
    size_t frames = 0;
    size_t observations = 0;
    for (const remote::v1::Event& event : light->snapshot_events) {
        const remote::v1::MapTransaction& tx = event.map_transaction();
        EXPECT_TRUE(tx.descriptors_omitted());
        EXPECT_TRUE(tx.new_descriptors().empty());
        EXPECT_TRUE(tx.updated_descriptors().empty());
        for (const remote::v1::NewFrame& frame : tx.added_frames()) {
            ++frames;
            EXPECT_TRUE(frame.measurement().has_stub());
            EXPECT_EQ(frame.bow().words_size(), 0);
            EXPECT_EQ(frame.features().nodes_size(), 0);
            observations += static_cast<size_t>(frame.observed_features_size());
        }
        observations += static_cast<size_t>(tx.added_observations_size());
    }
    EXPECT_EQ(frames, 3u + 1u);
    EXPECT_GT(observations, 0u);  // MapAndPoses keeps the observations
    // The full client's snapshot has the images.
    bool full_has_images = false;
    for (const remote::v1::Event& event : full->snapshot_events) {
        for (const remote::v1::NewFrame& frame : event.map_transaction().added_frames()) {
            full_has_images = full_has_images || frame.measurement().has_monocular();
        }
    }
    EXPECT_TRUE(full_has_images);
    EXPECT_EQ(light->snapshot_atlas->map_ids().size(), 1u);
}

// The observer thread never dies of an exception (WR-01): an event that throws
// while it is applied or encoded (std::bad_alloc on a large map, for example)
// is counted and the sessions that selected its type are closed, so none of
// them misses it silently; every other session keeps its stream. The replica
// missed a MapTransaction, so a later snapshot client is closed too instead of
// getting a wrong map.
TEST(SessionFanOutTest, ObserverSurvivesAnEventThatThrows) {
    events::AsyncObserver inbox("ObserverSurvivesAnEventThatThrows");
    int events_seen = 0;
    remote::detail::EventHubOptions options{1000};
    options.fault_for_testing = [&events_seen](std::string_view stage) {
        if (stage == "event" && ++events_seen == 2) throw std::bad_alloc();
    };
    remote::detail::EventHub hub(options, inbox.wake_signal());
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(inbox);

    remote::StreamOptions tracking_only;
    tracking_only.types = {events::EventType::TrackingLost};
    const auto mapping = hub.Register();
    const auto tracking = hub.Register(tracking_only);
    EXPECT_NO_THROW((void)hub.ProcessPending(inbox));

    TransactionScript script;
    source.Notify(remote_test::MakeTestTrackingLost());
    source.Notify(script.NewMap(1, 2, 12));  // throws
    source.Notify(remote_test::MakeTestTrackingLost());
    EXPECT_NO_THROW(while (hub.ProcessPending(inbox)) {});
    EXPECT_EQ(hub.stream_position(), 3u);
    EXPECT_EQ(hub.unencodable_events(), 1u);
    EXPECT_EQ(mapping->state.load(), remote::detail::EventSession::State::Closed);
    EXPECT_EQ(tracking->state.load(), remote::detail::EventSession::State::Live);
    EXPECT_EQ(Drain(*tracking).size(), 2u);

    const auto late = hub.Register();
    EXPECT_NO_THROW((void)hub.ProcessPending(inbox));
    EXPECT_EQ(late->state.load(), remote::detail::EventSession::State::Closed);
    EXPECT_EQ(late->snapshot.load(), nullptr);
}

// A copy of the replica that fails closes the sessions that wait for that
// snapshot; the observer thread and the other sessions go on (WR-01).
TEST(SessionFanOutTest, FailedSnapshotCopyClosesOnlyItsSessions) {
    events::AsyncObserver inbox("FailedSnapshotCopyClosesOnlyItsSessions");
    bool fail_copy = true;
    remote::detail::EventHubOptions options{1000};
    options.fault_for_testing = [&fail_copy](std::string_view stage) {
        if (stage == "copy" && fail_copy) throw std::length_error("copy");
    };
    remote::detail::EventHub hub(options, inbox.wake_signal());
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(inbox);

    remote::StreamOptions tracking_only;
    tracking_only.types = {events::EventType::TrackingLost};
    const auto first = hub.Register();
    const auto second = hub.Register();
    const auto tracking = hub.Register(tracking_only);
    EXPECT_NO_THROW((void)hub.ProcessPending(inbox));
    EXPECT_EQ(first->state.load(), remote::detail::EventSession::State::Closed);
    EXPECT_EQ(second->state.load(), remote::detail::EventSession::State::Closed);
    EXPECT_EQ(tracking->state.load(), remote::detail::EventSession::State::Live);
    EXPECT_EQ(hub.replica_copies_for_testing(), 0u);

    // The replica itself is intact: the next client gets its snapshot.
    fail_copy = false;
    const auto third = hub.Register();
    EXPECT_NO_THROW((void)hub.ProcessPending(inbox));
    EXPECT_EQ(third->state.load(), remote::detail::EventSession::State::Snapshotting);
    EXPECT_EQ(hub.replica_copies_for_testing(), 1u);
}

// Replica copies for snapshots are spaced (WR-02): after a copy that took d,
// the next waits snapshot_copy_spacing x d, so clients that connect, drop and
// reconnect in a loop cannot keep the observer thread copying. A client that
// wants a snapshot meanwhile waits in Registering while events flow on; one that
// wants none is admitted at once.
TEST(SessionFanOutTest, SnapshotCopiesAreSpaced) {
    events::AsyncObserver inbox("SnapshotCopiesAreSpaced");
    std::chrono::steady_clock::time_point now{};
    remote::detail::EventHubOptions options{1000};
    options.snapshot_copy_spacing = 1000;
    options.clock = [&now] {
        now += milliseconds(1);  // every reading: a copy takes about 1 ms
        return now;
    };
    remote::detail::EventHub hub(options, inbox.wake_signal());
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(inbox);
    TransactionScript script;
    source.Notify(script.NewMap(1, 2, 12));
    while (hub.ProcessPending(inbox)) {}

    const auto first = hub.Register();
    while (hub.ProcessPending(inbox)) {}
    EXPECT_EQ(first->state.load(), remote::detail::EventSession::State::Snapshotting);
    EXPECT_EQ(hub.replica_copies_for_testing(), 1u);

    remote::StreamOptions tracking_only;
    tracking_only.types = {events::EventType::TrackingLost};
    const auto second = hub.Register();
    const auto tracking = hub.Register(tracking_only);
    while (hub.ProcessPending(inbox)) {}
    EXPECT_EQ(second->state.load(), remote::detail::EventSession::State::Registering);
    EXPECT_EQ(tracking->state.load(), remote::detail::EventSession::State::Live);
    EXPECT_EQ(hub.replica_copies_for_testing(), 1u);

    source.Notify(script.AddKeyframe(1));
    while (hub.ProcessPending(inbox)) {}
    EXPECT_EQ(hub.stream_position(), 2u);
    EXPECT_EQ(second->state.load(), remote::detail::EventSession::State::Registering);

    now += std::chrono::seconds(10);
    while (hub.ProcessPending(inbox)) {}
    EXPECT_EQ(second->state.load(), remote::detail::EventSession::State::Snapshotting);
    EXPECT_EQ(second->join_position.load(), 2u);
    EXPECT_EQ(hub.replica_copies_for_testing(), 2u);
    // The first client's queue started at event 2, the second's after it.
    EXPECT_EQ(Drain(*first).size(), 1u);
    EXPECT_TRUE(Drain(*second).empty());
}

// A session the hub closes because of a failure ends with SessionEnd::Failed and
// the reason, never with Stopped: the client must not take it for a normal stop
// of the server (fix check WR-01). A session closed by CloseAll still ends with
// Stopped.
TEST(SessionFanOutTest, FailureClosedSessionsEndFailed) {
    namespace detail = remote::detail;
    events::AsyncObserver inbox("FailureClosedSessionsEndFailed");
    bool fail_events = false;
    detail::EventHubOptions options{1000};
    options.fault_for_testing = [&fail_events](std::string_view stage) {
        if (stage == "event" && fail_events) throw std::bad_alloc();
    };
    detail::EventHub hub(options, inbox.wake_signal());
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(inbox);
    remote::v1::ServerMessage hello;
    hello.mutable_hello()->set_schema_version(detail::kSchemaVersion);
    std::atomic<bool> stopping{false};

    struct Handler {
        std::shared_ptr<detail::EventSession> session;
        std::atomic<int> written{0};
        detail::SessionEnd end = detail::SessionEnd::PeerGone;
        std::thread thread;
    };
    const auto start = [&](const remote::StreamOptions& stream_options) {
        auto handler = std::make_unique<Handler>();
        handler->session = hub.Register(stream_options);
        Handler* raw = handler.get();
        handler->thread = std::thread([&, raw] {
            raw->end = detail::RunEventSession(
                *raw->session, hello, stopping,
                [raw](const remote::v1::ServerMessage&) { return ++raw->written > 0; },
                [] { return false; });
        });
        return handler;
    };

    remote::StreamOptions tracking_only;
    tracking_only.types = {events::EventType::TrackingLost};
    auto mapping = start(remote::StreamOptions::Everything());
    auto tracking = start(tracking_only);
    while (hub.ProcessPending(inbox)) {}

    TransactionScript script;
    fail_events = true;
    source.Notify(script.NewMap(1, 2, 12));  // throws before the replica: it falls behind
    while (hub.ProcessPending(inbox)) {}
    mapping->thread.join();
    EXPECT_EQ(mapping->end, detail::SessionEnd::Failed);
    EXPECT_EQ(mapping->session->failure.load(), detail::EventSession::Failure::Event);

    // A snapshot client that comes now is refused before Hello.
    auto late = start(remote::StreamOptions::Everything());
    while (hub.ProcessPending(inbox)) {}
    late->thread.join();
    EXPECT_EQ(late->end, detail::SessionEnd::Failed);
    EXPECT_EQ(late->session->failure.load(), detail::EventSession::Failure::ReplicaBehind);
    EXPECT_EQ(late->written.load(), 0);

    // The tracking client was not affected; a server stop ends it with Stopped.
    stopping.store(true);
    hub.CloseAll();
    tracking->thread.join();
    EXPECT_EQ(tracking->end, detail::SessionEnd::Stopped);
    EXPECT_EQ(tracking->session->failure.load(), detail::EventSession::Failure::None);
}

// An allocation failure while the observer admits registrations (the vectors of
// waiting and admitted sessions) loses no session and corrupts nothing: the
// throw reaches the observer thread's last guard before any state changed, and
// the next pass admits the session normally (fix check IN-04).
TEST(SessionFanOutTest, AdmissionThatThrowsLosesNoSession) {
    for (const std::string_view stage : {"register", "admit"}) {
        SCOPED_TRACE(std::string(stage));
        events::AsyncObserver inbox("AdmissionThatThrowsLosesNoSession");
        int throws_left = 1;
        remote::detail::EventHubOptions options{1000};
        options.fault_for_testing = [&](std::string_view at) {
            if (at == stage && throws_left > 0) {
                --throws_left;
                throw std::bad_alloc();
            }
        };
        remote::detail::EventHub hub(options, inbox.wake_signal());
        events::Observable source;
        const events::Subscription subscription = source.ConnectAsync(inbox);

        const auto session = hub.Register();
        EXPECT_THROW((void)hub.ProcessPending(inbox), std::bad_alloc);
        EXPECT_EQ(throws_left, 0);
        EXPECT_NO_THROW(while (hub.ProcessPending(inbox)) {});
        EXPECT_EQ(session->state.load(), remote::detail::EventSession::State::Snapshotting);

        source.Notify(remote_test::MakeTestTrackingLost());
        EXPECT_NO_THROW(while (hub.ProcessPending(inbox)) {});
        EXPECT_EQ(Drain(*session).size(), 1u);
    }
}
