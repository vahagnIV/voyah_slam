// SessionOverflowTest: what happens when a client does not keep up, without
// sockets (D-05, D-08a). The tests drive the EventHub (the observer's side) and
// RunEventSession (the handler's side) directly, with a writer the test can hold
// in place of gRPC. They prove the byte bound (inclusive, one oversize message
// fits an empty queue), that the observer never waits on a stalled client, that
// a client with snapshots is resynced and ends equal, that a client without
// snapshots is told with a Gap, and that nothing is lost silently.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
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
#include "support/transaction_script.h"

using namespace voyahslam;
using remote_test::TransactionScript;

namespace {

using std::chrono::milliseconds;
namespace detail = remote::detail;
namespace v1 = remote::v1;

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

// Every event of this helper has the same fields, so every encoding has the same
// size while the stream position stays below 128.
events::EventPtr MakeLost() {
    auto lost = std::make_shared<events::TrackingLost>();
    lost->map_id = map::MapId{1};
    lost->timestamp = 1.5;
    return lost;
}

// A MapTransaction of about 20 KiB: new positions, normals, descriptors and
// reference distances for 300 of the map's points, starting at `first`.
TransactionScript::TxPtr BigUpdate(TransactionScript& script, uint32_t first) {
    std::vector<uint32_t> points;
    for (uint32_t i = 0; i < 300; ++i) points.push_back(first + i);
    return script.UpdatePoints(1, points);
}

// What one handler thread wrote, as a client would see it. While the gate is
// closed, writing a live event (not a snapshot message) blocks after the event
// was recorded, so the handler thread is held in Write exactly like a gRPC
// writer held by flow control.
class TestClient {
public:
    TestClient(std::shared_ptr<detail::EventSession> session, bool decode)
        : session(std::move(session)), decode_(decode) {}
    ~TestClient() {
        Open();
        if (thread.joinable()) thread.join();
    }
    TestClient(const TestClient&) = delete;
    TestClient& operator=(const TestClient&) = delete;

    void Close() { open_.store(false); }
    void Open() {
        open_.store(true);
        open_.notify_all();
    }

    bool Write(const v1::ServerMessage& message) {
        switch (message.payload_case()) {
            case v1::ServerMessage::kHello:
                hellos.fetch_add(1);
                break;
            case v1::ServerMessage::kSnapshotBegin:
                live.clear();
                gap_live_counts.clear();
                gaps_written.clear();
                in_snapshot_ = true;
                if (decode_) mirror.OnSnapshotBegin(message.snapshot_begin().stream_position());
                begins.fetch_add(1);
                break;
            case v1::ServerMessage::kSnapshotEnd:
                in_snapshot_ = false;
                // Recorded before the mirror moves (see kEvent below).
                end_position.store(message.snapshot_end().stream_position());
                ends.fetch_add(1);
                if (decode_) mirror.OnSnapshotEnd(message.snapshot_end().stream_position());
                break;
            case v1::ServerMessage::kGap:
                gaps_written.emplace_back(message.gap().dropped_messages(),
                                          message.gap().stream_position());
                gap_live_counts.push_back(live.size());
                gap_dropped.fetch_add(message.gap().dropped_messages());
                gaps.fetch_add(1);
                break;
            case v1::ServerMessage::kEvent: {
                events::EventPtr event;
                if (decode_) event = detail::DecodeEvent(message.event(), cache_);
                // Recorded before the mirror moves, so a test that sees the
                // mirror at a position finds the event in `live`.
                if (!in_snapshot_) {
                    const uint64_t position = message.event().stream_position();
                    live.push_back(position);
                    last_position.store(position, std::memory_order_release);
                    live_count.fetch_add(1);
                }
                if (decode_) mirror.OnEvent(event);
                if (in_snapshot_) break;
                if (!open_.load()) {
                    blocked.store(true);
                    open_.wait(false);
                    blocked.store(false);
                }
                break;
            }
            case v1::ServerMessage::PAYLOAD_NOT_SET:
                break;
        }
        return true;
    }

    std::shared_ptr<detail::EventSession> session;
    remote::AtlasMirror mirror;
    std::atomic<int> hellos{0};
    std::atomic<int> begins{0};
    std::atomic<int> ends{0};
    std::atomic<int> gaps{0};
    std::atomic<uint64_t> gap_dropped{0};  // sum over the Gaps written
    std::atomic<bool> blocked{false};
    std::atomic<uint64_t> end_position{0};
    std::atomic<uint64_t> last_position{0};
    std::atomic<size_t> live_count{0};
    // Handler thread only; read by the test once it saw the atomics above.
    std::vector<uint64_t> live;  // live event positions since the last SnapshotBegin
    std::vector<std::pair<uint64_t, uint64_t>> gaps_written;  // (dropped, position)
    std::vector<size_t> gap_live_counts;  // live.size() when each Gap was written
    detail::SessionEnd end = detail::SessionEnd::PeerGone;
    std::thread thread;

private:
    detail::DistortionModelCache cache_;
    std::atomic<bool> open_{true};
    bool in_snapshot_ = false;
    const bool decode_;
};

// The observer's side (a hub and its inbox) plus the handler threads. The
// destructor stops everything, so a failed assertion leaves no thread behind.
class OverflowHarness {
public:
    explicit OverflowHarness(uint64_t max_pending_bytes, uint32_t max_events_per_pass = 64)
        : hub_(detail::EventHubOptions{max_events_per_pass, max_pending_bytes}, inbox_.wake_signal()),
          subscription_(source_.ConnectAsync(inbox_)) {
        hello_.mutable_hello()->set_schema_version(detail::kSchemaVersion);
    }
    ~OverflowHarness() { Shutdown(); }

    detail::EventHub& hub() { return hub_; }
    void Publish(events::EventPtr event) { source_.Notify(std::move(event)); }
    // Processes everything published so far, on the calling thread.
    void Drain() {
        while (hub_.ProcessPending(inbox_)) {
        }
    }

    // Registers a session and starts its handler thread (any thread). The
    // harness owns the client: it is destroyed (gate opened, thread joined) after
    // Shutdown() closed the sessions.
    TestClient* Join(const remote::StreamOptions& options = remote::StreamOptions::Everything(),
                     bool decode = false) {
        clients_.push_back(std::make_unique<TestClient>(hub_.Register(options), decode));
        TestClient* client = clients_.back().get();
        client->thread = std::thread([this, client] {
            client->end = detail::RunEventSession(
                *client->session, hello_, stopping_,
                [client](const v1::ServerMessage& message) { return client->Write(message); },
                [] { return false; });
        });
        return client;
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
    events::AsyncObserver inbox_{"SessionOverflowTest"};
    detail::EventHub hub_;
    events::Observable source_;
    events::Subscription subscription_;
    v1::ServerMessage hello_;
    std::atomic<bool> stopping_{false};
    std::unique_ptr<events::WorkerThread> observer_;
    // Last: destroyed first, after the destructor body closed every session.
    std::vector<std::unique_ptr<TestClient>> clients_;
};

// The queued size of `event` as the hub encodes it for a default session.
size_t QueuedBytesOf(const events::EventPtr& event) {
    OverflowHarness probe(uint64_t{1} << 30);
    auto session = probe.hub().Register();
    probe.Publish(event);
    probe.Drain();
    detail::QueuedItem item;
    EXPECT_TRUE(session->queue.try_dequeue(item));
    return item.bytes;
}

// A queued message built by hand, for a position no event of the test has.
detail::QueuedItem MakeItem(uint64_t position, uint32_t generation) {
    auto message = std::make_shared<v1::ServerMessage>();
    detail::EncodeEvent(*MakeLost(), position, *message->mutable_event());
    return {message, message->ByteSizeLong(), generation};
}

remote::StreamOptions TrackingLostOnly() {
    remote::StreamOptions options;
    options.types = {events::EventType::TrackingLost};
    return options;
}

remote::StreamOptions OmitSnapshot() {
    remote::StreamOptions options;
    options.omit_snapshot = true;
    return options;
}

}  // namespace

// The bound is inclusive: a queue of exactly max_pending_bytes is accepted and
// one more byte overflows it (here: the next message of the same size).
TEST(SessionOverflowTest, BoundIsInclusive) {
    const size_t bytes = QueuedBytesOf(MakeLost());
    ASSERT_GT(bytes, 0u);
    {
        OverflowHarness harness(5 * bytes);
        auto session = harness.hub().Register();
        for (int i = 0; i < 5; ++i) harness.Publish(MakeLost());
        harness.Drain();
        EXPECT_EQ(session->queued_bytes.load(), 5 * bytes);
        EXPECT_EQ(session->state.load(), detail::EventSession::State::Snapshotting);
        EXPECT_EQ(session->generation.load(), 0u);
        EXPECT_EQ(harness.hub().dropped_messages(), 0u);

        harness.Publish(MakeLost());
        harness.Drain();
        EXPECT_EQ(session->state.load(), detail::EventSession::State::NeedsSnapshot);
        EXPECT_EQ(session->queued_bytes.load(), 0u);
        EXPECT_EQ(session->generation.load(), 1u);
        EXPECT_EQ(harness.hub().dropped_messages(), 6u);  // 5 queued and the new one
    }
    {
        // One byte below: the fifth message no longer fits.
        OverflowHarness harness(5 * bytes - 1);
        auto session = harness.hub().Register();
        for (int i = 0; i < 4; ++i) harness.Publish(MakeLost());
        harness.Drain();
        EXPECT_EQ(session->queued_bytes.load(), 4 * bytes);
        EXPECT_EQ(session->state.load(), detail::EventSession::State::Snapshotting);
        harness.Publish(MakeLost());
        harness.Drain();
        EXPECT_EQ(session->state.load(), detail::EventSession::State::NeedsSnapshot);
    }
}

// A single message larger than the bound still goes into an empty queue, so a
// huge transaction flows; the next message then overflows.
TEST(SessionOverflowTest, OversizeMessageFitsEmptyQueue) {
    TransactionScript script(/*seed=*/2, /*features_per_keyframe=*/400);
    const events::EventPtr big = script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/300);
    const size_t big_bytes = QueuedBytesOf(big);
    ASSERT_GT(big_bytes, 3000u);

    OverflowHarness harness(big_bytes / 3);
    auto session = harness.hub().Register();
    harness.Publish(big);
    harness.Drain();
    EXPECT_EQ(session->queued_bytes.load(), big_bytes);
    EXPECT_EQ(session->state.load(), detail::EventSession::State::Snapshotting);
    EXPECT_EQ(session->generation.load(), 0u);

    harness.Publish(MakeLost());
    harness.Drain();
    EXPECT_EQ(session->state.load(), detail::EventSession::State::NeedsSnapshot);
    EXPECT_EQ(session->queued_bytes.load(), 0u);
}

// One client's writer never returns. The observer processes 1000 events at once,
// two other clients receive all of them, and the stalled client's queue never
// holds more than the bound plus the largest message (T-03.2-20, T-03.2-22).
TEST(SessionOverflowTest, BlockedWriterNeverStallsTheObserver) {
    const size_t bytes = QueuedBytesOf(MakeLost());
    const uint64_t bound = 4096;
    constexpr size_t kEvents = 1000;
    constexpr size_t kChunk = 50;
    ASSERT_LT(kChunk * bytes, bound);  // a client that keeps up never overflows

    OverflowHarness harness(bound);
    auto stalled = harness.Join();
    stalled->Close();
    auto first = harness.Join();
    auto second = harness.Join();
    harness.Drain();  // admits the three sessions
    ASSERT_TRUE(WaitUntil([&] {
        return stalled->ends.load() == 1 && first->ends.load() == 1 && second->ends.load() == 1;
    }));

    // The first live event holds the stalled client's writer.
    harness.Publish(MakeLost());
    harness.Drain();
    ASSERT_TRUE(WaitUntil([&] { return stalled->blocked.load(); }));

    const auto start = std::chrono::steady_clock::now();
    uint64_t max_queued = 0;
    for (size_t sent = 0; sent < kEvents; sent += kChunk) {
        for (size_t i = sent == 0 ? 1 : 0; i < kChunk; ++i) {
            harness.Publish(MakeLost());
            harness.Drain();
            max_queued = std::max<uint64_t>(max_queued, stalled->session->queued_bytes.load());
        }
        ASSERT_TRUE(WaitUntil([&] {
            return first->live_count.load() == sent + kChunk &&
                   second->live_count.load() == sent + kChunk;
        })) << "after " << sent + kChunk << " events";
    }
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
    EXPECT_EQ(harness.hub().stream_position(), kEvents);
    EXPECT_LE(max_queued, bound + bytes);
    EXPECT_EQ(stalled->session->state.load(), detail::EventSession::State::NeedsSnapshot);
    EXPECT_TRUE(stalled->blocked.load());

    // The others saw every event once, in order, and never a second snapshot.
    for (const TestClient* client : {first, second}) {
        ASSERT_EQ(client->live.size(), kEvents);
        for (size_t i = 0; i < kEvents; ++i) ASSERT_EQ(client->live[i], i + 1);
        EXPECT_EQ(client->begins.load(), 1);
        EXPECT_EQ(client->session->generation.load(), 0u);
    }
}

// A client with snapshots whose writer stalls for a while is brought back by a
// second snapshot, and its Atlas ends equal to the source's.
TEST(SessionOverflowTest, MappingClientResyncsAndEndsEqual) {
    TransactionScript script(/*seed=*/3, /*features_per_keyframe=*/2000);
    OverflowHarness harness(128 << 10);
    harness.StartObserver();
    auto client = harness.Join(remote::StreamOptions::Everything(), /*decode=*/true);
    ASSERT_TRUE(WaitUntil([&] { return client->ends.load() == 1; }));

    client->Close();
    harness.Publish(script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/1000));
    ASSERT_TRUE(WaitUntil([&] { return client->blocked.load(); }));
    size_t published = 1;
    for (int i = 0; i < 20; ++i, ++published) harness.Publish(BigUpdate(script, i * 10));
    ASSERT_TRUE(WaitUntil([&] { return harness.hub().stream_position() == published; }));
    EXPECT_EQ(client->session->state.load(), detail::EventSession::State::NeedsSnapshot);

    // It reads again: the second snapshot comes, then three more events.
    client->Open();
    ASSERT_TRUE(WaitUntil([&] { return client->ends.load() == 2; }));
    for (int i = 0; i < 3; ++i, ++published) harness.Publish(BigUpdate(script, i));
    ASSERT_TRUE(WaitUntil([&] {
        return client->mirror.in_sync() && client->mirror.stream_position() == published;
    })) << "mirror position " << client->mirror.stream_position() << " of " << published;
    EXPECT_EQ(client->begins.load(), 2);
    EXPECT_EQ(client->ends.load(), 2);
    EXPECT_EQ(client->gaps.load(), 0);
    EXPECT_EQ(harness.hub().resyncs(), 1u);
    remote_test::ExpectAtlasEqual(client->mirror.atlas(), script.reference());
}

// The replica is copied for a resync only once the client's handler is free and
// says so, not when the queue overflows and not per event: a client that never
// keeps up costs one copy per drained backlog (T-03.2-21).
TEST(SessionOverflowTest, ResyncWaitsForReadyHandler) {
    TransactionScript script(/*seed=*/4, /*features_per_keyframe=*/2000);
    OverflowHarness harness(128 << 10);
    auto client = harness.Join(remote::StreamOptions::Everything(), /*decode=*/true);
    harness.Drain();  // admits the session: the copy of its first snapshot
    ASSERT_TRUE(WaitUntil([&] { return client->ends.load() == 1; }));
    EXPECT_EQ(harness.hub().replica_copies_for_testing(), 1u);

    client->Close();
    harness.Publish(script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/1000));
    harness.Drain();
    ASSERT_TRUE(WaitUntil([&] { return client->blocked.load(); }));
    size_t published = 1;
    for (int i = 0; i < 20; ++i, ++published) {
        harness.Publish(BigUpdate(script, i * 10));
        harness.Drain();
    }
    EXPECT_EQ(client->session->state.load(), detail::EventSession::State::NeedsSnapshot);
    // The handler is still held in Write: more events, more passes, no copy.
    for (int i = 0; i < 20; ++i, ++published) {
        harness.Publish(BigUpdate(script, i));
        harness.Drain();
    }
    EXPECT_EQ(harness.hub().replica_copies_for_testing(), 1u);
    EXPECT_FALSE(client->session->ready_for_snapshot.load());
    EXPECT_EQ(harness.hub().resyncs(), 0u);

    // It is free: it drops what it holds and says it is ready; now one copy.
    client->Open();
    ASSERT_TRUE(WaitUntil([&] { return client->session->ready_for_snapshot.load(); }));
    harness.Drain();
    EXPECT_EQ(harness.hub().replica_copies_for_testing(), 2u);
    EXPECT_EQ(harness.hub().resyncs(), 1u);
    ASSERT_TRUE(WaitUntil([&] { return client->ends.load() == 2; }));
    for (int i = 0; i < 2; ++i, ++published) {
        harness.Publish(BigUpdate(script, i));
        harness.Drain();
    }
    ASSERT_TRUE(WaitUntil([&] {
        return client->mirror.in_sync() && client->mirror.stream_position() == published;
    }));
    EXPECT_EQ(harness.hub().replica_copies_for_testing(), 2u);
    remote_test::ExpectAtlasEqual(client->mirror.atlas(), script.reference());
}

// An item queued under an older generation is never written after what replaced
// it: not while the session waits for its snapshot, not once it is Live again.
TEST(SessionOverflowTest, StaleItemsAreDropped) {
    const size_t bytes = QueuedBytesOf(MakeLost());
    OverflowHarness harness(3 * bytes);
    auto client = harness.Join();
    harness.Drain();
    ASSERT_TRUE(WaitUntil([&] { return client->ends.load() == 1; }));

    client->Close();
    harness.Publish(MakeLost());
    harness.Drain();
    ASSERT_TRUE(WaitUntil([&] { return client->blocked.load(); }));
    for (int i = 0; i < 6; ++i) harness.Publish(MakeLost());
    harness.Drain();
    ASSERT_EQ(client->session->state.load(), detail::EventSession::State::NeedsSnapshot);
    const uint32_t generation = client->session->generation.load();
    ASSERT_GT(generation, 0u);

    // A straggler of generation 0 turns up in the queue of the waiting session.
    const detail::QueuedItem stale = MakeItem(9998, generation - 1);
    client->session->queued_bytes.fetch_add(stale.bytes);
    client->session->queue.enqueue(stale);

    client->Open();
    ASSERT_TRUE(WaitUntil([&] { return client->session->ready_for_snapshot.load(); }));
    harness.Drain();
    ASSERT_TRUE(WaitUntil([&] { return client->ends.load() == 2; }));

    // Live again: a stale item and a current one, in that order.
    const detail::QueuedItem stale_live = MakeItem(9999, generation - 1);
    const detail::QueuedItem current = MakeItem(10000, generation);
    client->session->queued_bytes.fetch_add(stale_live.bytes + current.bytes);
    client->session->queue.enqueue(stale_live);
    client->session->queue.enqueue(current);
    client->session->wake.Notify();
    ASSERT_TRUE(WaitUntil([&] { return client->last_position.load() == 10000; }));

    // Nothing of an older generation was written after the second SnapshotBegin.
    EXPECT_EQ(client->live, (std::vector<uint64_t>{10000}));
    EXPECT_EQ(client->session->queued_bytes.load(), 0u);
}

// Every MapTransaction after a client's last snapshot reaches it exactly once,
// however often the client fell behind: three clients stall at different times
// under a small bound while the observer runs on its own thread.
TEST(SessionOverflowTest, NoMapTransactionLostWhileLive) {
    constexpr size_t kTransactions = 300;
    TransactionScript script(/*seed=*/5, /*features_per_keyframe=*/2000);
    OverflowHarness harness(96 << 10);
    harness.StartObserver();
    std::vector<TestClient*> clients;
    for (int i = 0; i < 3; ++i) {
        clients.push_back(harness.Join(remote::StreamOptions::Everything(), /*decode=*/true));
    }
    ASSERT_TRUE(WaitUntil([&] {
        return std::ranges::all_of(clients, [](const TestClient* c) { return c->ends.load() == 1; });
    }));

    // Client i is held while published is in [close_at, open_at).
    const size_t close_at[] = {20, 60, 150};
    const size_t open_at[] = {120, 200, 260};
    for (size_t sent = 0; sent < kTransactions; ++sent) {
        for (size_t i = 0; i < clients.size(); ++i) {
            if (sent == close_at[i]) clients[i]->Close();
            if (sent == open_at[i]) {
                // The observer has processed what was published while the client
                // was held, so the stall really spanned the events in between.
                ASSERT_TRUE(WaitUntil([&] { return harness.hub().stream_position() >= sent; }));
                clients[i]->Open();
            }
        }
        harness.Publish(sent == 0 ? script.NewMap(1, 2, 1000)
                                  : BigUpdate(script, static_cast<uint32_t>(sent % 600)));
    }
    for (TestClient* client : clients) client->Open();
    ASSERT_TRUE(WaitUntil([&] {
        return std::ranges::all_of(clients, [&](const TestClient* c) {
            return c->mirror.in_sync() && c->mirror.stream_position() == kTransactions;
        });
    }));

    for (const TestClient* client : clients) {
        const uint64_t k = client->end_position.load();
        // Positions k + 1 ... n, each once, in order: no MapTransaction lost.
        std::vector<uint64_t> expected;
        for (uint64_t position = k + 1; position <= kTransactions; ++position) {
            expected.push_back(position);
        }
        EXPECT_EQ(client->live, expected);
        EXPECT_EQ(client->gaps.load(), 0);
        EXPECT_EQ(client->begins.load(), client->ends.load());
        remote_test::ExpectAtlasEqual(client->mirror.atlas(), script.reference());
    }
    // The stalls did overflow somebody, or the test proves nothing.
    EXPECT_GE(harness.hub().resyncs(), 1u);
}

namespace {

// A client that gets no snapshots stalls while 23 events are published, then
// reads again: it is told what it lost and continues live, and no replica was
// copied for it.
void ExpectGapInsteadOfSnapshot(const remote::StreamOptions& options) {
    const size_t bytes = QueuedBytesOf(MakeLost());
    constexpr uint64_t kBefore = 20;
    constexpr uint64_t kAfter = 3;
    OverflowHarness harness(4 * bytes);
    auto client = harness.Join(options);
    harness.Drain();
    ASSERT_TRUE(WaitUntil([&] { return client->hellos.load() == 1; }));
    EXPECT_FALSE(client->session->wants_snapshot);

    client->Close();
    harness.Publish(MakeLost());
    harness.Drain();
    ASSERT_TRUE(WaitUntil([&] { return client->blocked.load(); }));
    for (uint64_t i = 1; i < kBefore; ++i) harness.Publish(MakeLost());
    harness.Drain();
    EXPECT_GE(harness.hub().gaps(), 1u);
    EXPECT_EQ(client->session->state.load(), detail::EventSession::State::Live);

    // The client reads again; once its queue is empty the last events fit.
    client->Open();
    ASSERT_TRUE(WaitUntil([&] { return client->session->queued_bytes.load() == 0; }));
    for (uint64_t i = 0; i < kAfter; ++i) harness.Publish(MakeLost());
    harness.Drain();
    constexpr uint64_t kTotal = kBefore + kAfter;
    // Every position is written or counted by a Gap.
    ASSERT_TRUE(WaitUntil([&] {
        return client->live_count.load() + client->gap_dropped.load() == kTotal;
    })) << "written " << client->live_count.load() << ", counted " << client->gap_dropped.load();
    ASSERT_TRUE(WaitUntil([&] { return client->last_position.load() == kTotal; }));

    // No snapshot, no replica copy; a Gap told the client what it lost.
    EXPECT_EQ(client->begins.load(), 0);
    EXPECT_EQ(harness.hub().replica_copies_for_testing(), 0u);
    EXPECT_EQ(harness.hub().resyncs(), 0u);
    ASSERT_GE(client->gaps_written.size(), 1u);
    uint64_t dropped = 0;
    for (const auto& gap : client->gaps_written) dropped += gap.first;
    // Every position was either written or counted by a Gap.
    EXPECT_EQ(client->live.size() + dropped, kTotal);
    EXPECT_EQ(harness.hub().dropped_messages(), dropped);
    // After the last Gap the stream is live again: its position + 1 ... n.
    const auto& last_gap = client->gaps_written.back();
    std::vector<uint64_t> expected;
    for (uint64_t position = last_gap.second + 1; position <= kTotal; ++position) {
        expected.push_back(position);
    }
    const auto first_after = client->live.begin() +
                             static_cast<std::ptrdiff_t>(client->gap_live_counts.back());
    EXPECT_EQ(std::vector<uint64_t>(first_after, client->live.end()), expected);
    EXPECT_TRUE(std::ranges::is_sorted(client->live));
}

}  // namespace

// A client that did not select MapTransaction gets a Gap, not a snapshot.
TEST(SessionOverflowTest, TrackingClientGetsGap) { ExpectGapInsteadOfSnapshot(TrackingLostOnly()); }

// A client that selected MapTransaction but omitted the snapshot does too.
TEST(SessionOverflowTest, OmitSnapshotClientGetsGap) { ExpectGapInsteadOfSnapshot(OmitSnapshot()); }
