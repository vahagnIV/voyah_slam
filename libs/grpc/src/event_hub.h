#ifndef VOYAHSLAM_REMOTE_EVENT_HUB_H
#define VOYAHSLAM_REMOTE_EVENT_HUB_H

// Private to voyah_grpc: the fan-out between the observer thread and the
// per-client sessions. It knows nothing about gRPC: a session is a queue of
// encoded messages and a WakeSignal, so the fan-out is testable without
// sockets. Threads exchange data only through moodycamel::ConcurrentQueue,
// events::WakeSignal and atomics (no lock).

#include <concurrentqueue.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string_view>
#include <vector>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/wake_signal.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/stream_options.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>
#include <voyahslam/tracking/atlas_replica.h>

#include "atomic_shared_ptr.h"
#include "event_codec.h"
#include "snapshot_builder.h"

namespace voyahslam::remote::detail {

using MessagePtr = std::shared_ptr<const v1::ServerMessage>;

// One entry of a session's queue: the encoded message (shared by every session
// with the same payload key), its serialized size (computed once per encoding,
// not per session) and the session generation it was queued under.
struct QueuedItem {
    MessagePtr message;
    size_t bytes = 0;
    uint32_t generation = 0;
};

struct EventHubOptions {
    // Events the observer thread pops per ProcessPending call before it looks at
    // new registrations again.
    uint32_t max_events_per_pass = 64;
    // Bytes one session's queue may hold (D-05). Inclusive; a message larger
    // than the bound is still accepted into an empty queue.
    uint64_t max_pending_bytes = uint64_t{128} << 20;
    // After a copy of the replica for a snapshot that took d, the next copy
    // waits until snapshot_copy_spacing x d has passed since it ended; sessions
    // that want a snapshot meanwhile (registrations and resyncs) stay queued for
    // a later pass, the others are admitted at once. Copies then take at most
    // 1 / (snapshot_copy_spacing + 1) of the observer thread's time however often
    // clients connect (WR-02). 0: no spacing. ObserverServer uses 9.
    uint32_t snapshot_copy_spacing = 0;
    // The clock of the spacing; a test passes its own.
    std::function<std::chrono::steady_clock::time_point()> clock = [] {
        return std::chrono::steady_clock::now();
    };
    // A test hook, empty in production: called on the observer thread with
    // "event" before each popped event is applied and encoded, with "copy"
    // before each copy of the replica for a snapshot, and with "register" and
    // "admit" before the admission grows its vectors of waiting and admitted
    // sessions. A test throws from it to check that the observer thread survives
    // (WR-01) and that admission loses no session (IN-04).
    std::function<void(std::string_view stage)> fault_for_testing;
};

// One client's stream, shared by the observer thread (producer) and one gRPC
// handler thread (consumer) through std::shared_ptr.
class EventSession {
public:
    enum class State : uint8_t {
        Registering,   // queued for the observer thread, not yet admitted
        Snapshotting,  // admitted at stream position join_position: the handler
                       // writes the snapshot, while the observer already queues
                       // every event after it
        Live,          // the snapshot is written: the handler drains the queue
        NeedsSnapshot,  // the queue overflowed: it was purged and the observer
                       // pushes nothing until the handler is ready for a fresh
                       // snapshot (ready_for_snapshot) and the observer admits
                       // the session again at a new join position
        Closed,        // finished: nobody pushes any more
    };

    // `options` are the client's effective options (Normalized()). Fixed at
    // construction, before the session is shared.
    // `observer_wake` is the observer thread's signal: the handler notifies it
    // when it is ready for a fresh snapshot (null: nobody to notify). `session_id`
    // names the session in the logs.
    explicit EventSession(StreamOptions session_options = StreamOptions::Everything(),
                          events::WakeSignal* observer_wake = nullptr, uint32_t session_id = 0)
        : id(session_id),
          options(session_options.Normalized()),
          wants_snapshot(options.WantsSnapshot()),
          observer_wake_(observer_wake) {
        for (size_t i = 0; i < payload_keys_.size(); ++i) {
            const auto type = static_cast<events::EventType>(i);
            payload_keys_[i] = KeyFor(type, options);
            if (options.Selects(type)) type_mask |= uint32_t{1} << i;
        }
    }

    // The payload this client gets of an event of `type` (KeyFor, computed once).
    [[nodiscard]] const PayloadKey& KeyOf(events::EventType type) const {
        return payload_keys_[static_cast<size_t>(type)];
    }

    // True if the client selected events of `type`.
    [[nodiscard]] bool Selects(events::EventType type) const {
        return (type_mask >> static_cast<uint32_t>(type) & 1U) != 0;
    }

    // Why the hub closed the session, if a failure did (not a Stop or the
    // handler): the handler then ends with SessionEnd::Failed.
    enum class Failure : uint8_t {
        None,
        Event,          // an event of a type it selected threw on the observer thread
        Copy,           // the copy of the replica for its snapshot threw
        ReplicaBehind,  // the replica missed a MapTransaction: no snapshot can be made
        Queue,          // its registration or a Gap could not be queued (no memory)
    };

    // A small number, from 1 in order of registration; only for logs.
    const uint32_t id;
    const StreamOptions options;
    // Whether the session gets a snapshot on connect: it selects MapTransaction
    // and did not omit the snapshot (D-08a).
    const bool wants_snapshot;

    // Pushed by the observer thread; popped by the handler and, to purge an
    // overflowed queue, by the observer thread (the queue is multi-consumer).
    moodycamel::ConcurrentQueue<QueuedItem> queue;
    // Bytes of the items in `queue` (each item's `bytes`). The observer thread
    // adds before it enqueues; whoever pops an item subtracts after the pop.
    std::atomic<uint64_t> queued_bytes{0};
    // Bumped by the observer thread on every overflow (before the purge). An item
    // queued under an older generation than the newest SnapshotBegin or Gap the
    // handler wrote is stale: the handler drops it instead of writing it after
    // that.
    std::atomic<uint32_t> generation{0};
    // Set by the handler when it is in NeedsSnapshot, has dropped the stale
    // items and is about to write: the observer then takes a replica copy for
    // the new snapshot and clears it. Gating the copy on the handler is what
    // keeps a client that never keeps up from costing a copy per event.
    std::atomic<bool> ready_for_snapshot{false};
    // Notified by the observer thread (a message or a state change) and by the
    // server (Stop); the handler thread waits on it.
    events::WakeSignal wake;
    std::atomic<State> state{State::Registering};
    // Set before `state` becomes Closed (release) when a failure closes the
    // session; read by the handler after it saw Closed (acquire).
    std::atomic<Failure> failure{Failure::None};
    // Written by the observer thread before it moves `state` from Registering
    // to Snapshotting (release); read by the handler after it saw that state
    // (acquire). The copy of the observer's Atlas after join_position events;
    // the handler takes it (exchange) and drops it when the snapshot is written.
    AtomicSharedPtr<const SnapshotAtlas> snapshot;
    std::atomic<uint64_t> join_position{0};

    // The handler tells the observer thread that it is ready for a snapshot.
    void NotifyObserver() const {
        if (observer_wake_ != nullptr) observer_wake_->Notify();
    }

private:
    events::WakeSignal* observer_wake_;
    uint32_t type_mask = 0;  // bit i: the client selected EventType i
    std::array<PayloadKey, static_cast<size_t>(events::EventType::TrackingLost) + 1>
        payload_keys_{};
};

// Owned by the observer: ProcessPending runs on the observer's WorkerThread and
// is the only code that touches `sessions_`. Register() may be called from any
// thread.
class EventHub {
public:
    // `observer_wake` is the observer thread's signal (the inbox's); Register()
    // notifies it so a new registration is admitted promptly.
    EventHub(EventHubOptions options, events::WakeSignal& observer_wake);

    // Any thread. The returned session is Registering until the observer thread
    // admits it; events of the types `options` select, popped afterwards, reach
    // it. A session that does not want a snapshot (EventSession::wants_snapshot)
    // is admitted straight to Live, with no copy of the replica made for it.
    [[nodiscard]] std::shared_ptr<EventSession> Register(
        const StreamOptions& options = StreamOptions::Everything());

    // Observer thread. Admits every queued registration, and every session whose
    // handler is ready for a fresh snapshot after an overflow, between two whole
    // events (-> Snapshotting at the current stream position k, with one copy of
    // the Atlas replica for the whole batch, then notifies it), then
    // pops up to max_events_per_pass events from `inbox`, counts a stream
    // position per event, applies each MapTransaction to the replica, encodes
    // each encodable event once per distinct payload key among the sessions that
    // select its type into an immutable message and pushes it into those
    // sessions' queues (notifying them). A session therefore gets
    // exactly the events after its join position k, and its snapshot holds
    // exactly those up to k. A push that would take a session's queue over
    // max_pending_bytes overflows it instead (D-05): the queue is purged and its
    // generation bumped; a session that wants a snapshot becomes NeedsSnapshot,
    // any other gets a Gap message. This never waits on a session. Prunes
    // Closed sessions. True if it did anything.
    bool ProcessPending(events::AsyncObserver& inbox);

    // Observer thread. Notifies every admitted session, so a handler that waits
    // on an idle stream looks at its peer again (gRPC's synchronous API gives no
    // callback for a client that went away).
    void WakeSessions();

    // Marks every admitted and every still-queued session Closed and notifies it.
    // Only while no observer thread runs (the server's Stop joins it first).
    void CloseAll();

    // Number of events popped from the inbox so far (the last stream position).
    [[nodiscard]] uint64_t stream_position() const {
        return stream_position_.load(std::memory_order_acquire);
    }
    // How many times an event was encoded for the fan-out, snapshots excluded.
    // A test hook: with the same payload key an event is encoded once, however
    // many sessions share it (Pattern 4).
    [[nodiscard]] uint64_t encodes_for_testing() const {
        return encodes_.load(std::memory_order_acquire);
    }
    // How many times the replica was copied for a snapshot (a registration batch
    // or a resync batch). A test hook: a client that never keeps up must cost one
    // copy per drained backlog, not one per event.
    [[nodiscard]] uint64_t replica_copies_for_testing() const {
        return replica_copies_.load(std::memory_order_acquire);
    }
    // Overflows answered with a fresh snapshot / with a Gap, and the queued
    // messages they discarded (the one that overflowed the bound included).
    [[nodiscard]] uint64_t resyncs() const { return resyncs_.load(std::memory_order_acquire); }
    [[nodiscard]] uint64_t gaps() const { return gaps_.load(std::memory_order_acquire); }
    [[nodiscard]] uint64_t dropped_messages() const {
        return dropped_messages_.load(std::memory_order_acquire);
    }
    // Events popped that could not be encoded: a type without a codec, data
    // without a wire form (EncodeError), or an exception while the event was
    // applied or fanned out (the sessions of its type are then closed). Stays 0
    // for the library's own events.
    [[nodiscard]] uint64_t unencodable_events() const {
        return unencodable_events_.load(std::memory_order_acquire);
    }

private:
    // Observer thread: queues `message` (the event at stream position `position`)
    // for `session`, or overflows the session when it would take the queue over
    // the byte bound.
    void Deliver(EventSession& session, const MessagePtr& message, size_t bytes,
                 uint64_t position);
    // Observer thread: a copy of the replica for a snapshot, or null (logged)
    // when the copy throws or the replica missed a MapTransaction.
    [[nodiscard]] std::shared_ptr<const SnapshotAtlas> CopyReplica();

    EventHubOptions options_;
    events::WakeSignal& observer_wake_;
    // The observer's own Atlas (D-04): every MapTransaction it popped, applied
    // by the replica rule. Observer thread only.
    SnapshotAtlas replica_;
    // A MapTransaction threw before it reached the replica: the replica is no
    // longer the source's Atlas, so no snapshot is taken from it any more.
    // Observer thread only.
    bool replica_failed_ = false;
    moodycamel::ConcurrentQueue<std::shared_ptr<EventSession>> registrations_;
    // Registrations taken from the queue and not admitted yet: they want a
    // snapshot and the next copy may not be made yet (snapshot_copy_spacing).
    // Observer thread only.
    std::vector<std::shared_ptr<EventSession>> waiting_;
    // When the next copy of the replica may be made. Observer thread only.
    std::chrono::steady_clock::time_point next_copy_{};
    std::vector<std::shared_ptr<EventSession>> sessions_;  // observer thread only
    uint64_t position_ = 0;                                // observer thread only
    std::atomic<uint64_t> stream_position_{0};
    std::atomic<uint64_t> unencodable_events_{0};
    std::atomic<uint64_t> encodes_{0};
    std::atomic<uint64_t> replica_copies_{0};
    std::atomic<uint64_t> resyncs_{0};
    std::atomic<uint64_t> gaps_{0};
    std::atomic<uint64_t> dropped_messages_{0};
    std::atomic<uint32_t> next_session_id_{1};
    std::shared_ptr<spdlog::logger> log_ = Logger::CreateLogger("ObserverServer");
};

enum class SessionEnd {
    PeerGone,        // `write` failed: the client went away or the stream broke
    Stopped,         // the server is stopping or closed the session
    Cancelled,       // `cancelled()` became true
    SnapshotFailed,  // the map holds data without a wire form (EncodeError)
    Failed,          // the hub closed the session after a failure (its `failure`)
};

// The body of a gRPC handler, transport-agnostic: waits until the observer
// thread admits `session`, writes `hello`, then the snapshot of the session's
// Atlas copy (SnapshotBegin, the transactions of BuildSnapshot as Events with
// the join position, SnapshotEnd), built and encoded here on the handler
// thread, never on the observer's. Then it writes every queued message in
// order (the events after the join position), sleeping on the session's
// WakeSignal when the queue is empty. Returns when `write` returns false,
// `cancelled()` is true, the session is Closed or `stopping` is set; messages
// already queued are written first. The caller registers the session first;
// this function checks `stopping` after that registration and before every
// wait, so a registration made after the hub was closed never blocks.
SessionEnd RunEventSession(EventSession& session, const v1::ServerMessage& hello,
                           const std::atomic<bool>& stopping,
                           const std::function<bool(const v1::ServerMessage&)>& write,
                           const std::function<bool()>& cancelled,
                           const SnapshotOptions& snapshot_options = {});

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_EVENT_HUB_H
