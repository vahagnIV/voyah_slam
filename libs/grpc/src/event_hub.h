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
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/wake_signal.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/remote/stream_options.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>
#include <voyahslam/tracking/atlas_replica.h>

#include "event_codec.h"
#include "snapshot_builder.h"

namespace voyahslam::remote::detail {

using MessagePtr = std::shared_ptr<const v1::ServerMessage>;

struct EventHubOptions {
    // Events the observer thread pops per ProcessPending call before it looks at
    // new registrations again.
    uint32_t max_events_per_pass = 64;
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
        Closed,        // finished: nobody pushes any more
    };

    // `options` are the client's effective options (Normalized()). Fixed at
    // construction, before the session is shared.
    explicit EventSession(StreamOptions session_options = StreamOptions::Everything())
        : options(session_options.Normalized()), wants_snapshot(options.WantsSnapshot()) {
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

    const StreamOptions options;
    // Whether the session gets a snapshot on connect: it selects MapTransaction
    // and did not omit the snapshot (D-08a).
    const bool wants_snapshot;

    moodycamel::ConcurrentQueue<MessagePtr> queue;
    // Notified by the observer thread (a message or a state change) and by the
    // server (Stop); the handler thread waits on it.
    events::WakeSignal wake;
    std::atomic<State> state{State::Registering};
    // Written by the observer thread before it moves `state` from Registering
    // to Snapshotting (release); read by the handler after it saw that state
    // (acquire). The copy of the observer's Atlas after join_position events;
    // the handler takes it (exchange) and drops it when the snapshot is written.
    std::atomic<std::shared_ptr<const SnapshotAtlas>> snapshot;
    std::atomic<uint64_t> join_position{0};

private:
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

    // Observer thread. Admits every queued registration between two whole
    // events (Registering -> Snapshotting at the current stream position k, with
    // one copy of the Atlas replica for the whole batch, then notifies it), then
    // pops up to max_events_per_pass events from `inbox`, counts a stream
    // position per event, applies each MapTransaction to the replica, encodes
    // each encodable event once per distinct payload key among the sessions that
    // select its type into an immutable message and pushes it into those
    // sessions' queues (notifying them). A session therefore gets
    // exactly the events after its join position k, and its snapshot holds
    // exactly those up to k. Prunes Closed sessions. True if it did anything.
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
    // Events popped that could not be encoded: a type without a codec, or data
    // without a wire form (EncodeError). Stays 0 for the library's own events.
    [[nodiscard]] uint64_t unencodable_events() const {
        return unencodable_events_.load(std::memory_order_acquire);
    }

private:
    EventHubOptions options_;
    events::WakeSignal& observer_wake_;
    // The observer's own Atlas (D-04): every MapTransaction it popped, applied
    // by the replica rule. Observer thread only.
    SnapshotAtlas replica_;
    moodycamel::ConcurrentQueue<std::shared_ptr<EventSession>> registrations_;
    std::vector<std::shared_ptr<EventSession>> sessions_;  // observer thread only
    uint64_t position_ = 0;                                // observer thread only
    std::atomic<uint64_t> stream_position_{0};
    std::atomic<uint64_t> unencodable_events_{0};
    std::atomic<uint64_t> encodes_{0};
};

enum class SessionEnd {
    PeerGone,        // `write` failed: the client went away or the stream broke
    Stopped,         // the server is stopping or closed the session
    Cancelled,       // `cancelled()` became true
    SnapshotFailed,  // the map holds data without a wire form (EncodeError)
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
