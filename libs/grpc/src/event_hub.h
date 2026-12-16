#ifndef VOYAHSLAM_REMOTE_EVENT_HUB_H
#define VOYAHSLAM_REMOTE_EVENT_HUB_H

// Private to voyah_grpc: the fan-out between the observer thread and the
// per-client sessions. It knows nothing about gRPC: a session is a queue of
// encoded messages and a WakeSignal, so the fan-out is testable without
// sockets. Threads exchange data only through moodycamel::ConcurrentQueue,
// events::WakeSignal and atomics (no lock).

#include <concurrentqueue.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/wake_signal.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>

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
        Registering,  // queued for the observer thread, not yet admitted
        Live,         // the observer thread pushes every encoded event into queue
        Closed,       // finished: nobody pushes any more
    };

    moodycamel::ConcurrentQueue<MessagePtr> queue;
    // Notified by the observer thread (a message or a state change) and by the
    // server (Stop); the handler thread waits on it.
    events::WakeSignal wake;
    std::atomic<State> state{State::Registering};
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
    // admits it; events popped afterwards reach it.
    [[nodiscard]] std::shared_ptr<EventSession> Register();

    // Observer thread. Admits every queued registration (Registering -> Live,
    // then notifies it), then pops up to max_events_per_pass events from `inbox`,
    // counts a stream position per event, encodes each encodable event once into
    // an immutable message and pushes it into every Live session's queue
    // (notifying it). Prunes Closed sessions. True if it did anything.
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
    // Events popped that could not be encoded: a type without a codec, or data
    // without a wire form (EncodeError). Stays 0 for the library's own events.
    [[nodiscard]] uint64_t unencodable_events() const {
        return unencodable_events_.load(std::memory_order_acquire);
    }

private:
    EventHubOptions options_;
    events::WakeSignal& observer_wake_;
    moodycamel::ConcurrentQueue<std::shared_ptr<EventSession>> registrations_;
    std::vector<std::shared_ptr<EventSession>> sessions_;  // observer thread only
    uint64_t position_ = 0;                                // observer thread only
    std::atomic<uint64_t> stream_position_{0};
    std::atomic<uint64_t> unencodable_events_{0};
};

enum class SessionEnd {
    PeerGone,   // `write` failed: the client went away or the stream broke
    Stopped,    // the server is stopping or closed the session
    Cancelled,  // `cancelled()` became true
};

// The body of a gRPC handler, transport-agnostic: waits until the observer
// thread admits `session`, writes `hello`, then writes every queued message in
// order, sleeping on the session's WakeSignal when the queue is empty. Returns
// when `write` returns false, `cancelled()` is true, the session is Closed or
// `stopping` is set; messages already queued are written first. The caller
// registers the session first; this function checks `stopping` after that
// registration and before every wait, so a registration made after the hub was
// closed never blocks.
SessionEnd RunEventSession(EventSession& session, const v1::ServerMessage& hello,
                           const std::atomic<bool>& stopping,
                           const std::function<bool(const v1::ServerMessage&)>& write,
                           const std::function<bool()>& cancelled);

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_EVENT_HUB_H
