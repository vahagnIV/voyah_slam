#include "event_hub.h"

#include <algorithm>
#include <utility>

#include "event_codec.h"

namespace voyahslam::remote::detail {

namespace {

void CloseSession(EventSession& session) {
    session.state.store(EventSession::State::Closed, std::memory_order_release);
    session.wake.Notify();
}

}  // namespace

EventHub::EventHub(EventHubOptions options, events::WakeSignal& observer_wake)
    : options_(options), observer_wake_(observer_wake) {}

std::shared_ptr<EventSession> EventHub::Register() {
    auto session = std::make_shared<EventSession>();
    registrations_.enqueue(session);
    // Pairs with the fence in CloseAll(): either CloseAll() sees this
    // registration, or the registering handler sees the server's `stopping`.
    std::atomic_thread_fence(std::memory_order_seq_cst);
    observer_wake_.Notify();
    return session;
}

bool EventHub::ProcessPending(events::AsyncObserver& inbox) {
    bool did_work = false;

    std::shared_ptr<EventSession> registration;
    while (registrations_.try_dequeue(registration)) {
        did_work = true;
        EventSession::State expected = EventSession::State::Registering;
        if (registration->state.compare_exchange_strong(expected, EventSession::State::Live,
                                                        std::memory_order_acq_rel)) {
            sessions_.push_back(registration);
        }
        registration->wake.Notify();
    }

    events::EventPtr event;
    for (uint32_t popped = 0; popped < options_.max_events_per_pass && inbox.TryPop(event);
         ++popped) {
        did_work = true;
        const uint64_t position = ++position_;
        stream_position_.store(position, std::memory_order_release);
        if (!CanEncode(event->type)) {
            unencodable_events_.fetch_add(1, std::memory_order_acq_rel);
            event.reset();
            continue;
        }
        if (sessions_.empty()) {
            event.reset();
            continue;
        }
        // Encoded once; every client's queue holds the same immutable message,
        // not the live event (a slow client then pins bytes, not event memory).
        auto message = std::make_shared<v1::ServerMessage>();
        try {
            EncodeEvent(*event, position, *message->mutable_event());
        } catch (const EncodeError&) {
            // Data without a wire form (a custom distortion model class): skipped
            // and counted like a type without a codec; the position stays used.
            unencodable_events_.fetch_add(1, std::memory_order_acq_rel);
            event.reset();
            continue;
        }
        event.reset();
        const MessagePtr shared = std::move(message);
        for (const auto& session : sessions_) {
            if (session->state.load(std::memory_order_acquire) != EventSession::State::Live) {
                continue;
            }
            session->queue.enqueue(shared);
            session->wake.Notify();
        }
    }

    std::erase_if(sessions_, [](const std::shared_ptr<EventSession>& session) {
        return session->state.load(std::memory_order_acquire) == EventSession::State::Closed;
    });
    return did_work;
}

void EventHub::WakeSessions() {
    for (const auto& session : sessions_) session->wake.Notify();
}

void EventHub::CloseAll() {
    std::atomic_thread_fence(std::memory_order_seq_cst);
    std::shared_ptr<EventSession> registration;
    while (registrations_.try_dequeue(registration)) CloseSession(*registration);
    for (const auto& session : sessions_) CloseSession(*session);
    sessions_.clear();
}

SessionEnd RunEventSession(EventSession& session, const v1::ServerMessage& hello,
                           const std::atomic<bool>& stopping,
                           const std::function<bool(const v1::ServerMessage&)>& write,
                           const std::function<bool()>& cancelled) {
    // Wait for the observer thread to admit the session.
    while (true) {
        const uint32_t seen = session.wake.Snapshot();
        if (stopping.load(std::memory_order_seq_cst)) return SessionEnd::Stopped;
        const EventSession::State state = session.state.load(std::memory_order_acquire);
        if (state == EventSession::State::Closed) return SessionEnd::Stopped;
        if (state == EventSession::State::Live) break;
        if (cancelled()) return SessionEnd::Cancelled;
        session.wake.Wait(seen);
    }

    if (!write(hello)) return SessionEnd::PeerGone;

    while (true) {
        const uint32_t seen = session.wake.Snapshot();
        MessagePtr message;
        while (session.queue.try_dequeue(message)) {
            if (!write(*message)) return SessionEnd::PeerGone;
        }
        if (stopping.load(std::memory_order_seq_cst) ||
            session.state.load(std::memory_order_acquire) == EventSession::State::Closed) {
            return SessionEnd::Stopped;
        }
        if (cancelled()) return SessionEnd::Cancelled;
        session.wake.Wait(seen);
    }
}

}  // namespace voyahslam::remote::detail
