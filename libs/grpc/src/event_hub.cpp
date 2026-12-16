#include "event_hub.h"

#include <algorithm>
#include <optional>
#include <utility>

#include <voyahslam/events/map_transaction.h>

#include "event_codec.h"
#include "snapshot_builder.h"

namespace voyahslam::remote::detail {

namespace {

void CloseSession(EventSession& session) {
    session.state.store(EventSession::State::Closed, std::memory_order_release);
    session.wake.Notify();
}

}  // namespace

EventHub::EventHub(EventHubOptions options, events::WakeSignal& observer_wake)
    : options_(options), observer_wake_(observer_wake) {}

std::shared_ptr<EventSession> EventHub::Register(const StreamOptions& options) {
    auto session = std::make_shared<EventSession>(options);
    registrations_.enqueue(session);
    // Pairs with the fence in CloseAll(): either CloseAll() sees this
    // registration, or the registering handler sees the server's `stopping`.
    std::atomic_thread_fence(std::memory_order_seq_cst);
    observer_wake_.Notify();
    return session;
}

bool EventHub::ProcessPending(events::AsyncObserver& inbox) {
    bool did_work = false;

    // Admission happens here, between two whole events: the replica holds
    // exactly the first position_ events, and the session's queue starts with
    // event position_ + 1. One copy of the replica serves every session
    // admitted in this batch.
    std::shared_ptr<const SnapshotAtlas> batch_snapshot;
    std::shared_ptr<EventSession> registration;
    while (registrations_.try_dequeue(registration)) {
        did_work = true;
        if (registration->state.load(std::memory_order_acquire) == EventSession::State::Registering) {
            // Only a session that wants a snapshot costs a copy of the replica; one
            // that does not goes straight to Live and gets events k + 1 onward.
            const bool snapshot = registration->wants_snapshot;
            if (snapshot && !batch_snapshot) {
                batch_snapshot = std::make_shared<const SnapshotAtlas>(replica_);
            }
            if (snapshot) registration->snapshot.store(batch_snapshot, std::memory_order_relaxed);
            registration->join_position.store(position_, std::memory_order_relaxed);
            // The handler is the only other writer of `state` here (it closes the
            // session when its client leaves); the exchange publishes both fields.
            EventSession::State expected = EventSession::State::Registering;
            if (registration->state.compare_exchange_strong(
                    expected,
                    snapshot ? EventSession::State::Snapshotting : EventSession::State::Live,
                    std::memory_order_acq_rel)) {
                sessions_.push_back(registration);
            } else {
                registration->snapshot.store(nullptr, std::memory_order_relaxed);
            }
        }
        registration->wake.Notify();
    }
    batch_snapshot.reset();

    // The messages of the event being fanned out, one per payload key.
    struct Encoded {
        PayloadKey key;
        MessagePtr message;  // null: this key cannot be encoded
    };
    std::vector<Encoded> encoded;
    events::EventPtr event;
    for (uint32_t popped = 0; popped < options_.max_events_per_pass && inbox.TryPop(event);
         ++popped) {
        did_work = true;
        const uint64_t position = ++position_;
        const events::EventType type = event->type;
        stream_position_.store(position, std::memory_order_release);
        if (type == events::EventType::MapTransaction) {
            replica_.Apply(static_cast<const SnapshotTransaction&>(*event));
        }
        if (!CanEncode(type)) {
            unencodable_events_.fetch_add(1, std::memory_order_acq_rel);
            event.reset();
            continue;
        }
        const auto wants = [type](const std::shared_ptr<EventSession>& session) {
            return session->Selects(type) &&
                   session->state.load(std::memory_order_acquire) != EventSession::State::Closed;
        };
        if (!std::ranges::any_of(sessions_, wants)) {
            event.reset();
            continue;
        }
        // Encoded once per distinct payload key among the sessions that select
        // this type (a handful at most); every session with that key queues the
        // same immutable message, not the live event (a slow client then pins
        // bytes, not event memory).
        encoded.clear();
        bool failed = false;
        for (const auto& session : sessions_) {
            if (!wants(session)) continue;
            const PayloadKey& key = session->KeyOf(type);
            const auto known = std::ranges::find(encoded, key, &Encoded::key);
            if (known != encoded.end()) continue;
            auto message = std::make_shared<v1::ServerMessage>();
            try {
                EncodeEvent(*event, position, key, *message->mutable_event());
                encoded.push_back({key, std::move(message)});
                encodes_.fetch_add(1, std::memory_order_acq_rel);
            } catch (const EncodeError&) {
                // Data without a wire form (a custom distortion model class):
                // that key's sessions skip the event, counted once like a type
                // without a codec; the position stays used.
                encoded.push_back({key, nullptr});
                failed = true;
            }
        }
        if (failed) unencodable_events_.fetch_add(1, std::memory_order_acq_rel);
        event.reset();
        for (const auto& session : sessions_) {
            if (!wants(session)) continue;
            const auto found = std::ranges::find(encoded, session->KeyOf(type), &Encoded::key);
            if (found == encoded.end() || !found->message) continue;
            session->queue.enqueue(found->message);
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

namespace {

// Writes SnapshotBegin, the snapshot transactions as Events with the join
// position, and SnapshotEnd. Returns nullopt when everything was written.
std::optional<SessionEnd> WriteSnapshot(const SnapshotAtlas& atlas, uint64_t position,
                                        const PayloadKey& key, const SnapshotOptions& options,
                                        const std::atomic<bool>& stopping,
                                        const std::function<bool(const v1::ServerMessage&)>& write,
                                        const std::function<bool()>& cancelled) {
    v1::ServerMessage message;
    v1::SnapshotBegin* begin = message.mutable_snapshot_begin();
    begin->set_stream_position(position);
    begin->set_num_maps(static_cast<uint32_t>(atlas.map_ids().size()));
    if (!write(message)) return SessionEnd::PeerGone;

    uint32_t count = 0;
    std::optional<SessionEnd> ended;
    EmitSnapshot(atlas, options, [&](SnapshotTransactionPtr transaction) {
        if (stopping.load(std::memory_order_seq_cst)) {
            ended = SessionEnd::Stopped;
            return false;
        }
        if (cancelled()) {
            ended = SessionEnd::Cancelled;
            return false;
        }
        message.Clear();
        try {
            EncodeEvent(*transaction, position, key, *message.mutable_event());
        } catch (const EncodeError&) {
            ended = SessionEnd::SnapshotFailed;
            return false;
        }
        transaction.reset();
        if (!write(message)) {
            ended = SessionEnd::PeerGone;
            return false;
        }
        ++count;
        return true;
    });
    if (ended) return ended;

    message.Clear();
    v1::SnapshotEnd* end = message.mutable_snapshot_end();
    end->set_stream_position(position);
    end->set_num_transactions(count);
    if (!write(message)) return SessionEnd::PeerGone;
    return std::nullopt;
}

}  // namespace

SessionEnd RunEventSession(EventSession& session, const v1::ServerMessage& hello,
                           const std::atomic<bool>& stopping,
                           const std::function<bool(const v1::ServerMessage&)>& write,
                           const std::function<bool()>& cancelled,
                           const SnapshotOptions& snapshot_options) {
    // Wait for the observer thread to admit the session.
    while (true) {
        const uint32_t seen = session.wake.Snapshot();
        if (stopping.load(std::memory_order_seq_cst)) return SessionEnd::Stopped;
        const EventSession::State state = session.state.load(std::memory_order_acquire);
        if (state == EventSession::State::Closed) return SessionEnd::Stopped;
        if (state != EventSession::State::Registering) break;
        if (cancelled()) return SessionEnd::Cancelled;
        session.wake.Wait(seen);
    }

    if (!write(hello)) return SessionEnd::PeerGone;

    if (session.state.load(std::memory_order_acquire) == EventSession::State::Snapshotting) {
        // The session's reference is released at once: the copy lives only as
        // long as this local, so it is freed when the snapshot is written.
        std::shared_ptr<const SnapshotAtlas> atlas =
            session.snapshot.exchange(nullptr, std::memory_order_acq_rel);
        const uint64_t position = session.join_position.load(std::memory_order_acquire);
        if (atlas) {
            const std::optional<SessionEnd> ended =
                WriteSnapshot(*atlas, position, session.KeyOf(events::EventType::MapTransaction),
                              snapshot_options, stopping, write, cancelled);
            atlas.reset();
            if (ended) return *ended;
        }
        EventSession::State expected = EventSession::State::Snapshotting;
        session.state.compare_exchange_strong(expected, EventSession::State::Live,
                                              std::memory_order_acq_rel);
    }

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
