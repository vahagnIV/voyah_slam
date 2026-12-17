#include "event_hub.h"

#include <algorithm>
#include <optional>
#include <string>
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

// Closes `session` because of a failure, not a Stop: its handler ends with
// SessionEnd::Failed and the server sends a non-OK status naming `failure`.
void FailSession(EventSession& session, EventSession::Failure failure) {
    session.failure.store(failure, std::memory_order_release);
    CloseSession(session);
}

// A replica copy at least this long is logged: it held up every client's
// events for that time.
constexpr std::chrono::milliseconds kSlowCopy{100};

// True if a queue holding `queued` bytes accepts a message of `bytes`: the bound
// is inclusive, and a message larger than the bound still fits an empty queue
// (a loop-correction transaction can exceed 10 MB), so the queue never holds
// more than the bound plus the largest message.
bool Fits(uint64_t queued, uint64_t bytes, uint64_t bound) {
    return queued == 0 || queued + bytes <= bound;
}

struct Purged {
    uint64_t messages = 0;  // queued events and markers discarded
    uint64_t gapped = 0;    // messages that Gap items among them already stood for
};

// Pops and frees every queued item (observer thread; the handler may pop at the
// same time, each item goes to exactly one of them). A queued Gap is not a lost
// message but a record of earlier losses: its count is carried into the next Gap.
Purged Purge(EventSession& session) {
    Purged purged;
    QueuedItem item;
    while (session.queue.try_dequeue(item)) {
        session.queued_bytes.fetch_sub(item.bytes, std::memory_order_acq_rel);
        if (item.message->has_gap()) {
            purged.gapped += item.message->gap().dropped_messages();
        } else {
            ++purged.messages;
        }
    }
    return purged;
}

}  // namespace

EventHub::EventHub(EventHubOptions options, events::WakeSignal& observer_wake)
    : options_(options), observer_wake_(observer_wake) {}

std::shared_ptr<EventSession> EventHub::Register(const StreamOptions& options) {
    auto session = std::make_shared<EventSession>(
        options, &observer_wake_, next_session_id_.fetch_add(1, std::memory_order_relaxed));
    if (!registrations_.enqueue(session)) {
        // The queue could not allocate (WR-05): the session ends at once (its
        // handler sees Closed) instead of waiting for an admission that never
        // comes.
        FailSession(*session, EventSession::Failure::Queue);
        return session;
    }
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
    // admitted in this batch. A copy that fails (or a replica that missed a
    // transaction) closes the sessions that wait for it instead of taking the
    // observer thread down (WR-01). Copies are spaced (WR-02): while the next
    // one may not be made yet, a session that wants a snapshot waits for a
    // later pass (the server's ticker wakes this thread every 100 ms).
    enum class Copy : uint8_t { Ready, Deferred, Failed };
    std::shared_ptr<const SnapshotAtlas> batch_snapshot;
    std::optional<Copy> copy;
    // Why the copy failed: the replica is behind, or the copy threw.
    EventSession::Failure copy_failure = EventSession::Failure::Copy;
    const auto take_snapshot = [&]() -> Copy {
        if (!copy) {
            if (options_.snapshot_copy_spacing > 0 && options_.clock() < next_copy_) {
                copy = Copy::Deferred;
            } else {
                if (replica_failed_) copy_failure = EventSession::Failure::ReplicaBehind;
                batch_snapshot = CopyReplica();
                copy = batch_snapshot ? Copy::Ready : Copy::Failed;
            }
        }
        return *copy;
    };
    // Every allocation of the admission happens before a session is taken or
    // changed: a throw (std::bad_alloc) leaves the registrations queued and the
    // states untouched, so the next pass admits them. Inside the erase_if below
    // nothing allocates (a throw there would lose sessions or leave a null
    // pointer in waiting_).
    std::shared_ptr<EventSession> registration;
    while (true) {
        if (waiting_.size() == waiting_.capacity()) {
            if (options_.fault_for_testing) options_.fault_for_testing("register");
            waiting_.reserve(std::max<size_t>(8, 2 * waiting_.capacity()));
        }
        if (!registrations_.try_dequeue(registration)) break;
        did_work = true;
        waiting_.push_back(std::move(registration));  // within capacity
    }
    if (options_.fault_for_testing) options_.fault_for_testing("admit");
    sessions_.reserve(sessions_.size() + waiting_.size());
    std::erase_if(waiting_, [&](const std::shared_ptr<EventSession>& waiting) {
        if (waiting->state.load(std::memory_order_acquire) == EventSession::State::Registering) {
            // Only a session that wants a snapshot costs a copy of the replica; one
            // that does not goes straight to Live and gets events k + 1 onward.
            const bool snapshot = waiting->wants_snapshot;
            if (snapshot) {
                const Copy state = take_snapshot();
                if (state == Copy::Deferred) return false;  // stays queued
                if (state == Copy::Failed) {
                    FailSession(*waiting, copy_failure);
                    return true;
                }
                waiting->snapshot.store(batch_snapshot, std::memory_order_relaxed);
            }
            waiting->join_position.store(position_, std::memory_order_relaxed);
            // The handler is the only other writer of `state` here (it closes the
            // session when its client leaves); the exchange publishes both fields.
            EventSession::State expected = EventSession::State::Registering;
            if (waiting->state.compare_exchange_strong(
                    expected,
                    snapshot ? EventSession::State::Snapshotting : EventSession::State::Live,
                    std::memory_order_acq_rel)) {
                sessions_.push_back(waiting);  // within capacity
                did_work = true;
            } else {
                waiting->snapshot.store(nullptr, std::memory_order_relaxed);
            }
        }
        waiting->wake.Notify();
        return true;
    });

    // A session that overflowed is admitted again once its handler has dropped
    // the stale items and is ready to write (ready_for_snapshot): like a
    // registration, at the current position, sharing the batch's copy of the
    // replica. One that is not ready yet costs nothing.
    for (const auto& session : sessions_) {
        if (session->state.load(std::memory_order_acquire) != EventSession::State::NeedsSnapshot ||
            !session->ready_for_snapshot.load(std::memory_order_acquire)) {
            continue;
        }
        const Copy state = take_snapshot();
        if (state == Copy::Deferred) continue;  // a later pass
        did_work = true;
        if (state == Copy::Failed) {
            FailSession(*session, copy_failure);
            continue;
        }
        session->snapshot.store(batch_snapshot, std::memory_order_relaxed);
        session->join_position.store(position_, std::memory_order_relaxed);
        session->ready_for_snapshot.store(false, std::memory_order_relaxed);
        EventSession::State expected = EventSession::State::NeedsSnapshot;
        if (session->state.compare_exchange_strong(expected, EventSession::State::Snapshotting,
                                                   std::memory_order_acq_rel)) {
            resyncs_.fetch_add(1, std::memory_order_acq_rel);
        } else {
            session->snapshot.store(nullptr, std::memory_order_relaxed);  // it closed meanwhile
        }
        session->wake.Notify();
    }
    batch_snapshot.reset();

    // The messages of the event being fanned out, one per payload key.
    struct Encoded {
        PayloadKey key;
        MessagePtr message;  // null: this key cannot be encoded
        size_t bytes = 0;    // message->ByteSizeLong(), computed once
    };
    std::vector<Encoded> encoded;
    const auto wants = [](const EventSession& session, events::EventType type) {
        if (!session.Selects(type)) return false;
        const EventSession::State state = session.state.load(std::memory_order_acquire);
        // A session waiting for its fresh snapshot gets nothing: the snapshot
        // will cover this event.
        return state != EventSession::State::Closed && state != EventSession::State::NeedsSnapshot;
    };
    // Applies one event to the replica and fans it out. `applied` tells the
    // caller whether a MapTransaction reached the replica before a throw.
    const auto fan_out = [&](const events::Event& event, uint64_t position, bool& applied) {
        const events::EventType type = event.type;
        if (options_.fault_for_testing) options_.fault_for_testing("event");
        if (type == events::EventType::MapTransaction) {
            replica_.Apply(static_cast<const SnapshotTransaction&>(event));
            applied = true;
        }
        if (!CanEncode(type)) {
            unencodable_events_.fetch_add(1, std::memory_order_acq_rel);
            return;
        }
        if (std::ranges::none_of(sessions_, [&](const auto& session) { return wants(*session, type); })) {
            return;
        }
        // Encoded once per distinct payload key among the sessions that select
        // this type (a handful at most); every session with that key queues the
        // same immutable message, not the live event (a slow client then pins
        // bytes, not event memory).
        encoded.clear();
        bool failed = false;
        for (const auto& session : sessions_) {
            if (!wants(*session, type)) continue;
            const PayloadKey& key = session->KeyOf(type);
            const auto known = std::ranges::find(encoded, key, &Encoded::key);
            if (known != encoded.end()) continue;
            auto message = std::make_shared<v1::ServerMessage>();
            try {
                EncodeEvent(event, position, key, *message->mutable_event());
                const size_t bytes = message->ByteSizeLong();
                encoded.push_back({key, std::move(message), bytes});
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
        for (const auto& session : sessions_) {
            if (!wants(*session, type)) continue;
            const auto found = std::ranges::find(encoded, session->KeyOf(type), &Encoded::key);
            if (found == encoded.end() || !found->message) continue;
            Deliver(*session, found->message, found->bytes, position);
        }
    };

    events::EventPtr event;
    for (uint32_t popped = 0; popped < options_.max_events_per_pass && inbox.TryPop(event);
         ++popped) {
        did_work = true;
        const uint64_t position = ++position_;
        const events::EventType type = event->type;
        stream_position_.store(position, std::memory_order_release);
        bool applied = false;
        try {
            fan_out(*event, position, applied);
        } catch (const std::exception& error) {
            // An allocation failure on a large event, for example. The observer
            // thread and every other client go on (D-01: the observer never
            // affects SLAM); the clients of this type are closed rather than
            // left to miss the event silently (D-05).
            unencodable_events_.fetch_add(1, std::memory_order_acq_rel);
            if (type == events::EventType::MapTransaction && !applied) replica_failed_ = true;
            uint32_t closed = 0;
            for (const auto& session : sessions_) {
                if (session->Selects(type) &&
                    session->state.load(std::memory_order_acquire) != EventSession::State::Closed) {
                    FailSession(*session, EventSession::Failure::Event);
                    ++closed;
                }
            }
            log_->error(
                "ObserverServer: event type {} at stream position {} failed on the observer thread "
                "({}); {} client(s) that selected it were closed",
                static_cast<int>(type), position, error.what(), closed);
        }
        event.reset();
    }

    std::erase_if(sessions_, [](const std::shared_ptr<EventSession>& session) {
        return session->state.load(std::memory_order_acquire) == EventSession::State::Closed;
    });
    return did_work;
}

std::shared_ptr<const SnapshotAtlas> EventHub::CopyReplica() {
    if (replica_failed_) {
        log_->error(
            "ObserverServer: the observer's Atlas missed a MapTransaction (see the error before): "
            "a client that wants a snapshot is closed");
        return nullptr;
    }
    try {
        if (options_.fault_for_testing) options_.fault_for_testing("copy");
        const auto start = options_.clock();
        auto copy = std::make_shared<const SnapshotAtlas>(replica_);
        const auto end = options_.clock();
        replica_copies_.fetch_add(1, std::memory_order_acq_rel);
        const auto took = end - start;
        next_copy_ = end + took * options_.snapshot_copy_spacing;
        if (took >= kSlowCopy) {
            log_->warn(
                "ObserverServer: copying the Atlas for a snapshot took {} ms on the observer "
                "thread; the next copy waits {} ms",
                std::chrono::duration_cast<std::chrono::milliseconds>(took).count(),
                std::chrono::duration_cast<std::chrono::milliseconds>(next_copy_ - end).count());
        }
        return copy;
    } catch (const std::exception& error) {
        log_->error(
            "ObserverServer: copying the Atlas for a snapshot failed ({}); the clients waiting for "
            "it are closed",
            error.what());
        return nullptr;
    }
}

void EventHub::Deliver(EventSession& session, const MessagePtr& message, size_t bytes,
                       uint64_t position) {
    // Only this thread adds to queued_bytes, so a stale (too high) reading can
    // only overflow a little early, never accept too much.
    const uint64_t queued = session.queued_bytes.load(std::memory_order_acquire);
    bool queue_failed = false;
    if (Fits(queued, bytes, options_.max_pending_bytes)) {
        // Added before the enqueue: the handler subtracts after its dequeue, so
        // the count can never go below zero.
        session.queued_bytes.fetch_add(bytes, std::memory_order_acq_rel);
        if (session.queue.enqueue(
                QueuedItem{message, bytes, session.generation.load(std::memory_order_relaxed)})) {
            session.wake.Notify();
            return;
        }
        // The queue could not allocate (WR-05): the bytes were never queued, and
        // the message is lost like one over the bound, so the client is told the
        // same way (a resync or a Gap), never left to miss it silently.
        session.queued_bytes.fetch_sub(bytes, std::memory_order_acq_rel);
        queue_failed = true;
    }

    // Overflow (D-05): the client does not keep up. Everything queued is stale
    // from here on; the new generation tells the handler so, also for an item it
    // popped before the purge.
    const uint32_t generation = session.generation.fetch_add(1, std::memory_order_acq_rel) + 1;
    const uint64_t held = queued + bytes;  // what the queue would have held
    const std::string why = queue_failed ? std::string("its queue could not allocate")
                                         : std::to_string(held) + " bytes > max_pending_bytes " +
                                               std::to_string(options_.max_pending_bytes);
    const Purged purged = Purge(session);
    const uint64_t lost = purged.messages + 1;  // the new message is dropped too
    dropped_messages_.fetch_add(lost, std::memory_order_acq_rel);
    if (session.wants_snapshot) {
        // A client with snapshots is brought back by a fresh one, but only once
        // its handler is ready: the replica is copied then, not now.
        EventSession::State state = session.state.load(std::memory_order_acquire);
        while (state != EventSession::State::Closed &&
               !session.state.compare_exchange_weak(state, EventSession::State::NeedsSnapshot,
                                                    std::memory_order_acq_rel,
                                                    std::memory_order_acquire)) {
        }
        // A snapshot copy the handler never took is stale now: free it, a stalled
        // client holds no replica copy (the next admission makes a new one).
        session.snapshot.store(nullptr, std::memory_order_release);
        log_->warn("ObserverServer: client {} fell behind ({}): resync with a fresh snapshot",
                   session.id, why);
    } else {
        // A client without snapshots stays Live and is told what it lost: one Gap
        // in place of the discarded messages, counting those of an earlier Gap
        // that was still queued.
        auto gap = std::make_shared<v1::ServerMessage>();
        gap->mutable_gap()->set_dropped_messages(lost + purged.gapped);
        gap->mutable_gap()->set_stream_position(position);
        const size_t gap_bytes = gap->ByteSizeLong();
        session.queued_bytes.fetch_add(gap_bytes, std::memory_order_acq_rel);
        if (!session.queue.enqueue(QueuedItem{std::move(gap), gap_bytes, generation})) {
            // Not even the Gap fits in memory: the stream ends instead of
            // losing messages silently (WR-05).
            session.queued_bytes.fetch_sub(gap_bytes, std::memory_order_acq_rel);
            log_->error(
                "ObserverServer: client {} fell behind ({}) and its Gap could not be queued: "
                "the client is closed",
                session.id, why);
            FailSession(session, EventSession::Failure::Queue);
            return;
        }
        gaps_.fetch_add(1, std::memory_order_acq_rel);
        log_->warn("ObserverServer: client {} fell behind ({}): sent Gap of {} messages", session.id,
                   why, lost + purged.gapped);
    }
    session.wake.Notify();
}

void EventHub::WakeSessions() {
    for (const auto& session : sessions_) session->wake.Notify();
}

void EventHub::CloseAll() {
    std::atomic_thread_fence(std::memory_order_seq_cst);
    std::shared_ptr<EventSession> registration;
    while (registrations_.try_dequeue(registration)) CloseSession(*registration);
    for (const auto& waiting : waiting_) CloseSession(*waiting);
    waiting_.clear();
    for (const auto& session : sessions_) CloseSession(*session);
    sessions_.clear();
}

namespace {

// The end of a handler whose session is Closed: Failed if a failure closed it
// (FailSession), else Stopped (the server closed it, or the handler itself).
SessionEnd ClosedEnd(const EventSession& session) {
    return session.failure.load(std::memory_order_acquire) == EventSession::Failure::None
               ? SessionEnd::Stopped
               : SessionEnd::Failed;
}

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
        if (state == EventSession::State::Closed) return ClosedEnd(session);
        if (state != EventSession::State::Registering) break;
        if (cancelled()) return SessionEnd::Cancelled;
        session.wake.Wait(seen);
    }

    if (!write(hello)) return SessionEnd::PeerGone;

    // The generation of the newest SnapshotBegin or Gap written so far. An item
    // queued under an older one belongs before it, so it is never written after
    // it. Judged against what this thread itself wrote, not against the
    // observer's counter: an item taken just before an overflow is still a real,
    // in-order message and goes out ahead of the Gap that counts what followed.
    uint32_t floor_generation = session.generation.load(std::memory_order_acquire);

    while (true) {
        const uint32_t seen = session.wake.Snapshot();
        const EventSession::State state = session.state.load(std::memory_order_acquire);

        if (state == EventSession::State::Snapshotting) {
            // The first snapshot of the stream or a resync after an overflow. The
            // session's reference is released at once: the copy lives only as
            // long as this local, so it is freed when the snapshot is written.
            std::shared_ptr<const SnapshotAtlas> atlas =
                session.snapshot.exchange(nullptr, std::memory_order_acq_rel);
            const uint64_t position = session.join_position.load(std::memory_order_acquire);
            // The observer pushes nothing between the overflow that bumped the
            // generation and this admission, so this is the generation of every
            // item that follows the snapshot.
            floor_generation = session.generation.load(std::memory_order_acquire);
            if (atlas) {
                const std::optional<SessionEnd> ended = WriteSnapshot(
                    *atlas, position, session.KeyOf(events::EventType::MapTransaction),
                    snapshot_options, stopping, write, cancelled);
                atlas.reset();
                if (ended) return *ended;
            }
            // Fails when the queue overflowed again meanwhile (NeedsSnapshot) or
            // the session closed: the next pass handles either.
            EventSession::State expected = EventSession::State::Snapshotting;
            session.state.compare_exchange_strong(expected, EventSession::State::Live,
                                                  std::memory_order_acq_rel);
            continue;
        }

        if (state == EventSession::State::NeedsSnapshot) {
            // Whatever is still queued is older than the snapshot to come (the
            // observer purged and pushes nothing now): dropped, then the observer
            // is told that this handler is about to write.
            QueuedItem stale;
            while (session.queue.try_dequeue(stale)) {
                session.queued_bytes.fetch_sub(stale.bytes, std::memory_order_acq_rel);
            }
            if (!session.ready_for_snapshot.exchange(true, std::memory_order_acq_rel)) {
                session.NotifyObserver();
            }
        } else {
            QueuedItem item;
            while (session.queue.try_dequeue(item)) {
                session.queued_bytes.fetch_sub(item.bytes, std::memory_order_acq_rel);
                if (item.generation < floor_generation) continue;  // stale
                if (item.message->has_gap()) floor_generation = item.generation;
                if (!write(*item.message)) return SessionEnd::PeerGone;
            }
        }
        if (stopping.load(std::memory_order_seq_cst)) return SessionEnd::Stopped;
        if (session.state.load(std::memory_order_acquire) == EventSession::State::Closed) {
            return ClosedEnd(session);
        }
        if (cancelled()) return SessionEnd::Cancelled;
        session.wake.Wait(seen);
    }
}

}  // namespace voyahslam::remote::detail
