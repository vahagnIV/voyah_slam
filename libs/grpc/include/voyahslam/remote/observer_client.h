#ifndef VOYAHSLAM_REMOTE_OBSERVER_CLIENT_H
#define VOYAHSLAM_REMOTE_OBSERVER_CLIENT_H

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <voyahslam/events/event_types.h>
#include <voyahslam/remote/stream_options.h>

namespace voyahslam::remote {

class ObserverServer;

// What the server says about itself in the first message of every stream.
struct ServerHello {
    uint32_t schema_version = 0;
    std::string library_version;
    uint32_t descriptor_size = 0;  // bytes per feature descriptor (32 for ORB)
    // What this stream carries: the options the client asked for, normalized by
    // the server (groups expanded into a sorted type list, omit_snapshot cleared
    // when MapTransaction is not selected). A client that asked for nothing sees
    // every type.
    StreamOptions effective_options;
};

// How a stream ended: the gRPC status code (0 = OK, 1 = CANCELLED, 3 =
// INVALID_ARGUMENT, 8 = RESOURCE_EXHAUSTED, 13 = INTERNAL, 14 = UNAVAILABLE)
// and its message. A message the client could not decode, or an exception from
// a handler, ends the stream with code 13.
struct StreamStatus {
    int code = 0;
    std::string message;
};

// Callbacks of one stream. They run on the client's reader thread, one at a
// time, in stream order. They must not block for long: a blocked handler stops
// the client reading, which is how gRPC flow control slows the server's writer
// for this client only. Any of them may be empty.
struct EventHandlers {
    std::function<void(const ServerHello&)> on_hello;
    // The library's own event type, rebuilt from the wire message. This includes
    // the synthetic MapTransactions of a snapshot (below).
    std::function<void(events::EventPtr)> on_event;
    // A client that connects mid-run first gets the map: on_snapshot_begin(k),
    // then on_event with synthetic MapTransactions that rebuild the Atlas as it
    // was after the server's first k events, then on_snapshot_end(k); the live
    // events that follow are the server's events k + 1, k + 2, ... (an
    // AtlasMirror consumes exactly this). A stream may carry another snapshot
    // later (after the client fell behind the server's byte bound):
    // on_snapshot_begin means "forget what you hold of the map".
    std::function<void(uint64_t stream_position)> on_snapshot_begin;
    std::function<void(uint64_t stream_position)> on_snapshot_end;
    // The client fell behind the server's byte bound and gets no snapshots (it
    // did not select MapTransaction, or omitted the snapshot): the server
    // discarded `dropped_messages` queued messages, the last event they covered
    // is `stream_position`, and the events that follow are live again. A client
    // that gets snapshots is never sent a Gap: it sees a new on_snapshot_begin
    // instead, and a second begin means "forget what you hold of the map".
    std::function<void(uint64_t dropped_messages, uint64_t stream_position)> on_gap;
    // Called once when the stream has ended, for any reason (also after Stop()).
    std::function<void(const StreamStatus&)> on_closed;
};

struct ObserverClientOptions {
    // "host:port" of an ObserverServer (used by the TCP constructor only).
    std::string target;
    // Largest message the client accepts. gRPC's own default is 4 MB; live events
    // are atomic units that can exceed it (a loop-correction MapTransaction), so
    // the default is high. Must be positive.
    int max_receive_message_bytes = 1 << 30;
};

// A read-only subscriber: connects to an ObserverServer, subscribes to its event
// stream and hands the events, rebuilt as the library's own types, to the
// handlers. It never sends anything but the subscription itself.
//
// Subscribe(), Stop() and the destructor belong to one controlling thread.
class ObserverClient {
public:
    // A channel to options.target over TCP (insecure). Throws
    // std::invalid_argument for an empty target or a non-positive size. Connects
    // lazily: an unreachable server shows up as on_closed (UNAVAILABLE).
    explicit ObserverClient(ObserverClientOptions options);
    // A channel to a started server in this process (no sockets; for tests).
    // `options.target` is ignored. Throws UsageError if the server is not
    // started.
    explicit ObserverClient(ObserverServer& server, ObserverClientOptions options = {});
    // Calls Stop().
    ~ObserverClient();
    ObserverClient(const ObserverClient&) = delete;
    ObserverClient& operator=(const ObserverClient&) = delete;

    // Starts the reader thread; the handlers receive Hello, then the events, then
    // on_closed. `options` choose what the server sends (default: everything,
    // D-07); invalid values end the stream with INVALID_ARGUMENT. Throws
    // UsageError if called a second time (also after Stop()).
    void Subscribe(EventHandlers handlers, StreamOptions options = StreamOptions::Everything());
    // Cancels the stream and joins the reader thread; on_closed has run when it
    // returns. Idempotent. Throws UsageError when called from a handler (on the
    // reader thread itself).
    void Stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_OBSERVER_CLIENT_H
