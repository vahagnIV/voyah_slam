#ifndef VOYAHSLAM_REMOTE_OBSERVER_SERVER_H
#define VOYAHSLAM_REMOTE_OBSERVER_SERVER_H

#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/subscription.h>
#include <voyahslam/images/image.h>
#include <voyahslam/remote/image_types.h>

namespace voyahslam::features {
class OrbFeatureExtractor;
}
namespace voyahslam::slam {
template <typename TFeatureExtractor>
class Slam;
}

namespace voyahslam::remote {

struct ObserverServerOptions {
    // gRPC listening address. The default is loopback with a port chosen by the
    // operating system (read it back with ObserverServer::port()): the stream
    // has no TLS and no authentication, so the app decides if and how it is
    // exposed (D-12).
    std::string address = "127.0.0.1:0";
    // Event streams served at once; one more is refused with RESOURCE_EXHAUSTED.
    // Every active stream holds one gRPC handler thread.
    uint32_t max_clients = 8;
    // HTTP/2 keepalive pings, in milliseconds: a peer that stops answering is
    // dropped, so a dead client cannot hold a handler thread for hours.
    int keepalive_time_ms = 30000;
    int keepalive_timeout_ms = 10000;
    // Bytes of encoded messages one client's queue may hold while the client
    // does not keep up (a slow network or a stalled consumer). Server-side only:
    // nothing a client sends can raise it. The bound is inclusive (a queue of
    // exactly this many bytes is accepted, one more byte overflows), and a
    // single message larger than the bound is still accepted into an empty
    // queue, so a huge loop-correction transaction always flows; the queue
    // therefore never holds more than the bound plus the largest message.
    // On overflow the queue is discarded: a client that selected MapTransaction
    // is brought back with a fresh snapshot (a new SnapshotBegin; its
    // AtlasMirror resets and rebuilds), a client without snapshots gets a Gap
    // message and continues live. A slow client never slows SLAM, the observer
    // or other clients (D-05). Must be positive.
    uint64_t max_pending_bytes = uint64_t{128} << 20;
    // Image streams (SubscribeImages) served at once; one more is refused with
    // RESOURCE_EXHAUSTED (0 refuses every image stream). Counted apart from the
    // event streams. Every active stream holds one gRPC handler thread. The image
    // memory per client is bounded by design: one latest image per camera.
    uint32_t max_image_clients = 4;
    // Images PublishImage may have queued for the image worker while image
    // clients are connected (D-13). When the image worker does not keep up the
    // oldest queued image is dropped (counted in ObserverStats), so the app's
    // thread never waits. Must be positive.
    uint32_t image_intake_capacity = 8;
};

// Counters of an ObserverServer (see ObserverServer::stats()).
struct ObserverStats {
    uint32_t clients = 0;           // streams open now
    uint64_t stream_position = 0;   // events the observer has processed
    uint64_t resyncs = 0;           // overflows answered with a fresh snapshot
    uint64_t gaps = 0;              // overflows answered with a Gap message
    uint64_t dropped_messages = 0;  // queued messages discarded by those overflows
    uint32_t image_clients = 0;     // image streams open now
    // Images a client's handler never saw because a newer one of the same camera
    // replaced them first (D-15), summed over the clients.
    uint64_t image_replaced = 0;
    uint64_t image_intake_pushed = 0;   // images PublishImage queued for the image worker
    uint64_t image_intake_dropped = 0;  // queued images dropped (oldest first) at the bound,
                                        // or not queued for lack of memory
};

// The peers of the open streams as gRPC reports them ("ipv4:127.0.0.1:50321").
// A test hook (see ObserverServer::peers_for_testing()).
struct StreamPeers {
    std::vector<std::string> event_streams;
    std::vector<std::string> image_streams;
};

// Streams the library's events to remote clients over gRPC (voyah_grpc,
// DESIGN "gRPC Event Observer"). One-way and read-only: a client subscribes to a
// server-streaming RPC and receives what SLAM publishes; nothing a client sends
// changes SLAM state, and the server keeps no reference to the Slam.
//
// An app-owned observer like voyahviz::MapViewer, not a SLAM component: it has
// an inbox the app connects to the producers (before they start), a worker
// thread that drains the inbox and fans every event out to the connected
// clients, and one gRPC handler thread per client. The threads exchange events
// and messages only through lock-free queues, wake signals and atomics.
//
// Usage order: connect the producers to inbox() before they start and keep the
// returned events::Subscriptions (in a vector declared before the Slam); Start()
// at any time; stop the producers, then Stop() (or destroy the server).
//
// Why a concrete class and not a template: gRPC and protobuf stay behind the
// pimpl, so no public header of voyah_grpc includes them, and the codecs are
// .cpp code. The library is ORB-only today; Hello carries the descriptor size
// for a later extractor.
//
// Start(), Stop() and the destructor belong to one controlling thread.
class ObserverServer {
public:
    // Throws std::invalid_argument for an empty address, max_clients 0, a
    // non-positive keepalive value, max_pending_bytes 0 or image_intake_capacity
    // 0. Nothing listens until Start().
    explicit ObserverServer(ObserverServerOptions options = {});
    // Calls Stop().
    ~ObserverServer();
    ObserverServer(const ObserverServer&) = delete;
    ObserverServer& operator=(const ObserverServer&) = delete;

    // The inbox of this observer ("SlamObserver" in the "consumer is behind"
    // log); connect producers with AddObserver(server.inbox()) or
    // Observable::ConnectAsync. Events queue here until Start().
    [[nodiscard]] events::AsyncObserver& inbox();

    // Connects the inbox to the Tracker, the Mapper, the LoopCloser and, when
    // there is one, GlobalBA of `slam`, and returns the Subscriptions (3 or 4).
    // Call it before slam.Start() (AddObserver throws UsageError while a
    // producer runs) and keep the result in a vector declared before the Slam,
    // as the apps do. The server may Start() before or after the Slam. It sees
    // every MapTransaction from the first, so a client that connects later gets
    // a complete snapshot. The server keeps no pointer or reference to the Slam:
    // nothing the observer does can reach a SLAM call (D-01).
    [[nodiscard]] std::vector<events::Subscription> Attach(slam::Slam<features::OrbFeatureExtractor>& slam);

    // Starts listening and the worker thread. Throws std::runtime_error if the
    // address cannot be bound (GRPC_ARG_ALLOW_REUSEPORT is 0, so a taken port is
    // an error and not a second server on the same port); UsageError if the
    // server was started already or stopped (Stopped is terminal).
    void Start();
    // Ends every client's stream (events and images) and stops listening.
    // Idempotent; terminal.
    void Stop();

    // The port the server listens on (after Start()); 0 before.
    [[nodiscard]] int port() const;

    // Hands a camera image to the image clients (D-13). Call it next to
    // Tracker::Track() with the same timestamp, once per image and camera. It
    // returns at once and never touches SLAM: with no image client connected it
    // only counts the image (no copy, no allocation); with one it copies the
    // pixels on the caller's thread, so the app may reuse its buffer when this
    // returns, and the downscaling and encoding run on the server's image worker.
    // `image` may be a view. The gray overload sends one channel; the RGB overload
    // expects interleaved R, G, B. Thread-safe. Throws std::invalid_argument for
    // an image with a zero width or height (a caller bug); after Stop() it logs
    // once and returns.
    //
    // The image's identity is (timestamp, camera): the timestamp crosses the wire
    // bit-exactly, and the client matches it to its events by the same pair
    // (D-17). A repeated pair is logged once and still delivered.
    void PublishImage(double timestamp, Camera camera, const images::Image<uint8_t, 1>& image);
    void PublishImage(double timestamp, Camera camera, const images::Image<uint8_t, 3>& image);

    // The counters, readable from any thread at any time.
    [[nodiscard]] ObserverStats stats() const;

    // A test hook: the peer of every open event stream and image stream, so a
    // test can tell that the two streams of one client use two connections (D-23).
    [[nodiscard]] StreamPeers peers_for_testing() const;

private:
    friend class ObserverClient;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_OBSERVER_SERVER_H
