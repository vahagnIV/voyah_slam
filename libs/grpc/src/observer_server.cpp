#include <voyahslam/remote/observer_server.h>

#include <grpc/impl/channel_arg_names.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <voyahslam/errors.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/slam/slam.h>

#include "event_codec.h"
#include "observer_server_impl.h"
#include "stream_options_wire.h"

namespace voyahslam::remote {

namespace {

// How often the observer thread wakes the sessions of idle streams (see
// Impl::ticks). Sets how soon a handler notices that its client is gone.
constexpr std::chrono::milliseconds kLivenessPeriod{100};
// Copies of the observer's Atlas for snapshots take at most 1 / (9 + 1) of the
// observer thread's time, however often clients connect (WR-02).
constexpr uint32_t kSnapshotCopySpacing = 9;

// The status of a stream the hub closed because of a failure: INTERNAL, never
// OK, so a client does not take it for a normal stop of the server. The message
// says whether reconnecting can help (see DESIGN "Any other exception on the
// observer thread").
grpc::Status FailedStatus(detail::EventSession::Failure failure) {
    const char* reason = "";
    switch (failure) {
        case detail::EventSession::Failure::None:
        case detail::EventSession::Failure::Event:
            reason = "an event this stream selected failed on the server (see its log); "
                     "reconnect for a fresh stream";
            break;
        case detail::EventSession::Failure::Copy:
            reason = "copying the map for the snapshot failed on the server (see its log); "
                     "reconnect to try again";
            break;
        case detail::EventSession::Failure::ReplicaBehind:
            reason = "the server's map copy missed a transaction, it cannot send a snapshot "
                     "until it restarts (see its log)";
            break;
        case detail::EventSession::Failure::Queue:
            reason = "the server could not queue for this stream (out of memory, see its log)";
            break;
    }
    return grpc::Status(grpc::StatusCode::INTERNAL, std::string("ObserverServer: ") + reason);
}

void ValidateOptions(const ObserverServerOptions& options) {
    if (options.address.empty()) {
        throw std::invalid_argument("voyahslam::remote::ObserverServer: address must not be empty");
    }
    if (options.max_clients == 0) {
        throw std::invalid_argument("voyahslam::remote::ObserverServer: max_clients must be positive");
    }
    if (options.keepalive_time_ms <= 0 || options.keepalive_timeout_ms <= 0) {
        throw std::invalid_argument(
            "voyahslam::remote::ObserverServer: keepalive times must be positive");
    }
    if (options.max_pending_bytes == 0) {
        throw std::invalid_argument(
            "voyahslam::remote::ObserverServer: max_pending_bytes must be positive");
    }
    if (options.image_intake_capacity == 0) {
        throw std::invalid_argument(
            "voyahslam::remote::ObserverServer: image_intake_capacity must be positive");
    }
}

// True for an address that only this machine can reach: IPv4 loopback
// (127.x.y.z), "localhost", the IPv6 loopback and a unix socket.
bool IsLoopbackAddress(std::string_view address) {
    if (address.starts_with("unix:")) return true;
    const size_t colon = address.rfind(':');
    const std::string_view host = address.substr(0, colon);
    if (host == "localhost" || host == "[::1]") return true;
    if (!host.starts_with("127.")) return false;
    for (const char c : host) {
        if (!std::isdigit(static_cast<unsigned char>(c)) && c != '.') return false;
    }
    return true;
}

// Counts one active stream and releases it on every exit path of the handler.
class ClientSlot {
public:
    ClientSlot(std::atomic<uint32_t>& active, uint32_t max_clients) : active_(active) {
        admitted_ = active_.fetch_add(1, std::memory_order_acq_rel) < max_clients;
        if (!admitted_) active_.fetch_sub(1, std::memory_order_acq_rel);
    }
    ~ClientSlot() {
        if (admitted_) active_.fetch_sub(1, std::memory_order_acq_rel);
    }
    ClientSlot(const ClientSlot&) = delete;
    ClientSlot& operator=(const ClientSlot&) = delete;
    [[nodiscard]] bool admitted() const { return admitted_; }

private:
    std::atomic<uint32_t>& active_;
    bool admitted_ = false;
};

// Records the peer of a stream for the test hook while the handler runs.
class PeerRecord {
public:
    PeerRecord(PeerBoard& board, std::string peer) : board_(board), index_(board.Claim(std::move(peer))) {}
    ~PeerRecord() { board_.Release(index_); }
    PeerRecord(const PeerRecord&) = delete;
    PeerRecord& operator=(const PeerRecord&) = delete;

private:
    PeerBoard& board_;
    size_t index_;
};

// Marks the session finished on every exit path, so the observer thread prunes it.
class SessionCloser {
public:
    explicit SessionCloser(detail::EventSession& session) : session_(session) {}
    ~SessionCloser() {
        session_.state.store(detail::EventSession::State::Closed, std::memory_order_release);
    }
    SessionCloser(const SessionCloser&) = delete;
    SessionCloser& operator=(const SessionCloser&) = delete;

private:
    detail::EventSession& session_;
};

// An empty image is a caller bug (DESIGN "Argument-error policy"): it throws
// before anything is counted or copied.
template <int C>
void CheckNotEmpty(const images::Image<uint8_t, C>& image) {
    if (image.Width() == 0 || image.Height() == 0) {
        throw std::invalid_argument("voyahslam::remote::ObserverServer: PublishImage: the image is empty (" +
                                    std::to_string(image.Width()) + "x" +
                                    std::to_string(image.Height()) + ")");
    }
}

// Image options from the network: refused before anything is registered
// (T-03.2-28). Throws std::invalid_argument naming the field. every_nth 0 means
// every image; cameras empty means every camera; an unset downscale is the
// default 2 (D-24); png_level 0..9 and jpeg_quality 1..100 (D-16).
detail::ImageSessionOptions ImageOptionsFromWire(const v1::ImageStreamOptions& wire) {
    detail::ImageSessionOptions options;
    if (wire.cameras_size() > 0) {
        options.camera_mask = 0;
        for (const int camera : wire.cameras()) {
            if (camera == v1::CAMERA_LEFT) {
                options.camera_mask |= uint32_t{1} << detail::CameraIndex(Camera::Left);
            } else if (camera == v1::CAMERA_RIGHT) {
                options.camera_mask |= uint32_t{1} << detail::CameraIndex(Camera::Right);
            } else {
                throw std::invalid_argument("cameras: unknown camera " + std::to_string(camera));
            }
        }
    }
    options.every_nth = std::max<uint32_t>(wire.every_nth(), 1);
    options.downscale = wire.has_downscale() ? wire.downscale() : 2;
    if (options.downscale < 1 || options.downscale > 16) {
        throw std::invalid_argument("downscale: " + std::to_string(options.downscale) +
                                    " is not in 1..16");
    }
    // The PNG level and the JPEG quality are checked whatever the format, so a
    // request with a nonsense value is refused rather than silently ignored; an
    // unset one takes the default (PNG level 1, JPEG quality 85, D-16).
    const uint32_t png_level = wire.has_png_level() ? wire.png_level() : 1;
    if (png_level > 9) {
        throw std::invalid_argument("png_level: " + std::to_string(png_level) + " is not in 0..9");
    }
    options.png_level = static_cast<int>(png_level);
    const uint32_t jpeg_quality = wire.has_jpeg_quality() ? wire.jpeg_quality() : 85;
    if (jpeg_quality < 1 || jpeg_quality > 100) {
        throw std::invalid_argument("jpeg_quality: " + std::to_string(jpeg_quality) +
                                    " is not in 1..100");
    }
    options.jpeg_quality = static_cast<int>(jpeg_quality);
    switch (wire.format()) {
        case v1::IMAGE_FORMAT_UNSPECIFIED:
        case v1::IMAGE_FORMAT_RAW:
            options.format = ImageFormat::Raw;
            break;
        case v1::IMAGE_FORMAT_PNG:
            options.format = ImageFormat::Png;
            break;
        case v1::IMAGE_FORMAT_JPEG:
            options.format = ImageFormat::Jpeg;
            break;
        default:
            throw std::invalid_argument("format: unknown format " +
                                        std::to_string(static_cast<int>(wire.format())));
    }
    return options;
}

// Marks the image session finished on every exit path.
class ImageSessionCloser {
public:
    ImageSessionCloser(detail::ImageHub& hub, detail::ImageSession& session)
        : hub_(hub), session_(session) {}
    ~ImageSessionCloser() { hub_.Close(session_); }
    ImageSessionCloser(const ImageSessionCloser&) = delete;
    ImageSessionCloser& operator=(const ImageSessionCloser&) = delete;

private:
    detail::ImageHub& hub_;
    detail::ImageSession& session_;
};

}  // namespace

ObserverServer::Impl::Impl(ObserverServerOptions server_options)
    : options(std::move(server_options)),
      hub(detail::EventHubOptions{.max_pending_bytes = options.max_pending_bytes,
                                  .snapshot_copy_spacing = kSnapshotCopySpacing},
          inbox.wake_signal()),
      images(detail::ImageHubOptions{.intake_capacity = options.image_intake_capacity}),
      observer_thread(inbox.wake_signal()),
      event_peers(options.max_clients),
      image_peers(options.max_image_clients) {}

ObserverServer::Impl::~Impl() { Stop(); }

void ObserverServer::Impl::Start() {
    Lifecycle expected = Lifecycle::Created;
    if (!lifecycle.compare_exchange_strong(expected, Lifecycle::Starting,
                                           std::memory_order_acq_rel)) {
        throw UsageError(expected == Lifecycle::Stopped
                             ? "ObserverServer::Start() after Stop(): a stopped server is terminal"
                             : "ObserverServer::Start() called twice");
    }

    grpc::ServerBuilder builder;
    // A second server on a taken port must fail, not share it: the stream has no
    // authentication (D-12).
    builder.AddChannelArgument(GRPC_ARG_ALLOW_REUSEPORT, 0);
    builder.AddChannelArgument(GRPC_ARG_KEEPALIVE_TIME_MS, options.keepalive_time_ms);
    builder.AddChannelArgument(GRPC_ARG_KEEPALIVE_TIMEOUT_MS, options.keepalive_timeout_ms);
    int chosen_port = 0;
    builder.AddListeningPort(options.address, grpc::InsecureServerCredentials(), &chosen_port);
    builder.RegisterService(&service);
    std::unique_ptr<grpc::Server> built = builder.BuildAndStart();
    if (!built) {
        lifecycle.store(Lifecycle::Created, std::memory_order_release);
        throw std::runtime_error("voyahslam::remote::ObserverServer: cannot listen on " +
                                 options.address);
    }
    server = std::move(built);
    port = chosen_port;
    if (!IsLoopbackAddress(options.address)) {
        log->warn(
            "ObserverServer listens on {}: the stream has no TLS or authentication; anyone who "
            "can reach this address can read the map and camera images (D-12)",
            options.address);
    }

    ticker_stop.store(false, std::memory_order_release);
    ticker = std::thread([this] {
        while (!ticker_stop.load(std::memory_order_acquire)) {
            std::this_thread::sleep_for(kLivenessPeriod);
            ticks.fetch_add(1, std::memory_order_acq_rel);
            inbox.wake_signal().Notify();
            images.Tick();
        }
    });
    images.Start();
    uint64_t seen_ticks = 0;
    observer_thread.Start([this, seen_ticks]() mutable {
        bool did_work = false;
        try {
            did_work = hub.ProcessPending(inbox);
        } catch (const std::exception& error) {
            // The hub contains what an event or a snapshot copy throws, and its
            // admission allocates before it takes or changes a session, so what
            // reaches here (an allocation failure while it grows a vector of
            // sessions) left the hub as it was: the next wake (at most one tick)
            // retries. This is the last guard: nothing ends the observer thread
            // (and with it the process) from here.
            log->error("ObserverServer: the observer thread caught: {}", error.what());
        }
        const uint64_t ticks_now = ticks.load(std::memory_order_acquire);
        if (ticks_now != seen_ticks) {
            seen_ticks = ticks_now;
            hub.WakeSessions();
        }
        return did_work;
    });
    lifecycle.store(Lifecycle::Started, std::memory_order_release);
}

void ObserverServer::Impl::Stop() {
    if (lifecycle.exchange(Lifecycle::Stopped, std::memory_order_acq_rel) == Lifecycle::Stopped) {
        return;
    }
    // Handlers check `stopping` after registering and before every wait; the
    // observer thread ends first, then CloseAll wakes every session.
    stopping.store(true, std::memory_order_seq_cst);
    ticker_stop.store(true, std::memory_order_release);
    observer_thread.Stop();
    hub.CloseAll();
    images.Stop();
    if (ticker.joinable()) ticker.join();
    if (server) {
        // The handlers return now (their sessions are closed); a Write blocked on
        // flow control is cancelled at the deadline.
        server->Shutdown(std::chrono::system_clock::now() + std::chrono::seconds(1));
        server.reset();
    }
}

grpc::Status ObserverServer::Impl::SubscribeService::Subscribe(
    grpc::ServerContext* context, const v1::SubscribeRequest* request,
    grpc::ServerWriter<v1::ServerMessage>* writer) {
    ClientSlot slot(impl_.active_clients, impl_.options.max_clients);
    if (!slot.admitted()) {
        return grpc::Status(grpc::StatusCode::RESOURCE_EXHAUSTED,
                            "ObserverServer: too many clients");
    }
    if (request->schema_version() != detail::kSchemaVersion) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT,
                            "ObserverServer: unsupported schema version " +
                                std::to_string(request->schema_version()) + ", expected " +
                                std::to_string(detail::kSchemaVersion));
    }

    // The client's options come from the network: refused before anything is
    // registered (T-03.2-16). They never raise a server-side bound.
    StreamOptions options;
    try {
        options = detail::StreamOptionsFromWire(request->options()).Normalized();
    } catch (const std::invalid_argument& error) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT,
                            std::string("ObserverServer: invalid stream options: ") + error.what());
    }

    std::shared_ptr<detail::EventSession> session = impl_.hub.Register(options);
    SessionCloser closer(*session);
    const PeerRecord peer(impl_.event_peers, context->peer());

    v1::ServerMessage hello;
    v1::Hello* body = hello.mutable_hello();
    body->set_schema_version(detail::kSchemaVersion);
    body->set_library_version(VOYAHSLAM_VERSION_STRING);
    body->set_descriptor_size(features::OrbFeatureExtractor::DescriptorSize);
    *body->mutable_effective_options() = detail::StreamOptionsToWire(session->options);

    const detail::SessionEnd end = detail::RunEventSession(
        *session, hello, impl_.stopping,
        [writer](const v1::ServerMessage& message) { return writer->Write(message); },
        [context] { return context->IsCancelled(); });
    switch (end) {
        case detail::SessionEnd::Stopped:
            return grpc::Status::OK;
        case detail::SessionEnd::SnapshotFailed:
            return grpc::Status(grpc::StatusCode::INTERNAL,
                                "ObserverServer: the map holds data without a wire form");
        case detail::SessionEnd::Failed:
            return FailedStatus(session->failure.load(std::memory_order_acquire));
        case detail::SessionEnd::PeerGone:
        case detail::SessionEnd::Cancelled:
            break;
    }
    return grpc::Status::CANCELLED;
}

grpc::Status ObserverServer::Impl::SubscribeService::SubscribeImages(
    grpc::ServerContext* context, const v1::ImageSubscribeRequest* request,
    grpc::ServerWriter<v1::ImageMessage>* writer) {
    ClientSlot slot(impl_.active_image_clients, impl_.options.max_image_clients);
    if (!slot.admitted()) {
        return grpc::Status(grpc::StatusCode::RESOURCE_EXHAUSTED,
                            "ObserverServer: too many image clients");
    }
    if (request->schema_version() != detail::kSchemaVersion) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT,
                            "ObserverServer: unsupported schema version " +
                                std::to_string(request->schema_version()) + ", expected " +
                                std::to_string(detail::kSchemaVersion));
    }

    detail::ImageSessionOptions options;
    try {
        options = ImageOptionsFromWire(request->options());
    } catch (const std::invalid_argument& error) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT,
                            std::string("ObserverServer: invalid image options: ") + error.what());
    }
    std::shared_ptr<detail::ImageSession> session = impl_.images.Register(options);
    ImageSessionCloser closer(impl_.images, *session);
    const PeerRecord peer(impl_.image_peers, context->peer());

    const detail::SessionEnd end = detail::RunImageSession(
        *session, impl_.stopping,
        [writer](const v1::ImageMessage& message) { return writer->Write(message); },
        [context] { return context->IsCancelled(); });
    if (end == detail::SessionEnd::Stopped) return grpc::Status::OK;
    if (end == detail::SessionEnd::Failed) {
        return FailedStatus(detail::EventSession::Failure::Queue);
    }
    return grpc::Status::CANCELLED;
}

ObserverServer::ObserverServer(ObserverServerOptions options) {
    ValidateOptions(options);
    impl_ = std::make_unique<Impl>(std::move(options));
}

ObserverServer::~ObserverServer() = default;

events::AsyncObserver& ObserverServer::inbox() { return impl_->inbox; }

std::vector<events::Subscription> ObserverServer::Attach(
    slam::Slam<features::OrbFeatureExtractor>& slam) {
    std::vector<events::Subscription> subscriptions;
    subscriptions.push_back(slam.tracker().AddObserver(inbox()));
    subscriptions.push_back(slam.mapper().AddObserver(inbox()));
    subscriptions.push_back(slam.loop_closer().AddObserver(inbox()));
    if (auto* global_ba = slam.global_ba()) {
        subscriptions.push_back(global_ba->AddObserver(inbox()));
    }
    return subscriptions;
}

void ObserverServer::Start() { impl_->Start(); }

void ObserverServer::Stop() { impl_->Stop(); }

int ObserverServer::port() const { return impl_->port; }

void ObserverServer::PublishImage(double timestamp, Camera camera,
                                  const images::Image<uint8_t, 1>& image) {
    CheckNotEmpty(image);
    impl_->images.Publish(timestamp, camera, image);
}

void ObserverServer::PublishImage(double timestamp, Camera camera,
                                  const images::Image<uint8_t, 3>& image) {
    CheckNotEmpty(image);
    impl_->images.Publish(timestamp, camera, image);
}

StreamPeers ObserverServer::peers_for_testing() const {
    return {impl_->event_peers.Snapshot(), impl_->image_peers.Snapshot()};
}

ObserverStats ObserverServer::stats() const {
    ObserverStats stats;
    stats.clients = impl_->active_clients.load(std::memory_order_acquire);
    stats.stream_position = impl_->hub.stream_position();
    stats.resyncs = impl_->hub.resyncs();
    stats.gaps = impl_->hub.gaps();
    stats.dropped_messages = impl_->hub.dropped_messages();
    stats.image_clients = impl_->images.image_sessions();
    stats.image_replaced = impl_->images.replaced();
    stats.image_intake_pushed = impl_->images.intake_pushed();
    stats.image_intake_dropped = impl_->images.intake_dropped();
    return stats;
}

}  // namespace voyahslam::remote
