#include <voyahslam/remote/observer_client.h>

#include <grpc/impl/channel_arg_names.h>
#include <grpcpp/grpcpp.h>

#include <array>
#include <atomic>
#include <algorithm>
#include <cstring>
#include <exception>
#include <optional>
#include <span>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <voyahslam/errors.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>

#include "event_codec.h"
#include "image_codec.h"
#include "measurement_codec.h"
#include "observer_server_impl.h"
#include "stream_options_wire.h"

namespace voyahslam::remote {

namespace {

constexpr int kInternalStatus = static_cast<int>(grpc::StatusCode::INTERNAL);

void ValidateOptions(const ObserverClientOptions& options) {
    if (options.max_receive_message_bytes <= 0) {
        throw std::invalid_argument(
            "voyahslam::remote::ObserverClient: max_receive_message_bytes must be positive");
    }
    if (options.max_image_bytes == 0) {
        throw std::invalid_argument(
            "voyahslam::remote::ObserverClient: max_image_bytes must be positive");
    }
}

grpc::ChannelArguments ChannelArgs(const ObserverClientOptions& options) {
    grpc::ChannelArguments args;
    args.SetMaxReceiveMessageSize(options.max_receive_message_bytes);
    return args;
}

// The image stream's channel (D-23): the same size limit, and a subchannel pool
// of its own, so that gRPC opens a second connection instead of multiplexing the
// image stream on the event stream's HTTP/2 connection (where a stalled image
// reader would hold back the events through the shared flow-control window).
grpc::ChannelArguments ImageChannelArgs(const ObserverClientOptions& options) {
    grpc::ChannelArguments args = ChannelArgs(options);
    args.SetInt(GRPC_ARG_USE_LOCAL_SUBCHANNEL_POOL, 1);
    return args;
}

[[nodiscard]] v1::Camera CameraToWire(Camera camera) {
    return camera == Camera::Left ? v1::CAMERA_LEFT : v1::CAMERA_RIGHT;
}

[[nodiscard]] v1::ImageFormat FormatToWire(ImageFormat format) {
    switch (format) {
        case ImageFormat::Raw:
            return v1::IMAGE_FORMAT_RAW;
        case ImageFormat::Png:
            return v1::IMAGE_FORMAT_PNG;
        case ImageFormat::Jpeg:
            return v1::IMAGE_FORMAT_JPEG;
    }
    return v1::IMAGE_FORMAT_UNSPECIFIED;
}

v1::ImageStreamOptions ImageOptionsToWire(const ImageStreamOptions& options) {
    v1::ImageStreamOptions wire;
    for (const Camera camera : options.cameras) wire.add_cameras(CameraToWire(camera));
    wire.set_every_nth(options.every_nth);
    wire.set_downscale(options.downscale);
    wire.set_format(FormatToWire(options.format));
    wire.set_png_level(static_cast<uint32_t>(options.png_level));
    wire.set_jpeg_quality(static_cast<uint32_t>(options.jpeg_quality));
    return wire;
}

// Rebuilds one image from the wire. The sizes and the compressed data come from
// the network: the decoded size is capped (limits.max_image_bytes) and checked
// against the message, and for PNG and JPEG against the data's own header,
// before any pixel buffer is allocated (T-03.2-29, T-03.2-31). Throws
// detail::DecodeError.
ReceivedImage DecodeImage(const v1::ImageMessage& message,
                          std::array<std::optional<uint64_t>, 2>& previous_sequence,
                          const detail::DecodeLimits& limits) {
    Camera camera = Camera::Left;
    switch (message.camera()) {
        case v1::CAMERA_LEFT:
            camera = Camera::Left;
            break;
        case v1::CAMERA_RIGHT:
            camera = Camera::Right;
            break;
        default:
            throw detail::DecodeError("ImageMessage: unknown camera " +
                                      std::to_string(static_cast<int>(message.camera())));
    }
    ImageFormat format = ImageFormat::Raw;
    switch (message.format()) {
        case v1::IMAGE_FORMAT_RAW:
            format = ImageFormat::Raw;
            break;
        case v1::IMAGE_FORMAT_PNG:
            format = ImageFormat::Png;
            break;
        case v1::IMAGE_FORMAT_JPEG:
            format = ImageFormat::Jpeg;
            break;
        default:
            throw detail::DecodeError("ImageMessage: format " +
                                      std::to_string(static_cast<int>(message.format())) +
                                      " is not supported by this client");
    }
    const uint32_t channels = message.channels();
    if (channels != 1 && channels != 3) {
        throw detail::DecodeError("ImageMessage: channels " + std::to_string(channels) +
                                  " is not 1 or 3");
    }
    const uint32_t width = message.width();
    const uint32_t height = message.height();

    ReceivedImage received;
    received.timestamp = message.timestamp();
    received.camera = camera;
    received.sequence = message.sequence();
    received.downscale = std::max<uint32_t>(message.downscale(), 1);
    received.source_width = message.source_width();
    received.source_height = message.source_height();
    received.format = format;

    const std::span<const uint8_t> data(
        reinterpret_cast<const uint8_t*>(message.data().data()), message.data().size());
    const auto decode = [&](auto channel_tag) {
        constexpr int C = decltype(channel_tag)::value;
        switch (format) {
            case ImageFormat::Raw:
                return detail::DecodeRaw<C>(data, width, height, limits);
            case ImageFormat::Png:
                return detail::DecodePng<C>(data, width, height, limits);
            case ImageFormat::Jpeg:
                return detail::DecodeJpeg<C>(data, width, height, limits);
        }
        throw detail::DecodeError("ImageMessage: unknown format");
    };
    if (channels == 1) {
        received.image = decode(std::integral_constant<int, 1>{});
    } else {
        received.image = decode(std::integral_constant<int, 3>{});
    }

    // Images this stream skipped since the previous one of the camera: the gaps
    // of `sequence`, in steps of every_nth.
    std::optional<uint64_t>& previous = previous_sequence[static_cast<size_t>(camera)];
    if (previous && message.sequence() > *previous) {
        const uint64_t step = std::max<uint32_t>(message.every_nth(), 1);
        const uint64_t skipped = (message.sequence() - *previous) / step - 1;
        received.skipped_before = static_cast<uint32_t>(std::min<uint64_t>(skipped, UINT32_MAX));
    }
    previous = message.sequence();
    return received;
}

}  // namespace

struct ObserverClient::Impl {
    std::shared_ptr<grpc::Channel> channel;
    std::unique_ptr<v1::SlamObserver::Stub> stub;
    // The image stream's own channel (D-23), made with the first one.
    std::shared_ptr<grpc::Channel> image_channel;
    std::unique_ptr<v1::SlamObserver::Stub> image_stub;
    ImageHandlers image_handlers;
    ImageStreamOptions image_options;
    uint64_t max_image_bytes = 0;
    bool wait_for_ready = false;
    std::unique_ptr<grpc::ClientContext> image_context;
    std::thread image_reader;
    std::atomic<std::thread::id> image_reader_id{};
    bool images_subscribed = false;  // controlling thread only
    EventHandlers handlers;
    StreamOptions options;
    std::unique_ptr<grpc::ClientContext> context;
    std::thread reader;
    std::atomic<std::thread::id> reader_id{};
    bool subscribed = false;  // controlling thread only
    std::shared_ptr<spdlog::logger> log = Logger::CreateLogger("ObserverClient");

    void ReadLoop();
    void ImageReadLoop();
    void ReportClosed(const StreamStatus& status);
    void ReportImagesClosed(const StreamStatus& status);
};

void ObserverClient::Impl::ReportClosed(const StreamStatus& status) {
    if (!handlers.on_closed) return;
    try {
        handlers.on_closed(status);
    } catch (const std::exception& error) {
        log->error("on_closed threw: {}", error.what());
    } catch (...) {
        log->error("on_closed threw");
    }
}

void ObserverClient::Impl::ReportImagesClosed(const StreamStatus& status) {
    if (!image_handlers.on_closed) return;
    try {
        image_handlers.on_closed(status);
    } catch (const std::exception& error) {
        log->error("image on_closed threw: {}", error.what());
    } catch (...) {
        log->error("image on_closed threw");
    }
}

void ObserverClient::Impl::ImageReadLoop() {
    image_reader_id.store(std::this_thread::get_id(), std::memory_order_release);
    v1::ImageSubscribeRequest request;
    request.set_schema_version(detail::kSchemaVersion);
    *request.mutable_options() = ImageOptionsToWire(image_options);
    std::unique_ptr<grpc::ClientReader<v1::ImageMessage>> stream =
        image_stub->SubscribeImages(image_context.get(), request);

    std::array<std::optional<uint64_t>, 2> previous_sequence;
    const detail::DecodeLimits limits{max_image_bytes};
    bool failed = false;
    StreamStatus failure;
    v1::ImageMessage message;
    while (stream->Read(&message)) {
        try {
            ReceivedImage image = DecodeImage(message, previous_sequence, limits);
            if (image_handlers.on_image) image_handlers.on_image(std::move(image));
        } catch (const std::exception& error) {
            failed = true;
            failure = {kInternalStatus, error.what()};
        } catch (...) {
            failed = true;
            failure = {kInternalStatus, "unknown exception in a handler"};
        }
        if (failed) {
            image_context->TryCancel();
            break;
        }
    }
    const grpc::Status status = stream->Finish();
    if (failed) {
        ReportImagesClosed(failure);
    } else {
        ReportImagesClosed({static_cast<int>(status.error_code()), status.error_message()});
    }
    image_reader_id.store(std::thread::id{}, std::memory_order_release);
}

void ObserverClient::Impl::ReadLoop() {
    reader_id.store(std::this_thread::get_id(), std::memory_order_release);
    v1::SubscribeRequest request;
    request.set_schema_version(detail::kSchemaVersion);
    *request.mutable_options() = detail::StreamOptionsToWire(options);
    std::unique_ptr<grpc::ClientReader<v1::ServerMessage>> stream =
        stub->Subscribe(context.get(), request);

    // One cache per stream: the measurements of the stream share their models.
    detail::DistortionModelCache models;
    bool failed = false;
    StreamStatus failure;
    v1::ServerMessage message;
    while (stream->Read(&message)) {
        try {
            switch (message.payload_case()) {
                case v1::ServerMessage::kHello: {
                    if (handlers.on_hello) {
                        ServerHello hello;
                        hello.schema_version = message.hello().schema_version();
                        hello.library_version = message.hello().library_version();
                        hello.descriptor_size = message.hello().descriptor_size();
                        hello.effective_options =
                            detail::StreamOptionsFromWire(message.hello().effective_options());
                        handlers.on_hello(hello);
                    }
                    break;
                }
                case v1::ServerMessage::kSnapshotBegin: {
                    if (handlers.on_snapshot_begin) {
                        handlers.on_snapshot_begin(message.snapshot_begin().stream_position());
                    }
                    break;
                }
                case v1::ServerMessage::kSnapshotEnd: {
                    if (handlers.on_snapshot_end) {
                        handlers.on_snapshot_end(message.snapshot_end().stream_position());
                    }
                    break;
                }
                case v1::ServerMessage::kGap: {
                    if (handlers.on_gap) {
                        handlers.on_gap(message.gap().dropped_messages(),
                                        message.gap().stream_position());
                    }
                    break;
                }
                case v1::ServerMessage::kEvent: {
                    // Decode even without a handler: bad wire data ends the stream.
                    events::EventPtr event = detail::DecodeEvent(message.event(), models);
                    if (handlers.on_event) handlers.on_event(std::move(event));
                    break;
                }
                case v1::ServerMessage::PAYLOAD_NOT_SET:
                    break;  // a payload this client does not know: skipped
            }
        } catch (const std::exception& error) {
            failed = true;
            failure = {kInternalStatus, error.what()};
        } catch (...) {
            failed = true;
            failure = {kInternalStatus, "unknown exception in a handler"};
        }
        if (failed) {
            context->TryCancel();
            break;
        }
    }
    const grpc::Status status = stream->Finish();
    if (failed) {
        ReportClosed(failure);
    } else {
        ReportClosed({static_cast<int>(status.error_code()), status.error_message()});
    }
    reader_id.store(std::thread::id{}, std::memory_order_release);
}

ObserverClient::ObserverClient(ObserverClientOptions options) : impl_(std::make_unique<Impl>()) {
    if (options.target.empty()) {
        throw std::invalid_argument("voyahslam::remote::ObserverClient: target must not be empty");
    }
    ValidateOptions(options);
    impl_->max_image_bytes = options.max_image_bytes;
    impl_->wait_for_ready = options.wait_for_ready;
    impl_->channel = grpc::CreateCustomChannel(options.target, grpc::InsecureChannelCredentials(),
                                               ChannelArgs(options));
    impl_->stub = v1::SlamObserver::NewStub(impl_->channel);
    impl_->image_channel = grpc::CreateCustomChannel(
        options.target, grpc::InsecureChannelCredentials(), ImageChannelArgs(options));
    impl_->image_stub = v1::SlamObserver::NewStub(impl_->image_channel);
}

ObserverClient::ObserverClient(ObserverServer& server, ObserverClientOptions options)
    : impl_(std::make_unique<Impl>()) {
    ValidateOptions(options);
    impl_->max_image_bytes = options.max_image_bytes;
    impl_->wait_for_ready = options.wait_for_ready;
    ObserverServer::Impl& server_impl = *server.impl_;
    if (server_impl.lifecycle.load(std::memory_order_acquire) !=
            ObserverServer::Impl::Lifecycle::Started ||
        !server_impl.server) {
        throw UsageError("ObserverClient: the ObserverServer is not started");
    }
    impl_->channel = server_impl.server->InProcessChannel(ChannelArgs(options));
    impl_->stub = v1::SlamObserver::NewStub(impl_->channel);
    impl_->image_channel = server_impl.server->InProcessChannel(ImageChannelArgs(options));
    impl_->image_stub = v1::SlamObserver::NewStub(impl_->image_channel);
}

ObserverClient::~ObserverClient() {
    // A destructor cannot report a UsageError: Stop() from the reader thread is
    // the only way it throws, and a handler cannot destroy its own client.
    try {
        Stop();
    } catch (...) {
    }
}

void ObserverClient::Subscribe(EventHandlers handlers, StreamOptions options) {
    if (impl_->subscribed) {
        throw UsageError("ObserverClient::Subscribe() called twice");
    }
    impl_->subscribed = true;
    impl_->handlers = std::move(handlers);
    impl_->options = std::move(options);
    impl_->context = std::make_unique<grpc::ClientContext>();
    if (impl_->wait_for_ready) impl_->context->set_wait_for_ready(true);
    impl_->reader = std::thread([impl = impl_.get()] { impl->ReadLoop(); });
}

void ObserverClient::SubscribeImages(ImageHandlers handlers, ImageStreamOptions options) {
    if (impl_->images_subscribed) {
        throw UsageError("ObserverClient::SubscribeImages() called twice");
    }
    impl_->images_subscribed = true;
    impl_->image_handlers = std::move(handlers);
    impl_->image_options = std::move(options);
    impl_->image_context = std::make_unique<grpc::ClientContext>();
    if (impl_->wait_for_ready) impl_->image_context->set_wait_for_ready(true);
    impl_->image_reader = std::thread([impl = impl_.get()] { impl->ImageReadLoop(); });
}

void ObserverClient::StopImages() {
    if (impl_->image_reader.joinable() &&
        impl_->image_reader_id.load(std::memory_order_acquire) == std::this_thread::get_id()) {
        throw UsageError("ObserverClient::StopImages() from one of its own handlers");
    }
    if (impl_->image_context) impl_->image_context->TryCancel();
    if (impl_->image_reader.joinable()) impl_->image_reader.join();
}

void ObserverClient::Stop() {
    const std::thread::id self = std::this_thread::get_id();
    if ((impl_->reader.joinable() && impl_->reader_id.load(std::memory_order_acquire) == self) ||
        (impl_->image_reader.joinable() &&
         impl_->image_reader_id.load(std::memory_order_acquire) == self)) {
        throw UsageError("ObserverClient::Stop() from one of its own handlers");
    }
    if (impl_->context) impl_->context->TryCancel();
    if (impl_->image_context) impl_->image_context->TryCancel();
    if (impl_->reader.joinable()) impl_->reader.join();
    if (impl_->image_reader.joinable()) impl_->image_reader.join();
}

}  // namespace voyahslam::remote
