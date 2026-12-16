#include <voyahslam/remote/observer_client.h>

#include <grpcpp/grpcpp.h>

#include <atomic>
#include <exception>
#include <stdexcept>
#include <thread>
#include <utility>
#include <voyahslam/errors.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>

#include "event_codec.h"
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
}

grpc::ChannelArguments ChannelArgs(const ObserverClientOptions& options) {
    grpc::ChannelArguments args;
    args.SetMaxReceiveMessageSize(options.max_receive_message_bytes);
    return args;
}

}  // namespace

struct ObserverClient::Impl {
    std::shared_ptr<grpc::Channel> channel;
    std::unique_ptr<v1::SlamObserver::Stub> stub;
    EventHandlers handlers;
    StreamOptions options;
    std::unique_ptr<grpc::ClientContext> context;
    std::thread reader;
    std::atomic<std::thread::id> reader_id{};
    bool subscribed = false;  // controlling thread only
    std::shared_ptr<spdlog::logger> log = Logger::CreateLogger("ObserverClient");

    void ReadLoop();
    void ReportClosed(const StreamStatus& status);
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
    impl_->channel = grpc::CreateCustomChannel(options.target, grpc::InsecureChannelCredentials(),
                                               ChannelArgs(options));
    impl_->stub = v1::SlamObserver::NewStub(impl_->channel);
}

ObserverClient::ObserverClient(ObserverServer& server, ObserverClientOptions options)
    : impl_(std::make_unique<Impl>()) {
    ValidateOptions(options);
    ObserverServer::Impl& server_impl = *server.impl_;
    if (server_impl.lifecycle.load(std::memory_order_acquire) !=
            ObserverServer::Impl::Lifecycle::Started ||
        !server_impl.server) {
        throw UsageError("ObserverClient: the ObserverServer is not started");
    }
    impl_->channel = server_impl.server->InProcessChannel(ChannelArgs(options));
    impl_->stub = v1::SlamObserver::NewStub(impl_->channel);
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
    impl_->reader = std::thread([impl = impl_.get()] { impl->ReadLoop(); });
}

void ObserverClient::Stop() {
    if (impl_->reader.joinable() &&
        impl_->reader_id.load(std::memory_order_acquire) == std::this_thread::get_id()) {
        throw UsageError("ObserverClient::Stop() from one of its own handlers");
    }
    if (impl_->context) impl_->context->TryCancel();
    if (impl_->reader.joinable()) impl_->reader.join();
}

}  // namespace voyahslam::remote
