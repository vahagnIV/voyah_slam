#ifndef VOYAHSLAM_REMOTE_OBSERVER_SERVER_IMPL_H
#define VOYAHSLAM_REMOTE_OBSERVER_SERVER_IMPL_H

// Private to voyah_grpc: the state behind ObserverServer (the pimpl), shared
// with ObserverClient's in-process constructor.

#include <grpcpp/grpcpp.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <thread>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/worker_thread.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>

#include "event_hub.h"
#include "image_hub.h"

namespace voyahslam::remote {

struct ObserverServer::Impl {
    enum class Lifecycle : uint8_t { Created, Starting, Started, Stopped };

    explicit Impl(ObserverServerOptions server_options);
    ~Impl();
    Impl(const Impl&) = delete;
    Impl& operator=(const Impl&) = delete;

    void Start();
    void Stop();

    // The gRPC side: one Subscribe or SubscribeImages call is one handler thread.
    class SubscribeService final : public v1::SlamObserver::Service {
    public:
        explicit SubscribeService(Impl& impl) : impl_(impl) {}
        grpc::Status Subscribe(grpc::ServerContext* context, const v1::SubscribeRequest* request,
                               grpc::ServerWriter<v1::ServerMessage>* writer) override;
        grpc::Status SubscribeImages(grpc::ServerContext* context,
                                     const v1::ImageSubscribeRequest* request,
                                     grpc::ServerWriter<v1::ImageMessage>* writer) override;

    private:
        Impl& impl_;
    };

    ObserverServerOptions options;
    events::AsyncObserver inbox{"SlamObserver"};
    detail::EventHub hub;
    detail::ImageHub images;  // PublishImage and the image streams (own worker thread)
    events::WorkerThread observer_thread;  // runs hub.ProcessPending on the inbox
    std::atomic<Lifecycle> lifecycle{Lifecycle::Created};
    std::atomic<bool> stopping{false};
    std::atomic<uint32_t> active_clients{0};
    std::atomic<uint32_t> active_image_clients{0};
    // A coarse clock for the observer thread: every tick it wakes the sessions
    // once, so a handler waiting on an idle stream notices a client that left.
    std::atomic<uint64_t> ticks{0};
    std::atomic<bool> ticker_stop{false};
    std::thread ticker;
    SubscribeService service{*this};
    std::unique_ptr<grpc::Server> server;
    int port = 0;
    std::shared_ptr<spdlog::logger> log = Logger::CreateLogger("ObserverServer");
};

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_OBSERVER_SERVER_IMPL_H
