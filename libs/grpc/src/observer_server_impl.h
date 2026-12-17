#ifndef VOYAHSLAM_REMOTE_OBSERVER_SERVER_IMPL_H
#define VOYAHSLAM_REMOTE_OBSERVER_SERVER_IMPL_H

// Private to voyah_grpc: the state behind ObserverServer (the pimpl), shared
// with ObserverClient's in-process constructor.

#include <grpcpp/grpcpp.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/worker_thread.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>

#include "atomic_shared_ptr.h"

#include "event_hub.h"
#include "image_hub.h"

namespace voyahslam::remote {

// The peers of the open streams of one kind, for ObserverServer::
// peers_for_testing(): a fixed number of slots, each an atomic pointer to the
// peer string of one stream (no lock). A handler claims a slot when its stream
// starts and releases it when it ends.
class PeerBoard {
public:
    explicit PeerBoard(size_t capacity)
        : size_(capacity),
          slots_(std::make_unique<detail::AtomicSharedPtr<const std::string>[]>(capacity)) {}

    // The slot index, or size() when every slot is taken (the number of streams
    // is bounded by the client caps, so this does not happen).
    size_t Claim(std::string peer) {
        auto value = std::make_shared<const std::string>(std::move(peer));
        for (size_t i = 0; i < size_; ++i) {
            std::shared_ptr<const std::string> expected;
            if (slots_[i].compare_exchange_strong(expected, value, std::memory_order_acq_rel)) {
                return i;
            }
        }
        return size_;
    }
    void Release(size_t index) {
        if (index < size_) slots_[index].store(nullptr, std::memory_order_release);
    }
    [[nodiscard]] size_t size() const { return size_; }
    [[nodiscard]] std::vector<std::string> Snapshot() const {
        std::vector<std::string> peers;
        for (size_t i = 0; i < size_; ++i) {
            if (auto peer = slots_[i].load(std::memory_order_acquire)) peers.push_back(*peer);
        }
        return peers;
    }

private:
    size_t size_;
    std::unique_ptr<detail::AtomicSharedPtr<const std::string>[]> slots_;
};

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
    PeerBoard event_peers;  // test hook: peers of the open event streams
    PeerBoard image_peers;  // ... and of the open image streams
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
