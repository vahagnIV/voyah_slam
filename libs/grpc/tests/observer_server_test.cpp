// ObserverServerTest: the server and the C++ client over gRPC. Most tests use
// the in-process channel (no sockets); the raw stream and the loopback tests use
// 127.0.0.1 with a port the operating system chooses.

#include <gtest/gtest.h>

#include <concurrentqueue.h>
#include <grpcpp/grpcpp.h>

#include <atomic>
#include <bit>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
#include <utility>
#include <vector>
#include <voyahslam/events/observable.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>

using namespace voyahslam;
namespace v1 = voyahslam::remote::v1;

namespace {

using std::chrono::milliseconds;

// Polls `condition` until it holds or the deadline passes. Synchronization is by
// the condition, never by a fixed sleep.
template <typename Condition>
bool WaitUntil(Condition condition, milliseconds timeout = milliseconds(5000)) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!condition()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(milliseconds(1));
    }
    return true;
}

// An ObserverClient that collects what the handlers deliver. The client is the
// last member, so its reader thread ends before the collected state is destroyed.
class CollectingClient {
public:
    explicit CollectingClient(remote::ObserverServer& server) : client_(server) { Start(); }
    explicit CollectingClient(remote::ObserverClientOptions options) : client_(std::move(options)) {
        Start();
    }

    bool WaitForHello() { return WaitUntil([this] { return hello_count_.load() > 0; }); }
    bool WaitForEvents(size_t count) {
        return WaitUntil([this, count] { return event_count_.load() >= count; });
    }
    bool WaitForClosed(milliseconds timeout = milliseconds(5000)) {
        return WaitUntil([this] { return closed_.load(); }, timeout);
    }

    [[nodiscard]] int hello_count() const { return hello_count_.load(); }
    [[nodiscard]] size_t event_count() const { return event_count_.load(); }
    // Valid once WaitForHello()/WaitForClosed() returned true.
    [[nodiscard]] const remote::ServerHello& hello() const { return hello_; }
    [[nodiscard]] const remote::StreamStatus& status() const { return status_; }

    // The events received so far, in order (test thread only).
    std::vector<events::EventPtr> Events() {
        events::EventPtr event;
        while (queue_.try_dequeue(event)) collected_.push_back(std::move(event));
        return collected_;
    }

    void Stop() { client_.Stop(); }

private:
    void Start() {
        remote::EventHandlers handlers;
        handlers.on_hello = [this](const remote::ServerHello& hello) {
            hello_ = hello;
            hello_count_.fetch_add(1);
        };
        handlers.on_event = [this](events::EventPtr event) {
            queue_.enqueue(std::move(event));
            event_count_.fetch_add(1);
        };
        handlers.on_closed = [this](const remote::StreamStatus& status) {
            status_ = status;
            closed_.store(true);
        };
        client_.Subscribe(std::move(handlers));
    }

    moodycamel::ConcurrentQueue<events::EventPtr> queue_;
    std::vector<events::EventPtr> collected_;
    remote::ServerHello hello_;
    remote::StreamStatus status_;
    std::atomic<int> hello_count_{0};
    std::atomic<size_t> event_count_{0};
    std::atomic<bool> closed_{false};
    remote::ObserverClient client_;
};

// Reads the wire messages of one stream over the loopback port, to look at
// fields the client API does not show (the stream position of an event).
class RawStream {
public:
    explicit RawStream(int port, uint32_t schema_version = 1)
        : stub_(v1::SlamObserver::NewStub(
              grpc::CreateChannel("127.0.0.1:" + std::to_string(port),
                                  grpc::InsecureChannelCredentials()))) {
        reader_ = std::thread([this, schema_version] {
            v1::SubscribeRequest request;
            request.set_schema_version(schema_version);
            auto stream = stub_->Subscribe(&context_, request);
            v1::ServerMessage message;
            while (stream->Read(&message)) {
                if (message.has_hello()) {
                    hello_ = message.hello();
                    hello_seen_.store(true);
                } else if (message.has_event()) {
                    events_.enqueue(message.event());
                    event_count_.fetch_add(1);
                }
            }
            status_ = stream->Finish();
            closed_.store(true);
        });
    }
    ~RawStream() {
        context_.TryCancel();
        if (reader_.joinable()) reader_.join();
    }
    RawStream(const RawStream&) = delete;
    RawStream& operator=(const RawStream&) = delete;

    bool WaitForHello() { return WaitUntil([this] { return hello_seen_.load(); }); }
    bool WaitForEvents(size_t count) {
        return WaitUntil([this, count] { return event_count_.load() >= count; });
    }
    bool WaitForClosed() { return WaitUntil([this] { return closed_.load(); }); }

    std::vector<v1::Event> Events() {
        v1::Event event;
        while (events_.try_dequeue(event)) collected_.push_back(event);
        return collected_;
    }
    [[nodiscard]] const v1::Hello& hello() const { return hello_; }
    [[nodiscard]] const grpc::Status& status() const { return status_; }

private:
    std::unique_ptr<v1::SlamObserver::Stub> stub_;
    grpc::ClientContext context_;
    moodycamel::ConcurrentQueue<v1::Event> events_;
    std::vector<v1::Event> collected_;
    v1::Hello hello_;
    grpc::Status status_;
    std::atomic<bool> hello_seen_{false};
    std::atomic<size_t> event_count_{0};
    std::atomic<bool> closed_{false};
    std::thread reader_;
};

std::shared_ptr<events::TrackingLost> MakeLost(uint32_t map_id, double timestamp, bool is_final,
                                               bool priority = false) {
    auto lost = std::make_shared<events::TrackingLost>();
    lost->map_id = map::MapId{map_id};
    lost->timestamp = timestamp;
    lost->final = is_final;
    lost->priority = priority;
    return lost;
}

struct LostSpec {
    uint32_t map_id;
    double timestamp;
    bool is_final;
    bool priority;
};

// Values that need bit-exact transport: a negative zero, a large timestamp with
// a long fraction and the smallest denormal.
const std::vector<LostSpec> kSpecs = {
    {1, 0.5, true, false},
    {2, 1.25, false, true},
    {3, -0.0, true, false},
    {4, 1520531829.251142058, false, false},
    {5, 4.9e-324, true, false},
};

void PublishSpecs(events::Observable& source, size_t count = kSpecs.size()) {
    for (size_t i = 0; i < count; ++i) {
        source.Notify(MakeLost(kSpecs[i].map_id, kSpecs[i].timestamp, kSpecs[i].is_final,
                               kSpecs[i].priority));
    }
}

void ExpectEquals(const events::EventPtr& event, const LostSpec& spec) {
    ASSERT_TRUE(event);
    ASSERT_EQ(event->type, events::EventType::TrackingLost);
    const auto& lost = static_cast<const events::TrackingLost&>(*event);
    EXPECT_EQ(lost.map_id, map::MapId{spec.map_id});
    EXPECT_EQ(lost.priority, spec.priority);
    EXPECT_EQ(lost.final, spec.is_final);
    EXPECT_EQ(std::bit_cast<uint64_t>(lost.timestamp), std::bit_cast<uint64_t>(spec.timestamp));
}

}  // namespace

TEST(ObserverServerTest, ClientReceivesHello) {
    remote::ObserverServer server;
    server.Start();
    CollectingClient client(server);
    ASSERT_TRUE(client.WaitForHello());
    EXPECT_EQ(client.hello().schema_version, 1u);
    EXPECT_EQ(client.hello().descriptor_size, 32u);
    EXPECT_EQ(client.hello().library_version, VOYAHSLAM_VERSION_STRING);
    EXPECT_FALSE(client.hello().library_version.empty());
    client.Stop();
    EXPECT_EQ(client.hello_count(), 1);
}

TEST(ObserverServerTest, TrackingLostReachesClient) {
    remote::ObserverServer server;
    server.Start();
    CollectingClient client(server);
    RawStream raw(server.port());
    ASSERT_TRUE(client.WaitForHello());
    ASSERT_TRUE(raw.WaitForHello());

    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    PublishSpecs(source);

    ASSERT_TRUE(client.WaitForEvents(kSpecs.size()));
    ASSERT_TRUE(raw.WaitForEvents(kSpecs.size()));
    const std::vector<events::EventPtr> received = client.Events();
    ASSERT_EQ(received.size(), kSpecs.size());
    for (size_t i = 0; i < kSpecs.size(); ++i) ExpectEquals(received[i], kSpecs[i]);

    // The first message is Hello (schema 1, 32-byte descriptors); every Event
    // carries the observer's stream position, 1..n for a client that gets all.
    EXPECT_EQ(raw.hello().schema_version(), 1u);
    EXPECT_EQ(raw.hello().descriptor_size(), 32u);
    const std::vector<v1::Event> wire = raw.Events();
    ASSERT_EQ(wire.size(), kSpecs.size());
    for (size_t i = 0; i < wire.size(); ++i) {
        EXPECT_EQ(wire[i].stream_position(), i + 1);
    }
}

TEST(ObserverServerTest, TwoClientsEachGetEveryEvent) {
    remote::ObserverServer server;
    server.Start();
    CollectingClient first(server);
    CollectingClient second(server);
    ASSERT_TRUE(first.WaitForHello());
    ASSERT_TRUE(second.WaitForHello());

    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    PublishSpecs(source, 3);

    ASSERT_TRUE(first.WaitForEvents(3));
    ASSERT_TRUE(second.WaitForEvents(3));
    const std::vector<events::EventPtr> from_first = first.Events();
    const std::vector<events::EventPtr> from_second = second.Events();
    ASSERT_EQ(from_first.size(), 3u);
    ASSERT_EQ(from_second.size(), 3u);
    for (size_t i = 0; i < 3; ++i) {
        ExpectEquals(from_first[i], kSpecs[i]);
        ExpectEquals(from_second[i], kSpecs[i]);
    }
}
