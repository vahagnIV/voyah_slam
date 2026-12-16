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
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <spdlog/sinks/ringbuffer_sink.h>
#include <voyahslam/errors.h>
#include <voyahslam/events/observable.h>
#include <voyahslam/events/subscription.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>
#include <voyahslam/slam/slam.h>

#include "event_codec.h"
#include "support/event_equality.h"
#include "support/test_events.h"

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

    [[nodiscard]] bool closed() const { return closed_.load(); }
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

// A whole MapTransaction (a monocular keyframe with points and observations)
// crosses a real gRPC stream and is rebuilt equal.
TEST(ObserverServerTest, MapTransactionReachesClient) {
    remote::ObserverServer server;
    server.Start();
    CollectingClient client(server);
    ASSERT_TRUE(client.WaitForHello());

    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    auto published = remote_test::MakeTestMapTransaction();
    const std::shared_ptr<const events::Event> expected = published;
    source.Notify(std::move(published));

    ASSERT_TRUE(client.WaitForEvents(1));
    const std::vector<events::EventPtr> received = client.Events();
    ASSERT_EQ(received.size(), 1u);
    remote_test::ExpectEventEqual(*received[0], *expected);
}

// One event of each of the nine types, published in a fixed order, reaches the
// client in that order and equal.
TEST(ObserverServerTest, EveryEventTypeReachesClient) {
    remote::ObserverServer server;
    server.Start();
    CollectingClient client(server);
    ASSERT_TRUE(client.WaitForHello());

    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    std::vector<std::shared_ptr<const events::Event>> sent;
    const auto publish = [&](auto event) {
        sent.push_back(event);
        source.Notify(std::move(event));
    };
    publish(remote_test::MakeTestMapTransaction());
    publish(remote_test::MakeTestLoopDetected());
    publish(remote_test::MakeTestFrameTracked());
    publish(remote_test::MakeTestInitialization(true));
    publish(remote_test::MakeTestGlobalBA());
    publish(remote_test::MakeTestLoopRejected(events::LoopKind::Merge,
                                              events::LoopRejectionReason::DryRun));
    publish(remote_test::MakeTestLoopCandidates(events::LoopGate::Ransac));
    publish(remote_test::MakeTestRelocalizedInMap());
    publish(remote_test::MakeTestTrackingLost());
    ASSERT_EQ(sent.size(), 9u);

    ASSERT_TRUE(client.WaitForEvents(sent.size()));
    const std::vector<events::EventPtr> received = client.Events();
    ASSERT_EQ(received.size(), sent.size());
    for (size_t i = 0; i < sent.size(); ++i) {
        SCOPED_TRACE("event " + std::to_string(i));
        ASSERT_EQ(received[i]->type, sent[i]->type);
        remote_test::ExpectEventEqual(*received[i], *sent[i]);
    }
}

namespace {

// A server that is not an ObserverServer: sends Hello, then one Event whose
// descriptor bytes do not fit its feature count.
class MalformedService final : public v1::SlamObserver::Service {
public:
    grpc::Status Subscribe(grpc::ServerContext*, const v1::SubscribeRequest*,
                           grpc::ServerWriter<v1::ServerMessage>* writer) override {
        v1::ServerMessage hello;
        hello.mutable_hello()->set_schema_version(1);
        hello.mutable_hello()->set_descriptor_size(32);
        writer->Write(hello);

        v1::ServerMessage message;
        remote::detail::EncodeEvent(*remote_test::MakeTestMapTransaction(), 1,
                                    *message.mutable_event());
        message.mutable_event()
            ->mutable_map_transaction()
            ->mutable_added_frames(0)
            ->mutable_measurement()
            ->mutable_monocular()
            ->mutable_features()
            ->mutable_descriptors()
            ->pop_back();
        writer->Write(message);
        // Stay until the client leaves, as a live server would.
        return grpc::Status::OK;
    }
};

}  // namespace

TEST(ObserverServerTest, MalformedEventEndsStreamWithInternal) {
    MalformedService service;
    grpc::ServerBuilder builder;
    int port = 0;
    builder.AddListeningPort("127.0.0.1:0", grpc::InsecureServerCredentials(), &port);
    builder.RegisterService(&service);
    std::unique_ptr<grpc::Server> server = builder.BuildAndStart();
    ASSERT_TRUE(server);
    ASSERT_GT(port, 0);

    remote::ObserverClientOptions options;
    options.target = "127.0.0.1:" + std::to_string(port);
    {
        CollectingClient client(options);
        ASSERT_TRUE(client.WaitForClosed());
        EXPECT_EQ(client.hello_count(), 1);
        EXPECT_EQ(client.event_count(), 0u);
        EXPECT_EQ(client.status().code, static_cast<int>(grpc::StatusCode::INTERNAL));
        EXPECT_NE(client.status().message.find("descriptors"), std::string::npos)
            << client.status().message;
    }
    server->Shutdown();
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

// The server reads the Slam only to connect its inbox to the producers.
TEST(ObserverServerTest, AttachConnectsEveryProducer) {
    // Declared before the Slam: the Subscriptions are destroyed after it stopped.
    std::vector<events::Subscription> subscriptions;
    remote::ObserverServer server;
    slam::Slam<features::OrbFeatureExtractor> slam;

    subscriptions = server.Attach(slam);
    EXPECT_EQ(subscriptions.size(), 3u);  // tracker, mapper, loop closer; no global BA

    EXPECT_NO_THROW(slam.Start());
    EXPECT_NO_THROW(slam.Stop());
    server.Start();
    server.Stop();
}

TEST(ObserverServerTest, LoopbackClientReceivesEvents) {
    remote::ObserverServer server;  // default options: 127.0.0.1, port chosen by the OS
    server.Start();
    ASSERT_GE(server.port(), 1);
    ASSERT_LE(server.port(), 65535);

    remote::ObserverClientOptions options;
    options.target = "127.0.0.1:" + std::to_string(server.port());
    CollectingClient client(options);
    ASSERT_TRUE(client.WaitForHello());

    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    PublishSpecs(source, 1);
    ASSERT_TRUE(client.WaitForEvents(1));
    ExpectEquals(client.Events().at(0), kSpecs[0]);
}

// Captures the warnings of the "ObserverServer" logger while it lives.
class LogCapture {
public:
    LogCapture()
        : sink_(std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(64)),
          logger_(Logger::CreateLogger("ObserverServer")) {
        logger_->sinks().push_back(sink_);
    }
    ~LogCapture() { logger_->sinks().pop_back(); }
    LogCapture(const LogCapture&) = delete;
    LogCapture& operator=(const LogCapture&) = delete;

    [[nodiscard]] std::vector<std::string> Warnings() const {
        std::vector<std::string> lines;
        for (const auto& message : sink_->last_raw(64)) {
            if (message.level == spdlog::level::warn) {
                lines.emplace_back(message.payload.begin(), message.payload.end());
            }
        }
        return lines;
    }

private:
    std::shared_ptr<spdlog::sinks::ringbuffer_sink_mt> sink_;
    std::shared_ptr<spdlog::logger> logger_;
};

TEST(ObserverServerTest, NonLoopbackAddressWarns) {
    {
        LogCapture capture;
        remote::ObserverServerOptions options;
        options.address = "0.0.0.0:0";
        remote::ObserverServer server(options);
        server.Start();
        const std::vector<std::string> warnings = capture.Warnings();
        ASSERT_EQ(warnings.size(), 1u);
        EXPECT_NE(warnings[0].find("no TLS"), std::string::npos);
        EXPECT_NE(warnings[0].find("0.0.0.0:0"), std::string::npos);
    }
    for (const char* address : {"127.0.0.1:0", "localhost:0"}) {
        LogCapture capture;
        remote::ObserverServerOptions options;
        options.address = address;
        remote::ObserverServer server(options);
        server.Start();
        EXPECT_TRUE(capture.Warnings().empty()) << address;
    }
}

TEST(ObserverServerTest, SecondServerOnTakenPortThrows) {
    remote::ObserverServer first;
    first.Start();
    ASSERT_GT(first.port(), 0);

    remote::ObserverServerOptions options;
    options.address = "127.0.0.1:" + std::to_string(first.port());
    remote::ObserverServer second(options);
    EXPECT_THROW(second.Start(), std::runtime_error);
}

TEST(ObserverServerTest, ClientsBeyondMaxClientsAreRefused) {
    remote::ObserverServerOptions options;
    options.max_clients = 2;
    remote::ObserverServer server(options);
    server.Start();

    CollectingClient first(server);
    CollectingClient second(server);
    ASSERT_TRUE(first.WaitForHello());
    ASSERT_TRUE(second.WaitForHello());

    CollectingClient third(server);
    ASSERT_TRUE(third.WaitForClosed());
    EXPECT_EQ(third.status().code, static_cast<int>(grpc::StatusCode::RESOURCE_EXHAUSTED));
    EXPECT_EQ(third.hello_count(), 0);

    // A finished stream frees its place: the server notices the cancelled call
    // within about its liveness period, so the next client may need a retry.
    first.Stop();
    std::unique_ptr<CollectingClient> fourth;
    const auto deadline = std::chrono::steady_clock::now() + milliseconds(5000);
    while (!fourth && std::chrono::steady_clock::now() < deadline) {
        auto candidate = std::make_unique<CollectingClient>(server);
        ASSERT_TRUE(WaitUntil([&] { return candidate->hello_count() > 0 || candidate->closed(); }));
        if (candidate->hello_count() > 0) {
            fourth = std::move(candidate);
        } else {
            EXPECT_EQ(candidate->status().code,
                      static_cast<int>(grpc::StatusCode::RESOURCE_EXHAUSTED));
        }
    }
    EXPECT_TRUE(fourth) << "no place became free within 5 s";
}

TEST(ObserverServerTest, WrongSchemaVersionIsRefused) {
    remote::ObserverServer server;
    server.Start();
    for (const uint32_t version : {2u, 0u}) {
        RawStream stream(server.port(), version);
        ASSERT_TRUE(stream.WaitForClosed()) << version;
        EXPECT_EQ(stream.status().error_code(), grpc::StatusCode::INVALID_ARGUMENT) << version;
        EXPECT_EQ(stream.Events().size(), 0u);
    }
}

TEST(ObserverServerTest, StopEndsClientStreams) {
    remote::ObserverServer server;
    server.Start();
    CollectingClient first(server);
    CollectingClient second(server);
    ASSERT_TRUE(first.WaitForHello());
    ASSERT_TRUE(second.WaitForHello());

    const auto begin = std::chrono::steady_clock::now();
    server.Stop();
    EXPECT_LT(std::chrono::steady_clock::now() - begin, std::chrono::seconds(2));
    EXPECT_TRUE(first.WaitForClosed(milliseconds(2000)));
    EXPECT_TRUE(second.WaitForClosed(milliseconds(2000)));
    EXPECT_NO_THROW(server.Stop());  // idempotent
}

TEST(ObserverServerTest, LifecycleMisuseThrows) {
    {
        remote::ObserverServer server;
        server.Start();
        EXPECT_THROW(server.Start(), UsageError);
    }
    {
        remote::ObserverServer server;
        server.Start();
        server.Stop();
        EXPECT_THROW(server.Start(), UsageError);
    }
    {
        remote::ObserverServer never_started;
        EXPECT_THROW(remote::ObserverClient client(never_started), UsageError);
    }
    {
        remote::ObserverServerOptions no_clients;
        no_clients.max_clients = 0;
        EXPECT_THROW(remote::ObserverServer server(no_clients), std::invalid_argument);
        remote::ObserverServerOptions no_address;
        no_address.address.clear();
        EXPECT_THROW(remote::ObserverServer server(no_address), std::invalid_argument);
        remote::ObserverServerOptions no_keepalive;
        no_keepalive.keepalive_time_ms = 0;
        EXPECT_THROW(remote::ObserverServer server(no_keepalive), std::invalid_argument);
    }
    {
        remote::ObserverClientOptions no_target;
        EXPECT_THROW(remote::ObserverClient client(no_target), std::invalid_argument);
        remote::ObserverClientOptions no_size;
        no_size.target = "127.0.0.1:1";
        no_size.max_receive_message_bytes = 0;
        EXPECT_THROW(remote::ObserverClient client(no_size), std::invalid_argument);
    }
}
