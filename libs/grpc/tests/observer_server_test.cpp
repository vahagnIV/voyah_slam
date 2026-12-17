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
#include <voyahslam/remote/atlas_mirror.h>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/remote/stream_options.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>
#include <voyahslam/slam/slam.h>

#include "event_codec.h"
#include "stream_options_wire.h"
#include "support/atlas_equality.h"
#include "support/event_equality.h"
#include "support/test_events.h"
#include "support/transaction_script.h"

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
    // With a mirror, the client feeds it from its reader thread; the mirror must
    // outlive this object.
    explicit CollectingClient(remote::ObserverServer& server, remote::AtlasMirror* mirror = nullptr,
                              remote::StreamOptions options = remote::StreamOptions::Everything())
        : client_(server) {
        Start(mirror, std::move(options));
    }
    explicit CollectingClient(remote::ObserverClientOptions options,
                              remote::StreamOptions stream_options = remote::StreamOptions::Everything(),
                              remote::AtlasMirror* mirror = nullptr)
        : client_(std::move(options)) {
        Start(mirror, std::move(stream_options));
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
    // Snapshot markers seen, with the positions they carried.
    [[nodiscard]] int snapshot_begins() const { return snapshot_begins_.load(); }
    [[nodiscard]] int snapshot_ends() const { return snapshot_ends_.load(); }
    [[nodiscard]] uint64_t begin_position() const { return begin_position_.load(); }
    [[nodiscard]] uint64_t end_position() const { return end_position_.load(); }
    // Events received when the snapshot ended (the snapshot's transactions).
    [[nodiscard]] size_t events_at_snapshot_end() const { return events_at_snapshot_end_.load(); }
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
    void Start(remote::AtlasMirror* mirror, remote::StreamOptions options) {
        remote::EventHandlers handlers;
        handlers.on_snapshot_begin = [this](uint64_t position) {
            begin_position_.store(position);
            snapshot_begins_.fetch_add(1);
        };
        handlers.on_snapshot_end = [this](uint64_t position) {
            end_position_.store(position);
            events_at_snapshot_end_.store(event_count_.load());
            snapshot_ends_.fetch_add(1);
        };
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
        if (mirror != nullptr) handlers = mirror->MakeHandlers(std::move(handlers));
        client_.Subscribe(std::move(handlers), std::move(options));
    }

    moodycamel::ConcurrentQueue<events::EventPtr> queue_;
    std::vector<events::EventPtr> collected_;
    remote::ServerHello hello_;
    remote::StreamStatus status_;
    std::atomic<int> hello_count_{0};
    std::atomic<size_t> event_count_{0};
    std::atomic<int> snapshot_begins_{0};
    std::atomic<int> snapshot_ends_{0};
    std::atomic<uint64_t> begin_position_{0};
    std::atomic<uint64_t> end_position_{0};
    std::atomic<size_t> events_at_snapshot_end_{0};
    std::atomic<bool> closed_{false};
    remote::ObserverClient client_;
};

// Reads the wire messages of one stream over the loopback port, to look at
// fields the client API does not show (the stream position of an event).
class RawStream {
public:
    // `options` is sent as given (also a hand-made message with invalid values).
    explicit RawStream(int port, uint32_t schema_version = 1,
                       v1::StreamOptions options = v1::StreamOptions())
        : stub_(v1::SlamObserver::NewStub(
              grpc::CreateChannel("127.0.0.1:" + std::to_string(port),
                                  grpc::InsecureChannelCredentials()))) {
        reader_ = std::thread([this, schema_version, options = std::move(options)] {
            v1::SubscribeRequest request;
            request.set_schema_version(schema_version);
            *request.mutable_options() = options;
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
                // Every message, in order, for the tests that look at the
                // snapshot markers.
                messages_.enqueue(message);
                message_count_.fetch_add(1);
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
    bool WaitForMessages(size_t count) {
        return WaitUntil([this, count] { return message_count_.load() >= count; });
    }

    // Every message received so far (Hello, snapshot markers, events), in order.
    std::vector<v1::ServerMessage> Messages() {
        v1::ServerMessage message;
        while (messages_.try_dequeue(message)) collected_messages_.push_back(message);
        return collected_messages_;
    }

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
    moodycamel::ConcurrentQueue<v1::ServerMessage> messages_;
    std::vector<v1::ServerMessage> collected_messages_;
    std::atomic<size_t> message_count_{0};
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

// A client started before its server waits for it with wait_for_ready (the
// example monitor's --wait), and does not fail with UNAVAILABLE.
TEST(ObserverServerTest, WaitForReadyClientConnectsWhenServerStarts) {
    int port = 0;
    {
        // A free loopback port: bind one, read it back, release it.
        remote::ObserverServer probe;
        probe.Start();
        port = probe.port();
        ASSERT_GT(port, 0);
    }
    remote::ObserverClientOptions options;
    options.target = "127.0.0.1:" + std::to_string(port);
    options.wait_for_ready = true;
    CollectingClient client(options);
    std::this_thread::sleep_for(milliseconds(300));  // the server is not up yet
    EXPECT_FALSE(client.closed());
    EXPECT_EQ(client.hello_count(), 0);

    remote::ObserverServerOptions server_options;
    server_options.address = "127.0.0.1:" + std::to_string(port);
    remote::ObserverServer server(server_options);
    server.Start();
    ASSERT_TRUE(client.WaitForHello());
    EXPECT_FALSE(client.closed());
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

// A client that connects after the observer processed three transactions gets
// the map as a snapshot (SnapshotBegin(3), synthetic MapTransactions,
// SnapshotEnd(3)) and then exactly the events 4 and 5; the Atlas it rebuilds is
// equal to the source's, reference distances included (D-03, D-04, D-06, D-18).
TEST(ObserverServerTest, LateClientRebuildsEqualAtlas) {
    remote::ObserverServer server;
    server.Start();
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    remote_test::TransactionScript script;
    const auto publish = [&](remote_test::TransactionScript::TxPtr transaction) {
        source.Notify(std::move(transaction));
    };

    // An early client tells when the observer has processed the first events:
    // it gets them only after the observer applied them to its own Atlas.
    remote::AtlasMirror early_mirror;
    CollectingClient early(server, &early_mirror);
    ASSERT_TRUE(early.WaitForHello());

    publish(script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/20));
    publish(script.UpdatePoints(1, {2, 5, 11}));
    // Point 3's reference observation goes: its reference moves to Frame 1 and
    // the transaction carries the distance to it.
    publish(script.RemoveObservation(1, map::FrameId{0}, 3));
    ASSERT_TRUE(early.WaitForEvents(3));

    remote::AtlasMirror late_mirror;
    CollectingClient late(server, &late_mirror);
    RawStream raw(server.port());
    ASSERT_TRUE(late.WaitForHello());
    ASSERT_TRUE(raw.WaitForHello());
    ASSERT_TRUE(WaitUntil([&] { return late.snapshot_ends() == 1; }));
    const size_t snapshot_transactions = late.events_at_snapshot_end();
    EXPECT_GT(snapshot_transactions, 0u);

    publish(script.AddKeyframe(1));
    publish(script.RemovePoints(1, {4, 7}));
    ASSERT_TRUE(late.WaitForEvents(snapshot_transactions + 2));
    ASSERT_TRUE(early.WaitForEvents(5));
    ASSERT_TRUE(raw.WaitForMessages(snapshot_transactions + 5));
    late.Stop();
    early.Stop();

    // The client's view: one snapshot at position 3, then the two live events.
    EXPECT_EQ(late.snapshot_begins(), 1);
    EXPECT_EQ(late.snapshot_ends(), 1);
    EXPECT_EQ(late.begin_position(), 3u);
    EXPECT_EQ(late.end_position(), 3u);
    const std::vector<events::EventPtr> received = late.Events();
    ASSERT_EQ(received.size(), snapshot_transactions + 2);
    for (size_t i = 0; i < snapshot_transactions; ++i) {
        EXPECT_EQ(received[i]->type, events::EventType::MapTransaction);
    }
    remote_test::ExpectEventEqual(*received[snapshot_transactions], *script.history()[3]);
    remote_test::ExpectEventEqual(*received[snapshot_transactions + 1], *script.history()[4]);
    EXPECT_TRUE(late_mirror.in_sync());
    EXPECT_EQ(late_mirror.stream_position(), 5u);
    remote_test::ExpectAtlasEqual(late_mirror.atlas(), script.reference());

    // The client that was there from the start holds the same Atlas.
    EXPECT_TRUE(early_mirror.in_sync());
    EXPECT_EQ(early_mirror.stream_position(), 5u);
    remote_test::ExpectAtlasEqual(early_mirror.atlas(), script.reference());

    // The wire: Hello, SnapshotBegin(3), the transactions at position 3,
    // SnapshotEnd(3), then the events at positions 4 and 5.
    const std::vector<v1::ServerMessage> messages = raw.Messages();
    ASSERT_EQ(messages.size(), snapshot_transactions + 5);
    EXPECT_TRUE(messages[0].has_hello());
    ASSERT_TRUE(messages[1].has_snapshot_begin());
    EXPECT_EQ(messages[1].snapshot_begin().stream_position(), 3u);
    EXPECT_EQ(messages[1].snapshot_begin().num_maps(), 1u);
    for (size_t i = 0; i < snapshot_transactions; ++i) {
        ASSERT_TRUE(messages[2 + i].has_event()) << i;
        EXPECT_EQ(messages[2 + i].event().stream_position(), 3u) << i;
    }
    const v1::ServerMessage& end = messages[2 + snapshot_transactions];
    ASSERT_TRUE(end.has_snapshot_end());
    EXPECT_EQ(end.snapshot_end().stream_position(), 3u);
    EXPECT_EQ(end.snapshot_end().num_transactions(), snapshot_transactions);
    ASSERT_TRUE(messages[3 + snapshot_transactions].has_event());
    EXPECT_EQ(messages[3 + snapshot_transactions].event().stream_position(), 4u);
    ASSERT_TRUE(messages[4 + snapshot_transactions].has_event());
    EXPECT_EQ(messages[4 + snapshot_transactions].event().stream_position(), 5u);
}

namespace {

std::vector<events::EventType> TypesOfEvents(const std::vector<events::EventPtr>& events) {
    std::vector<events::EventType> types;
    for (const events::EventPtr& event : events) types.push_back(event->type);
    return types;
}

}  // namespace

// A tracking-only client gets Hello and then live events of its group from the
// moment it connects: no snapshot, no copy of the replica. A default client
// connecting at the same time gets the snapshot, then everything (D-07, D-08a).
TEST(ObserverServerTest, TrackingOnlyClientGetsNoSnapshot) {
    remote::ObserverServer server;
    server.Start();
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    remote_test::TransactionScript script;

    // An early client tells when the observer applied the first two events.
    CollectingClient early(server);
    ASSERT_TRUE(early.WaitForHello());
    source.Notify(script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/12));
    source.Notify(script.UpdatePoints(1, {1, 4}));
    ASSERT_TRUE(early.WaitForEvents(2));

    remote::StreamOptions tracking_only;
    tracking_only.groups = {remote::SourceGroup::Tracking};
    CollectingClient tracking(server, nullptr, tracking_only);
    CollectingClient everything(server);
    ASSERT_TRUE(tracking.WaitForHello());
    ASSERT_TRUE(everything.WaitForHello());
    ASSERT_TRUE(WaitUntil([&] { return everything.snapshot_ends() == 1; }));
    const size_t snapshot_transactions = everything.events_at_snapshot_end();
    EXPECT_GT(snapshot_transactions, 0u);

    source.Notify(script.AddKeyframe(1));
    source.Notify(remote_test::MakeTestFrameTracked());
    source.Notify(remote_test::MakeTestLoopDetected());
    source.Notify(remote_test::MakeTestTrackingLost());

    ASSERT_TRUE(tracking.WaitForEvents(2));
    ASSERT_TRUE(everything.WaitForEvents(snapshot_transactions + 4));
    EXPECT_EQ(tracking.event_count(), 2u);
    tracking.Stop();
    everything.Stop();

    EXPECT_EQ(TypesOfEvents(tracking.Events()),
              (std::vector<events::EventType>{events::EventType::FrameTracked,
                                              events::EventType::TrackingLost}));
    EXPECT_EQ(tracking.snapshot_begins(), 0);
    EXPECT_EQ(tracking.snapshot_ends(), 0);
    const std::vector<events::EventPtr> all = everything.Events();
    ASSERT_EQ(all.size(), snapshot_transactions + 4);
    EXPECT_EQ(all[snapshot_transactions + 1]->type, events::EventType::FrameTracked);
    EXPECT_EQ(all[snapshot_transactions + 2]->type, events::EventType::LoopDetected);
    EXPECT_EQ(all[snapshot_transactions + 3]->type, events::EventType::TrackingLost);
    EXPECT_EQ(everything.begin_position(), 2u);

    // What each client was told it gets.
    EXPECT_EQ(tracking.hello().effective_options.types,
              (std::vector<events::EventType>{events::EventType::FrameTracked,
                                              events::EventType::InitializationMeasurement,
                                              events::EventType::RelocalizedInMap,
                                              events::EventType::TrackingLost}));
    EXPECT_TRUE(tracking.hello().effective_options.groups.empty());
    EXPECT_EQ(everything.hello().effective_options.types.size(), 9u);
}

namespace {

v1::StreamOptions WireOptions(std::initializer_list<int> kinds, std::initializer_list<int> groups) {
    v1::StreamOptions options;
    for (const int kind : kinds) options.add_kinds(static_cast<v1::EventKind>(kind));
    for (const int group : groups) options.add_groups(static_cast<v1::SourceGroup>(group));
    return options;
}

std::string TargetOf(const remote::ObserverServer& server) {
    return "127.0.0.1:" + std::to_string(server.port());
}

}  // namespace

// Unknown and unspecified kinds and groups are refused before a session exists;
// the refused streams free their client slot (T-03.2-16).
TEST(ObserverServerTest, InvalidOptionsAreRefused) {
    remote::ObserverServerOptions server_options;
    server_options.max_clients = 1;
    remote::ObserverServer server(server_options);
    server.Start();

    const std::vector<v1::StreamOptions> invalid = {
        WireOptions({0}, {}),          // EVENT_KIND_UNSPECIFIED
        WireOptions({99}, {}),         // unknown kind
        WireOptions({1, 99}, {1}),     // one good kind does not excuse a bad one
        WireOptions({}, {0}),          // SOURCE_GROUP_UNSPECIFIED
        WireOptions({}, {77}),         // unknown group
    };
    for (size_t i = 0; i < invalid.size(); ++i) {
        SCOPED_TRACE("invalid options " + std::to_string(i));
        RawStream stream(server.port(), 1, invalid[i]);
        ASSERT_TRUE(stream.WaitForClosed());
        EXPECT_EQ(stream.status().error_code(), grpc::StatusCode::INVALID_ARGUMENT);
        EXPECT_NE(stream.status().error_message().find("stream options"), std::string::npos)
            << stream.status().error_message();
        EXPECT_EQ(stream.Messages().size(), 0u);
    }

    // The only client slot is free again: a valid client connects at once.
    CollectingClient client(server);
    ASSERT_TRUE(client.WaitForHello());
    EXPECT_FALSE(client.closed());
}

// Hello returns what the stream carries: groups expanded, sorted by wire number,
// no duplicates, omit_snapshot cleared when MapTransaction is not selected.
TEST(ObserverServerTest, HelloEchoesEffectiveOptions) {
    remote::ObserverServer server;
    server.Start();

    remote::StreamOptions requested;
    requested.groups = {remote::SourceGroup::LoopClosing};
    requested.types = {events::EventType::TrackingLost, events::EventType::TrackingLost};
    requested.omit_snapshot = true;
    requested.omit_bow = true;
    CollectingClient client(server, nullptr, requested);
    ASSERT_TRUE(client.WaitForHello());
    const remote::StreamOptions& effective = client.hello().effective_options;
    EXPECT_EQ(effective.types,
              (std::vector<events::EventType>{events::EventType::LoopDetected,
                                              events::EventType::LoopRejected,
                                              events::EventType::LoopCandidates,
                                              events::EventType::TrackingLost}));
    EXPECT_TRUE(effective.groups.empty());
    EXPECT_FALSE(effective.omit_snapshot);
    EXPECT_TRUE(effective.omit_bow);  // flags are echoed as they were asked

    // On the wire: kinds by number (2, 6, 7, 9), no groups.
    RawStream raw(server.port(), 1, WireOptions({9, 9}, {3}));
    ASSERT_TRUE(raw.WaitForHello());
    const v1::StreamOptions& wire = raw.hello().effective_options();
    EXPECT_EQ(std::vector<int>(wire.kinds().begin(), wire.kinds().end()),
              (std::vector<int>{2, 6, 7, 9}));
    EXPECT_EQ(wire.groups_size(), 0);

    // MapTransaction selected: omit_snapshot stays as asked; nothing asked: all nine.
    remote::StreamOptions live_only;
    live_only.groups = {remote::SourceGroup::Mapping};
    live_only.omit_snapshot = true;
    CollectingClient live(server, nullptr, live_only);
    CollectingClient plain(server);
    ASSERT_TRUE(live.WaitForHello());
    ASSERT_TRUE(plain.WaitForHello());
    EXPECT_TRUE(live.hello().effective_options.omit_snapshot);
    EXPECT_EQ(live.hello().effective_options.types,
              (std::vector<events::EventType>{events::EventType::MapTransaction}));
    EXPECT_EQ(plain.hello().effective_options.types.size(), 9u);
}

// A filtered stream keeps the producers' order; its positions strictly increase,
// with gaps where the events it did not select were.
TEST(ObserverServerTest, FilteredStreamKeepsOrder) {
    remote::ObserverServer server;
    server.Start();
    RawStream raw(server.port(), 1,
                  WireOptions({9 /*TrackingLost*/, 6 /*LoopRejected*/}, {}));
    ASSERT_TRUE(raw.WaitForHello());

    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    constexpr int kPublished = 40;
    std::vector<int> selected;
    for (int i = 0; i < kPublished; ++i) {
        switch (i % 4) {
            case 0: {
                auto lost = remote_test::MakeTestTrackingLost();
                lost->timestamp = i;
                source.Notify(std::move(lost));
                selected.push_back(i);
                break;
            }
            case 1: {
                auto rejected = remote_test::MakeTestLoopRejected(
                    events::LoopKind::Loop, events::LoopRejectionReason::OutlierShare);
                rejected->query_timestamp = i;
                source.Notify(std::move(rejected));
                selected.push_back(i);
                break;
            }
            case 2:
                source.Notify(remote_test::MakeTestFrameTracked());
                break;
            default:
                source.Notify(remote_test::MakeTestLoopDetected());
                break;
        }
    }
    ASSERT_TRUE(raw.WaitForEvents(selected.size()));
    const std::vector<v1::Event> wire = raw.Events();
    ASSERT_EQ(wire.size(), selected.size());
    uint64_t previous = 0;
    for (size_t i = 0; i < wire.size(); ++i) {
        SCOPED_TRACE("event " + std::to_string(i));
        const double stamp = wire[i].has_tracking_lost() ? wire[i].tracking_lost().timestamp()
                                                         : wire[i].loop_rejected().query_timestamp();
        EXPECT_EQ(stamp, selected[i]);
        EXPECT_GT(wire[i].stream_position(), previous);
        // Event number `selected[i]` of the whole stream is at position + 1.
        EXPECT_EQ(wire[i].stream_position(), static_cast<uint64_t>(selected[i]) + 1);
        previous = wire[i].stream_position();
    }
    // Events 0, 1, 4, 5 of the stream: positions 1, 2, 5, 6, a gap of two between.
    EXPECT_EQ(wire[2].stream_position() - wire[1].stream_position(), 3u);
}

// Four clients with four different options at once over loopback TCP (GRPC-04):
// each gets exactly its selection and payload shape.
TEST(ObserverServerTest, ClientsWithDifferentOptionsAtOnce) {
    remote::ObserverServer server;
    server.Start();
    remote::ObserverClientOptions target;
    target.target = TargetOf(server);

    remote::AtlasMirror mirror;
    remote::StreamOptions tracking;
    tracking.groups = {remote::SourceGroup::Tracking};
    remote::StreamOptions global_ba;
    global_ba.types = {events::EventType::GlobalBAFinished};
    CollectingClient mirrored(target, remote::StreamOptions::Everything(), &mirror);
    CollectingClient light(target, remote::StreamOptions::MapAndPoses());
    CollectingClient trackers(target, tracking);
    CollectingClient optimizers(target, global_ba);
    ASSERT_TRUE(mirrored.WaitForHello());
    ASSERT_TRUE(light.WaitForHello());
    ASSERT_TRUE(trackers.WaitForHello());
    ASSERT_TRUE(optimizers.WaitForHello());

    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    remote_test::TransactionScript script;
    std::vector<events::EventPtr> published;
    const auto publish = [&](auto event) {
        published.push_back(event);
        source.Notify(std::move(event));
    };
    for (int i = 0; i < 60; ++i) {
        switch (i % 9) {
            case 0:
                publish(i == 0 ? script.NewMap(1, 2, 12)
                               : (i % 2 == 0 ? script.AddKeyframe(1)
                                             : script.UpdatePoints(1, {1, 2})));
                break;
            case 1: publish(remote_test::MakeTestFrameTracked()); break;
            case 2: publish(remote_test::MakeTestTrackingLost()); break;
            case 3: publish(remote_test::MakeTestLoopDetected()); break;
            case 4: publish(remote_test::MakeTestGlobalBA()); break;
            case 5:
                publish(remote_test::MakeTestLoopRejected(events::LoopKind::Merge,
                                                          events::LoopRejectionReason::DryRun));
                break;
            case 6: publish(remote_test::MakeTestLoopCandidates(events::LoopGate::Ransac)); break;
            case 7: publish(remote_test::MakeTestRelocalizedInMap()); break;
            default: publish(remote_test::MakeTestInitialization(i % 2 == 0)); break;
        }
    }
    ASSERT_EQ(published.size(), 60u);

    const auto selected = [&](const remote::StreamOptions& options) {
        std::vector<events::EventPtr> events;
        for (const events::EventPtr& event : published) {
            if (options.Selects(event->type)) events.push_back(event);
        }
        return events;
    };
    const std::vector<events::EventPtr> for_mirror = selected(remote::StreamOptions::Everything());
    const std::vector<events::EventPtr> for_light = selected(remote::StreamOptions::MapAndPoses());
    const std::vector<events::EventPtr> for_trackers = selected(tracking);
    const std::vector<events::EventPtr> for_optimizers = selected(global_ba);
    ASSERT_EQ(for_mirror.size(), 60u);
    ASSERT_GT(for_optimizers.size(), 0u);

    ASSERT_TRUE(mirrored.WaitForEvents(for_mirror.size()));
    ASSERT_TRUE(light.WaitForEvents(for_light.size()));
    ASSERT_TRUE(trackers.WaitForEvents(for_trackers.size()));
    ASSERT_TRUE(optimizers.WaitForEvents(for_optimizers.size()));
    mirrored.Stop();
    light.Stop();
    trackers.Stop();
    optimizers.Stop();

    // Full client: everything, equal; its Atlas equals the source's.
    const std::vector<events::EventPtr> got_mirror = mirrored.Events();
    ASSERT_EQ(got_mirror.size(), for_mirror.size());
    for (size_t i = 0; i < got_mirror.size(); ++i) {
        SCOPED_TRACE("full client event " + std::to_string(i));
        ASSERT_EQ(got_mirror[i]->type, for_mirror[i]->type);
        remote_test::ExpectEventEqual(*got_mirror[i], *for_mirror[i]);
    }
    EXPECT_TRUE(mirror.in_sync());
    remote_test::ExpectAtlasEqual(mirror.atlas(), script.reference());

    // Tracking group: its four types, full payload, no snapshot.
    EXPECT_EQ(trackers.snapshot_begins(), 0);
    const std::vector<events::EventPtr> got_trackers = trackers.Events();
    ASSERT_EQ(got_trackers.size(), for_trackers.size());
    for (size_t i = 0; i < got_trackers.size(); ++i) {
        SCOPED_TRACE("tracking event " + std::to_string(i));
        ASSERT_EQ(got_trackers[i]->type, for_trackers[i]->type);
        EXPECT_NE(got_trackers[i]->type, events::EventType::MapTransaction);
        remote_test::ExpectEventEqual(*got_trackers[i], *for_trackers[i]);
    }

    // GlobalBAFinished only.
    EXPECT_EQ(optimizers.snapshot_begins(), 0);
    const std::vector<events::EventPtr> got_optimizers = optimizers.Events();
    ASSERT_EQ(got_optimizers.size(), for_optimizers.size());
    for (size_t i = 0; i < got_optimizers.size(); ++i) {
        ASSERT_EQ(got_optimizers[i]->type, events::EventType::GlobalBAFinished);
        remote_test::ExpectEventEqual(*got_optimizers[i], *for_optimizers[i]);
    }

    // Map and poses: Mapping and Tracking types in publish order, every image a
    // stub, and the map's Frames, poses and timestamps intact.
    EXPECT_EQ(light.snapshot_begins(), 1);
    const std::vector<events::EventPtr> got_light = light.Events();
    ASSERT_EQ(got_light.size(), for_light.size());
    for (size_t i = 0; i < got_light.size(); ++i) {
        SCOPED_TRACE("light event " + std::to_string(i));
        ASSERT_EQ(got_light[i]->type, for_light[i]->type);
        switch (got_light[i]->type) {
            case events::EventType::MapTransaction: {
                const auto& got = static_cast<const remote_test::TestTransaction&>(*got_light[i]);
                const auto& sent = static_cast<const remote_test::TestTransaction&>(*for_light[i]);
                ASSERT_EQ(got.added_frames.size(), sent.added_frames.size());
                for (size_t f = 0; f < got.added_frames.size(); ++f) {
                    ASSERT_TRUE(got.added_frames[f].measurement);
                    const auto& mono = std::get<remote_test::TestMono>(*got.added_frames[f].measurement);
                    EXPECT_EQ(mono.points().cols(), 0);
                    EXPECT_EQ(got.added_frames[f].id, sent.added_frames[f].id);
                    remote_test::ExpectRigidEqual(got.added_frames[f].T_cw, sent.added_frames[f].T_cw);
                    remote_test::ExpectBitEqual(
                        mono.timestamp(),
                        std::visit([](const auto& m) { return m.timestamp(); },
                                   *sent.added_frames[f].measurement),
                        "frame timestamp");
                }
                EXPECT_EQ(got.updated_ids, sent.updated_ids);
                break;
            }
            case events::EventType::FrameTracked: {
                const auto& got = static_cast<const remote_test::TestFrameTracked&>(*got_light[i]);
                const auto& sent = static_cast<const remote_test::TestFrameTracked&>(*for_light[i]);
                ASSERT_TRUE(got.measurement);
                EXPECT_EQ(std::get<remote_test::TestBino>(*got.measurement).left().points().cols(), 0);
                remote_test::ExpectRigidEqual(got.pose, sent.pose);
                remote_test::ExpectBitEqual(got.timestamp, sent.timestamp, "timestamp");
                break;
            }
            case events::EventType::InitializationMeasurement: {
                const auto& got = static_cast<const remote_test::TestInitialization&>(*got_light[i]);
                const auto& sent = static_cast<const remote_test::TestInitialization&>(*for_light[i]);
                EXPECT_EQ(got.measurement.index(), sent.measurement.index());
                break;
            }
            default:
                remote_test::ExpectEventEqual(*got_light[i], *for_light[i]);
                break;
        }
    }
}

namespace {

// A client whose handler can be held: while the gate is closed, on_event waits
// after the mirror applied the event, so the reader thread stops reading and
// gRPC flow control slows the server's writer for this client only. The
// destructor opens the gate, so a failed assertion leaves no thread stuck.
class StallingClient {
public:
    StallingClient(remote::ObserverClientOptions options, remote::AtlasMirror& mirror,
                   remote::StreamOptions stream_options = remote::StreamOptions::Everything())
        : client_(std::move(options)) {
        remote::EventHandlers handlers;
        handlers.on_snapshot_begin = [this](uint64_t) { begins_.fetch_add(1); };
        handlers.on_snapshot_end = [this](uint64_t) { ends_.fetch_add(1); };
        handlers.on_hello = [this](const remote::ServerHello&) { hello_.store(true); };
        handlers.on_gap = [this](uint64_t dropped, uint64_t position) {
            gaps_.fetch_add(1);
            gap_dropped_.fetch_add(dropped);
            gap_position_.store(position);
        };
        handlers.on_event = [this](events::EventPtr) {
            events_.fetch_add(1);
            if (!open_.load()) {
                blocked_.store(true);
                open_.wait(false);
                blocked_.store(false);
            }
        };
        handlers.on_closed = [this](const remote::StreamStatus&) { closed_.store(true); };
        client_.Subscribe(mirror.MakeHandlers(std::move(handlers)), std::move(stream_options));
    }
    ~StallingClient() {
        Open();
        client_.Stop();
    }

    void Close() { open_.store(false); }
    void Open() {
        open_.store(true);
        open_.notify_all();
    }
    bool WaitForHello() { return WaitUntil([this] { return hello_.load(); }); }
    bool WaitUntilBlocked() { return WaitUntil([this] { return blocked_.load(); }); }
    bool WaitForClosed() { return WaitUntil([this] { return closed_.load(); }); }
    [[nodiscard]] int begins() const { return begins_.load(); }
    [[nodiscard]] int ends() const { return ends_.load(); }
    [[nodiscard]] int gaps() const { return gaps_.load(); }
    [[nodiscard]] uint64_t gap_dropped() const { return gap_dropped_.load(); }
    [[nodiscard]] uint64_t gap_position() const { return gap_position_.load(); }
    [[nodiscard]] size_t events() const { return events_.load(); }

private:
    std::atomic<bool> open_{true};
    std::atomic<bool> blocked_{false};
    std::atomic<bool> hello_{false};
    std::atomic<bool> closed_{false};
    std::atomic<int> begins_{0};
    std::atomic<int> ends_{0};
    std::atomic<int> gaps_{0};
    std::atomic<uint64_t> gap_dropped_{0};
    std::atomic<uint64_t> gap_position_{0};
    std::atomic<size_t> events_{0};
    remote::ObserverClient client_;
};

// Everything, but no snapshot on connect: a slow client with these options gets
// a Gap, not a resync.
remote::StreamOptions OmitSnapshotOptions() {
    remote::StreamOptions options;
    options.omit_snapshot = true;
    return options;
}

// A MapTransaction of about 20 KiB: new positions, normals, descriptors and
// reference distances for 300 of the map's points, starting at `first`.
remote_test::TransactionScript::TxPtr BigUpdate(remote_test::TransactionScript& script,
                                                uint32_t first) {
    std::vector<uint32_t> points;
    for (uint32_t i = 0; i < 300; ++i) points.push_back(first + i);
    return script.UpdatePoints(1, points);
}

}  // namespace

// A client that stops reading overflows its byte bound. It is not dropped: its
// queue is discarded and, once its handler is free again, it gets a new
// snapshot (a second SnapshotBegin), continues live, and ends with an Atlas
// equal to the source's (D-05, GRPC-03). The server never waited for it.
TEST(ObserverServerTest, SlowClientResyncsOverGrpc) {
    remote::ObserverServerOptions server_options;
    server_options.max_pending_bytes = 256 << 10;
    remote::ObserverServer server(server_options);
    server.Start();
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    remote_test::TransactionScript script(/*seed=*/3, /*features_per_keyframe=*/2000);
    size_t published = 0;
    const auto publish = [&](remote_test::TransactionScript::TxPtr transaction) {
        source.Notify(std::move(transaction));
        ++published;
    };

    remote::ObserverClientOptions target;
    target.target = TargetOf(server);
    remote::AtlasMirror mirror;
    StallingClient client(target, mirror);
    ASSERT_TRUE(client.WaitForHello());
    ASSERT_TRUE(WaitUntil([&] { return client.ends() == 1; }));

    // The first live event stops the client's reader.
    client.Close();
    publish(script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/1000));
    ASSERT_TRUE(client.WaitUntilBlocked());

    // Transactions pile up behind it. gRPC flow control and the kernel buffers
    // absorb some megabytes before the server's writer blocks, so keep
    // publishing (bounded) until the server counts the overflow.
    for (size_t i = 0; i < 200; ++i) publish(BigUpdate(script, static_cast<uint32_t>(i % 600)));
    while (server.stats().dropped_messages == 0 && published < 4000) {
        for (size_t i = 0; i < 100; ++i) publish(BigUpdate(script, static_cast<uint32_t>(i % 600)));
        ASSERT_TRUE(WaitUntil([&] { return server.stats().stream_position == published; }));
    }
    ASSERT_TRUE(WaitUntil([&] { return server.stats().stream_position == published; }));
    ASSERT_GT(server.stats().dropped_messages, 0u) << "no overflow after " << published;

    // The client reads again, and 5 more events follow.
    client.Open();
    for (size_t i = 0; i < 5; ++i) publish(BigUpdate(script, static_cast<uint32_t>(i * 7)));
    ASSERT_TRUE(WaitUntil([&] {
        return mirror.in_sync() && mirror.stream_position() == published;
    })) << "mirror position " << mirror.stream_position() << " of " << published;

    EXPECT_GE(client.begins(), 2);
    EXPECT_EQ(client.begins(), client.ends());
    EXPECT_EQ(client.gaps(), 0);
    EXPECT_GE(server.stats().resyncs, 1u);
    remote_test::ExpectAtlasEqual(mirror.atlas(), script.reference());
}

namespace {

size_t CountContaining(const std::vector<std::string>& lines, const std::string& text) {
    size_t count = 0;
    for (const std::string& line : lines) count += line.find(text) != std::string::npos ? 1 : 0;
    return count;
}

}  // namespace

// Overflows are counted and logged: a stalled client with snapshots is resynced,
// a stalled client without them gets a Gap, stats() tells how often, and each
// overflow leaves one warning that names the client and the bound (T-03.2-24).
TEST(ObserverServerTest, StatsCountResyncsAndGaps) {
    LogCapture capture;
    remote::ObserverServerOptions server_options;
    server_options.max_pending_bytes = 256 << 10;
    remote::ObserverServer server(server_options);
    server.Start();
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    remote_test::TransactionScript script(/*seed=*/3, /*features_per_keyframe=*/2000);
    size_t published = 0;
    const auto publish = [&](remote_test::TransactionScript::TxPtr transaction) {
        source.Notify(std::move(transaction));
        ++published;
    };

    remote::ObserverClientOptions target;
    target.target = TargetOf(server);
    remote::AtlasMirror mirror;
    remote::AtlasMirror unused;
    StallingClient mapping(target, mirror);
    StallingClient tracking(target, unused, OmitSnapshotOptions());
    ASSERT_TRUE(mapping.WaitForHello());
    ASSERT_TRUE(tracking.WaitForHello());
    ASSERT_TRUE(WaitUntil([&] { return mapping.ends() == 1; }));
    EXPECT_TRUE(WaitUntil([&] { return server.stats().clients == 2; }));

    mapping.Close();
    tracking.Close();
    publish(script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/1000));
    ASSERT_TRUE(mapping.WaitUntilBlocked());
    ASSERT_TRUE(tracking.WaitUntilBlocked());

    // Both clients are held; publish (bounded) until each has overflowed once.
    const auto both_overflowed = [&] {
        const std::vector<std::string> warnings = capture.Warnings();
        return CountContaining(warnings, "fresh snapshot") >= 1 &&
               CountContaining(warnings, "Gap") >= 1;
    };
    while (!both_overflowed() && published < 4000) {
        for (size_t i = 0; i < 100; ++i) publish(BigUpdate(script, static_cast<uint32_t>(i % 600)));
        ASSERT_TRUE(WaitUntil([&] { return server.stats().stream_position == published; }));
    }
    ASSERT_TRUE(WaitUntil(both_overflowed)) << "no overflow of both clients after " << published;

    mapping.Open();
    tracking.Open();
    ASSERT_TRUE(WaitUntil([&] {
        return mirror.in_sync() && mirror.stream_position() == published && tracking.gaps() >= 1;
    }));

    const remote::ObserverStats stats = server.stats();
    EXPECT_EQ(stats.clients, 2u);
    EXPECT_EQ(stats.stream_position, published);
    EXPECT_GE(stats.resyncs, 1u);
    EXPECT_GE(stats.gaps, 1u);
    EXPECT_GT(stats.dropped_messages, 0u);

    // One warning per overflow: every resync and every Gap has its own, each
    // naming the client's id and the bound.
    const std::vector<std::string> warnings = capture.Warnings();
    EXPECT_EQ(CountContaining(warnings, "fresh snapshot"), stats.resyncs);
    EXPECT_EQ(CountContaining(warnings, "sent Gap"), stats.gaps);
    EXPECT_EQ(CountContaining(warnings, "max_pending_bytes 262144"), warnings.size());
    EXPECT_GE(CountContaining(warnings, "client 1 "), 1u);
    EXPECT_GE(CountContaining(warnings, "client 2 "), 1u);
    EXPECT_EQ(CountContaining(warnings, "ObserverServer: client "), warnings.size());
    remote_test::ExpectAtlasEqual(mirror.atlas(), script.reference());
}

// Stop() does not wait for a client that cannot be written to: its handlers are
// held in Write by flow control (one of them with the session already waiting
// for its resync), and the server still stops within a few seconds (T-03.2-23).
TEST(ObserverServerTest, StopWithStalledClientsCompletes) {
    remote::ObserverServerOptions server_options;
    server_options.max_pending_bytes = 256 << 10;
    remote::ObserverServer server(server_options);
    server.Start();
    events::Observable source;
    const events::Subscription subscription = source.ConnectAsync(server.inbox());
    remote_test::TransactionScript script(/*seed=*/3, /*features_per_keyframe=*/2000);
    size_t published = 0;
    const auto publish = [&](remote_test::TransactionScript::TxPtr transaction) {
        source.Notify(std::move(transaction));
        ++published;
    };

    remote::ObserverClientOptions target;
    target.target = TargetOf(server);
    remote::AtlasMirror first_mirror;
    remote::AtlasMirror second_mirror;
    StallingClient first(target, first_mirror);
    StallingClient second(target, second_mirror);
    ASSERT_TRUE(WaitUntil([&] { return first.ends() == 1 && second.ends() == 1; }));

    first.Close();
    second.Close();
    publish(script.NewMap(1, /*num_keyframes=*/2, /*num_points=*/1000));
    ASSERT_TRUE(first.WaitUntilBlocked());
    ASSERT_TRUE(second.WaitUntilBlocked());
    // Enough that the server's writers block on flow control and the queues
    // overflow: both sessions then wait for a resync their handlers cannot ask for.
    while (server.stats().dropped_messages == 0 && published < 4000) {
        for (size_t i = 0; i < 100; ++i) publish(BigUpdate(script, static_cast<uint32_t>(i % 600)));
        ASSERT_TRUE(WaitUntil([&] { return server.stats().stream_position == published; }));
    }
    ASSERT_GT(server.stats().dropped_messages, 0u);

    const auto begin = std::chrono::steady_clock::now();
    server.Stop();
    EXPECT_LT(std::chrono::steady_clock::now() - begin, std::chrono::seconds(3));

    // The clients' readers are held in their own handlers; once released they
    // see the end of the stream.
    first.Open();
    second.Open();
    EXPECT_TRUE(first.WaitForClosed());
    EXPECT_TRUE(second.WaitForClosed());
}
