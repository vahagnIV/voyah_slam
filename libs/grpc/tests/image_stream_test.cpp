// ImageStreamTest: camera images from PublishImage to an image client over the
// SubscribeImages stream (D-13 to D-24). Most tests use the in-process channel
// (no sockets); the own-connection test uses loopback TCP.

#include <gtest/gtest.h>

#include <concurrentqueue.h>
#include <grpcpp/grpcpp.h>

#include <atomic>
#include <bit>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>
#include <spdlog/sinks/ringbuffer_sink.h>
#include <voyahslam/images/image.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/image_types.h>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/remote/v1/slam_observer.grpc.pb.h>

#include "image_codec.h"
#include "image_downscale.h"
#include "image_hub.h"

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

// A gradient gray image of width x height in a larger buffer: the returned view
// starts at (x0, y0), so its Stride() is wider than its Width().
images::Image<uint8_t, 1> GradientView(images::Image<uint8_t, 1>& buffer, unsigned x0, unsigned y0,
                                       unsigned width, unsigned height) {
    for (unsigned y = 0; y < buffer.Height(); ++y) {
        for (unsigned x = 0; x < buffer.Width(); ++x) {
            buffer.Set(y, x, 0, static_cast<uint8_t>((x * 3 + y * 7) & 0xFF));
        }
    }
    return images::Image<uint8_t, 1>(buffer, x0, y0, width, height);
}

template <int C>
bool SamePixels(const images::Image<uint8_t, C>& a, const images::Image<uint8_t, C>& b) {
    if (a.Width() != b.Width() || a.Height() != b.Height()) return false;
    for (unsigned y = 0; y < a.Height(); ++y) {
        for (unsigned x = 0; x < a.Width(); ++x) {
            for (int c = 0; c < C; ++c) {
                if (a.At(y, x, c) != b.At(y, x, c)) return false;
            }
        }
    }
    return true;
}

// An image client that collects what its handler delivers. The client is the
// last member, so its reader thread ends before the collected state is destroyed.
class CollectingImageClient {
public:
    CollectingImageClient(remote::ObserverServer& server, remote::ImageStreamOptions options,
                          std::function<void()> before_first_image = {})
        : before_first_image_(std::move(before_first_image)), client_(server) {
        Start(std::move(options));
    }
    // Over loopback TCP: a real connection with real flow control.
    CollectingImageClient(int port, remote::ImageStreamOptions options,
                          std::function<void()> before_first_image = {})
        : before_first_image_(std::move(before_first_image)),
          client_(remote::ObserverClientOptions{.target = "127.0.0.1:" + std::to_string(port)}) {
        Start(std::move(options));
    }

    bool WaitForImages(size_t count) {
        return WaitUntil([this, count] { return image_count_.load() >= count; });
    }
    bool WaitForClosed() {
        return WaitUntil([this] { return closed_.load(); });
    }
    [[nodiscard]] size_t image_count() const { return image_count_.load(); }
    [[nodiscard]] bool closed() const { return closed_.load(); }
    // Valid once WaitForClosed() returned true.
    [[nodiscard]] const remote::StreamStatus& status() const { return status_; }

    // The images received so far, in order (test thread only).
    std::vector<remote::ReceivedImage>& Images() {
        remote::ReceivedImage image;
        while (queue_.try_dequeue(image)) collected_.push_back(std::move(image));
        return collected_;
    }

    void Stop() { client_.Stop(); }

private:
    void Start(remote::ImageStreamOptions options) {
        remote::ImageHandlers handlers;
        handlers.on_image = [this](remote::ReceivedImage&& image) {
            if (before_first_image_ && image_count_.load() == 0) before_first_image_();
            queue_.enqueue(std::move(image));
            image_count_.fetch_add(1);
        };
        handlers.on_closed = [this](const remote::StreamStatus& status) {
            status_ = status;
            closed_.store(true);
        };
        client_.SubscribeImages(std::move(handlers), std::move(options));
    }

    std::function<void()> before_first_image_;  // runs on the reader thread
    moodycamel::ConcurrentQueue<remote::ReceivedImage> queue_;
    std::vector<remote::ReceivedImage> collected_;
    remote::StreamStatus status_;
    std::atomic<size_t> image_count_{0};
    std::atomic<bool> closed_{false};
    remote::ObserverClient client_;
};

remote::ImageStreamOptions FullResolution() {
    remote::ImageStreamOptions options;
    options.downscale = 1;
    return options;
}

TEST(ImageStreamTest, PublishedGrayImageReachesClient) {
    remote::ObserverServer server;
    server.Start();
    CollectingImageClient client(server, FullResolution());
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    images::Image<uint8_t, 1> buffer(100, 60);
    const images::Image<uint8_t, 1> view = GradientView(buffer, 10, 5, 64, 48);
    ASSERT_GT(view.Stride(), view.Width());  // a strided view, not a compact image
    constexpr double kTimestamp = 1520531829.251142058;
    server.PublishImage(kTimestamp, remote::Camera::Left, view);

    ASSERT_TRUE(client.WaitForImages(1));
    const auto& received = client.Images();
    ASSERT_EQ(received.size(), 1u);
    EXPECT_EQ(std::bit_cast<uint64_t>(received[0].timestamp), std::bit_cast<uint64_t>(kTimestamp));
    EXPECT_EQ(received[0].camera, remote::Camera::Left);
    EXPECT_EQ(received[0].sequence, 0u);
    EXPECT_EQ(received[0].skipped_before, 0u);
    EXPECT_EQ(received[0].downscale, 1u);
    EXPECT_EQ(received[0].source_width, 64u);
    EXPECT_EQ(received[0].source_height, 48u);
    EXPECT_EQ(received[0].format, remote::ImageFormat::Raw);
    const auto* gray = std::get_if<images::Image<uint8_t, 1>>(&received[0].image);
    ASSERT_NE(gray, nullptr);
    EXPECT_TRUE(SamePixels(*gray, view));
}

// With no image client PublishImage only counts: nothing is copied or queued.
TEST(ImageStreamTest, PublishWithoutClientsDoesNotCopy) {
    remote::detail::ImageHub hub;
    hub.Start();
    images::Image<uint8_t, 1> image(64, 48);
    for (int i = 0; i < 100; ++i) {
        hub.Publish(1000.0 + i, remote::Camera::Left, image);
    }
    EXPECT_EQ(hub.intake_pushed(), 0u);
    EXPECT_EQ(hub.sequence(remote::Camera::Left), 100u);
    EXPECT_EQ(hub.sequence(remote::Camera::Right), 0u);
    EXPECT_EQ(hub.image_sessions(), 0u);

    // The same through the server: no client, no copy, stats stay zero.
    remote::ObserverServer server;
    server.Start();
    server.PublishImage(1.0, remote::Camera::Right, image);
    EXPECT_EQ(server.stats().image_clients, 0u);
}

// A gray image whose pixel (y, x) is x + 5 * y (mod 256).
images::Image<uint8_t, 1> Ramp(unsigned width, unsigned height) {
    images::Image<uint8_t, 1> image(width, height);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            image.Set(y, x, 0, static_cast<uint8_t>((x + 5 * y) & 0xFF));
        }
    }
    return image;
}

images::Image<uint8_t, 3> RgbRamp(unsigned width, unsigned height) {
    images::Image<uint8_t, 3> image(width, height);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            image.Set(y, x, 0, static_cast<uint8_t>((x * 3 + y) & 0xFF));
            image.Set(y, x, 1, static_cast<uint8_t>((x + y * 5 + 40) & 0xFF));
            image.Set(y, x, 2, static_cast<uint8_t>((x * 7 + y * 2 + 90) & 0xFF));
        }
    }
    return image;
}

const images::Image<uint8_t, 1>& Gray(const remote::ReceivedImage& received) {
    return std::get<images::Image<uint8_t, 1>>(received.image);
}

const images::Image<uint8_t, 3>& Rgb(const remote::ReceivedImage& received) {
    return std::get<images::Image<uint8_t, 3>>(received.image);
}

// The latest-only slot at its smallest, without a socket: 25 images per camera
// are published while nobody reads, then the handler loop takes what the slots
// hold, which is the newest image of each camera, the older timestamp first.
TEST(ImageStreamTest, SlotKeepsOnlyNewestPerCamera) {
    // An intake that holds all 50 images, so that the slots, not the intake
    // bound, are what replaces them.
    remote::detail::ImageHub hub(remote::detail::ImageHubOptions{.intake_capacity = 64});
    hub.Start();
    remote::detail::ImageSessionOptions options;
    options.downscale = 1;
    const auto session = hub.Register(options);
    const auto image = Ramp(16, 12);
    for (int i = 0; i < 25; ++i) {
        hub.Publish(1000.0 + 2 * i, remote::Camera::Left, image);
        hub.Publish(1001.0 + 2 * i, remote::Camera::Right, image);
    }
    // Two slots hold one message each; every other image replaced an older one.
    ASSERT_TRUE(WaitUntil([&] { return hub.replaced() == 48; }));

    std::vector<std::pair<double, uint64_t>> written;
    std::atomic<bool> stopping{false};
    const remote::detail::SessionEnd end = remote::detail::RunImageSession(
        *session, stopping,
        [&](const v1::ImageMessage& message) {
            written.emplace_back(message.timestamp(), message.sequence());
            return true;
        },
        [] { return true; });
    EXPECT_EQ(end, remote::detail::SessionEnd::Cancelled);
    ASSERT_EQ(written.size(), 2u);
    EXPECT_EQ(written[0], std::make_pair(1048.0, uint64_t{24}));  // Left, older
    EXPECT_EQ(written[1], std::make_pair(1049.0, uint64_t{24}));  // Right
    hub.Close(*session);
    hub.Stop();
}

// A client that stops reading (its handler is held) is not waited for: the
// server replaces what it has not taken, and when the client reads again it gets
// the newest image of each camera. What it missed is counted by skipped_before.
TEST(ImageStreamTest, SlowImageClientGetsNewestOnly) {
    remote::ObserverServer server;
    server.Start();
    std::atomic<bool> release{false};
    struct ReleaseOnExit {
        std::atomic<bool>& flag;
        ~ReleaseOnExit() { flag.store(true); }
    };
    CollectingImageClient client(server.port(), FullResolution(), [&release] {
        while (!release.load()) std::this_thread::sleep_for(milliseconds(1));
    });
    // Declared after the client, so it is destroyed first and frees a held
    // handler before the client joins its reader thread.
    ReleaseOnExit guard{release};
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    // Large images, so that gRPC flow control and the kernel buffers fill up and
    // the server's writer blocks; then newer images replace the pending ones.
    const auto image = Ramp(640, 480);
    double timestamp = 1000.0;
    for (int i = 0; i < 4000 && server.stats().image_replaced < 20; ++i) {
        server.PublishImage(timestamp, i % 2 == 0 ? remote::Camera::Left : remote::Camera::Right,
                            image);
        timestamp += 1.0;
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    ASSERT_GE(server.stats().image_replaced, 20u) << "the transport never pushed back";

    release.store(true);
    server.PublishImage(5000.0, remote::Camera::Left, image);
    server.PublishImage(5001.0, remote::Camera::Right, image);
    const auto both_final_seen = [&] {
        bool left = false;
        bool right = false;
        for (const auto& received : client.Images()) {
            left = left || received.timestamp == 5000.0;
            right = right || received.timestamp == 5001.0;
        }
        return left && right;
    };
    ASSERT_TRUE(WaitUntil(both_final_seen, milliseconds(15000)));

    // Per camera: what arrived plus what skipped_before counted is every image
    // published before the last one that arrived, and the last is the newest.
    uint64_t received_count[2] = {0, 0};
    uint64_t skipped[2] = {0, 0};
    uint64_t last_sequence[2] = {0, 0};
    for (const auto& received : client.Images()) {
        const size_t camera = received.camera == remote::Camera::Left ? 0 : 1;
        ++received_count[camera];
        skipped[camera] += received.skipped_before;
        last_sequence[camera] = received.sequence;
    }
    for (const size_t camera : {size_t{0}, size_t{1}}) {
        EXPECT_EQ(received_count[camera] + skipped[camera], last_sequence[camera] + 1) << camera;
    }
    EXPECT_GT(skipped[0] + skipped[1], 0u);
    const double last = client.Images().back().timestamp;
    EXPECT_TRUE(last == 5000.0 || last == 5001.0) << last;
}

// every_nth keeps a stable phase: the images whose per-camera sequence is a
// multiple of N, whenever the client joined.
TEST(ImageStreamTest, EveryNthKeepsStablePhase) {
    remote::ObserverServer server;
    server.Start();
    remote::ImageStreamOptions options = FullResolution();
    options.every_nth = 3;
    CollectingImageClient first(server, options);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    const auto image = Ramp(16, 12);
    // One image at a time: wait for each selected one, so the slot never replaces it.
    for (uint64_t sequence = 0; sequence < 10; ++sequence) {
        server.PublishImage(100.0 + static_cast<double>(sequence), remote::Camera::Left, image);
        if (sequence % 3 == 0) ASSERT_TRUE(first.WaitForImages(sequence / 3 + 1));
    }

    CollectingImageClient second(server, options);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 2; }));
    for (uint64_t sequence = 10; sequence < 16; ++sequence) {
        server.PublishImage(100.0 + static_cast<double>(sequence), remote::Camera::Left, image);
        if (sequence % 3 == 0) {
            ASSERT_TRUE(first.WaitForImages(sequence / 3 + 1));
            ASSERT_TRUE(second.WaitForImages(sequence / 3 - 3));
        }
    }

    std::vector<uint64_t> first_sequences;
    for (const auto& received : first.Images()) {
        first_sequences.push_back(received.sequence);
        EXPECT_EQ(received.skipped_before, 0u);
    }
    EXPECT_EQ(first_sequences, (std::vector<uint64_t>{0, 3, 6, 9, 12, 15}));
    std::vector<uint64_t> second_sequences;
    for (const auto& received : second.Images()) {
        second_sequences.push_back(received.sequence);
        EXPECT_EQ(received.skipped_before, 0u);
    }
    EXPECT_EQ(second_sequences, (std::vector<uint64_t>{12, 15}));
}

TEST(ImageStreamTest, CameraFilterSelectsCameras) {
    remote::ObserverServer server;
    server.Start();
    remote::ImageStreamOptions options = FullResolution();
    options.cameras = {remote::Camera::Right};
    CollectingImageClient client(server, options);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    const auto image = Ramp(16, 12);
    for (int i = 0; i < 3; ++i) {
        server.PublishImage(10.0 + i, remote::Camera::Left, image);
        server.PublishImage(20.0 + i, remote::Camera::Right, image);
        ASSERT_TRUE(client.WaitForImages(static_cast<size_t>(i) + 1));
    }
    const auto& received = client.Images();
    ASSERT_EQ(received.size(), 3u);
    for (size_t i = 0; i < received.size(); ++i) {
        EXPECT_EQ(received[i].camera, remote::Camera::Right);
        EXPECT_EQ(received[i].timestamp, 20.0 + static_cast<double>(i));
    }
}

// The default options downscale by 2 (D-24).
TEST(ImageStreamTest, DefaultDownscaleIsTwo) {
    remote::ObserverServer server;
    server.Start();
    CollectingImageClient client(server, remote::ImageStreamOptions{});
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    const auto image = Ramp(64, 48);
    server.PublishImage(1.0, remote::Camera::Left, image);
    ASSERT_TRUE(client.WaitForImages(1));
    const auto& received = client.Images();
    ASSERT_EQ(received.size(), 1u);
    EXPECT_EQ(received[0].downscale, 2u);
    EXPECT_EQ(received[0].source_width, 64u);
    EXPECT_EQ(received[0].source_height, 48u);
    ASSERT_EQ(Gray(received[0]).Width(), 32u);
    ASSERT_EQ(Gray(received[0]).Height(), 24u);
    EXPECT_TRUE(SamePixels(Gray(received[0]), remote::detail::BoxDownscale(image, 2)));
}

TEST(ImageStreamTest, RgbImageReachesClient) {
    remote::ObserverServer server;
    server.Start();
    remote::ImageStreamOptions half;
    half.downscale = 2;
    CollectingImageClient full_client(server, FullResolution());
    CollectingImageClient half_client(server, half);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 2; }));

    const auto image = RgbRamp(64, 48);
    server.PublishImage(7.5, remote::Camera::Right, image);
    ASSERT_TRUE(full_client.WaitForImages(1));
    ASSERT_TRUE(half_client.WaitForImages(1));
    const auto& full = full_client.Images();
    ASSERT_EQ(full.size(), 1u);
    EXPECT_EQ(full[0].camera, remote::Camera::Right);
    EXPECT_EQ(full[0].downscale, 1u);
    EXPECT_TRUE(SamePixels(Rgb(full[0]), image));
    const auto& reduced = half_client.Images();
    ASSERT_EQ(reduced.size(), 1u);
    EXPECT_EQ(reduced[0].downscale, 2u);
    EXPECT_EQ(reduced[0].source_width, 64u);
    EXPECT_TRUE(SamePixels(Rgb(reduced[0]), remote::detail::BoxDownscale(image, 2)));
}

// The factor must be 1..16; a client outside it is refused before anything is
// registered and names the field.
TEST(ImageStreamTest, DownscaleBoundsAreChecked) {
    remote::ObserverServer server;
    server.Start();
    remote::ImageStreamOptions smallest;
    smallest.downscale = 1;
    remote::ImageStreamOptions largest;
    largest.downscale = 16;
    CollectingImageClient accepted_one(server, smallest);
    CollectingImageClient accepted_sixteen(server, largest);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 2; }));

    for (const uint32_t bad : {0u, 17u}) {
        remote::ImageStreamOptions options;
        options.downscale = bad;
        CollectingImageClient refused(server, options);
        ASSERT_TRUE(refused.WaitForClosed()) << bad;
        EXPECT_EQ(refused.status().code, static_cast<int>(grpc::StatusCode::INVALID_ARGUMENT)) << bad;
        EXPECT_NE(refused.status().message.find("downscale"), std::string::npos) << bad;
    }
    EXPECT_EQ(server.stats().image_clients, 2u);
    EXPECT_FALSE(accepted_one.closed());
    EXPECT_FALSE(accepted_sixteen.closed());
}

// Hand-made wire requests: a bad camera, format or schema version is refused too.
TEST(ImageStreamTest, InvalidWireOptionsAreRefused) {
    remote::ObserverServer server;
    server.Start();
    const auto stub = v1::SlamObserver::NewStub(grpc::CreateChannel(
        "127.0.0.1:" + std::to_string(server.port()), grpc::InsecureChannelCredentials()));
    const auto status_of = [&](const v1::ImageSubscribeRequest& request) {
        grpc::ClientContext context;
        auto reader = stub->SubscribeImages(&context, request);
        v1::ImageMessage message;
        while (reader->Read(&message)) {
        }
        return reader->Finish();
    };
    v1::ImageSubscribeRequest request;
    request.set_schema_version(1);
    request.mutable_options()->add_cameras(v1::CAMERA_UNSPECIFIED);
    EXPECT_EQ(status_of(request).error_code(), grpc::StatusCode::INVALID_ARGUMENT);

    request.mutable_options()->clear_cameras();
    request.mutable_options()->add_cameras(static_cast<v1::Camera>(99));
    EXPECT_EQ(status_of(request).error_code(), grpc::StatusCode::INVALID_ARGUMENT);

    request.mutable_options()->clear_cameras();
    request.mutable_options()->set_format(static_cast<v1::ImageFormat>(77));
    EXPECT_EQ(status_of(request).error_code(), grpc::StatusCode::INVALID_ARGUMENT);

    request.mutable_options()->set_format(v1::IMAGE_FORMAT_UNSPECIFIED);
    request.set_schema_version(2);
    EXPECT_EQ(status_of(request).error_code(), grpc::StatusCode::INVALID_ARGUMENT);
}

// An image smaller than the factor in either side is sent with min(k, W, H),
// reported in the message so the client maps coordinates correctly.
TEST(ImageStreamTest, SmallImageUsesEffectiveFactor) {
    remote::ObserverServer server;
    server.Start();
    remote::ImageStreamOptions options;
    options.downscale = 8;
    CollectingImageClient client(server, options);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    const auto wide = Ramp(5, 3);  // min(8, 5, 3) = 3: one 3 x 3 block, 1 x 1 out
    server.PublishImage(1.0, remote::Camera::Left, wide);
    const auto single = Ramp(1, 1);  // min(8, 1, 1) = 1: sent as it is
    server.PublishImage(2.0, remote::Camera::Right, single);
    ASSERT_TRUE(client.WaitForImages(2));
    const auto& received = client.Images();
    ASSERT_EQ(received.size(), 2u);

    EXPECT_EQ(received[0].downscale, 3u);
    EXPECT_EQ(received[0].source_width, 5u);
    EXPECT_EQ(received[0].source_height, 3u);
    ASSERT_EQ(Gray(received[0]).Width(), 1u);
    ASSERT_EQ(Gray(received[0]).Height(), 1u);
    EXPECT_EQ(Gray(received[0]).At(0, 0, 0), remote::detail::BoxDownscale(wide, 3).At(0, 0, 0));

    EXPECT_EQ(received[1].downscale, 1u);
    ASSERT_EQ(Gray(received[1]).Width(), 1u);
    EXPECT_EQ(Gray(received[1]).At(0, 0, 0), single.At(0, 0, 0));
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

// The intake is bounded: with nobody taking images (the worker is not started),
// the queue keeps the newest `intake_capacity` and counts what it dropped.
TEST(ImageStreamTest, IntakeIsBounded) {
    remote::detail::ImageHub hub(remote::detail::ImageHubOptions{.intake_capacity = 8});
    remote::detail::ImageSessionOptions options;
    options.downscale = 1;
    const auto session = hub.Register(options);
    const auto image = Ramp(16, 12);
    for (int i = 0; i < 100; ++i) hub.Publish(1000.0 + i, remote::Camera::Left, image);
    EXPECT_EQ(hub.intake_depth(), 8u);
    EXPECT_EQ(hub.intake_pushed(), 100u);
    EXPECT_EQ(hub.intake_dropped(), 92u);
    hub.Close(*session);
}

// PublishImage never waits for a client: 1000 images from two threads while the
// only image client is stalled in its handler return in well under 2 s, the
// intake keeps its bound and the rest is dropped and counted.
TEST(ImageStreamTest, PublishNeverBlocks) {
    remote::ObserverServer server;
    server.Start();
    std::atomic<bool> release{false};
    struct ReleaseOnExit {
        std::atomic<bool>& flag;
        ~ReleaseOnExit() { flag.store(true); }
    };
    CollectingImageClient client(server.port(), remote::ImageStreamOptions{}, [&release] {
        while (!release.load()) std::this_thread::sleep_for(milliseconds(1));
    });
    ReleaseOnExit guard{release};  // after the client: destroyed first, frees the handler
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    const auto image = Ramp(640, 480);
    const auto start = std::chrono::steady_clock::now();
    std::vector<std::thread> publishers;
    for (int t = 0; t < 2; ++t) {
        publishers.emplace_back([&, t] {
            const remote::Camera camera = t == 0 ? remote::Camera::Left : remote::Camera::Right;
            for (int i = 0; i < 500; ++i) server.PublishImage(1000.0 + i, camera, image);
        });
    }
    for (auto& publisher : publishers) publisher.join();
    const auto elapsed = std::chrono::steady_clock::now() - start;
    EXPECT_LT(elapsed, std::chrono::seconds(2));

    const remote::ObserverStats stats = server.stats();
    EXPECT_EQ(stats.image_intake_pushed, 1000u);
    EXPECT_GT(stats.image_intake_dropped, 0u);
}

// A repeated (timestamp, camera) is logged once and still delivered (D-17); the
// same timestamp on the other camera is no duplicate.
TEST(ImageStreamTest, DuplicateTimestampWarnsOnceAndDelivers) {
    LogCapture capture;
    remote::ObserverServer server;
    server.Start();
    CollectingImageClient client(server, FullResolution());
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    const auto image = Ramp(16, 12);
    constexpr double kTimestamp = 1520531829.251142058;
    server.PublishImage(kTimestamp, remote::Camera::Left, image);
    ASSERT_TRUE(client.WaitForImages(1));
    server.PublishImage(kTimestamp, remote::Camera::Left, image);
    ASSERT_TRUE(client.WaitForImages(2));
    server.PublishImage(kTimestamp, remote::Camera::Right, image);
    ASSERT_TRUE(client.WaitForImages(3));
    // A third Left with the same timestamp is the same duplicate: no second warning.
    server.PublishImage(kTimestamp, remote::Camera::Left, image);
    ASSERT_TRUE(client.WaitForImages(4));

    const std::vector<std::string> warnings = capture.Warnings();
    ASSERT_EQ(warnings.size(), 1u);
    EXPECT_NE(warnings[0].find("1520531829.2511"), std::string::npos) << warnings[0];
    EXPECT_NE(warnings[0].find("Left"), std::string::npos) << warnings[0];
    const auto& received = client.Images();
    ASSERT_EQ(received.size(), 4u);
    for (const auto& one : received) {
        EXPECT_EQ(std::bit_cast<uint64_t>(one.timestamp), std::bit_cast<uint64_t>(kTimestamp));
    }
}

// An empty image is a caller bug (DESIGN argument-error policy).
TEST(ImageStreamTest, EmptyImageThrows) {
    remote::ObserverServer server;
    const auto message_of = [&](unsigned width, unsigned height, bool rgb) -> std::string {
        try {
            if (rgb) {
                server.PublishImage(1.0, remote::Camera::Left, images::Image<uint8_t, 3>(width, height));
            } else {
                server.PublishImage(1.0, remote::Camera::Left, images::Image<uint8_t, 1>(width, height));
            }
        } catch (const std::invalid_argument& error) {
            return error.what();
        }
        return "";
    };
    for (const bool rgb : {false, true}) {
        for (const auto [width, height] : {std::pair{0u, 0u}, std::pair{10u, 0u}, std::pair{0u, 10u}}) {
            const std::string message = message_of(width, height, rgb);
            EXPECT_EQ(message.rfind("voyahslam::remote::ObserverServer:", 0), 0u)
                << width << "x" << height << " rgb " << rgb << ": '" << message << "'";
        }
    }
    EXPECT_EQ(message_of(2, 2, false), "");  // a real image does not throw
}

TEST(ImageStreamTest, ImageClientsBeyondCapAreRefused) {
    remote::ObserverServerOptions options;
    options.max_image_clients = 2;
    remote::ObserverServer server(options);
    server.Start();
    CollectingImageClient first(server, FullResolution());
    CollectingImageClient second(server, FullResolution());
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 2; }));

    CollectingImageClient third(server, FullResolution());
    ASSERT_TRUE(third.WaitForClosed());
    EXPECT_EQ(third.status().code, static_cast<int>(grpc::StatusCode::RESOURCE_EXHAUSTED));
    EXPECT_EQ(server.stats().image_clients, 2u);

    // Event streams are counted apart: the image clients leave room for one.
    remote::ObserverClient events(server);
    std::atomic<bool> hello{false};
    remote::EventHandlers handlers;
    handlers.on_hello = [&hello](const remote::ServerHello&) { hello.store(true); };
    events.Subscribe(std::move(handlers));
    EXPECT_TRUE(WaitUntil([&] { return hello.load(); }));
    EXPECT_FALSE(first.closed());
    EXPECT_FALSE(second.closed());
}

// One client library object, two streams: the server must see two connections
// (D-23). A single connection would let a stalled image reader hold back the
// events through HTTP/2 flow control.
TEST(ImageStreamTest, ImageStreamUsesItsOwnConnection) {
    remote::ObserverServer server;
    server.Start();
    std::atomic<bool> hello{false};
    remote::ObserverClient client(
        remote::ObserverClientOptions{.target = "127.0.0.1:" + std::to_string(server.port())});
    remote::EventHandlers handlers;
    handlers.on_hello = [&hello](const remote::ServerHello&) { hello.store(true); };
    client.Subscribe(std::move(handlers));
    client.SubscribeImages(remote::ImageHandlers{});
    ASSERT_TRUE(WaitUntil([&] { return hello.load() && server.stats().image_clients == 1; }));
    ASSERT_TRUE(WaitUntil([&] {
        const remote::StreamPeers peers = server.peers_for_testing();
        return peers.event_streams.size() == 1 && peers.image_streams.size() == 1;
    }));

    const remote::StreamPeers peers = server.peers_for_testing();
    EXPECT_FALSE(peers.event_streams[0].empty());
    EXPECT_FALSE(peers.image_streams[0].empty());
    EXPECT_NE(peers.event_streams[0], peers.image_streams[0]);
}

TEST(ImageStreamTest, PublishAfterStopIsIgnored) {
    LogCapture capture;
    remote::ObserverServer server;
    server.Start();
    CollectingImageClient client(server, FullResolution());
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    server.Stop();
    ASSERT_TRUE(client.WaitForClosed());  // Stop() ends the image streams too
    const auto image = Ramp(16, 12);
    EXPECT_NO_THROW(server.PublishImage(1.0, remote::Camera::Left, image));
    EXPECT_NO_THROW(server.PublishImage(2.0, remote::Camera::Left, image));
    EXPECT_NO_THROW(server.PublishImage(3.0, remote::Camera::Right, images::Image<uint8_t, 3>(4, 4)));

    const std::vector<std::string> warnings = capture.Warnings();
    ASSERT_EQ(warnings.size(), 1u);  // once, not per image
    EXPECT_NE(warnings[0].find("Stop"), std::string::npos) << warnings[0];
    EXPECT_EQ(server.stats().image_intake_pushed, 0u);
}

// A client that asks for PNG gets the image encoded on the image worker and
// decodes it to the same pixels (D-16); the message names its format.
TEST(ImageStreamTest, PngClientReceivesExactImage) {
    remote::ObserverServer server;
    server.Start();
    remote::ImageStreamOptions options = FullResolution();
    options.format = remote::ImageFormat::Png;
    CollectingImageClient gray_client(server, options);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 1; }));

    images::Image<uint8_t, 1> buffer(700, 500);
    const images::Image<uint8_t, 1> view = GradientView(buffer, 20, 10, 640, 480);
    ASSERT_GT(view.Stride(), view.Width());
    constexpr double kTimestamp = 1520531829.251142058;
    server.PublishImage(kTimestamp, remote::Camera::Left, view);

    ASSERT_TRUE(gray_client.WaitForImages(1));
    const auto& received = gray_client.Images();
    ASSERT_EQ(received.size(), 1u);
    EXPECT_EQ(received[0].format, remote::ImageFormat::Png);
    EXPECT_EQ(std::bit_cast<uint64_t>(received[0].timestamp), std::bit_cast<uint64_t>(kTimestamp));
    EXPECT_EQ(received[0].source_width, 640u);
    ASSERT_TRUE((std::holds_alternative<images::Image<uint8_t, 1>>(received[0].image)));
    EXPECT_TRUE(SamePixels(Gray(received[0]), view));

    // The same for an RGB image, from a second client of the same options.
    CollectingImageClient rgb_client(server, options);
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 2; }));
    const auto rgb = RgbRamp(96, 64);
    server.PublishImage(2000.0, remote::Camera::Right, rgb);
    ASSERT_TRUE(rgb_client.WaitForImages(1));
    ASSERT_TRUE((std::holds_alternative<images::Image<uint8_t, 3>>(rgb_client.Images()[0].image)));
    EXPECT_TRUE(SamePixels(Rgb(rgb_client.Images()[0]), rgb));
}


// A PNG or JPEG client gets the image encoded once per distinct option set, not
// once per client (D-16): clients PNG-1, PNG-1 and JPEG-85 make two encodes per
// image. Raw clients share one message whatever PNG level they carry.
TEST(ImageStreamTest, EncodeOncePerImageKey) {
    remote::detail::ImageHub hub(remote::detail::ImageHubOptions{.intake_capacity = 16});
    hub.Start();
    remote::detail::ImageSessionOptions png;
    png.downscale = 1;
    png.format = remote::ImageFormat::Png;
    png.png_level = 1;
    remote::detail::ImageSessionOptions jpeg = png;
    jpeg.format = remote::ImageFormat::Jpeg;
    jpeg.jpeg_quality = 85;
    const auto first = hub.Register(png);
    const auto second = hub.Register(png);
    const auto third = hub.Register(jpeg);  // last: its slot is filled after the others

    const auto image = Ramp(64, 48);
    for (int i = 0; i < 10; ++i) hub.Publish(100.0 + i, remote::Camera::Left, image);
    // The last session is served last, so its slot holding the last image means
    // that image is fully fanned out.
    const auto last_done = [&] {
        const auto message = third->slots[0].load();
        return message && message->timestamp() == 109.0;
    };
    ASSERT_TRUE(WaitUntil(last_done));
    EXPECT_EQ(hub.encodes_for_testing(), 20u);
    EXPECT_EQ(first->slots[0].load()->format(), v1::IMAGE_FORMAT_PNG);
    EXPECT_EQ(third->slots[0].load()->format(), v1::IMAGE_FORMAT_JPEG);
    // The two PNG clients hold the very same message.
    EXPECT_EQ(first->slots[0].load().get(), second->slots[0].load().get());
    EXPECT_NE(first->slots[0].load().get(), third->slots[0].load().get());
    hub.Stop();

    // Different PNG levels are different keys; raw ignores the level.
    remote::detail::ImageHub levels;
    levels.Start();
    remote::detail::ImageSessionOptions level_1 = png;
    remote::detail::ImageSessionOptions level_9 = png;
    level_9.png_level = 9;
    remote::detail::ImageSessionOptions raw_1 = level_1;
    raw_1.format = remote::ImageFormat::Raw;
    remote::detail::ImageSessionOptions raw_9 = raw_1;
    raw_9.png_level = 9;
    const auto a = levels.Register(level_1);
    const auto b = levels.Register(level_9);
    const auto c = levels.Register(raw_1);
    const auto d = levels.Register(raw_9);
    levels.Publish(1.0, remote::Camera::Left, image);
    ASSERT_TRUE(WaitUntil([&] { return d->slots[0].load() != nullptr; }));
    EXPECT_EQ(levels.encodes_for_testing(), 3u);  // PNG-1, PNG-9, raw
    EXPECT_EQ(c->slots[0].load().get(), d->slots[0].load().get());
    EXPECT_NE(a->slots[0].load().get(), b->slots[0].load().get());
    levels.Stop();
}

// Stop() does not wait for a whole pass of the image worker (WR-04): a pass
// takes up to 8 images and encodes each once per distinct client key, which for
// large PNG images is many seconds. The worker looks at Stop() before every
// encode, so at most the encode in progress finishes.
TEST(ImageStreamTest, StopInterruptsAPassOfEncodes) {
    remote::detail::ImageHub hub(remote::detail::ImageHubOptions{.intake_capacity = 8});
    std::vector<std::shared_ptr<remote::detail::ImageSession>> sessions;
    for (int level = 6; level <= 9; ++level) {  // four keys: four encodes per image
        remote::detail::ImageSessionOptions options;
        options.downscale = 1;
        options.format = remote::ImageFormat::Png;
        options.png_level = level;
        sessions.push_back(hub.Register(options));
    }
    // Noise: slow to deflate.
    images::Image<uint8_t, 3> noise(960, 540);
    uint32_t state = 12345;
    for (unsigned y = 0; y < noise.Height(); ++y) {
        for (unsigned x = 0; x < noise.Width(); ++x) {
            for (int c = 0; c < 3; ++c) {
                state = state * 1664525u + 1013904223u;
                noise.Set(y, x, c, static_cast<uint8_t>(state >> 24));
            }
        }
    }
    for (int i = 0; i < 8; ++i) hub.Publish(1.0 + i, remote::Camera::Left, noise);
    ASSERT_EQ(hub.intake_depth(), 8u);

    hub.Start();
    ASSERT_TRUE(WaitUntil([&] { return hub.encodes_for_testing() >= 1; }));
    const uint64_t at_stop = hub.encodes_for_testing();
    hub.Stop();
    // The encode in progress may finish (one more, one for the race of reading
    // the count); the rest of the 32 encodes of the pass do not happen.
    EXPECT_LE(hub.encodes_for_testing(), at_stop + 2);
}

// png_level 0..9 and jpeg_quality 1..100; anything else is refused before the
// session is registered, whatever the format.
TEST(ImageStreamTest, CodecOptionBoundsAreChecked) {
    remote::ObserverServerOptions server_options;
    server_options.max_image_clients = 16;  // the four accepted clients and the refused ones
    remote::ObserverServer server(server_options);
    server.Start();
    const auto options_of = [](remote::ImageFormat format, int png_level, int jpeg_quality) {
        remote::ImageStreamOptions options;
        options.format = format;
        options.png_level = png_level;
        options.jpeg_quality = jpeg_quality;
        return options;
    };
    CollectingImageClient level_0(server, options_of(remote::ImageFormat::Png, 0, 85));
    CollectingImageClient level_9(server, options_of(remote::ImageFormat::Png, 9, 85));
    CollectingImageClient quality_1(server, options_of(remote::ImageFormat::Jpeg, 1, 1));
    CollectingImageClient quality_100(server, options_of(remote::ImageFormat::Jpeg, 1, 100));
    ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 4; }));

    struct Bad {
        remote::ImageStreamOptions options;
        const char* field;
    };
    const std::vector<Bad> bad = {
        {options_of(remote::ImageFormat::Png, 10, 85), "png_level"},
        {options_of(remote::ImageFormat::Png, -1, 85), "png_level"},
        {options_of(remote::ImageFormat::Jpeg, 1, 0), "jpeg_quality"},
        {options_of(remote::ImageFormat::Jpeg, 1, 101), "jpeg_quality"},
        {options_of(remote::ImageFormat::Raw, 10, 85), "png_level"},
    };
    for (const Bad& entry : bad) {
        CollectingImageClient refused(server, entry.options);
        ASSERT_TRUE(refused.WaitForClosed()) << entry.field;
        EXPECT_EQ(refused.status().code, static_cast<int>(grpc::StatusCode::INVALID_ARGUMENT))
            << entry.field;
        EXPECT_NE(refused.status().message.find(entry.field), std::string::npos)
            << refused.status().message;
    }
    EXPECT_EQ(server.stats().image_clients, 4u);
    EXPECT_FALSE(level_0.closed());
    EXPECT_FALSE(level_9.closed());
    EXPECT_FALSE(quality_1.closed());
    EXPECT_FALSE(quality_100.closed());
}

// A request that sets neither value gets PNG level 1 and JPEG quality 85: the
// bytes of the message are those of the encoders at those values.
TEST(ImageStreamTest, UnsetCodecOptionsTakeDefaults) {
    remote::ObserverServer server;
    server.Start();
    const auto stub = v1::SlamObserver::NewStub(grpc::CreateChannel(
        "127.0.0.1:" + std::to_string(server.port()), grpc::InsecureChannelCredentials()));
    const auto image = RgbRamp(80, 60);
    for (const v1::ImageFormat format : {v1::IMAGE_FORMAT_PNG, v1::IMAGE_FORMAT_JPEG}) {
        v1::ImageSubscribeRequest request;
        request.set_schema_version(1);
        request.mutable_options()->set_downscale(1);
        request.mutable_options()->set_format(format);
        grpc::ClientContext context;
        // A server that never answers fails the test instead of hanging it.
        context.set_deadline(std::chrono::system_clock::now() + std::chrono::seconds(10));
        auto reader = stub->SubscribeImages(&context, request);
        const uint32_t before = server.stats().image_clients;
        ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == before + 1; }));
        server.PublishImage(5.0, remote::Camera::Left, image);
        v1::ImageMessage message;
        ASSERT_TRUE(reader->Read(&message)) << "no image for format " << format;
        EXPECT_EQ(message.format(), format);
        EXPECT_EQ(message.data(), format == v1::IMAGE_FORMAT_PNG
                                      ? remote::detail::EncodePng(image, 1)
                                      : remote::detail::EncodeJpeg(image, 85));
        context.TryCancel();
        while (reader->Read(&message)) {
        }
        reader->Finish();
        ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == before; }));
    }
}

// An image beyond max_image_bytes ends the image stream with INTERNAL and only
// that: the event stream of the same client keeps running. A bound of 0 is a
// usage error.
TEST(ImageStreamTest, OversizeImageEndsOnlyTheImageStream) {
    EXPECT_THROW(remote::ObserverClient(remote::ObserverClientOptions{.target = "127.0.0.1:1",
                                                                      .max_image_bytes = 0}),
                 std::invalid_argument);

    remote::ObserverServer server;
    server.Start();
    for (const remote::ImageFormat format :
         {remote::ImageFormat::Raw, remote::ImageFormat::Png, remote::ImageFormat::Jpeg}) {
        remote::ObserverClient client(server, remote::ObserverClientOptions{.max_image_bytes = 1000});
        std::atomic<bool> events_closed{false};
        std::atomic<bool> images_closed{false};
        std::atomic<size_t> images_received{0};
        remote::StreamStatus image_status;
        remote::EventHandlers event_handlers;
        event_handlers.on_closed = [&](const remote::StreamStatus&) { events_closed.store(true); };
        remote::ImageHandlers image_handlers;
        image_handlers.on_image = [&](remote::ReceivedImage&&) { images_received.fetch_add(1); };
        image_handlers.on_closed = [&](const remote::StreamStatus& status) {
            image_status = status;
            images_closed.store(true);
        };
        client.Subscribe(std::move(event_handlers));
        remote::ImageStreamOptions options = FullResolution();
        options.format = format;
        client.SubscribeImages(std::move(image_handlers), options);
        ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients >= 1; }));

        server.PublishImage(1.0, remote::Camera::Left, Ramp(16, 8));    // 128 bytes: fine
        server.PublishImage(2.0, remote::Camera::Left, Ramp(64, 48));   // 3072 bytes: beyond
        ASSERT_TRUE(WaitUntil([&] { return images_closed.load(); }));
        EXPECT_EQ(image_status.code, static_cast<int>(grpc::StatusCode::INTERNAL));
        EXPECT_NE(image_status.message.find("max_image_bytes"), std::string::npos)
            << image_status.message;
        EXPECT_LE(images_received.load(), 1u);
        EXPECT_FALSE(events_closed.load());
        client.Stop();
        ASSERT_TRUE(WaitUntil([&] { return server.stats().image_clients == 0; }));
    }
}

}  // namespace
