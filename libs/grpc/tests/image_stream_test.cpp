// ImageStreamTest: camera images from PublishImage to an image client over the
// SubscribeImages stream (D-13 to D-24). Most tests use the in-process channel
// (no sockets); the own-connection test uses loopback TCP.

#include <gtest/gtest.h>

#include <concurrentqueue.h>

#include <atomic>
#include <bit>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>
#include <voyahslam/images/image.h>
#include <voyahslam/remote/image_types.h>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/observer_server.h>

#include "image_hub.h"

using namespace voyahslam;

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
    CollectingImageClient(remote::ObserverServer& server, remote::ImageStreamOptions options)
        : client_(server) {
        Start(std::move(options));
    }

    bool WaitForImages(size_t count) {
        return WaitUntil([this, count] { return image_count_.load() >= count; });
    }
    bool WaitForClosed() {
        return WaitUntil([this] { return closed_.load(); });
    }
    [[nodiscard]] size_t image_count() const { return image_count_.load(); }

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
            queue_.enqueue(std::move(image));
            image_count_.fetch_add(1);
        };
        handlers.on_closed = [this](const remote::StreamStatus& status) {
            status_ = status;
            closed_.store(true);
        };
        client_.SubscribeImages(std::move(handlers), std::move(options));
    }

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

}  // namespace
