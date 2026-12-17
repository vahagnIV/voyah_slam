#ifndef VOYAHSLAM_REMOTE_TESTS_INTEGRATION_REMOTE_RUN_H
#define VOYAHSLAM_REMOTE_TESTS_INTEGRATION_REMOTE_RUN_H

// Test-only: a real SLAM run on the synthetic stereo sequence, watched through an
// ObserverServer (DESIGN "gRPC Event Observer", Testing). The run is the one of
// SlamTest.MapFollowerMirrorsMapper (libs/slam/tests/integration/slam_test.cpp):
// the surround scene that leaves its initial view, 700 points, one init frame,
// stereo_min_features 150. Its helpers live in an anonymous namespace there, so
// what is needed is repeated here.
//
// Needs <test_access.h> (TrackerTestAccess); include this header from one
// translation unit per test binary.
//
// No mutex: results cross threads through atomics and moodycamel queues.

#include <test_access.h>

#include <support/synthetic_sequence.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <voyahslam/events/subscription.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/images/image.h>
#include <voyahslam/mapping/mapper.h>
#include <voyahslam/remote/atlas_mirror.h>
#include <voyahslam/remote/image_types.h>
#include <voyahslam/remote/observer_server.h>
#include <voyahslam/slam/slam.h>

namespace voyahslam::remote_test {

using OrbSlam = slam::Slam<features::OrbFeatureExtractor>;

// SyntheticSequenceOptions::frame_interval.
constexpr double kFrameInterval = 0.05;

inline size_t FrameIndexOf(double timestamp) {
    return static_cast<size_t>(std::lround(timestamp / kFrameInterval));
}

// Polls `condition` every millisecond until it holds or `timeout` passes.
template <typename Condition>
bool WaitUntil(Condition condition, std::chrono::milliseconds timeout = std::chrono::seconds(30)) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!condition()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

// A deterministic RGB image per frame: a cheap pattern that differs from frame to
// frame and varies in x, y and channel, so a box average is not trivial.
inline images::Image<uint8_t, 3> SyntheticImage(size_t frame, uint32_t width, uint32_t height) {
    images::Image<uint8_t, 3> image(width, height);
    uint8_t* data = image.GetData();
    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            uint8_t* pixel = data + (static_cast<size_t>(y) * width + x) * 3;
            pixel[0] = static_cast<uint8_t>(frame * 7 + x * 3 + y);
            pixel[1] = static_cast<uint8_t>(frame * 13 + x + y * 5);
            pixel[2] = static_cast<uint8_t>(frame * 29 + (x ^ y));
        }
    }
    return image;
}

struct RemoteRunOptions {
    // Frames fed, from the start of the 120-frame sequence.
    size_t num_frames = 120;
    size_t init_frames = 1;
    remote::ObserverServerOptions server;
    // PublishImage of a SyntheticImage next to every Track(), with the
    // measurement's timestamp (left camera).
    bool publish_images = false;
    uint32_t image_width = 1024;
    uint32_t image_height = 1024;
};

// A Slam and an ObserverServer attached to it, fed frame by frame in the
// Tracker's lock step. Lifetimes as in the apps: the server first (destroyed
// last), then the Subscriptions, then the Slam (stopped first).
//
// Typical use: StartServer(), connect clients, StartSlam(), FeedAll(), then
// StopAndDrain() and WaitForCatchUp() for every mirror, stop the clients (their
// reader threads end), and compare with TrackerTestAccess::Atlas(slam().tracker()).
class RemoteRun {
public:
    explicit RemoteRun(RemoteRunOptions options = {})
        : options_(std::move(options)), sequence_(MakeSequence()), server_(options_.server), slam_(MakeMapperOptions()) {
        subscriptions_ = server_.Attach(slam_);
    }

    [[nodiscard]] remote::ObserverServer& server() { return server_; }
    [[nodiscard]] OrbSlam& slam() { return slam_; }
    [[nodiscard]] const test::SyntheticStereoSequence& sequence() const { return sequence_; }
    [[nodiscard]] const RemoteRunOptions& options() const { return options_; }
    [[nodiscard]] std::string target() const { return "127.0.0.1:" + std::to_string(server_.port()); }

    // Listening, before the clients connect.
    void StartServer() { server_.Start(); }
    void StartSlam() { slam_.Start(); }
    void Start() {
        StartServer();
        StartSlam();
    }

    // Feeds frame `i` (Track, then the image) and waits until it is processed:
    // the init frames until the Tracker tracks, a later frame until the Tracker
    // has processed it (tracked, lost, or forwarded for a new map), as the lock
    // step of SlamTest's RunSequence. False on a 120 s timeout.
    [[nodiscard]] bool FeedFrame(size_t i) {
        const auto& measurement = sequence_.frames[i].measurement;
        slam_.tracker().Track(measurement);
        if (options_.publish_images) {
            server_.PublishImage(measurement.timestamp(), remote::Camera::Left,
                                 SyntheticImage(i, options_.image_width, options_.image_height));
        }
        constexpr auto kTimeout = std::chrono::seconds(120);
        if (i < options_.init_frames) {
            if (i + 1 < options_.init_frames) return true;
            return WaitUntil([this] { return slam_.tracker().state() == tracking::TrackerState::Tracking; },
                             kTimeout);
        }
        return WaitUntil([this, i] { return slam_.tracker().num_processed() >= i + 1; }, kTimeout);
    }

    // Every frame of the run; `on_frame(i)` runs after frame i was processed,
    // on the calling thread, so a test can connect a client mid-run.
    [[nodiscard]] bool FeedAll(const std::function<void(size_t)>& on_frame = {}) {
        for (size_t i = 0; i < options_.num_frames; ++i) {
            if (!FeedFrame(i)) return false;
            if (on_frame) on_frame(i);
        }
        return true;
    }

    // Stops the Slam, lets the Tracker apply what the Mapper published before it
    // stopped, and waits until the observer has processed everything (its inbox
    // is empty and the stream position has not moved for 200 ms).
    [[nodiscard]] bool StopAndDrain() {
        slam_.Stop();
        return DrainAfterStop();
    }
    // The second half of StopAndDrain(), for a test that times Slam::Stop() itself.
    [[nodiscard]] bool DrainAfterStop() {
        while (tracking::TrackerTestAccess::ProcessPending(slam_.tracker())) {
        }
        uint64_t position = server_.stats().stream_position;
        auto stable_since = std::chrono::steady_clock::now();
        return WaitUntil([&] {
            const uint64_t now_position = server_.stats().stream_position;
            const auto now = std::chrono::steady_clock::now();
            if (now_position != position || server_.inbox().size_approx() != 0) {
                position = now_position;
                stable_since = now;
                return false;
            }
            return now - stable_since >= std::chrono::milliseconds(200);
        });
    }

    // Until the mirror is in sync and holds the server's final stream position
    // (the position of every event the observer processed). 30 s. After this
    // and the client's Stop(), the mirror may be read.
    [[nodiscard]] bool WaitForCatchUp(const remote::AtlasMirror& mirror) {
        return WaitUntil([&] {
            return mirror.in_sync() && mirror.stream_position() == server_.stats().stream_position;
        });
    }

private:
    static mapping::MapperOptions MakeMapperOptions() {
        mapping::MapperOptions options;
        options.initializer.stereo_min_features = 150;
        return options;
    }
    static test::SyntheticStereoSequence MakeSequence() {
        test::SyntheticStereoSequenceOptions options;
        options.trajectory.num_frames = 120;
        options.trajectory.turn_deg = 90.0;
        options.trajectory.surround_scene = true;
        // Fewer points than the mono run: Debug stereo tracking costs about
        // 0.5 s per frame at 1000 (SlamTest.StereoMapGrowsWhileLeavingInitialView).
        options.trajectory.num_points = 700;
        return test::MakeSyntheticStereoSequence(options);
    }

    RemoteRunOptions options_;
    test::SyntheticStereoSequence sequence_;
    remote::ObserverServer server_;
    std::vector<events::Subscription> subscriptions_;  // before the Slam
    OrbSlam slam_;
};

}  // namespace voyahslam::remote_test

#endif  // VOYAHSLAM_REMOTE_TESTS_INTEGRATION_REMOTE_RUN_H
