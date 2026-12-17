#ifndef VOYAHSLAM_REMOTE_IMAGE_HUB_H
#define VOYAHSLAM_REMOTE_IMAGE_HUB_H

// Private to voyah_grpc: the path of camera images (D-13, D-15, D-22). The app's
// thread copies a published image into a queue (only while an image client is
// connected); a dedicated worker thread (never a SLAM thread, never the event
// observer) encodes each image once per distinct client option set and puts the
// shared message into each client's latest-only slot per camera; one gRPC
// handler thread per client writes what its slots hold. It knows nothing about
// gRPC. Threads exchange data only through moodycamel::ConcurrentQueue,
// events::WakeSignal and atomics (no lock).

#include <concurrentqueue.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <variant>
#include <vector>
#include <voyahslam/events/wake_signal.h>
#include <voyahslam/events/worker_thread.h>
#include <voyahslam/images/image.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/remote/image_types.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>

#include "event_hub.h"  // SessionEnd

namespace voyahslam::remote::detail {

using ImageMessagePtr = std::shared_ptr<const v1::ImageMessage>;

inline constexpr size_t kNumCameras = 2;

[[nodiscard]] constexpr size_t CameraIndex(Camera camera) { return static_cast<size_t>(camera); }

// What one image client asked for, already validated (the wire values are
// checked by the SubscribeImages handler).
struct ImageSessionOptions {
    // Bit i: the client wants the camera with CameraIndex i.
    uint32_t camera_mask = (uint32_t{1} << kNumCameras) - 1;
    uint32_t every_nth = 1;  // at least 1
    uint32_t downscale = 2;
    ImageFormat format = ImageFormat::Raw;
    int png_level = 1;
    int jpeg_quality = 85;
};

// One image client's stream, shared by the image worker (producer) and one gRPC
// handler thread (consumer) through std::shared_ptr. The only hand-over is the
// two slots: the worker replaces a camera's slot with its newest message, the
// handler takes (exchanges with null) whatever is there, so a client that does
// not keep up gets the newest image of each camera and older ones are replaced
// (D-15).
class ImageSession {
public:
    enum class State : uint8_t {
        Registering,  // queued for the worker, not yet admitted
        Live,         // the worker fills its slots
        Closed,       // finished: nobody fills it any more
    };

    ImageSession(const ImageSessionOptions& session_options, uint32_t session_id)
        : id(session_id), options(session_options) {}

    // A small number, from 1 in order of registration; only for logs.
    const uint32_t id;
    const ImageSessionOptions options;
    std::array<AtomicSharedPtr<const v1::ImageMessage>, kNumCameras> slots;
    // Notified by the worker (a new slot content, a state change), by the
    // liveness tick and by Close; the handler thread waits on it.
    events::WakeSignal wake;
    std::atomic<State> state{State::Registering};
    // Set before `state` becomes Closed when the hub closed the session for a
    // failure (its registration could not be queued): the handler then ends
    // with SessionEnd::Failed, not Stopped.
    std::atomic<bool> failed{false};
};

struct ImageHubOptions {
    // Images the intake queue may hold (D-13). When it is full, Publish drops the
    // oldest queued image, so the app's thread never waits. At least 1.
    uint32_t intake_capacity = 8;
};

// The pixels of one published image, compact (a copy of the app's view).
using PixelBuffer = std::variant<images::Image<uint8_t, 1>, images::Image<uint8_t, 3>>;

class ImageHub {
public:
    explicit ImageHub(ImageHubOptions options = {});
    // Calls Stop().
    ~ImageHub();
    ImageHub(const ImageHub&) = delete;
    ImageHub& operator=(const ImageHub&) = delete;

    // Starts / stops the image worker. Start() twice is a no-op. Stop() closes
    // every session, notifies its handler and frees the intake queue; idempotent,
    // and terminal: Publish after it only logs once. One controlling thread.
    void Start();
    void Stop();

    // Any thread; never blocks. Counts the image in its camera's sequence; if no
    // image session exists that is all (no copy, no allocation). Otherwise the
    // pixels are copied (the app may reuse its buffer on return) and queued for
    // the worker; a full intake drops its oldest image to make room. After Stop()
    // it logs once and returns.
    void Publish(double timestamp, Camera camera, const images::Image<uint8_t, 1>& image);
    void Publish(double timestamp, Camera camera, const images::Image<uint8_t, 3>& image);

    // Any thread. The session is Registering until the worker admits it; images
    // published after this call reach it. Counts as an image client at once.
    [[nodiscard]] std::shared_ptr<ImageSession> Register(const ImageSessionOptions& options);
    // The handler's exit path: closes the session (idempotent) and stops
    // counting it.
    void Close(ImageSession& session);

    // The liveness clock (the server's ticker thread): wakes the worker, which
    // wakes every session, so a handler that waits on an idle stream looks at
    // its peer again.
    void Tick();

    // Image sessions registered and not closed.
    [[nodiscard]] uint32_t image_sessions() const {
        return image_sessions_.load(std::memory_order_acquire);
    }
    // PublishImage calls of `camera` so far (the next image's sequence).
    [[nodiscard]] uint64_t sequence(Camera camera) const {
        return sequence_[CameraIndex(camera)].load(std::memory_order_acquire);
    }
    // Images copied into the intake queue.
    [[nodiscard]] uint64_t intake_pushed() const {
        return intake_pushed_.load(std::memory_order_acquire);
    }
    // Queued images dropped at the intake bound, oldest first, and images whose
    // queuing failed to allocate.
    [[nodiscard]] uint64_t intake_dropped() const {
        return intake_dropped_.load(std::memory_order_acquire);
    }
    // Images queued for the worker now (never above ImageHubOptions::
    // intake_capacity).
    [[nodiscard]] uint32_t intake_depth() const {
        return intake_depth_.load(std::memory_order_acquire);
    }
    // Images that replaced a message the client's handler had not taken yet
    // (D-15: what a slow client never sees).
    [[nodiscard]] uint64_t replaced() const { return replaced_.load(std::memory_order_acquire); }
    // Messages encoded for the fan-out. A test hook: with the same options an
    // image is encoded once, however many sessions share it.
    [[nodiscard]] uint64_t encodes_for_testing() const {
        return encodes_.load(std::memory_order_acquire);
    }

private:
    struct Intake {
        uint64_t sequence = 0;
        double timestamp = 0.0;
        Camera camera = Camera::Left;
        PixelBuffer pixels;
    };

    template <int C>
    void PublishImpl(double timestamp, Camera camera, const images::Image<uint8_t, C>& image);
    [[nodiscard]] bool ProcessPending();
    void FanOut(const Intake& image);
    void PushBounded(Intake&& image);
    void NoteTimestamp(const Intake& image);
    void CloseAll();

    ImageHubOptions options_;
    events::WakeSignal wake_;
    events::WorkerThread worker_;
    std::array<std::atomic<uint64_t>, kNumCameras> sequence_{};
    std::atomic<uint32_t> image_sessions_{0};
    std::atomic<uint64_t> intake_pushed_{0};
    std::atomic<uint64_t> intake_dropped_{0};
    std::atomic<uint32_t> intake_depth_{0};
    std::atomic<bool> stopped_{false};
    std::atomic<bool> stop_warned_{false};
    std::atomic<uint64_t> encodes_{0};
    std::atomic<uint64_t> replaced_{0};
    std::atomic<uint64_t> ticks_{0};
    std::atomic<uint32_t> next_session_id_{1};
    moodycamel::ConcurrentQueue<Intake> intake_;
    moodycamel::ConcurrentQueue<std::shared_ptr<ImageSession>> registrations_;
    std::vector<std::shared_ptr<ImageSession>> sessions_;  // worker thread only
    // The image identity is (timestamp bit pattern, camera) (D-17): the last 64
    // timestamps per camera, to warn of a repeat, and the last 16 repeats
    // warned of, so one duplicate logs once. Worker thread only.
    struct TimestampHistory {
        static constexpr size_t kRemembered = 64;
        static constexpr size_t kWarned = 16;
        std::array<uint64_t, kRemembered> seen{};
        size_t seen_count = 0;
        size_t seen_next = 0;
        std::array<uint64_t, kWarned> warned{};
        size_t warned_count = 0;
        size_t warned_next = 0;
    };
    std::array<TimestampHistory, kNumCameras> history_;
    uint64_t seen_ticks_ = 0;                              // worker thread only
    std::shared_ptr<spdlog::logger> log_ = Logger::CreateLogger("ObserverServer");
};

// The body of a SubscribeImages handler, transport-agnostic: waits on the
// session's WakeSignal, takes what the two slots hold (the older timestamp
// first), writes it and loops. Returns when `write` returns false (PeerGone),
// `cancelled()` is true (Cancelled), `stopping` is set or the session is Closed
// (Stopped; Failed if a failure closed it). The caller registers the session first; this function checks
// `stopping` after that registration and before every wait.
SessionEnd RunImageSession(ImageSession& session, const std::atomic<bool>& stopping,
                           const std::function<bool(const v1::ImageMessage&)>& write,
                           const std::function<bool()>& cancelled);

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_IMAGE_HUB_H
