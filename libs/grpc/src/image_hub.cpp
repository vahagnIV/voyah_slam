#include "image_hub.h"

#include <algorithm>
#include <bit>
#include <cstring>
#include <iterator>
#include <string>
#include <thread>
#include <utility>

#include "image_codec.h"
#include "image_downscale.h"

namespace voyahslam::remote::detail {

namespace {

// Images the worker takes from the intake per pass, before it looks at new
// registrations again.
constexpr uint32_t kMaxImagesPerPass = 8;

v1::Camera ToWire(Camera camera) {
    return camera == Camera::Left ? v1::CAMERA_LEFT : v1::CAMERA_RIGHT;
}

// The distinct payload of an image message: sessions with equal keys share one
// encoded message (it carries every_nth, so that is part of the key).
struct EncodeKey {
    ImageFormat format = ImageFormat::Raw;
    uint32_t downscale = 1;
    uint32_t every_nth = 1;
    int png_level = 0;
    int jpeg_quality = 0;
    bool operator==(const EncodeKey&) const = default;
};

v1::ImageFormat FormatToWire(ImageFormat format) {
    switch (format) {
        case ImageFormat::Raw:
            return v1::IMAGE_FORMAT_RAW;
        case ImageFormat::Png:
            return v1::IMAGE_FORMAT_PNG;
        case ImageFormat::Jpeg:
            return v1::IMAGE_FORMAT_JPEG;
    }
    return v1::IMAGE_FORMAT_UNSPECIFIED;
}

// The message of `pixels` (compact), the image at the effective factor
// key.downscale of a source_width x source_height image, in the format of the
// key. Throws std::runtime_error when an encoder fails.
template <int C>
ImageMessagePtr MakeMessage(const images::Image<uint8_t, C>& pixels, const EncodeKey& key,
                            unsigned source_width, unsigned source_height, double timestamp,
                            Camera camera, uint64_t sequence) {
    auto message = std::make_shared<v1::ImageMessage>();
    message->set_timestamp(timestamp);
    message->set_camera(ToWire(camera));
    message->set_format(FormatToWire(key.format));
    message->set_width(pixels.Width());
    message->set_height(pixels.Height());
    message->set_channels(C);
    message->set_source_width(source_width);
    message->set_source_height(source_height);
    message->set_sequence(sequence);
    message->set_downscale(key.downscale);
    message->set_every_nth(key.every_nth);
    switch (key.format) {
        case ImageFormat::Raw:
            message->set_data(EncodeRaw(pixels));
            break;
        case ImageFormat::Png:
            message->set_data(EncodePng(pixels, key.png_level));
            break;
        case ImageFormat::Jpeg:
            message->set_data(EncodeJpeg(pixels, key.jpeg_quality));
            break;
    }
    return message;
}

// The box factor the image gets: the client's, but never beyond a side of the
// image (D-24), so an image smaller than k is still sent, with the factor that
// was applied.
uint32_t EffectiveDownscale(uint32_t requested, unsigned width, unsigned height) {
    return std::max<uint32_t>(1, std::min({requested, width, height}));
}

// The message of one image for one key: the downscale and the encoding run
// here, on the image worker, never on the app's thread.
ImageMessagePtr Encode(const PixelBuffer& pixels, const EncodeKey& key, double timestamp,
                       Camera camera, uint64_t sequence) {
    return std::visit(
        [&](const auto& image) {
            if (key.downscale == 1) {
                return MakeMessage(image, key, image.Width(), image.Height(), timestamp, camera,
                                   sequence);
            }
            const auto reduced = BoxDownscale(image, key.downscale);
            return MakeMessage(reduced, key, image.Width(), image.Height(), timestamp, camera,
                               sequence);
        },
        pixels);
}

}  // namespace

ImageHub::ImageHub(ImageHubOptions options) : options_(options), worker_(wake_) {}

ImageHub::~ImageHub() { Stop(); }

void ImageHub::Start() {
    worker_.Start([this] { return ProcessPending(); });
}

void ImageHub::Stop() {
    stopped_.store(true, std::memory_order_seq_cst);
    worker_.Stop();
    CloseAll();
    // Whatever is still queued is freed here: nothing reads it any more.
    Intake dropped;
    while (intake_.try_dequeue(dropped)) {
        intake_depth_.fetch_sub(1, std::memory_order_acq_rel);
    }
}

void ImageHub::Publish(double timestamp, Camera camera,
                       const images::Image<uint8_t, 1>& image) {
    PublishImpl(timestamp, camera, image);
}

void ImageHub::Publish(double timestamp, Camera camera,
                       const images::Image<uint8_t, 3>& image) {
    PublishImpl(timestamp, camera, image);
}

template <int C>
void ImageHub::PublishImpl(double timestamp, Camera camera,
                           const images::Image<uint8_t, C>& image) {
    if (stopped_.load(std::memory_order_acquire)) {
        if (!stop_warned_.exchange(true, std::memory_order_acq_rel)) {
            log_->warn("ObserverServer: PublishImage after Stop(): images are ignored");
        }
        return;
    }
    const uint64_t sequence =
        sequence_[CameraIndex(camera)].fetch_add(1, std::memory_order_acq_rel);
    if (image_sessions_.load(std::memory_order_acquire) == 0) return;
    // The app's buffer may be reused as soon as this returns, and the image may
    // be a view: a compact copy of the pixels, made here (Pitfall 12).
    images::Image<uint8_t, C> copy(image.Width(), image.Height());
    image.CopyTo(copy);
    PushBounded(Intake{sequence, timestamp, camera, PixelBuffer(std::move(copy))});
}

void ImageHub::PushBounded(Intake&& image) {
    // A place is reserved first, so the queue never holds more than the capacity;
    // when none is free the oldest queued image is dropped to make one. Nothing
    // here waits for the worker or for a client: the loop only retries while
    // another thread is between its reservation and its enqueue.
    uint32_t depth = intake_depth_.load(std::memory_order_acquire);
    while (true) {
        if (depth < options_.intake_capacity) {
            if (intake_depth_.compare_exchange_weak(depth, depth + 1, std::memory_order_acq_rel,
                                                    std::memory_order_acquire)) {
                break;
            }
            continue;  // `depth` was reloaded by the failed exchange
        }
        Intake oldest;
        if (intake_.try_dequeue(oldest)) {
            intake_depth_.fetch_sub(1, std::memory_order_acq_rel);
            intake_dropped_.fetch_add(1, std::memory_order_acq_rel);
        } else {
            std::this_thread::yield();
        }
        depth = intake_depth_.load(std::memory_order_acquire);
    }
    if (!intake_.enqueue(std::move(image))) {
        // The queue could not allocate (WR-05): the image is dropped and its
        // reserved place released, or the intake would stay full for good and
        // the loop above would spin on the app's thread.
        intake_depth_.fetch_sub(1, std::memory_order_acq_rel);
        intake_dropped_.fetch_add(1, std::memory_order_acq_rel);
        return;
    }
    intake_pushed_.fetch_add(1, std::memory_order_acq_rel);
    wake_.Notify();
}

std::shared_ptr<ImageSession> ImageHub::Register(const ImageSessionOptions& options) {
    auto session = std::make_shared<ImageSession>(
        options, next_session_id_.fetch_add(1, std::memory_order_relaxed));
    // Counted before it is queued: a Publish that follows this call copies.
    image_sessions_.fetch_add(1, std::memory_order_acq_rel);
    if (!registrations_.enqueue(session)) {
        // Could not allocate (WR-05): the stream ends at once, as a failure.
        session->failed.store(true, std::memory_order_release);
        Close(*session);
        return session;
    }
    // Pairs with the fence in CloseAll(): either CloseAll() sees this
    // registration, or the registering handler sees the server's `stopping`.
    std::atomic_thread_fence(std::memory_order_seq_cst);
    wake_.Notify();
    return session;
}

void ImageHub::Close(ImageSession& session) {
    if (session.state.exchange(ImageSession::State::Closed, std::memory_order_acq_rel) !=
        ImageSession::State::Closed) {
        image_sessions_.fetch_sub(1, std::memory_order_acq_rel);
    }
    session.wake.Notify();
    wake_.Notify();  // the worker prunes it
}

void ImageHub::Tick() {
    ticks_.fetch_add(1, std::memory_order_acq_rel);
    wake_.Notify();
}

void ImageHub::CloseAll() {
    std::atomic_thread_fence(std::memory_order_seq_cst);
    std::shared_ptr<ImageSession> registration;
    while (registrations_.try_dequeue(registration)) Close(*registration);
    for (const auto& session : sessions_) Close(*session);
    sessions_.clear();
}

bool ImageHub::ProcessPending() {
    bool did_work = false;

    std::shared_ptr<ImageSession> registration;
    while (registrations_.try_dequeue(registration)) {
        did_work = true;
        ImageSession::State expected = ImageSession::State::Registering;
        // The handler is the only other writer of `state` (it closes the session
        // when its client leaves).
        if (registration->state.compare_exchange_strong(expected, ImageSession::State::Live,
                                                        std::memory_order_acq_rel)) {
            sessions_.push_back(registration);
        }
        registration->wake.Notify();
    }

    // Stop() is looked at before every image and every encode (WR-04): a pass
    // of 8 large PNG images, each encoded once per client key, can take many
    // seconds, and Stop() joins this thread. What is left is freed by Stop().
    Intake image;
    for (uint32_t popped = 0; popped < kMaxImagesPerPass &&
                              !stopped_.load(std::memory_order_acquire) &&
                              intake_.try_dequeue(image);
         ++popped) {
        did_work = true;
        intake_depth_.fetch_sub(1, std::memory_order_acq_rel);
        NoteTimestamp(image);
        FanOut(image);
    }
    image = Intake{};

    const uint64_t ticks = ticks_.load(std::memory_order_acquire);
    if (ticks != seen_ticks_) {
        seen_ticks_ = ticks;
        for (const auto& session : sessions_) session->wake.Notify();
    }

    std::erase_if(sessions_, [](const std::shared_ptr<ImageSession>& session) {
        return session->state.load(std::memory_order_acquire) == ImageSession::State::Closed;
    });
    return did_work;
}

void ImageHub::NoteTimestamp(const Intake& image) {
    TimestampHistory& history = history_[CameraIndex(image.camera)];
    const uint64_t key = std::bit_cast<uint64_t>(image.timestamp);
    const auto known = [key](const auto& keys, size_t count) {
        return std::find(keys.begin(), keys.begin() + static_cast<std::ptrdiff_t>(count), key) !=
               keys.begin() + static_cast<std::ptrdiff_t>(count);
    };
    if (!known(history.seen, history.seen_count)) {
        history.seen[history.seen_next] = key;
        history.seen_next = (history.seen_next + 1) % TimestampHistory::kRemembered;
        history.seen_count = std::min(history.seen_count + 1, TimestampHistory::kRemembered);
        return;
    }
    // A repeat: delivered all the same, warned of once per distinct timestamp.
    if (known(history.warned, history.warned_count)) return;
    history.warned[history.warned_next] = key;
    history.warned_next = (history.warned_next + 1) % TimestampHistory::kWarned;
    history.warned_count = std::min(history.warned_count + 1, TimestampHistory::kWarned);
    log_->warn(
        "ObserverServer: image timestamp {:.9f} on the {} camera was published twice; the image "
        "identity is (timestamp, camera), so a client cannot tell the two apart (both are sent)",
        image.timestamp, image.camera == Camera::Left ? "Left" : "Right");
}

void ImageHub::FanOut(const Intake& image) {
    // One message per distinct key among the sessions this image reaches.
    struct Encoded {
        EncodeKey key;
        ImageMessagePtr message;
    };
    std::vector<Encoded> encoded;
    const size_t camera_index = CameraIndex(image.camera);
    for (const auto& session : sessions_) {
        if (session->state.load(std::memory_order_acquire) != ImageSession::State::Live) continue;
        const ImageSessionOptions& options = session->options;
        if ((options.camera_mask >> camera_index & 1U) == 0) continue;
        if (image.sequence % options.every_nth != 0) continue;
        const auto [width, height] = std::visit(
            [](const auto& pixels) { return std::pair<unsigned, unsigned>(pixels.Width(), pixels.Height()); },
            image.pixels);
        // Only the option of the chosen format is part of the key, so raw clients
        // with different PNG levels still share one message.
        const EncodeKey key{options.format, EffectiveDownscale(options.downscale, width, height),
                            options.every_nth,
                            options.format == ImageFormat::Png ? options.png_level : 0,
                            options.format == ImageFormat::Jpeg ? options.jpeg_quality : 0};
        auto known = std::ranges::find(encoded, key, &Encoded::key);
        if (known == encoded.end()) {
            if (stopped_.load(std::memory_order_acquire)) return;  // Stop() waits for us
            ImageMessagePtr message;
            try {
                message = Encode(image.pixels, key, image.timestamp, image.camera, image.sequence);
                encodes_.fetch_add(1, std::memory_order_acq_rel);
            } catch (const std::exception& error) {
                // An encoder failure costs these clients this image, never the
                // worker (and with it every other client).
                log_->error("ObserverServer: encoding an image failed: {}", error.what());
            }
            encoded.push_back({key, std::move(message)});
            known = std::prev(encoded.end());
        }
        if (!known->message) continue;
        // Latest-only: whatever the handler has not taken yet is replaced.
        if (session->slots[camera_index].exchange(known->message, std::memory_order_acq_rel)) {
            replaced_.fetch_add(1, std::memory_order_acq_rel);
        }
        session->wake.Notify();
    }
}

SessionEnd RunImageSession(ImageSession& session, const std::atomic<bool>& stopping,
                           const std::function<bool(const v1::ImageMessage&)>& write,
                           const std::function<bool()>& cancelled) {
    while (true) {
        const uint32_t seen = session.wake.Snapshot();
        if (stopping.load(std::memory_order_seq_cst)) return SessionEnd::Stopped;
        if (session.state.load(std::memory_order_acquire) == ImageSession::State::Closed) {
            return session.failed.load(std::memory_order_acquire) ? SessionEnd::Failed
                                                                  : SessionEnd::Stopped;
        }

        std::array<ImageMessagePtr, kNumCameras> pending;
        for (size_t i = 0; i < kNumCameras; ++i) {
            pending[i] = session.slots[i].exchange(nullptr, std::memory_order_acq_rel);
        }
        // The camera whose image is older goes first.
        std::ranges::sort(pending, [](const ImageMessagePtr& a, const ImageMessagePtr& b) {
            if (!a || !b) return static_cast<bool>(a) && !b;
            return a->timestamp() < b->timestamp();
        });
        for (const ImageMessagePtr& message : pending) {
            if (!message) break;
            if (!write(*message)) return SessionEnd::PeerGone;
        }
        if (cancelled()) return SessionEnd::Cancelled;
        session.wake.Wait(seen);
    }
}

}  // namespace voyahslam::remote::detail
