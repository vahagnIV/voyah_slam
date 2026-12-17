#include <voyahslam/remote/image_store.h>

#include <concurrentqueue.h>

#include <array>
#include <atomic>
#include <bit>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <unordered_map>
#include <variant>
#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/events/loop_detected.h>
#include <voyahslam/events/loop_rejected.h>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/events/relocalized_in_map.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/features/orb_feature_extractor.h>

namespace voyahslam::remote {

namespace {

using Extractor = features::OrbFeatureExtractor;
constexpr size_t kNumCameras = 2;

[[nodiscard]] size_t CameraSlot(Camera camera) { return static_cast<size_t>(camera); }

// The exact bit pattern: 0.0 and -0.0 are two keys, and so is a value one ulp
// away (D-17).
[[nodiscard]] uint64_t KeyOf(double timestamp) { return std::bit_cast<uint64_t>(timestamp); }

}  // namespace

struct ImageStore::Impl {
    explicit Impl(const ImageStoreOptions& store_options) : options(store_options) {}

    // The newest images of one camera: a hash index (node based, so a returned
    // pointer survives later inserts) and the arrival order for eviction.
    struct PerCamera {
        std::unordered_map<uint64_t, ReceivedImage> images;
        std::deque<uint64_t> order;  // oldest first
    };

    // The images of one camera that Add() queued and no consumer-thread call
    // took yet, and how many they are (WR-03).
    struct Waiting {
        moodycamel::ConcurrentQueue<ReceivedImage> queue;
        std::atomic<size_t> depth{0};
    };

    // The image reader thread. At most capacity_per_camera images of a camera
    // wait (Drain would keep no more of them): beyond that the oldest is dropped.
    void Add(ReceivedImage&& image) {
        Waiting& camera = waiting[CameraSlot(image.camera)];
        if (!camera.queue.enqueue(std::move(image))) {  // allocation failure
            dropped.fetch_add(1, std::memory_order_acq_rel);
            return;
        }
        if (camera.depth.fetch_add(1, std::memory_order_acq_rel) + 1 > options.capacity_per_camera) {
            ReceivedImage oldest;
            if (camera.queue.try_dequeue(oldest)) {
                camera.depth.fetch_sub(1, std::memory_order_acq_rel);
                dropped.fetch_add(1, std::memory_order_acq_rel);
            }
        }
    }

    // Takes what Add() queued. Consumer thread.
    void Drain() {
        ReceivedImage image;
        for (size_t index = 0; index < kNumCameras; ++index) {
            Waiting& queued = waiting[index];
            PerCamera& camera = cameras[index];
            while (queued.queue.try_dequeue(image)) {
                queued.depth.fetch_sub(1, std::memory_order_acq_rel);
                const uint64_t key = KeyOf(image.timestamp);
                const auto [slot, inserted] = camera.images.try_emplace(key);
                slot->second = std::move(image);
                if (!inserted) continue;  // a repeat replaces the image in place
                camera.order.push_back(key);
                while (camera.order.size() > options.capacity_per_camera) {
                    camera.images.erase(camera.order.front());
                    camera.order.pop_front();
                }
            }
        }
    }

    // Without taking the queue: one consumer call drains once, then looks up
    // as often as it needs, so no image it already returned is evicted under it.
    const ReceivedImage* Lookup(double timestamp, Camera camera) const {
        const PerCamera& store = cameras[CameraSlot(camera)];
        const auto found = store.images.find(KeyOf(timestamp));
        return found == store.images.end() ? nullptr : &found->second;
    }

    const ReceivedImage* LookupFrame(map::FrameId frame, Camera camera) const {
        const auto known = frame_timestamps.find(frame.value);
        return known == frame_timestamps.end() ? nullptr : Lookup(known->second, camera);
    }

    ImageStoreOptions options;
    std::array<Waiting, kNumCameras> waiting;
    std::atomic<uint64_t> dropped{0};
    std::array<PerCamera, kNumCameras> cameras;               // consumer thread only
    std::unordered_map<uint32_t, double> frame_timestamps;    // consumer thread only
};

ImageStore::ImageStore(ImageStoreOptions options) {
    if (options.capacity_per_camera == 0) {
        throw std::invalid_argument(
            "voyahslam::remote::ImageStore: capacity_per_camera must be positive");
    }
    impl_ = std::make_unique<Impl>(options);
}

ImageStore::~ImageStore() = default;

void ImageStore::Add(ReceivedImage&& image) { impl_->Add(std::move(image)); }

void ImageStore::Index(const events::Event& event) {
    impl_->Drain();
    if (event.type != events::EventType::MapTransaction) return;
    const auto& transaction = static_cast<const events::MapTransaction<Extractor>&>(event);
    for (const events::NewFrame<Extractor>& frame : transaction.added_frames) {
        if (!frame.measurement) continue;
        impl_->frame_timestamps[frame.id.value] =
            std::visit([](const auto& measurement) { return measurement.timestamp(); },
                       *frame.measurement);
    }
}

const ReceivedImage* ImageStore::Find(double timestamp, Camera camera) {
    impl_->Drain();
    return impl_->Lookup(timestamp, camera);
}

const ReceivedImage* ImageStore::ImageFor(const events::FrameTracked<Extractor>& event,
                                          Camera camera) {
    impl_->Drain();
    return impl_->Lookup(event.timestamp, camera);
}

const ReceivedImage* ImageStore::ImageFor(const events::TrackingLost& event, Camera camera) {
    impl_->Drain();
    return impl_->Lookup(event.timestamp, camera);
}

const ReceivedImage* ImageStore::ImageFor(const events::RelocalizedInMap& event, Camera camera) {
    impl_->Drain();
    return impl_->Lookup(event.timestamp, camera);
}

const ReceivedImage* ImageStore::ImageFor(const events::NewFrame<Extractor>& frame,
                                          Camera camera) {
    impl_->Drain();
    if (!frame.measurement) return nullptr;
    return impl_->Lookup(std::visit([](const auto& measurement) { return measurement.timestamp(); },
                                    *frame.measurement),
                         camera);
}

const ReceivedImage* ImageStore::ImageForFrame(map::FrameId frame, Camera camera) {
    impl_->Drain();
    return impl_->LookupFrame(frame, camera);
}

uint64_t ImageStore::dropped() const { return impl_->dropped.load(std::memory_order_acquire); }

std::pair<const ReceivedImage*, const ReceivedImage*> ImageStore::ImagesFor(
    const events::LoopRejected& event, Camera camera) {
    impl_->Drain();  // once: both pointers stay valid together
    return {impl_->Lookup(event.query_timestamp, camera),
            impl_->Lookup(event.match_timestamp, camera)};
}

std::pair<const ReceivedImage*, const ReceivedImage*> ImageStore::ImagesFor(
    const events::LoopDetected& event, Camera camera) {
    impl_->Drain();
    return {impl_->LookupFrame(event.query_frame, camera),
            impl_->LookupFrame(event.match_frame, camera)};
}

}  // namespace voyahslam::remote
