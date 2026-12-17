#ifndef VOYAHSLAM_REMOTE_IMAGE_STORE_H
#define VOYAHSLAM_REMOTE_IMAGE_STORE_H

// Finds the camera image of an event by timestamp (voyah_grpc, D-17). No gRPC
// or protobuf type appears here.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <voyahslam/events/event_types.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/remote/image_types.h>

namespace voyahslam::features {
class OrbFeatureExtractor;
}
namespace voyahslam::events {
template <typename TFeatureExtractor>
struct FrameTracked;
template <typename TFeatureExtractor>
struct NewFrame;
struct TrackingLost;
struct RelocalizedInMap;
struct LoopRejected;
struct LoopDetected;
}  // namespace voyahslam::events

namespace voyahslam::remote {

struct ImageStoreOptions {
    // The newest images kept per camera; older ones are evicted. At least 1.
    size_t capacity_per_camera = 64;
};

// The newest images of an ObserverClient's image stream, by (timestamp, camera):
// the image of a FrameTracked, a TrackingLost, a RelocalizedInMap, a keyframe
// (NewFrame) or the frames of a loop event.
//
// Images and events arrive on independent streams, and the server may send only
// every Nth image or only the newest of a burst (latest-only), so most events
// have no image and a lookup that finds none is normal, not an error: it
// returns nullptr. A timestamp is the exact bit pattern the app gave
// PublishImage (so 0.0 and -0.0 differ and a timestamp one ulp away is another
// image); two cameras may share one.
//
// Wiring:
//   ImageStore store;
//   image_handlers.on_image = [&](ReceivedImage&& i) { store.Add(std::move(i)); };
//   event_handlers.on_event = [&](events::EventPtr e) { store.Index(*e); ...; use store.ImageFor(...) };
//
// Threads, without a lock: Add() belongs to the thread that delivers images
// (the client's image reader thread) and hands each image over through a
// lock-free queue. Every other member belongs to one consumer thread (typically
// the event handler's), and first takes what Add() has queued. A returned
// pointer stays valid until the next call of a consumer-thread member.
//
// The FrameId to timestamp index behind ImageForFrame and ImagesFor(LoopDetected)
// is filled by Index() from the NewFrames of MapTransactions, live and snapshot
// ones (a snapshot's Frames keep their measurement timestamp even when the
// stream strips their features). Frame ids are unique within a run, so the index
// is exact; it grows with the keyframes of the run (one entry each).
class ImageStore {
public:
    explicit ImageStore(ImageStoreOptions options = {});
    ~ImageStore();
    ImageStore(const ImageStore&) = delete;
    ImageStore& operator=(const ImageStore&) = delete;

    // The image reader thread. Never blocks. An image with the timestamp and
    // camera of one already held replaces it. Until a consumer-thread call takes
    // them, at most capacity_per_camera images of a camera wait; a newer one
    // drops the oldest waiting image of its camera (counted in dropped()), so the
    // store's memory stays bounded when the consumer does not call in.
    void Add(ReceivedImage&& image);

    // Consumer thread. Records the timestamp of every NewFrame of a
    // MapTransaction; any other event is ignored.
    void Index(const events::Event& event);

    // Consumer thread. nullptr when no such image is held (never received,
    // skipped by the server, or already evicted).
    [[nodiscard]] const ReceivedImage* Find(double timestamp, Camera camera);

    [[nodiscard]] const ReceivedImage* ImageFor(
        const events::FrameTracked<features::OrbFeatureExtractor>& event,
        Camera camera = Camera::Left);
    [[nodiscard]] const ReceivedImage* ImageFor(const events::TrackingLost& event,
                                                Camera camera = Camera::Left);
    [[nodiscard]] const ReceivedImage* ImageFor(const events::RelocalizedInMap& event,
                                                Camera camera = Camera::Left);
    // Through the measurement's timestamp (kept by the stub of a stripped
    // stream).
    [[nodiscard]] const ReceivedImage* ImageFor(
        const events::NewFrame<features::OrbFeatureExtractor>& frame, Camera camera = Camera::Left);
    // nullptr also for a Frame Index() has not seen.
    [[nodiscard]] const ReceivedImage* ImageForFrame(map::FrameId frame,
                                                     Camera camera = Camera::Left);

    // Any thread. Images Add() dropped because more than capacity_per_camera
    // of their camera waited for a consumer-thread call (the oldest first), or
    // because queuing failed to allocate.
    [[nodiscard]] uint64_t dropped() const;

    // (query, match); each nullptr when not held.
    [[nodiscard]] std::pair<const ReceivedImage*, const ReceivedImage*> ImagesFor(
        const events::LoopRejected& event, Camera camera = Camera::Left);
    // Through the FrameId index: the Frames must have been Index()ed.
    [[nodiscard]] std::pair<const ReceivedImage*, const ReceivedImage*> ImagesFor(
        const events::LoopDetected& event, Camera camera = Camera::Left);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_IMAGE_STORE_H
