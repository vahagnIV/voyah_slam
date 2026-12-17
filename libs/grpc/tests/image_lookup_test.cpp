// ImageLookupTest: ImageStore finds the camera image of an event by exact
// timestamp and camera (D-17). Images and events come on independent streams, so
// a missing image is normal.

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <thread>
#include <utility>
#include <variant>
#include <vector>
#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/events/loop_detected.h>
#include <voyahslam/events/loop_rejected.h>
#include <voyahslam/events/relocalized_in_map.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/remote/image_store.h>
#include <voyahslam/remote/stream_options.h>

#include "event_codec.h"
#include "measurement_codec.h"
#include "snapshot_builder.h"
#include "support/transaction_script.h"

using namespace voyahslam;
using remote::Camera;
using remote::ImageStore;
using remote::ReceivedImage;

namespace {

// A small gray image whose first pixel is `marker`, so a test can tell which
// image it got back.
ReceivedImage MakeImage(double timestamp, Camera camera, uint8_t marker) {
    ReceivedImage image;
    image.timestamp = timestamp;
    image.camera = camera;
    images::Image<uint8_t, 1> pixels(4, 3);
    pixels.Set(0, 0, 0, marker);
    image.image = std::move(pixels);
    return image;
}

uint8_t Marker(const ReceivedImage* image) {
    return std::get<images::Image<uint8_t, 1>>(image->image).At(0, 0, 0);
}

double TimestampOfFrame(const events::NewFrame<features::OrbFeatureExtractor>& frame) {
    return std::visit([](const auto& measurement) { return measurement.timestamp(); },
                      *frame.measurement);
}

TEST(ImageLookupTest, FindByTimestampAndCamera) {
    ImageStore store;
    store.Add(MakeImage(10.0, Camera::Left, 1));
    store.Add(MakeImage(10.0, Camera::Right, 2));  // the same timestamp, the other camera
    store.Add(MakeImage(0.0, Camera::Left, 3));
    store.Add(MakeImage(-0.0, Camera::Left, 4));  // the same value, another bit pattern

    const ReceivedImage* left = store.Find(10.0, Camera::Left);
    const ReceivedImage* right = store.Find(10.0, Camera::Right);
    ASSERT_NE(left, nullptr);
    ASSERT_NE(right, nullptr);
    EXPECT_NE(left, right);
    EXPECT_EQ(Marker(left), 1);
    EXPECT_EQ(Marker(right), 2);
    EXPECT_EQ(left->camera, Camera::Left);
    EXPECT_EQ(right->camera, Camera::Right);

    ASSERT_NE(store.Find(0.0, Camera::Left), nullptr);
    ASSERT_NE(store.Find(-0.0, Camera::Left), nullptr);
    EXPECT_EQ(Marker(store.Find(0.0, Camera::Left)), 3);
    EXPECT_EQ(Marker(store.Find(-0.0, Camera::Left)), 4);
    EXPECT_EQ(store.Find(0.0, Camera::Right), nullptr);  // only Left had it

    // One ulp away is another image.
    EXPECT_EQ(store.Find(std::nextafter(10.0, 11.0), Camera::Left), nullptr);
    EXPECT_EQ(store.Find(std::nextafter(10.0, 9.0), Camera::Left), nullptr);

    // A repeat replaces the held image instead of adding one.
    store.Add(MakeImage(10.0, Camera::Left, 9));
    EXPECT_EQ(Marker(store.Find(10.0, Camera::Left)), 9);
}

TEST(ImageLookupTest, EvictsOldestPerCamera) {
    ImageStore store(remote::ImageStoreOptions{.capacity_per_camera = 3});
    for (int i = 0; i < 5; ++i) {
        store.Add(MakeImage(100.0 + i, Camera::Left, static_cast<uint8_t>(i)));
    }
    store.Add(MakeImage(100.0, Camera::Right, 50));
    store.Add(MakeImage(101.0, Camera::Right, 51));

    EXPECT_EQ(store.Find(100.0, Camera::Left), nullptr);
    EXPECT_EQ(store.Find(101.0, Camera::Left), nullptr);
    for (int i = 2; i < 5; ++i) {
        const ReceivedImage* image = store.Find(100.0 + i, Camera::Left);
        ASSERT_NE(image, nullptr) << i;
        EXPECT_EQ(Marker(image), i);
    }
    // The Right camera has its own capacity: nothing of it was evicted.
    ASSERT_NE(store.Find(100.0, Camera::Right), nullptr);
    ASSERT_NE(store.Find(101.0, Camera::Right), nullptr);

    EXPECT_THROW(ImageStore(remote::ImageStoreOptions{.capacity_per_camera = 0}),
                 std::invalid_argument);
}

// The images waiting for a consumer-thread call are bounded too (WR-03): with
// nobody calling in, at most capacity_per_camera per camera wait, the oldest of
// a camera is dropped and counted, and the newest are found once a call comes.
TEST(ImageLookupTest, WaitingImagesAreBoundedPerCamera) {
    ImageStore store(remote::ImageStoreOptions{.capacity_per_camera = 3});
    for (int i = 0; i < 100; ++i) {
        store.Add(MakeImage(100.0 + i, Camera::Left, static_cast<uint8_t>(i)));
    }
    store.Add(MakeImage(100.0, Camera::Right, 50));
    store.Add(MakeImage(101.0, Camera::Right, 51));
    EXPECT_EQ(store.dropped(), 97u);  // the Right camera has its own bound

    EXPECT_EQ(store.Find(196.0, Camera::Left), nullptr);
    for (int i = 97; i < 100; ++i) {
        const ReceivedImage* image = store.Find(100.0 + i, Camera::Left);
        ASSERT_NE(image, nullptr) << i;
        EXPECT_EQ(Marker(image), i);
    }
    ASSERT_NE(store.Find(100.0, Camera::Right), nullptr);
    ASSERT_NE(store.Find(101.0, Camera::Right), nullptr);

    // A consumer that keeps up loses nothing at the intake.
    store.Add(MakeImage(300.0, Camera::Left, 1));
    ASSERT_NE(store.Find(300.0, Camera::Left), nullptr);
    EXPECT_EQ(store.dropped(), 97u);
}

TEST(ImageLookupTest, FrameTrackedTrackingLostRelocalizedLookup) {
    ImageStore store;
    store.Add(MakeImage(11.25, Camera::Left, 1));
    store.Add(MakeImage(12.5, Camera::Left, 2));
    store.Add(MakeImage(13.75, Camera::Left, 3));
    store.Add(MakeImage(11.25, Camera::Right, 4));

    events::FrameTracked<features::OrbFeatureExtractor> tracked;
    tracked.timestamp = 11.25;
    events::TrackingLost lost;
    lost.timestamp = 12.5;
    events::RelocalizedInMap relocalized;
    relocalized.timestamp = 13.75;

    ASSERT_NE(store.ImageFor(tracked), nullptr);
    EXPECT_EQ(Marker(store.ImageFor(tracked)), 1);
    EXPECT_EQ(Marker(store.ImageFor(tracked, Camera::Right)), 4);  // the other camera's image
    ASSERT_NE(store.ImageFor(lost), nullptr);
    EXPECT_EQ(Marker(store.ImageFor(lost)), 2);
    ASSERT_NE(store.ImageFor(relocalized), nullptr);
    EXPECT_EQ(Marker(store.ImageFor(relocalized)), 3);
    EXPECT_EQ(store.ImageFor(lost, Camera::Right), nullptr);
}

// The Frame of a stream that strips measurements (MapAndPoses) keeps its
// timestamp, and the store finds its image through it.
TEST(ImageLookupTest, NewFrameLookupViaStub) {
    remote_test::TransactionScript script(5);
    const auto original = script.NewMap(1, 3, 6);
    ASSERT_EQ(original->added_frames.size(), 3u);

    const remote::detail::PayloadKey key = remote::detail::KeyFor(
        events::EventType::MapTransaction, remote::StreamOptions::MapAndPoses());
    ASSERT_FALSE(key.measurements);
    remote::v1::Event wire;
    remote::detail::EncodeEvent(*original, 1, key, wire);
    ASSERT_TRUE(wire.map_transaction().added_frames(0).measurement().has_stub());
    remote::detail::DistortionModelCache cache;
    const events::EventPtr decoded = remote::detail::DecodeEvent(wire, cache);
    ASSERT_EQ(decoded->type, events::EventType::MapTransaction);
    const auto& transaction = static_cast<const remote_test::TestTransaction&>(*decoded);
    ASSERT_EQ(transaction.added_frames.size(), 3u);

    ImageStore store;
    for (size_t i = 0; i < 3; ++i) {
        store.Add(MakeImage(TimestampOfFrame(original->added_frames[i]), Camera::Left,
                            static_cast<uint8_t>(10 + i)));
    }
    for (size_t i = 0; i < 3; ++i) {
        const ReceivedImage* image = store.ImageFor(transaction.added_frames[i]);
        ASSERT_NE(image, nullptr) << i;
        EXPECT_EQ(Marker(image), 10 + i);
    }
    // A Frame without a measurement has no timestamp to look up.
    events::NewFrame<features::OrbFeatureExtractor> bare;
    EXPECT_EQ(store.ImageFor(bare), nullptr);
}

// FrameId to timestamp, from live transactions and from the snapshot a late
// client receives; LoopDetected carries only Frame ids.
TEST(ImageLookupTest, LoopDetectedViaFrameIndex) {
    remote_test::TransactionScript script(9);
    script.NewMap(1, 3, 6);
    script.AddKeyframe(1);
    script.AddKeyframe(1);
    std::vector<map::FrameId> ids;
    for (const auto& transaction : script.history()) {
        for (const auto& frame : transaction->added_frames) ids.push_back(frame.id);
    }
    ASSERT_GE(ids.size(), 5u);
    const map::FrameId query_frame = ids.back();
    const map::FrameId match_frame = ids.front();

    std::vector<double> timestamps;  // by Frame id value
    timestamps.assign(script.last_frame().value + 1, 0.0);
    for (const auto& transaction : script.history()) {
        for (const auto& frame : transaction->added_frames) {
            timestamps[frame.id.value] = TimestampOfFrame(frame);
        }
    }

    events::LoopDetected loop;
    loop.query_frame = query_frame;
    loop.match_frame = match_frame;

    // Live: every transaction of the history is Index()ed as it arrives.
    {
        ImageStore store;
        store.Add(MakeImage(timestamps[query_frame.value], Camera::Left, 1));
        store.Add(MakeImage(timestamps[match_frame.value], Camera::Left, 2));
        // Before the Frames are indexed there is nothing to look up.
        EXPECT_EQ(store.ImageForFrame(query_frame), nullptr);
        EXPECT_EQ(store.ImagesFor(loop).first, nullptr);
        for (const auto& transaction : script.history()) store.Index(*transaction);
        ASSERT_NE(store.ImageForFrame(query_frame), nullptr);
        EXPECT_EQ(Marker(store.ImageForFrame(query_frame)), 1);
        const auto [query, match] = store.ImagesFor(loop);
        ASSERT_NE(query, nullptr);
        ASSERT_NE(match, nullptr);
        EXPECT_EQ(Marker(query), 1);
        EXPECT_EQ(Marker(match), 2);
        // A Frame nobody indexed.
        EXPECT_EQ(store.ImageForFrame(map::FrameId{9999}), nullptr);
    }

    // Snapshot: the transactions a late client gets, through the wire with
    // measurements stripped.
    {
        ImageStore store;
        store.Add(MakeImage(timestamps[query_frame.value], Camera::Left, 3));
        store.Add(MakeImage(timestamps[match_frame.value], Camera::Left, 4));
        const remote::detail::PayloadKey key = remote::detail::KeyFor(
            events::EventType::MapTransaction, remote::StreamOptions::MapAndPoses());
        remote::detail::DistortionModelCache cache;
        for (const auto& snapshot : remote::detail::BuildSnapshot(script.reference(), {})) {
            remote::v1::Event wire;
            remote::detail::EncodeEvent(*snapshot, 1, key, wire);
            store.Index(*remote::detail::DecodeEvent(wire, cache));
        }
        const auto [query, match] = store.ImagesFor(loop);
        ASSERT_NE(query, nullptr);
        ASSERT_NE(match, nullptr);
        EXPECT_EQ(Marker(query), 3);
        EXPECT_EQ(Marker(match), 4);
    }

    // Events that are not transactions are ignored by Index().
    ImageStore store;
    events::TrackingLost lost;
    EXPECT_NO_THROW(store.Index(lost));
}

TEST(ImageLookupTest, LoopRejectedQueryAndMatch) {
    ImageStore store;
    store.Add(MakeImage(200.5, Camera::Left, 1));
    store.Add(MakeImage(150.25, Camera::Left, 2));
    events::LoopRejected rejected;
    rejected.query_timestamp = 200.5;
    rejected.match_timestamp = 150.25;
    {
        const auto [query, match] = store.ImagesFor(rejected);
        ASSERT_NE(query, nullptr);
        ASSERT_NE(match, nullptr);
        EXPECT_EQ(Marker(query), 1);
        EXPECT_EQ(Marker(match), 2);
    }
    // One of the two missing: the other is still returned.
    rejected.match_timestamp = 1.0;
    const auto [query, match] = store.ImagesFor(rejected);
    ASSERT_NE(query, nullptr);
    EXPECT_EQ(match, nullptr);
}

TEST(ImageLookupTest, MissingImageIsNotAnError) {
    ImageStore store;
    events::FrameTracked<features::OrbFeatureExtractor> tracked;
    tracked.timestamp = 5.0;
    events::TrackingLost lost;
    events::RelocalizedInMap relocalized;
    events::LoopRejected rejected;
    events::LoopDetected detected;
    EXPECT_EQ(store.Find(5.0, Camera::Left), nullptr);
    EXPECT_EQ(store.ImageFor(tracked), nullptr);
    EXPECT_EQ(store.ImageFor(lost), nullptr);
    EXPECT_EQ(store.ImageFor(relocalized), nullptr);
    EXPECT_EQ(store.ImageForFrame(map::FrameId{3}), nullptr);
    const auto rejected_pair = store.ImagesFor(rejected);
    EXPECT_EQ(rejected_pair.first, nullptr);
    EXPECT_EQ(rejected_pair.second, nullptr);
    const auto detected_pair = store.ImagesFor(detected);
    EXPECT_EQ(detected_pair.first, nullptr);
    EXPECT_EQ(detected_pair.second, nullptr);

    // An image that arrives later is found afterwards.
    store.Add(MakeImage(5.0, Camera::Left, 7));
    ASSERT_NE(store.ImageFor(tracked), nullptr);
    EXPECT_EQ(Marker(store.ImageFor(tracked)), 7);
}

// The image reader thread adds while the consumer thread looks up (no lock).
TEST(ImageLookupTest, AddFromAnotherThread) {
    constexpr int kImages = 1000;
    ImageStore store(remote::ImageStoreOptions{.capacity_per_camera = 128});
    std::atomic<bool> producer_done{false};
    std::thread producer([&] {
        for (int i = 0; i < kImages; ++i) {
            store.Add(MakeImage(1000.0 + i, Camera::Left, static_cast<uint8_t>(i & 0xFF)));
        }
        producer_done.store(true);
    });
    int next_probe = 0;
    while (!producer_done.load()) {
        // Look up what may already have arrived; a hit must be the right image.
        const ReceivedImage* image = store.Find(1000.0 + next_probe, Camera::Left);
        if (image != nullptr) EXPECT_EQ(Marker(image), next_probe & 0xFF);
        next_probe = (next_probe + 7) % kImages;
    }
    producer.join();
    // After the join the newest 128 are all found and the older ones are evicted.
    for (int i = kImages - 128; i < kImages; ++i) {
        const ReceivedImage* image = store.Find(1000.0 + i, Camera::Left);
        ASSERT_NE(image, nullptr) << i;
        EXPECT_EQ(Marker(image), i & 0xFF);
    }
    EXPECT_EQ(store.Find(1000.0, Camera::Left), nullptr);
    EXPECT_EQ(store.Find(1000.0 + kImages - 129, Camera::Left), nullptr);
}

}  // namespace
