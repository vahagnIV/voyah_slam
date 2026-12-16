// CodecTest: every event and measurement the library publishes is encoded into
// its protobuf message, serialized, parsed again and decoded; the result must
// equal the original field by field (doubles bit for bit).

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <voyahslam/remote/v1/slam_observer.pb.h>

#include "event_codec.h"
#include "measurement_codec.h"
#include "support/event_equality.h"
#include "support/test_events.h"

using namespace voyahslam;
using namespace voyahslam::remote_test;
namespace v1 = voyahslam::remote::v1;
namespace detail = voyahslam::remote::detail;

namespace {

// Through the real wire format: serialized to bytes and parsed back.
template <typename TMessage>
TMessage ThroughBytes(const TMessage& message) {
    std::string bytes;
    if (!message.SerializeToString(&bytes)) throw std::runtime_error("SerializeToString failed");
    TMessage parsed;
    if (!parsed.ParseFromString(bytes)) throw std::runtime_error("ParseFromString failed");
    return parsed;
}

events::EventPtr RoundTrip(const events::Event& event, detail::DistortionModelCache& cache,
                           uint64_t position = 1) {
    v1::Event wire;
    detail::EncodeEvent(event, position, wire);
    EXPECT_EQ(wire.stream_position(), position);
    return detail::DecodeEvent(ThroughBytes(wire), cache);
}

events::EventPtr RoundTrip(const events::Event& event) {
    detail::DistortionModelCache cache;
    return RoundTrip(event, cache);
}

TestMeasurement RoundTripMeasurement(const TestMeasurement& measurement,
                                     detail::DistortionModelCache& cache) {
    v1::Measurement wire;
    detail::EncodeMeasurement(measurement, wire);
    return detail::DecodeMeasurement(ThroughBytes(wire), cache);
}

}  // namespace

TEST(CodecTest, MonocularMeasurementRoundTrips) {
    const TestMeasurement original = MakeMono(200, 12.5, MakeBrownConrady());
    detail::DistortionModelCache cache;
    const TestMeasurement decoded = RoundTripMeasurement(original, cache);
    ExpectMeasurementEqual(decoded, original);
    // Normalized points too, bit for bit: the decoder rebuilds them through the
    // same constructor from the same distorted points.
    const auto& a = std::get<TestMono>(decoded);
    const auto& e = std::get<TestMono>(original);
    EXPECT_EQ(a.points().cols(), 200);
    ExpectMatrixBitEqual(a.normalized_points(), e.normalized_points(), "normalized_points");
}

TEST(CodecTest, MapTransactionRoundTrips) {
    const auto original = MakeTestMapTransaction();
    detail::DistortionModelCache cache;

    v1::Event wire;
    detail::EncodeEvent(*original, 5, wire);
    // D-17: the Frame's timestamp is explicit on the wire.
    ASSERT_EQ(wire.map_transaction().added_frames_size(), 2);
    ExpectBitEqual(wire.map_transaction().added_frames(0).timestamp(), 12.5, "NewFrame.timestamp");
    ExpectBitEqual(wire.map_transaction().added_frames(1).timestamp(), 13.5, "NewFrame.timestamp");

    const events::EventPtr decoded = detail::DecodeEvent(ThroughBytes(wire), cache);
    ASSERT_TRUE(decoded);
    ExpectEventEqual(*decoded, *original);

    // The order of every vector is the producer's, not a set: spot-check the
    // ones whose element order is not sorted.
    const auto& t = static_cast<const TestTransaction&>(*decoded);
    ASSERT_EQ(t.added_frames.size(), 2u);
    EXPECT_EQ(t.added_frames[0].observed_features, (std::vector<uint32_t>{4, 2, 9, 7}));
    EXPECT_EQ(t.updated_ids, (std::vector<map::MapPointId>{map::MapPointId{2}, map::MapPointId{0}}));
    EXPECT_EQ(t.parent_changes.front().first, map::FrameId{10});
    EXPECT_EQ(t.parent_changes.back().first, map::FrameId{11});
    EXPECT_EQ(t.added_observations.size(), 6u);
    EXPECT_EQ(t.added_observations[1].right_index, 8);
    EXPECT_EQ(t.added_observations[0].right_index, -1);
}
