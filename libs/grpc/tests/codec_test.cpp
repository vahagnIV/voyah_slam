// CodecTest: every event and measurement the library publishes is encoded into
// its protobuf message, serialized, parsed again and decoded; the result must
// equal the original field by field (doubles bit for bit).

#include <gtest/gtest.h>

#include <bit>
#include <cstdint>
#include <limits>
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

TEST(CodecTest, FrameTrackedRoundTrips) {
    const auto original = MakeTestFrameTracked();
    const events::EventPtr decoded = RoundTrip(*original);
    ASSERT_TRUE(decoded);
    ExpectEventEqual(*decoded, *original);
    const auto& tracked = static_cast<const TestFrameTracked&>(*decoded);
    EXPECT_EQ(tracked.stage, events::TrackingStage::Relocalization);
    EXPECT_TRUE(tracked.urgent);
    EXPECT_EQ(tracked.local_frames.size(), 3u);
}

TEST(CodecTest, InitializationMeasurementRoundTrips) {
    for (const bool binocular : {false, true}) {
        const auto original = MakeTestInitialization(binocular);
        const events::EventPtr decoded = RoundTrip(*original);
        ASSERT_TRUE(decoded) << binocular;
        ExpectEventEqual(*decoded, *original);
        EXPECT_EQ(static_cast<const TestInitialization&>(*decoded).measurement.index(),
                  binocular ? 1u : 0u);
    }
}

TEST(CodecTest, GlobalBAFinishedRoundTrips) {
    const auto original = MakeTestGlobalBA();
    const events::EventPtr decoded = RoundTrip(*original);
    ASSERT_TRUE(decoded);
    ExpectEventEqual(*decoded, *original);
}

TEST(CodecTest, LoopDetectedRoundTrips) {
    const auto original = MakeTestLoopDetected();
    const events::EventPtr decoded = RoundTrip(*original);
    ASSERT_TRUE(decoded);
    ExpectEventEqual(*decoded, *original);
    EXPECT_EQ(static_cast<const events::LoopDetected&>(*decoded).S_query_match.scale, 1.0000001);
}

TEST(CodecTest, LoopRejectedRoundTrips) {
    for (const auto kind : {events::LoopKind::Loop, events::LoopKind::Merge}) {
        for (const auto reason :
             {events::LoopRejectionReason::OutlierShare, events::LoopRejectionReason::TooFewObservations,
              events::LoopRejectionReason::EvaluationFailed, events::LoopRejectionReason::DryRun}) {
            const auto original = MakeTestLoopRejected(kind, reason);
            const events::EventPtr decoded = RoundTrip(*original);
            ASSERT_TRUE(decoded);
            ExpectEventEqual(*decoded, *original);
        }
    }
}

TEST(CodecTest, LoopCandidatesRoundTrips) {
    for (int gate = static_cast<int>(events::LoopGate::None);
         gate <= static_cast<int>(events::LoopGate::Normals); ++gate) {
        const auto original = MakeTestLoopCandidates(static_cast<events::LoopGate>(gate));
        const events::EventPtr decoded = RoundTrip(*original);
        ASSERT_TRUE(decoded) << gate;
        ExpectEventEqual(*decoded, *original);
    }
}

TEST(CodecTest, RelocalizedInMapRoundTrips) {
    const auto original = MakeTestRelocalizedInMap();
    const events::EventPtr decoded = RoundTrip(*original);
    ASSERT_TRUE(decoded);
    ExpectEventEqual(*decoded, *original);
}

TEST(CodecTest, TrackingLostRoundTrips) {
    const auto original = MakeTestTrackingLost();
    const events::EventPtr decoded = RoundTrip(*original);
    ASSERT_TRUE(decoded);
    ExpectEventEqual(*decoded, *original);
}

// Kannala-Brandt: the rebuilt model has no lookup table, so the points derived
// through Undistort agree only within a small tolerance; the keypoints and every
// other field stay bit-exact.
TEST(CodecTest, BinocularMeasurementRoundTrips) {
    const TestMeasurement original =
        MakeBinocularMeasurement(60, 8.25, true, MakeBrownConrady(), MakeKannalaBrandtWithLookup());
    ASSERT_TRUE(std::get<TestBino>(original).stereo_matched());
    detail::DistortionModelCache cache;
    const TestMeasurement decoded = RoundTripMeasurement(original, cache);
    ExpectMeasurementEqual(decoded, original, 1e-5);

    const auto& right_model = std::get<TestBino>(decoded).rig().distortion_right;
    ASSERT_TRUE(right_model);
    EXPECT_FALSE(
        static_cast<const geometry::distortion_models::KannalaBrandtDistortionModel&>(*right_model)
            .IsLookupTablePrecomputed());
    // Shared as in the producer: the rig's model is the model of the image.
    EXPECT_EQ(std::get<TestBino>(decoded).rig().distortion_left.get(),
              std::get<TestBino>(decoded).left().camera().distortion.get());
}

TEST(CodecTest, UnmatchedBinocularRoundTrips) {
    const TestMeasurement original = MakeBinocularMeasurement(25, 9.5, false);
    ASSERT_FALSE(std::get<TestBino>(original).stereo_matched());
    detail::DistortionModelCache cache;
    const TestMeasurement decoded = RoundTripMeasurement(original, cache);
    ExpectMeasurementEqual(decoded, original);
    EXPECT_FALSE(std::get<TestBino>(decoded).stereo_matched());

    v1::Measurement wire;
    detail::EncodeMeasurement(original, wire);
    EXPECT_EQ(wire.binocular().depths_size(), 0);
    EXPECT_EQ(wire.binocular().right_indices_size(), 0);
}

TEST(CodecTest, DistortionModelsAreInterned) {
    detail::DistortionModelCache cache;
    const TestMeasurement first = RoundTripMeasurement(MakeMono(10, 1.0, MakeBrownConrady()), cache);
    const TestMeasurement second = RoundTripMeasurement(MakeMono(12, 2.0, MakeBrownConrady()), cache);
    const auto different = std::make_shared<const geometry::distortion_models::BrownConradyDistortionModel>(
        0.2, -0.05, 0.001, -0.002, 0.01);
    const TestMeasurement third = RoundTripMeasurement(MakeMono(8, 3.0, different), cache);
    const TestMeasurement pinhole = RoundTripMeasurement(MakeMono(8, 4.0), cache);
    const TestMeasurement dummy = RoundTripMeasurement(
        MakeMono(8, 5.0, std::make_shared<const geometry::distortion_models::DummyDistortionModel>()),
        cache);

    const auto* model_1 = std::get<TestMono>(first).camera().distortion.get();
    const auto* model_2 = std::get<TestMono>(second).camera().distortion.get();
    const auto* model_3 = std::get<TestMono>(third).camera().distortion.get();
    ASSERT_NE(model_1, nullptr);
    EXPECT_EQ(model_1, model_2);
    EXPECT_NE(model_1, model_3);
    EXPECT_EQ(std::get<TestMono>(pinhole).camera().distortion, nullptr);
    EXPECT_NE(dynamic_cast<const geometry::distortion_models::DummyDistortionModel*>(
                  std::get<TestMono>(dummy).camera().distortion.get()),
              nullptr);
    EXPECT_EQ(cache.size(), 3u);  // Brown-Conrady x2 and Dummy; pinhole is no model
}

TEST(CodecTest, DoublesAreBitExact) {
    const double values[] = {-0.0, 4.9e-324, 1520531829.251142058,
                             std::numeric_limits<double>::max()};
    for (const double value : values) {
        // A timestamp.
        auto lost = MakeTestTrackingLost();
        lost->timestamp = value;
        ExpectEventEqual(*RoundTrip(*lost), *lost);

        // A pose entry (translation and rotation) of a global BA result.
        auto ba = MakeTestGlobalBA();
        Eigen::Matrix3d rotation = ba->frame_poses[0].second.rotation();
        rotation(1, 2) = value;
        ba->frame_poses[0].second =
            geometry::RigidTransformation(rotation, geometry::TVector3DF(value, -value, value));
        ba->point_positions[1].second.z() = value;
        ExpectEventEqual(*RoundTrip(*ba), *ba);

        // A drift residual.
        auto candidates = MakeTestLoopCandidates(events::LoopGate::Drift);
        candidates->records[0].rotation_rad = value;
        candidates->records[0].translation = value;
        candidates->records[2].log_scale = value;
        candidates->records[2].sim3_scale = value;
        ExpectEventEqual(*RoundTrip(*candidates), *candidates);
    }
    // A NaN keeps its payload.
    auto lost = MakeTestTrackingLost();
    lost->timestamp = std::bit_cast<double>(uint64_t{0x7ff8000000001234});
    ExpectEventEqual(*RoundTrip(*lost), *lost);
}

TEST(CodecTest, EmptyEventsRoundTrip) {
    // A transaction with nothing in it.
    TestTransaction empty_transaction;
    const events::EventPtr transaction = RoundTrip(empty_transaction);
    ASSERT_TRUE(transaction);
    ExpectEventEqual(*transaction, empty_transaction);
    const auto& decoded = static_cast<const TestTransaction&>(*transaction);
    EXPECT_FALSE(decoded.start_frame.has_value());
    EXPECT_FALSE(decoded.active_map.has_value());
    EXPECT_FALSE(decoded.absorbed_map.has_value());
    EXPECT_TRUE(decoded.added_frames.empty());
    EXPECT_EQ(decoded.num_new_points(), 0u);
    EXPECT_TRUE(decoded.updated_ids.empty());

    // A Frame with a zero-feature measurement, empty BoW data and no parent.
    TestTransaction with_frame;
    events::NewFrame<TestExtractor>& frame = with_frame.added_frames.emplace_back();
    frame.id = map::FrameId{1};
    frame.measurement = test::Share<TestExtractor>(MakeEmptyMono(1.0));
    const events::EventPtr framed = RoundTrip(with_frame);
    ASSERT_TRUE(framed);
    ExpectEventEqual(*framed, with_frame);
    EXPECT_FALSE(static_cast<const TestTransaction&>(*framed).added_frames[0].parent.has_value());

    // Zero-feature measurements, by value and shared.
    TestInitialization init;
    init.measurement = MakeEmptyMono(2.0);
    ExpectEventEqual(*RoundTrip(init), init);

    TestFrameTracked tracked;
    tracked.measurement = test::Share<TestExtractor>(MakeEmptyMono(3.0));
    const events::EventPtr tracked_back = RoundTrip(tracked);
    ASSERT_TRUE(tracked_back);
    ExpectEventEqual(*tracked_back, tracked);
    EXPECT_FALSE(static_cast<const TestFrameTracked&>(*tracked_back).reference_frame_id.has_value());

    events::LoopCandidates no_records;
    ExpectEventEqual(*RoundTrip(no_records), no_records);

    events::GlobalBAFinished no_poses;
    ExpectEventEqual(*RoundTrip(no_poses), no_poses);
}
