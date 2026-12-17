// CodecValidationTest: malformed wire data never asserts or crashes. Each case
// takes a valid message from the test builders, breaks one field and expects
// DecodeError. Values such as NaN are not a protocol error and pass through,
// except where the replica relies on them (point distances).
// AtlasMirrorValidationTest: decoded values that are only wrong against the
// client's own map are rejected by AtlasMirror before it applies them.

#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <voyahslam/remote/atlas_mirror.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>

#include "event_codec.h"
#include "measurement_codec.h"
#include "support/event_equality.h"
#include "support/test_events.h"
#include "support/transaction_script.h"

using namespace voyahslam;
using namespace voyahslam::remote_test;
namespace v1 = voyahslam::remote::v1;
namespace detail = voyahslam::remote::detail;

namespace {

v1::Event Encode(const events::Event& event) {
    v1::Event wire;
    detail::EncodeEvent(event, 1, wire);
    return wire;
}

void ExpectRejected(const v1::Event& wire, const char* mentions = nullptr) {
    detail::DistortionModelCache cache;
    try {
        (void)detail::DecodeEvent(wire, cache);
        ADD_FAILURE() << "decoded a malformed message";
    } catch (const detail::DecodeError& error) {
        if (mentions != nullptr) {
            EXPECT_NE(std::string(error.what()).find(mentions), std::string::npos) << error.what();
        }
    }
}

v1::MapTransaction* Transaction(v1::Event& wire) { return wire.mutable_map_transaction(); }

v1::MonocularMeasurement* FirstMono(v1::Event& wire) {
    return Transaction(wire)->mutable_added_frames(0)->mutable_measurement()->mutable_monocular();
}

v1::BinocularMeasurement* TrackedBino(v1::Event& wire) {
    return wire.mutable_frame_tracked()->mutable_measurement()->mutable_binocular();
}

}  // namespace

TEST(CodecValidationTest, WrongDescriptorLengthIsRejected) {
    v1::Event wire = Encode(*MakeTestMapTransaction());
    FirstMono(wire)->mutable_features()->mutable_descriptors()->pop_back();
    ExpectRejected(wire, "descriptors");
}

TEST(CodecValidationTest, WrongLevelsLengthIsRejected) {
    v1::Event wire = Encode(*MakeTestMapTransaction());
    FirstMono(wire)->mutable_features()->mutable_levels()->push_back('\0');
    ExpectRejected(wire, "levels");
}

TEST(CodecValidationTest, WrongPointCountIsRejected) {
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        FirstMono(wire)->mutable_features()->set_count(51);
        ExpectRejected(wire, "distorted_points");
    }
    {
        // A count near 2^32 must not wrap a size computation.
        v1::Event wire = Encode(*MakeTestMapTransaction());
        FirstMono(wire)->mutable_features()->set_count(std::numeric_limits<uint32_t>::max());
        ExpectRejected(wire);
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        FirstMono(wire)->mutable_features()->mutable_strengths()->RemoveLast();
        ExpectRejected(wire, "strengths");
    }
}

TEST(CodecValidationTest, StereoSizesMustMatchLeftFeatures) {
    {
        v1::Event wire = Encode(*MakeTestFrameTracked());
        TrackedBino(wire)->add_depths(1.0);
        ExpectRejected(wire, "depths");
    }
    {
        v1::Event wire = Encode(*MakeTestFrameTracked());
        TrackedBino(wire)->mutable_right_indices()->RemoveLast();
        ExpectRejected(wire, "right_indices");
    }
    {
        // An index past the right image would be read by a consumer.
        v1::Event wire = Encode(*MakeTestFrameTracked());
        TrackedBino(wire)->set_right_indices(1, 1000);
        ExpectRejected(wire, "right_indices");
    }
    {
        // Not matched: the arrays must be empty.
        v1::Event wire = Encode(*MakeTestFrameTracked());
        TrackedBino(wire)->set_stereo_matched(false);
        ExpectRejected(wire, "depths");
    }
}

TEST(CodecValidationTest, MatrixMustHaveNineValues) {
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_frames(0)->mutable_t_cw()->mutable_rotation()
            ->mutable_values()->RemoveLast();
        ExpectRejected(wire, "t_cw");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        FirstMono(wire)->mutable_k()->add_values(1.0);
        ExpectRejected(wire, "k");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_frames(0)->mutable_t_cw()->clear_rotation();
        ExpectRejected(wire);
    }
}

TEST(CodecValidationTest, ColumnsMustMatchPointCount) {
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_new_normals()->mutable_values()->RemoveLast();
        ExpectRejected(wire, "new_normals");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        auto* values = Transaction(wire)->mutable_new_positions()->mutable_values();
        values->RemoveLast();
        values->RemoveLast();
        values->RemoveLast();
        ExpectRejected(wire, "new_normals");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_new_descriptors()->pop_back();
        ExpectRejected(wire, "new_descriptors");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_updated_positions()->mutable_values()->RemoveLast();
        ExpectRejected(wire, "updated_positions");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_updated_descriptors()->append("x");
        ExpectRejected(wire, "updated_descriptors");
    }
}

TEST(CodecValidationTest, DistancesMustMatchPointCount) {
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->add_new_distances(1.0);
        ExpectRejected(wire, "new_distances");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_updated_distances()->RemoveLast();
        ExpectRejected(wire, "updated_distances");
    }
}

TEST(CodecValidationTest, UnknownEnumIsRejected) {
    {
        v1::Event wire = Encode(*MakeTestFrameTracked());
        wire.mutable_frame_tracked()->set_stage(static_cast<v1::TrackingStage>(99));
        ExpectRejected(wire, "stage");
    }
    {
        v1::Event wire = Encode(*MakeTestLoopRejected(events::LoopKind::Loop,
                                                       events::LoopRejectionReason::DryRun));
        wire.mutable_loop_rejected()->set_reason(static_cast<v1::LoopRejectionReason>(-5));
        ExpectRejected(wire, "reason");
    }
    {
        v1::Event wire = Encode(*MakeTestLoopCandidates(events::LoopGate::Drift));
        wire.mutable_loop_candidates()->mutable_records(1)->set_rejected_by(
            static_cast<v1::LoopGate>(77));
        ExpectRejected(wire, "rejected_by");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        FirstMono(wire)->mutable_distortion()->set_type(static_cast<v1::DistortionType>(42));
        ExpectRejected(wire, "DistortionModel.type");
    }
}

TEST(CodecValidationTest, UnspecifiedEnumIsRejected) {
    {
        v1::Event wire = Encode(*MakeTestFrameTracked());
        wire.mutable_frame_tracked()->set_stage(v1::TRACKING_STAGE_UNSPECIFIED);
        ExpectRejected(wire, "unspecified");
    }
    {
        v1::Event wire = Encode(*MakeTestLoopRejected(events::LoopKind::Merge,
                                                       events::LoopRejectionReason::OutlierShare));
        wire.mutable_loop_rejected()->set_kind(v1::LOOP_KIND_UNSPECIFIED);
        ExpectRejected(wire, "kind");
    }
    {
        v1::Event wire = Encode(*MakeTestLoopCandidates(events::LoopGate::None));
        wire.mutable_loop_candidates()->mutable_records(0)->set_site(
            v1::LOOP_CANDIDATE_SITE_UNSPECIFIED);
        ExpectRejected(wire, "site");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        FirstMono(wire)->mutable_distortion()->set_type(v1::DISTORTION_TYPE_UNSPECIFIED);
        ExpectRejected(wire, "unspecified");
    }
}

TEST(CodecValidationTest, MissingOneofIsRejected) {
    {
        v1::Event wire;
        ExpectRejected(wire, "body");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_frames(0)->mutable_measurement()->clear_variant();
        ExpectRejected(wire, "Measurement");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_frames(0)->clear_measurement();
        ExpectRejected(wire, "measurement");
    }
}

// A stub decodes to a measurement of its kind (D-08); empty descriptors are
// accepted only with the omitted flag.
TEST(CodecValidationTest, StubIsAcceptedOnlyAsStub) {
    for (const bool binocular : {false, true}) {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        v1::MeasurementStub* stub =
            Transaction(wire)->mutable_added_frames(0)->mutable_measurement()->mutable_stub();
        stub->set_timestamp(12.5);
        stub->set_binocular(binocular);
        detail::DistortionModelCache cache;
        const events::EventPtr decoded = detail::DecodeEvent(wire, cache);
        const auto& frame = static_cast<const TestTransaction&>(*decoded).added_frames[0];
        ASSERT_TRUE(frame.measurement);
        EXPECT_EQ(frame.measurement->index(), binocular ? 1u : 0u);
    }

    // Empty keypoint descriptors for count > 0: malformed without the flag...
    v1::Event wire = Encode(*MakeTestMapTransaction());
    FirstMono(wire)->mutable_features()->mutable_descriptors()->clear();
    ExpectRejected(wire, "descriptors");
    // ... fine with it (zeros).
    FirstMono(wire)->mutable_features()->set_descriptors_omitted(true);
    detail::DistortionModelCache cache;
    ASSERT_NO_THROW((void)detail::DecodeEvent(wire, cache));
    // The flag does not excuse descriptors that are present but of a wrong size.
    FirstMono(wire)->mutable_features()->mutable_descriptors()->assign(5, 'x');
    ExpectRejected(wire, "descriptors");

    // The same for the map-point columns.
    v1::Event points = Encode(*MakeTestMapTransaction());
    Transaction(points)->mutable_new_descriptors()->clear();
    ExpectRejected(points, "new_descriptors");
    Transaction(points)->mutable_updated_descriptors()->clear();
    Transaction(points)->set_descriptors_omitted(true);
    ASSERT_NO_THROW((void)detail::DecodeEvent(points, cache));
}

TEST(CodecValidationTest, NewFrameTimestampMismatchIsRejected) {
    v1::Event wire = Encode(*MakeTestMapTransaction());
    detail::DistortionModelCache cache;
    ASSERT_NO_THROW((void)detail::DecodeEvent(wire, cache));
    // One bit off.
    const double original = Transaction(wire)->added_frames(0).timestamp();
    Transaction(wire)->mutable_added_frames(0)->set_timestamp(
        std::bit_cast<double>(std::bit_cast<uint64_t>(original) + 1));
    ExpectRejected(wire, "timestamp");
    // -0.0 and 0.0 differ by bit pattern too.
    v1::Event zero = Encode(*MakeTestMapTransaction());
    Transaction(zero)->mutable_added_frames(0)->set_timestamp(-original);
    ExpectRejected(zero, "timestamp");
}

TEST(CodecValidationTest, BinocularTimestampMismatchIsRejected) {
    v1::Event wire = Encode(*MakeTestFrameTracked());
    TrackedBino(wire)->mutable_right()->set_timestamp(TrackedBino(wire)->left().timestamp() + 0.5);
    ExpectRejected(wire, "timestamp");
}

TEST(CodecValidationTest, WrongCoefficientCountIsRejected) {
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        FirstMono(wire)->mutable_distortion()->add_coefficients(0.5);  // Brown-Conrady wants 5
        ExpectRejected(wire, "coefficients");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        auto* distortion = FirstMono(wire)->mutable_distortion();
        distortion->set_type(v1::DISTORTION_TYPE_KANNALA_BRANDT);  // wants 4, has 5
        ExpectRejected(wire, "coefficients");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        auto* distortion = FirstMono(wire)->mutable_distortion();
        distortion->set_type(v1::DISTORTION_TYPE_PINHOLE);  // wants none
        ExpectRejected(wire, "coefficients");
    }
}

TEST(CodecValidationTest, FrameAndBowStructuresMustBeConsistent) {
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_frames(0)->mutable_observed_points()->RemoveLast();
        ExpectRejected(wire, "observed_points");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_frames(0)->mutable_bow()->mutable_weights()->RemoveLast();
        ExpectRejected(wire, "weights");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_frames(0)->mutable_features()->set_offsets(3, 9999);
        ExpectRejected(wire, "offsets");
    }
    {
        v1::Event wire = Encode(*MakeTestMapTransaction());
        Transaction(wire)->mutable_added_observations(0)->set_right_index(70000);
        ExpectRejected(wire, "right_index");
    }
}

// NaN and infinity are data, not a protocol error (point distances excepted,
// see below).
TEST(CodecValidationTest, NonFiniteValuesPassThrough) {
    auto lost = MakeTestTrackingLost();
    lost->timestamp = std::numeric_limits<double>::quiet_NaN();
    detail::DistortionModelCache cache;
    const events::EventPtr decoded = detail::DecodeEvent(Encode(*lost), cache);
    ExpectEventEqual(*decoded, *lost);

    auto transaction = MakeTestMapTransaction();
    transaction->new_positions.matrix()(0, 0) = std::numeric_limits<double>::infinity();
    transaction->new_normals.matrix()(1, 1) = std::numeric_limits<double>::quiet_NaN();
    const events::EventPtr moved = detail::DecodeEvent(Encode(*transaction), cache);
    ExpectEventEqual(*moved, *transaction);
}

// A point's reference distance is finite and not negative; the replica asserts
// on it, so a wire value that is not is rejected (CR-01).
TEST(CodecValidationTest, NonFiniteOrNegativeDistancesAreRejected) {
    for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity(), -0.5}) {
        {
            v1::Event wire = Encode(*MakeTestMapTransaction());
            Transaction(wire)->set_new_distances(2, bad);
            ExpectRejected(wire, "new_distances");
        }
        {
            v1::Event wire = Encode(*MakeTestMapTransaction());
            Transaction(wire)->set_updated_distances(1, bad);
            ExpectRejected(wire, "updated_distances");
        }
    }
    // -0.0 is not negative.
    v1::Event wire = Encode(*MakeTestMapTransaction());
    Transaction(wire)->set_new_distances(0, -0.0);
    detail::DistortionModelCache cache;
    EXPECT_NO_THROW((void)detail::DecodeEvent(wire, cache));
}

// Truncated bytes and single flipped bits either fail to parse, throw
// DecodeError or decode; they never abort or crash.
TEST(CodecValidationTest, TruncatedBytesNeverCrash) {
    const v1::Event valid = Encode(*MakeTestMapTransaction());
    std::string bytes;
    ASSERT_TRUE(valid.SerializeToString(&bytes));
    ASSERT_GT(bytes.size(), 500u);
    int parse_failures = 0, rejected = 0, decoded = 0;
    const auto attempt = [&](const std::string& candidate) {
        v1::Event parsed;
        if (!parsed.ParseFromString(candidate)) {
            ++parse_failures;
            return;
        }
        detail::DistortionModelCache cache;
        try {
            (void)detail::DecodeEvent(parsed, cache);
            ++decoded;
        } catch (const detail::DecodeError&) {
            ++rejected;
        }
    };
    for (size_t length = 0; length < bytes.size(); length += 97) attempt(bytes.substr(0, length));
    for (size_t i = 0; i < 200; ++i) {
        std::string flipped = bytes;
        const size_t position = (i * 7919) % flipped.size();
        flipped[position] = static_cast<char>(flipped[position] ^ (1 << (i % 8)));
        attempt(flipped);
    }
    EXPECT_GT(parse_failures + rejected + decoded, 0);
}

// A MapTransaction whose new point range starts beyond the point slots of the
// map it applies to would make the replica resize to that id (an allocation of
// hundreds of GB for an id near 2^32): AtlasMirror rejects it before applying,
// and the map is unchanged (CR-01).
TEST(AtlasMirrorValidationTest, NewPointsBeyondTheSlotsAreRejected) {
    remote_test::TransactionScript script;
    remote::AtlasMirror mirror;
    mirror.OnEvent(script.NewMap(1, 2, 10));
    const auto slots = [&] { return mirror.atlas().map(map::MapId{1})->num_points(); };
    ASSERT_EQ(slots(), 10u);

    const auto hostile = [&](uint32_t start) {
        auto transaction = std::make_shared<TestTransaction>(*script.AddPoints(1, 2));
        transaction->new_points_start_id = map::MapPointId{start};
        return transaction;
    };
    EXPECT_THROW(mirror.OnEvent(hostile(10 + 1000)), std::runtime_error);
    EXPECT_THROW(mirror.OnEvent(hostile(0xFFFFFFF0u)), std::runtime_error);
    EXPECT_EQ(slots(), 10u);
    // Directly after the last slot is the normal case.
    EXPECT_NO_THROW(mirror.OnEvent(hostile(10)));
    EXPECT_EQ(slots(), 12u);

    // A new map has no slots yet: its points start at 0.
    auto new_map = std::make_shared<TestTransaction>(*script.NewMap(3, 1, 4));
    new_map->new_points_start_id = map::MapPointId{5};
    EXPECT_THROW(mirror.OnEvent(new_map), std::runtime_error);
    EXPECT_EQ(mirror.atlas().map(map::MapId{3}), nullptr);
}
