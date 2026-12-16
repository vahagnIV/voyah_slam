#ifndef VOYAHSLAM_REMOTE_MEASUREMENT_CODEC_H
#define VOYAHSLAM_REMOTE_MEASUREMENT_CODEC_H

// Private to voyah_grpc: the conversion between the library's measurements,
// their geometry and distortion models and the wire messages
// (slam_observer.proto). Decoding never asserts: it validates every size and
// count it takes from the wire first and throws DecodeError.

#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>
#include <voyahslam/defs.h>
#include <voyahslam/features/measurement.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/geometry/distortion_models/distortion_model.h>
#include <voyahslam/geometry/rigid_transformation.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>

#include "event_codec.h"

namespace voyahslam::remote::detail {

using TExtractor = features::OrbFeatureExtractor;
using TMono = features::TMonocularMeasurement<TExtractor>;
using TBino = features::TBinocularMeasurement<TExtractor>;
using TMeasurement = features::TMeasurement<TExtractor>;
using TSharedMeasurement = features::TSharedMeasurement<TExtractor>;

// The bytes of one ORB descriptor on the wire; equals the extractor's size.
inline constexpr uint64_t kDescriptorBytes = TExtractor::DescriptorSize;

// Throws DecodeError("<what>: <detail>"). `what` names the message and field, for
// example "MapTransaction.new_descriptors".
[[noreturn]] void Fail(const char* what, const std::string& detail);

// Throws DecodeError("<what>: <actual> <unit>, expected <expected>") unless the
// two counts are equal. Counts are 64-bit so that a wire count times the size
// of one element cannot wrap.
void ExpectCount(uint64_t actual, uint64_t expected, const char* what, const char* unit);

// Appends `count` doubles to a repeated double field (bit-exact).
template <typename TField>
void AssignDoubles(TField* field, const double* data, size_t count) {
    field->Reserve(static_cast<int>(count));
    for (size_t i = 0; i < count; ++i) field->Add(data[i]);
}

// Geometry values. The decoders throw DecodeError unless the message has the
// required shape (Matrix33: exactly 9 values; RigidTransform: both parts set).
void EncodeMatrix33(const geometry::TMatrix33F& matrix, v1::Matrix33& out);
[[nodiscard]] geometry::TMatrix33F DecodeMatrix33(const v1::Matrix33& in, const char* what);
void EncodeVector3(const geometry::TVector3DF& vector, v1::Vector3& out);
[[nodiscard]] geometry::TVector3DF DecodeVector3(const v1::Vector3& in);
void EncodeRigid(const geometry::RigidTransformation& transform, v1::RigidTransform& out);
[[nodiscard]] geometry::RigidTransformation DecodeRigid(const v1::RigidTransform& in,
                                                        const char* what);

// The capture time of a measurement (the left camera's for a binocular one).
[[nodiscard]] double TimestampOf(const TMeasurement& measurement);

// Throws EncodeError for a distortion model class the wire has no type for.
// Without `key.measurements` it writes the timestamp-only stub of the same kind
// (monocular or binocular); without `key.descriptors` the keypoint descriptors
// are left out and flagged.
void EncodeMeasurement(const TMeasurement& measurement, const PayloadKey& key,
                       v1::Measurement& out);
inline void EncodeMeasurement(const TMeasurement& measurement, v1::Measurement& out) {
    EncodeMeasurement(measurement, PayloadKey{}, out);
}

// Rebuilds distortion models from the wire and shares one model between equal
// ones: the key is the type and the bit patterns of the coefficients, so the
// measurements of one stream that were taken with the same calibration share one
// pointer, as they do in the producer. Pinhole is nullptr. The cache lives as
// long as one stream: the models stay alive in it.
class DistortionModelCache {
public:
    [[nodiscard]] geometry::distortion_models::TDistortionModelPtr Intern(
        const v1::DistortionModel& wire);

    [[nodiscard]] size_t size() const { return models_.size(); }

private:
    std::map<std::pair<int, std::vector<uint64_t>>, geometry::distortion_models::TDistortionModelPtr>
        models_;
};

// Throws DecodeError for malformed data. A stub becomes a measurement of its
// kind with zero features (never null).
[[nodiscard]] TMeasurement DecodeMeasurement(const v1::Measurement& in, DistortionModelCache& cache);
[[nodiscard]] TSharedMeasurement DecodeSharedMeasurement(const v1::Measurement& in,
                                                         DistortionModelCache& cache);

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_MEASUREMENT_CODEC_H
