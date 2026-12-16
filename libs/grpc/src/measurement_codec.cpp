#include "measurement_codec.h"

#include <bit>
#include <cstring>
#include <limits>
#include <memory>
#include <variant>
#include <voyahslam/features/stereo_matches.h>
#include <voyahslam/features/stereo_rig.h>
#include <voyahslam/geometry/distortion_models/brown_conrady_distortion_model.h>
#include <voyahslam/geometry/distortion_models/dummy_distortion_model.h>
#include <voyahslam/geometry/distortion_models/kannala_brandt_distortion_model.h>

namespace voyahslam::remote::detail {

namespace {

namespace dm = geometry::distortion_models;

using TFeatures = features::ImageFeatures<TExtractor::TDescriptorScalarType, TExtractor::DescriptorSize>;

constexpr size_t kBrownConradyCoefficients = 5;
constexpr size_t kKannalaBrandtCoefficients = 4;

uint64_t Bits(double value) { return std::bit_cast<uint64_t>(value); }

void EncodeDistortion(const dm::DistortionModel* model, v1::DistortionModel& out) {
    if (model == nullptr) {
        out.set_type(v1::DISTORTION_TYPE_PINHOLE);
        return;
    }
    if (const auto* brown_conrady = dynamic_cast<const dm::BrownConradyDistortionModel*>(model)) {
        out.set_type(v1::DISTORTION_TYPE_BROWN_CONRADY);
        const auto& coefficients = brown_conrady->GetCoefficients();
        AssignDoubles(out.mutable_coefficients(), coefficients.data(), coefficients.size());
        return;
    }
    if (const auto* kannala_brandt = dynamic_cast<const dm::KannalaBrandtDistortionModel*>(model)) {
        out.set_type(v1::DISTORTION_TYPE_KANNALA_BRANDT);
        const auto& coefficients = kannala_brandt->GetCoefficients();
        AssignDoubles(out.mutable_coefficients(), coefficients.data(), coefficients.size());
        return;
    }
    if (dynamic_cast<const dm::DummyDistortionModel*>(model) != nullptr) {
        out.set_type(v1::DISTORTION_TYPE_DUMMY);
        return;
    }
    throw EncodeError("a distortion model class without a wire type");
}

void EncodeImageFeatures(const TMono& measurement, bool descriptors, v1::ImageFeatures& out) {
    // The raw keypoints (distorted pixels), not the undistorted ones: the decoder
    // rebuilds the rest through the measurement constructor, as the producer did.
    const geometry::TPoints2DF& points = measurement.distorted_points();
    const int64_t count = points.cols();
    if (measurement.strengths().size() != count || measurement.angles().size() != count ||
        measurement.descriptors().cols() != count || measurement.levels().size() != count) {
        throw EncodeError("a measurement whose feature arrays differ in length");
    }
    out.set_count(static_cast<uint32_t>(count));
    AssignDoubles(out.mutable_distorted_points(), points.data(), static_cast<size_t>(2 * count));
    AssignDoubles(out.mutable_strengths(), measurement.strengths().data(), static_cast<size_t>(count));
    AssignDoubles(out.mutable_angles(), measurement.angles().data(), static_cast<size_t>(count));
    if (descriptors) {
        const auto& matrix = measurement.descriptors();
        out.mutable_descriptors()->assign(reinterpret_cast<const char*>(matrix.data()),
                                          static_cast<size_t>(matrix.size()));
    } else {
        out.set_descriptors_omitted(true);
    }
    out.mutable_levels()->assign(reinterpret_cast<const char*>(measurement.levels().data()),
                                 static_cast<size_t>(count));
}

void EncodeMonocular(const TMono& measurement, bool descriptors, v1::MonocularMeasurement& out) {
    EncodeImageFeatures(measurement, descriptors, *out.mutable_features());
    EncodeMatrix33(measurement.K(), *out.mutable_k());
    EncodeDistortion(measurement.camera().distortion.get(), *out.mutable_distortion());
    out.set_timestamp(measurement.timestamp());
}

void EncodeBinocular(const TBino& measurement, bool descriptors, v1::BinocularMeasurement& out) {
    EncodeMonocular(measurement.left(), descriptors, *out.mutable_left());
    EncodeMonocular(measurement.right(), descriptors, *out.mutable_right());
    const features::StereoRig& rig = measurement.rig();
    v1::StereoRig* wire_rig = out.mutable_rig();
    EncodeMatrix33(rig.K_left, *wire_rig->mutable_k_left());
    EncodeMatrix33(rig.K_right, *wire_rig->mutable_k_right());
    EncodeRigid(rig.T_rl, *wire_rig->mutable_t_rl());
    wire_rig->set_baseline(rig.baseline);
    EncodeDistortion(rig.distortion_left.get(), *wire_rig->mutable_distortion_left());
    EncodeDistortion(rig.distortion_right.get(), *wire_rig->mutable_distortion_right());
    out.set_stereo_matched(measurement.stereo_matched());
    if (measurement.stereo_matched()) {
        const auto& depths = measurement.depths();
        AssignDoubles(out.mutable_depths(), depths.data(), static_cast<size_t>(depths.size()));
        const auto& right_indices = measurement.right_indices();
        out.mutable_right_indices()->Reserve(static_cast<int>(right_indices.size()));
        for (Eigen::Index i = 0; i < right_indices.size(); ++i) {
            out.mutable_right_indices()->Add(right_indices(i));
        }
    }
}

// Validates every size against the feature count before it builds anything.
TFeatures DecodeImageFeatures(const v1::ImageFeatures& in, const char* what_prefix) {
    const uint64_t count = in.count();
    const std::string prefix = what_prefix;
    ExpectCount(static_cast<uint64_t>(in.distorted_points_size()), 2 * count,
                (prefix + ".distorted_points").c_str(), "values");
    ExpectCount(static_cast<uint64_t>(in.strengths_size()), count, (prefix + ".strengths").c_str(),
                "values");
    ExpectCount(static_cast<uint64_t>(in.angles_size()), count, (prefix + ".angles").c_str(),
                "values");
    // Omitted descriptors are empty and flagged; without the flag they must fit.
    ExpectCount(in.descriptors().size(), in.descriptors_omitted() ? 0 : kDescriptorBytes * count,
                (prefix + ".descriptors").c_str(), "bytes");
    ExpectCount(in.levels().size(), count, (prefix + ".levels").c_str(), "bytes");

    const Eigen::Index n = static_cast<Eigen::Index>(count);
    geometry::TPoints2DF points(2, n);
    if (n > 0) std::memcpy(points.data(), in.distorted_points().data(), sizeof(double) * 2 * count);
    geometry::TRowVectorF strengths(n);
    if (n > 0) std::memcpy(strengths.data(), in.strengths().data(), sizeof(double) * count);
    geometry::TRowVectorF angles(n);
    if (n > 0) std::memcpy(angles.data(), in.angles().data(), sizeof(double) * count);
    TFeatures::TDescriptors descriptors = TFeatures::TDescriptors::Zero(TExtractor::DescriptorSize, n);
    if (n > 0 && !in.descriptors_omitted()) {
        std::memcpy(descriptors.data(), in.descriptors().data(), kDescriptorBytes * count);
    }
    features::TLevels levels(n);
    if (n > 0) std::memcpy(levels.data(), in.levels().data(), count);
    return TFeatures(std::move(points), std::move(strengths), std::move(angles), std::move(descriptors),
                     std::move(levels));
}

TMono DecodeMonocular(const v1::MonocularMeasurement& in, DistortionModelCache& cache) {
    TFeatures features = DecodeImageFeatures(in.features(), "MonocularMeasurement.features");
    const geometry::TMatrix33F K = DecodeMatrix33(in.k(), "MonocularMeasurement.k");
    dm::TDistortionModelPtr model = cache.Intern(in.distortion());
    return TMono(std::move(features), K, std::move(model), in.timestamp());
}

TBino DecodeBinocular(const v1::BinocularMeasurement& in, DistortionModelCache& cache) {
    TFeatures left = DecodeImageFeatures(in.left().features(), "BinocularMeasurement.left.features");
    TFeatures right = DecodeImageFeatures(in.right().features(), "BinocularMeasurement.right.features");
    if (Bits(in.left().timestamp()) != Bits(in.right().timestamp())) {
        Fail("BinocularMeasurement.right.timestamp", "differs from the left timestamp");
    }
    if (!in.has_rig()) Fail("BinocularMeasurement.rig", "missing");
    const v1::StereoRig& wire_rig = in.rig();
    features::StereoRig rig;
    rig.K_left = DecodeMatrix33(wire_rig.k_left(), "BinocularMeasurement.rig.k_left");
    rig.K_right = DecodeMatrix33(wire_rig.k_right(), "BinocularMeasurement.rig.k_right");
    rig.T_rl = DecodeRigid(wire_rig.t_rl(), "BinocularMeasurement.rig.t_rl");
    rig.baseline = wire_rig.baseline();
    rig.distortion_left = cache.Intern(wire_rig.distortion_left());
    rig.distortion_right = cache.Intern(wire_rig.distortion_right());

    TBino measurement(std::move(left), std::move(right), rig, in.left().timestamp());

    if (!in.stereo_matched()) {
        ExpectCount(static_cast<uint64_t>(in.depths_size()), 0, "BinocularMeasurement.depths",
                    "values");
        ExpectCount(static_cast<uint64_t>(in.right_indices_size()), 0,
                    "BinocularMeasurement.right_indices", "values");
        return measurement;
    }
    // The sizes are those of the rebuilt left image: the constructor drops the
    // features a producer would have dropped, so a wire count it would shrink
    // cannot match the per-feature arrays either.
    const uint64_t num_left = static_cast<uint64_t>(measurement.left().points().cols());
    const int64_t num_right = measurement.right().points().cols();
    ExpectCount(static_cast<uint64_t>(in.depths_size()), num_left, "BinocularMeasurement.depths",
                "values");
    ExpectCount(static_cast<uint64_t>(in.right_indices_size()), num_left,
                "BinocularMeasurement.right_indices", "values");
    features::StereoMatches matches;
    matches.depths.resize(static_cast<Eigen::Index>(num_left));
    matches.right_indices.resize(static_cast<Eigen::Index>(num_left));
    for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(num_left); ++i) {
        matches.depths(i) = in.depths(static_cast<int>(i));
        const int32_t right_index = in.right_indices(static_cast<int>(i));
        if (right_index < -1 || right_index >= num_right) {
            Fail("BinocularMeasurement.right_indices",
                 "entry " + std::to_string(i) + " is " + std::to_string(right_index) + " for " +
                     std::to_string(num_right) + " right features");
        }
        matches.right_indices(i) = right_index;
        if (right_index >= 0) ++matches.num_matches;
    }
    measurement.SetStereoMatches(std::move(matches));
    return measurement;
}

// A measurement of the stub's kind without features: what a replica needs of a
// Frame whose images were left out. Identity intrinsics and rig, no distortion.
TMeasurement DecodeStub(const v1::MeasurementStub& in) {
    const auto no_features = [] {
        return TFeatures(geometry::TPoints2DF::Zero(2, 0), geometry::TRowVectorF::Zero(0),
                         geometry::TRowVectorF::Zero(0),
                         TFeatures::TDescriptors::Zero(TExtractor::DescriptorSize, 0),
                         features::TLevels(0));
    };
    if (!in.binocular()) {
        return TMono(no_features(), geometry::TMatrix33F::Identity(), nullptr, in.timestamp());
    }
    features::StereoRig rig;
    rig.K_left = geometry::TMatrix33F::Identity();
    rig.K_right = geometry::TMatrix33F::Identity();
    rig.baseline = 0.0;
    return TBino(no_features(), no_features(), rig, in.timestamp());
}

}  // namespace

void Fail(const char* what, const std::string& detail) {
    throw DecodeError(std::string(what) + ": " + detail);
}

void ExpectCount(uint64_t actual, uint64_t expected, const char* what, const char* unit) {
    if (actual != expected) {
        Fail(what, std::to_string(actual) + " " + unit + ", expected " + std::to_string(expected));
    }
}

void EncodeMatrix33(const geometry::TMatrix33F& matrix, v1::Matrix33& out) {
    out.mutable_values()->Reserve(9);
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) out.add_values(matrix(row, col));
    }
}

geometry::TMatrix33F DecodeMatrix33(const v1::Matrix33& in, const char* what) {
    ExpectCount(static_cast<uint64_t>(in.values_size()), 9, what, "values");
    geometry::TMatrix33F matrix;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) matrix(row, col) = in.values(3 * row + col);
    }
    return matrix;
}

void EncodeVector3(const geometry::TVector3DF& vector, v1::Vector3& out) {
    out.set_x(vector.x());
    out.set_y(vector.y());
    out.set_z(vector.z());
}

geometry::TVector3DF DecodeVector3(const v1::Vector3& in) {
    return geometry::TVector3DF(in.x(), in.y(), in.z());
}

void EncodeRigid(const geometry::RigidTransformation& transform, v1::RigidTransform& out) {
    EncodeMatrix33(transform.rotation(), *out.mutable_rotation());
    EncodeVector3(transform.translation(), *out.mutable_translation());
}

geometry::RigidTransformation DecodeRigid(const v1::RigidTransform& in, const char* what) {
    const geometry::TMatrix33F rotation = DecodeMatrix33(in.rotation(), what);
    if (!in.has_translation()) Fail(what, "translation missing");
    return geometry::RigidTransformation(rotation, DecodeVector3(in.translation()));
}

double TimestampOf(const TMeasurement& measurement) {
    return std::visit([](const auto& variant) { return variant.timestamp(); }, measurement);
}

void EncodeMeasurement(const TMeasurement& measurement, const PayloadKey& key,
                       v1::Measurement& out) {
    if (!key.measurements) {
        v1::MeasurementStub* stub = out.mutable_stub();
        stub->set_timestamp(TimestampOf(measurement));
        stub->set_binocular(std::holds_alternative<TBino>(measurement));
        return;
    }
    if (const auto* monocular = std::get_if<TMono>(&measurement)) {
        EncodeMonocular(*monocular, key.descriptors, *out.mutable_monocular());
    } else {
        EncodeBinocular(std::get<TBino>(measurement), key.descriptors, *out.mutable_binocular());
    }
}

dm::TDistortionModelPtr DistortionModelCache::Intern(const v1::DistortionModel& wire) {
    const int type = static_cast<int>(wire.type());
    const size_t count = static_cast<size_t>(wire.coefficients_size());
    // Wire enums are open: an int switch keeps unknown numbers reachable.
    size_t expected_count = 0;
    switch (type) {
        case v1::DISTORTION_TYPE_PINHOLE:
        case v1::DISTORTION_TYPE_DUMMY:
            expected_count = 0;
            break;
        case v1::DISTORTION_TYPE_BROWN_CONRADY:
            expected_count = kBrownConradyCoefficients;
            break;
        case v1::DISTORTION_TYPE_KANNALA_BRANDT:
            expected_count = kKannalaBrandtCoefficients;
            break;
        case v1::DISTORTION_TYPE_UNSPECIFIED:
            Fail("DistortionModel.type", "unspecified");
    }
    if (type != v1::DISTORTION_TYPE_UNSPECIFIED && !v1::DistortionType_IsValid(type)) {
        Fail("DistortionModel.type", "unknown value " + std::to_string(type));
    }
    if (count != expected_count) {
        Fail("DistortionModel.coefficients",
             std::to_string(count) + " values for type " + std::to_string(type) + ", expected " +
                 std::to_string(expected_count));
    }
    if (type == v1::DISTORTION_TYPE_PINHOLE) return nullptr;

    std::vector<uint64_t> bits;
    bits.reserve(count);
    for (const double coefficient : wire.coefficients()) bits.push_back(Bits(coefficient));
    auto key = std::make_pair(type, std::move(bits));
    const auto found = models_.find(key);
    if (found != models_.end()) return found->second;

    dm::TDistortionModelPtr model;
    const auto& c = wire.coefficients();
    if (type == v1::DISTORTION_TYPE_DUMMY) {
        model = std::make_shared<const dm::DummyDistortionModel>();
    } else if (type == v1::DISTORTION_TYPE_BROWN_CONRADY) {
        model = std::make_shared<const dm::BrownConradyDistortionModel>(c[0], c[1], c[2], c[3], c[4]);
    } else {
        model = std::make_shared<const dm::KannalaBrandtDistortionModel>(
            std::vector<precision_t>(c.begin(), c.end()));
    }
    models_.emplace(std::move(key), model);
    return model;
}

TMeasurement DecodeMeasurement(const v1::Measurement& in, DistortionModelCache& cache) {
    switch (in.variant_case()) {
        case v1::Measurement::kMonocular:
            return DecodeMonocular(in.monocular(), cache);
        case v1::Measurement::kBinocular:
            return DecodeBinocular(in.binocular(), cache);
        case v1::Measurement::kStub:
            return DecodeStub(in.stub());
        case v1::Measurement::VARIANT_NOT_SET:
            Fail("Measurement.variant", "not set");
    }
    Fail("Measurement.variant", "unknown case " + std::to_string(static_cast<int>(in.variant_case())));
}

TSharedMeasurement DecodeSharedMeasurement(const v1::Measurement& in, DistortionModelCache& cache) {
    return std::make_shared<const TMeasurement>(DecodeMeasurement(in, cache));
}

}  // namespace voyahslam::remote::detail
