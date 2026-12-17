#include "event_codec.h"

#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/events/global_ba_finished.h>
#include <voyahslam/events/initialization_measurement.h>
#include <voyahslam/events/loop_candidates.h>
#include <voyahslam/events/loop_detected.h>
#include <voyahslam/events/loop_rejected.h>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/events/relocalized_in_map.h>
#include <voyahslam/events/tracking_lost.h>

#include "measurement_codec.h"

namespace voyahslam::remote::detail {

// The wire numbers of the event bodies are fixed in slam_observer.proto and
// never mirror events::EventType. Adding a value to EventType fails this
// assertion and, through -Werror=switch, every switch below: extend the codec,
// its tests and the proto, then update the number.
static_assert(static_cast<int>(events::EventType::TrackingLost) == 8,
              "EventType changed: extend the remote codec, its tests and slam_observer.proto");

namespace {

using TTransaction = events::MapTransaction<TExtractor>;
using TFrameTracked = events::FrameTracked<TExtractor>;
using TInitialization = events::InitializationMeasurement<TExtractor>;

uint64_t Bits(double value) { return std::bit_cast<uint64_t>(value); }

// The common fields of an event, set while the decoder still holds the mutable
// pointer (they are immutable once published); then it is handed on as const.
template <typename TEvent>
events::EventPtr Publish(std::shared_ptr<TEvent> event, const v1::Event& in) {
    event->map_id = map::MapId{in.map_id()};
    event->priority = in.priority();
    return event;
}

// ---------------------------------------------------------------------------
// Shared pieces
// ---------------------------------------------------------------------------

void EncodeColumns3(const memory::ColumnBuffer<precision_t, 3>& columns, v1::PointColumns& out) {
    const auto matrix = columns.matrix();
    AssignDoubles(out.mutable_values(), matrix.data(), static_cast<size_t>(matrix.size()));
}

void EncodeColumns1(const memory::ColumnBuffer<precision_t, 1>& columns, google::protobuf::RepeatedField<double>* out) {
    const auto matrix = columns.matrix();
    AssignDoubles(out, matrix.data(), static_cast<size_t>(matrix.size()));
}

void EncodeDescriptorColumns(const memory::ColumnBuffer<TExtractor::TDescriptorScalarType,
                                                        TExtractor::DescriptorSize>& columns,
                             std::string* out) {
    const auto matrix = columns.matrix();
    out->assign(reinterpret_cast<const char*>(matrix.data()), static_cast<size_t>(matrix.size()));
}

// The number of points that `values` (3 per point) describe.
uint64_t PointsIn(const v1::PointColumns& columns, const char* what) {
    const uint64_t values = static_cast<uint64_t>(columns.values_size());
    if (values % 3 != 0) Fail(what, std::to_string(values) + " values, not a multiple of 3");
    return values / 3;
}

struct ColumnNames {
    const char* positions;
    const char* normals;
    const char* distances;
    const char* descriptors;
};

// Checks that every column of one point set (new or updated) describes `count`
// points, before anything is allocated or a core setter is called.
void CheckColumns(uint64_t count, const v1::PointColumns& positions, const v1::PointColumns& normals,
                  int distances, const std::string& descriptors, bool descriptors_omitted,
                  const ColumnNames& names) {
    ExpectCount(PointsIn(positions, names.positions), count, names.positions, "points");
    ExpectCount(PointsIn(normals, names.normals), count, names.normals, "points");
    ExpectCount(static_cast<uint64_t>(distances), count, names.distances, "values");
    // An omitted column is empty and flagged; without the flag it must fit.
    const uint64_t expected_bytes = descriptors_omitted ? 0 : kDescriptorBytes * count;
    if (descriptors.size() != expected_bytes) {
        Fail(names.descriptors,
             std::to_string(descriptors.size()) + " bytes for " + std::to_string(count) + " points");
    }
}

// A point's reference distance is finite and not negative (-0.0 is fine): the
// replica asserts on it, so it is the one value of a point that NaN and infinity
// are not data for.
void CheckDistances(const google::protobuf::RepeatedField<double>& distances, const char* what) {
    for (int i = 0; i < distances.size(); ++i) {
        const double distance = distances.Get(i);
        if (!std::isfinite(distance) || distance < 0.0) {
            Fail(what, "value " + std::to_string(i) + " is " + std::to_string(distance) +
                           ", not a finite non-negative distance");
        }
    }
}

void CopyColumns3(const v1::PointColumns& wire, memory::ColumnBuffer<precision_t, 3>& out) {
    auto matrix = out.matrix();
    if (matrix.size() > 0) {
        std::memcpy(matrix.data(), wire.values().data(), sizeof(double) * wire.values_size());
    }
}

void CopyColumns1(const google::protobuf::RepeatedField<double>& wire,
                  memory::ColumnBuffer<precision_t, 1>& out) {
    auto matrix = out.matrix();
    if (matrix.size() > 0) std::memcpy(matrix.data(), wire.data(), sizeof(double) * wire.size());
}

void CopyDescriptorColumns(const std::string& wire,
                           memory::ColumnBuffer<TExtractor::TDescriptorScalarType,
                                                TExtractor::DescriptorSize>& out) {
    auto matrix = out.matrix();
    if (matrix.size() > 0) std::memcpy(matrix.data(), wire.data(), wire.size());
}

template <typename TIdList>
void AssignIds(const TIdList& ids, google::protobuf::RepeatedField<uint32_t>* out) {
    out->Reserve(static_cast<int>(ids.size()));
    for (const auto& id : ids) out->Add(id.value);
}

void EncodeFramePairs(const std::vector<std::pair<map::FrameId, map::FrameId>>& pairs,
                      google::protobuf::RepeatedPtrField<v1::FramePair>* out) {
    out->Reserve(static_cast<int>(pairs.size()));
    for (const auto& [first, second] : pairs) {
        v1::FramePair* pair = out->Add();
        pair->set_first(first.value);
        pair->set_second(second.value);
    }
}

void EncodeBow(const bow::BowVector& bow, v1::BowVector& out) {
    out.mutable_words()->Reserve(static_cast<int>(bow.entries.size()));
    out.mutable_weights()->Reserve(static_cast<int>(bow.entries.size()));
    for (const auto& [word, weight] : bow.entries) {
        out.add_words(word);
        out.add_weights(weight);
    }
}

bow::BowVector DecodeBow(const v1::BowVector& in) {
    ExpectCount(static_cast<uint64_t>(in.weights_size()), static_cast<uint64_t>(in.words_size()),
                "NewFrame.bow.weights", "values");
    bow::BowVector bow;
    bow.entries.reserve(static_cast<size_t>(in.words_size()));
    for (int i = 0; i < in.words_size(); ++i) bow.entries.emplace_back(in.words(i), in.weights(i));
    return bow;
}

void EncodeFeatureVector(const bow::FeatureVector& vector, v1::FeatureVector& out) {
    for (const bow::NodeId node : vector.nodes) out.add_nodes(node);
    for (const uint32_t offset : vector.offsets) out.add_offsets(offset);
    for (const uint32_t feature : vector.features) out.add_features(feature);
}

bow::FeatureVector DecodeFeatureVector(const v1::FeatureVector& in) {
    // CSR form: either nothing at all, or one more offset than nodes, ascending,
    // none past the feature list (FeaturesOf indexes with them).
    const uint64_t nodes = static_cast<uint64_t>(in.nodes_size());
    const uint64_t offsets = static_cast<uint64_t>(in.offsets_size());
    if (!(nodes == 0 && offsets == 0)) {
        ExpectCount(offsets, nodes + 1, "NewFrame.features.offsets", "values");
    }
    uint32_t previous = 0;
    for (const uint32_t offset : in.offsets()) {
        if (offset < previous || offset > static_cast<uint64_t>(in.features_size())) {
            Fail("NewFrame.features.offsets", "not ascending or past the feature list");
        }
        previous = offset;
    }
    bow::FeatureVector vector;
    vector.nodes.assign(in.nodes().begin(), in.nodes().end());
    vector.offsets.assign(in.offsets().begin(), in.offsets().end());
    vector.features.assign(in.features().begin(), in.features().end());
    return vector;
}

// ---------------------------------------------------------------------------
// MapTransaction
// ---------------------------------------------------------------------------

void EncodeNewFrame(const events::NewFrame<TExtractor>& frame, const PayloadKey& key,
                    v1::NewFrame& out) {
    out.set_id(frame.id.value);
    EncodeRigid(frame.T_cw, *out.mutable_t_cw());
    if (!frame.measurement) throw EncodeError("a NewFrame without a measurement");
    EncodeMeasurement(*frame.measurement, key, *out.mutable_measurement());
    // The Frame's own timestamp, explicitly (the left camera's for binocular),
    // so it survives a measurement stripped to a stub.
    out.set_timestamp(TimestampOf(*frame.measurement));
    if (key.observations) {
        out.mutable_observed_features()->Assign(frame.observed_features.begin(),
                                                frame.observed_features.end());
        AssignIds(frame.observed_points, out.mutable_observed_points());
    }
    if (key.bow) {
        EncodeBow(frame.bow, *out.mutable_bow());
        EncodeFeatureVector(frame.features, *out.mutable_features());
    }
    if (frame.parent) out.set_parent(frame.parent->value);
}

events::NewFrame<TExtractor> DecodeNewFrame(const v1::NewFrame& in, DistortionModelCache& cache) {
    events::NewFrame<TExtractor> frame;
    frame.id = map::FrameId{in.id()};
    frame.T_cw = DecodeRigid(in.t_cw(), "NewFrame.t_cw");
    if (!in.has_measurement()) Fail("NewFrame.measurement", "missing");
    frame.measurement = DecodeSharedMeasurement(in.measurement(), cache);
    if (Bits(in.timestamp()) != Bits(TimestampOf(*frame.measurement))) {
        Fail("NewFrame.timestamp", "differs from the measurement's timestamp");
    }
    ExpectCount(static_cast<uint64_t>(in.observed_points_size()),
                static_cast<uint64_t>(in.observed_features_size()), "NewFrame.observed_points",
                "values");
    frame.observed_features.assign(in.observed_features().begin(), in.observed_features().end());
    frame.observed_points.reserve(static_cast<size_t>(in.observed_points_size()));
    for (const uint32_t point : in.observed_points()) {
        frame.observed_points.push_back(map::MapPointId{point});
    }
    frame.bow = DecodeBow(in.bow());
    frame.features = DecodeFeatureVector(in.features());
    if (in.has_parent()) frame.parent = map::FrameId{in.parent()};
    return frame;
}

void EncodeMapTransaction(const TTransaction& t, const PayloadKey& key, v1::MapTransaction& out) {
    out.set_new_map(t.new_map);
    if (t.start_frame) out.set_start_frame(t.start_frame->value);
    out.mutable_added_frames()->Reserve(static_cast<int>(t.added_frames.size()));
    for (const auto& frame : t.added_frames) EncodeNewFrame(frame, key, *out.add_added_frames());
    out.set_descriptors_omitted(!key.descriptors);

    out.set_new_points_start_id(t.new_points_start_id.value);
    EncodeColumns3(t.new_positions, *out.mutable_new_positions());
    EncodeColumns3(t.new_normals, *out.mutable_new_normals());
    EncodeColumns1(t.new_distances, out.mutable_new_distances());
    if (key.descriptors) EncodeDescriptorColumns(t.new_descriptors, out.mutable_new_descriptors());

    if (key.observations) {
        out.mutable_added_observations()->Reserve(static_cast<int>(t.added_observations.size()));
        for (const auto& observation : t.added_observations) {
            v1::TransactionObservation* wire = out.add_added_observations();
            wire->set_frame(observation.frame.value);
            wire->set_feature(observation.feature);
            wire->set_point(observation.point.value);
            wire->set_depth(observation.depth);
            wire->set_right_index(observation.right_index);
        }
    }

    AssignIds(t.updated_ids, out.mutable_updated_ids());
    EncodeColumns3(t.updated_positions, *out.mutable_updated_positions());
    EncodeColumns3(t.updated_normals, *out.mutable_updated_normals());
    EncodeColumns1(t.updated_distances, out.mutable_updated_distances());
    if (key.descriptors) {
        EncodeDescriptorColumns(t.updated_descriptors, out.mutable_updated_descriptors());
    }

    if (key.observations) {
        for (const auto& removed : t.removed_observations) {
            v1::RemovedObservation* wire = out.add_removed_observations();
            wire->set_frame(removed.frame.value);
            wire->set_point(removed.point.value);
        }
    }
    for (const auto& replaced : t.replaced_points) {
        v1::ReplacedPoint* wire = out.add_replaced_points();
        wire->set_loser(replaced.loser.value);
        wire->set_winner(replaced.winner.value);
    }
    AssignIds(t.removed_points, out.mutable_removed_points());
    for (const auto& [frame, pose] : t.updated_poses) {
        v1::FramePose* wire = out.add_updated_poses();
        wire->set_frame(frame.value);
        EncodeRigid(pose, *wire->mutable_t_cw());
    }
    AssignIds(t.removed_frames, out.mutable_removed_frames());
    EncodeFramePairs(t.parent_changes, out.mutable_parent_changes());
    EncodeFramePairs(t.added_loop_edges, out.mutable_added_loop_edges());
    out.set_map_epoch(t.map_epoch);
    if (t.active_map) out.set_active_map(t.active_map->value);
    AssignIds(t.removed_maps, out.mutable_removed_maps());
    if (t.absorbed_map) out.set_absorbed_map(t.absorbed_map->value);
}

std::vector<std::pair<map::FrameId, map::FrameId>> DecodeFramePairs(
    const google::protobuf::RepeatedPtrField<v1::FramePair>& in) {
    std::vector<std::pair<map::FrameId, map::FrameId>> pairs;
    pairs.reserve(static_cast<size_t>(in.size()));
    for (const v1::FramePair& pair : in) {
        pairs.emplace_back(map::FrameId{pair.first()}, map::FrameId{pair.second()});
    }
    return pairs;
}

std::shared_ptr<TTransaction> DecodeMapTransaction(const v1::MapTransaction& in,
                                                    DistortionModelCache& cache) {
    auto t = std::make_shared<TTransaction>();
    t->new_map = in.new_map();
    if (in.has_start_frame()) t->start_frame = map::FrameId{in.start_frame()};
    t->added_frames.reserve(static_cast<size_t>(in.added_frames_size()));
    for (const v1::NewFrame& frame : in.added_frames()) {
        t->added_frames.push_back(DecodeNewFrame(frame, cache));
    }

    // New points: every column must describe the same number of points before
    // any of them is resized or copied.
    const uint64_t new_points = PointsIn(in.new_positions(), "MapTransaction.new_positions");
    CheckColumns(new_points, in.new_positions(), in.new_normals(), in.new_distances_size(),
                 in.new_descriptors(), in.descriptors_omitted(),
                 {"MapTransaction.new_positions", "MapTransaction.new_normals",
                  "MapTransaction.new_distances", "MapTransaction.new_descriptors"});
    CheckDistances(in.new_distances(), "MapTransaction.new_distances");
    t->new_points_start_id = map::MapPointId{in.new_points_start_id()};
    t->ResizeNewPoints(static_cast<uint32_t>(new_points));
    CopyColumns3(in.new_positions(), t->new_positions);
    CopyColumns3(in.new_normals(), t->new_normals);
    CopyColumns1(in.new_distances(), t->new_distances);
    // Omitted descriptors are zeros, never uninitialized memory.
    if (in.descriptors_omitted()) {
        t->new_descriptors.matrix().setZero();
    } else {
        CopyDescriptorColumns(in.new_descriptors(), t->new_descriptors);
    }

    t->added_observations.reserve(static_cast<size_t>(in.added_observations_size()));
    for (const v1::TransactionObservation& wire : in.added_observations()) {
        if (wire.right_index() < std::numeric_limits<int16_t>::min() ||
            wire.right_index() > std::numeric_limits<int16_t>::max()) {
            Fail("MapTransaction.added_observations.right_index",
                 std::to_string(wire.right_index()) + " does not fit 16 bits");
        }
        events::TransactionObservation observation;
        observation.frame = map::FrameId{wire.frame()};
        observation.feature = wire.feature();
        observation.point = map::MapPointId{wire.point()};
        observation.depth = wire.depth();
        observation.right_index = static_cast<int16_t>(wire.right_index());
        t->added_observations.push_back(observation);
    }

    // Updated points: updated_ids sets the count.
    const uint64_t updated_points = static_cast<uint64_t>(in.updated_ids_size());
    CheckColumns(updated_points, in.updated_positions(), in.updated_normals(),
                 in.updated_distances_size(), in.updated_descriptors(),
                 in.descriptors_omitted(),
                 {"MapTransaction.updated_positions", "MapTransaction.updated_normals",
                  "MapTransaction.updated_distances", "MapTransaction.updated_descriptors"});
    CheckDistances(in.updated_distances(), "MapTransaction.updated_distances");
    t->ResizeUpdatedPoints(static_cast<uint32_t>(updated_points));
    for (int i = 0; i < in.updated_ids_size(); ++i) {
        t->updated_ids[static_cast<size_t>(i)] = map::MapPointId{in.updated_ids(i)};
    }
    CopyColumns3(in.updated_positions(), t->updated_positions);
    CopyColumns3(in.updated_normals(), t->updated_normals);
    CopyColumns1(in.updated_distances(), t->updated_distances);
    if (in.descriptors_omitted()) {
        t->updated_descriptors.matrix().setZero();
    } else {
        CopyDescriptorColumns(in.updated_descriptors(), t->updated_descriptors);
    }

    for (const v1::RemovedObservation& wire : in.removed_observations()) {
        t->removed_observations.push_back(
            {map::FrameId{wire.frame()}, map::MapPointId{wire.point()}});
    }
    for (const v1::ReplacedPoint& wire : in.replaced_points()) {
        t->replaced_points.push_back({map::MapPointId{wire.loser()}, map::MapPointId{wire.winner()}});
    }
    for (const uint32_t id : in.removed_points()) t->removed_points.push_back(map::MapPointId{id});
    for (const v1::FramePose& wire : in.updated_poses()) {
        t->updated_poses.emplace_back(map::FrameId{wire.frame()},
                                      DecodeRigid(wire.t_cw(), "MapTransaction.updated_poses.t_cw"));
    }
    for (const uint32_t id : in.removed_frames()) t->removed_frames.push_back(map::FrameId{id});
    t->parent_changes = DecodeFramePairs(in.parent_changes());
    t->added_loop_edges = DecodeFramePairs(in.added_loop_edges());
    t->map_epoch = in.map_epoch();
    if (in.has_active_map()) t->active_map = map::MapId{in.active_map()};
    for (const uint32_t id : in.removed_maps()) t->removed_maps.push_back(map::MapId{id});
    if (in.has_absorbed_map()) t->absorbed_map = map::MapId{in.absorbed_map()};
    return t;
}

// ---------------------------------------------------------------------------
// Enums. ToWire switches over the library's enum with no default label, so a new
// enumerator is a compile error (-Werror=switch). FromWire takes the wire enum as
// an int, because a protobuf enum is open: it throws for UNSPECIFIED and for a
// number it does not know.
// ---------------------------------------------------------------------------

[[noreturn]] void UnknownEnum(const char* what, int value) {
    Fail(what, "unknown value " + std::to_string(value));
}

v1::TrackingStage ToWire(events::TrackingStage stage) {
    switch (stage) {
        case events::TrackingStage::MotionModel: return v1::TRACKING_STAGE_MOTION_MODEL;
        case events::TrackingStage::ZeroMotion: return v1::TRACKING_STAGE_ZERO_MOTION;
        case events::TrackingStage::ReferenceFrame: return v1::TRACKING_STAGE_REFERENCE_FRAME;
        case events::TrackingStage::Relocalization: return v1::TRACKING_STAGE_RELOCALIZATION;
    }
    throw EncodeError("a TrackingStage without a wire value");
}

events::TrackingStage FromWire(v1::TrackingStage stage, const char* what) {
    switch (static_cast<int>(stage)) {
        case v1::TRACKING_STAGE_MOTION_MODEL: return events::TrackingStage::MotionModel;
        case v1::TRACKING_STAGE_ZERO_MOTION: return events::TrackingStage::ZeroMotion;
        case v1::TRACKING_STAGE_REFERENCE_FRAME: return events::TrackingStage::ReferenceFrame;
        case v1::TRACKING_STAGE_RELOCALIZATION: return events::TrackingStage::Relocalization;
        case v1::TRACKING_STAGE_UNSPECIFIED: Fail(what, "unspecified");
    }
    UnknownEnum(what, static_cast<int>(stage));
}

v1::LoopKind ToWire(events::LoopKind kind) {
    switch (kind) {
        case events::LoopKind::Loop: return v1::LOOP_KIND_LOOP;
        case events::LoopKind::Merge: return v1::LOOP_KIND_MERGE;
    }
    throw EncodeError("a LoopKind without a wire value");
}

events::LoopKind FromWire(v1::LoopKind kind, const char* what) {
    switch (static_cast<int>(kind)) {
        case v1::LOOP_KIND_LOOP: return events::LoopKind::Loop;
        case v1::LOOP_KIND_MERGE: return events::LoopKind::Merge;
        case v1::LOOP_KIND_UNSPECIFIED: Fail(what, "unspecified");
    }
    UnknownEnum(what, static_cast<int>(kind));
}

v1::LoopCandidateSite ToWire(events::LoopCandidateSite site) {
    switch (site) {
        case events::LoopCandidateSite::Candidate: return v1::LOOP_CANDIDATE_SITE_CANDIDATE;
        case events::LoopCandidateSite::CovisibleConfirmation:
            return v1::LOOP_CANDIDATE_SITE_COVISIBLE_CONFIRMATION;
        case events::LoopCandidateSite::Refinement: return v1::LOOP_CANDIDATE_SITE_REFINEMENT;
    }
    throw EncodeError("a LoopCandidateSite without a wire value");
}

events::LoopCandidateSite FromWire(v1::LoopCandidateSite site, const char* what) {
    switch (static_cast<int>(site)) {
        case v1::LOOP_CANDIDATE_SITE_CANDIDATE: return events::LoopCandidateSite::Candidate;
        case v1::LOOP_CANDIDATE_SITE_COVISIBLE_CONFIRMATION:
            return events::LoopCandidateSite::CovisibleConfirmation;
        case v1::LOOP_CANDIDATE_SITE_REFINEMENT: return events::LoopCandidateSite::Refinement;
        case v1::LOOP_CANDIDATE_SITE_UNSPECIFIED: Fail(what, "unspecified");
    }
    UnknownEnum(what, static_cast<int>(site));
}

v1::LoopGate ToWire(events::LoopGate gate) {
    switch (gate) {
        case events::LoopGate::None: return v1::LOOP_GATE_NONE;
        case events::LoopGate::NearQuery: return v1::LOOP_GATE_NEAR_QUERY;
        case events::LoopGate::BowMatches: return v1::LOOP_GATE_BOW_MATCHES;
        case events::LoopGate::Ransac: return v1::LOOP_GATE_RANSAC;
        case events::LoopGate::CoarseProjection: return v1::LOOP_GATE_COARSE_PROJECTION;
        case events::LoopGate::Optimized: return v1::LOOP_GATE_OPTIMIZED;
        case events::LoopGate::Projection: return v1::LOOP_GATE_PROJECTION;
        case events::LoopGate::Drift: return v1::LOOP_GATE_DRIFT;
        case events::LoopGate::Normals: return v1::LOOP_GATE_NORMALS;
    }
    throw EncodeError("a LoopGate without a wire value");
}

events::LoopGate FromWire(v1::LoopGate gate, const char* what) {
    switch (static_cast<int>(gate)) {
        case v1::LOOP_GATE_NONE: return events::LoopGate::None;
        case v1::LOOP_GATE_NEAR_QUERY: return events::LoopGate::NearQuery;
        case v1::LOOP_GATE_BOW_MATCHES: return events::LoopGate::BowMatches;
        case v1::LOOP_GATE_RANSAC: return events::LoopGate::Ransac;
        case v1::LOOP_GATE_COARSE_PROJECTION: return events::LoopGate::CoarseProjection;
        case v1::LOOP_GATE_OPTIMIZED: return events::LoopGate::Optimized;
        case v1::LOOP_GATE_PROJECTION: return events::LoopGate::Projection;
        case v1::LOOP_GATE_DRIFT: return events::LoopGate::Drift;
        case v1::LOOP_GATE_NORMALS: return events::LoopGate::Normals;
        case v1::LOOP_GATE_UNSPECIFIED: Fail(what, "unspecified");
    }
    UnknownEnum(what, static_cast<int>(gate));
}

v1::LoopRejectionReason ToWire(events::LoopRejectionReason reason) {
    switch (reason) {
        case events::LoopRejectionReason::OutlierShare: return v1::LOOP_REJECTION_REASON_OUTLIER_SHARE;
        case events::LoopRejectionReason::TooFewObservations:
            return v1::LOOP_REJECTION_REASON_TOO_FEW_OBSERVATIONS;
        case events::LoopRejectionReason::EvaluationFailed:
            return v1::LOOP_REJECTION_REASON_EVALUATION_FAILED;
        case events::LoopRejectionReason::DryRun: return v1::LOOP_REJECTION_REASON_DRY_RUN;
    }
    throw EncodeError("a LoopRejectionReason without a wire value");
}

events::LoopRejectionReason FromWire(v1::LoopRejectionReason reason, const char* what) {
    switch (static_cast<int>(reason)) {
        case v1::LOOP_REJECTION_REASON_OUTLIER_SHARE: return events::LoopRejectionReason::OutlierShare;
        case v1::LOOP_REJECTION_REASON_TOO_FEW_OBSERVATIONS:
            return events::LoopRejectionReason::TooFewObservations;
        case v1::LOOP_REJECTION_REASON_EVALUATION_FAILED:
            return events::LoopRejectionReason::EvaluationFailed;
        case v1::LOOP_REJECTION_REASON_DRY_RUN: return events::LoopRejectionReason::DryRun;
        case v1::LOOP_REJECTION_REASON_UNSPECIFIED: Fail(what, "unspecified");
    }
    UnknownEnum(what, static_cast<int>(reason));
}

// ---------------------------------------------------------------------------
// The other events
// ---------------------------------------------------------------------------

void EncodeFrameTracked(const TFrameTracked& t, const PayloadKey& key, v1::FrameTracked& out) {
    out.set_timestamp(t.timestamp);
    EncodeRigid(t.pose, *out.mutable_pose());
    if (!t.measurement) throw EncodeError("a FrameTracked without a measurement");
    EncodeMeasurement(*t.measurement, key, *out.mutable_measurement());
    if (key.observations) {
        out.mutable_observed_features()->Assign(t.observed_features.begin(),
                                                t.observed_features.end());
        AssignIds(t.observed_points, out.mutable_observed_points());
        AssignIds(t.visible_points, out.mutable_visible_points());
    }
    if (t.reference_frame_id) out.set_reference_frame_id(t.reference_frame_id->value);
    AssignIds(t.local_frames, out.mutable_local_frames());
    out.set_stage(ToWire(t.stage));
    out.set_num_matches(t.num_matches);
    out.set_num_inliers(t.num_inliers);
    out.set_urgent(t.urgent);
    out.set_map_epoch(t.map_epoch);
}

std::shared_ptr<TFrameTracked> DecodeFrameTracked(const v1::FrameTracked& in,
                                                  DistortionModelCache& cache) {
    auto t = std::make_shared<TFrameTracked>();
    t->timestamp = in.timestamp();
    t->pose = DecodeRigid(in.pose(), "FrameTracked.pose");
    if (!in.has_measurement()) Fail("FrameTracked.measurement", "missing");
    t->measurement = DecodeSharedMeasurement(in.measurement(), cache);
    ExpectCount(static_cast<uint64_t>(in.observed_points_size()),
                static_cast<uint64_t>(in.observed_features_size()), "FrameTracked.observed_points",
                "values");
    t->observed_features.assign(in.observed_features().begin(), in.observed_features().end());
    for (const uint32_t id : in.observed_points()) t->observed_points.push_back(map::MapPointId{id});
    for (const uint32_t id : in.visible_points()) t->visible_points.push_back(map::MapPointId{id});
    if (in.has_reference_frame_id()) t->reference_frame_id = map::FrameId{in.reference_frame_id()};
    for (const uint32_t id : in.local_frames()) t->local_frames.push_back(map::FrameId{id});
    t->stage = FromWire(in.stage(), "FrameTracked.stage");
    t->num_matches = in.num_matches();
    t->num_inliers = in.num_inliers();
    t->urgent = in.urgent();
    t->map_epoch = in.map_epoch();
    return t;
}

void EncodeSim3(const geometry::Sim3& S, v1::Sim3& out) {
    out.set_scale(S.scale);
    EncodeMatrix33(S.R, *out.mutable_rotation());
    EncodeVector3(S.t, *out.mutable_translation());
}

geometry::Sim3 DecodeSim3(const v1::Sim3& in) {
    geometry::Sim3 S;
    S.scale = in.scale();
    S.R = DecodeMatrix33(in.rotation(), "LoopDetected.s_query_match.rotation");
    if (!in.has_translation()) Fail("LoopDetected.s_query_match.translation", "missing");
    S.t = DecodeVector3(in.translation());
    return S;
}

void EncodeLoopDetected(const events::LoopDetected& t, v1::LoopDetected& out) {
    out.set_query_map_id(t.query_map_id.value);
    out.set_match_map_id(t.match_map_id.value);
    out.set_query_frame(t.query_frame.value);
    out.set_match_frame(t.match_frame.value);
    EncodeSim3(t.S_query_match, *out.mutable_s_query_match());
    out.mutable_matched_points()->Reserve(static_cast<int>(t.matched_points.size()));
    for (const auto& [query_point, match_point] : t.matched_points) {
        v1::PointPair* pair = out.add_matched_points();
        pair->set_first(query_point.value);
        pair->set_second(match_point.value);
    }
}

std::shared_ptr<events::LoopDetected> DecodeLoopDetected(const v1::LoopDetected& in) {
    auto t = std::make_shared<events::LoopDetected>();
    t->query_map_id = map::MapId{in.query_map_id()};
    t->match_map_id = map::MapId{in.match_map_id()};
    t->query_frame = map::FrameId{in.query_frame()};
    t->match_frame = map::FrameId{in.match_frame()};
    t->S_query_match = DecodeSim3(in.s_query_match());
    t->matched_points.reserve(static_cast<size_t>(in.matched_points_size()));
    for (const v1::PointPair& pair : in.matched_points()) {
        t->matched_points.emplace_back(map::MapPointId{pair.first()}, map::MapPointId{pair.second()});
    }
    return t;
}

void EncodeLoopRejected(const events::LoopRejected& t, v1::LoopRejected& out) {
    out.set_query_map_id(t.query_map_id.value);
    out.set_match_map_id(t.match_map_id.value);
    out.set_query_frame(t.query_frame.value);
    out.set_match_frame(t.match_frame.value);
    out.set_query_timestamp(t.query_timestamp);
    out.set_match_timestamp(t.match_timestamp);
    out.set_kind(ToWire(t.kind));
    out.set_reason(ToWire(t.reason));
    out.set_outlier_share(t.outlier_share);
    out.set_outlier_share_before(t.outlier_share_before);
    out.set_max_outlier_share(t.max_outlier_share);
    out.set_num_observations(t.num_observations);
    out.set_evaluated(t.evaluated);
}

std::shared_ptr<events::LoopRejected> DecodeLoopRejected(const v1::LoopRejected& in) {
    auto t = std::make_shared<events::LoopRejected>();
    t->query_map_id = map::MapId{in.query_map_id()};
    t->match_map_id = map::MapId{in.match_map_id()};
    t->query_frame = map::FrameId{in.query_frame()};
    t->match_frame = map::FrameId{in.match_frame()};
    t->query_timestamp = in.query_timestamp();
    t->match_timestamp = in.match_timestamp();
    t->kind = FromWire(in.kind(), "LoopRejected.kind");
    t->reason = FromWire(in.reason(), "LoopRejected.reason");
    t->outlier_share = in.outlier_share();
    t->outlier_share_before = in.outlier_share_before();
    t->max_outlier_share = in.max_outlier_share();
    t->num_observations = in.num_observations();
    t->evaluated = in.evaluated();
    return t;
}

void EncodeLoopCandidates(const events::LoopCandidates& t, v1::LoopCandidates& out) {
    out.set_query_map_id(t.query_map_id.value);
    out.set_query_frame(t.query_frame.value);
    out.set_query_timestamp(t.query_timestamp);
    out.mutable_records()->Reserve(static_cast<int>(t.records.size()));
    for (const events::LoopCandidateRecord& record : t.records) {
        v1::LoopCandidateRecord* wire = out.add_records();
        wire->set_match_map_id(record.match_map_id.value);
        wire->set_match_frame(record.match_frame.value);
        wire->set_match_timestamp(record.match_timestamp);
        wire->set_confirming_frame(record.confirming_frame.value);
        wire->set_kind(ToWire(record.kind));
        wire->set_site(ToWire(record.site));
        wire->set_rejected_by(ToWire(record.rejected_by));
        wire->set_bow_matches(record.bow_matches);
        wire->set_ransac_inliers(record.ransac_inliers);
        wire->set_coarse_projection(record.coarse_projection);
        wire->set_optimized_inliers(record.optimized_inliers);
        wire->set_projection_matches(record.projection_matches);
        wire->set_normal_pairs(record.normal_pairs);
        wire->set_normal_disagreement(record.normal_disagreement);
        wire->set_has_drift(record.has_drift);
        wire->set_rotation_rad(record.rotation_rad);
        wire->set_translation(record.translation);
        wire->set_log_scale(record.log_scale);
        wire->set_map_distance(record.map_distance);
        wire->set_claimed_distance(record.claimed_distance);
        wire->set_path_length(record.path_length);
        wire->set_median_spacing(record.median_spacing);
        wire->set_path_frames(record.path_frames);
        wire->set_sim3_scale(record.sim3_scale);
    }
}

std::shared_ptr<events::LoopCandidates> DecodeLoopCandidates(const v1::LoopCandidates& in) {
    auto t = std::make_shared<events::LoopCandidates>();
    t->query_map_id = map::MapId{in.query_map_id()};
    t->query_frame = map::FrameId{in.query_frame()};
    t->query_timestamp = in.query_timestamp();
    t->records.reserve(static_cast<size_t>(in.records_size()));
    for (const v1::LoopCandidateRecord& wire : in.records()) {
        events::LoopCandidateRecord record;
        record.match_map_id = map::MapId{wire.match_map_id()};
        record.match_frame = map::FrameId{wire.match_frame()};
        record.match_timestamp = wire.match_timestamp();
        record.confirming_frame = map::FrameId{wire.confirming_frame()};
        record.kind = FromWire(wire.kind(), "LoopCandidateRecord.kind");
        record.site = FromWire(wire.site(), "LoopCandidateRecord.site");
        record.rejected_by = FromWire(wire.rejected_by(), "LoopCandidateRecord.rejected_by");
        record.bow_matches = wire.bow_matches();
        record.ransac_inliers = wire.ransac_inliers();
        record.coarse_projection = wire.coarse_projection();
        record.optimized_inliers = wire.optimized_inliers();
        record.projection_matches = wire.projection_matches();
        record.normal_pairs = wire.normal_pairs();
        record.normal_disagreement = wire.normal_disagreement();
        record.has_drift = wire.has_drift();
        record.rotation_rad = wire.rotation_rad();
        record.translation = wire.translation();
        record.log_scale = wire.log_scale();
        record.map_distance = wire.map_distance();
        record.claimed_distance = wire.claimed_distance();
        record.path_length = wire.path_length();
        record.median_spacing = wire.median_spacing();
        record.path_frames = wire.path_frames();
        record.sim3_scale = wire.sim3_scale();
        t->records.push_back(record);
    }
    return t;
}

void EncodeGlobalBA(const events::GlobalBAFinished& t, v1::GlobalBAFinished& out) {
    out.set_map_epoch(t.map_epoch);
    out.mutable_frame_poses()->Reserve(static_cast<int>(t.frame_poses.size()));
    for (const auto& [frame, pose] : t.frame_poses) {
        v1::FramePose* wire = out.add_frame_poses();
        wire->set_frame(frame.value);
        EncodeRigid(pose, *wire->mutable_t_cw());
    }
    out.mutable_point_positions()->Reserve(static_cast<int>(t.point_positions.size()));
    for (const auto& [point, position] : t.point_positions) {
        v1::PointPosition* wire = out.add_point_positions();
        wire->set_point(point.value);
        EncodeVector3(position, *wire->mutable_position());
    }
}

std::shared_ptr<events::GlobalBAFinished> DecodeGlobalBA(const v1::GlobalBAFinished& in) {
    auto t = std::make_shared<events::GlobalBAFinished>();
    t->map_epoch = in.map_epoch();
    t->frame_poses.reserve(static_cast<size_t>(in.frame_poses_size()));
    for (const v1::FramePose& wire : in.frame_poses()) {
        t->frame_poses.emplace_back(map::FrameId{wire.frame()},
                                    DecodeRigid(wire.t_cw(), "GlobalBAFinished.frame_poses.t_cw"));
    }
    t->point_positions.reserve(static_cast<size_t>(in.point_positions_size()));
    for (const v1::PointPosition& wire : in.point_positions()) {
        if (!wire.has_position()) Fail("GlobalBAFinished.point_positions.position", "missing");
        t->point_positions.emplace_back(map::MapPointId{wire.point()}, DecodeVector3(wire.position()));
    }
    return t;
}

}  // namespace

bool CanEncode(events::EventType type) {
    switch (type) {
        case events::EventType::MapTransaction:
        case events::EventType::LoopDetected:
        case events::EventType::FrameTracked:
        case events::EventType::InitializationMeasurement:
        case events::EventType::GlobalBAFinished:
        case events::EventType::LoopRejected:
        case events::EventType::LoopCandidates:
        case events::EventType::RelocalizedInMap:
        case events::EventType::TrackingLost:
            return true;
    }
    return false;
}

PayloadKey KeyFor(events::EventType type, const StreamOptions& options) {
    PayloadKey key;
    switch (type) {
        case events::EventType::MapTransaction:
            key.measurements = !options.omit_measurements;
            key.descriptors = !options.omit_descriptors;
            key.bow = !options.omit_bow;
            key.observations = !options.omit_observations;
            break;
        case events::EventType::FrameTracked:
            key.measurements = !options.omit_measurements;
            // The keypoint descriptors are in the measurement: with a stub there
            // is nothing to leave out.
            key.descriptors = key.measurements ? !options.omit_descriptors : true;
            key.observations = !options.omit_observations;
            break;
        case events::EventType::InitializationMeasurement:
            key.measurements = !options.omit_measurements;
            key.descriptors = key.measurements ? !options.omit_descriptors : true;
            break;
        case events::EventType::LoopDetected:
        case events::EventType::GlobalBAFinished:
        case events::EventType::LoopRejected:
        case events::EventType::LoopCandidates:
        case events::EventType::RelocalizedInMap:
        case events::EventType::TrackingLost:
            break;
    }
    return key;
}

void EncodeEvent(const events::Event& event, uint64_t stream_position, const PayloadKey& key,
                 v1::Event& out) {
    out.set_stream_position(stream_position);
    out.set_map_id(event.map_id.value);
    out.set_priority(event.priority);
    switch (event.type) {
        case events::EventType::MapTransaction:
            EncodeMapTransaction(static_cast<const TTransaction&>(event), key,
                                 *out.mutable_map_transaction());
            return;
        case events::EventType::LoopDetected:
            EncodeLoopDetected(static_cast<const events::LoopDetected&>(event),
                               *out.mutable_loop_detected());
            return;
        case events::EventType::FrameTracked:
            EncodeFrameTracked(static_cast<const TFrameTracked&>(event), key,
                               *out.mutable_frame_tracked());
            return;
        case events::EventType::InitializationMeasurement: {
            const auto& init = static_cast<const TInitialization&>(event);
            EncodeMeasurement(init.measurement, key,
                              *out.mutable_initialization_measurement()->mutable_measurement());
            return;
        }
        case events::EventType::GlobalBAFinished:
            EncodeGlobalBA(static_cast<const events::GlobalBAFinished&>(event),
                           *out.mutable_global_ba_finished());
            return;
        case events::EventType::LoopRejected:
            EncodeLoopRejected(static_cast<const events::LoopRejected&>(event),
                               *out.mutable_loop_rejected());
            return;
        case events::EventType::LoopCandidates:
            EncodeLoopCandidates(static_cast<const events::LoopCandidates&>(event),
                                 *out.mutable_loop_candidates());
            return;
        case events::EventType::RelocalizedInMap: {
            const auto& relocalized = static_cast<const events::RelocalizedInMap&>(event);
            v1::RelocalizedInMap* body = out.mutable_relocalized_in_map();
            body->set_target_map(relocalized.target_map.value);
            body->set_frame(relocalized.frame.value);
            body->set_timestamp(relocalized.timestamp);
            body->set_num_inliers(relocalized.num_inliers);
            return;
        }
        case events::EventType::TrackingLost: {
            const auto& lost = static_cast<const events::TrackingLost&>(event);
            v1::TrackingLost* body = out.mutable_tracking_lost();
            body->set_timestamp(lost.timestamp);
            body->set_is_final(lost.final);
            return;
        }
    }
    throw EncodeError("an event type without a codec");
}

events::EventPtr DecodeEvent(const v1::Event& in, DistortionModelCache& cache) {
    switch (in.body_case()) {
        case v1::Event::kMapTransaction:
            return Publish(DecodeMapTransaction(in.map_transaction(), cache), in);
        case v1::Event::kFrameTracked:
            return Publish(DecodeFrameTracked(in.frame_tracked(), cache), in);
        case v1::Event::kInitializationMeasurement: {
            const v1::InitializationMeasurement& body = in.initialization_measurement();
            if (!body.has_measurement()) Fail("InitializationMeasurement.measurement", "missing");
            auto init = std::make_shared<TInitialization>();
            init->measurement = DecodeMeasurement(body.measurement(), cache);
            return Publish(std::move(init), in);
        }
        case v1::Event::kRelocalizedInMap: {
            const v1::RelocalizedInMap& body = in.relocalized_in_map();
            auto relocalized = std::make_shared<events::RelocalizedInMap>();
            relocalized->target_map = map::MapId{body.target_map()};
            relocalized->frame = map::FrameId{body.frame()};
            relocalized->timestamp = body.timestamp();
            relocalized->num_inliers = body.num_inliers();
            return Publish(std::move(relocalized), in);
        }
        case v1::Event::kLoopDetected:
            return Publish(DecodeLoopDetected(in.loop_detected()), in);
        case v1::Event::kLoopCandidates:
            return Publish(DecodeLoopCandidates(in.loop_candidates()), in);
        case v1::Event::kLoopRejected:
            return Publish(DecodeLoopRejected(in.loop_rejected()), in);
        case v1::Event::kGlobalBaFinished:
            return Publish(DecodeGlobalBA(in.global_ba_finished()), in);
        case v1::Event::kTrackingLost: {
            auto lost = std::make_shared<events::TrackingLost>();
            lost->timestamp = in.tracking_lost().timestamp();
            lost->final = in.tracking_lost().is_final();
            return Publish(std::move(lost), in);
        }
        case v1::Event::BODY_NOT_SET:
            throw DecodeError("Event.body: not set");
    }
    throw DecodeError("Event.body: unsupported case " +
                      std::to_string(static_cast<int>(in.body_case())));
}

}  // namespace voyahslam::remote::detail
