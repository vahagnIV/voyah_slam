#include "event_codec.h"

#include <bit>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <voyahslam/events/map_transaction.h>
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
                  int distances, const std::string& descriptors, const ColumnNames& names) {
    ExpectCount(PointsIn(positions, names.positions), count, names.positions, "points");
    ExpectCount(PointsIn(normals, names.normals), count, names.normals, "points");
    ExpectCount(static_cast<uint64_t>(distances), count, names.distances, "values");
    if (descriptors.size() != kDescriptorBytes * count) {
        Fail(names.descriptors,
             std::to_string(descriptors.size()) + " bytes for " + std::to_string(count) + " points");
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

void EncodeNewFrame(const events::NewFrame<TExtractor>& frame, v1::NewFrame& out) {
    out.set_id(frame.id.value);
    EncodeRigid(frame.T_cw, *out.mutable_t_cw());
    if (!frame.measurement) throw EncodeError("a NewFrame without a measurement");
    EncodeMeasurement(*frame.measurement, *out.mutable_measurement());
    // The Frame's own timestamp, explicitly (the left camera's for binocular).
    out.set_timestamp(TimestampOf(*frame.measurement));
    out.mutable_observed_features()->Assign(frame.observed_features.begin(),
                                            frame.observed_features.end());
    AssignIds(frame.observed_points, out.mutable_observed_points());
    EncodeBow(frame.bow, *out.mutable_bow());
    EncodeFeatureVector(frame.features, *out.mutable_features());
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

void EncodeMapTransaction(const TTransaction& t, v1::MapTransaction& out) {
    out.set_new_map(t.new_map);
    if (t.start_frame) out.set_start_frame(t.start_frame->value);
    out.mutable_added_frames()->Reserve(static_cast<int>(t.added_frames.size()));
    for (const auto& frame : t.added_frames) EncodeNewFrame(frame, *out.add_added_frames());

    out.set_new_points_start_id(t.new_points_start_id.value);
    EncodeColumns3(t.new_positions, *out.mutable_new_positions());
    EncodeColumns3(t.new_normals, *out.mutable_new_normals());
    EncodeColumns1(t.new_distances, out.mutable_new_distances());
    EncodeDescriptorColumns(t.new_descriptors, out.mutable_new_descriptors());

    out.mutable_added_observations()->Reserve(static_cast<int>(t.added_observations.size()));
    for (const auto& observation : t.added_observations) {
        v1::TransactionObservation* wire = out.add_added_observations();
        wire->set_frame(observation.frame.value);
        wire->set_feature(observation.feature);
        wire->set_point(observation.point.value);
        wire->set_depth(observation.depth);
        wire->set_right_index(observation.right_index);
    }

    AssignIds(t.updated_ids, out.mutable_updated_ids());
    EncodeColumns3(t.updated_positions, *out.mutable_updated_positions());
    EncodeColumns3(t.updated_normals, *out.mutable_updated_normals());
    EncodeColumns1(t.updated_distances, out.mutable_updated_distances());
    EncodeDescriptorColumns(t.updated_descriptors, out.mutable_updated_descriptors());

    for (const auto& removed : t.removed_observations) {
        v1::RemovedObservation* wire = out.add_removed_observations();
        wire->set_frame(removed.frame.value);
        wire->set_point(removed.point.value);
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
                 in.new_descriptors(),
                 {"MapTransaction.new_positions", "MapTransaction.new_normals",
                  "MapTransaction.new_distances", "MapTransaction.new_descriptors"});
    t->new_points_start_id = map::MapPointId{in.new_points_start_id()};
    t->ResizeNewPoints(static_cast<uint32_t>(new_points));
    CopyColumns3(in.new_positions(), t->new_positions);
    CopyColumns3(in.new_normals(), t->new_normals);
    CopyColumns1(in.new_distances(), t->new_distances);
    CopyDescriptorColumns(in.new_descriptors(), t->new_descriptors);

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
                 {"MapTransaction.updated_positions", "MapTransaction.updated_normals",
                  "MapTransaction.updated_distances", "MapTransaction.updated_descriptors"});
    t->ResizeUpdatedPoints(static_cast<uint32_t>(updated_points));
    for (int i = 0; i < in.updated_ids_size(); ++i) {
        t->updated_ids[static_cast<size_t>(i)] = map::MapPointId{in.updated_ids(i)};
    }
    CopyColumns3(in.updated_positions(), t->updated_positions);
    CopyColumns3(in.updated_normals(), t->updated_normals);
    CopyColumns1(in.updated_distances(), t->updated_distances);
    CopyDescriptorColumns(in.updated_descriptors(), t->updated_descriptors);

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

}  // namespace

bool CanEncode(events::EventType type) {
    switch (type) {
        case events::EventType::MapTransaction:
        case events::EventType::TrackingLost:
            return true;
        case events::EventType::LoopDetected:
        case events::EventType::FrameTracked:
        case events::EventType::InitializationMeasurement:
        case events::EventType::GlobalBAFinished:
        case events::EventType::LoopRejected:
        case events::EventType::LoopCandidates:
        case events::EventType::RelocalizedInMap:
            return false;
    }
    return false;
}

void EncodeEvent(const events::Event& event, uint64_t stream_position, v1::Event& out) {
    out.set_stream_position(stream_position);
    out.set_map_id(event.map_id.value);
    out.set_priority(event.priority);
    switch (event.type) {
        case events::EventType::MapTransaction:
            EncodeMapTransaction(static_cast<const TTransaction&>(event),
                                 *out.mutable_map_transaction());
            return;
        case events::EventType::TrackingLost: {
            const auto& lost = static_cast<const events::TrackingLost&>(event);
            v1::TrackingLost* body = out.mutable_tracking_lost();
            body->set_timestamp(lost.timestamp);
            body->set_is_final(lost.final);
            return;
        }
        case events::EventType::LoopDetected:
        case events::EventType::FrameTracked:
        case events::EventType::InitializationMeasurement:
        case events::EventType::GlobalBAFinished:
        case events::EventType::LoopRejected:
        case events::EventType::LoopCandidates:
        case events::EventType::RelocalizedInMap:
            break;
    }
    // The caller checks CanEncode; an event type without a codec is a caller bug.
    throw EncodeError("an event type without a codec");
}

events::EventPtr DecodeEvent(const v1::Event& in, DistortionModelCache& cache) {
    switch (in.body_case()) {
        case v1::Event::kMapTransaction:
            return Publish(DecodeMapTransaction(in.map_transaction(), cache), in);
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
