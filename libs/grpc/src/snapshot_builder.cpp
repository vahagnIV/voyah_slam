#include "snapshot_builder.h"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <utility>
#include <variant>
#include <voyahslam/tracking/map_replica.h>

namespace voyahslam::remote::detail {

namespace {

using Extractor = features::OrbFeatureExtractor;
using Replica = tracking::MapReplica<Extractor>;
using KeyFrame = tracking::ReplicaKeyFrame<Extractor>;
using Sink = std::function<bool(SnapshotTransactionPtr)>;

size_t EstimateFrameBytes(const features::TMeasurement<Extractor>& measurement,
                          const bow::BowVector& bow, const bow::FeatureVector& features) {
    const size_t images =
        std::holds_alternative<features::TBinocularMeasurement<Extractor>>(measurement) ? 2 : 1;
    const size_t num_features = static_cast<size_t>(tracking::detail::LeftLevels(measurement).size());
    return num_features * kBytesPerFeature * images + bow.entries.size() * 12 +
           (features.nodes.size() + features.offsets.size() + features.features.size()) * 4 + 128;
}

// Writes the transactions of one map to the sink, one at a time.
class MapWriter {
public:
    MapWriter(const Replica& map, map::MapId id, std::optional<map::MapId> active, size_t budget,
              const Sink& sink)
        : map_(map), id_(id), active_(active), budget_(std::max<size_t>(budget, 1)), sink_(sink) {}

    bool Run() {
        return EmitFrames() && EmitPoints() && EmitObservations() && EmitGraph();
    }

private:
    [[nodiscard]] std::shared_ptr<SnapshotTransaction> New() const {
        auto transaction = std::make_shared<SnapshotTransaction>();
        transaction->map_id = id_;
        transaction->map_epoch = map_.map_epoch();
        transaction->active_map = active_;
        return transaction;
    }

    bool Flush(std::shared_ptr<SnapshotTransaction>&& transaction) {
        return sink_(SnapshotTransactionPtr(std::move(transaction)));
    }

    bool EmitFrames() {
        auto transaction = New();
        transaction->new_map = true;
        size_t bytes = 0;
        for (const map::FrameId id : map_.keyframe_ids()) {
            const KeyFrame& keyframe = *map_.keyframe(id);
            const size_t frame_bytes =
                EstimateFrameBytes(keyframe.measurement(), keyframe.bow, keyframe.features);
            if (!transaction->added_frames.empty() && bytes + frame_bytes > budget_) {
                if (!Flush(std::move(transaction))) return false;
                transaction = New();
                bytes = 0;
            }
            events::NewFrame<Extractor>& added = transaction->added_frames.emplace_back();
            added.id = id;
            added.T_cw = keyframe.T_cw;
            added.measurement = keyframe.shared_measurement;
            added.bow = keyframe.bow;
            added.features = keyframe.features;
            bytes += frame_bytes;
        }
        return Flush(std::move(transaction));
    }

    bool EmitPoints() {
        const auto total = static_cast<uint32_t>(map_.num_points());
        const size_t per_chunk = std::max<size_t>(budget_ / kBytesPerPointSlot, 1);
        for (uint32_t start = 0; start < total;) {
            const auto count = static_cast<uint32_t>(std::min<size_t>(total - start, per_chunk));
            auto transaction = New();
            transaction->new_points_start_id = map::MapPointId{start};
            transaction->ResizeNewPoints(count);
            transaction->new_positions.matrix().setZero();
            transaction->new_normals.matrix().setZero();
            transaction->new_distances.matrix().setZero();
            transaction->new_descriptors.matrix().setZero();
            for (uint32_t i = 0; i < count; ++i) {
                const map::MapPointId point{start + i};
                if (!map_.IsAlive(point)) {
                    // A dead slot keeps its id: the consumer kills it again.
                    transaction->removed_points.push_back(point);
                    continue;
                }
                transaction->new_positions.col(i) = map_.Position(point);
                transaction->new_normals.col(i) = map_.Normal(point);
                transaction->new_descriptors.col(i) = map_.Descriptor(point);
                const std::optional<map::PointReference>& reference = map_.Reference(point);
                transaction->new_distances.col(i)(0) = reference ? reference->distance : 0.0;
            }
            if (!Flush(std::move(transaction))) return false;
            start += count;
        }
        return true;
    }

    bool EmitObservations() {
        std::shared_ptr<SnapshotTransaction> transaction;
        size_t bytes = 0;
        const auto add = [&](map::FrameId frame, uint32_t feature, map::MapPointId point) {
            if (transaction && bytes + kBytesPerObservation > budget_) {
                if (!Flush(std::move(transaction))) return false;
                transaction = nullptr;
            }
            if (!transaction) {
                transaction = New();
                bytes = 0;
            }
            events::TransactionObservation& observation = transaction->added_observations.emplace_back();
            observation.frame = frame;
            observation.feature = feature;
            observation.point = point;
            bytes += kBytesPerObservation;
            return true;
        };

        // Pass one: each point's reference observation. A consumer takes a
        // point's reference from the first observation it applies.
        const auto total = static_cast<uint32_t>(map_.num_points());
        for (uint32_t p = 0; p < total; ++p) {
            const map::MapPointId point{p};
            if (!map_.IsAlive(point)) continue;
            const std::optional<map::PointReference>& reference = map_.Reference(point);
            if (!reference) continue;
            if (!add(reference->keyframe, static_cast<uint32_t>(reference->feature), point)) {
                return false;
            }
        }
        // Pass two: every other observation, by Frame then feature.
        for (const map::FrameId id : map_.keyframe_ids()) {
            std::vector<std::pair<uint32_t, map::MapPointId>> observations =
                map_.keyframe(id)->observations;
            std::sort(observations.begin(), observations.end());
            for (const auto& [feature, point] : observations) {
                const std::optional<map::PointReference>& reference = map_.Reference(point);
                if (reference && reference->keyframe == id &&
                    static_cast<uint32_t>(reference->feature) == feature) {
                    continue;
                }
                if (!add(id, feature, point)) return false;
            }
        }
        return transaction ? Flush(std::move(transaction)) : true;
    }

    bool EmitGraph() {
        std::shared_ptr<SnapshotTransaction> transaction;
        size_t bytes = 0;
        const auto room = [&]() {
            if (transaction && bytes + kBytesPerGraphEdge > budget_) {
                if (!Flush(std::move(transaction))) return false;
                transaction = nullptr;
            }
            if (!transaction) {
                transaction = New();
                bytes = 0;
            }
            bytes += kBytesPerGraphEdge;
            return true;
        };
        const std::vector<map::FrameId> ids = map_.keyframe_ids();
        for (const map::FrameId id : ids) {
            const KeyFrame& keyframe = *map_.keyframe(id);
            if (!keyframe.parent) continue;
            if (!room()) return false;
            transaction->parent_changes.emplace_back(id, *keyframe.parent);
        }
        for (const map::FrameId id : ids) {
            for (const map::FrameId partner : map_.keyframe(id)->loop_edges) {
                if (partner < id) continue;  // each undirected pair once, smaller id first
                if (!room()) return false;
                transaction->added_loop_edges.emplace_back(id, partner);
            }
        }
        return transaction ? Flush(std::move(transaction)) : true;
    }

    const Replica& map_;
    map::MapId id_;
    std::optional<map::MapId> active_;
    size_t budget_;
    const Sink& sink_;
};

}  // namespace

size_t EstimateTransactionBytes(const SnapshotTransaction& transaction) {
    size_t bytes = 0;
    for (const events::NewFrame<Extractor>& frame : transaction.added_frames) {
        bytes += EstimateFrameBytes(*frame.measurement, frame.bow, frame.features);
    }
    bytes += static_cast<size_t>(transaction.num_new_points()) * kBytesPerPointSlot;
    bytes += transaction.added_observations.size() * kBytesPerObservation;
    bytes += (transaction.parent_changes.size() + transaction.added_loop_edges.size()) *
             kBytesPerGraphEdge;
    return bytes;
}

bool EmitSnapshot(const SnapshotAtlas& atlas, const SnapshotOptions& options, const Sink& sink) {
    const std::optional<map::MapId> active = atlas.active_map();
    for (const map::MapId id : atlas.map_ids()) {
        MapWriter writer(*atlas.map(id), id, active, options.max_chunk_bytes, sink);
        if (!writer.Run()) return false;
    }
    return true;
}

std::vector<SnapshotTransactionPtr> BuildSnapshot(const SnapshotAtlas& atlas,
                                                  const SnapshotOptions& options) {
    std::vector<SnapshotTransactionPtr> transactions;
    EmitSnapshot(atlas, options, [&](SnapshotTransactionPtr transaction) {
        transactions.push_back(std::move(transaction));
        return true;
    });
    return transactions;
}

}  // namespace voyahslam::remote::detail
