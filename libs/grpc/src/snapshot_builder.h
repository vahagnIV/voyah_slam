#ifndef VOYAHSLAM_REMOTE_SNAPSHOT_BUILDER_H
#define VOYAHSLAM_REMOTE_SNAPSHOT_BUILDER_H

// Private to voyah_grpc: turns an Atlas copy into the bounded, synthetic
// MapTransactions a late client applies to rebuild it (DESIGN "Late joining").

#include <cstddef>
#include <functional>
#include <memory>
#include <vector>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/tracking/atlas_replica.h>

namespace voyahslam::remote::detail {

using SnapshotAtlas = tracking::AtlasReplica<features::OrbFeatureExtractor>;
using SnapshotTransaction = events::MapTransaction<features::OrbFeatureExtractor>;
using SnapshotTransactionPtr = std::shared_ptr<const SnapshotTransaction>;

struct SnapshotOptions {
    // Estimated size of one snapshot transaction. A new transaction starts when
    // the next item would cross it; a single Frame larger than the budget goes
    // into a transaction of its own. Keeps every message far below gRPC's 4 MB
    // default receive limit.
    size_t max_chunk_bytes = 1 << 20;
};

// The estimates the budget is measured in (about the serialized size).
inline constexpr size_t kBytesPerFeature = 65;      // one feature of one image
inline constexpr size_t kBytesPerPointSlot = 108;   // position, normal, descriptor, distance, id
inline constexpr size_t kBytesPerObservation = 12;  // frame, feature, point
inline constexpr size_t kBytesPerGraphEdge = 16;    // a parent change or a loop edge

// The estimated size of one transaction as BuildSnapshot builds them: Frames,
// point slots, observations and graph edges.
[[nodiscard]] size_t EstimateTransactionBytes(const SnapshotTransaction& transaction);

// Calls `sink` with each transaction of the snapshot of `atlas`, in the order
// a consumer must apply them, until the sink returns false. Returns false if
// the sink stopped it. Only one transaction exists at a time besides what the
// sink keeps, so a snapshot is never held whole in memory.
//
// Per live map in ascending id (every transaction carries the map id, the
// map's final epoch and the Atlas's final active map):
//  1. new_map and the Frames in ascending id (id, pose, the shared
//     measurement, BoW data; no parent, no observation), in as many chunks as
//     the budget needs;
//  2. every point slot [0, num_points()) in contiguous ranges; a dead slot is
//     zero-filled and listed in removed_points of its transaction, so the
//     rebuilt map has the same number of slots and a later merge hands out the
//     same point ids; an alive slot carries the reference distance (D-18);
//  3. the observations: first every alive point's reference observation, then
//     all others, each in ascending (Frame, feature) order, so the first
//     observation a point receives is its reference;
//  4. the Frames' parents and loop edges (once per undirected pair), last,
//     when every Frame exists.
// An Atlas with no live map yields no transaction.
bool EmitSnapshot(const SnapshotAtlas& atlas, const SnapshotOptions& options,
                  const std::function<bool(SnapshotTransactionPtr)>& sink);

// The whole snapshot as a vector (tests, small maps).
[[nodiscard]] std::vector<SnapshotTransactionPtr> BuildSnapshot(const SnapshotAtlas& atlas,
                                                                const SnapshotOptions& options);

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_SNAPSHOT_BUILDER_H
