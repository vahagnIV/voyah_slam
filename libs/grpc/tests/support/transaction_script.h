#ifndef VOYAHSLAM_REMOTE_TESTS_SUPPORT_TRANSACTION_SCRIPT_H
#define VOYAHSLAM_REMOTE_TESTS_SUPPORT_TRANSACTION_SCRIPT_H

// Test-only: valid MapTransaction sequences, built step by step. Every method
// builds one transaction the way the Mapper would, applies it to an internal
// reference AtlasReplica (so a test always holds the state a faithful consumer
// has) and returns it. Frame ids are never reused; point ids restart per map.
// Seeded, so a run is repeatable.

#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/features/measurement.h>
#include <voyahslam/tracking/atlas_replica.h>

#include <support/test_measurements.h>

#include "event_equality.h"

namespace voyahslam::remote_test {

class TransactionScript {
public:
    using TxPtr = std::shared_ptr<const TestTransaction>;
    using Atlas = tracking::AtlasReplica<TestExtractor>;

    // `features_per_keyframe`: features of every Frame's measurement; a Frame
    // observes at most that many points.
    explicit TransactionScript(uint32_t seed = 1, uint32_t features_per_keyframe = 64)
        : rng_(seed), features_per_keyframe_(features_per_keyframe) {}

    // What a consumer that applied every returned transaction holds.
    [[nodiscard]] const Atlas& reference() const { return reference_; }
    [[nodiscard]] const std::vector<TxPtr>& history() const { return history_; }
    // The newest Frame id issued (a Frame id is never reused, across maps too).
    [[nodiscard]] map::FrameId last_frame() const { return map::FrameId{next_frame_ - 1}; }

    // A new map `map` (active) with `num_keyframes` Frames, each the child of the
    // one before, and `num_points` points observed by its first three Frames.
    TxPtr NewMap(uint32_t map, uint32_t num_keyframes = 1, uint32_t num_points = 0) {
        auto tx = Begin(map);
        tx->new_map = true;
        std::vector<map::FrameId> added;
        std::optional<map::FrameId> parent;
        for (uint32_t i = 0; i < std::max<uint32_t>(num_keyframes, 1); ++i) {
            const map::FrameId id = AddFrame(*tx, parent, features_per_keyframe_);
            if (i == 0) tx->start_frame = id;
            added.push_back(id);
            parent = id;
        }
        epoch_[map] = 0;
        active_ = map;
        if (num_points > 0) {
            if (added.size() > 3) added.erase(added.begin() + 3, added.end());
            AppendPoints(*tx, map, num_points, added);
        }
        return Finish(std::move(tx));
    }

    // A Frame in `map`, the child of the map's newest Frame (none if it has no Frame).
    TxPtr AddKeyframe(uint32_t map) {
        const std::vector<map::FrameId> ids = Replica(map).keyframe_ids();
        return AddKeyframe(map, ids.empty() ? std::nullopt : std::optional<map::FrameId>(ids.back()));
    }
    TxPtr AddKeyframe(uint32_t map, std::optional<map::FrameId> parent,
                      std::optional<uint32_t> num_features = std::nullopt) {
        auto tx = Begin(map);
        AddFrame(*tx, parent, num_features.value_or(features_per_keyframe_));
        return Finish(std::move(tx));
    }

    // `count` new points, each observed by `observers` (default: the map's newest
    // three Frames); the first observer is the reference.
    TxPtr AddPoints(uint32_t map, uint32_t count, std::vector<map::FrameId> observers = {}) {
        auto tx = Begin(map);
        if (observers.empty()) {
            const std::vector<map::FrameId> ids = Replica(map).keyframe_ids();
            const size_t take = std::min<size_t>(ids.size(), 3);
            observers.assign(ids.end() - static_cast<std::ptrdiff_t>(take), ids.end());
        }
        AppendPoints(*tx, map, count, observers);
        return Finish(std::move(tx));
    }

    // New position, normal, descriptor and reference distance for `points`.
    TxPtr UpdatePoints(uint32_t map, const std::vector<uint32_t>& points) {
        auto tx = Begin(map);
        std::vector<map::MapPointId> ids;
        for (const uint32_t point : points) ids.push_back(map::MapPointId{point});
        AppendUpdates(*tx, map, ids, /*randomize_geometry=*/true);
        return Finish(std::move(tx));
    }

    // Removes Frame `frame`'s observation of `point`. When that was the point's
    // reference, the replica moves it to the smallest remaining Frame id; like
    // the Mapper, the transaction carries the distance to the new reference.
    TxPtr RemoveObservation(uint32_t map, map::FrameId frame, uint32_t point) {
        auto tx = Begin(map);
        tx->removed_observations.push_back({frame, map::MapPointId{point}});
        AppendUpdates(*tx, map, MovedReferences(map, frame, {map::MapPointId{point}}),
                      /*randomize_geometry=*/false);
        return Finish(std::move(tx));
    }

    TxPtr RemovePoints(uint32_t map, const std::vector<uint32_t>& points) {
        auto tx = Begin(map);
        for (const uint32_t point : points) tx->removed_points.push_back(map::MapPointId{point});
        return Finish(std::move(tx));
    }

    // `loser` is fused into `winner`: the replica drops the loser.
    TxPtr ReplacePoint(uint32_t map, uint32_t loser, uint32_t winner) {
        auto tx = Begin(map);
        tx->replaced_points.push_back({map::MapPointId{loser}, map::MapPointId{winner}});
        return Finish(std::move(tx));
    }

    // Culls Frame `frame`: its children go to its parent first (if it has one);
    // the points whose reference was this Frame get the distance to their next one.
    TxPtr RemoveKeyframe(uint32_t map, map::FrameId frame) {
        auto tx = Begin(map);
        const auto* keyframe = Replica(map).keyframe(frame);
        if (keyframe == nullptr) throw std::logic_error("TransactionScript: unknown Frame");
        if (keyframe->parent) {
            for (const map::FrameId child : keyframe->children) {
                tx->parent_changes.emplace_back(child, *keyframe->parent);
            }
        }
        std::vector<map::MapPointId> observed;
        for (const auto& [feature, point] : keyframe->observations) observed.push_back(point);
        AppendUpdates(*tx, map, MovedReferences(map, frame, observed), /*randomize_geometry=*/false);
        tx->removed_frames.push_back(frame);
        return Finish(std::move(tx));
    }

    TxPtr ChangeParent(uint32_t map, map::FrameId frame, map::FrameId parent) {
        auto tx = Begin(map);
        tx->parent_changes.emplace_back(frame, parent);
        return Finish(std::move(tx));
    }

    TxPtr AddLoopEdge(uint32_t map, map::FrameId a, map::FrameId b) {
        auto tx = Begin(map);
        tx->added_loop_edges.emplace_back(a, b);
        return Finish(std::move(tx));
    }

    // A loop correction: every Frame of the map gets a new pose, the epoch grows.
    TxPtr UpdatePoses(uint32_t map) {
        auto tx = Begin(map);
        ++epoch_[map];
        for (const map::FrameId id : Replica(map).keyframe_ids()) {
            tx->updated_poses.emplace_back(id, RandomPose());
        }
        return Finish(std::move(tx));
    }

    // Map `absorbed` merges into map `target`: the target becomes active, the
    // absorbed map is removed and its alive points take new ids (the id rule).
    TxPtr Merge(uint32_t target, uint32_t absorbed) {
        auto tx = Begin(target);
        tx->absorbed_map = map::MapId{absorbed};
        tx->removed_maps.push_back(map::MapId{absorbed});
        ++epoch_[target];
        epoch_.erase(absorbed);
        active_ = target;
        return Finish(std::move(tx));
    }

    // A transaction of live map `map` that names `active` as the active map.
    TxPtr SetActive(uint32_t map, std::optional<uint32_t> active) {
        auto tx = Begin(map);
        active_ = active;
        return Finish(std::move(tx));
    }

    // The map is dropped (its id is never admitted again).
    TxPtr RemoveMap(uint32_t map) {
        auto tx = Begin(map);
        tx->removed_maps.push_back(map::MapId{map});
        if (active_ == map) active_.reset();
        auto done = Finish(std::move(tx));
        epoch_.erase(map);
        return done;
    }

private:
    struct FrameInfo {
        uint32_t num_features = 0;
        uint32_t next_feature = 0;  // the next feature no point observes yet
    };

    [[nodiscard]] const tracking::MapReplica<TestExtractor>& Replica(uint32_t map) const {
        const auto* replica = reference_.map(map::MapId{map});
        if (replica == nullptr) throw std::logic_error("TransactionScript: map is not live");
        return *replica;
    }

    std::shared_ptr<TestTransaction> Begin(uint32_t map) {
        auto tx = std::make_shared<TestTransaction>();
        tx->map_id = map::MapId{map};
        return tx;
    }

    TxPtr Finish(std::shared_ptr<TestTransaction> tx) {
        tx->map_epoch = epoch_[tx->map_id.value];
        if (active_) tx->active_map = map::MapId{*active_};
        reference_.Apply(*tx);
        TxPtr done = std::move(tx);
        history_.push_back(done);
        return done;
    }

    double Real(double low, double high) {
        return std::uniform_real_distribution<double>(low, high)(rng_);
    }

    geometry::RigidTransformation RandomPose() {
        const geometry::TVector3DF axis(Real(-1, 1), Real(-1, 1), Real(0.5, 1.5));
        const geometry::TMatrix33F rotation =
            Eigen::AngleAxisd(Real(-1.5, 1.5), axis.normalized()).toRotationMatrix();
        return geometry::RigidTransformation(
            rotation, geometry::TVector3DF(Real(-5, 5), Real(-5, 5), Real(-5, 5)));
    }

    // A monocular measurement of `num_features` features with pyramid levels 0..5.
    features::TSharedMeasurement<TestExtractor> RandomMeasurement(uint32_t num_features) {
        const auto n = static_cast<Eigen::Index>(num_features);
        geometry::TPoints2DF points(2, n);
        geometry::TRowVectorF strengths(n);
        geometry::TRowVectorF angles(n);
        test::TestImageFeatures::TDescriptors descriptors(TestExtractor::DescriptorSize, n);
        features::TLevels levels(n);
        for (Eigen::Index i = 0; i < n; ++i) {
            points(0, i) = static_cast<float>(Real(220, 420));
            points(1, i) = static_cast<float>(Real(140, 340));
            strengths(i) = static_cast<float>(Real(0, 1));
            angles(i) = static_cast<float>(Real(-3, 3));
            for (int k = 0; k < TestExtractor::DescriptorSize; ++k) {
                descriptors(k, i) = static_cast<uint8_t>(rng_() & 0xFF);
            }
            levels(i) = static_cast<uint8_t>(i % 6);
        }
        test::TestImageFeatures image(std::move(points), std::move(strengths), std::move(angles),
                                      std::move(descriptors), std::move(levels));
        return test::Share<TestExtractor>(TestMono(std::move(image), test::TestIntrinsics(), nullptr,
                                                   static_cast<double>(next_frame_) + 0.5));
    }

    map::FrameId AddFrame(TestTransaction& tx, std::optional<map::FrameId> parent,
                          uint32_t num_features) {
        events::NewFrame<TestExtractor>& added = tx.added_frames.emplace_back();
        added.id = map::FrameId{next_frame_++};
        added.T_cw = RandomPose();
        added.measurement = RandomMeasurement(num_features);
        added.parent = parent;
        frames_[added.id.value] = FrameInfo{num_features, 0};
        return added.id;
    }

    void FillPointColumn(precision_t* position, precision_t* normal, uint8_t* descriptor,
                         precision_t* distance) {
        for (int k = 0; k < 3; ++k) {
            position[k] = Real(-10, 10);
            normal[k] = Real(-1, 1);
        }
        for (int k = 0; k < TestExtractor::DescriptorSize; ++k) {
            descriptor[k] = static_cast<uint8_t>(rng_() & 0xFF);
        }
        *distance = Real(0.5, 30);
    }

    // New points [first free id, + count), observed by `observers` (they must
    // exist when the transaction is applied).
    void AppendPoints(TestTransaction& tx, uint32_t map, uint32_t count,
                      const std::vector<map::FrameId>& observers) {
        const auto* replica = reference_.map(map::MapId{map});
        const auto start = static_cast<uint32_t>(replica != nullptr && !tx.new_map ? replica->num_points() : 0);
        tx.new_points_start_id = map::MapPointId{start};
        tx.ResizeNewPoints(count);
        for (uint32_t i = 0; i < count; ++i) {
            FillPointColumn(tx.new_positions.col(i).data(), tx.new_normals.col(i).data(),
                            tx.new_descriptors.col(i).data(), tx.new_distances.col(i).data());
            for (const map::FrameId observer : observers) {
                FrameInfo& info = frames_.at(observer.value);
                if (info.next_feature >= info.num_features) {
                    throw std::logic_error("TransactionScript: a Frame has no free feature left");
                }
                events::TransactionObservation observation;
                observation.frame = observer;
                observation.feature = info.next_feature++;
                observation.point = map::MapPointId{start + i};
                tx.added_observations.push_back(observation);
            }
        }
    }

    // Appends update columns for `ids` (alive points of `map`): their current
    // values, or fresh ones with `randomize_geometry`, and always a new distance.
    void AppendUpdates(TestTransaction& tx, uint32_t map, const std::vector<map::MapPointId>& ids,
                       bool randomize_geometry) {
        if (ids.empty()) return;
        const auto& replica = Replica(map);
        const size_t old = tx.updated_ids.size();
        tx.ResizeUpdatedPoints(static_cast<uint32_t>(old + ids.size()));
        for (size_t i = 0; i < ids.size(); ++i) {
            const auto column = static_cast<Eigen::Index>(old + i);
            tx.updated_ids[old + i] = ids[i];
            if (randomize_geometry || !replica.IsAlive(ids[i])) {
                FillPointColumn(tx.updated_positions.col(column).data(),
                                tx.updated_normals.col(column).data(),
                                tx.updated_descriptors.col(column).data(),
                                tx.updated_distances.col(column).data());
            } else {
                tx.updated_positions.col(column) = replica.Position(ids[i]);
                tx.updated_normals.col(column) = replica.Normal(ids[i]);
                tx.updated_descriptors.col(column) = replica.Descriptor(ids[i]);
                tx.updated_distances.col(column)(0) = Real(0.5, 30);
            }
        }
    }

    // Of `points`, those alive whose reference is Frame `frame` and that keep an
    // observation after Frame `frame` loses its own: their reference moves.
    std::vector<map::MapPointId> MovedReferences(uint32_t map, map::FrameId frame,
                                                 const std::vector<map::MapPointId>& points) const {
        const auto& replica = Replica(map);
        std::vector<map::MapPointId> moved;
        for (const map::MapPointId point : points) {
            if (!replica.IsAlive(point)) continue;
            const auto& reference = replica.Reference(point);
            if (!reference || reference->keyframe != frame) continue;
            if (replica.covisibility().Observations(point).size() <= 1) continue;
            moved.push_back(point);
        }
        return moved;
    }

    std::mt19937_64 rng_;
    uint32_t features_per_keyframe_;
    uint32_t next_frame_ = 0;
    std::map<uint32_t, FrameInfo> frames_;
    std::map<uint32_t, uint32_t> epoch_;
    std::optional<uint32_t> active_;
    Atlas reference_;
    std::vector<TxPtr> history_;
};

}  // namespace voyahslam::remote_test

#endif  // VOYAHSLAM_REMOTE_TESTS_SUPPORT_TRANSACTION_SCRIPT_H
