#include <voyahslam/remote/atlas_mirror.h>

#include <atomic>
#include <utility>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/tracking/atlas_replica.h>

namespace voyahslam::remote {

namespace {
using Extractor = features::OrbFeatureExtractor;
}

struct AtlasMirror::Impl {
    tracking::AtlasReplica<Extractor> atlas;
    size_t num_applied = 0;  // reader thread
    std::atomic<bool> in_sync{false};
    std::atomic<uint64_t> position{0};
};

AtlasMirror::AtlasMirror() : impl_(std::make_unique<Impl>()) {}

AtlasMirror::~AtlasMirror() = default;

void AtlasMirror::OnSnapshotBegin(uint64_t stream_position) {
    impl_->in_sync.store(false, std::memory_order_release);
    impl_->atlas = tracking::AtlasReplica<Extractor>();
    impl_->num_applied = 0;
    impl_->position.store(stream_position, std::memory_order_release);
}

void AtlasMirror::OnSnapshotEnd(uint64_t stream_position) {
    impl_->position.store(stream_position, std::memory_order_release);
    impl_->in_sync.store(true, std::memory_order_release);
}

void AtlasMirror::OnEvent(const events::EventPtr& event) {
    if (!event) return;
    const bool live = impl_->in_sync.load(std::memory_order_relaxed);
    if (event->type == events::EventType::MapTransaction) {
        if (impl_->atlas.Apply(static_cast<const events::MapTransaction<Extractor>&>(*event))) {
            ++impl_->num_applied;
        }
    }
    // Snapshot transactions all carry the snapshot's position; live events each
    // advance it by one.
    if (live) impl_->position.fetch_add(1, std::memory_order_release);
}

bool AtlasMirror::in_sync() const { return impl_->in_sync.load(std::memory_order_acquire); }

uint64_t AtlasMirror::stream_position() const {
    return impl_->position.load(std::memory_order_acquire);
}

const tracking::AtlasReplica<features::OrbFeatureExtractor>& AtlasMirror::atlas() const {
    return impl_->atlas;
}

std::shared_ptr<const mapping::MapSnapshot> AtlasMirror::Snapshot() const {
    const tracking::AtlasReplica<Extractor>& atlas = impl_->atlas;
    auto snapshot = std::make_shared<mapping::MapSnapshot>();
    snapshot->active_map = atlas.active_map();
    snapshot->num_transactions_applied = impl_->num_applied;
    for (const map::MapId id : atlas.map_ids()) {
        const auto* replica = atlas.map(id);
        mapping::MapSnapshot::Map& out = snapshot->maps.emplace_back();
        out.id = id;
        out.epoch = replica->map_epoch();
        out.point_ids.reserve(replica->num_points());
        out.point_positions.reserve(replica->num_points());
        for (uint32_t index = 0; index < replica->num_points(); ++index) {
            const map::MapPointId point{index};
            if (replica->IsAlive(point)) {
                out.point_ids.push_back(point);
                out.point_positions.push_back(replica->Position(point));
            }
        }
        out.frame_ids = replica->keyframe_ids();
        out.frame_poses.reserve(out.frame_ids.size());
        for (const map::FrameId frame : out.frame_ids) {
            out.frame_poses.push_back(replica->keyframe(frame)->T_cw);
        }
    }
    return snapshot;
}

EventHandlers AtlasMirror::MakeHandlers(EventHandlers next) {
    EventHandlers handlers;
    handlers.on_hello = std::move(next.on_hello);
    handlers.on_closed = std::move(next.on_closed);
    handlers.on_gap = std::move(next.on_gap);
    handlers.on_snapshot_begin = [this, after = std::move(next.on_snapshot_begin)](uint64_t position) {
        OnSnapshotBegin(position);
        if (after) after(position);
    };
    handlers.on_snapshot_end = [this, after = std::move(next.on_snapshot_end)](uint64_t position) {
        OnSnapshotEnd(position);
        if (after) after(position);
    };
    handlers.on_event = [this, after = std::move(next.on_event)](events::EventPtr event) {
        OnEvent(event);
        if (after) after(std::move(event));
    };
    return handlers;
}

}  // namespace voyahslam::remote
