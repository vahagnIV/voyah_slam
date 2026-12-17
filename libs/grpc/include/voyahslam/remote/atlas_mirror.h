#ifndef VOYAHSLAM_REMOTE_ATLAS_MIRROR_H
#define VOYAHSLAM_REMOTE_ATLAS_MIRROR_H

#include <cstdint>
#include <memory>
#include <voyahslam/events/event_types.h>
#include <voyahslam/mapping/map_snapshot.h>
#include <voyahslam/remote/observer_client.h>

namespace voyahslam::features {
class OrbFeatureExtractor;
}
namespace voyahslam::tracking {
template <typename TFeatureExtractor>
class AtlasReplica;
}

namespace voyahslam::remote {

// The Atlas of a remote SLAM, rebuilt on the client from what an
// ObserverClient delivers: it forgets what it holds at a snapshot's begin,
// applies the snapshot's synthetic MapTransactions and then every live
// MapTransaction, by the same replica rule the Tracker and the Mapper's
// followers use. When the stream has no gap it is equal to the server
// observer's Atlas: the same maps, Frames, poses, points, observations and
// reference distances, exactly (DESIGN "Late joining").
//
// Wiring: `client.Subscribe(mirror.MakeHandlers())`, or pass your own handlers
// to MakeHandlers() to keep them too. The mirror must outlive the client (it
// is called from the client's reader thread).
//
// Threads: OnSnapshotBegin, OnSnapshotEnd and OnEvent run on one thread, the
// client's reader thread. in_sync() and stream_position() may be polled from
// any thread: a thread that sees a value there also sees every event applied
// before it. atlas() and Snapshot() read the Atlas itself and belong to the
// thread that runs the three, or to any thread once the client is stopped.
//
// A stream with options that strip data (StreamOptions with any omit flag set,
// such as MapAndPoses(), or without MapTransaction) does not rebuild an equal
// Atlas: Frames stripped to stubs have no features, so their observations are
// skipped, and omitted descriptors are zeros. Equality holds for the default
// options (every type, full payload); a mirror of a light stream is still a
// usable map of poses and points.
//
// Every member is defined in atlas_mirror.cpp, not in this header, so that an
// app built at -O0 instantiates none of the replica code (the MapFollower
// precedent, DESIGN decisions log 2026-10-14).
class AtlasMirror {
public:
    AtlasMirror();
    ~AtlasMirror();
    AtlasMirror(const AtlasMirror&) = delete;
    AtlasMirror& operator=(const AtlasMirror&) = delete;

    // A snapshot begins: forgets the Atlas and the sync state. `stream_position`
    // is the server's event count the snapshot reflects.
    void OnSnapshotBegin(uint64_t stream_position);
    // The snapshot is complete: the Atlas is the server's as of `stream_position`.
    void OnSnapshotEnd(uint64_t stream_position);
    // Applies a MapTransaction; every other event type is ignored. Throws
    // std::runtime_error, and applies nothing, for a MapTransaction whose new
    // point range starts beyond the point slots its map has (the replica would
    // resize to that id): a hostile or broken server, or a stream that lost
    // transactions (an `omit_snapshot` stream after a Gap, whose mirror had
    // already diverged). Through MakeHandlers() the client then ends the stream
    // with INTERNAL.
    void OnEvent(const events::EventPtr& event);

    // True between a snapshot's end and the next snapshot's begin.
    [[nodiscard]] bool in_sync() const;
    // The server's position of the last event applied, counted as the snapshot's
    // position plus one per event delivered after it (exact for a stream that
    // carries every event).
    [[nodiscard]] uint64_t stream_position() const;
    // The rebuilt Atlas.
    [[nodiscard]] const tracking::AtlasReplica<features::OrbFeatureExtractor>& atlas() const;
    // A copy of the Atlas as plain data, like mapping::MapFollower::Snapshot();
    // any thread may hold it. O(map).
    [[nodiscard]] std::shared_ptr<const mapping::MapSnapshot> Snapshot() const;

    // Handlers that feed this mirror (snapshot begin, snapshot end, events) and
    // then call the matching handler of `next`; hello and closed go to `next`
    // unchanged.
    [[nodiscard]] EventHandlers MakeHandlers(EventHandlers next = {});

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_ATLAS_MIRROR_H
