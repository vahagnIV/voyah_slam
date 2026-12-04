#ifndef VOYAHSLAM_EVENTS_RELOCALIZED_IN_MAP_H
#define VOYAHSLAM_EVENTS_RELOCALIZED_IN_MAP_H

#include <cstdint>
#include <voyahslam/events/event_types.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/map/map_id.h>

namespace voyahslam::events {

// Published by the Tracker when, lost (RecentlyLost) in the map Event::map_id,
// it relocalized against `frame` of the inactive map `target_map`. A request:
// the Mapper alone decides and makes target_map the active map (it ignores a
// stale request whose map_id is no longer the active map). Plain data only: no
// pointer, map object or callback, so it can cross a process boundary.
struct RelocalizedInMap : Event {
    map::MapId target_map{0};    // the inactive map the Tracker relocalized in
    map::FrameId frame{};        // the Frame of target_map it relocalized against
    double timestamp = 0.0;      // of the measurement that relocalized
    uint32_t num_inliers = 0;    // of the relocalization

    RelocalizedInMap() : Event(EventType::RelocalizedInMap) {}
};

} // namespace voyahslam::events

#endif // VOYAHSLAM_EVENTS_RELOCALIZED_IN_MAP_H
