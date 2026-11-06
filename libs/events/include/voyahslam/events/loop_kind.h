#ifndef VOYAHSLAM_EVENTS_LOOP_KIND_H
#define VOYAHSLAM_EVENTS_LOOP_KIND_H

#include <cstdint>

namespace voyahslam::events {

// What a loop-closing correction joins: a loop is within one map, a merge
// across two. Its own header because the per-candidate records of the loop
// closer use it too, next to LoopRejected.
enum class LoopKind : uint8_t {
    Loop,   // query and match Frame are in the same map
    Merge,  // query and match Frame are in different maps
};

} // namespace voyahslam::events

#endif // VOYAHSLAM_EVENTS_LOOP_KIND_H
