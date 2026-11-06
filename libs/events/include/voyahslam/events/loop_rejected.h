#ifndef VOYAHSLAM_EVENTS_LOOP_REJECTED_H
#define VOYAHSLAM_EVENTS_LOOP_REJECTED_H

#include <cstdint>
#include <voyahslam/events/event_types.h>
#include <voyahslam/events/loop_kind.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/map/map_id.h>

namespace voyahslam::events {

// Why a correction was dropped.
enum class LoopRejectionReason : uint8_t {
    OutlierShare,        // the share of outlier observations after the correction is above the bar
    TooFewObservations,  // too few observations to judge the correction
    EvaluationFailed,    // the check itself could not run (no work copy, no solution)
    DryRun,              // the check ran but the correction was held back on purpose
};

// Published by the Mapper for a correction (loop or merge) it attempted and
// dropped: nothing was committed and no replica saw the correction. The
// LoopCloser consumes it (the Event's map_id is query_map_id). Plain data only:
// no pointer, map object or callback, so it can cross a process boundary.
struct LoopRejected : Event {
    map::MapId query_map_id{0};
    map::MapId match_map_id{0};
    map::FrameId query_frame{};
    map::FrameId match_frame{};
    // The Frames' measurement timestamps, so an app can map them to image
    // indices (Frame ids are not image indices).
    double query_timestamp = 0.0;
    double match_timestamp = 0.0;
    LoopKind kind = LoopKind::Loop;
    LoopRejectionReason reason = LoopRejectionReason::OutlierShare;
    // Share of outlier observations after the attempted correction, and over
    // the same windows before it; max_outlier_share is the bar.
    double outlier_share = 0.0;
    double outlier_share_before = 0.0;
    double max_outlier_share = 0.0;
    uint32_t num_observations = 0;
    // False if the check could not be evaluated (the shares are then not valid).
    bool evaluated = true;

    LoopRejected() : Event(EventType::LoopRejected) {}
};

} // namespace voyahslam::events

#endif // VOYAHSLAM_EVENTS_LOOP_REJECTED_H
