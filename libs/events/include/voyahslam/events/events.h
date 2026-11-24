#ifndef VOYAHSLAM_EVENTS_EVENTS_H
#define VOYAHSLAM_EVENTS_EVENTS_H

// Convenience header: all concrete event types. Prefer including the specific
// event header where only one or two are needed.

#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/events/global_ba_finished.h>
#include <voyahslam/events/initialization_measurement.h>
#include <voyahslam/events/loop_candidates.h>
#include <voyahslam/events/loop_detected.h>
#include <voyahslam/events/loop_kind.h>
#include <voyahslam/events/loop_rejected.h>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/events/relocalized_in_map.h>
#include <voyahslam/events/tracking_lost.h>

#endif // VOYAHSLAM_EVENTS_EVENTS_H
