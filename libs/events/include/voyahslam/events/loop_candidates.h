#ifndef VOYAHSLAM_EVENTS_LOOP_CANDIDATES_H
#define VOYAHSLAM_EVENTS_LOOP_CANDIDATES_H

#include <cstdint>
#include <vector>
#include <voyahslam/events/event_types.h>
#include <voyahslam/events/loop_kind.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/map/map_id.h>

namespace voyahslam::events {

// Where in the LoopCloser's pipeline a record was made.
enum class LoopCandidateSite : uint8_t {
    Candidate,              // a candidate of DetectNBestCandidates, verified against the query
    CovisibleConfirmation,  // a covisible Frame of the query confirming the candidate
    Refinement,             // a later query confirming a pending region (DetectAndReffineSim3FromLastKF)
};

// The first gate that rejected a record; None if it passed every gate it met.
// For a confirmation Projection is the confirmation count; for a refinement
// Projection is the first confirmation count or the count with the refined
// Sim3, and Optimized the refine bar.
enum class LoopGate : uint8_t {
    None,
    NearQuery,         // the candidate's window touches the query's covisible neighbourhood
    BowMatches,
    Ransac,
    CoarseProjection,  // projection with the RANSAC Sim3
    Optimized,         // OptimizeSim3 inliers
    Projection,        // projection with the optimized Sim3
    Drift,             // the drift-consistency gate (loops only)
    Normals,           // the normal gate (loops only)
};

// One candidate, covisible confirmation or later-query confirmation the
// LoopCloser evaluated, as plain data: the counts of every gate it reached,
// the normal agreement and the drift residual, and the first gate that
// rejected it. A merge has kind Merge and no drift residual (has_drift
// false).
struct LoopCandidateRecord {
    map::MapId match_map_id{0};
    map::FrameId match_frame{};
    // The match Frame's measurement timestamp, so an app can map it to an image
    // index (Frame ids are not image indices).
    double match_timestamp = 0.0;
    // The Frame whose Sim3 was tested against the match Frame: the query for a
    // Candidate and a Refinement, a covisible Frame of the query for a
    // CovisibleConfirmation.
    map::FrameId confirming_frame{};
    LoopKind kind = LoopKind::Loop;
    LoopCandidateSite site = LoopCandidateSite::Candidate;
    LoopGate rejected_by = LoopGate::None;
    // The gates' counts so far (0 for a gate not reached). A confirmation
    // carries its candidate's BoW, RANSAC, coarse and optimized counts, and its
    // own count by projection in projection_matches.
    uint32_t bow_matches = 0;
    uint32_t ransac_inliers = 0;
    uint32_t coarse_projection = 0;
    uint32_t optimized_inliers = 0;
    uint32_t projection_matches = 0;
    // The normal gate's pairs (both normals defined) and the share more than
    // 60 deg apart; measured when the record got that far.
    uint32_t normal_pairs = 0;
    double normal_disagreement = 0.0;
    // The drift residual of the Sim3 against the map's own relative pose of the
    // two Frames (loops, when measured): rotation angle, translation,
    // |log scale|, the map's and the Sim3's distance between the Frames, and the
    // path between them (its length, the median spacing of its Frames, their
    // number).
    bool has_drift = false;
    double rotation_rad = 0.0;
    double translation = 0.0;
    double log_scale = 0.0;
    double map_distance = 0.0;
    double claimed_distance = 0.0;
    double path_length = 0.0;
    double median_spacing = 0.0;
    uint32_t path_frames = 0;
    // The optimized Sim3's scale (1 in stereo); 1 if none was found.
    double sim3_scale = 1.0;
};

// Published by the LoopCloser only when LoopCloserOptions::publish_candidates
// is set (off by default), once per query that evaluated at least one
// candidate or confirmation, for diagnosis: the records in evaluation order
// (candidates by score, each followed by its covisible confirmations; a pending
// region's later-query confirmations first). Plain data only: no pointer, map
// object or callback, so it can cross a process boundary. Not `priority`. The
// Mapper ignores it.
struct LoopCandidates : Event {
    map::MapId query_map_id{0};
    map::FrameId query_frame{};
    // The query's measurement timestamp.
    double query_timestamp = 0.0;
    std::vector<LoopCandidateRecord> records;

    LoopCandidates() : Event(EventType::LoopCandidates) {}
};

} // namespace voyahslam::events

#endif // VOYAHSLAM_EVENTS_LOOP_CANDIDATES_H
