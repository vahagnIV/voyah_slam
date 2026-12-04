#ifndef VOYAHSLAM_TRACKING_RELOCALIZER_H
#define VOYAHSLAM_TRACKING_RELOCALIZER_H

#include <cstddef>
#include <cstdint>
#include <vector>
#include <voyahslam/bow/frame_database.h>
#include <voyahslam/bow/vocabulary.h>
#include <voyahslam/features/measurement.h>
#include <voyahslam/features/projection_matcher.h>
#include <voyahslam/geometry/pnp.h>
#include <voyahslam/geometry/rigid_transformation.h>
#include <voyahslam/map/covisibility_index.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/map/map_id.h>
#include <voyahslam/optimization/pose_optimization.h>
#include <voyahslam/tracking/map_replica.h>

namespace voyahslam::tracking {

// The loss protocol (ORB-SLAM3 RECENTLY_LOST) and relocalization in the
// current map (ORB-SLAM3 Relocalization), with a vocabulary and enabled only
// (spec sections 2 and 4).
struct RelocalizationOptions {
    // When false, a lost Tracker does not relocalize even with a vocabulary:
    // it never enters RecentlyLost and never attempts relocalization, so a
    // loss goes straight to Lost (TrackingLost, final = true). The default
    // keeps the 0.9.0 behaviour.
    bool enabled = true;
    // RecentlyLost for this long, in measurement timestamps, then Lost.
    double recently_lost_seconds = 5.0;
    // A map with at most this many Frames goes straight to Lost.
    size_t min_map_frames_to_relocalize = 10;
    // For this long after a relocalization, in measurement timestamps, the
    // relocalized measurement included, the local-map step needs
    // post_relocalization_min_inliers instead of
    // TrackingOptions::min_local_map_inliers (ORB-SLAM3: 50 within mMaxFrames
    // of mnLastRelocFrameId).
    double post_relocalization_seconds = 1.0;
    size_t post_relocalization_min_inliers = 50;

    // Database query: Frames sharing at least this fraction of the best
    // Frame's common words.
    double min_common_words_ratio = 0.8;
    // Candidate groups: a candidate plus its top group_neighbours covisible
    // Frames that are candidates too; groups scoring at least
    // min_group_score_ratio x the best group are kept.
    size_t group_neighbours = 10;
    double min_group_score_ratio = 0.75;
    // SearchByBoW against each candidate: ratio, and the minimum matches.
    double nn_ratio = 0.75;
    size_t min_bow_matches = 15;
    // P3P RANSAC: per candidate at most ransac_max_iterations iterations in
    // all, ransac_iterations_per_round of them per round.
    int ransac_max_iterations = 300;
    double ransac_confidence = 0.99;
    size_t ransac_min_inliers = 10;
    int ransac_iterations_per_round = 5;
    // Verification: fewer inliers after the first optimization drop the
    // candidate; success at min_inliers.
    size_t min_refined_inliers = 10;
    size_t min_inliers = 50;
    // Below min_inliers, the candidate's other points are projected
    // (first_pass_*), and again (second_pass_*) when the count is strictly
    // between min_second_pass_inliers and min_inliers: features::
    // SearchFromFrame with radius window * level_scale^level pixels and
    // descriptor distance <= max_distance (ORB-SLAM3's th and ORBdist).
    double first_pass_window = 10.0;
    double first_pass_max_distance = 100.0;
    size_t min_second_pass_inliers = 30;
    double second_pass_window = 3.0;
    double second_pass_max_distance = 64.0;
    // Per attempt only the best this many candidate groups over all searched
    // maps are verified (D-11; ORB-SLAM3 has no cap). Must be > 0: the Tracker,
    // Relocalize and SelectRelocalizationCandidates throw std::invalid_argument
    // for 0 (it would verify nothing and fail silently). 16 is twice the largest candidate
    // count before the cap that corridor1 produced (plan 03-14: 8 in 16 runs of
    // the blackout studies, 7 with the P3P default; the mean is 1.6) so the cap
    // never binds there, and a full cap stays well inside about 100 ms per
    // attempt: measured 6-7 ms per attempt with a candidate plus 0.8-1.1 ms per
    // candidate and 1.0-1.1 ms per candidate that reaches the RANSAC, about 40
    // ms with 16 (DESIGN "Acceptance, multi-map and global BA (Phase 3, 0.11.0)").
    size_t max_candidates = 16;
    // The minimal solver inside the RANSAC rounds. LambdaTwistP3P (ORB-SLAM3
    // uses MLPnP) is the default; MLPnP is written from the paper and chosen
    // only by the D-15 comparison (plan 03-13), which decides at a user
    // checkpoint whether the default changes.
    geometry::PnpSolver pnp_solver = geometry::PnpSolver::LambdaTwistP3P;
};

// The residual model of pose optimization against map points: raw pixels,
// sigma = sigma_px * level_scale^level.
struct PoseRefinement {
    optimization::PoseOptimizationOptions optimization;
    double sigma_px = 1.0;
    double level_scale = 1.2;
};

// A pose optimized against matches (per (left) feature, MapPointId value or
// -1), with the outliers dropped from the matches.
struct MatchedPose {
    geometry::RigidTransformation T_cw;
    std::vector<int64_t> matches;
    size_t num_matches = 0;  // alive matches optimized against
    size_t num_inliers = 0;
};

// Optimizes `initial_T_cw` against the alive matched points of `replica`
// (binocular measurements with their stereo matches) and drops the outliers
// and dead points from the matches. On an optimization failure the pose stays
// `initial_T_cw` and every match is dropped.
template <typename TFeatureExtractor>
[[nodiscard]] MatchedPose OptimizeMatchedPose(const MapReplica<TFeatureExtractor>& replica,
                                              const features::TMeasurement<TFeatureExtractor>& measurement,
                                              const geometry::RigidTransformation& initial_T_cw,
                                              std::vector<int64_t> matches,
                                              const PoseRefinement& refinement);

// One candidate group: its best-scoring Frame and the group's score.
struct RelocalizationGroup {
    map::FrameId frame{};
    double score = 0.0;
};

// Spec section 4.2 (ORB-SLAM3 DetectRelocalizationCandidates, after the
// database query), the grouping half: a hit's group score is its own score
// plus the scores of its top `group_neighbours` covisible Frames that are
// hits too. Returns every group's best-scoring Frame with the group's score,
// once per Frame (its highest-scoring group), in the hits' order, neither
// sorted nor cut.
[[nodiscard]] std::vector<RelocalizationGroup> RelocalizationCandidateGroups(
    const std::vector<bow::DatabaseHit>& hits, const map::CovisibilityIndex& covisibility,
    size_t group_neighbours);

// A candidate chosen by SelectRelocalizationCandidates: the index of its map
// in the per-map list, its Frame and its group score.
struct RelocalizationCandidateRef {
    size_t map_index = 0;
    map::FrameId frame{};
    double score = 0.0;
};

struct RelocalizationSelection {
    // By group score descending, at most max_candidates of them. Equal scores
    // keep the order of the maps, and within a map the order of its groups.
    std::vector<RelocalizationCandidateRef> candidates;
    // How many groups passed the cut (candidates.size() without the cap).
    size_t num_before_cap = 0;
};

// The cross-map half of the candidate selection (D-11): the groups of every
// map (`per_map`, from RelocalizationCandidateGroups) are cut against the
// best group score over all maps (groups below min_group_score_ratio x the
// best are dropped; a group at exactly the ratio is kept), ranked by score
// and capped to the best `max_candidates` (a cap of exactly the number of
// groups keeps them all). Throws std::invalid_argument when max_candidates is 0.
// The scores are comparable across maps: each is a sum of bow::Score
// of the same query BowVector against Frames' BowVectors, which do not depend
// on the database holding them.
[[nodiscard]] RelocalizationSelection SelectRelocalizationCandidates(
    const std::vector<std::vector<RelocalizationGroup>>& per_map, double min_group_score_ratio,
    size_t max_candidates);

// Spec section 4.2 (ORB-SLAM3 DetectRelocalizationCandidates, after the
// database query) over one map: the grouping (RelocalizationCandidateGroups),
// each group with a score >= min_group_score_ratio x the best group giving
// its best-scoring Frame. Returns those Frames, once each, by group score
// descending (ties by the hits' order).
[[nodiscard]] std::vector<map::FrameId> RelocalizationCandidates(
    const std::vector<bow::DatabaseHit>& hits, const map::CovisibilityIndex& covisibility,
    size_t group_neighbours, double min_group_score_ratio);

struct RelocalizationResult {
    bool success = false;
    geometry::RigidTransformation T_cw;
    map::MapId map_id{};           // the map of `frame` (the winner's), on success
    map::FrameId frame{};          // the candidate Frame relocalized against
    std::vector<int64_t> matches;  // per (left) feature: inlier MapPointId value or -1
    size_t inliers = 0;
    // How far the attempt got (also on failure).
    size_t num_candidates = 0;  // after grouping and the max_candidates cap
    size_t num_matched_candidates = 0;  // with >= min_bow_matches SearchByBoW matches
    size_t num_hypotheses = 0;          // RANSAC poses that went to verification
    size_t best_verified_inliers = 0;   // most inliers a verification reached
    // Candidate groups that passed the cut over all maps, before the
    // max_candidates cap (D-11: what the cap is derived from).
    size_t num_candidates_before_cap = 0;
};

// A map the relocalizer searches: its id (RelocalizationResult::map_id names
// the winner's) and its replica, which the caller keeps alive for the call.
template <typename TFeatureExtractor>
struct RelocalizationMap {
    map::MapId map_id{};
    const MapReplica<TFeatureExtractor>* replica = nullptr;
};

// Relocalizes `measurement` in `replica` (spec sections 4.2-4.5):
//   1. the current frame's BoW (the Mapper's levels_up), queried in the
//      replica's Frame database; hits whose Frame is gone are skipped;
//   2. candidates grouped by covisibility (RelocalizationCandidates);
//   3. SearchByBoW against each candidate; fewer than min_bow_matches drop it;
//   4. rounds of P3P RANSAC on the left camera: each round gives every live
//      candidate up to ransac_iterations_per_round more iterations, as a
//      fresh SolvePnPRansac call with its own seed (from the measurement
//      timestamp, the candidate Frame and the round), until it has used
//      ransac_max_iterations;
//   5. a RANSAC pose is refined by OptimizePose over all of the candidate's
//      SearchByBoW matches; fewer than min_refined_inliers drop the candidate;
//   6. below min_inliers, the candidate Frame's other points are projected
//      (features::SearchFromFrame; `matcher` gives its level scale, ray-angle
//      limit and orientation check) and the pose optimized again, a second
//      time with the narrower window when the count is strictly between
//      min_second_pass_inliers and min_inliers.
// The first candidate reaching min_inliers wins. Deterministic. The
// measurement must be stereo-matched if binocular.
//
// This form searches the one `replica` (its map_id() in the result).
template <typename TFeatureExtractor>
[[nodiscard]] RelocalizationResult Relocalize(const MapReplica<TFeatureExtractor>& replica,
                                              const features::TMeasurement<TFeatureExtractor>& measurement,
                                              const bow::Vocabulary<TFeatureExtractor>& vocabulary,
                                              const RelocalizationOptions& options,
                                              const PoseRefinement& refinement,
                                              const features::ProjectionMatcherOptions& matcher);

// The same attempt over several maps at once (D-11), steps 1-6 above with
// these differences. Step 1 queries every map's Frame database with the one
// BowVector, each with its own min_common_words_ratio threshold (relative to
// that database's best Frame); step 2 groups each map's hits with that map's
// covisibility, then cuts against the best group score over all maps and
// ranks all groups together, and only the first options.max_candidates are
// verified, in that order (SelectRelocalizationCandidates). Each carries its map's replica through SearchByBoW,
// the optimizations and the projection passes.
// Equal group scores keep the order of `maps`, so the caller decides which
// map wins a tie (the Tracker passes the active map first). A null replica
// is skipped. result.map_id is the winner's.
template <typename TFeatureExtractor>
[[nodiscard]] RelocalizationResult Relocalize(const std::vector<RelocalizationMap<TFeatureExtractor>>& maps,
                                              const features::TMeasurement<TFeatureExtractor>& measurement,
                                              const bow::Vocabulary<TFeatureExtractor>& vocabulary,
                                              const RelocalizationOptions& options,
                                              const PoseRefinement& refinement,
                                              const features::ProjectionMatcherOptions& matcher);

} // namespace voyahslam::tracking

#endif // VOYAHSLAM_TRACKING_RELOCALIZER_H
