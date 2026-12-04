#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <variant>
#include <voyahslam/features/bow_matcher.h>
#include <voyahslam/features/instantiation.h>
#include <voyahslam/geometry/pnp.h>
#include <voyahslam/mapping/mapper.h>
#include <voyahslam/features/projection_matcher.h>
#include <voyahslam/tracking/relocalizer.h>

namespace voyahslam::tracking {
namespace {

using features::LeftOf;

bool IsFinite(const geometry::RigidTransformation& T) {
    return T.rotation().allFinite() && T.translation().allFinite();
}

// SplitMix64 finalizer.
uint64_t Mix(uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
}

// The RANSAC seed of one candidate in one round: reproducible per
// measurement, different per candidate and round.
uint64_t RansacSeed(double timestamp, map::FrameId frame, int round) {
    return Mix(Mix(Mix(std::bit_cast<uint64_t>(timestamp)) ^ frame.value) ^ static_cast<uint64_t>(round));
}

// One candidate Frame with its map's replica, its SearchByBoW matches and its
// RANSAC state.
template <typename TFeatureExtractor>
struct Candidate {
    const MapReplica<TFeatureExtractor>* replica = nullptr;
    map::MapId map_id{};
    map::FrameId frame;
    std::vector<int64_t> matches;  // per current (left) feature: MapPointId value or -1
    // The RANSAC input, per match.
    std::vector<geometry::TPoint3DF> world;
    std::vector<geometry::TPoint2DF> pixels;
    std::vector<double> sigmas;
    int iterations = 0;  // RANSAC iterations used
    bool alive = true;
};

} // namespace

template <typename TFeatureExtractor>
MatchedPose OptimizeMatchedPose(const MapReplica<TFeatureExtractor>& replica,
                                const features::TMeasurement<TFeatureExtractor>& measurement,
                                const geometry::RigidTransformation& initial_T_cw,
                                std::vector<int64_t> matches, const PoseRefinement& refinement) {
    const auto& left = LeftOf<TFeatureExtractor>(measurement);
    const auto* binocular = std::get_if<features::TBinocularMeasurement<TFeatureExtractor>>(&measurement);

    std::vector<optimization::PoseObservation> observations;
    std::vector<size_t> feature_of;  // per observation
    for (size_t i = 0; i < matches.size(); ++i) {
        if (matches[i] < 0) {
            continue;
        }
        const map::MapPointId id{static_cast<uint32_t>(matches[i])};
        if (!replica.IsAlive(id)) {
            matches[i] = -1;
            continue;
        }
        const auto feature = static_cast<Eigen::Index>(i);
        optimization::PoseObservation observation{
            replica.Position(id), left.distorted_points().col(feature), std::nullopt,
            refinement.sigma_px * std::pow(refinement.level_scale, left.levels()(feature))};
        if (binocular) {
            const int right = binocular->right_indices()(feature);
            if (right >= 0) {
                observation.right = binocular->right().distorted_points().col(right);
            }
        }
        observations.push_back(observation);
        feature_of.push_back(i);
    }

    MatchedPose pose;
    pose.num_matches = observations.size();
    std::optional<optimization::StereoCameras> stereo;
    if (binocular) {
        stereo = optimization::StereoCameras{binocular->right().camera(), binocular->rig().T_rl};
    }
    const optimization::PoseOptimizationResult result = optimization::OptimizePose(
        initial_T_cw, left.camera(), stereo, observations, refinement.optimization);
    if (!result.success || !IsFinite(result.T_cw)) {
        pose.T_cw = initial_T_cw;
        pose.matches.assign(matches.size(), -1);
        return pose;
    }
    for (size_t k = 0; k < observations.size(); ++k) {
        if (!result.inlier[k]) {
            matches[feature_of[k]] = -1;
        }
    }
    pose.T_cw = result.T_cw;
    pose.matches = std::move(matches);
    pose.num_inliers = result.num_inliers;
    return pose;
}

std::vector<RelocalizationGroup> RelocalizationCandidateGroups(const std::vector<bow::DatabaseHit>& hits,
                                                               const map::CovisibilityIndex& covisibility,
                                                               size_t group_neighbours) {
    std::unordered_map<uint32_t, double> score_of;  // by FrameId::value
    for (const bow::DatabaseHit& hit : hits) {
        score_of.emplace(hit.frame.value, hit.score);
    }

    std::vector<RelocalizationGroup> groups;
    groups.reserve(hits.size());
    for (const bow::DatabaseHit& hit : hits) {
        RelocalizationGroup group{hit.frame, hit.score};
        double best_score = hit.score;
        for (const auto& [neighbour, shared] : covisibility.Covisible(hit.frame, group_neighbours)) {
            const auto it = score_of.find(neighbour.value);
            if (it == score_of.end()) {
                continue;
            }
            group.score += it->second;
            if (it->second > best_score) {
                best_score = it->second;
                group.frame = neighbour;
            }
        }
        groups.push_back(group);
    }

    // Once per Frame: the group of the highest score, the earliest on a tie.
    std::unordered_map<uint32_t, size_t> winner_of;  // by FrameId::value, an index into groups
    for (size_t i = 0; i < groups.size(); ++i) {
        const auto [it, inserted] = winner_of.emplace(groups[i].frame.value, i);
        if (!inserted && groups[i].score > groups[it->second].score) {
            it->second = i;
        }
    }
    std::vector<RelocalizationGroup> unique;
    unique.reserve(winner_of.size());
    for (size_t i = 0; i < groups.size(); ++i) {
        if (winner_of.at(groups[i].frame.value) == i) {
            unique.push_back(groups[i]);
        }
    }
    return unique;
}

RelocalizationSelection SelectRelocalizationCandidates(const std::vector<std::vector<RelocalizationGroup>>& per_map,
                                                       double min_group_score_ratio, size_t max_candidates) {
    if (max_candidates == 0) {
        throw std::invalid_argument("SelectRelocalizationCandidates: max_candidates must be at least 1");
    }
    std::vector<RelocalizationCandidateRef> ranked;
    double best_group_score = 0.0;
    for (size_t map_index = 0; map_index < per_map.size(); ++map_index) {
        for (const RelocalizationGroup& group : per_map[map_index]) {
            ranked.push_back({map_index, group.frame, group.score});
            best_group_score = std::max(best_group_score, group.score);
        }
    }

    // Stable: equal group scores keep the maps' order, then the groups' order.
    std::stable_sort(ranked.begin(), ranked.end(), [](const RelocalizationCandidateRef& a,
                                                      const RelocalizationCandidateRef& b) {
        return a.score > b.score;
    });
    const double min_score = min_group_score_ratio * best_group_score;
    RelocalizationSelection selection;
    for (const RelocalizationCandidateRef& candidate : ranked) {
        if (candidate.score < min_score) {
            break;
        }
        selection.candidates.push_back(candidate);
    }
    selection.num_before_cap = selection.candidates.size();
    if (selection.candidates.size() > max_candidates) {
        selection.candidates.resize(max_candidates);
    }
    return selection;
}

std::vector<map::FrameId> RelocalizationCandidates(const std::vector<bow::DatabaseHit>& hits,
                                                   const map::CovisibilityIndex& covisibility,
                                                   size_t group_neighbours, double min_group_score_ratio) {
    const RelocalizationSelection selection = SelectRelocalizationCandidates(
        {RelocalizationCandidateGroups(hits, covisibility, group_neighbours)}, min_group_score_ratio,
        std::numeric_limits<size_t>::max());
    std::vector<map::FrameId> candidates;
    candidates.reserve(selection.candidates.size());
    for (const RelocalizationCandidateRef& candidate : selection.candidates) {
        candidates.push_back(candidate.frame);
    }
    return candidates;
}

template <typename TFeatureExtractor>
RelocalizationResult Relocalize(const MapReplica<TFeatureExtractor>& replica,
                                const features::TMeasurement<TFeatureExtractor>& measurement,
                                const bow::Vocabulary<TFeatureExtractor>& vocabulary,
                                const RelocalizationOptions& options, const PoseRefinement& refinement,
                                const features::ProjectionMatcherOptions& matcher) {
    return Relocalize(std::vector<RelocalizationMap<TFeatureExtractor>>{{replica.map_id(), &replica}},
                      measurement, vocabulary, options, refinement, matcher);
}

template <typename TFeatureExtractor>
RelocalizationResult Relocalize(const std::vector<RelocalizationMap<TFeatureExtractor>>& maps,
                                const features::TMeasurement<TFeatureExtractor>& measurement,
                                const bow::Vocabulary<TFeatureExtractor>& vocabulary,
                                const RelocalizationOptions& options, const PoseRefinement& refinement,
                                const features::ProjectionMatcherOptions& matcher) {
    if (options.max_candidates == 0) {
        throw std::invalid_argument("RelocalizationOptions::max_candidates must be at least 1");
    }
    RelocalizationResult result;
    const auto& current = LeftOf<TFeatureExtractor>(measurement);
    const auto num_features = static_cast<size_t>(current.points().cols());
    if (num_features == 0) {
        return result;
    }

    // 1. Database query of every map, with the Mapper's FeatureVector levels.
    bow::BowVector current_bow;
    bow::FeatureVector current_features;
    vocabulary.Transform(current.descriptors(), mapping::Mapper<TFeatureExtractor>::kBowLevelsUp,
                         current_bow, current_features);
    std::vector<const RelocalizationMap<TFeatureExtractor>*> searched;  // the maps with a replica
    std::vector<std::vector<RelocalizationGroup>> groups;               // per searched map
    for (const RelocalizationMap<TFeatureExtractor>& entry : maps) {
        if (entry.replica == nullptr) {
            continue;
        }
        const MapReplica<TFeatureExtractor>& replica = *entry.replica;
        std::vector<bow::DatabaseHit> hits = replica.database().Query(current_bow, options.min_common_words_ratio);
        // The replica drops a removed Frame from its database too; a hit
        // without its Frame is skipped all the same.
        std::erase_if(hits, [&](const bow::DatabaseHit& hit) { return replica.keyframe(hit.frame) == nullptr; });
        searched.push_back(&entry);
        groups.push_back(RelocalizationCandidateGroups(hits, replica.covisibility(), options.group_neighbours));
    }

    // 2.-3. Candidate groups over all maps, then SearchByBoW against each
    // candidate.
    features::BowMatchOptions bow_options;
    bow_options.nn_ratio = options.nn_ratio;
    std::vector<Candidate<TFeatureExtractor>> candidates;
    const RelocalizationSelection selection = SelectRelocalizationCandidates(
        groups, options.min_group_score_ratio, options.max_candidates);
    result.num_candidates = selection.candidates.size();
    result.num_candidates_before_cap = selection.num_before_cap;
    for (const RelocalizationCandidateRef& ref : selection.candidates) {
        const RelocalizationMap<TFeatureExtractor>& entry = *searched[ref.map_index];
        const MapReplica<TFeatureExtractor>& replica = *entry.replica;
        const map::FrameId frame = ref.frame;
        const ReplicaKeyFrame<TFeatureExtractor>* keyframe = replica.keyframe(frame);
        if (keyframe == nullptr) {
            continue;
        }
        const auto& frame_measurement = LeftOf<TFeatureExtractor>(keyframe->measurement());
        std::vector<std::optional<map::MapPointId>> frame_points(
            static_cast<size_t>(frame_measurement.points().cols()));
        for (const auto& [feature, point] : keyframe->observations) {
            if (feature < frame_points.size() && replica.IsAlive(point)) {
                frame_points[feature] = point;
            }
        }
        const std::vector<std::optional<map::MapPointId>> found = features::SearchByBoW<TFeatureExtractor>(
            frame_measurement, keyframe->features, frame_points, current, current_features, bow_options);

        Candidate<TFeatureExtractor> candidate{&replica, entry.map_id, frame,
                                               std::vector<int64_t>(num_features, -1)};
        for (size_t i = 0; i < found.size(); ++i) {
            if (!found[i]) {
                continue;
            }
            const auto feature = static_cast<Eigen::Index>(i);
            candidate.matches[i] = static_cast<int64_t>(found[i]->value);
            candidate.world.push_back(replica.Position(*found[i]));
            candidate.pixels.push_back(current.distorted_points().col(feature));
            candidate.sigmas.push_back(refinement.sigma_px *
                                       std::pow(refinement.level_scale, current.levels()(feature)));
        }
        if (candidate.world.size() >= options.min_bow_matches) {
            candidates.push_back(std::move(candidate));
        }
    }

    // 4.-6. Rounds of RANSAC, each verified at once.
    const double timestamp = std::visit([](const auto& m) { return m.timestamp(); }, measurement);
    result.num_matched_candidates = candidates.size();
    size_t num_alive = candidates.size();
    for (int round = 0; num_alive > 0; ++round) {
        for (Candidate<TFeatureExtractor>& candidate : candidates) {
            if (!candidate.alive) {
                continue;
            }
            geometry::PnpOptions pnp;
            pnp.max_iterations = std::min(options.ransac_iterations_per_round,
                                          options.ransac_max_iterations - candidate.iterations);
            pnp.confidence = options.ransac_confidence;
            pnp.min_inliers = options.ransac_min_inliers;
            pnp.seed = RansacSeed(timestamp, candidate.frame, round);
            pnp.solver = options.pnp_solver;
            const geometry::PnpResult ransac =
                geometry::SolvePnPRansac(current.camera(), candidate.world, candidate.pixels, candidate.sigmas, pnp);
            candidate.iterations += std::max(pnp.max_iterations, 1);
            const auto drop = [&] {
                candidate.alive = false;
                --num_alive;
            };
            if (!ransac.success) {
                if (candidate.iterations >= options.ransac_max_iterations) {
                    drop();
                }
                continue;
            }

            // Refined over all of the candidate's matches (Ruling F): the
            // robust rounds drop the outliers.
            ++result.num_hypotheses;
            const MapReplica<TFeatureExtractor>& replica = *candidate.replica;
            MatchedPose pose =
                OptimizeMatchedPose(replica, measurement, ransac.T_cw, candidate.matches, refinement);
            result.best_verified_inliers = std::max(result.best_verified_inliers, pose.num_inliers);
            if (pose.num_inliers < options.min_refined_inliers) {
                drop();
                continue;
            }
            if (pose.num_inliers < options.min_inliers) {
                // The candidate Frame's other points (ORB-SLAM3 SearchByProjection
                // with a KeyFrame: fixed radius, no ratio test).
                const ReplicaKeyFrame<TFeatureExtractor>& keyframe = *replica.keyframe(candidate.frame);
                const auto& frame_measurement = LeftOf<TFeatureExtractor>(keyframe.measurement());
                const auto project = [&](double window, double max_distance) {
                    features::SearchFromFrame<TFeatureExtractor>(current, pose.T_cw, frame_measurement,
                                                                 keyframe.observations, replica, pose.matches,
                                                                 window, max_distance, matcher);
                    pose = OptimizeMatchedPose(replica, measurement, pose.T_cw, std::move(pose.matches),
                                               refinement);
                };
                project(options.first_pass_window, options.first_pass_max_distance);
                if (pose.num_inliers > options.min_second_pass_inliers &&
                    pose.num_inliers < options.min_inliers) {
                    project(options.second_pass_window, options.second_pass_max_distance);
                }
            }
            result.best_verified_inliers = std::max(result.best_verified_inliers, pose.num_inliers);
            if (pose.num_inliers >= options.min_inliers) {
                result.success = true;
                result.T_cw = pose.T_cw;
                result.map_id = candidate.map_id;
                result.frame = candidate.frame;
                result.matches = std::move(pose.matches);
                result.inliers = pose.num_inliers;
                return result;
            }
            // Not verified: RANSAC goes on in later rounds while it has
            // iterations left (ORB-SLAM3).
            if (candidate.iterations >= options.ransac_max_iterations) {
                drop();
            }
        }
    }
    return result;
}

#define INSTANTIATE_RELOCALIZER(FE)                                                                     \
    template MatchedPose OptimizeMatchedPose<FE>(const MapReplica<FE>&, const features::TMeasurement<FE>&, \
                                                 const geometry::RigidTransformation&, std::vector<int64_t>, \
                                                 const PoseRefinement&);                                \
    template RelocalizationResult Relocalize<FE>(const MapReplica<FE>&, const features::TMeasurement<FE>&, \
                                                 const bow::Vocabulary<FE>&, const RelocalizationOptions&, \
                                                 const PoseRefinement&, const features::ProjectionMatcherOptions&); \
    template RelocalizationResult Relocalize<FE>(const std::vector<RelocalizationMap<FE>>&,            \
                                                 const features::TMeasurement<FE>&,                    \
                                                 const bow::Vocabulary<FE>&, const RelocalizationOptions&, \
                                                 const PoseRefinement&, const features::ProjectionMatcherOptions&);

INSTANTIATE_RELOCALIZER(features::OrbFeatureExtractor)

#undef INSTANTIATE_RELOCALIZER

} // namespace voyahslam::tracking
