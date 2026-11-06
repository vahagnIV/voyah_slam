#ifndef VOYAHSLAM_LOOP_CLOSING_LOOP_CLOSER_H
#define VOYAHSLAM_LOOP_CLOSING_LOOP_CLOSER_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <utility>
#include <vector>
#include <voyahslam/bow/vocabulary.h>
#include <voyahslam/events/event_node.h>
#include <voyahslam/events/listener.h>
#include <voyahslam/events/loop_candidates.h>
#include <voyahslam/events/loop_detected.h>
#include <voyahslam/events/loop_kind.h>
#include <voyahslam/events/loop_rejected.h>
#include <voyahslam/events/map_transaction.h>
#include <voyahslam/events/tracking_lost.h>
#include <voyahslam/events/worker_thread.h>
#include <voyahslam/geometry/sim3.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/loop_closing/common_region.h>
#include <voyahslam/map/frame_id.h>
#include <voyahslam/map/map_id.h>
#include <voyahslam/map/map_point_id.h>
#include <voyahslam/tracking/atlas_replica.h>
#include <voyahslam/tracking/map_replica.h>

namespace voyahslam::loop_closing {

// The LoopCloser's queries so far: detected, dropped from the backlog, the
// detection time per detected query, and the Mapper's rejections (accepted
// into the region memory) with the candidates they suppressed.
struct QueryStats {
    size_t detected = 0;
    size_t dropped = 0;
    size_t rejections_received = 0;
    size_t suppressed_candidates = 0;
    double total_seconds = 0.0;
    double max_seconds = 0.0;
};

// Test access to the LoopCloser's thread-affine state (defined by the tests).
struct LoopCloserTestAccess;

// Detects loops and merges on its own replica of the Atlas and publishes
// LoopDetected (ORB-SLAM3 NewDetectCommonRegions); the Mapper closes them.
// Consumes the Mapper's MapTransactions; runs on its own thread; never
// modifies map objects. Opt-in: unless LoopCloserOptions::enabled is set (it
// is off by default), or without a vocabulary, it only acknowledges what it
// receives.
//
// Each transaction is applied to the replica on receipt, which releases it
// (a slow detector never holds the Mapper's transactions); every Frame it
// adds is queued as a query, the oldest dropped beyond max_query_backlog.
// Queries are detected one at a time, once the map has min_map_frames
// Frames; one culled while queued is skipped.
// There are two pending regions, each with its own confirmations and
// failures: a loop region (in the active map) and a merge region (in an
// inactive map). Each pending region (one confirmed at least once) is first
// checked against the query with RefineCommonRegion; a confirmation counts, a
// failure counts towards max_unconfirmed_queries, after which the region is
// dropped. Unless one of them is then confirmed required_coincidences times,
// DetectNBestCandidates splits the database hits into loop candidates (the
// active map) and merge candidates (the inactive maps), and DetectCommonRegion
// verifies each list whose region was not confirmed by this query; its
// region, with its covisible confirmations, becomes the pending one. At
// required_coincidences confirmations LoopDetected is published for the
// latest confirming query and the region is dropped: a merge (match_map_id
// is the inactive map's) before a loop; a loop confirmed at the same query as
// a merge is dropped unpublished (ORB-SLAM3 handles mbMergeDetected first).
// With LoopCloserOptions::publish_candidates (off by default) it also
// publishes, once per query that evaluated a candidate or confirmation, an
// events::LoopCandidates with a plain-data record of each (D-17, D-21; the
// Mapper ignores it).
// LoopDetected has priority unless one was already published at the
// replica's map epoch (a repeat found before its correction arrived).
// A higher epoch of the active map (a loop correction or a global-BA merge,
// whose coordinates differ from the pending loop region's) drops the pending
// loop region; a higher epoch or the removal of the merge region's map drops
// the pending merge region.
// LoopRejected (the Mapper dropped a correction it attempted) is consumed
// too: the pending region of that kind in the rejected match Frame's window is
// dropped, and the region is remembered (kind, match map, the window, the
// rejected query; at most max_rejected_regions, the oldest forgotten first, not
// tied to the map epoch: whether two places look alike is a property of the
// world). Candidates of that kind in the window are then erased before
// verification, for the rejected query and the Frames covisible with it, so a
// look-alike persisting over many queries is not published again. A DryRun
// rejection is ignored (the Mapper only measured); a TooFewObservations one
// (the windows held too few observations to judge the correction, which says
// nothing about the place) is counted and resets the last published epoch but
// is not remembered and leaves the pending region, so the region is tried again;
// EvaluationFailed is remembered like a bar failure. A rejection whose kind
// contradicts its map ids, naming an unknown map or Frame, or with a
// non-finite share is ignored (plain data that may come from a remote
// producer). A rejection resets the last published epoch: nothing was
// applied, so the next loop is urgent again.
// The replica is an AtlasReplica (the replica rule: atlas_replica.h); queries
// are Frames of the active map only. A change of the active map (a new map,
// or none after the Mapper drops or deactivates a finally lost map) drops
// both pending regions and the queries. A TrackingLost changes nothing: the
// Mapper's transaction does.
//
// Thread safety. Every public accessor is either atomic (any thread) or a
// lifecycle call (Start, Stop) or the test hook setter; ProcessPending() is private.
// The replica and the worker-written statistics are private (tests read them
// through LoopCloserTestAccess): apps read the map through
// mapping::MapFollower, and the query figures are in the Stop() summary log.
template <typename TFeatureExtractor>
class LoopCloser : public events::EventNode {
public:
    using TVocabulary = bow::Vocabulary<TFeatureExtractor>;

    // `vocabulary` (may be null) is immutable and shared read-only with the
    // Mapper and the Tracker.
    explicit LoopCloser(LoopCloserOptions options = {}, std::shared_ptr<const TVocabulary> vocabulary = nullptr)
        : EventNode("LoopCloser"), options_(options), vocabulary_(std::move(vocabulary)) {}
    // Stops the worker before any member it uses is destroyed.
    ~LoopCloser();

    // Lifecycle (D-10..D-12): Created -> Running -> Stopped, Stopped is terminal.
    // Start() twice or after Stop() throws UsageError; Stop() before Start() moves
    // to Stopped; Stop() is idempotent and every concurrent call returns only after
    // the worker is joined. Both are safe from any thread, except that Stop() on
    // the component's own worker thread throws UsageError (it would join itself), in
    // every state, also while another thread is stopping or starting it.
    void Start();
    void Stop();
    // True on this component's own worker thread (a sync handler or other callback
    // it runs), where Stop() is refused with UsageError. Any thread.
    [[nodiscard]] bool OnWorkerThread() const { return worker_.OnWorkerThread(); }

    // Tests: `hook` is called on the LoopCloser's thread before each query is
    // detected (a slow detector, or one the Mapper outpaces). Set it while
    // the worker is stopped.
    void set_query_hook(std::function<void(map::FrameId)> hook) { query_hook_ = std::move(hook); }

private:
    friend struct LoopCloserTestAccess;

    // Drains the inbox, applying each transaction and queueing its new Frames
    // as queries (dropping the oldest beyond max_query_backlog), then detects
    // the oldest query. Returns true iff an event or a query was processed.
    // Called by the worker thread; tests drive it synchronously through
    // LoopCloserTestAccess::ProcessPending (never concurrently with a running worker).
    [[nodiscard]] bool ProcessPending();

    // LoopCloser-thread state; tests that drive ProcessPending() synchronously
    // read it through LoopCloserTestAccess. Apps read the map through
    // mapping::MapFollower.
    [[nodiscard]] const tracking::AtlasReplica<TFeatureExtractor>& atlas() const { return atlas_; }
    // The active map; empty if there is none.
    [[nodiscard]] const tracking::MapReplica<TFeatureExtractor>& map_replica() const {
        return atlas_.active_or_empty();
    }
    // Confirmations of the pending region; 0 if none.
    [[nodiscard]] size_t num_coincidences() const { return pending_ ? pending_->num_coincidences : 0; }
    // The last DetectCommonRegion's gates.
    [[nodiscard]] const CommonRegionStats& last_stats() const { return last_stats_; }
    // Confirmations of the pending merge region; 0 if none.
    [[nodiscard]] size_t num_merge_coincidences() const {
        return pending_merge_ ? pending_merge_->num_coincidences : 0;
    }
    // The last merge detection's gates (DetectCommonRegion on the merge
    // candidates).
    [[nodiscard]] const CommonRegionStats& last_merge_stats() const { return last_merge_stats_; }
    // The worker's query figures (also in the Stop() summary log).
    [[nodiscard]] const QueryStats& query_stats() const { return query_stats_; }
    // Regions the Mapper rejected that are remembered.
    [[nodiscard]] size_t num_rejected_regions() const { return rejected_regions_.size(); }

    // A region being confirmed (ORB-SLAM3 mpLoopMatchedKF,
    // mpLoopLastCurrentKF, mg2oLoopSlw, mnLoopNumCoincidences,
    // mnLoopNumNotFound, and their Merge counterparts). S_last_world takes
    // the match map's world to last_query's camera.
    struct PendingRegion {
        map::FrameId match_frame;
        map::MapId match_map{0};
        uint32_t match_epoch = 0;  // the match map's epoch at detection
        map::FrameId last_query;
        geometry::Sim3 S_last_world;
        std::vector<std::optional<map::MapPointId>> matches;  // per last_query feature
        size_t num_coincidences = 0;
        size_t num_not_found = 0;
    };

    // A region the Mapper rejected: not searched again while a candidate of
    // `kind` in `match_window` (of `match_map`) is found for `query` or a
    // Frame covisible with it.
    struct RejectedRegion {
        events::LoopKind kind = events::LoopKind::Loop;
        map::MapId match_map{0};
        std::set<map::FrameId> match_window;
        map::FrameId query;
    };

    void ApplyEvent(const events::Event& event);
    // Drops the pending region of the rejection's kind if it is in the
    // rejected window, remembers the region, resets last_loop_epoch_ (a
    // TooFewObservations rejection only resets it).
    void OnLoopRejected(const events::LoopRejected& rejected);
    // True iff `candidate` (of `kind`) lies in a remembered rejected window
    // whose query is the current one or in `query_neighbourhood` (the query
    // and the Frames covisible with it).
    [[nodiscard]] bool IsSuppressed(events::LoopKind kind, const RegionCandidate& candidate,
                                    const std::set<map::FrameId>& query_neighbourhood) const;
    // Erases the suppressed candidates of `kind` from `out_candidates`;
    // counts them.
    void Suppress(events::LoopKind kind, const std::set<map::FrameId>& query_neighbourhood,
                  std::vector<RegionCandidate>& out_candidates);
    // Detects `query` unless it was culled while queued; times it.
    void DetectQuery(map::FrameId query);
    void DetectRegions(map::FrameId query);
    // Publishes the records `query` collected (query_records_), if asked to and
    // there are any; clears them.
    void PublishCandidates(map::FrameId query);
    // Checks `out_pending` (if confirmed at least once) against `query`
    // (DetectAndReffineSim3FromLastKF); true iff it confirmed. Drops it after
    // max_unconfirmed_queries failures in a row, or at once if its last query
    // or match map is gone.
    bool ConfirmPending(std::optional<PendingRegion>& out_pending, map::FrameId query);
    // Verifies `candidates` (DetectCommonRegionsFromBoW) into `out_pending`
    // unless none matches; `kind` names it in the log.
    void DetectPending(map::FrameId query, const std::vector<RegionCandidate>& candidates, const char* kind,
                       std::optional<PendingRegion>& out_pending, CommonRegionStats& out_stats);
    [[nodiscard]] bool Confirmed(const std::optional<PendingRegion>& pending) const {
        return pending && pending->num_coincidences >= options_.required_coincidences;
    }
    void PublishLoop(map::FrameId query, const PendingRegion& region);
    // Adds `stats`' records to query_records_ if they are to be published.
    void CollectRecords(const CommonRegionStats& stats);
    void LogNormalRejections(const CommonRegionStats& stats);
    void LogDriftRejections(const CommonRegionStats& stats);

    const LoopCloserOptions options_;
    const std::shared_ptr<const TVocabulary> vocabulary_;
    events::Listener inbox_listener_ = inbox_.GetListener();

    // LoopCloser-thread state.
    tracking::AtlasReplica<TFeatureExtractor> atlas_;
    std::optional<PendingRegion> pending_;
    std::optional<PendingRegion> pending_merge_;
    // Regions the Mapper rejected, oldest first (at most max_rejected_regions).
    std::deque<RejectedRegion> rejected_regions_;
    // Frames applied, awaiting detection (at most max_query_backlog after
    // each drain of the inbox).
    std::deque<map::FrameId> queries_;
    bool dropping_queries_ = false;  // since the backlog was last empty
    // (map, epoch) of the last loop published.
    std::optional<std::pair<map::MapId, uint32_t>> last_loop_epoch_;
    // The records of the query being detected (only with publish_candidates).
    std::vector<events::LoopCandidateRecord> query_records_;
    CommonRegionStats last_stats_;
    CommonRegionStats last_merge_stats_;
    QueryStats query_stats_;
    std::function<void(map::FrameId)> query_hook_;

    CLASS_LOGGER(LoopCloser);

    // Last member: constructed after, and stopped before, everything it uses.
    events::WorkerThread worker_{wake_signal()};
};

} // namespace voyahslam::loop_closing

#endif // VOYAHSLAM_LOOP_CLOSING_LOOP_CLOSER_H
