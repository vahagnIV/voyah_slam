#ifndef VOYAHSLAM_EXAMPLES_FULL_SLAM_FULL_SLAM_COMMON_H
#define VOYAHSLAM_EXAMPLES_FULL_SLAM_FULL_SLAM_COMMON_H

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>
#include <Eigen/Geometry>
#include <voyahslam/bow/vocabulary.h>
#include <voyahslam/events/async_observer.h>
#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/events/loop_candidates.h>
#include <voyahslam/events/loop_detected.h>
#include <voyahslam/events/loop_rejected.h>
#include <voyahslam/geometry/pnp.h>
#include <voyahslam/mapping/map_follower.h>
#include <voyahslam/mapping/map_snapshot.h>
#include <voyahslam/mapping/mapper.h>
#include <voyahslam/tracking/tracker.h>

namespace voyahslam::full_slam {

// ORB settings (ORB-SLAM3 defaults for TUM-VI); will move to configuration.
constexpr size_t kNumFeatures = 1500;
constexpr double kScaleFactor = 1.2;
constexpr size_t kNumLevels = 8;
constexpr unsigned kInitThresholdFast = 20;
constexpr unsigned kMinThresholdFast = 7;

// Frames first..last (inclusive, 0-based).
struct FrameRange {
    size_t first = 0;
    size_t last = 0;

    [[nodiscard]] bool Contains(size_t frame) const { return frame >= first && frame <= last; }
};

struct Options {
    std::filesystem::path dataset;
    double rate = 1.0;  // playback speed; 0 = as fast as possible
    size_t max_frames = std::numeric_limits<size_t>::max();
    bool show = false;  // display frames with keypoints (voyahviz)
    bool viewer = false;  // open the 3D map viewer (Pangolin)
    std::filesystem::path trajectory_out;  // empty: no trajectory file
    std::filesystem::path vocabulary;  // binary bag-of-words vocabulary; empty: none
    // Loop closing (opt-in; needs the vocabulary, which serves relocalization
    // either way).
    bool loop_closing = false;
    // Global BA after each loop correction (on with loop closing; the flag
    // compares the essential graph alone with it followed by global BA).
    bool global_ba = true;
    // Time budget of one global BA run in seconds (GlobalBaOptions::time_budget_s); empty: the flag
    // was not given and the library's default applies (infinity is a value: no budget).
    std::optional<double> gba_time_budget_s;
    // Frames fed as measurements without features, at their own timestamps
    // (a simulated camera blackout); one range per --drop_frames, empty: none.
    std::vector<FrameRange> drop_frames;
    // Atlas (ATLAS-01): keep a lost map of enough Frames inactive, so a lost
    // Tracker can relocalize into it (AtlasOptions::keep_lost_maps; off in the
    // library). max_old_maps and reloc_max_candidates are empty when the flag
    // was not given: the library's defaults then apply.
    bool keep_lost_maps = false;
    std::optional<size_t> max_old_maps;          // AtlasOptions::max_old_maps
    std::optional<size_t> reloc_max_candidates;  // RelocalizationOptions::max_candidates
    // Minimal PnP solver of relocalization (D-15 comparison); empty: the library's default (P3P).
    std::optional<geometry::PnpSolver> pnp_solver;  // RelocalizationOptions::pnp_solver

    // True if `frame` lies in any of the --drop_frames ranges.
    [[nodiscard]] bool Drops(size_t frame) const {
        return std::any_of(drop_frames.begin(), drop_frames.end(),
                           [frame](const FrameRange& range) { return range.Contains(frame); });
    }
    // Loop diagnosis: every loop / merge candidate, detection and Mapper
    // rejection as one CSV row (needs loop closing); empty: none.
    std::filesystem::path loop_csv;
    // Tracker input queue: one CSV row per fed frame (QueueMonitor); empty: none.
    std::filesystem::path queue_csv;
    // Measurement mode: every loop and merge correction is attempted, measured
    // and discarded (MapperOptions::loop.dry_run); changes nothing without loop
    // closing.
    bool loop_dry_run = false;
    // Serve a read-only gRPC observer stream on this address (needs a with_grpc
    // build); empty: off. The strings are only parsed here, the apps own the server.
    std::string grpc_address;
    // Seconds the observer keeps serving after playback, so a client can finish
    // reading (0: stop at once).
    double grpc_linger_seconds = 0.0;
};

// True if the key returned by voyahviz::ImageWindow::WaitKey() asks to quit.
inline bool IsQuitKey(int key) { return key == 'q' || key == 27; }

// `a:b` with a <= b; nullopt otherwise.
inline std::optional<FrameRange> ParseFrameRange(const std::string& text) {
    const size_t colon = text.find(':');
    if (colon == std::string::npos || colon == 0 || colon + 1 == text.size()) return std::nullopt;
    const std::string first = text.substr(0, colon);
    const std::string last = text.substr(colon + 1);
    const auto is_number = [](const std::string& s) {
        return std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; });
    };
    if (!is_number(first) || !is_number(last)) return std::nullopt;
    FrameRange range{.first = std::stoul(first), .last = std::stoul(last)};
    if (range.first > range.last) return std::nullopt;
    return range;
}

// A non-negative integer of decimal digits only; nullopt for anything else (a sign, a blank, a
// number too large for size_t).
inline std::optional<size_t> ParseCount(const std::string& text) {
    if (text.empty() || !std::all_of(text.begin(), text.end(), [](char c) { return c >= '0' && c <= '9'; })) {
        return std::nullopt;
    }
    try {
        return std::stoul(text);
    } catch (const std::exception&) {
        return std::nullopt;  // out of range
    }
}

// A non-negative number of seconds: the whole text must be a finite number, zero allowed;
// nullopt for anything else (a sign, trailing text, NaN, infinity).
inline std::optional<double> ParseSeconds(const std::string& text) {
    if (text.empty()) return std::nullopt;
    size_t used = 0;
    double value = 0.0;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception&) {
        return std::nullopt;  // not a number, or out of range
    }
    if (used != text.size() || !std::isfinite(value) || value < 0.0) return std::nullopt;
    return value;
}

// A time budget in seconds: the whole text must be a number above zero ("10s" and "0" are
// rejected; "inf" is accepted and means unbounded); nullopt for anything else, NaN included.
inline std::optional<double> ParseTimeBudget(const std::string& text) {
    if (text.empty()) return std::nullopt;
    size_t used = 0;
    double value = 0.0;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception&) {
        return std::nullopt;  // not a number, or out of range
    }
    if (used != text.size() || !(value > 0.0)) return std::nullopt;
    return value;
}

// Usage: <program> <dataset_root> [--rate=R] [--max-frames=N] [--show] [--viewer]
//                  [--trajectory_out <file>] [--vocabulary <file.bin>] [--loop_closing]
//                  [--no_global_ba] [--gba_time_budget=S] [--drop_frames a:b]... [--keep_lost_maps]
//                  [--max_old_maps=N] [--reloc_max_candidates=N] [--pnp_solver=p3p|mlpnp]
//                  [--loop_csv <file>] [--loop_dry_run] [--grpc=ADDRESS] [--grpc_linger=S]
//                  [--queue_csv <file>]
inline Options ParseOptions(int argc, char** argv) {
    auto usage = [argv]() {
        std::cerr << "Usage: " << argv[0] << " <dataset_root> [--rate=R] [--max-frames=N] [--show] [--viewer]"
                  << " [--trajectory_out <file>] [--vocabulary <file.bin>] [--loop_closing]"
                  << " [--no_global_ba] [--gba_time_budget=S] [--drop_frames a:b]... [--keep_lost_maps]"
                  << " [--max_old_maps=N] [--reloc_max_candidates=N] [--pnp_solver=p3p|mlpnp]"
                  << " [--loop_csv <file>] [--loop_dry_run] [--grpc=ADDRESS] [--grpc_linger=S]"
                  << " [--queue_csv <file>]\n"
                  << "  --rate=R                  playback speed (1 = real time, 0 = as fast as possible)\n"
                  << "  --max-frames=N            stop after N frames\n"
                  << "  --show                    show frames with keypoints (q / Esc to quit)\n"
                  << "  --viewer                  open the 3D map viewer (Pangolin)\n"
                  << "  --trajectory_out <file>   write tracked poses (TUM format, camera-to-world)\n"
                  << "  --vocabulary <file.bin>   bag-of-words vocabulary (binary, see convert_vocabulary)\n"
                  << "  --loop_closing            enable loop closing (needs --vocabulary; off by default)\n"
                  << "  --no_global_ba            no global BA after a loop correction (essential graph only)\n"
                  << "  --gba_time_budget=S       global BA time budget in seconds per run (default: the library's)\n"
                  << "  --drop_frames a:b         feed frames a..b (inclusive, 0-based) without features;"
                  << " may be given more than once\n"
                  << "  --keep_lost_maps          keep a lost map of enough Frames inactive, so a lost Tracker can"
                  << " relocalize into it (default: discard it)\n"
                  << "  --max_old_maps=N          most inactive maps kept at a time, N >= 1 (default: the library's)\n"
                  << "  --reloc_max_candidates=N  relocalization candidates verified per attempt, N >= 1"
                  << " (default: the library's)\n"
                  << "  --pnp_solver=p3p|mlpnp    minimal PnP solver of relocalization: Lambda Twist P3P or MLPnP"
                  << " (default: the library's, p3p)\n"
                  << "  --loop_csv <file>         write loop candidates, detections and rejections (CSV; needs --loop_closing)\n"
                  << "  --loop_dry_run            measurement mode: attempt every loop and merge correction, measure,"
                  << " discard (needs --loop_closing)\n"
                  << "  --grpc=ADDRESS            serve a read-only gRPC observer stream on ADDRESS (e.g. 127.0.0.1:50051;"
                  << " needs a with_grpc build; no TLS or authentication: keep it on loopback or a trusted network)\n"
                  << "  --grpc_linger=S           keep the observer serving S seconds after playback (default 0)\n"
                  << "  --queue_csv <file>        write the Tracker's input queue after every fed frame (CSV)\n";
        std::exit(EXIT_FAILURE);
    };
    Options options;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg.rfind("--rate=", 0) == 0) {
            options.rate = std::stod(arg.substr(7));
        } else if (arg.rfind("--max-frames=", 0) == 0) {
            options.max_frames = std::stoul(arg.substr(13));
        } else if (arg == "--show") {
            options.show = true;
        } else if (arg == "--viewer") {
            options.viewer = true;
        } else if (arg == "--trajectory_out" && i + 1 < argc) {
            options.trajectory_out = argv[++i];
        } else if (arg.rfind("--trajectory_out=", 0) == 0) {
            options.trajectory_out = arg.substr(17);
        } else if (arg == "--vocabulary" && i + 1 < argc) {
            options.vocabulary = argv[++i];
        } else if (arg.rfind("--vocabulary=", 0) == 0) {
            options.vocabulary = arg.substr(13);
        } else if (arg == "--loop_closing") {
            options.loop_closing = true;
        } else if (arg == "--no_global_ba") {
            options.global_ba = false;
        } else if (arg.rfind("--gba_time_budget=", 0) == 0) {
            options.gba_time_budget_s = ParseTimeBudget(arg.substr(18));
            if (!options.gba_time_budget_s) usage();  // not a number, trailing text, or not above zero
        } else if (arg == "--loop_csv" && i + 1 < argc) {
            options.loop_csv = argv[++i];
        } else if (arg.rfind("--loop_csv=", 0) == 0) {
            options.loop_csv = arg.substr(11);
        } else if (arg == "--queue_csv" && i + 1 < argc) {
            options.queue_csv = argv[++i];
        } else if (arg.rfind("--queue_csv=", 0) == 0) {
            options.queue_csv = arg.substr(12);
        } else if (arg == "--loop_dry_run") {
            options.loop_dry_run = true;
        } else if (arg == "--drop_frames" || arg.rfind("--drop_frames=", 0) == 0) {
            if (arg == "--drop_frames" && i + 1 >= argc) usage();
            const std::optional<FrameRange> range =
                ParseFrameRange(arg == "--drop_frames" ? argv[++i] : arg.substr(14));
            if (!range) usage();
            options.drop_frames.push_back(*range);
        } else if (arg.rfind("--grpc=", 0) == 0) {
            options.grpc_address = arg.substr(7);
            if (options.grpc_address.empty()) usage();
        } else if (arg.rfind("--grpc_linger=", 0) == 0) {
            const std::optional<double> seconds = ParseSeconds(arg.substr(14));
            if (!seconds) usage();  // not a number, trailing text, or negative
            options.grpc_linger_seconds = *seconds;
        } else if (arg == "--keep_lost_maps") {
            options.keep_lost_maps = true;
        } else if (arg.rfind("--max_old_maps=", 0) == 0) {
            options.max_old_maps = ParseCount(arg.substr(15));
            if (!options.max_old_maps) usage();
        } else if (arg.rfind("--reloc_max_candidates=", 0) == 0) {
            options.reloc_max_candidates = ParseCount(arg.substr(23));
            if (!options.reloc_max_candidates) usage();
        } else if (arg.rfind("--pnp_solver=", 0) == 0) {
            const std::string name = arg.substr(13);
            if (name == "p3p") {
                options.pnp_solver = geometry::PnpSolver::LambdaTwistP3P;
            } else if (name == "mlpnp") {
                options.pnp_solver = geometry::PnpSolver::Mlpnp;
            } else {
                usage();  // anything else
            }
        } else if (arg.rfind("--", 0) == 0 || !options.dataset.empty()) {
            usage();
        } else {
            options.dataset = arg;
        }
    }
    if (options.dataset.empty()) usage();
    if ((!options.loop_csv.empty() || options.loop_dry_run) && !options.loop_closing) {
        std::cerr << "Error: --loop_csv and --loop_dry_run need --loop_closing\n";
        usage();
    }
    return options;
}

// The vocabulary at `path` (binary format); nullptr when `path` is empty.
// Exits with status 1 if it cannot be loaded (the loader logs why).
template <typename TFeatureExtractor>
std::shared_ptr<const bow::Vocabulary<TFeatureExtractor>> LoadVocabulary(
    const std::filesystem::path& path) {
    if (path.empty()) return nullptr;
    std::optional<bow::Vocabulary<TFeatureExtractor>> vocabulary =
        bow::Vocabulary<TFeatureExtractor>::LoadBinary(path.string());
    if (!vocabulary) {
        std::cerr << "Error: cannot load vocabulary " << path << "\n";
        std::exit(EXIT_FAILURE);
    }
    std::cout << "Vocabulary: " << path << ", " << vocabulary->num_words() << " words, k "
              << vocabulary->k() << ", L " << vocabulary->L() << "\n";
    return std::make_shared<const bow::Vocabulary<TFeatureExtractor>>(std::move(*vocabulary));
}

inline const char* StateName(tracking::TrackerState state) {
    switch (state) {
        case tracking::TrackerState::WaitingForMap: return "WaitingForMap";
        case tracking::TrackerState::Tracking: return "Tracking";
        case tracking::TrackerState::RecentlyLost: return "RecentlyLost";
        case tracking::TrackerState::Lost: return "Lost";
    }
    return "?";
}

inline const char* StateName(mapping::MapperState state) {
    switch (state) {
        case mapping::MapperState::Initializing: return "Initializing";
        case mapping::MapperState::Mapping: return "Mapping";
    }
    return "?";
}

// The Atlas after the run, from a MapFollower's snapshot: its live maps with
// their Frames, the active one, and the merges applied (Mapper::num_merges(),
// readable from any thread). The snapshot is plain data, so this runs on the
// caller's thread without touching the Mapper's map.
inline void PrintAtlas(const mapping::MapSnapshot& snapshot, std::size_t num_merges, std::ostream& out_stream) {
    out_stream << "atlas:";
    for (const mapping::MapSnapshot::Map& map : snapshot.maps) {
        out_stream << " map " << map.id.value << " (" << map.frame_ids.size() << " Frames"
            << (snapshot.active_map == map.id ? ", active" : "") << ")";
    }
    out_stream << "; merges: " << num_merges << "\n";
}

// Writes every tracked frame's pose as one TUM line (`timestamp tx ty tz qx qy
// qz qw`, camera-to-world). A `# map <id>` line starts each map's section, so
// a re-initialization starts a new one. Reads the Tracker's events through its
// own inbox, polled on the caller's thread.
template <typename TFeatureExtractor>
class TrajectoryWriter {
public:
    explicit TrajectoryWriter(const std::filesystem::path& path) : out_(path), inbox_("TrajectoryWriter") {
        if (!out_) throw std::runtime_error("cannot write " + path.string());
        out_ << std::fixed;
    }

    // Before the Tracker starts.
    events::AsyncObserver& inbox() { return inbox_; }

    // Writes every pending FrameTracked; each event is released after its turn.
    void Poll() {
        while (events::EventPtr event = listener_.GetNextEvent()) {
            if (event->type != events::EventType::FrameTracked) continue;
            const auto& tracked = *static_cast<const events::FrameTracked<TFeatureExtractor>*>(event.get());
            if (!section_ || *section_ != event->map_id.value) {
                section_ = event->map_id.value;
                out_ << "# map " << *section_ << "\n";
            }
            const geometry::RigidTransformation T_wc = tracked.pose.Inverse();
            const Eigen::Quaterniond q(T_wc.rotation().template cast<double>());
            const Eigen::Vector3d t = T_wc.translation().template cast<double>();
            out_ << std::setprecision(9) << tracked.timestamp << ' ' << t.x() << ' ' << t.y() << ' '
                 << t.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << "\n";
            ++num_poses_;
        }
    }

    [[nodiscard]] size_t num_poses() const { return num_poses_; }

private:
    std::ofstream out_;
    events::AsyncObserver inbox_;
    events::Listener listener_ = inbox_.GetListener();
    std::optional<uint32_t> section_;
    size_t num_poses_ = 0;
};

// Writes the loop diagnosis as CSV, one row per event: `candidate` for each
// LoopCandidateRecord of a LoopCandidates (the LoopCloser's; needs
// LoopCloserOptions::publish_candidates), `detected` for each LoopDetected (the
// LoopCloser's), `rejected` for each LoopRejected (the Mapper's, dry-run
// discards included). Timestamps are the Frames' measurement times in seconds,
// so a row maps to an image index; a cell that does not apply is empty. Reads
// the events through its own inbox, polled on the caller's thread; every other
// event (MapTransactions, ...) is released untouched at each poll.
class LoopCsvWriter {
public:
    explicit LoopCsvWriter(const std::filesystem::path& path) : out_(path), inbox_("LoopCsvWriter") {
        if (!out_) throw std::runtime_error("cannot write " + path.string());
        for (size_t i = 0; i < kColumns.size(); ++i) out_ << (i == 0 ? "" : ",") << kColumns[i];
        out_ << "\n";
    }

    // Before the LoopCloser and the Mapper start.
    events::AsyncObserver& inbox() { return inbox_; }

    // Writes every pending event; each is released after its turn. A LoopDetected
    // carries no timestamps and the LoopCloser publishes it just before the
    // LoopCandidates of the same query, so it waits for them: written when they
    // arrive, or without timestamps at the end of the next Poll().
    void Poll() {
        while (events::EventPtr event = listener_.GetNextEvent()) {
            switch (event->type) {
                case events::EventType::LoopCandidates:
                    Write(static_cast<const events::LoopCandidates&>(*event));
                    break;
                case events::EventType::LoopDetected:
                    Write(static_cast<const events::LoopDetected&>(*event));
                    break;
                case events::EventType::LoopRejected:
                    Write(static_cast<const events::LoopRejected&>(*event));
                    break;
                default:
                    break;
            }
        }
        std::vector<Detected> still_waiting;
        for (Detected& detected : waiting_) {
            if (detected.polls_waited >= 1) {
                WriteDetected(detected, nullptr);
            } else {
                ++detected.polls_waited;
                still_waiting.push_back(detected);
            }
        }
        waiting_ = std::move(still_waiting);
    }

    // After Stop(): the last Poll(), then every LoopDetected still waiting.
    void Finish() {
        Poll();
        for (const Detected& detected : std::exchange(waiting_, {})) WriteDetected(detected, nullptr);
        out_.flush();
    }

    [[nodiscard]] size_t num_rows() const { return num_rows_; }

private:
    static constexpr std::array<std::string_view, 34> kColumns = {
        "event", "query_map", "query_frame", "query_t", "match_map", "match_frame", "match_t", "kind", "site",
        "confirming_frame", "rejected_by", "bow", "ransac", "coarse", "optimized", "projection", "normal_pairs",
        "normal_disagreement", "has_drift", "rotation_deg", "translation", "log_scale", "map_distance",
        "claimed_distance", "path_length", "median_spacing", "path_frames", "sim3_scale", "reason",
        "outlier_share", "outlier_share_before", "max_outlier_share", "num_observations", "evaluated"};

    // One row: cells by column name, empty unless set.
    class Row {
    public:
        explicit Row(std::string_view event) : cells_(kColumns.size()) { Set("event", event); }

        void Set(std::string_view column, std::string_view text) { cells_[Index(column)] = std::string(text); }
        void SetCount(std::string_view column, uint64_t value) { Set(column, std::to_string(value)); }
        void SetNumber(std::string_view column, double value) {
            std::ostringstream text;
            text << std::setprecision(9) << value;
            Set(column, text.str());
        }
        void SetTime(std::string_view column, double seconds) {
            std::ostringstream text;
            text << std::fixed << std::setprecision(9) << seconds;
            Set(column, text.str());
        }

        void WriteTo(std::ostream& out_stream) const {
            for (size_t i = 0; i < cells_.size(); ++i) out_stream << (i == 0 ? "" : ",") << cells_[i];
            out_stream << "\n";
        }

    private:
        static size_t Index(std::string_view column) {
            for (size_t i = 0; i < kColumns.size(); ++i) {
                if (kColumns[i] == column) return i;
            }
            throw std::logic_error("unknown CSV column " + std::string(column));
        }

        std::vector<std::string> cells_;
    };

    // A LoopDetected's fields, kept while it waits for timestamps.
    struct Detected {
        map::MapId query_map{0};
        map::MapId match_map{0};
        map::FrameId query_frame{};
        map::FrameId match_frame{};
        double scale = 1.0;
        int polls_waited = 0;
    };

    // The timestamps of the latest LoopCandidates.
    struct LastCandidates {
        map::MapId query_map{0};
        map::FrameId query_frame{};
        double query_t = 0.0;
        std::vector<std::tuple<map::MapId, map::FrameId, double>> matches;
    };

    static const char* KindName(events::LoopKind kind) { return kind == events::LoopKind::Loop ? "Loop" : "Merge"; }

    static const char* SiteName(events::LoopCandidateSite site) {
        switch (site) {
            case events::LoopCandidateSite::Candidate: return "Candidate";
            case events::LoopCandidateSite::CovisibleConfirmation: return "CovisibleConfirmation";
            case events::LoopCandidateSite::Refinement: return "Refinement";
        }
        return "?";
    }

    static const char* GateName(events::LoopGate gate) {
        switch (gate) {
            case events::LoopGate::None: return "None";
            case events::LoopGate::NearQuery: return "NearQuery";
            case events::LoopGate::BowMatches: return "BowMatches";
            case events::LoopGate::Ransac: return "Ransac";
            case events::LoopGate::CoarseProjection: return "CoarseProjection";
            case events::LoopGate::Optimized: return "Optimized";
            case events::LoopGate::Projection: return "Projection";
            case events::LoopGate::Drift: return "Drift";
            case events::LoopGate::Normals: return "Normals";
        }
        return "?";
    }

    static const char* ReasonName(events::LoopRejectionReason reason) {
        switch (reason) {
            case events::LoopRejectionReason::OutlierShare: return "OutlierShare";
            case events::LoopRejectionReason::TooFewObservations: return "TooFewObservations";
            case events::LoopRejectionReason::EvaluationFailed: return "EvaluationFailed";
            case events::LoopRejectionReason::DryRun: return "DryRun";
        }
        return "?";
    }

    void Emit(const Row& row) {
        row.WriteTo(out_);
        ++num_rows_;
    }

    void Write(const events::LoopCandidates& candidates) {
        last_ = LastCandidates{candidates.query_map_id, candidates.query_frame, candidates.query_timestamp, {}};
        for (const events::LoopCandidateRecord& record : candidates.records) {
            last_.matches.emplace_back(record.match_map_id, record.match_frame, record.match_timestamp);
            Row row("candidate");
            row.SetCount("query_map", candidates.query_map_id.value);
            row.SetCount("query_frame", candidates.query_frame.value);
            row.SetTime("query_t", candidates.query_timestamp);
            row.SetCount("match_map", record.match_map_id.value);
            row.SetCount("match_frame", record.match_frame.value);
            row.SetTime("match_t", record.match_timestamp);
            row.Set("kind", KindName(record.kind));
            row.Set("site", SiteName(record.site));
            row.SetCount("confirming_frame", record.confirming_frame.value);
            row.Set("rejected_by", GateName(record.rejected_by));
            row.SetCount("bow", record.bow_matches);
            row.SetCount("ransac", record.ransac_inliers);
            row.SetCount("coarse", record.coarse_projection);
            row.SetCount("optimized", record.optimized_inliers);
            row.SetCount("projection", record.projection_matches);
            row.SetCount("normal_pairs", record.normal_pairs);
            row.SetNumber("normal_disagreement", record.normal_disagreement);
            row.SetCount("has_drift", record.has_drift ? 1 : 0);
            if (record.has_drift) {
                constexpr double kRadToDeg = 57.29577951308232;
                row.SetNumber("rotation_deg", record.rotation_rad * kRadToDeg);
                row.SetNumber("translation", record.translation);
                row.SetNumber("log_scale", record.log_scale);
                row.SetNumber("map_distance", record.map_distance);
                row.SetNumber("claimed_distance", record.claimed_distance);
                row.SetNumber("path_length", record.path_length);
                row.SetNumber("median_spacing", record.median_spacing);
                row.SetCount("path_frames", record.path_frames);
            }
            row.SetNumber("sim3_scale", record.sim3_scale);
            Emit(row);
        }
        // The LoopDetected of this query, published just before.
        std::vector<Detected> still_waiting;
        for (const Detected& detected : waiting_) {
            if (detected.query_map == candidates.query_map_id && detected.query_frame == candidates.query_frame) {
                WriteDetected(detected, &last_);
            } else {
                still_waiting.push_back(detected);
            }
        }
        waiting_ = std::move(still_waiting);
    }

    void Write(const events::LoopDetected& event) {
        const Detected detected{event.query_map_id, event.match_map_id, event.query_frame, event.match_frame,
                                event.S_query_match.scale, 0};
        if (last_.query_map == detected.query_map && last_.query_frame == detected.query_frame) {
            WriteDetected(detected, &last_);
        } else {
            waiting_.push_back(detected);
        }
    }

    void WriteDetected(const Detected& detected, const LastCandidates* candidates) {
        Row row("detected");
        row.SetCount("query_map", detected.query_map.value);
        row.SetCount("query_frame", detected.query_frame.value);
        row.SetCount("match_map", detected.match_map.value);
        row.SetCount("match_frame", detected.match_frame.value);
        row.Set("kind", KindName(detected.query_map == detected.match_map ? events::LoopKind::Loop
                                                                           : events::LoopKind::Merge));
        row.SetNumber("sim3_scale", detected.scale);
        if (candidates != nullptr) {
            row.SetTime("query_t", candidates->query_t);
            for (const auto& [map_id, frame, timestamp] : candidates->matches) {
                if (map_id == detected.match_map && frame == detected.match_frame) {
                    row.SetTime("match_t", timestamp);
                    break;
                }
            }
        }
        Emit(row);
    }

    void Write(const events::LoopRejected& event) {
        Row row("rejected");
        row.SetCount("query_map", event.query_map_id.value);
        row.SetCount("query_frame", event.query_frame.value);
        row.SetTime("query_t", event.query_timestamp);
        row.SetCount("match_map", event.match_map_id.value);
        row.SetCount("match_frame", event.match_frame.value);
        row.SetTime("match_t", event.match_timestamp);
        row.Set("kind", KindName(event.kind));
        row.Set("reason", ReasonName(event.reason));
        row.SetNumber("outlier_share", event.outlier_share);
        row.SetNumber("outlier_share_before", event.outlier_share_before);
        row.SetNumber("max_outlier_share", event.max_outlier_share);
        row.SetCount("num_observations", event.num_observations);
        row.SetCount("evaluated", event.evaluated ? 1 : 0);
        Emit(row);
    }

    std::ofstream out_;
    events::AsyncObserver inbox_;
    events::Listener listener_ = inbox_.GetListener();
    LastCandidates last_;
    std::vector<Detected> waiting_;
    size_t num_rows_ = 0;
};

// Collects how late frames were delivered and how long loading and feature
// extraction took.
class PlaybackStats {
public:
    void Add(std::chrono::duration<double> lateness, std::chrono::duration<double> load,
             std::chrono::duration<double> extract, size_t features) {
        ++frames_;
        total_features_ += features;
        if (lateness.count() > 0.0) ++late_frames_;
        max_lateness_ = std::max(max_lateness_, lateness.count());
        total_load_ += load.count();
        total_extract_ += extract.count();
        max_frame_ = std::max(max_frame_, load.count() + extract.count());
    }

    void Print(std::ostream& out_stream) const {
        double n = frames_ ? static_cast<double>(frames_) : 1.0;
        out_stream << "frames: " << frames_ << ", late: " << late_frames_
            << ", max lateness: " << max_lateness_ * 1e3 << " ms\n"
            << "mean load: " << total_load_ / n * 1e3 << " ms"
            << ", mean extract: " << total_extract_ / n * 1e3 << " ms"
            << ", max load+extract: " << max_frame_ * 1e3 << " ms\n"
            << "mean features per frame: " << static_cast<double>(total_features_) / n << "\n";
    }

private:
    size_t frames_ = 0;
    size_t late_frames_ = 0;
    double max_lateness_ = 0.0;
    double total_load_ = 0.0;
    double total_extract_ = 0.0;
    double max_frame_ = 0.0;
    size_t total_features_ = 0;
};

// Samples the Tracker's input queue after every Track(): how many measurements
// wait, and how far tracking is behind the feed, in frames and in seconds of
// video (the timestamp of the last fed frame minus that of the last processed
// one). Track() never drops, so a Tracker slower than the feed shows here as a
// growing queue. Optionally one CSV row per fed frame.
class QueueMonitor {
public:
    explicit QueueMonitor(const std::filesystem::path& csv) {
        if (csv.empty()) return;
        csv_.open(csv);
        if (!csv_) throw std::runtime_error("cannot open " + csv.string());
        csv_ << "frame,wall_s,video_s,pending,fed,processed,behind_frames,behind_s\n";
    }

    // After Track() of frame `fed - 1`, whose timestamp is `timestamp`.
    void Sample(double timestamp, size_t pending, size_t processed) {
        if (timestamps_.empty()) start_ = std::chrono::steady_clock::now();
        timestamps_.push_back(timestamp);
        const size_t fed = timestamps_.size();
        last_ = Row{pending, fed, processed, fed - std::min(processed, fed), BehindSeconds(processed)};
        if (last_.pending > max_pending_.pending) max_pending_ = last_;
        if (last_.behind_s > max_behind_.behind_s) max_behind_ = last_;
        total_pending_ += static_cast<double>(pending);
        if (csv_.is_open()) {
            const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
            csv_ << fed - 1 << ',' << wall_s << ',' << timestamp - timestamps_.front() << ',' << pending << ','
                 << fed << ',' << processed << ',' << last_.behind_frames << ',' << last_.behind_s << '\n';
        }
    }

    // "queue 3, behind 4 frames (0.20 s)" for the last sample.
    [[nodiscard]] std::string Brief() const {
        std::ostringstream out;
        out << std::fixed << std::setprecision(2) << "tracker queue " << last_.pending << ", behind "
            << last_.behind_frames << " frames (" << last_.behind_s << " s of video)";
        return out.str();
    }

    // Waits (polling) until the Tracker has processed every fed frame, at most
    // `timeout`; returns the time taken, or nullopt on timeout.
    template <typename TTracker>
    std::optional<double> WaitForDrain(const TTracker& tracker, std::chrono::duration<double> timeout) {
        const auto start = std::chrono::steady_clock::now();
        while (tracker.num_processed() < timestamps_.size()) {
            if (std::chrono::steady_clock::now() - start > timeout) return std::nullopt;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        drain_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        return drain_s_;
    }

    void Print(std::ostream& out_stream) const {
        const double n = timestamps_.empty() ? 1.0 : static_cast<double>(timestamps_.size());
        out_stream << std::fixed << std::setprecision(2) << "tracker queue: mean " << total_pending_ / n
                   << ", max " << max_pending_.pending << " (at frame " << max_pending_.fed - 1 << ")"
                   << ", max behind " << max_behind_.behind_frames << " frames / " << max_behind_.behind_s
                   << " s of video (at frame " << max_behind_.fed - 1 << ")"
                   << ", at end of playback " << last_.pending << " queued";
        if (drain_s_) out_stream << ", drained " << *drain_s_ << " s after playback";
        out_stream << "\n" << std::defaultfloat;
    }

private:
    struct Row {
        size_t pending = 0;
        size_t fed = 0;
        size_t processed = 0;
        size_t behind_frames = 0;
        double behind_s = 0.0;
    };

    [[nodiscard]] double BehindSeconds(size_t processed) const {
        if (processed >= timestamps_.size()) return 0.0;
        const double last_done = processed == 0 ? timestamps_.front() : timestamps_[processed - 1];
        return timestamps_.back() - last_done;
    }

    std::ofstream csv_;
    std::chrono::steady_clock::time_point start_;
    std::vector<double> timestamps_;
    Row last_;
    Row max_pending_;
    Row max_behind_;
    double total_pending_ = 0.0;
    std::optional<double> drain_s_;
};

} // namespace voyahslam::full_slam

#endif // VOYAHSLAM_EXAMPLES_FULL_SLAM_FULL_SLAM_COMMON_H
