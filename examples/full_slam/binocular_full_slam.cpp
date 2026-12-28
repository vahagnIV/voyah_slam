#include <chrono>
#include <cstdio>
#include <exception>
#include <future>
#include <iostream>
#include <thread>
#include <utility>
#include <vector>

#include <dataset_reader/euroc_dataset_reader.h>
#include <dataset_reader/playback_clock.h>
#include <optional>
#include <voyahviz/image_window.h>
#include <voyahviz/keypoint_drawing.h>
#include <voyahviz/map_viewer.h>
#include <voyahslam/logging/logger.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/slam/slam.h>
#ifdef VOYAHSLAM_WITH_GRPC
#include <voyahslam/remote/observer_server.h>
#endif

#include "full_slam_common.h"

using namespace voyahslam;

using TFeatureExtractor = features::OrbFeatureExtractor;
using TSlam = slam::Slam<TFeatureExtractor>;
using TBinocularMeasurement = TSlam::TTracker::TBinocularMeasurement;

int main(int argc, char** argv) {
    // Debug logs (e.g. initialization and bundle adjustment) are shown by the examples.
    voyahslam::Logger::SetLevel(spdlog::level::debug);
    full_slam::Options options = full_slam::ParseOptions(argc, argv);
#ifndef VOYAHSLAM_WITH_GRPC
    if (!options.grpc_address.empty()) {
        std::cerr << "Error: --grpc needs a voyahslam build with the Conan option with_grpc=True\n";
        return EXIT_FAILURE;
    }
#endif
    // Before anything starts: a bad file exits with status 1.
    const auto vocabulary = full_slam::LoadVocabulary<TFeatureExtractor>(options.vocabulary);
    try {
        dataset_reader::EurocDatasetReader reader(options.dataset);
        if (!reader.has_stereo()) {
            std::cerr << "Error: dataset has no second camera\n";
            return EXIT_FAILURE;
        }
        const features::StereoRig& rig = reader.stereo_rig();
        std::cout << "Dataset: " << options.dataset << ", " << reader.size()
                  << " stereo frames, baseline " << rig.baseline << " m\n";

        std::cout << "Loop closing: " << (options.loop_closing && vocabulary ? "on" : "off")
                  << (options.loop_closing && !vocabulary ? " (--loop_closing needs --vocabulary)" : "") << "\n";
        if (options.loop_dry_run) std::cout << "Loop dry run: on\n";
        for (const full_slam::FrameRange& range : options.drop_frames) {
            std::cout << "Dropping frames " << range.first << ".." << range.last << " (no features)\n";
        }

        TFeatureExtractor extractor(full_slam::kScaleFactor, full_slam::kNumLevels,
                                    full_slam::kInitThresholdFast, full_slam::kMinThresholdFast);
        // 3D viewer: consumes Tracker and Mapper events on its own thread (later
        // a remote process behind a serializing observer).
        voyahviz::MapViewer<TFeatureExtractor> viewer(
            voyahviz::MapViewerOptions{.show_window = options.viewer});
        // Created after the viewer: cv::namedWindow (gtk_init) may start threads,
        // and the viewer's constructor may setenv (so it must run first).
        std::optional<voyahviz::ImageWindow> window;
        if (options.show) window.emplace("binocular_full_slam");
        std::optional<full_slam::TrajectoryWriter<TFeatureExtractor>> trajectory;
        if (!options.trajectory_out.empty()) trajectory.emplace(options.trajectory_out);
        // The loop diagnosis (needs loop closing). Declared before the wires, so it
        // outlives them; nothing is subscribed or published without --loop_csv.
        std::optional<full_slam::LoopCsvWriter> loop_csv;
        if (!options.loop_csv.empty()) loop_csv.emplace(options.loop_csv);
        // The app's own read path to the map: updated on this thread every frame
        // and once more after Stop().
        // Declared before the wires, so it outlives them.
        mapping::MapFollower<TFeatureExtractor> follower;
#ifdef VOYAHSLAM_WITH_GRPC
        // The remote observer (--grpc): like the viewer it is app-owned and outlives
        // the wires, so it is declared before the subscriptions vector (and the Slam).
        std::optional<remote::ObserverServer> observer;
#endif
        // The external wires. Declared before slam, so it is destroyed after it:
        // ~Slam stops every producer first, so an exception unwinding past this
        // point never destroys a Subscription of a running producer.
        std::vector<events::Subscription> subscriptions;
        mapping::MapperOptions mapper_options;
        mapper_options.loop.dry_run = options.loop_dry_run;
        mapper_options.atlas.keep_lost_maps = options.keep_lost_maps;
        if (options.max_old_maps) mapper_options.atlas.max_old_maps = *options.max_old_maps;
        tracking::TrackerOptions tracker_options;  // the library rejects a zero cap with std::invalid_argument
        if (options.reloc_max_candidates) {
            tracker_options.relocalization.max_candidates = *options.reloc_max_candidates;
        }
        if (options.pnp_solver) tracker_options.relocalization.pnp_solver = *options.pnp_solver;
        global_ba::GlobalBaOptions gba_options{.enabled = options.global_ba};
        if (options.gba_time_budget_s) {  // without the flag the library's default applies
            gba_options.time_budget_s = *options.gba_time_budget_s;
        }
        TSlam slam(mapper_options, tracker_options, vocabulary,
                   loop_closing::LoopCloserOptions{.enabled = options.loop_closing,
                                                   .publish_candidates = loop_csv.has_value()},
                   gba_options);
        // From the object: Slam creates a GlobalBA only with loop closing in effect.
        std::cout << "Global BA: " << (slam.global_ba() != nullptr ? "on" : "off") << "\n";
        // Wire before Start().
        subscriptions.push_back(slam.tracker().AddObserver(viewer.inbox()));
        subscriptions.push_back(slam.mapper().AddObserver(viewer.inbox()));
        subscriptions.push_back(slam.mapper().AddObserver(follower.inbox()));
        if (trajectory) subscriptions.push_back(slam.tracker().AddObserver(trajectory->inbox()));
        if (loop_csv) {
            subscriptions.push_back(slam.loop_closer().AddObserver(loop_csv->inbox()));
            subscriptions.push_back(slam.mapper().AddObserver(loop_csv->inbox()));
        }
#ifdef VOYAHSLAM_WITH_GRPC
        if (!options.grpc_address.empty()) {
            observer.emplace(remote::ObserverServerOptions{.address = options.grpc_address});
            for (events::Subscription& subscription : observer->Attach(slam)) {
                subscriptions.push_back(std::move(subscription));
            }
            observer->Start();  // the producers are wired; the Slam starts next
            // The address with the port the server bound (the address may ask for port 0).
            const std::string host = options.grpc_address.substr(0, options.grpc_address.rfind(':'));
            std::cout << "gRPC observer listening on " << host << ":" << observer->port() << "\n" << std::flush;
        }
#endif
        viewer.Start();
        slam.Start();

        // One extraction scratch (image pyramid) per image, reused across frames: left and
        // right are extracted on two threads (the extractor is shared, DESIGN "ORB Extractor
        // Workspace").
        TFeatureExtractor::Workspace left_workspace, right_workspace;
        dataset_reader::PlaybackClock clock(options.rate);
        full_slam::PlaybackStats stats;
        full_slam::QueueMonitor queue(options.queue_csv);
        size_t num_frames = std::min(reader.size(), options.max_frames);
        bool quit = false;
        for (size_t i = 0; i < num_frames; ++i) {
            auto lateness = clock.WaitUntil(reader.timestamp(i));
            auto start = std::chrono::steady_clock::now();

            dataset_reader::BinocularFrame frame = reader.LoadBinocular(i);
            auto loaded = std::chrono::steady_clock::now();
            // A dropped frame keeps its timestamp but has no features.
            const bool dropped = options.Drops(i);
            TFeatureExtractor::TFeatures left, right;
            if (!dropped) {
                // The right image on a second thread while this one extracts the left. get()
                // rethrows its exception; if the left throws, the future's destructor waits for
                // the right first, so right_workspace and frame outlive it.
                std::future<TFeatureExtractor::TFeatures> right_features = std::async(std::launch::async, [&] {
                    return extractor.DetectAndExtract(frame.right, full_slam::kNumFeatures, right_workspace);
                });
                left = extractor.DetectAndExtract(frame.left, full_slam::kNumFeatures, left_workspace);
                right = right_features.get();
            }
            TBinocularMeasurement measurement(std::move(left), std::move(right), rig,
                                              frame.timestamp);
            auto extracted = std::chrono::steady_clock::now();
            size_t num_features = static_cast<size_t>(measurement.left().points().cols() +
                                                      measurement.right().points().cols());
            if (window) {
                window->Show(voyahviz::HorizontalConcat(
                    voyahviz::DrawMeasurement(frame.left, measurement.left(), rig.distortion_left.get()),
                    voyahviz::DrawMeasurement(frame.right, measurement.right(), rig.distortion_right.get())));
            }
            // The same timestamp as the measurement's: it is the image's identity for remote clients.
            slam.tracker().Track(std::move(measurement));
            queue.Sample(reader.timestamp(i), slam.tracker().pending_measurements(), slam.tracker().num_processed());
#ifdef VOYAHSLAM_WITH_GRPC
            if (observer) {
                observer->PublishImage(frame.timestamp, remote::Camera::Left, frame.left);
                observer->PublishImage(frame.timestamp, remote::Camera::Right, frame.right);
            }
#endif
            if (trajectory) trajectory->Poll();
            if (loop_csv) loop_csv->Poll();
            // Drained every frame, on this thread (the follower's owner): its inbox
            // holds at most the transactions published during one frame.
            follower.Update();

            stats.Add(lateness, loaded - start, extracted - loaded, num_features);
            if (window && full_slam::IsQuitKey(window->WaitKey(1))) {
                quit = true;
                break;
            }
            if (viewer.window_closed()) break;
            if ((i + 1) % 100 == 0) {
                std::cout << "frame " << i + 1 << "/" << num_frames << ", " << queue.Brief() << "\n" << std::flush;
            }
        }

        // How long the Tracker still needs for the frames already fed (it is
        // measured here, before the viewer wait and Stop()).
        if (!queue.WaitForDrain(slam.tracker(), std::chrono::minutes(10))) {
            std::cout << "tracker queue not drained 10 min after playback\n";
        }

        // The map is only worth looking at once playback is done: keep the
        // viewer alive until its window is closed (not after a quit key).
        if (options.viewer && !quit && !viewer.window_closed()) {
            std::cout << "Playback finished — close the 3D viewer to exit\n";
            viewer.WaitForWindowClose();
        }

        // Stop the producers before the viewer so nothing arrives after its final
        // drain, and drain the trajectory: this is what produces the output. On an
        // exception ~Slam stops the producers and the output is simply incomplete.
        const auto stop_start = std::chrono::steady_clock::now();
        slam.Stop();
        char stop_ms[32];
        std::snprintf(stop_ms, sizeof stop_ms, "%.1f",
                      1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - stop_start).count());
        std::cout << "Slam::Stop() took " << stop_ms << " ms\n";
#ifdef VOYAHSLAM_WITH_GRPC
        if (observer) {
            if (options.grpc_linger_seconds > 0.0) {
                std::cout << "gRPC observer lingering " << options.grpc_linger_seconds << " s\n" << std::flush;
                // The app's main thread, nothing else to do: clients finish reading.
                std::this_thread::sleep_for(std::chrono::duration<double>(options.grpc_linger_seconds));
            }
            observer->Stop();
            const remote::ObserverStats observer_stats = observer->stats();
            std::cout << "gRPC observer stopped: " << observer_stats.resyncs << " resyncs, " << observer_stats.gaps
                      << " gaps, " << observer_stats.dropped_messages << " dropped messages, "
                      << observer_stats.image_intake_dropped << " images dropped\n";
        }
#endif
        viewer.Stop();
        stats.Print(std::cout);
        queue.Print(std::cout);
        if (trajectory) {
            trajectory->Poll();
            std::cout << "trajectory: " << trajectory->num_poses() << " poses written to "
                      << options.trajectory_out << "\n";
        }
        if (loop_csv) {
            loop_csv->Finish();
            std::cout << "loop csv: " << loop_csv->num_rows() << " rows written to " << options.loop_csv << "\n";
        }
        std::cout << "corrections rejected: " << slam.mapper().num_corrections_rejected() << "\n";
        std::cout << "Map reactivations: " << slam.mapper().num_reactivations() << "\n"
                  << "Reactivation requests: " << slam.tracker().num_reactivation_requests() << "\n";
        std::cout << "tracker state: " << full_slam::StateName(slam.tracker().state()) << "\n"
                  << "mapper state: " << full_slam::StateName(slam.mapper().state()) << "\n"
                  << "map: " << slam.mapper().num_keyframes() << " Frames, " << slam.mapper().num_map_points()
                  << " points\n";
        const size_t applied_after_stop = follower.Update();
        std::cout << "map follower: " << applied_after_stop << " of " << follower.num_transactions_applied()
                  << " transactions applied after Stop()\n";
        full_slam::PrintAtlas(*follower.Snapshot(), slam.mapper().num_merges(), std::cout);
        std::cout << "viewer: " << viewer.events_processed() << " events processed\n";
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
