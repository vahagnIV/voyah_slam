// A console client of the gRPC observer: connects to a SLAM app that runs with
// --grpc=ADDRESS, prints what arrives (the Hello, one line per 50 tracked
// frames, every 20th camera image), keeps an AtlasMirror of the remote map and
// prints its size when the stream ends. See DESIGN "Example Applications".
//
//   grpc_observer_monitor <host:port> [--stream=everything|map-and-poses|tracking]
//       [--images=off|raw|png|jpeg] [--downscale=K] [--every=N] [--wait] [--seconds=S]

#include <array>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <variant>
#include <voyahslam/events/event_types.h>
#include <voyahslam/events/frame_tracked.h>
#include <voyahslam/features/orb_feature_extractor.h>
#include <voyahslam/mapping/map_snapshot.h>
#include <voyahslam/remote/atlas_mirror.h>
#include <voyahslam/remote/observer_client.h>
#include <voyahslam/remote/stream_options.h>

using namespace voyahslam;

namespace {

constexpr size_t kNumEventTypes = static_cast<size_t>(events::EventType::TrackingLost) + 1;

const char* EventTypeName(size_t type) {
    switch (static_cast<events::EventType>(type)) {
        case events::EventType::MapTransaction: return "MapTransaction";
        case events::EventType::LoopDetected: return "LoopDetected";
        case events::EventType::FrameTracked: return "FrameTracked";
        case events::EventType::InitializationMeasurement: return "InitializationMeasurement";
        case events::EventType::GlobalBAFinished: return "GlobalBAFinished";
        case events::EventType::LoopRejected: return "LoopRejected";
        case events::EventType::LoopCandidates: return "LoopCandidates";
        case events::EventType::RelocalizedInMap: return "RelocalizedInMap";
        case events::EventType::TrackingLost: return "TrackingLost";
    }
    return "?";
}

// One whole line per call, flushed: the event and image reader threads both
// print, and a line must never be torn or lost in a buffer when the monitor ends.
void Print(const char* format, ...) __attribute__((format(printf, 1, 2)));
void Print(const char* format, ...) {
    va_list args;
    va_start(args, format);
    std::vprintf(format, args);
    va_end(args);
    std::fflush(stdout);
}

enum class StreamKind { Everything, MapAndPoses, Tracking };

struct Config {
    std::string target;
    StreamKind stream = StreamKind::Everything;
    std::optional<remote::ImageFormat> images;  // empty: no image stream
    uint32_t downscale = 2;
    uint32_t every = 1;
    bool wait = false;
    double seconds = 0.0;  // 0: until the stream ends
};

[[noreturn]] void Usage(const char* program) {
    std::cerr << "Usage: " << program << " <host:port> [--stream=everything|map-and-poses|tracking]"
              << " [--images=off|raw|png|jpeg] [--downscale=K] [--every=N] [--wait] [--seconds=S]\n"
              << "  --stream=...     what events to receive (default everything)\n"
              << "  --images=...     also receive camera images in this format (default off)\n"
              << "  --downscale=K    image box-average factor, 1 to 16 (default 2)\n"
              << "  --every=N        every Nth image of a camera (default 1)\n"
              << "  --wait           wait for a server that is not up yet\n"
              << "  --seconds=S      stop after S seconds (default: when the stream ends)\n";
    std::exit(2);
}

// The whole text as a non-negative integer of at most `max`; exits with the usage otherwise.
uint32_t ParseCount(const char* program, const std::string& text, uint32_t max) {
    if (text.empty() || text.size() > 9 || text.find_first_not_of("0123456789") != std::string::npos) {
        Usage(program);
    }
    const unsigned long value = std::stoul(text);
    if (value > max) Usage(program);
    return static_cast<uint32_t>(value);
}

Config ParseArguments(int argc, char** argv) {
    Config config;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg.rfind("--stream=", 0) == 0) {
            const std::string name = arg.substr(9);
            if (name == "everything") {
                config.stream = StreamKind::Everything;
            } else if (name == "map-and-poses") {
                config.stream = StreamKind::MapAndPoses;
            } else if (name == "tracking") {
                config.stream = StreamKind::Tracking;
            } else {
                Usage(argv[0]);
            }
        } else if (arg.rfind("--images=", 0) == 0) {
            const std::string name = arg.substr(9);
            if (name == "off") {
                config.images.reset();
            } else if (name == "raw") {
                config.images = remote::ImageFormat::Raw;
            } else if (name == "png") {
                config.images = remote::ImageFormat::Png;
            } else if (name == "jpeg") {
                config.images = remote::ImageFormat::Jpeg;
            } else {
                Usage(argv[0]);
            }
        } else if (arg.rfind("--downscale=", 0) == 0) {
            config.downscale = ParseCount(argv[0], arg.substr(12), 16);
            if (config.downscale == 0) Usage(argv[0]);
        } else if (arg.rfind("--every=", 0) == 0) {
            config.every = ParseCount(argv[0], arg.substr(8), 1000000);
            if (config.every == 0) Usage(argv[0]);
        } else if (arg == "--wait") {
            config.wait = true;
        } else if (arg.rfind("--seconds=", 0) == 0) {
            try {
                size_t used = 0;
                const std::string text = arg.substr(10);
                config.seconds = std::stod(text, &used);
                if (used != text.size() || !(config.seconds >= 0.0) || config.seconds > 1e7) Usage(argv[0]);
            } catch (const std::exception&) {
                Usage(argv[0]);
            }
        } else if (arg.rfind("--", 0) == 0 || !config.target.empty()) {
            Usage(argv[0]);
        } else {
            config.target = arg;
        }
    }
    if (config.target.empty()) Usage(argv[0]);
    return config;
}

remote::StreamOptions MakeStreamOptions(StreamKind kind) {
    switch (kind) {
        case StreamKind::MapAndPoses:
            Print("stream: map-and-poses (stub measurements; the mirror is not an exact Atlas)\n");
            return remote::StreamOptions::MapAndPoses();
        case StreamKind::Tracking: {
            remote::StreamOptions options;
            options.groups = {remote::SourceGroup::Tracking};
            Print("stream: tracking (no map, so the mirror stays empty)\n");
            return options;
        }
        case StreamKind::Everything:
            break;
    }
    return remote::StreamOptions::Everything();
}

const char* FormatName(remote::ImageFormat format) {
    switch (format) {
        case remote::ImageFormat::Raw: return "raw";
        case remote::ImageFormat::Png: return "png";
        case remote::ImageFormat::Jpeg: return "jpeg";
    }
    return "?";
}

}  // namespace

int main(int argc, char** argv) {
    const Config config = ParseArguments(argc, argv);

    // The mirror is fed on the client's event reader thread and read on it too
    // (in on_closed), so it needs no lock. It outlives the client: it is
    // declared first, and the client is stopped before main returns.
    remote::AtlasMirror mirror;
    remote::ObserverClientOptions client_options;
    client_options.target = config.target;
    client_options.wait_for_ready = config.wait;
    remote::ObserverClient client(client_options);

    std::array<std::atomic<uint64_t>, kNumEventTypes> counts{};
    std::atomic<uint64_t> frames_tracked{0};
    std::atomic<bool> got_hello{false};
    std::atomic<bool> events_closed{false};
    std::atomic<bool> images_closed{!config.images.has_value()};
    // Written once by the event reader thread in on_closed, read after
    // client.Stop() has joined that thread (the join orders the two), so a
    // plain shared_ptr (libc++ has no std::atomic<std::shared_ptr>).
    std::shared_ptr<const mapping::MapSnapshot> final_map;
    std::atomic<uint64_t> images_received{0};

    remote::EventHandlers next;
    next.on_hello = [&](const remote::ServerHello& hello) {
        Print("hello: schema %u library %s\n", hello.schema_version, hello.library_version.c_str());
        got_hello.store(true);
    };
    next.on_event = [&](events::EventPtr event) {
        counts[static_cast<size_t>(event->type)].fetch_add(1, std::memory_order_relaxed);
        if (event->type != events::EventType::FrameTracked) return;
        const auto& tracked = static_cast<const events::FrameTracked<features::OrbFeatureExtractor>&>(*event);
        const uint64_t n = frames_tracked.fetch_add(1, std::memory_order_relaxed) + 1;
        if (n % 50 == 0) Print("tracked %llu frames, last timestamp %.6f\n", static_cast<unsigned long long>(n), tracked.timestamp);
    };
    next.on_closed = [&](const remote::StreamStatus& status) {
        // Last call of the event reader thread: the mirror is complete here.
        final_map = mirror.Snapshot();
        if (status.code != 0) Print("event stream closed: code %d %s\n", status.code, status.message.c_str());
        events_closed.store(true);
    };
    client.Subscribe(mirror.MakeHandlers(std::move(next)), MakeStreamOptions(config.stream));

    if (config.images) {
        remote::ImageStreamOptions image_options;
        image_options.downscale = config.downscale;
        image_options.every_nth = config.every;
        image_options.format = *config.images;
        remote::ImageHandlers image_handlers;
        image_handlers.on_image = [&](remote::ReceivedImage&& image) {
            const uint64_t n = images_received.fetch_add(1, std::memory_order_relaxed) + 1;
            if (n % 20 != 1) return;  // the first, then every 20th
            const auto size = std::visit(
                [](const auto& pixels) { return std::pair<unsigned, unsigned>(pixels.Width(), pixels.Height()); },
                image.image);
            Print("image %s %ux%u %s seq %llu skipped %u\n", image.camera == remote::Camera::Left ? "left" : "right",
                  size.first, size.second, FormatName(image.format), static_cast<unsigned long long>(image.sequence),
                  image.skipped_before);
        };
        image_handlers.on_closed = [&](const remote::StreamStatus& status) {
            if (status.code != 0) Print("image stream closed: code %d %s\n", status.code, status.message.c_str());
            images_closed.store(true);
        };
        client.SubscribeImages(std::move(image_handlers), image_options);
    }

    // The main thread only waits: until both streams have ended, or the time is up.
    const auto start = std::chrono::steady_clock::now();
    while (!(events_closed.load() && images_closed.load())) {
        if (config.seconds > 0.0 &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= config.seconds) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    client.Stop();  // joins the reader threads; on_closed has run for both streams

    for (size_t type = 0; type < kNumEventTypes; ++type) {
        const uint64_t count = counts[type].load();
        if (count > 0) Print("events %s: %llu\n", EventTypeName(type), static_cast<unsigned long long>(count));
    }
    if (config.images) Print("images received: %llu\n", static_cast<unsigned long long>(images_received.load()));
    const std::shared_ptr<const mapping::MapSnapshot> map = final_map;
    size_t keyframes = 0;
    size_t points = 0;
    if (map) {
        for (const mapping::MapSnapshot::Map& m : map->maps) {
            keyframes += m.frame_ids.size();
            points += m.point_ids.size();
        }
    }
    Print("maps: %zu, keyframes: %zu, points: %zu\n", map ? map->maps.size() : size_t{0}, keyframes, points);
    return got_hello.load() ? EXIT_SUCCESS : EXIT_FAILURE;
}
