#ifndef VOYAHSLAM_REMOTE_STREAM_OPTIONS_H
#define VOYAHSLAM_REMOTE_STREAM_OPTIONS_H

#include <cstdint>
#include <span>
#include <vector>
#include <voyahslam/events/event_types.h>

namespace voyahslam::remote {

// Named sources of events. A group stands for the event types its producer
// publishes; the four groups together cover every EventType exactly once.
enum class SourceGroup : uint8_t {
    Tracking,     // FrameTracked, TrackingLost, InitializationMeasurement, RelocalizedInMap
    Mapping,      // MapTransaction
    LoopClosing,  // LoopDetected, LoopCandidates, LoopRejected
    GlobalBA,     // GlobalBAFinished
};

// The event types of `group` (never empty).
[[nodiscard]] std::span<const events::EventType> TypesOf(SourceGroup group);

// What one client asks the server to send (D-07, D-08, D-08a). A client that
// sends no options gets everything: every event type, the full payload and the
// snapshot on connect.
//
// The server never changes what SLAM publishes: it derives every client's view
// from the published event when it encodes it.
struct StreamOptions {
    // Event types to send. Types and groups are a union; both empty means every
    // type (D-07). Duplicates are accepted.
    std::vector<events::EventType> types;
    // Source groups to send; each stands for its types (TypesOf).
    std::vector<SourceGroup> groups;

    // Payload to leave out (negative form: the default, false, sends it). Each
    // flag touches only what its name says, and only in the event types that
    // carry it.
    //
    // The images of NewFrame, FrameTracked and InitializationMeasurement become
    // a stub with their timestamp and the original kind (monocular or binocular)
    // but zero features, never a null measurement.
    bool omit_measurements = false;
    // Map-point descriptors and keypoint descriptors: sent as zeros (the wire
    // flags it; the client rebuilds zero descriptors of the right size).
    bool omit_descriptors = false;
    // The BoW vector and feature vector of a NewFrame.
    bool omit_bow = false;
    // Observation lists: a NewFrame's observed features and points, the added
    // and removed observations of a MapTransaction, and the observed and
    // visible points of a FrameTracked.
    bool omit_observations = false;
    // No snapshot on connect: a client that selects MapTransaction then starts
    // live-only. A client that does not select MapTransaction never gets a
    // snapshot (D-08a), whatever this says.
    bool omit_snapshot = false;

    // A stream with any omit flag set, or without every event type, does not
    // rebuild an equal Atlas in an AtlasMirror (stubs carry no features,
    // omitted descriptors are zeros). Equality holds for the default options.

    // Every type, full payload, snapshot (the default-constructed value).
    [[nodiscard]] static StreamOptions Everything();
    // The light stream a viewer needs: the Mapping and Tracking groups without
    // measurements, descriptors and BoW (D-08). Poses, points and the
    // trajectory stay.
    [[nodiscard]] static StreamOptions MapAndPoses();

    // True if `type` is selected (an empty selection selects every type).
    [[nodiscard]] bool Selects(events::EventType type) const;
    // True if the client receives a snapshot on connect: it selects
    // MapTransaction and did not set omit_snapshot.
    [[nodiscard]] bool WantsSnapshot() const;
    // The effective options: `types` is the expanded selection (groups
    // included), sorted by wire number and without duplicates, `groups` is
    // empty, and omit_snapshot is cleared when MapTransaction is not selected.
    [[nodiscard]] StreamOptions Normalized() const;

    friend bool operator==(const StreamOptions&, const StreamOptions&) = default;
};

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_STREAM_OPTIONS_H
