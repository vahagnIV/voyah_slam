#include <voyahslam/remote/stream_options.h>

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>

#include "stream_options_wire.h"

namespace voyahslam::remote {

namespace {

using events::EventType;

// The four groups partition the event types (D-08a, D-19: LoopRejected belongs
// to LoopClosing).
constexpr std::array kTracking{EventType::FrameTracked, EventType::TrackingLost,
                               EventType::InitializationMeasurement, EventType::RelocalizedInMap};
constexpr std::array kMapping{EventType::MapTransaction};
constexpr std::array kLoopClosing{EventType::LoopDetected, EventType::LoopCandidates,
                                  EventType::LoopRejected};
constexpr std::array kGlobalBA{EventType::GlobalBAFinished};

// Fails the build when an EventType is added (TrackingLost is the last value)
// or a group stops being a partition.
static_assert(static_cast<int>(EventType::TrackingLost) == 8,
              "EventType changed: place the new type in a SourceGroup in stream_options.cpp");
constexpr int kEventTypeCount = static_cast<int>(EventType::TrackingLost) + 1;

constexpr bool GroupsCoverEveryTypeOnce() {
    std::array<int, kEventTypeCount> seen{};
    const auto count = [&seen](const auto& group) {
        for (const EventType type : group) ++seen[static_cast<size_t>(type)];
    };
    count(kTracking);
    count(kMapping);
    count(kLoopClosing);
    count(kGlobalBA);
    for (const int times : seen) {
        if (times != 1) return false;
    }
    return true;
}
static_assert(GroupsCoverEveryTypeOnce(),
              "the SourceGroups must cover each EventType exactly once");

// The wire numbers of the event kinds (slam_observer.proto), by exhaustive
// switches like the codec's: a new EventType is a compile error.
v1::EventKind KindOf(EventType type) {
    switch (type) {
        case EventType::MapTransaction: return v1::EVENT_KIND_MAP_TRANSACTION;
        case EventType::LoopDetected: return v1::EVENT_KIND_LOOP_DETECTED;
        case EventType::FrameTracked: return v1::EVENT_KIND_FRAME_TRACKED;
        case EventType::InitializationMeasurement:
            return v1::EVENT_KIND_INITIALIZATION_MEASUREMENT;
        case EventType::GlobalBAFinished: return v1::EVENT_KIND_GLOBAL_BA_FINISHED;
        case EventType::LoopRejected: return v1::EVENT_KIND_LOOP_REJECTED;
        case EventType::LoopCandidates: return v1::EVENT_KIND_LOOP_CANDIDATES;
        case EventType::RelocalizedInMap: return v1::EVENT_KIND_RELOCALIZED_IN_MAP;
        case EventType::TrackingLost: return v1::EVENT_KIND_TRACKING_LOST;
    }
    throw std::invalid_argument("an event type without a wire kind");
}

EventType TypeOfKind(int kind) {
    switch (kind) {
        case v1::EVENT_KIND_MAP_TRANSACTION: return EventType::MapTransaction;
        case v1::EVENT_KIND_LOOP_DETECTED: return EventType::LoopDetected;
        case v1::EVENT_KIND_FRAME_TRACKED: return EventType::FrameTracked;
        case v1::EVENT_KIND_INITIALIZATION_MEASUREMENT: return EventType::InitializationMeasurement;
        case v1::EVENT_KIND_GLOBAL_BA_FINISHED: return EventType::GlobalBAFinished;
        case v1::EVENT_KIND_LOOP_REJECTED: return EventType::LoopRejected;
        case v1::EVENT_KIND_LOOP_CANDIDATES: return EventType::LoopCandidates;
        case v1::EVENT_KIND_RELOCALIZED_IN_MAP: return EventType::RelocalizedInMap;
        case v1::EVENT_KIND_TRACKING_LOST: return EventType::TrackingLost;
        case v1::EVENT_KIND_UNSPECIFIED:
            throw std::invalid_argument("StreamOptions.kinds: unspecified event kind");
    }
    throw std::invalid_argument("StreamOptions.kinds: unknown event kind " + std::to_string(kind));
}

v1::SourceGroup GroupToWire(SourceGroup group) {
    switch (group) {
        case SourceGroup::Tracking: return v1::SOURCE_GROUP_TRACKING;
        case SourceGroup::Mapping: return v1::SOURCE_GROUP_MAPPING;
        case SourceGroup::LoopClosing: return v1::SOURCE_GROUP_LOOP_CLOSING;
        case SourceGroup::GlobalBA: return v1::SOURCE_GROUP_GLOBAL_BA;
    }
    throw std::invalid_argument("a source group without a wire value");
}

SourceGroup GroupFromWire(int group) {
    switch (group) {
        case v1::SOURCE_GROUP_TRACKING: return SourceGroup::Tracking;
        case v1::SOURCE_GROUP_MAPPING: return SourceGroup::Mapping;
        case v1::SOURCE_GROUP_LOOP_CLOSING: return SourceGroup::LoopClosing;
        case v1::SOURCE_GROUP_GLOBAL_BA: return SourceGroup::GlobalBA;
        case v1::SOURCE_GROUP_UNSPECIFIED:
            throw std::invalid_argument("StreamOptions.groups: unspecified source group");
    }
    throw std::invalid_argument("StreamOptions.groups: unknown source group " +
                                std::to_string(group));
}

}  // namespace

std::span<const events::EventType> TypesOf(SourceGroup group) {
    switch (group) {
        case SourceGroup::Tracking: return kTracking;
        case SourceGroup::Mapping: return kMapping;
        case SourceGroup::LoopClosing: return kLoopClosing;
        case SourceGroup::GlobalBA: return kGlobalBA;
    }
    return {};
}

StreamOptions StreamOptions::Everything() { return StreamOptions{}; }

StreamOptions StreamOptions::MapAndPoses() {
    StreamOptions options;
    options.groups = {SourceGroup::Mapping, SourceGroup::Tracking};
    options.omit_measurements = true;
    options.omit_descriptors = true;
    options.omit_bow = true;
    return options;
}

bool StreamOptions::Selects(events::EventType type) const {
    if (types.empty() && groups.empty()) return true;
    if (std::ranges::find(types, type) != types.end()) return true;
    return std::ranges::any_of(groups, [type](SourceGroup group) {
        const std::span<const events::EventType> members = TypesOf(group);
        return std::ranges::find(members, type) != members.end();
    });
}

bool StreamOptions::WantsSnapshot() const {
    return !omit_snapshot && Selects(EventType::MapTransaction);
}

StreamOptions StreamOptions::Normalized() const {
    StreamOptions normalized = *this;
    normalized.types.clear();
    normalized.groups.clear();
    for (int i = 0; i < kEventTypeCount; ++i) {
        if (Selects(static_cast<EventType>(i))) normalized.types.push_back(static_cast<EventType>(i));
    }
    std::ranges::sort(normalized.types, {}, [](EventType type) { return KindOf(type); });
    if (!Selects(EventType::MapTransaction)) normalized.omit_snapshot = false;
    return normalized;
}

namespace detail {

v1::StreamOptions StreamOptionsToWire(const StreamOptions& options) {
    v1::StreamOptions wire;
    for (const events::EventType type : options.types) wire.add_kinds(KindOf(type));
    for (const SourceGroup group : options.groups) wire.add_groups(GroupToWire(group));
    wire.set_omit_measurements(options.omit_measurements);
    wire.set_omit_descriptors(options.omit_descriptors);
    wire.set_omit_bow(options.omit_bow);
    wire.set_omit_observations(options.omit_observations);
    wire.set_omit_snapshot(options.omit_snapshot);
    return wire;
}

StreamOptions StreamOptionsFromWire(const v1::StreamOptions& wire) {
    StreamOptions options;
    options.types.reserve(static_cast<size_t>(wire.kinds_size()));
    // The repeated field holds raw numbers: a protobuf enum is open.
    for (const int kind : wire.kinds()) options.types.push_back(TypeOfKind(kind));
    options.groups.reserve(static_cast<size_t>(wire.groups_size()));
    for (const int group : wire.groups()) options.groups.push_back(GroupFromWire(group));
    options.omit_measurements = wire.omit_measurements();
    options.omit_descriptors = wire.omit_descriptors();
    options.omit_bow = wire.omit_bow();
    options.omit_observations = wire.omit_observations();
    options.omit_snapshot = wire.omit_snapshot();
    return options;
}

}  // namespace detail

}  // namespace voyahslam::remote
