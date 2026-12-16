#include "event_codec.h"

#include <cassert>
#include <memory>
#include <string>
#include <voyahslam/events/tracking_lost.h>

namespace voyahslam::remote::detail {

bool CanEncode(events::EventType type) {
    return type == events::EventType::TrackingLost;
}

void EncodeEvent(const events::Event& event, uint64_t stream_position, v1::Event& out) {
    assert(CanEncode(event.type));
    out.set_stream_position(stream_position);
    out.set_map_id(event.map_id.value);
    out.set_priority(event.priority);
    switch (event.type) {
        case events::EventType::TrackingLost: {
            const auto& lost = static_cast<const events::TrackingLost&>(event);
            v1::TrackingLost* body = out.mutable_tracking_lost();
            body->set_timestamp(lost.timestamp);
            body->set_is_final(lost.final);
            break;
        }
        default:
            // The caller checks CanEncode; an unsupported type is a caller bug.
            assert(false && "EncodeEvent: event type without a codec");
            break;
    }
}

events::EventPtr DecodeEvent(const v1::Event& in) {
    switch (in.body_case()) {
        case v1::Event::kTrackingLost: {
            auto lost = std::make_shared<events::TrackingLost>();
            lost->map_id = map::MapId{in.map_id()};
            lost->priority = in.priority();
            lost->timestamp = in.tracking_lost().timestamp();
            lost->final = in.tracking_lost().is_final();
            return lost;
        }
        case v1::Event::BODY_NOT_SET:
            throw DecodeError("event message without a body");
    }
    throw DecodeError("event message with an unsupported body (field " +
                      std::to_string(static_cast<int>(in.body_case())) + ")");
}

}  // namespace voyahslam::remote::detail
