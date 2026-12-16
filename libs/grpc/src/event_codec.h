#ifndef VOYAHSLAM_REMOTE_EVENT_CODEC_H
#define VOYAHSLAM_REMOTE_EVENT_CODEC_H

// Private to voyah_grpc: the conversion between the library's own event types
// and the wire messages (slam_observer.proto).

#include <cstdint>
#include <stdexcept>
#include <voyahslam/events/event_types.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>

namespace voyahslam::remote::detail {

// Version of the wire schema: sent in every SubscribeRequest and in Hello. The
// server refuses a request with another value.
inline constexpr uint32_t kSchemaVersion = 1;

// Malformed wire data. A client decodes bytes from a server it does not
// control, so it never asserts on them: it throws this and the reader ends the
// stream.
class DecodeError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// An event the codec cannot put on the wire (a distortion model class it has
// no wire type for, a missing measurement). The observer skips the event and
// counts it, like a type without a codec.
class EncodeError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class DistortionModelCache;

// True for the event types the codec can encode. The observer skips (and
// counts) the others.
[[nodiscard]] bool CanEncode(events::EventType type);

// Fills `out` from `event`, which must be of an encodable type (CanEncode).
// Throws EncodeError for an event whose data has no wire form.
void EncodeEvent(const events::Event& event, uint64_t stream_position, v1::Event& out);

// Rebuilds the event; `cache` shares the distortion models of the stream's
// measurements. Throws DecodeError for malformed data (a size that does not fit
// its counts, an unknown or unspecified enum value, a message without a known
// body); it never asserts on wire data.
[[nodiscard]] events::EventPtr DecodeEvent(const v1::Event& in, DistortionModelCache& cache);

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_EVENT_CODEC_H
