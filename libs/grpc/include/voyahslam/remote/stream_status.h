#ifndef VOYAHSLAM_REMOTE_STREAM_STATUS_H
#define VOYAHSLAM_REMOTE_STREAM_STATUS_H

#include <string>

namespace voyahslam::remote {

// How a stream ended: the gRPC status code (0 = OK, 1 = CANCELLED, 3 =
// INVALID_ARGUMENT, 8 = RESOURCE_EXHAUSTED, 13 = INTERNAL, 14 = UNAVAILABLE)
// and its message. A message the client could not decode, or an exception from
// a handler, ends the stream with code 13. Shared by the event stream and the
// image stream.
struct StreamStatus {
    int code = 0;
    std::string message;
};

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_STREAM_STATUS_H
