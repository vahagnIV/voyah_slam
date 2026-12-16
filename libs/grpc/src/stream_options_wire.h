#ifndef VOYAHSLAM_REMOTE_STREAM_OPTIONS_WIRE_H
#define VOYAHSLAM_REMOTE_STREAM_OPTIONS_WIRE_H

// Private to voyah_grpc: the conversion between the public StreamOptions and
// its wire message. The public header names no protobuf type.

#include <voyahslam/remote/stream_options.h>
#include <voyahslam/remote/v1/slam_observer.pb.h>

namespace voyahslam::remote::detail {

// Every kind, group and flag as it is (no normalization).
[[nodiscard]] v1::StreamOptions StreamOptionsToWire(const StreamOptions& options);

// Throws std::invalid_argument naming the bad value for an unspecified or
// unknown EventKind or SourceGroup. Duplicates are kept; Normalized() removes
// them.
[[nodiscard]] StreamOptions StreamOptionsFromWire(const v1::StreamOptions& wire);

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_STREAM_OPTIONS_WIRE_H
