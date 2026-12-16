#ifndef VOYAHSLAM_REMOTE_DECODE_ERROR_H
#define VOYAHSLAM_REMOTE_DECODE_ERROR_H

// Private to voyah_grpc: the exception for malformed wire data, shared by the
// event codec and the image codec.

#include <stdexcept>

namespace voyahslam::remote::detail {

// Malformed wire data. A client decodes bytes from a server it does not
// control, so it never asserts on them: it throws this and the reader ends the
// stream.
class DecodeError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_DECODE_ERROR_H
