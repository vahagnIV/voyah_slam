#ifndef VOYAHSLAM_REMOTE_IMAGE_DOWNSCALE_H
#define VOYAHSLAM_REMOTE_IMAGE_DOWNSCALE_H

// Private to voyah_grpc: the integer box downscale of D-24, run on the image
// worker before an image is encoded.

#include <cstdint>
#include <voyahslam/images/image.h>

namespace voyahslam::remote::detail {

// Box-averages `source` by the integer factor `k` (at least 1): the output is
// floor(W/k) x floor(H/k) (the remainder rows and columns are dropped), and each
// pixel and channel is the rounded mean (sum + k*k/2) / (k*k) of its k x k
// block. `source` may be a strided view; only its own rows and columns are read.
// k = 1 returns a compact copy. Empty when k exceeds the width or the height.
template <int C>
[[nodiscard]] images::Image<uint8_t, C> BoxDownscale(const images::Image<uint8_t, C>& source,
                                                      uint32_t k);

extern template images::Image<uint8_t, 1> BoxDownscale<1>(const images::Image<uint8_t, 1>&,
                                                          uint32_t);
extern template images::Image<uint8_t, 3> BoxDownscale<3>(const images::Image<uint8_t, 3>&,
                                                          uint32_t);

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_IMAGE_DOWNSCALE_H
