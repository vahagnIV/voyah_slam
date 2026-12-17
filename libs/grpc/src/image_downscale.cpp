#include "image_downscale.h"

#include <algorithm>
#include <cstring>
#include <vector>

namespace voyahslam::remote::detail {

template <int C>
images::Image<uint8_t, C> BoxDownscale(const images::Image<uint8_t, C>& source, uint32_t k) {
    if (k == 0 || k > source.Width() || k > source.Height()) return images::Image<uint8_t, C>();
    const unsigned out_width = source.Width() / k;
    const unsigned out_height = source.Height() / k;
    images::Image<uint8_t, C> result(out_width, out_height);
    uint8_t* out = result.GetData();
    const uint8_t* base = source.GetData() + source.Offset();
    const size_t source_row = static_cast<size_t>(source.Stride()) * C;
    const size_t out_row = static_cast<size_t>(out_width) * C;

    if (k == 1) {
        for (unsigned y = 0; y < out_height; ++y) {
            std::memcpy(out + y * out_row, base + y * source_row, out_row);
        }
        return result;
    }

    // Sums of one output row, accumulated over its k input rows (at most
    // 16 * 16 * 255 per channel: well inside uint32).
    const uint32_t area = k * k;
    const uint32_t half = area / 2;
    std::vector<uint32_t> sums(out_row);
    for (unsigned oy = 0; oy < out_height; ++oy) {
        std::fill(sums.begin(), sums.end(), 0u);
        for (uint32_t ky = 0; ky < k; ++ky) {
            const uint8_t* row = base + (static_cast<size_t>(oy) * k + ky) * source_row;
            for (unsigned ox = 0; ox < out_width; ++ox) {
                const uint8_t* block = row + static_cast<size_t>(ox) * k * C;
                for (uint32_t kx = 0; kx < k; ++kx) {
                    for (int c = 0; c < C; ++c) {
                        sums[static_cast<size_t>(ox) * C + c] += block[kx * C + c];
                    }
                }
            }
        }
        uint8_t* dst = out + oy * out_row;
        for (size_t i = 0; i < out_row; ++i) {
            dst[i] = static_cast<uint8_t>((sums[i] + half) / area);
        }
    }
    return result;
}

template images::Image<uint8_t, 1> BoxDownscale<1>(const images::Image<uint8_t, 1>&, uint32_t);
template images::Image<uint8_t, 3> BoxDownscale<3>(const images::Image<uint8_t, 3>&, uint32_t);

}  // namespace voyahslam::remote::detail
