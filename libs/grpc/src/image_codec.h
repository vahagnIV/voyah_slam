#ifndef VOYAHSLAM_REMOTE_IMAGE_CODEC_H
#define VOYAHSLAM_REMOTE_IMAGE_CODEC_H

// Private to voyah_grpc: the three image encodings of D-16 (raw, PNG, JPEG).
// image_codec.cpp is the only file that includes a libpng or TurboJPEG header; nothing
// of libpng or libjpeg-turbo shows here. The encoders run on the image worker,
// the decoders on the client's image reader thread.
//
// Pixels are 8-bit and interleaved: C = 1 is gray, C = 3 is RGB. Every encoder
// reads a strided view directly (row by row, no intermediate copy).

#include <cstdint>
#include <span>
#include <string>
#include <voyahslam/images/image.h>

#include "decode_error.h"

namespace voyahslam::remote::detail {

// What a decoder may allocate for one image. The sizes it decodes come from the
// network, so the decoded size width x height x channels is compared with this
// cap before any pixel buffer exists (T-03.2-31).
struct DecodeLimits {
    uint64_t max_image_bytes = uint64_t{64} << 20;  // 64 MiB
};

// Encoders. Each returns the bytes of the image in its format. They throw
// std::invalid_argument for a level or quality outside the format's range (PNG
// 0..9, JPEG 1..100) and std::runtime_error when the library fails; a libpng
// error never unwinds through libpng's own frames (Pitfall 14).
template <int C>
[[nodiscard]] std::string EncodeRaw(const images::Image<uint8_t, C>& image);
template <int C>
[[nodiscard]] std::string EncodePng(const images::Image<uint8_t, C>& image, int level);
template <int C>
[[nodiscard]] std::string EncodeJpeg(const images::Image<uint8_t, C>& image, int quality);

// Decoders. `width` and `height` are what the message says the image is: the
// decoded size is checked against `limits`, the header of PNG and JPEG data is
// read first and must agree with them (size, 8 bits, `C` channels), and only
// then is the pixel buffer allocated. Anything wrong, including corrupt or
// truncated data, throws DecodeError; they never crash and never allocate more
// than limits.max_image_bytes.
template <int C>
[[nodiscard]] images::Image<uint8_t, C> DecodeRaw(std::span<const uint8_t> data, uint32_t width,
                                                  uint32_t height, const DecodeLimits& limits);
template <int C>
[[nodiscard]] images::Image<uint8_t, C> DecodePng(std::span<const uint8_t> data, uint32_t width,
                                                  uint32_t height, const DecodeLimits& limits);
template <int C>
[[nodiscard]] images::Image<uint8_t, C> DecodeJpeg(std::span<const uint8_t> data, uint32_t width,
                                                   uint32_t height, const DecodeLimits& limits);

#define VOYAHSLAM_IMAGE_CODEC_EXTERN(C)                                                          \
    extern template std::string EncodeRaw<C>(const images::Image<uint8_t, C>&);                  \
    extern template std::string EncodePng<C>(const images::Image<uint8_t, C>&, int);              \
    extern template std::string EncodeJpeg<C>(const images::Image<uint8_t, C>&, int);             \
    extern template images::Image<uint8_t, C> DecodeRaw<C>(std::span<const uint8_t>, uint32_t,    \
                                                           uint32_t, const DecodeLimits&);        \
    extern template images::Image<uint8_t, C> DecodePng<C>(std::span<const uint8_t>, uint32_t,    \
                                                           uint32_t, const DecodeLimits&);        \
    extern template images::Image<uint8_t, C> DecodeJpeg<C>(std::span<const uint8_t>, uint32_t,   \
                                                            uint32_t, const DecodeLimits&)
VOYAHSLAM_IMAGE_CODEC_EXTERN(1);
VOYAHSLAM_IMAGE_CODEC_EXTERN(3);
#undef VOYAHSLAM_IMAGE_CODEC_EXTERN

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_IMAGE_CODEC_H
