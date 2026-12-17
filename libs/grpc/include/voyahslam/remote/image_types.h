#ifndef VOYAHSLAM_REMOTE_IMAGE_TYPES_H
#define VOYAHSLAM_REMOTE_IMAGE_TYPES_H

// The public types of the camera image stream (voyah_grpc, D-13 to D-24). No
// gRPC or protobuf type appears here.

#include <cstdint>
#include <functional>
#include <variant>
#include <vector>
#include <voyahslam/images/image.h>
#include <voyahslam/remote/stream_status.h>

namespace voyahslam::remote {

// The cameras of a stereo rig, as the app names them in PublishImage.
enum class Camera : uint8_t { Left, Right };

enum class ImageFormat : uint8_t { Raw, Png, Jpeg };

// What one image client asks the server to send (D-15, D-24). The server never
// changes what the app publishes: it derives each client's view on its image
// worker thread.
struct ImageStreamOptions {
    // The cameras to receive; empty means every camera.
    std::vector<Camera> cameras;
    // Every Nth image of a camera: the images whose server-side per-camera
    // sequence is a multiple of N, a phase that does not depend on when the
    // client joined. 0 is treated as 1 (every image).
    uint32_t every_nth = 1;
    // Integer box-average factor, 1 (full resolution) to 16 (D-24). The default 2
    // quarters the bytes of a typical stereo stream; 1 sends the full image. An
    // image smaller than the factor in either side is sent with the effective
    // factor min(k, width, height), reported in ReceivedImage::downscale.
    uint32_t downscale = 2;
    // Raw (the default, D-16) sends the pixels as they are; PNG is lossless and
    // decodes to the same pixels; JPEG is lossy. The server encodes an image once
    // per distinct set of options among its clients, on the image worker.
    // `png_level` 0 (stored) to 9 (smallest, slowest); level 1 costs about 15 ms
    // for a 1024 x 1024 gray image and level 6 about ten times more, so the
    // default is 1. `jpeg_quality` 1 to 100. A value outside its range is refused
    // with INVALID_ARGUMENT, whatever the format.
    ImageFormat format = ImageFormat::Raw;
    int png_level = 1;
    int jpeg_quality = 85;
};

// One image as the client library delivers it. `image` holds 1 channel (gray)
// or 3 channels (RGB, interleaved), already downscaled by `downscale`.
struct ReceivedImage {
    // Exactly the timestamp the app gave PublishImage (bit-exact, D-17).
    double timestamp = 0.0;
    Camera camera = Camera::Left;
    // The server's per-camera count of PublishImage calls before this one. It
    // counts and phases the stream; it is not an identity to match events with.
    uint64_t sequence = 0;
    // Images of this camera this stream did not deliver since the previous one
    // (by the client's own every_nth and the gaps of `sequence`): 0 for the first
    // image of a camera.
    uint32_t skipped_before = 0;
    // The factor actually applied: min(requested, source_width, source_height).
    uint32_t downscale = 1;
    uint32_t source_width = 0;
    uint32_t source_height = 0;
    ImageFormat format = ImageFormat::Raw;
    std::variant<images::Image<uint8_t, 1>, images::Image<uint8_t, 3>> image;
};

// Callbacks of one image stream. They run on the client's image reader thread,
// one at a time, in arrival order; the rules of EventHandlers apply (do not
// block for long; a blocked handler only makes the server replace this client's
// pending images with newer ones). Any of them may be empty.
struct ImageHandlers {
    std::function<void(ReceivedImage&&)> on_image;
    // Called once when the stream has ended, for any reason (also after
    // StopImages() or Stop()).
    std::function<void(const StreamStatus&)> on_closed;
};

// Keypoint coordinates between the published image and a downscaled one (D-24).
// A pixel's coordinate is its center at integer values; output pixel j averages
// the input pixels [j*k, j*k + k - 1], so its center in input coordinates is
// j*k + (k-1)/2. Example: with k = 2 the center of output pixel 0 is input
// x = 0.5, and ToDownscaled(0.5, 2) == 0.
//
// ToDownscaled maps a coordinate of the published image into the downscaled one;
// FromDownscaled maps it back. Use ReceivedImage::downscale as k.
[[nodiscard]] constexpr double ToDownscaled(double x, uint32_t k) {
    return (x - (static_cast<double>(k) - 1.0) / 2.0) / static_cast<double>(k);
}
[[nodiscard]] constexpr double FromDownscaled(double x, uint32_t k) {
    return x * static_cast<double>(k) + (static_cast<double>(k) - 1.0) / 2.0;
}

}  // namespace voyahslam::remote

#endif  // VOYAHSLAM_REMOTE_IMAGE_TYPES_H
