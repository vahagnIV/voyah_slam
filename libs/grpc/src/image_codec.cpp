#include "image_codec.h"

// png.h before <csetjmp>: libpng includes setjmp.h itself.
#include <png.h>
#include <turbojpeg.h>

#include <csetjmp>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>

namespace voyahslam::remote::detail {

namespace {

// ---------------------------------------------------------------------------
// Shared checks.

// The decoded size of an image the message announces, against the cap: before
// anything is allocated, and without a product that could wrap (width and
// height are 32-bit, so height * channels cannot overflow 64 bits).
void CheckDecodedSize(uint64_t width, uint64_t height, int channels, const DecodeLimits& limits,
                      const char* what) {
    if (width == 0 || height == 0) {
        throw DecodeError(std::string(what) + ": empty image");
    }
    if (width > limits.max_image_bytes / (height * static_cast<uint64_t>(channels))) {
        throw DecodeError(std::string(what) + ": " + std::to_string(width) + "x" +
                          std::to_string(height) + "x" + std::to_string(channels) +
                          " exceeds max_image_bytes (" + std::to_string(limits.max_image_bytes) +
                          ")");
    }
}

// The row r of a (possibly strided) view, as bytes.
template <int C>
const uint8_t* RowOf(const images::Image<uint8_t, C>& image, unsigned r) {
    return image.GetData() + image.Offset() + static_cast<size_t>(r) * image.Stride() * C;
}

// ---------------------------------------------------------------------------
// libpng. Every function between a setjmp and a libpng call below has only
// plain locals (no object with a destructor): libpng reports an error with
// longjmp, which would skip such an object (Pitfall 14). The objects that own
// something (the png structs, the output string) live in the callers, which
// contain no setjmp, and the error is turned into an exception there.

constexpr size_t kPngMessageBytes = 160;

// The text of the last libpng error, filled by the error callback.
struct PngErrorState {
    char text[kPngMessageBytes] = "unknown libpng error";
};

[[noreturn]] void PngErrorCallback(png_structp png, png_const_charp message) {
    auto* state = static_cast<PngErrorState*>(png_get_error_ptr(png));
    if (state != nullptr) {
        std::snprintf(state->text, sizeof state->text, "%s",
                      message != nullptr ? message : "unknown libpng error");
    }
    png_longjmp(png, 1);
}

// Warnings (a bad ancillary chunk, a CRC error in one) are not errors.
void PngWarningCallback(png_structp, png_const_charp) {}

// Owns a libpng read or write struct pair; the error state is its member, so
// the address libpng keeps stays valid (the class is not movable).
template <bool Write>
class PngHandle {
public:
    PngHandle() {
        if constexpr (Write) {
            png_ = png_create_write_struct(PNG_LIBPNG_VER_STRING, &error_, PngErrorCallback,
                                           PngWarningCallback);
        } else {
            png_ = png_create_read_struct(PNG_LIBPNG_VER_STRING, &error_, PngErrorCallback,
                                          PngWarningCallback);
        }
        if (png_ != nullptr) info_ = png_create_info_struct(png_);
        if (png_ == nullptr || info_ == nullptr) {
            Destroy();
            throw std::runtime_error("PNG: could not create the libpng structures");
        }
    }
    ~PngHandle() { Destroy(); }
    PngHandle(const PngHandle&) = delete;
    PngHandle& operator=(const PngHandle&) = delete;

    [[nodiscard]] png_structp png() const { return png_; }
    [[nodiscard]] png_infop info() const { return info_; }
    [[nodiscard]] const char* error() const { return error_.text; }

private:
    void Destroy() {
        if (png_ == nullptr) return;
        if constexpr (Write) {
            png_destroy_write_struct(&png_, &info_);
        } else {
            png_destroy_read_struct(&png_, &info_, nullptr);
        }
        png_ = nullptr;
    }

    PngErrorState error_;
    png_structp png_ = nullptr;
    png_infop info_ = nullptr;
};

// ----- writing

// The destination of the encoder's bytes.
struct PngSink {
    std::string* out;
};

void PngWriteCallback(png_structp png, png_bytep data, size_t count) {
    auto* sink = static_cast<PngSink*>(png_get_io_ptr(png));
    bool ok = true;
    try {
        sink->out->append(reinterpret_cast<const char*>(data), count);
    } catch (...) {
        ok = false;
    }
    // Outside the try block: png_error longjmps, so no object may be live here.
    if (!ok) png_error(png, "out of memory writing PNG data");
}

void PngFlushCallback(png_structp) {}

// Writes the whole image. Plain locals only; returns false after a libpng error
// (its text is in the handle's error state).
bool WritePngImage(png_structp png, png_infop info, const uint8_t* first_row, size_t row_stride,
                   uint32_t width, uint32_t height, int channels, int level) {
    if (setjmp(png_jmpbuf(png))) return false;
    png_set_compression_level(png, level);
    png_set_IHDR(png, info, width, height, 8,
                 channels == 1 ? PNG_COLOR_TYPE_GRAY : PNG_COLOR_TYPE_RGB, PNG_INTERLACE_NONE,
                 PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);
    for (uint32_t y = 0; y < height; ++y) {
        png_write_row(png, first_row + static_cast<size_t>(y) * row_stride);
    }
    png_write_end(png, nullptr);
    return true;
}

// ----- reading

// The bytes the decoder reads from.
struct PngSource {
    const uint8_t* data;
    size_t size;
    size_t pos;
};

void PngReadCallback(png_structp png, png_bytep out, size_t count) {
    auto* source = static_cast<PngSource*>(png_get_io_ptr(png));
    if (count > source->size - source->pos) png_error(png, "unexpected end of PNG data");
    std::memcpy(out, source->data + source->pos, count);
    source->pos += count;
}

struct PngHeader {
    uint32_t width = 0;
    uint32_t height = 0;
    int bit_depth = 0;
    int color_type = 0;
    int interlace = 0;
};

// Reads up to the first image data: the signature and the header chunks. No
// pixel buffer exists yet.
bool ReadPngHeader(png_structp png, png_infop info, PngHeader* header) {
    if (setjmp(png_jmpbuf(png))) return false;
    png_read_info(png, info);
    header->width = png_get_image_width(png, info);
    header->height = png_get_image_height(png, info);
    header->bit_depth = png_get_bit_depth(png, info);
    header->color_type = png_get_color_type(png, info);
    header->interlace = png_get_interlace_type(png, info);
    return true;
}

// Reads `height` rows of `row_bytes` into `pixels`, a buffer the caller sized
// from the checked header.
bool ReadPngRows(png_structp png, uint8_t* pixels, size_t row_bytes, uint32_t height) {
    if (setjmp(png_jmpbuf(png))) return false;
    for (uint32_t y = 0; y < height; ++y) {
        png_read_row(png, pixels + static_cast<size_t>(y) * row_bytes, nullptr);
    }
    return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// Raw.

template <int C>
std::string EncodeRaw(const images::Image<uint8_t, C>& image) {
    const size_t row_bytes = static_cast<size_t>(image.Width()) * C;
    std::string out(row_bytes * image.Height(), '\0');
    for (unsigned y = 0; y < image.Height(); ++y) {
        std::memcpy(out.data() + static_cast<size_t>(y) * row_bytes, RowOf(image, y), row_bytes);
    }
    return out;
}

template <int C>
images::Image<uint8_t, C> DecodeRaw(std::span<const uint8_t> data, uint32_t width,
                                    uint32_t height, const DecodeLimits& limits) {
    CheckDecodedSize(width, height, C, limits, "raw image");
    const uint64_t expected = uint64_t{width} * height * C;  // within the cap
    if (data.size() != expected) {
        throw DecodeError("raw image: " + std::to_string(width) + "x" + std::to_string(height) +
                          "x" + std::to_string(C) + " does not match " +
                          std::to_string(data.size()) + " bytes of data");
    }
    images::Image<uint8_t, C> image(width, height);
    std::memcpy(image.GetData(), data.data(), data.size());
    return image;
}

// ---------------------------------------------------------------------------
// PNG.

template <int C>
std::string EncodePng(const images::Image<uint8_t, C>& image, int level) {
    if (level < 0 || level > 9) {
        throw std::invalid_argument("EncodePng: level " + std::to_string(level) +
                                    " is not in 0..9");
    }
    if (image.Width() == 0 || image.Height() == 0) {
        throw std::invalid_argument("EncodePng: the image is empty");
    }
    PngHandle<true> handle;
    std::string out;
    out.reserve(static_cast<size_t>(image.Width()) * image.Height() * C / 4 + 1024);
    PngSink sink{&out};
    png_set_write_fn(handle.png(), &sink, PngWriteCallback, PngFlushCallback);
    const size_t row_stride = static_cast<size_t>(image.Stride()) * C;
    if (!WritePngImage(handle.png(), handle.info(), RowOf(image, 0), row_stride, image.Width(),
                       image.Height(), C, level)) {
        throw std::runtime_error(std::string("PNG encode: ") + handle.error());
    }
    return out;
}

template <int C>
images::Image<uint8_t, C> DecodePng(std::span<const uint8_t> data, uint32_t width,
                                    uint32_t height, const DecodeLimits& limits) {
    // The message's own claim first, so a hostile size costs nothing.
    CheckDecodedSize(width, height, C, limits, "PNG");
    PngHandle<false> handle;
    // Ancillary chunks (text, profiles) are of no use here: keep a hostile one
    // from making libpng allocate.
    png_set_chunk_malloc_max(handle.png(), 1 << 20);
    png_set_chunk_cache_max(handle.png(), 64);
    PngSource source{data.data(), data.size(), 0};
    png_set_read_fn(handle.png(), &source, PngReadCallback);

    PngHeader header;
    if (!ReadPngHeader(handle.png(), handle.info(), &header)) {
        throw DecodeError(std::string("PNG: ") + handle.error());
    }
    // The header is untrusted too: the same cap, then the message, before the
    // pixel buffer exists.
    CheckDecodedSize(header.width, header.height, C, limits, "PNG header");
    if (header.width != width || header.height != height) {
        throw DecodeError("PNG: the header says " + std::to_string(header.width) + "x" +
                          std::to_string(header.height) + ", the message says " +
                          std::to_string(width) + "x" + std::to_string(height));
    }
    if (header.bit_depth != 8) {
        throw DecodeError("PNG: bit depth " + std::to_string(header.bit_depth) +
                          " is not supported (8 only)");
    }
    const int expected_color = C == 1 ? PNG_COLOR_TYPE_GRAY : PNG_COLOR_TYPE_RGB;
    if (header.color_type != expected_color) {
        throw DecodeError("PNG: color type " + std::to_string(header.color_type) +
                          " does not match " + std::to_string(C) + " channel(s)");
    }
    if (header.interlace != PNG_INTERLACE_NONE) {
        throw DecodeError("PNG: interlaced images are not supported");
    }

    images::Image<uint8_t, C> image(width, height);
    if (!ReadPngRows(handle.png(), image.GetData(), static_cast<size_t>(width) * C, height)) {
        throw DecodeError(std::string("PNG: ") + handle.error());
    }
    return image;
}

// ---------------------------------------------------------------------------
// JPEG (TurboJPEG 3). The library reports errors by return value (it contains
// its own longjmp), so only the handle and the compressed buffer need an owner.

namespace {

class TurboHandle {
public:
    explicit TurboHandle(int init_type) : handle_(tj3Init(init_type)) {}
    ~TurboHandle() { tj3Destroy(handle_); }  // null is allowed
    TurboHandle(const TurboHandle&) = delete;
    TurboHandle& operator=(const TurboHandle&) = delete;

    [[nodiscard]] tjhandle get() const { return handle_; }
    [[nodiscard]] std::string Error() const {
        return handle_ != nullptr ? tj3GetErrorStr(handle_) : "could not create a TurboJPEG instance";
    }

private:
    tjhandle handle_;
};

// The buffer tj3Compress8 allocates.
class TurboBuffer {
public:
    TurboBuffer() = default;
    ~TurboBuffer() { tj3Free(data_); }
    TurboBuffer(const TurboBuffer&) = delete;
    TurboBuffer& operator=(const TurboBuffer&) = delete;

    unsigned char** out() { return &data_; }
    [[nodiscard]] const unsigned char* data() const { return data_; }

private:
    unsigned char* data_ = nullptr;
};

}  // namespace

template <int C>
std::string EncodeJpeg(const images::Image<uint8_t, C>& image, int quality) {
    if (quality < 1 || quality > 100) {
        throw std::invalid_argument("EncodeJpeg: quality " + std::to_string(quality) +
                                    " is not in 1..100");
    }
    if (image.Width() == 0 || image.Height() == 0) {
        throw std::invalid_argument("EncodeJpeg: the image is empty");
    }
    constexpr auto kMax = static_cast<unsigned>(std::numeric_limits<int>::max());
    if (image.Width() > kMax || image.Height() > kMax || image.Stride() > kMax / C) {
        throw std::runtime_error("JPEG encode: the image is too large");
    }
    TurboHandle handle(TJINIT_COMPRESS);
    if (handle.get() == nullptr) throw std::runtime_error("JPEG encode: " + handle.Error());
    // Gray stays gray; RGB uses the usual 4:2:0 chroma subsampling.
    if (tj3Set(handle.get(), TJPARAM_QUALITY, quality) != 0 ||
        tj3Set(handle.get(), TJPARAM_SUBSAMP, C == 1 ? TJSAMP_GRAY : TJSAMP_420) != 0) {
        throw std::runtime_error("JPEG encode: " + handle.Error());
    }
    TurboBuffer buffer;
    size_t size = 0;
    // The rows are read in place: the pitch is the view's row length in bytes.
    if (tj3Compress8(handle.get(), RowOf(image, 0), static_cast<int>(image.Width()),
                     static_cast<int>(image.Stride() * C), static_cast<int>(image.Height()),
                     C == 1 ? TJPF_GRAY : TJPF_RGB, buffer.out(), &size) != 0) {
        throw std::runtime_error("JPEG encode: " + handle.Error());
    }
    return std::string(reinterpret_cast<const char*>(buffer.data()), size);
}

template <int C>
images::Image<uint8_t, C> DecodeJpeg(std::span<const uint8_t> data, uint32_t width,
                                     uint32_t height, const DecodeLimits& limits) {
    CheckDecodedSize(width, height, C, limits, "JPEG");
    if (data.empty()) throw DecodeError("JPEG: no data");
    TurboHandle handle(TJINIT_DECOMPRESS);
    if (handle.get() == nullptr) throw DecodeError("JPEG: " + handle.Error());
    // Corrupt data is an error, not a half-decoded image, and a progressive
    // file cannot make the decoder run through an endless list of scans.
    if (tj3Set(handle.get(), TJPARAM_STOPONWARNING, 1) != 0 ||
        tj3Set(handle.get(), TJPARAM_SCANLIMIT, 100) != 0) {
        throw DecodeError("JPEG: " + handle.Error());
    }
    // The header first: no pixel buffer exists yet.
    if (tj3DecompressHeader(handle.get(), data.data(), data.size()) != 0) {
        throw DecodeError("JPEG header: " + handle.Error());
    }
    const int header_width = tj3Get(handle.get(), TJPARAM_JPEGWIDTH);
    const int header_height = tj3Get(handle.get(), TJPARAM_JPEGHEIGHT);
    if (header_width <= 0 || header_height <= 0) throw DecodeError("JPEG header: empty image");
    CheckDecodedSize(static_cast<uint32_t>(header_width), static_cast<uint32_t>(header_height), C,
                     limits, "JPEG header");
    if (static_cast<uint32_t>(header_width) != width ||
        static_cast<uint32_t>(header_height) != height) {
        throw DecodeError("JPEG: the header says " + std::to_string(header_width) + "x" +
                          std::to_string(header_height) + ", the message says " +
                          std::to_string(width) + "x" + std::to_string(height));
    }
    const int precision = tj3Get(handle.get(), TJPARAM_PRECISION);
    if (precision != 8) {
        throw DecodeError("JPEG: " + std::to_string(precision) +
                          " bits per sample is not supported (8 only)");
    }
    const int colorspace = tj3Get(handle.get(), TJPARAM_COLORSPACE);
    const bool is_gray = colorspace == TJCS_GRAY;
    const bool is_color = colorspace == TJCS_YCbCr || colorspace == TJCS_RGB;
    if ((C == 1 && !is_gray) || (C == 3 && !is_color)) {
        throw DecodeError("JPEG: color space " + std::to_string(colorspace) + " does not match " +
                          std::to_string(C) + " channel(s)");
    }

    images::Image<uint8_t, C> image(width, height);
    if (tj3Decompress8(handle.get(), data.data(), data.size(), image.GetData(),
                       static_cast<int>(width * C), C == 1 ? TJPF_GRAY : TJPF_RGB) != 0) {
        throw DecodeError("JPEG: " + handle.Error());
    }
    return image;
}

// ---------------------------------------------------------------------------

#define VOYAHSLAM_IMAGE_CODEC_INSTANTIATE(C)                                                     \
    template std::string EncodeRaw<C>(const images::Image<uint8_t, C>&);                         \
    template std::string EncodePng<C>(const images::Image<uint8_t, C>&, int);                    \
    template std::string EncodeJpeg<C>(const images::Image<uint8_t, C>&, int);                   \
    template images::Image<uint8_t, C> DecodeRaw<C>(std::span<const uint8_t>, uint32_t,          \
                                                    uint32_t, const DecodeLimits&);              \
    template images::Image<uint8_t, C> DecodePng<C>(std::span<const uint8_t>, uint32_t,          \
                                                    uint32_t, const DecodeLimits&);              \
    template images::Image<uint8_t, C> DecodeJpeg<C>(std::span<const uint8_t>, uint32_t,         \
                                                     uint32_t, const DecodeLimits&)
VOYAHSLAM_IMAGE_CODEC_INSTANTIATE(1);
VOYAHSLAM_IMAGE_CODEC_INSTANTIATE(3);
#undef VOYAHSLAM_IMAGE_CODEC_INSTANTIATE

}  // namespace voyahslam::remote::detail
