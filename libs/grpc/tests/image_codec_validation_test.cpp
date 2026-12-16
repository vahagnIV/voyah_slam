// ImageCodecValidationTest: the image decoders read bytes from a server the
// client does not control (T-03.2-31, T-03.2-32). Whatever the data, they throw
// DecodeError or return an image; they never crash and never allocate more than
// the cap. The PNG headers here are written by hand, because only
// image_codec.cpp may include the libpng interface.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <random>
#include <span>
#include <string>
#include <vector>
#include <voyahslam/images/image.h>

#include "image_codec.h"

using namespace voyahslam;
namespace detail = voyahslam::remote::detail;

namespace {

uint32_t Crc32(const std::string& data) {
    uint32_t crc = 0xFFFFFFFFu;
    for (const unsigned char byte : data) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

void AppendBigEndian(std::string& out, uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8) out.push_back(static_cast<char>(value >> shift));
}

void AppendChunk(std::string& out, const std::string& type, const std::string& body) {
    AppendBigEndian(out, static_cast<uint32_t>(body.size()));
    const std::string covered = type + body;
    out += covered;
    AppendBigEndian(out, Crc32(covered));
}

// The signature, an IHDR with the given fields, an IDAT whose content is junk
// (a header-only check never reads it) and IEND. The data is not decodable; it
// is there to show what the decoder does with the header alone.
std::string HeaderOnlyPng(uint32_t width, uint32_t height, uint8_t bit_depth, uint8_t color_type) {
    std::string png("\x89PNG\r\n\x1a\n", 8);
    std::string ihdr;
    AppendBigEndian(ihdr, width);
    AppendBigEndian(ihdr, height);
    ihdr.push_back(static_cast<char>(bit_depth));
    ihdr.push_back(static_cast<char>(color_type));
    ihdr.push_back(0);  // deflate
    ihdr.push_back(0);  // adaptive filtering
    ihdr.push_back(0);  // no interlace
    AppendChunk(png, "IHDR", ihdr);
    AppendChunk(png, "IDAT", std::string(8, '\0'));
    AppendChunk(png, "IEND", "");
    return png;
}

// Overwrites the size a JPEG's frame header (SOF0) announces.
std::string PatchJpegSize(std::string jpeg, uint16_t width, uint16_t height) {
    size_t pos = 2;  // after SOI
    while (pos + 4 <= jpeg.size()) {
        const auto marker = static_cast<uint8_t>(jpeg[pos + 1]);
        const size_t length = (static_cast<uint8_t>(jpeg[pos + 2]) << 8) | static_cast<uint8_t>(jpeg[pos + 3]);
        if (marker == 0xC0) {  // SOF0: length, precision, height, width
            jpeg[pos + 5] = static_cast<char>(height >> 8);
            jpeg[pos + 6] = static_cast<char>(height & 0xFF);
            jpeg[pos + 7] = static_cast<char>(width >> 8);
            jpeg[pos + 8] = static_cast<char>(width & 0xFF);
            return jpeg;
        }
        pos += 2 + length;
    }
    ADD_FAILURE() << "no SOF0 marker in the test JPEG";
    return jpeg;
}

template <int C>
images::Image<uint8_t, C> Noisy(unsigned width, unsigned height) {
    images::Image<uint8_t, C> image(width, height);
    std::mt19937 random(7);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            for (int c = 0; c < C; ++c) {
                image.Set(y, x, c, static_cast<uint8_t>((x * 5 + y * 3 + c * 40 + random() % 30) % 256));
            }
        }
    }
    return image;
}

std::span<const uint8_t> Bytes(const std::string& data) {
    return {reinterpret_cast<const uint8_t*>(data.data()), data.size()};
}

// Runs `decode`, which must throw DecodeError whose text contains `needle`.
template <typename Decode>
void ExpectDecodeError(Decode&& decode, const std::string& needle) {
    try {
        decode();
        ADD_FAILURE() << "no DecodeError (wanted: " << needle << ")";
    } catch (const detail::DecodeError& error) {
        EXPECT_NE(std::string(error.what()).find(needle), std::string::npos)
            << "DecodeError text: " << error.what() << " (wanted: " << needle << ")";
    }
}

constexpr uint32_t kHuge = 30000;  // 900 MB as a gray image, far above a 64 MiB cap

TEST(ImageCodecValidationTest, OversizeHeaderIsRejectedBeforeAllocation) {
    const detail::DecodeLimits limits{uint64_t{64} << 20};
    const std::string huge_png = HeaderOnlyPng(kHuge, kHuge, 8, 0);
    const std::string huge_jpeg = PatchJpegSize(detail::EncodeJpeg(Noisy<1>(32, 32), 90), kHuge, kHuge);

    // The message itself claims the size.
    ExpectDecodeError([&] { (void)detail::DecodePng<1>(Bytes(huge_png), kHuge, kHuge, limits); },
                      "max_image_bytes");
    ExpectDecodeError([&] { (void)detail::DecodeJpeg<1>(Bytes(huge_jpeg), kHuge, kHuge, limits); },
                      "max_image_bytes");
    // The message is small and honest-looking, the data's header is the one that
    // announces the size: the header is checked against the cap first.
    ExpectDecodeError([&] { (void)detail::DecodePng<1>(Bytes(huge_png), 32, 32, limits); },
                      "max_image_bytes");
    ExpectDecodeError([&] { (void)detail::DecodeJpeg<1>(Bytes(huge_jpeg), 32, 32, limits); },
                      "max_image_bytes");
    // The same for raw data: no byte count can make the decoder allocate.
    ExpectDecodeError([&] { (void)detail::DecodeRaw<3>({}, 0xFFFFFFFFu, 0xFFFFFFFFu, limits); },
                      "max_image_bytes");
    // A cap of one byte refuses every image, a cap that fits accepts the same one.
    const std::string small = detail::EncodePng(Noisy<1>(16, 16), 1);
    ExpectDecodeError([&] { (void)detail::DecodePng<1>(Bytes(small), 16, 16, {255}); },
                      "max_image_bytes");
    EXPECT_NO_THROW((void)detail::DecodePng<1>(Bytes(small), 16, 16, {256}));
}

TEST(ImageCodecValidationTest, HeaderMustMatchMessage) {
    const detail::DecodeLimits limits;
    const auto gray = Noisy<1>(32, 24);
    const std::string png = detail::EncodePng(gray, 1);
    const std::string jpeg = detail::EncodeJpeg(gray, 90);
    EXPECT_NO_THROW((void)detail::DecodePng<1>(Bytes(png), 32, 24, limits));
    EXPECT_NO_THROW((void)detail::DecodeJpeg<1>(Bytes(jpeg), 32, 24, limits));

    ExpectDecodeError([&] { (void)detail::DecodePng<1>(Bytes(png), 33, 24, limits); }, "message says");
    ExpectDecodeError([&] { (void)detail::DecodePng<1>(Bytes(png), 32, 25, limits); }, "message says");
    ExpectDecodeError([&] { (void)detail::DecodeJpeg<1>(Bytes(jpeg), 33, 24, limits); }, "message says");
    ExpectDecodeError([&] { (void)detail::DecodeJpeg<1>(Bytes(jpeg), 32, 25, limits); }, "message says");
}

TEST(ImageCodecValidationTest, CorruptDataNeverCrashes) {
    const detail::DecodeLimits limits;
    const auto gray = Noisy<1>(40, 30);
    const auto rgb = Noisy<3>(40, 30);
    struct Sample {
        const char* name;
        std::string data;
        int channels;
        bool png;
    };
    const std::vector<Sample> samples = {
        {"png gray", detail::EncodePng(gray, 1), 1, true},
        {"png rgb", detail::EncodePng(rgb, 1), 3, true},
        {"jpeg gray", detail::EncodeJpeg(gray, 90), 1, false},
        {"jpeg rgb", detail::EncodeJpeg(rgb, 90), 3, false},
    };
    const auto decode = [&](const Sample& sample, const std::string& data) {
        if (sample.png) {
            if (sample.channels == 1) (void)detail::DecodePng<1>(Bytes(data), 40, 30, limits);
            else (void)detail::DecodePng<3>(Bytes(data), 40, 30, limits);
        } else {
            if (sample.channels == 1) (void)detail::DecodeJpeg<1>(Bytes(data), 40, 30, limits);
            else (void)detail::DecodeJpeg<3>(Bytes(data), 40, 30, limits);
        }
    };
    int decoded = 0;
    int rejected = 0;
    const auto attempt = [&](const Sample& sample, const std::string& data) {
        try {
            decode(sample, data);
            ++decoded;
        } catch (const detail::DecodeError&) {
            ++rejected;
        }
    };
    std::mt19937 random(12345);
    for (const Sample& sample : samples) {
        SCOPED_TRACE(sample.name);
        ASSERT_NO_THROW(decode(sample, sample.data));  // the untouched data is good
        for (int i = 0; i < 200; ++i) {
            // Truncated at 200 spread positions (the empty and the nearly whole data included).
            attempt(sample, sample.data.substr(0, sample.data.size() * i / 200));
            // One bit flipped at a random position.
            std::string flipped = sample.data;
            flipped[random() % flipped.size()] ^= static_cast<char>(1u << (random() % 8));
            attempt(sample, flipped);
        }
    }
    // Sanity: most truncations are rejected, and some flips in the pixel data still decode.
    EXPECT_GT(rejected, 400);
    EXPECT_GT(decoded, 0);
}

TEST(ImageCodecValidationTest, SixteenBitPngIsRejected) {
    const detail::DecodeLimits limits;
    // 16-bit gray (color type 0) and 16-bit RGB (color type 2), like a 16-bit
    // camera export.
    ExpectDecodeError(
        [&] { (void)detail::DecodePng<1>(Bytes(HeaderOnlyPng(16, 16, 16, 0)), 16, 16, limits); },
        "bit depth 16");
    ExpectDecodeError(
        [&] { (void)detail::DecodePng<3>(Bytes(HeaderOnlyPng(16, 16, 16, 2)), 16, 16, limits); },
        "bit depth 16");
    // Not 8-bit either: 1-bit gray.
    ExpectDecodeError(
        [&] { (void)detail::DecodePng<1>(Bytes(HeaderOnlyPng(16, 16, 1, 0)), 16, 16, limits); },
        "bit depth 1");
}

TEST(ImageCodecValidationTest, ChannelMismatchIsRejected) {
    const detail::DecodeLimits limits;
    const auto gray = Noisy<1>(24, 16);
    const auto rgb = Noisy<3>(24, 16);
    const std::string gray_png = detail::EncodePng(gray, 1);
    const std::string rgb_png = detail::EncodePng(rgb, 1);
    ExpectDecodeError([&] { (void)detail::DecodePng<3>(Bytes(gray_png), 24, 16, limits); }, "color type");
    ExpectDecodeError([&] { (void)detail::DecodePng<1>(Bytes(rgb_png), 24, 16, limits); }, "color type");
    const std::string gray_jpeg = detail::EncodeJpeg(gray, 90);
    const std::string rgb_jpeg = detail::EncodeJpeg(rgb, 90);
    ExpectDecodeError([&] { (void)detail::DecodeJpeg<3>(Bytes(gray_jpeg), 24, 16, limits); }, "color");
    ExpectDecodeError([&] { (void)detail::DecodeJpeg<1>(Bytes(rgb_jpeg), 24, 16, limits); }, "color");
    // Gray with alpha (color type 4) is neither gray nor RGB; a palette PNG
    // (color type 3) without its palette is refused by libpng itself.
    ExpectDecodeError(
        [&] { (void)detail::DecodePng<1>(Bytes(HeaderOnlyPng(16, 16, 8, 4)), 16, 16, limits); },
        "color type");
    ExpectDecodeError(
        [&] { (void)detail::DecodePng<3>(Bytes(HeaderOnlyPng(16, 16, 8, 3)), 16, 16, limits); }, "");
}

TEST(ImageCodecValidationTest, RawSizeMustMatch) {
    const detail::DecodeLimits limits;
    const std::string data = detail::EncodeRaw(Noisy<3>(10, 6));
    ASSERT_EQ(data.size(), 180u);
    EXPECT_NO_THROW((void)detail::DecodeRaw<3>(Bytes(data), 10, 6, limits));
    ExpectDecodeError([&] { (void)detail::DecodeRaw<3>(Bytes(data), 10, 7, limits); }, "does not match");
    ExpectDecodeError([&] { (void)detail::DecodeRaw<3>(Bytes(data), 9, 6, limits); }, "does not match");
    ExpectDecodeError([&] { (void)detail::DecodeRaw<3>(Bytes(data.substr(1)), 10, 6, limits); },
                      "does not match");
    ExpectDecodeError([&] { (void)detail::DecodeRaw<3>(Bytes(data + "x"), 10, 6, limits); },
                      "does not match");
    ExpectDecodeError([&] { (void)detail::DecodeRaw<1>(Bytes(data), 0, 6, limits); }, "empty");
}

}  // namespace
