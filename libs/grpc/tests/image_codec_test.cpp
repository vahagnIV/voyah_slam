// ImageCodecTest: the three image encodings of D-16 (raw, PNG, JPEG) on
// synthetic images, gray and RGB, compact and strided. PNG and raw round trip
// bit-exactly; JPEG within a tolerance.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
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

// A gradient plus noise from a fixed seed: pixel values cover the range and
// neighbours differ, so a codec that drops or reorders anything shows.
template <int C>
images::Image<uint8_t, C> NoisyGradient(unsigned width, unsigned height, uint32_t seed) {
    images::Image<uint8_t, C> image(width, height);
    std::mt19937 random(seed);
    std::uniform_int_distribution<int> noise(-12, 12);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            for (int c = 0; c < C; ++c) {
                const int base = static_cast<int>((x * 3 + y * 2 + c * 61) % 256);
                image.Set(y, x, c, static_cast<uint8_t>(std::clamp(base + noise(random), 0, 255)));
            }
        }
    }
    return image;
}

// A smooth image (a few low-frequency sinusoids), the case JPEG is good at.
template <int C>
images::Image<uint8_t, C> SmoothImage(unsigned width, unsigned height) {
    images::Image<uint8_t, C> image(width, height);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            for (int c = 0; c < C; ++c) {
                const double u = 2.0 * M_PI * x / width;
                const double v = 2.0 * M_PI * y / height;
                const double value = 128.0 + 60.0 * std::sin(u + c) + 40.0 * std::cos(2.0 * v - c) +
                                     15.0 * std::sin(3.0 * u + v);
                image.Set(y, x, c, static_cast<uint8_t>(std::clamp(value, 0.0, 255.0)));
            }
        }
    }
    return image;
}

template <int C>
bool SamePixels(const images::Image<uint8_t, C>& a, const images::Image<uint8_t, C>& b) {
    if (a.Width() != b.Width() || a.Height() != b.Height()) return false;
    for (unsigned y = 0; y < a.Height(); ++y) {
        for (unsigned x = 0; x < a.Width(); ++x) {
            for (int c = 0; c < C; ++c) {
                if (a.At(y, x, c) != b.At(y, x, c)) return false;
            }
        }
    }
    return true;
}

std::span<const uint8_t> Bytes(const std::string& data) {
    return {reinterpret_cast<const uint8_t*>(data.data()), data.size()};
}

// The image itself and a strided view of a larger one, both of the same size.
template <int C>
struct Inputs {
    images::Image<uint8_t, C> compact;
    images::Image<uint8_t, C> parent;
    images::Image<uint8_t, C> view;

    Inputs(unsigned width, unsigned height)
        : compact(NoisyGradient<C>(width, height, 1)),
          parent(NoisyGradient<C>(width + 20, height + 14, 2)),
          view(parent, 7, 5, width, height) {}
};

template <int C>
void ExpectRoundTrip(const char* format, const images::Image<uint8_t, C>& source,
                     const std::string& encoded) {
    const detail::DecodeLimits limits;
    images::Image<uint8_t, C> decoded;
    if (std::string(format) == "raw") {
        decoded = detail::DecodeRaw<C>(Bytes(encoded), source.Width(), source.Height(), limits);
    } else {
        decoded = detail::DecodePng<C>(Bytes(encoded), source.Width(), source.Height(), limits);
    }
    EXPECT_TRUE(SamePixels(source, decoded)) << format << " C=" << C << " " << source.Width()
                                             << "x" << source.Height();
}

template <int C>
void RoundTripAll() {
    for (const auto& [width, height] : {std::pair{64u, 48u}, std::pair{1u, 1u}, std::pair{37u, 5u}}) {
        const Inputs<C> inputs(width, height);
        for (const images::Image<uint8_t, C>* source : {&inputs.compact, &inputs.view}) {
            ExpectRoundTrip<C>("raw", *source, detail::EncodeRaw(*source));
            for (const int level : {0, 1, 9}) {
                ExpectRoundTrip<C>("png", *source, detail::EncodePng(*source, level));
            }
        }
    }
}

TEST(ImageCodecTest, RawRoundTripsExact) {
    for (const auto& [width, height] : {std::pair{64u, 48u}, std::pair{1u, 1u}, std::pair{37u, 5u}}) {
        const Inputs<1> gray(width, height);
        EXPECT_EQ(detail::EncodeRaw(gray.view).size(), size_t{width} * height);
        for (const auto* source : {&gray.compact, &gray.view}) {
            ExpectRoundTrip<1>("raw", *source, detail::EncodeRaw(*source));
        }
        const Inputs<3> rgb(width, height);
        EXPECT_EQ(detail::EncodeRaw(rgb.view).size(), size_t{width} * height * 3);
        for (const auto* source : {&rgb.compact, &rgb.view}) {
            ExpectRoundTrip<3>("raw", *source, detail::EncodeRaw(*source));
        }
    }
}

TEST(ImageCodecTest, PngRoundTripsExact) {
    RoundTripAll<1>();
    RoundTripAll<3>();
}

template <int C>
double MeanAbsError(const images::Image<uint8_t, C>& a, const images::Image<uint8_t, C>& b,
                    int* max_error) {
    double sum = 0.0;
    *max_error = 0;
    for (unsigned y = 0; y < a.Height(); ++y) {
        for (unsigned x = 0; x < a.Width(); ++x) {
            for (int c = 0; c < C; ++c) {
                const int difference = std::abs(int{a.At(y, x, c)} - int{b.At(y, x, c)});
                sum += difference;
                *max_error = std::max(*max_error, difference);
            }
        }
    }
    return sum / (static_cast<double>(a.Width()) * a.Height() * C);
}

template <int C>
void ExpectJpegTolerance() {
    const auto source = SmoothImage<C>(128, 96);
    const detail::DecodeLimits limits;
    const std::string at_90 = detail::EncodeJpeg(source, 90);
    const std::string at_100 = detail::EncodeJpeg(source, 100);
    const auto decoded_90 = detail::DecodeJpeg<C>(Bytes(at_90), 128, 96, limits);
    const auto decoded_100 = detail::DecodeJpeg<C>(Bytes(at_100), 128, 96, limits);
    int max_90 = 0;
    int max_100 = 0;
    const double mean_90 = MeanAbsError(source, decoded_90, &max_90);
    const double mean_100 = MeanAbsError(source, decoded_100, &max_100);
    EXPECT_LT(mean_90, 2.0) << "C=" << C;
    EXPECT_LT(max_90, 40) << "C=" << C;
    EXPECT_LT(mean_100, mean_90) << "C=" << C;
    EXPECT_GT(at_100.size(), at_90.size()) << "C=" << C;
    // A strided view encodes the same pixels as its compact copy.
    images::Image<uint8_t, C> parent(150, 110);
    for (unsigned y = 0; y < 110; ++y) {
        for (unsigned x = 0; x < 150; ++x) {
            for (int c = 0; c < C; ++c) parent.Set(y, x, c, static_cast<uint8_t>(x + 2 * y + c));
        }
    }
    const images::Image<uint8_t, C> view(parent, 9, 7, 128, 96);
    images::Image<uint8_t, C> compact(128, 96);
    view.CopyTo(compact);
    EXPECT_EQ(detail::EncodeJpeg(view, 90), detail::EncodeJpeg(compact, 90));
}

TEST(ImageCodecTest, JpegWithinTolerance) {
    ExpectJpegTolerance<1>();
    ExpectJpegTolerance<3>();
}

template <int C>
void ExpectPngLevels() {
    // Structured with a little noise: it compresses, and more at higher levels.
    auto source = SmoothImage<C>(160, 120);
    std::mt19937 random(3);
    for (unsigned y = 0; y < source.Height(); ++y) {
        for (unsigned x = 0; x < source.Width(); ++x) {
            source.Set(y, x, 0, static_cast<uint8_t>(source.At(y, x, 0) ^ (random() % 4)));
        }
    }
    const detail::DecodeLimits limits;
    const std::string level_0 = detail::EncodePng(source, 0);
    const std::string level_1 = detail::EncodePng(source, 1);
    const std::string level_9 = detail::EncodePng(source, 9);
    EXPECT_GT(level_0.size(), level_1.size()) << "C=" << C;
    EXPECT_LE(level_9.size(), level_1.size()) << "C=" << C;
    for (const std::string* encoded : {&level_0, &level_1, &level_9}) {
        EXPECT_TRUE(SamePixels(source, detail::DecodePng<C>(Bytes(*encoded), 160, 120, limits)));
    }
}

TEST(ImageCodecTest, PngLevelChangesSizeNotPixels) {
    ExpectPngLevels<1>();
    ExpectPngLevels<3>();
}

}  // namespace
