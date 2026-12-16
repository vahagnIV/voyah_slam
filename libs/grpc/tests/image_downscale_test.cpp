// ImageDownscaleTest: the integer box downscale of D-24 and the keypoint
// coordinate mapping, without any socket.

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>
#include <voyahslam/images/image.h>
#include <voyahslam/remote/image_types.h>

#include "image_downscale.h"

using namespace voyahslam;

namespace {

images::Image<uint8_t, 1> Gray(unsigned width, unsigned height, const std::vector<uint8_t>& values) {
    images::Image<uint8_t, 1> image(width, height);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) image.Set(y, x, 0, values.at(y * width + x));
    }
    return image;
}

TEST(ImageDownscaleTest, BoxAverageRounds) {
    // Block 0: 10 20 10 22 -> sum 62, mean 15.5 rounds up to 16.
    // Block 1: 30 40 30 41 -> sum 141, mean 35.25 rounds to 35.
    const auto source = Gray(4, 2, {10, 20, 30, 40, 10, 22, 30, 41});
    const auto result = remote::detail::BoxDownscale(source, 2);
    ASSERT_EQ(result.Width(), 2u);
    ASSERT_EQ(result.Height(), 1u);
    EXPECT_EQ(result.At(0, 0, 0), 16);
    EXPECT_EQ(result.At(0, 1, 0), 35);
}

TEST(ImageDownscaleTest, RemainderIsDropped) {
    images::Image<uint8_t, 1> source(7, 5);
    for (unsigned y = 0; y < 5; ++y) {
        for (unsigned x = 0; x < 7; ++x) source.Set(y, x, 0, static_cast<uint8_t>(y * 7 + x));
    }
    const auto by_two = remote::detail::BoxDownscale(source, 2);
    EXPECT_EQ(by_two.Width(), 3u);
    EXPECT_EQ(by_two.Height(), 2u);
    const auto by_three = remote::detail::BoxDownscale(source, 3);
    EXPECT_EQ(by_three.Width(), 2u);
    EXPECT_EQ(by_three.Height(), 1u);
    // The 3x3 block at the top left: values 0 1 2 / 7 8 9 / 14 15 16, sum 72, mean 8.
    EXPECT_EQ(by_three.At(0, 0, 0), 8);
    // Dropped columns 6 and rows 3, 4 do not enter: the second block is columns
    // 3..5 of rows 0..2: 3 4 5 / 10 11 12 / 17 18 19, sum 99, mean 11.
    EXPECT_EQ(by_three.At(0, 1, 0), 11);
}

TEST(ImageDownscaleTest, RgbChannelsAreIndependent) {
    images::Image<uint8_t, 3> source(2, 2);
    const uint8_t pixels[4][3] = {{0, 10, 200}, {100, 20, 100}, {200, 30, 0}, {255, 40, 50}};
    for (unsigned i = 0; i < 4; ++i) {
        for (unsigned c = 0; c < 3; ++c) source.Set(i / 2, i % 2, c, pixels[i][c]);
    }
    const auto result = remote::detail::BoxDownscale(source, 2);
    ASSERT_EQ(result.Width(), 1u);
    ASSERT_EQ(result.Height(), 1u);
    EXPECT_EQ(result.At(0, 0, 0), 139);  // (555 + 2) / 4
    EXPECT_EQ(result.At(0, 0, 1), 25);   // (100 + 2) / 4
    EXPECT_EQ(result.At(0, 0, 2), 88);   // (350 + 2) / 4
}

TEST(ImageDownscaleTest, StridedViewIsRead) {
    // A 4 x 2 window at (3, 2) of a 10 x 8 buffer; everything outside is 255 and
    // must not leak into the means.
    images::Image<uint8_t, 1> buffer(10, 8);
    for (unsigned y = 0; y < 8; ++y) {
        for (unsigned x = 0; x < 10; ++x) buffer.Set(y, x, 0, 255);
    }
    const uint8_t inside[2][4] = {{10, 20, 30, 40}, {10, 22, 30, 41}};
    for (unsigned y = 0; y < 2; ++y) {
        for (unsigned x = 0; x < 4; ++x) buffer.Set(2 + y, 3 + x, 0, inside[y][x]);
    }
    const images::Image<uint8_t, 1> view(buffer, 3, 2, 4, 2);
    const auto result = remote::detail::BoxDownscale(view, 2);
    ASSERT_EQ(result.Width(), 2u);
    ASSERT_EQ(result.Height(), 1u);
    EXPECT_EQ(result.At(0, 0, 0), 16);
    EXPECT_EQ(result.At(0, 1, 0), 35);
}

TEST(ImageDownscaleTest, FactorOneCopies) {
    auto source = Gray(3, 2, {1, 2, 3, 4, 5, 6});
    auto copy = remote::detail::BoxDownscale(source, 1);
    ASSERT_EQ(copy.Width(), 3u);
    ASSERT_EQ(copy.Height(), 2u);
    for (unsigned y = 0; y < 2; ++y) {
        for (unsigned x = 0; x < 3; ++x) EXPECT_EQ(copy.At(y, x, 0), source.At(y, x, 0));
    }
    copy.Set(0, 0, 0, 99);
    EXPECT_EQ(source.At(0, 0, 0), 1);  // a copy, not an alias
}

TEST(ImageDownscaleTest, CoordinateMappingRoundTrips) {
    for (const uint32_t k : {1u, 2u, 3u, 16u}) {
        for (const double x : {0.0, 0.5, 7.25, 123.75}) {
            EXPECT_DOUBLE_EQ(remote::ToDownscaled(remote::FromDownscaled(x, k), k), x) << k;
        }
    }
    // The center of block 0 at k = 2 is input x = 0.5 (between pixels 0 and 1).
    EXPECT_DOUBLE_EQ(remote::ToDownscaled(0.5, 2), 0.0);
    EXPECT_DOUBLE_EQ(remote::FromDownscaled(0.0, 2), 0.5);
    // The center of block 0 at k = 3 is the center of input pixel 1.
    EXPECT_DOUBLE_EQ(remote::ToDownscaled(1.0, 3), 0.0);
    // k = 1 changes nothing.
    EXPECT_DOUBLE_EQ(remote::ToDownscaled(12.5, 1), 12.5);
}

}  // namespace
