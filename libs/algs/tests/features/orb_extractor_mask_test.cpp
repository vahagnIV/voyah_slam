#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "voyahslam/features/orb_feature_extractor.h"

using namespace voyahslam;
using namespace voyahslam::features;

namespace {

using Features = OrbFeatureExtractor::TFeatures;
using Workspace = OrbFeatureExtractor::Workspace;

// Seeded multi-scale blocky noise (random cells of 4 and 16 px): corners and blobs at several
// scales. `seed` makes distinct frames of the same size.
images::TWorkingImage MakeNoiseImage(unsigned size, unsigned seed = 42) {
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> dist(0, 127);
    const unsigned fine = size / 4, coarse = size / 16;
    std::vector<int> fine_cells(fine * fine), coarse_cells(coarse * coarse);
    for (int& v : fine_cells) v = dist(rng);
    for (int& v : coarse_cells) v = dist(rng);
    images::TWorkingImage image(size, size);
    for (unsigned y = 0; y < size; ++y)
        for (unsigned x = 0; x < size; ++x)
            image.Set(y, x, 0,
                      static_cast<uint8_t>(fine_cells[(y / 4) * fine + x / 4] / 2 +
                                           coarse_cells[(y / 16) * coarse + x / 16]));
    return image;
}

// Field-by-field, bit-exact comparison (the same fields the golden test digests).
::testing::AssertionResult SameFeatures(const Features& a, const Features& b) {
    if (a.points().cols() != b.points().cols())
        return ::testing::AssertionFailure()
               << "count " << a.points().cols() << " vs " << b.points().cols();
    const auto same_bytes = [](const auto& x, const auto& y) {
        return x.rows() == y.rows() && x.cols() == y.cols() &&
               (x.size() == 0 || std::memcmp(x.data(), y.data(), sizeof(x(0)) * x.size()) == 0);
    };
    if (!same_bytes(a.points(), b.points())) return ::testing::AssertionFailure() << "points differ";
    if (!same_bytes(a.strengths(), b.strengths()))
        return ::testing::AssertionFailure() << "strengths differ";
    if (!same_bytes(a.angles(), b.angles())) return ::testing::AssertionFailure() << "angles differ";
    if (!same_bytes(a.levels(), b.levels())) return ::testing::AssertionFailure() << "levels differ";
    if (!same_bytes(a.descriptors(), b.descriptors()))
        return ::testing::AssertionFailure() << "descriptors differ";
    return ::testing::AssertionSuccess();
}

// True when `call` throws std::invalid_argument whose message contains `part`.
template <typename F> bool ThrowsInvalidArgumentContaining(F&& call, const std::string& part) {
    try {
        call();
    } catch (const std::invalid_argument& e) {
        return std::string(e.what()).find(part) != std::string::npos;
    } catch (...) {
        return false;
    }
    return false;
}

// A w x h mask whose pixels in [x0, x1) x [y0, y1) are `value` and every other pixel 0. Every
// pixel is written: Image(w, h) leaves its buffer uninitialised.
images::TImageU8Gray MakeMask(unsigned w, unsigned h, uint8_t value, unsigned x0, unsigned y0,
                              unsigned x1, unsigned y1) {
    images::TImageU8Gray mask(w, h);
    for (unsigned y = 0; y < h; ++y)
        for (unsigned x = 0; x < w; ++x)
            mask.Set(y, x, 0, (x >= x0 && x < x1 && y >= y0 && y < y1) ? value : 0);
    return mask;
}

// Paints a further rectangle of `value` onto an existing mask.
void PaintRect(images::TImageU8Gray& mask, uint8_t value, unsigned x0, unsigned y0, unsigned x1,
               unsigned y1) {
    for (unsigned y = y0; y < y1 && y < mask.Height(); ++y)
        for (unsigned x = x0; x < x1 && x < mask.Width(); ++x) mask.Set(y, x, 0, value);
}

// The mask used by most tests: the right third and a 100x100 block at (150, 150).
images::TImageU8Gray MakeBlockMask(unsigned size, uint8_t value = 255) {
    images::TImageU8Gray mask = MakeMask(size, size, value, 2 * size / 3, 0, size, size);
    PaintRect(mask, value, 150, 150, 250, 250);
    return mask;
}

// The pixel nearest to the returned level-0 centre, clamped into the image.
void CentrePixel(const images::TImageU8Gray& mask, double x, double y, long& out_px, long& out_py) {
    out_px = std::clamp(std::lround(x), 0L, static_cast<long>(mask.Width()) - 1);
    out_py = std::clamp(std::lround(y), 0L, static_cast<long>(mask.Height()) - 1);
}

// True when a nonzero mask pixel lies in the square window of half-side `margin` around the
// centre pixel, clipped at the image border (margin 0: the centre pixel only).
bool WindowMasked(const images::TImageU8Gray& mask, double x, double y, unsigned margin = 0) {
    long px, py;
    CentrePixel(mask, x, y, px, py);
    const long limit = static_cast<long>(std::max(mask.Width(), mask.Height()));
    const long m = static_cast<long>(std::min<unsigned long>(margin, limit));
    const long x0 = std::max(0L, px - m), x1 = std::min(static_cast<long>(mask.Width()) - 1, px + m);
    const long y0 = std::max(0L, py - m), y1 = std::min(static_cast<long>(mask.Height()) - 1, py + m);
    for (long yy = y0; yy <= y1; ++yy)
        for (long xx = x0; xx <= x1; ++xx)
            if (mask.At(yy, xx, 0) != 0) return true;
    return false;
}

bool CentrePixelMasked(const images::TImageU8Gray& mask, double x, double y) {
    return WindowMasked(mask, x, y, 0);
}

// The baseline's columns whose window is not masked, in baseline order.
Features Expected(const Features& baseline, const images::TImageU8Gray& mask, unsigned margin = 0) {
    std::vector<Eigen::Index> kept;
    for (Eigen::Index i = 0; i < baseline.points().cols(); ++i)
        if (!WindowMasked(mask, baseline.points()(0, i), baseline.points()(1, i), margin))
            kept.push_back(i);
    geometry::TPoints2DF points = baseline.points()(Eigen::all, kept).eval();
    geometry::TRowVectorF strengths = baseline.strengths()(Eigen::all, kept).eval();
    geometry::TRowVectorF angles = baseline.angles()(Eigen::all, kept).eval();
    Features::TDescriptors descriptors = baseline.descriptors()(Eigen::all, kept).eval();
    TLevels levels = baseline.levels()(Eigen::all, kept).eval();
    return Features(std::move(points), std::move(strengths), std::move(angles),
                    std::move(descriptors), std::move(levels));
}

constexpr size_t kFeatures = 1000;
constexpr unsigned kSize = 512;

}  // namespace

TEST(OrbMaskTest, AllZeroMaskEqualsNoMask) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray zero = MakeMask(kSize, kSize, 255, 0, 0, 0, 0);
    const Features baseline = extractor.DetectAndExtract(image, kFeatures);
    ASSERT_GT(baseline.points().cols(), 0);

    Workspace workspace;
    EXPECT_TRUE(SameFeatures(extractor.DetectAndExtract(image, kFeatures, workspace, zero),
                             baseline));
    EXPECT_TRUE(SameFeatures(extractor.DetectAndExtract(image, kFeatures, zero), baseline));

    for (const unsigned margin : {7u, std::numeric_limits<unsigned>::max()}) {
        EXPECT_TRUE(SameFeatures(
            extractor.DetectAndExtract(image, kFeatures, workspace, zero, margin), baseline))
            << "margin " << margin;
        EXPECT_TRUE(
            SameFeatures(extractor.DetectAndExtract(image, kFeatures, zero, margin), baseline))
            << "margin " << margin;
    }
}

TEST(OrbMaskTest, NoKeypointCentreOnMaskedPixel) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray mask = MakeBlockMask(kSize);
    const Features baseline = extractor.DetectAndExtract(image, kFeatures);

    Workspace workspace;
    const Features masked = extractor.DetectAndExtract(image, kFeatures, workspace, mask);
    ASSERT_GT(masked.points().cols(), 0);
    EXPECT_LT(masked.points().cols(), baseline.points().cols());
    for (Eigen::Index i = 0; i < masked.points().cols(); ++i)
        EXPECT_FALSE(CentrePixelMasked(mask, masked.points()(0, i), masked.points()(1, i)))
            << "keypoint " << i << " at (" << masked.points()(0, i) << ", "
            << masked.points()(1, i) << ")";

    const Features masked_alloc = extractor.DetectAndExtract(image, kFeatures, mask);
    EXPECT_TRUE(SameFeatures(masked_alloc, masked));
}

TEST(OrbMaskTest, MaskedResultIsBaselineMinusMaskedColumns) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray mask = MakeBlockMask(kSize);
    const Features baseline = extractor.DetectAndExtract(image, kFeatures);

    Workspace workspace;
    const Features masked = extractor.DetectAndExtract(image, kFeatures, workspace, mask);
    EXPECT_TRUE(SameFeatures(masked, Expected(baseline, mask)));
}

TEST(OrbMaskTest, MaskOfAnotherSizeThrows) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray wrong_width = MakeMask(kSize - 1, kSize, 0, 0, 0, 0, 0);
    const images::TImageU8Gray wrong_height = MakeMask(kSize, kSize - 1, 0, 0, 0, 0, 0);
    const images::TImageU8Gray empty;

    Workspace workspace;
    for (const images::TImageU8Gray* mask : {&wrong_width, &wrong_height, &empty}) {
        EXPECT_TRUE(ThrowsInvalidArgumentContaining(
            [&] { (void)extractor.DetectAndExtract(image, kFeatures, workspace, *mask); }, "mask"));
        EXPECT_TRUE(ThrowsInvalidArgumentContaining(
            [&] { (void)extractor.DetectAndExtract(image, kFeatures, *mask); }, "mask"));
    }

    // A rejected mask leaves the workspace usable: first use on 512, a 384 image with a 512 mask
    // (throws), then the 512 image again.
    const images::TImageU8Gray zero = MakeMask(kSize, kSize, 255, 0, 0, 0, 0);
    Workspace reused;
    const Features first = extractor.DetectAndExtract(image, kFeatures, reused, zero);
    const images::TWorkingImage small = MakeNoiseImage(384, 3);
    EXPECT_TRUE(ThrowsInvalidArgumentContaining(
        [&] { (void)extractor.DetectAndExtract(small, kFeatures, reused, zero); }, "mask"));
    EXPECT_TRUE(SameFeatures(extractor.DetectAndExtract(image, kFeatures, reused, zero), first));
}

TEST(OrbMaskTest, MarginDropsKeypointsNearTheMask) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray mask = MakeBlockMask(kSize);
    const Features baseline = extractor.DetectAndExtract(image, kFeatures);

    Workspace workspace;
    Eigen::Index previous = extractor.DetectAndExtract(image, kFeatures, workspace, mask)
                                .points()
                                .cols();
    const Eigen::Index at_margin_0 = previous;
    for (const unsigned margin : {3u, 10u, 40u}) {
        const Features result = extractor.DetectAndExtract(image, kFeatures, workspace, mask, margin);
        EXPECT_TRUE(SameFeatures(result, Expected(baseline, mask, margin))) << "margin " << margin;
        for (Eigen::Index i = 0; i < result.points().cols(); ++i)
            EXPECT_FALSE(WindowMasked(mask, result.points()(0, i), result.points()(1, i), margin))
                << "margin " << margin << " keypoint " << i;
        EXPECT_LE(result.points().cols(), previous) << "margin " << margin;
        previous = result.points().cols();
    }
    EXPECT_LT(previous, at_margin_0);
}

TEST(OrbMaskTest, MarginIsClippedAtTheBorderAndCannotOverflow) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray strip = MakeMask(kSize, kSize, 255, 504, 0, kSize, kSize);
    const images::TImageU8Gray zero = MakeMask(kSize, kSize, 255, 0, 0, 0, 0);
    const Features baseline = extractor.DetectAndExtract(image, kFeatures);
    ASSERT_GT(baseline.points().cols(), 0);

    Workspace workspace;
    EXPECT_TRUE(SameFeatures(extractor.DetectAndExtract(image, kFeatures, workspace, strip, 20),
                             Expected(baseline, strip, 20)));

    constexpr unsigned kHuge = std::numeric_limits<unsigned>::max();
    Features everything;
    EXPECT_NO_THROW(everything = extractor.DetectAndExtract(image, kFeatures, workspace, strip, kHuge));
    EXPECT_EQ(everything.points().cols(), 0);
    EXPECT_TRUE(SameFeatures(extractor.DetectAndExtract(image, kFeatures, workspace, zero, kHuge),
                             baseline));
}

TEST(OrbMaskTest, FullyMaskedFrameReturnsNoFeatures) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray all = MakeMask(kSize, kSize, 255, 0, 0, kSize, kSize);
    const Features baseline = extractor.DetectAndExtract(image, kFeatures);

    Workspace workspace;
    for (const unsigned margin : {0u, 5u}) {
        const Features result = extractor.DetectAndExtract(image, kFeatures, workspace, all, margin);
        EXPECT_EQ(result.points().rows(), 2);
        EXPECT_EQ(result.points().cols(), 0) << "margin " << margin;
        EXPECT_EQ(result.strengths().cols(), 0);
        EXPECT_EQ(result.angles().cols(), 0);
        EXPECT_EQ(result.levels().cols(), 0);
        EXPECT_EQ(result.descriptors().rows(), OrbFeatureExtractor::DescriptorSize);
        EXPECT_EQ(result.descriptors().cols(), 0);
    }
    // The same workspace is still usable.
    EXPECT_TRUE(SameFeatures(extractor.DetectAndExtract(image, kFeatures, workspace), baseline));
}

TEST(OrbMaskTest, StridedMaskViewEqualsCompactMask) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);
    const images::TImageU8Gray compact = MakeBlockMask(kSize);

    // A 522x522 parent: 255 outside [5, 517)^2, the compact mask inside at offset (5, 5). A read
    // with the wrong row pitch would hit the 255 border.
    constexpr unsigned kBorder = 5;
    images::TImageU8Gray parent(kSize + 2 * kBorder, kSize + 2 * kBorder);
    for (unsigned y = 0; y < parent.Height(); ++y)
        for (unsigned x = 0; x < parent.Width(); ++x) {
            const bool inside = x >= kBorder && x < kBorder + kSize && y >= kBorder &&
                                y < kBorder + kSize;
            parent.Set(y, x, 0, inside ? compact.At(y - kBorder, x - kBorder, 0) : 255);
        }
    const images::TImageU8Gray view(parent, kBorder, kBorder, kSize, kSize);
    ASSERT_NE(view.Stride(), view.Width());

    Workspace workspace;
    for (const unsigned margin : {0u, 10u}) {
        EXPECT_TRUE(SameFeatures(extractor.DetectAndExtract(image, kFeatures, workspace, view, margin),
                                 extractor.DetectAndExtract(image, kFeatures, workspace, compact, margin)))
            << "margin " << margin;
    }
}

TEST(OrbMaskTest, StereoIsTwoIndependentCalls) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage left = MakeNoiseImage(kSize, 11);
    const images::TWorkingImage right = MakeNoiseImage(kSize, 12);
    const images::TImageU8Gray left_mask = MakeMask(kSize, kSize, 255, 0, 0, kSize / 2, kSize);
    const images::TImageU8Gray right_mask = MakeMask(kSize, kSize, 255, 0, 0, kSize, kSize / 4);

    const Features left_alone = extractor.DetectAndExtract(left, kFeatures, left_mask);
    const Features right_alone = extractor.DetectAndExtract(right, kFeatures, right_mask);
    const Features right_baseline = extractor.DetectAndExtract(right, kFeatures);
    ASSERT_GT(left_alone.points().cols(), 0);
    ASSERT_GT(right_alone.points().cols(), 0);

    Workspace left_workspace, right_workspace;
    for (int round = 0; round < 2; ++round) {
        EXPECT_TRUE(SameFeatures(
            extractor.DetectAndExtract(left, kFeatures, left_workspace, left_mask), left_alone))
            << "round " << round;
        EXPECT_TRUE(SameFeatures(
            extractor.DetectAndExtract(right, kFeatures, right_workspace, right_mask), right_alone))
            << "round " << round;
    }
    // The left mask has no effect on the right camera's result.
    EXPECT_TRUE(SameFeatures(right_alone, Expected(right_baseline, right_mask)));
}

TEST(OrbMaskTest, AnyNonzeroValueIsMasked) {
    const OrbFeatureExtractor extractor;
    const images::TWorkingImage image = MakeNoiseImage(kSize, 7);

    Workspace workspace;
    const Features reference =
        extractor.DetectAndExtract(image, kFeatures, workspace, MakeBlockMask(kSize, 255));
    for (const uint8_t value : {uint8_t{1}, uint8_t{7}, uint8_t{128}}) {
        EXPECT_TRUE(SameFeatures(
            extractor.DetectAndExtract(image, kFeatures, workspace, MakeBlockMask(kSize, value)),
            reference))
            << "value " << int{value};
    }
}
