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

bool CentrePixelMasked(const images::TImageU8Gray& mask, double x, double y) {
    long px, py;
    CentrePixel(mask, x, y, px, py);
    return mask.At(py, px, 0) != 0;
}

// The baseline's columns whose centre is not masked, in baseline order.
Features Expected(const Features& baseline, const images::TImageU8Gray& mask) {
    std::vector<Eigen::Index> kept;
    for (Eigen::Index i = 0; i < baseline.points().cols(); ++i)
        if (!CentrePixelMasked(mask, baseline.points()(0, i), baseline.points()(1, i)))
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
