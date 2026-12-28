#include "resizer_tests.h"

#include "voyahslam/images/resizer.h"

#include <cstring>
#include <random>

namespace voyahslam::tests {

TEST_F(ResizerTests, ResizesImage) {

  images::Image<uint8_t, 1> image(3, 3);
  image.Set(0, 0, 0, 1);
  image.Set(1, 0, 0, 1);
  image.Set(2, 0, 0, 1);
  image.Set(0, 1, 0, 2);
  image.Set(1, 1, 0, 2);
  image.Set(2, 1, 0, 2);
  image.Set(0, 2, 0, 1);
  image.Set(1, 2, 0, 1);
  image.Set(2, 2, 0, 1);

  images::Resizer<uint8_t, 1> resizer;
  auto resized = resizer.Resize(image, 2, 2);
  ASSERT_DOUBLE_EQ(resized.At(0, 0, 0), 1);
  ASSERT_DOUBLE_EQ(resized.At(1, 0, 0), 1);
  // Output column 1 samples source x = 1.5, halfway between 2 and 1: the
  // bilinear value 1.5 is rounded (not truncated) for integer pixels.
  ASSERT_DOUBLE_EQ(resized.At(0, 1, 0), 2);
  ASSERT_DOUBLE_EQ(resized.At(1, 1, 0), 2);
}

namespace {

// The per-pixel reference: BilinearInterpolation::Sample at the positions the
// Resizer has always used.
template <typename T, int C>
images::Image<T, C> SampleEveryPixel(const images::Image<T, C> &src, unsigned width, unsigned height) {
  images::BilinearInterpolation<T, C> sampler;
  images::Image<T, C> result(width, height);
  const double scale_x = static_cast<double>(src.Width()) / width;
  const double scale_y = static_cast<double>(src.Height()) / height;
  for (size_t y = 0; y < height; ++y) {
    const float y_o = scale_y * y;
    for (size_t x = 0; x < width; ++x) {
      const float x_o = scale_x * x;
      for (size_t c = 0; c < C; ++c) result.Set(y, x, c, sampler.Sample(src, y_o, x_o, c));
    }
  }
  return result;
}

template <typename T, int C>
void ExpectResizeEqualsSampling(const images::Image<T, C> &src, unsigned width, unsigned height) {
  const auto expected = SampleEveryPixel(src, width, height);
  const auto resized = images::Resizer<T, C>().Resize(src, width, height);
  for (unsigned y = 0; y < height; ++y)
    for (unsigned x = 0; x < width; ++x)
      for (unsigned c = 0; c < C; ++c) {
        const T a = expected.At(y, x, c);
        const T b = resized.At(y, x, c);
        ASSERT_EQ(0, std::memcmp(&a, &b, sizeof(T)))
            << src.Width() << "x" << src.Height() << " -> " << width << "x" << height << ", pixel (" << x
            << ", " << y << ", " << c << ")";
      }
}

}  // namespace

// The Resizer's precomputed-tap loop is BilinearInterpolation::Sample per pixel
// bit for bit (the ORB pyramid depends on it, OrbExtractorGoldenTest): the
// extractor's 1.2 steps from 1024 px, down- and upscaling, a strided source,
// several channels and a float image.
TEST_F(ResizerTests, ResizeEqualsPerPixelSampling) {
  std::mt19937 rng(11);
  std::uniform_int_distribution<int> pixel(0, 255);
  images::Image<uint8_t, 1> gray(1024, 1024);
  for (unsigned y = 0; y < 1024; ++y)
    for (unsigned x = 0; x < 1024; ++x) gray.Set(y, x, 0, static_cast<uint8_t>(pixel(rng)));
  ExpectResizeEqualsSampling(gray, 853, 853);  // the first ORB level step (1024 / 1.2)
  images::Image<uint8_t, 1> view(gray, 10, 20, 711, 400);
  ExpectResizeEqualsSampling(view, 593, 333);
  ExpectResizeEqualsSampling(view, 1000, 450);  // upscaling reaches the last row and column
  images::Image<uint8_t, 3> color(50, 31);
  for (unsigned y = 0; y < 31; ++y)
    for (unsigned x = 0; x < 50; ++x)
      for (unsigned c = 0; c < 3; ++c) color.Set(y, x, c, static_cast<uint8_t>(pixel(rng)));
  ExpectResizeEqualsSampling(color, 37, 23);
  std::uniform_real_distribution<float> value(-100.f, 100.f);
  images::Image<float, 1> real(64, 48);
  for (unsigned y = 0; y < 48; ++y)
    for (unsigned x = 0; x < 64; ++x) real.Set(y, x, 0, value(rng));
  ExpectResizeEqualsSampling(real, 53, 40);
}

} // namespace voyahslam::tests
