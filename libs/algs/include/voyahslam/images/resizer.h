#ifndef VOYAHSLAM_IMAGES_RESIZER_H
#define VOYAHSLAM_IMAGES_RESIZER_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <vector>
#include <voyahslam/images/bilinear_interpolation.h>

namespace voyahslam::images {

template <typename T, int C,
          template <typename, int> class Sampler = BilinearInterpolation>
class Resizer {
  Sampler<T, C> sampler_;

public:
  Image<T, C> Resize(const Image<T, C> &src, size_t new_width, size_t new_height) const {
    Image<T, C> resizedImage(new_width, new_height);
    Resize(src, resizedImage);
    return resizedImage;
  }

  void Resize(const Image<T, C> &src, Image<T, C> &image_to) const {
    if constexpr (std::is_same_v<Sampler<T, C>, BilinearInterpolation<T, C>>) {
      ResizeBilinear(src, image_to);
    } else {
      double scale_x = static_cast<double>(src.Width()) / image_to.Width();
      double scale_y = static_cast<double>(src.Height()) / image_to.Height();
      for (size_t y = 0; y < image_to.Height(); ++y) {
        float y_o = scale_y * y;
        for (size_t x = 0; x < image_to.Width(); ++x) {
          float x_o = scale_x * x;
          for (size_t c = 0; c < image_to.Channels(); ++c) {
            image_to.Set(y, x, c, sampler_.Sample(src, y_o, x_o, c));
          }
        }
      }
    }
  }

private:
  // Where one output column (or row) samples: the two source indices and the
  // weight of the second, exactly as BilinearInterpolation::Sample derives them.
  struct Tap {
    size_t first;
    size_t second;
    double weight;
  };

  static Tap MakeTap(float position, size_t size) {
    const size_t first = std::min(static_cast<unsigned>(std::floor(std::max(0.f, position))),
                                  static_cast<unsigned>(size - 1));
    const size_t second = first == size - 1 ? first : first + 1;
    return Tap{first, second, static_cast<double>(position - first)};
  }

  // std::round (half away from zero) then the clamp into T, as Sample does it,
  // without the libm call std::round is on baseline x86-64 and without branches
  // (the fraction is close to random on real images, so branches mispredict).
  // Exact for |value| < 2^52: the truncation and the difference are exact.
  static T RoundAndClamp(double value) {
    int64_t rounded = static_cast<int64_t>(value);
    const double fraction = value - static_cast<double>(rounded);
    rounded += static_cast<int64_t>(fraction >= 0.5) - static_cast<int64_t>(fraction <= -0.5);
    constexpr int64_t kLowest = static_cast<int64_t>(std::numeric_limits<T>::lowest());
    constexpr int64_t kMax = static_cast<int64_t>(std::numeric_limits<T>::max());
    return static_cast<T>(std::min(kMax, std::max(kLowest, rounded)));
  }

  // BilinearInterpolation::Sample for every pixel, bit for bit (the same float
  // positions, the same double arithmetic, the same rounding and clamping), with
  // the per-column and per-row taps computed once instead of per pixel.
  static void ResizeBilinear(const Image<T, C> &src, Image<T, C> &image_to) {
    const double scale_x = static_cast<double>(src.Width()) / image_to.Width();
    const double scale_y = static_cast<double>(src.Height()) / image_to.Height();
    std::vector<Tap> columns(image_to.Width());
    for (size_t x = 0; x < columns.size(); ++x) {
      const float x_o = scale_x * x;
      columns[x] = MakeTap(x_o, src.Width());
    }
    const T *src_data = src.GetData() + src.Offset();
    const size_t src_row = static_cast<size_t>(src.Stride()) * C;
    T *dst_data = image_to.GetData() + image_to.Offset();
    const size_t dst_row = static_cast<size_t>(image_to.Stride()) * C;
    for (size_t y = 0; y < image_to.Height(); ++y) {
      const float y_o = scale_y * y;
      const Tap row = MakeTap(y_o, src.Height());
      const T *top = src_data + row.first * src_row;
      const T *bottom = src_data + row.second * src_row;
      T *out = dst_data + y * dst_row;
      for (size_t x = 0; x < columns.size(); ++x) {
        const Tap &column = columns[x];
        for (size_t c = 0; c < C; ++c) {
          const double top_left = top[column.first * C + c];
          const double bottom_left = bottom[column.first * C + c];
          const double value_at_top = (top[column.second * C + c] - top_left) * column.weight + top_left;
          const double value_at_bottom =
              (bottom[column.second * C + c] - bottom_left) * column.weight + bottom_left;
          const double result = (value_at_bottom - value_at_top) * row.weight + value_at_top;
          if constexpr (std::is_integral_v<T> && sizeof(T) < sizeof(int64_t)) {
            out[x * C + c] = RoundAndClamp(result);
          } else {
            constexpr double kLowest = static_cast<double>(std::numeric_limits<T>::lowest());
            constexpr double kMax = static_cast<double>(std::numeric_limits<T>::max());
            out[x * C + c] = static_cast<T>(std::max(kLowest, std::min(kMax, std::is_integral_v<T> ? std::round(result) : result)));
          }
        }
      }
    }
  }
};

} // namespace voyahslam::images

#endif // VOYAHSLAM_IMAGES_RESIZER_H
