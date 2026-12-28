#ifndef VOYAHSLAM_IMAGES_FILTER_H
#define VOYAHSLAM_IMAGES_FILTER_H

#include <voyahslam/images/image.h>
#include <cassert>
#include <cmath>
#include <algorithm>
#include <limits>
#include <type_traits>
#include <vector>

namespace voyahslam::images {

template <typename T, int C = 1, typename K = T> class Filter {
public:
  static Image<decltype(std::declval<T>() * std::declval<K>()), C>
  Apply(const Image<K, 1> &kernel, const Image<T, C> &image) {
    using ResultType = decltype(std::declval<T>() * std::declval<K>());
    Image<ResultType, C> result(image.Width(), image.Height());

    assert(kernel.Width() > 1 && kernel.Height() > 1 &&
           "Kernel must be a 2D rectangular kernel (width > 1 AND height > 1)");
    assert(kernel.Width() <= image.Width() && kernel.Height() <= image.Height() &&
           "Kernel size must be smaller than or equal to image size");

    const size_t kernel_width = kernel.Width();
    const size_t kernel_height = kernel.Height();
    const size_t kernel_center_x = kernel_width / 2;
    const size_t kernel_center_y = kernel_height / 2;

    for (size_t y = 0; y < image.Height(); ++y) {
      for (size_t x = 0; x < image.Width(); ++x) {
        for (size_t c = 0; c < image.Channels(); ++c) {
          ResultType sum = ResultType(0);
          K kernel_sum = K(0);

          for (size_t ky = 0; ky < kernel_height; ++ky) {
            for (size_t kx = 0; kx < kernel_width; ++kx) {
              int image_x = static_cast<int>(x) + static_cast<int>(kx) - static_cast<int>(kernel_center_x);
              int image_y = static_cast<int>(y) + static_cast<int>(ky) - static_cast<int>(kernel_center_y);

              int clamped_x = image_x;
              int clamped_y = image_y;
              if (clamped_x < 0) clamped_x = -clamped_x;
              if (clamped_x >= image.Width()) clamped_x = 2 * image.Width() - clamped_x - 1;
              if (clamped_y < 0) clamped_y = -clamped_y;
              if (clamped_y >= image.Height()) clamped_y = 2 * image.Height() - clamped_y - 1;

              K kernel_val = kernel.At(ky, kx, 0);
              sum += static_cast<ResultType>(image.At(clamped_y, clamped_x, c)) * kernel_val;
              kernel_sum += kernel_val;
            }
          }

          if (kernel_sum != K(0)) {
            result.Set(y, x, c, sum / kernel_sum);
          } else {
            result.Set(y, x, c, ResultType(0));
          }
        }
      }
    }

    return result;
  }

  static Image<decltype(std::declval<T>() * std::declval<K>()), C>
  ApplySeparable(const Image<K, 1> &kernel_x, const Image<K, 1> &kernel_y,
                 const Image<T, C> &image) {
    using ResultType = decltype(std::declval<T>() * std::declval<K>());

    assert(kernel_x.Height() == 1 && "kernel_x must be a row vector (height=1)");
    assert(kernel_y.Width() == 1 && "kernel_y must be a column vector (width=1)");

    Image<ResultType, C> intermediate = ApplyHorizontal(kernel_x, image);
    return ApplyVertical(kernel_y, intermediate);
  }

  // The separable filter above into caller-owned images: bit for bit the same
  // result (the same products summed in the same tap order and divided by the
  // same kernel sum), but row-wise loops the compiler vectorizes and no
  // allocation. Single channel only. `out_scratch` (the horizontal pass) and
  // `out_result` must both have the image's width and height; views of a larger
  // buffer are fine, so one level-0-sized buffer serves every pyramid level.
  // Each kernel's radius must be below the image's width (x) and height (y),
  // as for the overload above (one reflection at each border).
  template <typename R>
  static void ApplySeparable(const Image<K, 1> &kernel_x, const Image<K, 1> &kernel_y,
                             const Image<T, 1> &image, Image<R, 1> &out_scratch,
                             Image<R, 1> &out_result) {
    static_assert(C == 1, "the buffer overload is single-channel");
    static_assert(std::is_same_v<R, decltype(std::declval<T>() * std::declval<K>())>,
                  "R is the type the allocating overload returns");
    assert(kernel_x.Height() == 1 && "kernel_x must be a row vector (height=1)");
    assert(kernel_y.Width() == 1 && "kernel_y must be a column vector (width=1)");
    const size_t width = image.Width();
    const size_t height = image.Height();
    assert(out_scratch.Width() == width && out_scratch.Height() == height);
    assert(out_result.Width() == width && out_result.Height() == height);
    const size_t size_x = kernel_x.Width();
    const size_t size_y = kernel_y.Height();
    const size_t radius_x = size_x / 2;
    const size_t radius_y = size_y / 2;
    assert(radius_x < width && radius_y < height);

    // The kernel sums the allocating overload recomputes per pixel, in the same order.
    K sum_x = K(0);
    for (size_t k = 0; k < size_x; ++k) sum_x += kernel_x.At(0, k, 0);
    K sum_y = K(0);
    for (size_t k = 0; k < size_y; ++k) sum_y += kernel_y.At(k, 0, 0);

    // Horizontal: one input row widened to R and padded with its reflection
    // (x < 0 reads -x, x >= width reads 2 * width - x - 1), then the taps
    // accumulated over the whole row, tap by tap.
    std::vector<R> padded(width + 2 * radius_x);
    for (size_t y = 0; y < height; ++y) {
      const T *in = RowOf(image, y);
      for (size_t x = 0; x < width; ++x) padded[radius_x + x] = static_cast<R>(in[x]);
      for (size_t i = 1; i <= radius_x; ++i) {
        padded[radius_x - i] = static_cast<R>(in[i]);
        padded[radius_x + width - 1 + i] = static_cast<R>(in[width - i]);
      }
      R *out = RowOf(out_scratch, y);
      AccumulateRow(kernel_x, size_x, padded.data(), out, width, sum_x);
    }

    // Vertical: the same, over the rows of the horizontal result.
    for (size_t y = 0; y < height; ++y) {
      R *out = RowOf(out_result, y);
      std::fill(out, out + width, R(0));
      for (size_t k = 0; k < size_y; ++k) {
        long source_y = static_cast<long>(y + k) - static_cast<long>(radius_y);
        if (source_y < 0) source_y = -source_y;
        if (source_y >= static_cast<long>(height)) source_y = 2 * static_cast<long>(height) - source_y - 1;
        const R *in = RowOf(static_cast<const Image<R, 1> &>(out_scratch), source_y);
        const K tap = kernel_y.At(k, 0, 0);
        for (size_t x = 0; x < width; ++x) out[x] += in[x] * tap;
      }
      for (size_t x = 0; x < width; ++x) out[x] = sum_y != K(0) ? out[x] / sum_y : R(0);
    }
  }

private:
  template <typename P> static P *RowOf(Image<P, 1> &image, size_t y) {
    return image.GetData() + image.Offset() + y * image.Stride();
  }
  template <typename P> static const P *RowOf(const Image<P, 1> &image, size_t y) {
    return image.GetData() + image.Offset() + y * image.Stride();
  }

  // out[x] = (sum over k of in[x + k] * kernel[k]) / kernel_sum, k ascending;
  // `in` holds width + size - 1 elements (the padded row).
  template <typename R>
  static void AccumulateRow(const Image<K, 1> &kernel, size_t size, const R *in,
                            R *out, size_t width, K kernel_sum) {
    std::fill(out, out + width, R(0));
    for (size_t k = 0; k < size; ++k) {
      const K tap = kernel.At(0, k, 0);
      const R *shifted = in + k;
      for (size_t x = 0; x < width; ++x) out[x] += shifted[x] * tap;
    }
    for (size_t x = 0; x < width; ++x) out[x] = kernel_sum != K(0) ? out[x] / kernel_sum : R(0);
  }

  // Templated on the input pixel type: in the separable filter the second pass
  // reads the first pass's (wider) result type.
  template <typename TIn>
  static Image<decltype(std::declval<TIn>() * std::declval<K>()), C>
  ApplyHorizontal(const Image<K, 1> &kernel, const Image<TIn, C> &image) {
    using ResultType = decltype(std::declval<TIn>() * std::declval<K>());
    Image<ResultType, C> result(image.Width(), image.Height());
    const size_t kernel_size = kernel.Width();
    const size_t kernel_center = kernel_size / 2;

    assert(kernel_size <= image.Width() &&
           "Kernel width must be smaller than or equal to image width");

    for (size_t y = 0; y < image.Height(); ++y) {
      for (size_t x = 0; x < image.Width(); ++x) {
        for (size_t c = 0; c < image.Channels(); ++c) {
          ResultType sum = ResultType(0);
          K kernel_sum = K(0);

          for (size_t k = 0; k < kernel_size; ++k) {
            int image_x = static_cast<int>(x) + static_cast<int>(k) - static_cast<int>(kernel_center);

            int clamped_x = image_x;
            if (clamped_x < 0) clamped_x = -clamped_x;
            if (clamped_x >= image.Width()) clamped_x = 2 * image.Width() - clamped_x - 1;

            K kernel_val = kernel.At(0, k, 0);
            sum += static_cast<ResultType>(image.At(y, clamped_x, c)) * kernel_val;
            kernel_sum += kernel_val;
          }

          if (kernel_sum != K(0)) {
            result.Set(y, x, c, sum / kernel_sum);
          } else {
            result.Set(y, x, c, ResultType(0));
          }
        }
      }
    }

    return result;
  }

  // Templated on the input pixel type: in the separable filter the second pass
  // reads the first pass's (wider) result type.
  template <typename TIn>
  static Image<decltype(std::declval<TIn>() * std::declval<K>()), C>
  ApplyVertical(const Image<K, 1> &kernel, const Image<TIn, C> &image) {
    using ResultType = decltype(std::declval<TIn>() * std::declval<K>());
    Image<ResultType, C> result(image.Width(), image.Height());
    const size_t kernel_size = kernel.Height();
    const size_t kernel_center = kernel_size / 2;

    assert(kernel_size <= image.Height() &&
           "Kernel height must be smaller than or equal to image height");

    for (size_t y = 0; y < image.Height(); ++y) {
      for (size_t x = 0; x < image.Width(); ++x) {
        for (size_t c = 0; c < image.Channels(); ++c) {
          ResultType sum = ResultType(0);
          K kernel_sum = K(0);

          for (size_t k = 0; k < kernel_size; ++k) {
            int image_y = static_cast<int>(y) + static_cast<int>(k) - static_cast<int>(kernel_center);

            int clamped_y = image_y;
            if (clamped_y < 0) clamped_y = -clamped_y;
            if (clamped_y >= image.Height()) clamped_y = 2 * image.Height() - clamped_y - 1;

            K kernel_val = kernel.At(k, 0, 0);
            sum += static_cast<ResultType>(image.At(clamped_y, x, c)) * kernel_val;
            kernel_sum += kernel_val;
          }

          if (kernel_sum != K(0)) {
            result.Set(y, x, c, sum / kernel_sum);
          } else {
            result.Set(y, x, c, ResultType(0));
          }
        }
      }
    }

    return result;
  }
};

} // namespace voyahslam::images

#endif // VOYAHSLAM_IMAGES_FILTER_H
