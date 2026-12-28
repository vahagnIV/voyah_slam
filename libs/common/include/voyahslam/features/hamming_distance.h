#ifndef VOYAHSLAM_FEATURES_HAMMING_DISTANCE_H
#define VOYAHSLAM_FEATURES_HAMMING_DISTANCE_H

#include <cstdint>
#include <cstring>

namespace voyahslam::features::hamming {

// Hamming distance of two 32-byte (256-bit) descriptors, the ORB descriptor
// distance. Every kernel returns the same integer; they differ in speed only
// (DESIGN "Descriptor distance"). On one corridor1 stereo frame (all 1500 x
// 1500 pairs, as MatchStereo does): libgcc's per-byte popcount 123 ms, Swar
// 7.8 ms, the popcnt instruction 2.5 ms.
inline constexpr int kDescriptorBytes = 32;

inline uint64_t LoadWord(const uint8_t *bytes) {
  uint64_t word;
  std::memcpy(&word, bytes, sizeof(word));  // unaligned-safe; one load
  return word;
}

// Population count by 64-bit bit arithmetic: no instruction beyond baseline
// x86-64 or any other 64-bit target.
inline uint32_t PopCountSwar(uint64_t x) {
  x = x - ((x >> 1) & 0x5555555555555555ull);
  x = (x & 0x3333333333333333ull) + ((x >> 2) & 0x3333333333333333ull);
  x = (x + (x >> 4)) & 0x0f0f0f0f0f0f0f0full;
  return static_cast<uint32_t>((x * 0x0101010101010101ull) >> 56);
}

inline uint32_t DistanceSwar(const uint8_t *a, const uint8_t *b) {
  uint32_t distance = 0;
  for (int offset = 0; offset < kDescriptorBytes; offset += 8) {
    distance += PopCountSwar(LoadWord(a + offset) ^ LoadWord(b + offset));
  }
  return distance;
}

#if (defined(__x86_64__) || defined(__i386__)) && (defined(__GNUC__) || defined(__clang__)) && \
    !defined(__POPCNT__)
#define VOYAHSLAM_HAMMING_POPCNT_DISPATCH 1

// The popcnt instruction, compiled for it whatever the build's target; call it
// only when kCpuHasPopcnt. A target-specific function is not inlined into a
// generic caller, so Distance calls it (still ~3x faster than Swar inlined).
__attribute__((target("popcnt"))) inline uint32_t DistancePopcnt(const uint8_t *a, const uint8_t *b) {
  uint32_t distance = 0;
  for (int offset = 0; offset < kDescriptorBytes; offset += 8) {
    distance += static_cast<uint32_t>(__builtin_popcountll(LoadWord(a + offset) ^ LoadWord(b + offset)));
  }
  return distance;
}

// Whether this CPU has popcnt, read once during static initialization. A call
// made before that (another static initializer) reads false and takes Swar: the
// same result, only slower.
inline const bool kCpuHasPopcnt = [] {
  __builtin_cpu_init();
  return __builtin_cpu_supports("popcnt") != 0;
}();
#endif

inline uint32_t Distance(const uint8_t *a, const uint8_t *b) {
#if defined(VOYAHSLAM_HAMMING_POPCNT_DISPATCH)
  return kCpuHasPopcnt ? DistancePopcnt(a, b) : DistanceSwar(a, b);
#elif defined(__POPCNT__) || defined(__aarch64__) || defined(_M_ARM64)
  // The target always has a popcount instruction (arm64: NEON cnt).
  uint32_t distance = 0;
  for (int offset = 0; offset < kDescriptorBytes; offset += 8) {
    distance += static_cast<uint32_t>(__builtin_popcountll(LoadWord(a + offset) ^ LoadWord(b + offset)));
  }
  return distance;
#else
  return DistanceSwar(a, b);
#endif
}

}  // namespace voyahslam::features::hamming

#endif  // VOYAHSLAM_FEATURES_HAMMING_DISTANCE_H
