// Every Hamming kernel equals a plain bit count (DESIGN "Descriptor distance"):
// they differ in speed only, so a matcher's result cannot depend on the CPU.

#include <gtest/gtest.h>

#include <voyahslam/features/hamming_distance.h>
#include <voyahslam/features/orb_feature_extractor.h>

#include <array>
#include <cstdint>
#include <random>
#include <vector>

using namespace voyahslam::features;

namespace {

uint32_t ReferenceDistance(const uint8_t *a, const uint8_t *b) {
  uint32_t distance = 0;
  for (int i = 0; i < hamming::kDescriptorBytes; ++i) {
    for (int bit = 0; bit < 8; ++bit) distance += ((a[i] ^ b[i]) >> bit) & 1u;
  }
  return distance;
}

// Random pairs plus the edge cases (equal, complementary, one bit per word end),
// at an odd offset into the buffer so the kernels also read unaligned words.
std::vector<std::array<uint8_t, 2 * hamming::kDescriptorBytes + 1>> Pairs() {
  std::mt19937 rng(3);
  std::uniform_int_distribution<int> byte(0, 255);
  std::vector<std::array<uint8_t, 2 * hamming::kDescriptorBytes + 1>> pairs(2000);
  for (auto &pair : pairs)
    for (auto &value : pair) value = static_cast<uint8_t>(byte(rng));
  pairs[0].fill(0);
  pairs[1].fill(0);
  for (int i = 0; i < hamming::kDescriptorBytes; ++i) pairs[1][1 + hamming::kDescriptorBytes + i] = 0xff;
  pairs[2].fill(0);
  for (int word = 0; word < 4; ++word) {
    pairs[2][1 + 8 * word] = 0x01;
    pairs[2][1 + 8 * word + 7] = 0x80;
  }
  return pairs;
}

}  // namespace

TEST(HammingDistance, EveryKernelEqualsABitCount) {
  for (const auto &pair : Pairs()) {
    const uint8_t *a = pair.data() + 1;
    const uint8_t *b = a + hamming::kDescriptorBytes;
    const uint32_t expected = ReferenceDistance(a, b);
    ASSERT_EQ(hamming::DistanceSwar(a, b), expected);
    ASSERT_EQ(hamming::Distance(a, b), expected);
#if defined(VOYAHSLAM_HAMMING_POPCNT_DISPATCH)
    if (hamming::kCpuHasPopcnt) ASSERT_EQ(hamming::DistancePopcnt(a, b), expected);
#endif
  }
  const auto pairs = Pairs();
  EXPECT_EQ(ReferenceDistance(pairs[0].data() + 1, pairs[0].data() + 33), 0u);
  EXPECT_EQ(ReferenceDistance(pairs[1].data() + 1, pairs[1].data() + 33), 256u);
  EXPECT_EQ(ReferenceDistance(pairs[2].data() + 1, pairs[2].data() + 33), 8u);
}

// The extractor's Distance keeps its uint8_t contract: 256 differing bits wrap to 0.
TEST(HammingDistance, OrbDistanceOnDescriptors) {
  OrbFeatureExtractor::TDescriptor zero = OrbFeatureExtractor::TDescriptor::Zero();
  OrbFeatureExtractor::TDescriptor ones = OrbFeatureExtractor::TDescriptor::Constant(0xff);
  OrbFeatureExtractor::TDescriptor some = zero;
  some(0) = 0x0f;
  some(31) = 0x81;
  EXPECT_EQ(OrbFeatureExtractor::Distance(zero, some), 6);
  EXPECT_EQ(OrbFeatureExtractor::Distance(some, some), 0);
  EXPECT_EQ(OrbFeatureExtractor::Distance(zero, ones), 0);  // 256 in uint8_t
}
