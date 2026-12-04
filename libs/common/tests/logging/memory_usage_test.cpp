#include <voyahslam/logging/memory_usage.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

namespace voyahslam {
namespace {

// Linux: every figure is known, and a 64 MiB touched buffer shows in the RSS.
TEST(MemoryUsageTest, ReportsRssOnLinux) {
#if !defined(__linux__)
    GTEST_SKIP() << "RSS figures need Linux /proc";
#else
    constexpr uint64_t kBytes = 64ull << 20;
    const MemoryUsage before = CurrentMemoryUsage();
    ASSERT_TRUE(before.rss_bytes.has_value());
    ASSERT_TRUE(before.peak_rss_bytes.has_value());
    EXPECT_GT(*before.rss_bytes, 0u);
    EXPECT_GE(*before.peak_rss_bytes, *before.rss_bytes);

    std::vector<char> buffer(kBytes, 1);  // allocated and touched
    const MemoryUsage after = CurrentMemoryUsage();
    ASSERT_TRUE(after.rss_bytes.has_value());
    EXPECT_GE(*after.rss_bytes, *before.rss_bytes + (60ull << 20));
    EXPECT_EQ(buffer.back(), 1);

    const std::string text = ToString(after);
    EXPECT_EQ(text.find("heap"), std::string::npos);  // no glibc heap figure (mallinfo2 locks the arenas)
    EXPECT_NE(text.find("RSS"), std::string::npos);
    EXPECT_NE(text.find("peak"), std::string::npos);
    EXPECT_FALSE(text.empty());
    EXPECT_NE(text.back(), '\n');
#endif
}

TEST(MemoryUsageTest, UnknownValuesPrintNotAvailable) {
    const std::string text = ToString(MemoryUsage{});
    EXPECT_EQ(text, "RSS n/a, peak n/a");
}

}  // namespace
}  // namespace voyahslam
