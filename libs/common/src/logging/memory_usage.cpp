#include <voyahslam/logging/memory_usage.h>

#include <spdlog/fmt/fmt.h>

#include <fstream>
#include <string>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

namespace voyahslam {
namespace {

// The value of a "<key>:   <n> kB" line of /proc/self/status in bytes.
std::optional<uint64_t> ReadStatusKb(const std::string& key) {
    std::ifstream status("/proc/self/status");
    if (!status) {
        return std::nullopt;
    }
    const std::string prefix = key + ":";
    std::string line;
    while (std::getline(status, line)) {
        if (line.compare(0, prefix.size(), prefix) != 0) {
            continue;
        }
        try {
            return std::stoull(line.substr(prefix.size())) * 1024ull;
        } catch (const std::exception&) {
            return std::nullopt;
        }
    }
    return std::nullopt;
}

std::string Megabytes(const std::optional<uint64_t>& bytes) {
    return bytes ? fmt::format("{:.1f} MB", static_cast<double>(*bytes) / 1e6) : std::string("n/a");
}

}  // namespace

MemoryUsage CurrentMemoryUsage() {
    MemoryUsage usage;
#if defined(__GLIBC__) && defined(__GLIBC_PREREQ)
#if __GLIBC_PREREQ(2, 33)
    const struct mallinfo2 info = mallinfo2();
    usage.heap_in_use_bytes = static_cast<uint64_t>(info.uordblks) + static_cast<uint64_t>(info.hblkhd);
#endif
#endif
    usage.rss_bytes = ReadStatusKb("VmRSS");
    usage.peak_rss_bytes = ReadStatusKb("VmHWM");
    return usage;
}

std::string ToString(const MemoryUsage& usage) {
    return fmt::format("heap {}, RSS {}, peak {}", Megabytes(usage.heap_in_use_bytes), Megabytes(usage.rss_bytes),
                       Megabytes(usage.peak_rss_bytes));
}

}  // namespace voyahslam
