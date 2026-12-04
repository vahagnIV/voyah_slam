#include <voyahslam/logging/memory_usage.h>

#include <spdlog/fmt/fmt.h>

#include <fstream>
#include <string>

#if defined(__unix__)
#include <unistd.h>
#endif

namespace voyahslam {
namespace {

// The resident set in bytes from /proc/self/statm ("size resident shared ..." in pages): one
// short line, read without sweeping the allocator (unlike glibc's mallinfo2, which locks every
// malloc arena and walks its free lists, stalling the other threads' allocations).
std::optional<uint64_t> ReadResidentBytes() {
#if defined(__unix__)
    std::ifstream statm("/proc/self/statm");
    uint64_t size_pages = 0;
    uint64_t resident_pages = 0;
    if (!(statm >> size_pages >> resident_pages)) {
        return std::nullopt;
    }
    const long page_bytes = sysconf(_SC_PAGESIZE);
    if (page_bytes <= 0) {
        return std::nullopt;
    }
    return resident_pages * static_cast<uint64_t>(page_bytes);
#else
    return std::nullopt;
#endif
}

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
    usage.rss_bytes = ReadResidentBytes();
    usage.peak_rss_bytes = ReadStatusKb("VmHWM");
    return usage;
}

std::string ToString(const MemoryUsage& usage) {
    return fmt::format("RSS {}, peak {}", Megabytes(usage.rss_bytes), Megabytes(usage.peak_rss_bytes));
}

}  // namespace voyahslam
