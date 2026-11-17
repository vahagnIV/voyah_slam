#ifndef VOYAHSLAM_LOGGING_MEMORY_USAGE_H
#define VOYAHSLAM_LOGGING_MEMORY_USAGE_H

#include <cstdint>
#include <optional>
#include <string>

namespace voyahslam {

// Memory of the whole process at one moment, for log marks (Phase 3, D-07). A figure is
// nullopt where the platform cannot tell.
struct MemoryUsage {
    // Live heap: glibc mallinfo2 uordblks (small blocks) + hblkhd (mmap'd blocks).
    // nullopt without glibc.
    std::optional<uint64_t> heap_in_use_bytes;
    // Resident set size (/proc/self/status VmRSS); nullopt where unreadable.
    std::optional<uint64_t> rss_bytes;
    // Peak resident set size (/proc/self/status VmHWM); nullopt where unreadable.
    std::optional<uint64_t> peak_rss_bytes;
};

// Reads the figures now. Cheap enough for a few marks per correction or global BA run
// (it parses a small /proc file), not for a per-frame call. Any thread.
[[nodiscard]] MemoryUsage CurrentMemoryUsage();

// 'heap 123.4 MB, RSS 456.7 MB, peak 789.0 MB' (decimal MB), 'n/a' for an unknown figure.
// No trailing newline.
[[nodiscard]] std::string ToString(const MemoryUsage& usage);

}  // namespace voyahslam

#endif  // VOYAHSLAM_LOGGING_MEMORY_USAGE_H
