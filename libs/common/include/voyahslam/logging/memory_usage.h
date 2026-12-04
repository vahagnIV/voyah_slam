#ifndef VOYAHSLAM_LOGGING_MEMORY_USAGE_H
#define VOYAHSLAM_LOGGING_MEMORY_USAGE_H

#include <cstdint>
#include <optional>
#include <string>

namespace voyahslam {

// Memory of the whole process at one moment, for log marks (Phase 3, D-07). A figure is
// nullopt where the platform cannot tell.
struct MemoryUsage {
    // Resident set size (/proc/self/statm); nullopt where unreadable. There is no heap
    // figure: glibc's mallinfo2 locks every malloc arena, which would stall the Tracker's
    // allocations from the Mapper and GlobalBA threads.
    std::optional<uint64_t> rss_bytes;
    // Peak resident set size (/proc/self/status VmHWM); nullopt where unreadable.
    std::optional<uint64_t> peak_rss_bytes;
};

// Reads the figures now. Does not sweep the allocator (no mallinfo): it parses two small /proc files, so it
// is cheap enough for a few marks per correction or global BA run (not for a per-frame
// call) and does not stall other threads. Any thread.
[[nodiscard]] MemoryUsage CurrentMemoryUsage();

// 'RSS 456.7 MB, peak 789.0 MB' (decimal MB), 'n/a' for an unknown figure.
// No trailing newline.
[[nodiscard]] std::string ToString(const MemoryUsage& usage);

}  // namespace voyahslam

#endif  // VOYAHSLAM_LOGGING_MEMORY_USAGE_H
