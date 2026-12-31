// SPDX-License-Identifier: MIT OR Apache-2.0
// Lock-free latency histogram for production telemetry.
//
// Buckets use inclusive microsecond upper edges. Separate sub-250 us
// observations from the 250 us boundary. Each counter is atomic and
// updated with relaxed ordering (cross-core loss is acceptable for a
// diagnostic counter; we never gate control flow on these numbers).

#ifndef DIAG_HISTOGRAM_HPP
#define DIAG_HISTOGRAM_HPP

#include "hal.hpp"

#include <array>
#include <atomic>
#include <cstdint>

namespace diag {

constexpr size_t HIST_BUCKETS = 24;

class LatencyHistogram {
public:
    LatencyHistogram() noexcept = default;

    // Record one observation, in microseconds.
    void record(uint64_t us) noexcept;

    // Dump a compact table to the given UART. `label` is the name printed in
    // the header (e.g. "ec0:cycle"). Safe to call concurrently with record().
    void dump(kernel::hal::UARTDriverOps* uart, const char* label) const;

    // Reset all counters to zero (for "ec_hist clear" or test harnesses).
    void reset() noexcept;

    // Conservative percentile estimate: returns the upper edge of the
    // bucket containing the p-th sample (p in [0, 100]). The true value
    // is somewhere inside that bucket. Returns 0 when no samples recorded.
    uint64_t percentile(uint8_t p) const noexcept;

    static const uint64_t* bucket_edges_us() noexcept;

private:
    // Cache-line isolate the hot summary counters so min/max CAS loops don't
    // bounce the same line that the bucket counters touch (64-byte L1 cache line).
    alignas(64) std::array<std::atomic<uint64_t>, HIST_BUCKETS> counts_{};
    alignas(64) std::atomic<uint64_t> count_{0};
    std::atomic<uint64_t> sum_us_{0};
    alignas(64) std::atomic<uint64_t> min_us_{UINT64_MAX};
    std::atomic<uint64_t> max_us_{0};
};

} // namespace diag

#endif
