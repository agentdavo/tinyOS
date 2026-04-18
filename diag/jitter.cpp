// SPDX-License-Identifier: MIT OR Apache-2.0
#include "jitter.hpp"
#include "util.hpp"

namespace diag {

namespace rt {
// Default periods (ns). Aligned with ClearPath-EC minimum cycle (250 µs) and
// motion::Kernel::DEFAULT_PERIOD_US. Master::run_loop() / set_period_us()
// updates ecat_a/ecat_b dynamically when a different cycle (e.g. 500 µs / 0.5 ms)
// is configured.
JitterTracker motion{  250'000};   // 250 µs (servo)
JitterTracker ecat_a{  250'000};   // 250 µs
JitterTracker ecat_b{  250'000};   // 250 µs
} // namespace rt

void JitterTracker::sample(uint64_t now_ns) noexcept {
    // exchange current → new, read the previous start in one shot.
    uint64_t prev = last_start_ns_.exchange(now_ns, std::memory_order_acq_rel);
    if (prev == 0) {
        // First sample — only the start time is recorded; no interval yet.
        return;
    }
    if (now_ns < prev) {
        // Clock skew / wraparound — ignore this sample.
        return;
    }
    const uint64_t interval = now_ns - prev;
    last_interval_ns_.store(interval, std::memory_order_relaxed);
    count_.fetch_add(1, std::memory_order_relaxed);

    // Update max_interval (single-producer per tracker, but use CAS for robustness
    // in case of future multi-producer use).
    uint64_t mi = max_interval_ns_.load(std::memory_order_relaxed);
    while (interval > mi &&
           !max_interval_ns_.compare_exchange_weak(mi, interval,
                                                   std::memory_order_relaxed)) {
        // retry with refreshed mi
    }

    // min_interval
    uint64_t mn = min_interval_ns_.load(std::memory_order_relaxed);
    while (interval < mn &&
           !min_interval_ns_.compare_exchange_weak(mn, interval,
                                                   std::memory_order_relaxed)) {
    }

    // Jitter = |interval - period_ns|.
    const uint64_t period_ns = period_ns_.load(std::memory_order_relaxed);
    uint64_t jitter;
    if (interval >= period_ns) jitter = interval - period_ns;
    else                       jitter = period_ns - interval;
    uint64_t mj = max_jitter_ns_.load(std::memory_order_relaxed);
    while (jitter > mj &&
           !max_jitter_ns_.compare_exchange_weak(mj, jitter,
                                                 std::memory_order_relaxed)) {
    }

    // Hard overrun: interval ≥ 2 × period → we slipped a whole cycle.
    // Compare as interval/2 ≥ period to avoid overflowing period_ns * 2.
    if (interval / 2 >= period_ns) {
        overruns_.fetch_add(1, std::memory_order_relaxed);
    }
}

void JitterTracker::reset() noexcept {
    last_start_ns_.store(0, std::memory_order_relaxed);
    count_.store(0, std::memory_order_relaxed);
    last_interval_ns_.store(0, std::memory_order_relaxed);
    max_interval_ns_.store(0, std::memory_order_relaxed);
    min_interval_ns_.store(UINT64_MAX, std::memory_order_relaxed);
    max_jitter_ns_.store(0, std::memory_order_relaxed);
    overruns_.store(0, std::memory_order_relaxed);
}

void JitterTracker::dump(kernel::hal::UARTDriverOps* uart,
                         const char* label) const noexcept {
    if (!uart) return;
    uint64_t cnt   = count_.load(std::memory_order_relaxed);
    uint64_t last  = last_interval_ns_.load(std::memory_order_relaxed);
    uint64_t maxi  = max_interval_ns_.load(std::memory_order_relaxed);
    uint64_t mini  = min_interval_ns_.load(std::memory_order_relaxed);
    uint64_t maxj  = max_jitter_ns_.load(std::memory_order_relaxed);
    uint64_t over  = overruns_.load(std::memory_order_relaxed);
    if (mini == UINT64_MAX) mini = 0; // no samples yet

    char buf[160];
    const uint64_t period_ns = period_ns_.load(std::memory_order_relaxed);
    kernel::util::k_snprintf(buf, sizeof(buf),
        "  %s  period=%lluns  n=%llu  last=%lluns  min=%lluns  max=%lluns  "
        "maxJitter=%lluns  overruns=%llu\n",
        label ? label : "?",
        (unsigned long long)period_ns,
        (unsigned long long)cnt,
        (unsigned long long)last,
        (unsigned long long)mini,
        (unsigned long long)maxi,
        (unsigned long long)maxj,
        (unsigned long long)over);
    uart->puts(buf);
}

} // namespace diag
