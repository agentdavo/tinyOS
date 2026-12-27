// SPDX-License-Identifier: MIT OR Apache-2.0
// One channel of an absolute encoder terminal (Beckhoff EL5042, BiSS-C). The master
// fills it from every frame, motion reads it: machine_topology role=encoder.

#ifndef ETHERCAT_ENCODER_INPUT_HPP
#define ETHERCAT_ENCODER_INPUT_HPP

#include <atomic>
#include <cstdint>

namespace ethercat {

// A position and the number of the frame that brought it. The master and motion may
// run on different cores: two positions only belong together if the numbers agree, and
// at 100 rpm one frame is 0.15 degrees.
struct FramedPosition {
    uint32_t frame = 0;         // 0 while it is being written
    int64_t  value = 0;

    void put(int64_t v, uint32_t number) noexcept {
        __atomic_store_n(&frame, 0u, __ATOMIC_RELAXED);
        std::atomic_thread_fence(std::memory_order_release);
        __atomic_store_n(&value, v, __ATOMIC_RELAXED);
        __atomic_store_n(&frame, number, __ATOMIC_RELEASE);
    }
    // The number of the frame, 0 if it was just being written.
    uint32_t get(int64_t& v) const noexcept {
        const uint32_t before = __atomic_load_n(&frame, __ATOMIC_ACQUIRE);
        v = __atomic_load_n(&value, __ATOMIC_RELAXED);
        std::atomic_thread_fence(std::memory_order_acquire);
        return __atomic_load_n(&frame, __ATOMIC_RELAXED) == before ? before : 0u;
    }
};

struct EncoderInput {
    FramedPosition position;    // as the encoder sent it
    uint8_t count = 0xFF;       // the terminal's own 2-bit counter, last frame

    // The status word in front of the 64-bit position (0x6000:01 to :10). A reading
    // that is not good leaves the old one, with its old number.
    void take(uint16_t status, uint64_t raw, uint32_t frame) noexcept {
        const uint8_t now = static_cast<uint8_t>(status >> 14);
        const bool good = (status & 0x0004u) != 0 && (status & 0x2002u) == 0;   // ready, no error, not stale
        const bool fresh = now != count;
        count = now;
        if (good && fresh) position.put(static_cast<int64_t>(raw), frame);
    }
};

} // namespace ethercat

#endif
