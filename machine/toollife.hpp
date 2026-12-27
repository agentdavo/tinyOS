// SPDX-License-Identifier: MIT OR Apache-2.0
// How long each tool has cut, and when it is to be changed.
//
// The hours are those of the feed moves of a program while something turns: rapid moves,
// pauses, HOLD, probing and measuring do not count. At its limit a tool raises a warning, and
// nothing stops: in the middle of a cut that would do more harm than the wear.
//
// Hours, limits and the wear expected by then are lines of the tool table (cnc::offsets).
// The wear is taken off the sizes only between cuts: when the tool goes into the spindle,
// and while no program runs.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace machine::toollife {

class Service {
public:
    void tick() noexcept;                              // every ms, on the interpreter's thread
    // The tool goes into the spindle: its size is put right before it cuts.
    void taken(size_t row) noexcept;
    void renew(size_t row) noexcept;                   // a new edge, or another tool
    bool set(size_t row, uint16_t limit_h, int16_t side_um, int16_t length_um) noexcept;
    void keep() noexcept { changed_.store(true, std::memory_order_release); }

    // Kept on the card by itself. save_if_changed() may wait for the card: the panel's thread.
    void load() noexcept;
    void save_if_changed() noexcept;

    static constexpr uint16_t MAX_HOURS = 999;
    static constexpr int16_t  MAX_WEAR_UM = 500;

private:
    std::atomic<bool> changed_{false};
    uint64_t last_us_ = 0, part_us_ = 0;
    uint32_t ms_ = 0, unsaved_s_ = 0;
};

extern Service g_service;

} // namespace machine::toollife
