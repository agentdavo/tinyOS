// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once
#include <cstdint>

namespace ethercat::rotary {

// All participating devices use the same SYNC0 phase modulo the bus cycle.
// Keep the existing 10 us allowance, but use the slowest reported device.
// This is a scheduling check. Only a trace can establish installed skew.
struct Timing {
    uint32_t cycle_ns;
    uint32_t shift_ns = 0;
    bool include(uint32_t minimum, uint32_t calc_copy) noexcept {
        if (!minimum || minimum > cycle_ns || !calc_copy ||
            calc_copy > cycle_ns/2 || cycle_ns - calc_copy <= 10000) return false;
        if (calc_copy + 10000 > shift_ns) shift_ns = calc_copy + 10000;
        return true;
    }
};

template<class Bus>
bool read(Bus& m, uint16_t station, uint16_t index, uint8_t sub,
          uint8_t width, uint32_t& value) noexcept {
    uint8_t data[4]{}, got = 0;
    if (!m.upload_sdo(station, index, sub, data, &got, 250000) || got != width || got > 4) return false;
    value = 0;
    for (uint8_t i = 0; i < got; ++i) value |= static_cast<uint32_t>(data[i]) << (8*i);
    return true;
}

// The decoder consumes exactly two 10-byte Standard inputs in this order.
// A matching product code and a local default PDO layout alone are insufficient.
template<class Bus>
bool standard_pair(Bus& m, uint16_t station) noexcept {
    uint32_t value = 0;
    return read(m, station, 0x1C13, 0, 1, value) && value == 2 &&
           read(m, station, 0x1C13, 1, 2, value) && value == 0x1A00 &&
           read(m, station, 0x1C13, 2, 2, value) && value == 0x1A01;
}

template<class Bus>
bool measure(Bus& m, uint16_t station, bool terminal,
             uint32_t& minimum, uint32_t& calc_copy) noexcept {
    // Beckhoff EL5042: request the minimum for the active channel count,
    // bit lengths and BiSS clock after configuring both channels.
    if (terminal) {
        const uint8_t one[2] = {1, 0};
        if (!m.download_sdo(station, 0x1C33, 8, one, 2)) return false;
    }
    const uint16_t sm = terminal ? 0x1C33 : 0x1C32;
    return read(m, station, sm, 5, 4, minimum) && read(m, station, sm, 6, 4, calc_copy);
}
} // namespace ethercat::rotary
