// SPDX-License-Identifier: MIT OR Apache-2.0
// Browser platform: miniOS compiled to WebAssembly, with the hardware emulated.
//
// There is one thread and no interrupts. Time is simulated: `advance()` moves
// the clock by one 250 us cycle and runs every service that is due in it, so a
// program takes the same path whatever the speed of the computer. Code that
// waits or yields runs more cycles until its time has come.
#pragma once

#include "hal.hpp"
#include "hal/shared/soft_dma.hpp"

#include <cstddef>
#include <cstdint>

namespace hal::wasm {

constexpr uint64_t TICK_NS = 250'000;

// One cycle of every service, defined in sim.cpp.
void run_services(uint64_t tick) noexcept;
void advance() noexcept;
uint64_t now_ns() noexcept;

[[noreturn]] void fail(const char* why) noexcept;

// A frame sent by the master passes through every drive in turn and comes back,
// as on a real EtherCAT segment.
bool pass_through_drives(uint8_t* frame, size_t len) noexcept;

// One finger on the touchscreen, in framebuffer pixels.
void touch(int32_t x, int32_t y, bool down) noexcept;
bool touch_waiting() noexcept;

// Rectangle of the framebuffer drawn since the last call; false if none.
struct Rect { uint32_t x, y, w, h; };
bool take_damage(Rect& out) noexcept;

kernel::hal::Platform& platform() noexcept;

} // namespace hal::wasm
