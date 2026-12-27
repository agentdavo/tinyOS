// SPDX-License-Identifier: MIT OR Apache-2.0
// The panel's page SPINDLE under SERVICE: what the sensors of the spindle say, the last hour of it
// as four charts, how the springs of the tool clamp do, and hours (machine/spindlehealth.hpp).
#pragma once

#include "fb.hpp"

#include <cstddef>
#include <cstdint>

namespace kernel::ui::spindle_page {

constexpr int kSensors = 6, kCharts = 4;

void action(const char* verb) noexcept;            // the part behind "health:"

// What a "health:<name>" bind stands for, -1 if there is none.
constexpr int kBinds = kSensors * 4 + kCharts + 12;
int     bind_index(const char* name) noexcept;
void    text(int bind, char* out, size_t size) noexcept;
int32_t value(int bind) noexcept;                  // for active_if and the bars

// The charts "health:chart:<n>": bearings, motor, vibration, speed; -1 if the bind is none.
int      chart(int bind) noexcept;
void     draw(Framebuffer& fb, int chart, int32_t x, int32_t y, uint32_t w, uint32_t h) noexcept;
uint32_t changes() noexcept;                       // another number: draw them again

} // namespace kernel::ui::spindle_page
