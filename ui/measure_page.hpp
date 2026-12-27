// SPDX-License-Identifier: MIT OR Apache-2.0
// The panel's page PROBE under OFFSETS: the touch probe in the spindle, its
// calibration, the common measuring cycles and what they found. The page writes the
// G65 line and hands it to MDI, so that everything that stops a program stops it too.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kernel::ui::measure_page {

constexpr size_t kFields = 8, kCycles = 13, kResults = 10, kLines = 3;

void action(const char* verb) noexcept;            // the part behind "measure:"

// What a "measure:<name>" bind stands for, -1 if there is none.
constexpr int kBinds = 11 + static_cast<int>(kFields * 2 + kCycles + kResults + kLines);
int     bind_index(const char* name) noexcept;
void    text(int bind, char* out, size_t size) noexcept;
int32_t value(int bind) noexcept;                  // for active_if

} // namespace kernel::ui::measure_page
