// SPDX-License-Identifier: MIT OR Apache-2.0
// The panel's page 5-AXIS under COMPENSATION: where the axes of the machine really are,
// measured with a ball on the table (machine/kincal.hpp). The page moves nothing itself:
// it writes BALL5X.NGC, which runs like any other program, shows what was found, and
// puts it into the control when the operator says so. The page AXIS CHARTS shows the same
// as pictures: how straight X, Y and Z run and how far the tip is off in the space where
// the ball was, before and after; the page AXIS TILTS what X and Y turn by as they run, how
// much longer Y and Z are than X, and how the table gives way under its weight.
#pragma once

#include "fb.hpp"

#include <cstddef>
#include <cstdint>

namespace kernel::ui::axes_page {

constexpr size_t kFields = 8, kErrors = 11, kMore = 10, kCharts = 7;     // six curves, then the space

void action(const char* verb) noexcept;            // the part behind "axes5:"

// What an "axes5:<name>" bind stands for, -1 if there is none.
constexpr int kBinds = 7 + static_cast<int>(kFields * 2 + kErrors * 3 + kCharts + kMore * 3) + 6;
int     bind_index(const char* name) noexcept;
void    text(int bind, char* out, size_t size) noexcept;
int32_t value(int bind) noexcept;                  // for active_if

// The charts: which one an "axes5:curve:<n>" or "axes5:space" is, -1 if it is none.
int      chart(int bind) noexcept;
void     draw(Framebuffer& fb, int chart, int32_t x, int32_t y, uint32_t w, uint32_t h) noexcept;
uint32_t changes() noexcept;                       // another number: draw them again

} // namespace kernel::ui::axes_page
