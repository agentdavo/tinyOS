// SPDX-License-Identifier: MIT OR Apache-2.0
// The panel's page GEAR: the data of the teeth to be skived outside and inside, the
// cutters for them, the program that comes of it, and how well the table follows the spindle, from their encoders. The page moves
// nothing itself: it writes SKIVE.NGC, which runs like any other program.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kernel::ui::gear_page {

constexpr size_t kFields = 18;

void action(const char* verb) noexcept;            // the part behind "gear:"

// What a "gear:<name>" bind stands for, -1 if there is none.
constexpr int kBinds = 20 + static_cast<int>(kFields) * 2;
int     bind_index(const char* name) noexcept;
void    text(int bind, char* out, size_t size) noexcept;
int32_t value(int bind) noexcept;                  // for active_if

} // namespace kernel::ui::gear_page
