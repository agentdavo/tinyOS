// SPDX-License-Identifier: MIT OR Apache-2.0
// GEAR and HOB edit separate programs and share spindle/table diagnostics.
// Writing SKIVE.NGC or the simulation-only HOB.NGC never starts motion.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kernel::ui::gear_page {

constexpr size_t kFields = 18;

void action(const char* verb) noexcept;            // the part behind "gear:"

// What a "gear:<name>" bind stands for, -1 if there is none.
constexpr int kHobBase = 22 + static_cast<int>(kFields) * 2;
constexpr int kBinds = kHobBase + 11 + 2 * 8;
int     bind_index(const char* name) noexcept;
void    text(int bind, char* out, size_t size) noexcept;
int32_t value(int bind) noexcept;                  // for active_if

} // namespace kernel::ui::gear_page
