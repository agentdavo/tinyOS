// SPDX-License-Identifier: MIT OR Apache-2.0
// The panel's M-CODES page: lists the M-codes of this machine and edits one at
// a time. Buttons call action(), everything shown is asked for by name.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kernel::ui::mcode_editor {

constexpr size_t kRows = 8;            // codes on one page of the list

void action(const char* verb) noexcept;            // the part behind "mcode:"

// What a "mcode:<name>" bind stands for, -1 if there is none.
constexpr int kBinds = 8 + static_cast<int>(kRows) * 2;
int     bind_index(const char* name) noexcept;
void    text(int bind, char* out, size_t size) noexcept;
int32_t value(int bind) noexcept;                  // for active_if

} // namespace kernel::ui::mcode_editor
