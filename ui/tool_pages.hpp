// SPDX-License-Identifier: MIT OR Apache-2.0
// The panel's pages TOOLS, POCKETS, CHANGER and MILL-TURN: the tool table and what can be put
// into the magazine, what is in each pocket and how long it has cut, the automatic tool
// changer, and the machine as a lathe. Buttons
// call action(), everything shown is asked for by name. What moves the machine goes
// through MDI, so that everything that stops a program stops it too.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kernel::ui::tool_pages {

constexpr size_t kRows = 10;           // tools on one page of the list
constexpr size_t kAngles = 16;         // buttons for the positions of the spindle
constexpr size_t kPockets = 30;        // of the magazine on one page

void action(const char* verb) noexcept;            // the part behind "tools:"

// What a "tools:<name>" bind stands for, -1 if there is none.
constexpr int kBinds = 39 + static_cast<int>(kRows + kAngles) * 2 + static_cast<int>(kPockets) * 4;
int     bind_index(const char* name) noexcept;
void    text(int bind, char* out, size_t size) noexcept;
int32_t value(int bind) noexcept;                  // for active_if

} // namespace kernel::ui::tool_pages
