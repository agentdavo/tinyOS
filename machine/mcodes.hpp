// SPDX-License-Identifier: MIT OR Apache-2.0
// The M-codes of this machine: what M20 or M88 does is decided by whoever built
// it. Each code switches an output or runs a macro, and may wait for an input.
// They come from mcodes.tsv on the SD card, else from devices/embedded_mcodes.tsv,
// and are changed on the panel (ui/mcode_editor.cpp) or with the `mcodes` command.
#pragma once

#include "core.hpp"

#include <cstddef>
#include <cstdint>

namespace machine::mcodes {

enum class Does : uint8_t {
    On = 0,     // switch `target` (an output) on
    Off,        // ... off
    Macro,      // run the macro `target`
    Nothing,    // accept the code; this machine needs nothing done
};

struct Def {
    uint16_t number = 0;
    Does     does = Does::On;
    char     target[32]{};
    char     wait[32]{};          // input to wait for, empty for none
    bool     wait_value = true;
    bool     after = false;       // after the motion on its line, as M5 and M9 are
    uint32_t timeout_ms = 5000;   // then the program stops with an alarm
};

constexpr size_t   MAX_DEFS     = 64;
constexpr uint16_t MAX_NUMBER   = 999;
constexpr uint32_t MAX_WAIT_MS  = 60'000;
constexpr const char* kPath = "mcodes.tsv";

// Codes miniOS itself gives a meaning to, and those that would be dangerous to
// give another one (M98, a subprogram call).
bool reserved(long number) noexcept;
bool built_in(long number) noexcept;

// Wired as an output. A program must not be able to write the door switch or a
// limit switch, which are symbols too.
bool is_output(const char* name) noexcept;

// What is wrong with a definition, or nullptr.
const char* problem(const Def& def) noexcept;

class Service {
public:
    // Replaces everything. A line that makes no sense is left out and logged.
    // Signals and macros must be loaded first.
    bool   load_tsv(const char* buf, size_t len) noexcept;
    // From the card if it has the file, else from the kernel.
    void   load(const char* embedded, size_t len) noexcept;
    size_t count() const noexcept;
    bool   at(size_t idx, Def& out) const noexcept;       // in order of number
    bool   find(long number, Def& out) const noexcept;
    // Puts `def` in place of the code `replaces`, 0 for a new one.
    const char* put(const Def& def, uint16_t replaces) noexcept;
    // The same from the words of a line of the file: "number=70 does=on ...".
    const char* define(const char* words) noexcept;
    bool   remove(uint16_t number) noexcept;
    // Writes the file. `on_card` is false if it only lasts until power-off.
    bool   save(bool& on_card) noexcept;

private:
    mutable kernel::core::Spinlock lock_;
    Def    defs_[MAX_DEFS]{};
    size_t count_ = 0;
};

// "M70  air_blast_cmd on, after motion"
void describe(const Def& def, char* out, size_t size) noexcept;

extern Service g_service;

} // namespace machine::mcodes
