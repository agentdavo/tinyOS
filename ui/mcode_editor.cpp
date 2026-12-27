// SPDX-License-Identifier: MIT OR Apache-2.0
#include "mcode_editor.hpp"

#include "operator_api.hpp"

#include "../automation/macro_runtime.hpp"
#include "../cnc/interpreter.hpp"
#include "../cnc/mdi.hpp"
#include "../machine/machine_registry.hpp"
#include "../machine/mcodes.hpp"
#include "../miniOS.hpp"
#include "../util.hpp"

#include <cstring>

namespace kernel::ui::mcode_editor {

namespace {

namespace mcodes = machine::mcodes;
using kernel::util::k_snprintf;
using mcodes::Does;

enum Bind : int { Number = 0, DoesWhat, Target, WaitFor, WaitValue, Time, When, Message, Row0 };
constexpr const char* kNames[] = {"number", "does", "target", "wait", "wait_value", "time", "when", "message"};

struct State {
    mcodes::Def draft{};
    uint16_t editing = 0;          // the code being changed, 0 for a new one
    size_t   page = 0;
    bool     begun = false;
    bool     testing = false;      // the message is MDI's, which runs the code
    char     message[64]{};
};
State g_state;                     // guarded by g_lock
kernel::core::Spinlock g_lock;

void say(const char* text) noexcept {
    kernel::util::safe_strcpy(g_state.message, text, sizeof(g_state.message));
    g_state.testing = false;
}

// The list: the machine's own codes, then the macros that have a number.
const macros::MacroDef* macro_row(size_t row) noexcept {
    const size_t own = mcodes::g_service.count();
    if (row < own) return nullptr;
    size_t at = own;
    for (size_t i = 0; i < macros::g_runtime.count(); ++i) {
        const auto* m = macros::g_runtime.macro(i);
        if (m && m->mcode != 0 && !mcodes::built_in(m->mcode) && at++ == row) return m;
    }
    return nullptr;
}

size_t row_count() noexcept {
    size_t n = mcodes::g_service.count();
    while (macro_row(n)) ++n;
    return n;
}

// The names a field can have. False behind the last one.
bool target_at(size_t idx, char* out, size_t size) noexcept {
    if (g_state.draft.does == Does::Macro) {
        const auto* m = macros::g_runtime.macro(idx);
        if (m) kernel::util::safe_strcpy(out, m->id, size);
        return m != nullptr;
    }
    if (g_state.draft.does == Does::Nothing) return false;
    for (size_t i = 0; i < machine::g_registry.signal_binding_count(); ++i) {
        const auto* b = machine::g_registry.signal_binding(i);
        if (!b || !mcodes::is_output(b->name) || idx-- != 0) continue;
        kernel::util::safe_strcpy(out, b->name, size);
        return true;
    }
    return false;
}

bool is_input(const char* name) noexcept {
    using Source = machine::Registry::SignalSource;
    for (size_t i = 0; i < machine::g_registry.signal_binding_count(); ++i) {
        const auto* b = machine::g_registry.signal_binding(i);
        if (b && strcmp(b->name, name) == 0) return b->source == Source::EcDi || b->source == Source::EcTxBit;
    }
    return false;
}

bool wait_at(size_t idx, char* out, size_t size) noexcept {
    if (idx-- == 0) { out[0] = '\0'; return true; }
    for (const bool inputs : {true, false}) {               // what is wired first
        for (size_t i = 0; i < machine::g_registry.count(); ++i) {
            const auto* e = machine::g_registry.entry(i);
            if (!e || !e->used || e->type != machine::SymbolType::Bool || is_input(e->name) != inputs || idx-- != 0) continue;
            kernel::util::safe_strcpy(out, e->name, size);
            return true;
        }
    }
    return false;
}

using At = bool (*)(size_t, char*, size_t) noexcept;

void step(At at, char* name, size_t size, int by) noexcept {
    char found[32];
    size_t count = 0, now = 0;
    bool known = false;
    for (; at(count, found, sizeof(found)); ++count) if (!known && strcmp(found, name) == 0) { now = count; known = true; }
    if (count == 0) { name[0] = '\0'; return; }
    const size_t next = !known ? 0 : by > 0 ? (now + 1) % count : (now + count - 1) % count;
    (void)at(next, name, size);
}

void begin_new() noexcept {
    g_state.draft = mcodes::Def{};
    g_state.editing = 0;
    mcodes::Def taken{};
    uint16_t n = 20;
    while (n < mcodes::MAX_NUMBER && (mcodes::reserved(n) || mcodes::g_service.find(n, taken) || macros::g_runtime.has_mcode(n))) ++n;
    g_state.draft.number = n;
    step(target_at, g_state.draft.target, sizeof(g_state.draft.target), 1);
}

void begin() noexcept {
    if (g_state.begun) return;
    g_state.begun = true;
    begin_new();
    say("Pick a code in the list, or set up a new one and SAVE");
}

bool program_running() noexcept {
    for (size_t c = 0; c < cnc::programs::MAX_CHANNELS; ++c) if (cnc::interp::g_runtime.executing(c)) return true;
    return false;
}

void save_file(const char* did, uint16_t number) noexcept {
    bool on_card = false;
    const bool ok = mcodes::g_service.save(on_card);
    char msg[64];
    k_snprintf(msg, sizeof(msg), "M%u %s%s", static_cast<unsigned>(number), did,
               ok && on_card ? " and saved on the card" : ": NOT ON THE CARD, lasts until power-off");
    say(msg);
}

void select(size_t row) noexcept {
    mcodes::Def def{};
    if (mcodes::g_service.at(row, def)) {
        g_state.draft = def;
        g_state.editing = def.number;
        say("");
    } else if (macro_row(row)) {
        say("This number belongs to a macro (embedded_macros.tsv)");
    }
}

} // namespace

void action(const char* verb) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    begin();
    auto& d = g_state.draft;
    if (strncmp(verb, "select:", 7) == 0) {
        select(g_state.page * kRows + static_cast<size_t>(verb[7] - '0'));
    } else if (strcmp(verb, "page:next") == 0) {
        if ((g_state.page + 1) * kRows < row_count()) ++g_state.page;
    } else if (strcmp(verb, "page:prev") == 0) {
        if (g_state.page > 0) --g_state.page;
    } else if (strncmp(verb, "number:", 7) == 0) {
        size_t at = 7;
        const int n = static_cast<int>(d.number) + static_cast<int>(kernel::util::parse_double_at(verb, at));
        d.number = static_cast<uint16_t>(n < 12 ? 12 : n > mcodes::MAX_NUMBER ? mcodes::MAX_NUMBER : n);
    } else if (strncmp(verb, "does:", 5) == 0 && verb[5] >= '0' && verb[5] <= '3') {
        const Does was = d.does;
        d.does = static_cast<Does>(verb[5] - '0');
        const bool output = d.does == Does::On || d.does == Does::Off;
        if (!output || (was != Does::On && was != Does::Off)) {
            d.target[0] = '\0';
            step(target_at, d.target, sizeof(d.target), 1);
        }
        if (d.does == Does::Macro) d.wait[0] = '\0';
    } else if (strcmp(verb, "target:next") == 0 || strcmp(verb, "target:prev") == 0) {
        step(target_at, d.target, sizeof(d.target), verb[7] == 'n' ? 1 : -1);
    } else if (strcmp(verb, "wait:next") == 0 || strcmp(verb, "wait:prev") == 0) {
        if (d.does == Does::Macro) say("A macro does its own waiting");
        else step(wait_at, d.wait, sizeof(d.wait), verb[5] == 'n' ? 1 : -1);
    } else if (strcmp(verb, "wait_value:1") == 0 || strcmp(verb, "wait_value:0") == 0) {
        d.wait_value = verb[11] == '1';
    } else if (strcmp(verb, "time:up") == 0) {
        d.timeout_ms = d.timeout_ms + 1000 > mcodes::MAX_WAIT_MS ? mcodes::MAX_WAIT_MS : d.timeout_ms + 1000;
    } else if (strcmp(verb, "time:down") == 0) {
        d.timeout_ms = d.timeout_ms <= 2000 ? 1000 : d.timeout_ms - 1000;
    } else if (strcmp(verb, "when:0") == 0 || strcmp(verb, "when:1") == 0) {
        d.after = verb[5] == '1';
    } else if (strcmp(verb, "new") == 0) {
        begin_new();
        say("A new code: nothing is changed before SAVE");
    } else if (strcmp(verb, "save") == 0) {
        if (program_running()) { say("Stop the program first"); return; }
        if (const char* why = mcodes::g_service.put(d, g_state.editing)) {
            char msg[64];
            k_snprintf(msg, sizeof(msg), "Not saved: %s", why);
            say(msg);
            return;
        }
        g_state.editing = d.number;
        save_file("changed", d.number);
    } else if (strcmp(verb, "delete") == 0) {
        if (program_running()) { say("Stop the program first"); return; }
        const uint16_t number = g_state.editing;
        if (number == 0 || !mcodes::g_service.remove(number)) { say("Pick a code in the list first"); return; }
        begin_new();
        if (g_state.page * kRows >= row_count() && g_state.page > 0) --g_state.page;
        save_file("deleted", number);
    } else if (strcmp(verb, "test") == 0) {
        // Through MDI, so that everything that stops a program stops this too.
        if (g_state.editing == 0) { say("SAVE it first, or pick one in the list"); return; }
        if (!operator_api::mode_allows_mdi()) { say("Choose MODE MDI first: a test runs like an MDI line"); return; }
        char line[8];
        k_snprintf(line, sizeof(line), "M%u", static_cast<unsigned>(g_state.editing));
        (void)cnc::mdi::g_service.submit(line);
        g_state.testing = true;
    }
}

int bind_index(const char* name) noexcept {
    for (int i = 0; i < Row0; ++i) if (strcmp(name, kNames[i]) == 0) return i;
    // <row>:name and <row>:selected
    if (name[0] >= '0' && name[0] < static_cast<char>('0' + kRows) && name[1] == ':') {
        const int row = Row0 + (name[0] - '0') * 2;
        if (strcmp(name + 2, "name") == 0) return row;
        if (strcmp(name + 2, "selected") == 0) return row + 1;
    }
    return -1;
}

void text(int bind, char* out, size_t size) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    begin();
    const auto& d = g_state.draft;
    switch (bind) {
        case Number:    k_snprintf(out, size, "M%u%s", static_cast<unsigned>(d.number), g_state.editing == 0 ? " NEW" : ""); return;
        case Target:    k_snprintf(out, size, "%s", d.target[0] ? d.target : "---"); return;
        case WaitFor:   k_snprintf(out, size, "%s", d.wait[0] ? d.wait : "NOTHING"); return;
        case Time:      k_snprintf(out, size, "%u s", static_cast<unsigned>(d.timeout_ms / 1000)); return;
        case Message: {
            if (!g_state.testing) { kernel::util::safe_strcpy(out, g_state.message, size); return; }
            const auto mdi = cnc::mdi::g_service.snapshot();
            k_snprintf(out, size, "Test of %s: %s", mdi.last, mdi.message);
            return;
        }
        default: break;
    }
    if (bind < Row0) { k_snprintf(out, size, "%ld", 0L); return; }
    const size_t row = g_state.page * kRows + static_cast<size_t>(bind - Row0) / 2;
    mcodes::Def def{};
    if (mcodes::g_service.at(row, def)) {
        mcodes::describe(def, out, size);
    } else if (const auto* m = macro_row(row)) {
        k_snprintf(out, size, "M%u  macro: %s", static_cast<unsigned>(m->mcode), m->title);
    } else {
        kernel::util::safe_strcpy(out, "", size);
    }
}

int32_t value(int bind) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    begin();
    const auto& d = g_state.draft;
    if (bind == DoesWhat) return static_cast<int32_t>(d.does);
    if (bind == WaitValue) return d.wait_value ? 1 : 0;
    if (bind == When) return d.after ? 1 : 0;
    if (bind >= Row0 && (bind - Row0) % 2 == 1) {
        mcodes::Def def{};
        const size_t row = g_state.page * kRows + static_cast<size_t>(bind - Row0) / 2;
        return g_state.editing != 0 && mcodes::g_service.at(row, def) && def.number == g_state.editing ? 1 : 0;
    }
    return 0;
}

} // namespace kernel::ui::mcode_editor
