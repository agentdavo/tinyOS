// SPDX-License-Identifier: MIT OR Apache-2.0
#include "mcodes.hpp"

#include "automation/macro_runtime.hpp"
#include "config/tsv.hpp"
#include "fs/vfs.hpp"
#include "miniOS.hpp"
#include "machine_registry.hpp"
#include "util.hpp"

namespace machine::mcodes {

Service g_service;

namespace {

using kernel::util::k_snprintf;
using kernel::util::kstrcmp;

constexpr const char* kDoes[] = {"on", "off", "macro", "nothing"};

void log(const char* text) noexcept {
    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;
    if (uart) uart->puts(text);
}

bool copy(char* dst, size_t size, std::string_view src) noexcept {
    if (src.size() >= size) return false;
    for (size_t i = 0; i < src.size(); ++i) dst[i] = src[i];
    dst[src.size()] = '\0';
    return true;
}

const macros::MacroDef* find_macro(const char* id) noexcept {
    for (size_t i = 0; i < macros::g_runtime.count(); ++i) {
        const auto* m = macros::g_runtime.macro(i);
        if (m && kstrcmp(m->id, id) == 0) return m;
    }
    return nullptr;
}

bool parse(const config::Record& rec, Def& def) noexcept {
    uint32_t v = 0;
    if (!rec.get_u32("number", v) || v > MAX_NUMBER) return false;
    def.number = static_cast<uint16_t>(v);
    bool known = false;
    for (size_t i = 0; i < 4; ++i) {
        if (rec.get("does") != kDoes[i]) continue;
        def.does = static_cast<Does>(i);
        known = true;
    }
    if (!known || !copy(def.target, sizeof(def.target), rec.get("target")) ||
        !copy(def.wait, sizeof(def.wait), rec.get("wait"))) return false;
    if (!rec.get("wait_value").empty()) {
        if (!rec.get_u32("wait_value", v) || v > 1) return false;
        def.wait_value = v == 1;
    }
    if (!rec.get("timeout_ms").empty() && !rec.get_u32("timeout_ms", def.timeout_ms)) return false;
    if (!rec.get("when").empty()) {
        if (rec.get("when") != "before" && rec.get("when") != "after") return false;
        def.after = rec.get("when") == "after";
    }
    return true;
}

void on_record(const config::Record& rec, void* ctx) noexcept {
    if (rec.type != "mcode") return;
    Def def{};
    const char* why = parse(rec, def) ? static_cast<Service*>(ctx)->put(def, 0) : "cannot be read";
    if (!why) return;
    char msg[128];
    k_snprintf(msg, sizeof(msg), "[mcodes] M%u left out: %s\n", static_cast<unsigned>(def.number), why);
    log(msg);
}

} // namespace

bool is_output(const char* name) noexcept {
    for (size_t i = 0; i < Registry::MAX_SIGNAL_BINDINGS; ++i) {
        const auto* b = g_registry.signal_binding(i);
        if (b && b->used && b->writable && b->type == SymbolType::Bool &&
            (b->source == Registry::SignalSource::EcDo || b->source == Registry::SignalSource::EcRxBit) &&
            kstrcmp(b->name, name) == 0) return true;
    }
    return false;
}

bool built_in(long n) noexcept {
    return (n >= 0 && n <= 11) || n == 18 || n == 19 || n == 30 || n == 37 || n == 38 || n == 48 || n == 49 || (n >= 62 && n <= 65) || (n >= 81 && n <= 83) || (n >= 85 && n <= 88) ||
           (n >= 100 && n <= 110) || n == 200;
}

bool reserved(long n) noexcept {
    return built_in(n) || (n >= 96 && n <= 99);
}

const char* problem(const Def& def) noexcept {
    if (def.number > MAX_NUMBER) return "the number must be 12 to 999";
    if (reserved(def.number)) return "this number belongs to miniOS";
    for (size_t i = 0; i < macros::g_runtime.count(); ++i) {
        const auto* m = macros::g_runtime.macro(i);
        if (m && m->mcode == def.number) return "a macro already has this number";
    }
    if ((def.does == Does::On || def.does == Does::Off) && !is_output(def.target)) return "there is no such output";
    if (def.does == Does::Macro && !find_macro(def.target)) return "there is no such macro";
    if (def.does == Does::Macro && def.wait[0]) return "a macro does its own waiting";
    bool v = false;
    if (def.wait[0] && !g_registry.get_bool(def.wait, v)) return "there is no such input";
    if (def.timeout_ms > MAX_WAIT_MS) return "the time limit is 60 seconds";
    return nullptr;
}

bool Service::load_tsv(const char* buf, size_t len) noexcept {
    {
        kernel::core::ScopedLock lock(lock_);
        count_ = 0;
    }
    return buf && len != 0 && config::parse(buf, len, &on_record, this);
}

void Service::load(const char* embedded, size_t len) noexcept {
    static char text[16 * 1024];
    const char* data = nullptr;
    size_t size = 0;
    const char* from = "card";
    if (!kernel::vfs::lookup(kPath, data, size) || !data || size == 0) {
        auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr;
        size = 0;
        if (fs && fs->read(kPath, text, sizeof(text), &size) && size != 0) {
            data = text;
        } else {
            data = embedded;
            size = len;
            from = "kernel";
        }
    }
    const bool ok = load_tsv(data, size);
    char msg[96];
    k_snprintf(msg, sizeof(msg), "[mcodes] %u M-codes of this machine from the %s%s\n",
               static_cast<unsigned>(count()), from, ok ? "" : ", THE FILE IS DAMAGED");
    log(msg);
}

size_t Service::count() const noexcept {
    kernel::core::ScopedLock lock(lock_);
    return count_;
}

bool Service::at(size_t idx, Def& out) const noexcept {
    kernel::core::ScopedLock lock(lock_);
    if (idx >= count_) return false;
    out = defs_[idx];
    return true;
}

bool Service::find(long number, Def& out) const noexcept {
    kernel::core::ScopedLock lock(lock_);
    for (size_t i = 0; i < count_; ++i) {
        if (defs_[i].number != number) continue;
        out = defs_[i];
        return true;
    }
    return false;
}

const char* Service::put(const Def& def, uint16_t replaces) noexcept {
    if (const char* why = problem(def)) return why;
    kernel::core::ScopedLock lock(lock_);
    size_t old = count_;
    for (size_t i = 0; i < count_; ++i) {
        if (replaces != 0 && defs_[i].number == replaces) old = i;
        else if (defs_[i].number == def.number) return "this number is in use";
    }
    if (old < count_) {
        for (size_t i = old + 1; i < count_; ++i) defs_[i - 1] = defs_[i];
        --count_;
    }
    if (count_ >= MAX_DEFS) return "there is no room for another code";
    size_t to = count_;
    for (; to > 0 && defs_[to - 1].number > def.number; --to) defs_[to] = defs_[to - 1];
    defs_[to] = def;
    ++count_;
    return nullptr;
}

const char* Service::define(const char* words) noexcept {
    char line[192];
    int used = k_snprintf(line, sizeof(line), "mcode ");
    for (; *words && used + 1 < static_cast<int>(sizeof(line)); ++words) line[used++] = *words;
    if (*words) return "too long";
    for (int i = 0; i < used; ++i) if (line[i] == ' ') line[i] = '\t';
    struct Ctx { Service* self; const char* why; } ctx{this, "cannot be read"};
    (void)config::parse(line, static_cast<size_t>(used), [](const config::Record& rec, void* p) noexcept {
        auto& c = *static_cast<Ctx*>(p);
        Def def{};
        if (parse(rec, def)) c.why = c.self->put(def, def.number);
    }, &ctx);
    return ctx.why;
}

bool Service::remove(uint16_t number) noexcept {
    kernel::core::ScopedLock lock(lock_);
    for (size_t i = 0; i < count_; ++i) {
        if (defs_[i].number != number) continue;
        for (size_t k = i + 1; k < count_; ++k) defs_[k - 1] = defs_[k];
        --count_;
        return true;
    }
    return false;
}

bool Service::save(bool& on_card) noexcept {
    static char text[16 * 1024];
    on_card = false;
    int used = k_snprintf(text, sizeof(text), "# The M-codes of this machine. Written by miniOS; see devices/embedded_mcodes.tsv.\n");
    Def d{};
    for (size_t i = 0; at(i, d); ++i) {
        const size_t room = sizeof(text) - static_cast<size_t>(used);
        const int n = k_snprintf(text + used, room, "mcode\tnumber=%u\tdoes=%s", static_cast<unsigned>(d.number),
                                 kDoes[static_cast<size_t>(d.does)]);
        used += n;
        if (d.target[0]) used += k_snprintf(text + used, sizeof(text) - static_cast<size_t>(used), "\ttarget=%s", d.target);
        if (d.wait[0]) {
            used += k_snprintf(text + used, sizeof(text) - static_cast<size_t>(used), "\twait=%s\twait_value=%u\ttimeout_ms=%u",
                               d.wait, d.wait_value ? 1u : 0u, static_cast<unsigned>(d.timeout_ms));
        }
        used += k_snprintf(text + used, sizeof(text) - static_cast<size_t>(used), "\twhen=%s\n", d.after ? "after" : "before");
        if (static_cast<size_t>(used) + 256 > sizeof(text)) return false;
    }
    // write_blob keeps a new copy in memory whenever the size grows; empty lines
    // up to the next 2 KB make that rare.
    while (static_cast<size_t>(used) % 2048 != 0 && static_cast<size_t>(used) < sizeof(text)) text[used++] = '\n';
    return kernel::vfs::write_blob(kPath, text, static_cast<size_t>(used), &on_card);
}

void describe(const Def& d, char* out, size_t size) noexcept {
    char does[48], wait[56] = "";
    switch (d.does) {
        case Does::On:      k_snprintf(does, sizeof(does), "%s on", d.target); break;
        case Does::Off:     k_snprintf(does, sizeof(does), "%s off", d.target); break;
        case Does::Macro:   k_snprintf(does, sizeof(does), "runs %s", d.target); break;
        case Does::Nothing: k_snprintf(does, sizeof(does), d.wait[0] ? "waits" : "does nothing"); break;
    }
    if (d.wait[0]) k_snprintf(wait, sizeof(wait), " until %s is %s", d.wait, d.wait_value ? "on" : "off");
    k_snprintf(out, size, "M%u  %s%s%s", static_cast<unsigned>(d.number), does, wait, d.after ? ", after motion" : "");
}

} // namespace machine::mcodes
