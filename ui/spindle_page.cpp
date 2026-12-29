// SPDX-License-Identifier: MIT OR Apache-2.0
#include "spindle_page.hpp"

#include "../machine/spindlehealth.hpp"
#include "../machine/spindlelock.hpp"
#include "../machine/toolchanger.hpp"
#include "../machine/toolpods.hpp"
#include "../miniOS.hpp"
#include "../util.hpp"

#include <cstring>
#include <utility>

namespace kernel::ui::spindle_page {

namespace {

using namespace machine::spindlehealth;
using kernel::util::k_snprintf;
static_assert(kSensors == static_cast<int>(SENSORS));

enum Bind : int { Text0 = 0, Bad0 = Text0 + kSensors, Bar0 = Bad0 + kSensors, Note0 = Bar0 + kSensors, Chart0 = Note0 + kSensors,
                  State = Chart0 + kCharts, StateBad, Speed, Load, Hours, FastHours, Clamps, Force, Oil, Clamp, Lock, Peak };
static_assert(Peak + 1 == kBinds);
constexpr const char* kNames[] = {"state", "state_bad", "speed", "load", "hours", "fast_hours", "clamps", "force", "oil", "clamp", "lock", "peak"};

auto& health() noexcept { return g_service; }
const auto& limits() noexcept { return machine::toolpods::g_service.health(); }

constexpr Color kSurface{10, 16, 29}, kFrame{45, 59, 80}, kGrid{30, 41, 59}, kInk{203, 213, 225}, kQuiet{148, 163, 184};
constexpr Color kFirst{14, 165, 233}, kSecond{217, 119, 6}, kWarn{245, 158, 11}, kStop{239, 68, 68};

int numbered(const char* name, const char* what, int first, int count) noexcept {
    const size_t len = strlen(what);
    if (strncmp(name, what, len) != 0 || name[len] < '0' || name[len] >= '0' + count || name[len + 1] != '\0') return -1;
    return first + (name[len] - '0');
}

void hours(uint32_t s, char* out, size_t size) noexcept { k_snprintf(out, size, "%u.%u h", static_cast<unsigned>(s / 3600), static_cast<unsigned>(s % 3600 / 360)); }

void tenths(int32_t v, const char* unit, char* out, size_t size) noexcept {
    k_snprintf(out, size, "%s%d.%d %s", v < 0 ? "-" : "", static_cast<int>((v < 0 ? -v : v) / 10), static_cast<int>((v < 0 ? -v : v) % 10), unit);
}
void hundredths(int32_t v, const char* unit, char* out, size_t size) noexcept {
    k_snprintf(out, size, "%s%d.%02d %s", v < 0 ? "-" : "", static_cast<int>((v < 0 ? -v : v) / 100), static_cast<int>((v < 0 ? -v : v) % 100), unit);
}

void reading(const Snapshot& s, int i, char* out, size_t size) noexcept {
    const Level l = s.level[i];
    if (l == Level::None || l == Level::Broken) { k_snprintf(out, size, l == Level::None ? "---" : "NO SENSE"); return; }
    if (i <= static_cast<int>(Winding)) tenths(s.value[i], "C", out, size);
    else if (i == Springs) k_snprintf(out, size, "%d %%", static_cast<int>((s.value[i] + 5) / 10));
    else hundredths(s.value[i], i == Vibration ? "mm/s" : "mm", out, size);
}

// What the limits are, or for the drawbar what its place means.
void note(const Snapshot& s, int i, char* out, size_t size) noexcept {
    const auto& h = limits();
    if (!s.present) return;
    switch (i) {
        case Front: case Rear: k_snprintf(out, size, "WARNS AT %d, STOPS AT %d", static_cast<int>(h.bearing_warn / 10), static_cast<int>(h.bearing_stop / 10)); return;
        case Winding: k_snprintf(out, size, "WARNS AT %d, STOPS AT %d", static_cast<int>(h.winding_warn / 10), static_cast<int>(h.winding_stop / 10)); return;
        case Vibration: k_snprintf(out, size, "WARNS AT %d.%d, STOPS AT %d.%d", static_cast<int>(h.vibration_warn / 100), static_cast<int>(h.vibration_warn / 10 % 10),
                                   static_cast<int>(h.vibration_stop / 100), static_cast<int>(h.vibration_stop / 10 % 10)); return;
        case Drawbar: k_snprintf(out, size, "ON A TOOL %d.%02d +-%d.%02d", static_cast<int>(h.on_tool / 100), static_cast<int>(h.on_tool % 100),
                                 static_cast<int>(h.tolerance / 100), static_cast<int>(h.tolerance % 100)); return;
        default: k_snprintf(out, size, s.level[Springs] == Level::None ? "SEEN AT THE NEXT TOOL CHANGE" : "WARNS UNDER %d %%", static_cast<int>(h.weak / 10)); return;
    }
}

int32_t bar(const Snapshot& s, int i) noexcept {              // 100 = the machine stops
    const auto& h = limits();
    if (s.level[i] == Level::None || s.level[i] == Level::Broken) return 0;
    const auto part = [](int32_t v, int32_t of) { return v <= 0 || of <= 0 ? 0 : v >= of ? 100 : v * 100 / of; };
    if (i == Springs) return part(s.value[i], 1000);
    if (i == Drawbar) return part(s.value[i], h.on_tool);
    return part(s.value[i], i == Winding ? h.winding_stop : i == Vibration ? h.vibration_stop : h.bearing_stop);
}

void write_right(Framebuffer& fb, int32_t right, int32_t y, const char* s, Color c, uint32_t scale) noexcept {
    fb.draw_text_scaled(right - static_cast<int32_t>(strlen(s) * 8 * scale), y, s, c, kSurface, scale);
}

} // namespace

int bind_index(const char* name) noexcept {
    for (int i = 0; i < Peak + 1 - State; ++i) if (strcmp(name, kNames[i]) == 0) return State + i;
    int n = numbered(name, "text:", Text0, kSensors);
    if (n < 0) n = numbered(name, "bad:", Bad0, kSensors);
    if (n < 0) n = numbered(name, "bar:", Bar0, kSensors);
    if (n < 0) n = numbered(name, "note:", Note0, kSensors);
    if (n < 0) n = numbered(name, "chart:", Chart0, kCharts);
    return n;
}

int32_t value(int bind) noexcept {
    const Snapshot s = health().snapshot();
    const auto bad = [&](int i) { return s.level[i] == Level::Warn || s.level[i] == Level::Stop || s.level[i] == Level::Broken || (i == Vibration && s.shaken); };
    if (bind == StateBad) { for (int i = 0; i < kSensors; ++i) if (bad(i)) return 1; return 0; }
    if (bind >= Bad0 && bind < Bar0) return bad(bind - Bad0) ? 1 : 0;
    if (bind >= Bar0 && bind < Note0) return bar(s, bind - Bar0);
    return 0;
}

void text(int bind, char* out, size_t size) noexcept {
    out[0] = '\0';
    const Snapshot s = health().snapshot();
    if (bind < Bad0) { reading(s, bind - Text0, out, size); return; }
    if (bind >= Note0 && bind < Chart0) { note(s, bind - Note0, out, size); return; }
    if (bind == State) {
        if (!health().present()) { k_snprintf(out, size, "THIS MACHINE HAS NO SENSORS IN ITS SPINDLE"); return; }
        health().message(out, size);
        if (out[0] == '\0') k_snprintf(out, size, "ALL IS WELL");
        return;
    }
    if (!s.present) { k_snprintf(out, size, "---"); return; }
    const auto& changer = machine::toolchanger::g_service;
    const auto lock = machine::spindlelock::g_service.state();
    switch (bind) {
        case Speed: k_snprintf(out, size, "%d rpm", static_cast<int>(s.rpm)); return;
        case Load: k_snprintf(out, size, "%d %%", static_cast<int>((s.load_permille + 5) / 10)); return;
        case Hours: hours(s.turned_s, out, size); return;
        case FastHours: hours(s.fast_s, out, size); return;
        case Clamps: k_snprintf(out, size, "%u", static_cast<unsigned>(s.clamps)); return;
        case Force: if (s.spring_bar10 > 0) tenths(s.spring_bar10, "bar", out, size); else k_snprintf(out, size, "---"); return;
        case Oil: tenths(s.oil_bar10, "bar", out, size); return;
        case Clamp: if (changer.present()) k_snprintf(out, size, changer.clamp_open() ? "OPEN" : changer.tool() != 0 ? "T%u HELD" : "SHUT, EMPTY", static_cast<unsigned>(changer.tool())); else k_snprintf(out, size, "---"); return;
        case Lock: k_snprintf(out, size, !machine::spindlelock::g_service.present() ? "---" : lock == machine::spindlelock::State::Locked ? "HELD" : lock == machine::spindlelock::State::Up ? "FREE" : "MOVES"); return;
        case Peak: hundredths(s.peak[Vibration], "mm/s", out, size); return;
        default: return;
    }
}

int chart(int bind) noexcept { return bind >= Chart0 && bind < State ? bind - Chart0 : -1; }
uint32_t changes() noexcept { return health().samples(); }

// The last hour, one place for each 15 s; the newest is at the right.
void draw(Framebuffer& fb, int which, int32_t x, int32_t y, uint32_t w, uint32_t h) noexcept {
    fb.fill_rect(x, y, w, h, kSurface);
    fb.draw_rect(x, y, w, h, kFrame);
    static constexpr const char* kTitle[kCharts] = {"BEARINGS, C", "MOTOR WINDING, C", "VIBRATION, mm/s", "SPEED, rpm"};
    if (which < 0 || which >= kCharts) return;
    fb.draw_text_scaled(x + 12, y + 8, kTitle[which], kInk, kSurface, 2);
    const auto& lim = limits();
    const int32_t left = x + 56, right = x + static_cast<int32_t>(w) - 14, top = y + 46, foot = y + static_cast<int32_t>(h) - 28;
    const int32_t warn = which == 0 ? lim.bearing_warn : which == 1 ? lim.winding_warn : which == 2 ? lim.vibration_warn : 0;
    const int32_t stop = which == 0 ? lim.bearing_stop : which == 1 ? lim.winding_stop : which == 2 ? lim.vibration_stop : 0;
    const int32_t full = which == 0 ? 800 : which == 1 ? 1800 : which == 2 ? 600 : 16'000, step = full / 4;
    const int32_t unit = which < 2 ? 10 : which == 2 ? 100 : 1;
    const auto py = [&](int32_t v) { const int32_t c = v < 0 ? 0 : v > full ? full : v; return foot - (foot - top) * c / full; };
    char s[24];
    for (int32_t v = 0; v <= full; v += step) {
        fb.draw_line(left, py(v), right, py(v), v == 0 ? kFrame : kGrid);
        if (which == 2) k_snprintf(s, sizeof(s), "%d.%d", static_cast<int>(v / 100), static_cast<int>(v / 10 % 10)); else k_snprintf(s, sizeof(s), "%d", static_cast<int>(v / unit));
        write_right(fb, left - 6, py(v) - 8, s, kQuiet, 1);
    }
    fb.draw_text(left, foot + 8, "1 h ago", kQuiet, kSurface);
    write_right(fb, right, foot + 8, "now", kQuiet, 1);
    if (!health().present()) return;
    if (which == 3 && w >= 480) {
        // Excitation orders from speed only, separate from the vibration sensor.
        const int rpm = static_cast<int>(health().snapshot().rpm);
        const int magnitude = rpm < 0 ? -rpm : rpm;
        char orders[48];
        k_snprintf(orders, sizeof(orders), "1x %d.%d   2x %d.%d   3x %d.%d Hz",
                   magnitude / 60, magnitude / 6 % 10, magnitude / 30, magnitude / 3 % 10,
                   magnitude / 20, magnitude / 2 % 10);
        write_right(fb, right, y + 14, orders, kInk, 1);
    }
    for (const auto& [at, colour] : {std::pair{warn, kWarn}, std::pair{stop, kStop}}) {
        if (at > 0) for (int32_t px = left; px + 8 <= right; px += 16) fb.fill_rect(px, py(at) - 1, 8, 2, colour);
    }
    static Sample past[Service::HISTORY];                       // drawn under ui_builder's lock only
    const size_t n = health().history(past, Service::HISTORY);
    const auto of = [&](const Sample& p, int line) -> int32_t { return which == 0 ? (line == 0 ? p.front : p.rear) : which == 1 ? p.winding : which == 2 ? p.vibration : p.rpm; };
    const auto px = [&](size_t i) { return right - static_cast<int32_t>((n - 1 - i) * static_cast<size_t>(right - left) / (Service::HISTORY - 1)); };
    for (int line = which == 0 ? 1 : 0; line >= 0; --line) {
        const Color c = line == 0 ? kFirst : kSecond;
        for (size_t i = 0; i < n; ++i) {
            const int32_t b = of(past[i], line);
            if (b == INT16_MIN) continue;
            const int32_t a = i == 0 || of(past[i - 1], line) == INT16_MIN ? b : of(past[i - 1], line), x0 = i == 0 ? px(0) : px(i - 1);
            for (int t = 0; t < 2; ++t) fb.draw_line(x0, py(a) - t, px(i), py(b) - t, c);
        }
    }
    if (which == 0) {
        fb.fill_rect(right - 230, y + 14, 16, 6, kFirst); fb.draw_text(right - 208, y + 9, "FRONT", kInk, kSurface);
        fb.fill_rect(right - 110, y + 14, 16, 6, kSecond); fb.draw_text(right - 88, y + 9, "REAR", kInk, kSurface);
    }
}

void action(const char* verb) noexcept {
    if (strcmp(verb, "springs") == 0) health().new_springs();
    else if (strcmp(verb, "bearings") == 0) health().new_bearings();
    else if (strcmp(verb, "peaks") == 0) health().clear_peaks();
}

} // namespace kernel::ui::spindle_page
