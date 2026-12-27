// SPDX-License-Identifier: MIT OR Apache-2.0
#include "measure_page.hpp"

#include "operator_api.hpp"

#include "../cnc/interpreter.hpp"
#include "../cnc/mdi.hpp"
#include "../cnc/offsets.hpp"
#include "../machine/toolchanger.hpp"
#include "../machine/workprobe.hpp"
#include "../miniOS.hpp"
#include "../util.hpp"

#include <cstring>

namespace kernel::ui::measure_page {

namespace {

using cnc::offsets::ToolKind;
using kernel::util::k_snprintf;
using machine::workprobe::Var;

enum Bind : int { Probe = 0, On, Touch, Battery, Title, Selected, Value, Code, Message, Ball, External, Field0,
                  Pick0 = Field0 + static_cast<int>(kFields),
                  Cycle0 = Pick0 + static_cast<int>(kFields),
                  Result0 = Cycle0 + static_cast<int>(kCycles),
                  Line0 = Result0 + static_cast<int>(kResults) };
constexpr const char* kNames[] = {"probe", "on", "touch", "battery", "title", "selected", "value", "code", "message", "ball", "external"};
static_assert(sizeof(kNames) / sizeof(kNames[0]) == Field0);
static_assert(Line0 + static_cast<int>(kLines) == kBinds);

enum Id : size_t { X, Y, Z, Size, Clear, Span, Into, Within };
struct FieldInfo { const char* name; double least, most; int digits; };
constexpr FieldInfo kField[kFields] = {
    {"X OF THE FACE, mm", -999, 999, 3},  {"Y OF THE FACE, mm", -999, 999, 3},
    {"Z OF THE FACE, OR HOW DEEP, mm", -999, 999, 3}, {"SIZE, mm", 0.1, 999, 3},
    {"CLEARANCE BESIDE IT, - = FROM INSIDE", -99, 99, 1}, {"BETWEEN THE TWO TOUCHES, mm", 0.5, 500, 1},
    {"RESULT GOES INTO", 0, 7, 0}, {"SIZE MUST BE WITHIN, mm (0 = ANY)", 0, 9.999, 3},
};
constexpr const char* kInto[] = {"NOTHING", "EXTERNAL", "G54", "G55", "G56", "G57", "G58", "G59"};

// The line of each cycle: letters, and the field whose number follows.
struct Word { char letter; Id from; };
struct CycleInfo { const char* title; int number; Word words[4]; bool into, within; };
constexpr CycleInfo kCycle[kCycles] = {
    {"FACE ACROSS X: STAND BESIDE IT", 9811, {{'X', X}}, true, true},
    {"FACE ACROSS Y: STAND BESIDE IT", 9811, {{'Y', Y}}, true, true},
    {"FACE FROM ABOVE: STAND OVER IT", 9811, {{'Z', Z}}, true, true},
    {"WEB OR POCKET ALONG X: OVER ITS MIDDLE", 9812, {{'X', Size}, {'Z', Z}, {'R', Clear}}, true, true},
    {"WEB OR POCKET ALONG Y: OVER ITS MIDDLE", 9812, {{'Y', Size}, {'Z', Z}, {'R', Clear}}, true, true},
    {"BORE OR BOSS: OVER ITS MIDDLE", 9814, {{'D', Size}, {'Z', Z}, {'R', Clear}}, true, true},
    {"CORNER FROM OUTSIDE: BESIDE BOTH FACES", 9816, {{'X', X}, {'Y', Y}, {'I', Span}, {'J', Span}}, true, false},
    {"CORNER FROM INSIDE: BESIDE BOTH FACES", 9815, {{'X', X}, {'Y', Y}, {'I', Span}, {'J', Span}}, true, false},
    {"ANGLE OF A SIDE: INTO C OF THE OFFSET", 9843, {{'X', X}, {'D', Span}}, true, false},
    {"SLOPE ALONG Y: INTO A OF THE OFFSET", 9818, {{'Y', Span}, {'Z', Z}}, true, false},
    {"LENGTH: OVER A FACE WHOSE Z IS KNOWN", 9801, {{'Z', Z}}, false, false},
    {"BALL TO SPINDLE: EXACTLY OVER A RING", 9802, {{'D', Size}, {'Z', Z}, {'R', Clear}}, false, false},
    {"RADIUS OF THE BALL: OVER THE SAME RING", 9804, {{'D', Size}, {'Z', Z}, {'R', Clear}}, false, false},
};
constexpr struct { const char* name; Var v; } kResult[kResults] = {
    {"X", Var::X}, {"Y", Var::Y}, {"Z", Var::Z}, {"SIZE", Var::Size}, {"ANGLE", Var::Angle},
    {"X OFF", Var::ErrX}, {"Y OFF", Var::ErrY}, {"Z OFF", Var::ErrZ}, {"SIZE OFF", Var::ErrSize}, {"ANGLE OFF", Var::ErrAngle}};

struct State {
    double value[kFields] = {0, 0, 0, 50, 5, 30, 0, 0};
    size_t field = X, cycle = 2;
    bool   ran = false;                                      // the message is MDI's or the probe's
    char   message[96]{};
};
State g_state;                     // guarded by g_lock
kernel::core::Spinlock g_lock;

auto& probe() noexcept { return machine::workprobe::g_service; }
auto& table() noexcept { return cnc::offsets::g_service; }
void say(const char* text) noexcept { kernel::util::safe_strcpy(g_state.message, text, sizeof(g_state.message)); g_state.ran = false; }

// The probe's row of the tool table: the one in the spindle, or the first.
size_t row() noexcept {
    const auto& changer = machine::toolchanger::g_service;
    if (changer.present() && changer.known() && changer.tool() != 0 && probe().is_probe(changer.tool() - 1u)) return changer.tool() - 1u;
    const auto& all = table().tool_offsets();
    for (size_t i = 0; i < all.size(); ++i) if (all[i].kind == ToolKind::Probe) return i;
    return SIZE_MAX;
}
bool uses(const CycleInfo& c, size_t field) noexcept {
    if (field == Into) return c.into;
    if (field == Within) return c.within;
    for (const Word& w : c.words) if (w.letter != 0 && w.from == field) return true;
    return false;
}
bool inch() noexcept { return cnc::interp::g_runtime.snapshot(cnc::mdi::Service::channel()).inch_mode; }

void code(char* out, size_t size) noexcept {
    const CycleInfo& c = kCycle[g_state.cycle];
    const bool in = inch();
    int n = k_snprintf(out, size, "G65 P%d", c.number);
    const auto add = [&](char letter, double v) {
        if (n > 0 && static_cast<size_t>(n) < size) n += k_snprintf(out + n, size - static_cast<size_t>(n), in ? " %c%.5f" : " %c%.3f", letter, in ? v / 25.4 : v);
    };
    for (const Word& w : c.words) if (w.letter != 0) add(w.letter, g_state.value[w.from]);
    const auto whole = [&](char letter, unsigned v) {
        if (n > 0 && static_cast<size_t>(n) < size) n += k_snprintf(out + n, size - static_cast<size_t>(n), " %c%u", letter, v);
    };
    if (c.number == 9801) whole('T', static_cast<unsigned>(row() + 1));
    if (c.within && g_state.value[Within] > 0.0) add('H', g_state.value[Within]);
    if (c.into && g_state.value[Into] >= 1.0) whole('S', static_cast<unsigned>(g_state.value[Into]) - 1u);
}

bool run(const char* line) noexcept {
    if (!operator_api::mode_allows_mdi()) { say("Choose MODE MDI first: this runs like an MDI line"); return false; }
    g_state.ran = true;
    return cnc::mdi::g_service.submit(line);
}

void show(double v, int digits, char* out, size_t size) noexcept {
    k_snprintf(out, size, digits == 1 ? "%.1f" : digits == 3 ? "%.3f" : "%.4f", v);
}

int numbered(const char* name, const char* what, int first, size_t count) noexcept {
    const size_t len = strlen(what);
    if (strncmp(name, what, len) != 0) return -1;
    const char* p = name + len;
    int n = 0;
    if (*p < '0' || *p > '9') return -1;
    while (*p >= '0' && *p <= '9' && n < 100) n = n * 10 + (*p++ - '0');
    return *p == '\0' && n < static_cast<int>(count) ? first + n : -1;
}

} // namespace

void action(const char* verb) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    auto& s = g_state;
    size_t at = 0;
    if (const int n = numbered(verb, "field:", 0, kFields); n >= 0) {
        s.field = static_cast<size_t>(n);
        say(uses(kCycle[s.cycle], s.field) ? "" : "This cycle does not need it");
    } else if (const int c = numbered(verb, "cycle:", 0, kCycles); c >= 0) {
        s.cycle = static_cast<size_t>(c);
        for (size_t i = 0; i < kFields && !uses(kCycle[s.cycle], s.field); ++i) s.field = i;
        say("");
    } else if (strncmp(verb, "step:", 5) == 0) {
        // In mm, but no less than the last digit shown.
        const auto& f = kField[s.field];
        double scale = 1.0;
        for (int i = 0; i < f.digits; ++i) scale *= 10.0;
        double by = kernel::util::parse_double_at(verb + 5, at) * scale;
        if (by > -1.0 && by < 1.0) by = by < 0.0 ? -1.0 : 1.0;
        const double sum = s.value[s.field] * scale + by;
        const double n = static_cast<double>(static_cast<int64_t>(sum + (sum < 0 ? -0.5 : 0.5))) / scale;
        s.value[s.field] = n < f.least ? f.least : n > f.most ? f.most : n;
        say("");
    } else if (strcmp(verb, "zero") == 0) {
        const auto& f = kField[s.field];
        s.value[s.field] = f.least > 0.0 ? f.least : 0.0;
        say("");
    } else if (row() == SIZE_MAX || !probe().present()) {
        say(probe().present() ? "No row of the tool table is a probe" : "This machine has no workpiece probe");
    } else if (strcmp(verb, "get") == 0) {
        char line[16];
        k_snprintf(line, sizeof(line), "T%u M6", static_cast<unsigned>(row() + 1));
        (void)run(line);
    } else if (strcmp(verb, "on") == 0) {
        (void)run("G65 P9832");
    } else if (strcmp(verb, "off") == 0) {
        (void)run("G65 P9833");
    } else if (strcmp(verb, "run") == 0) {
        if (!probe().on()) { say("Switch the probe on first"); return; }
        // Its length has to be active, and an MDI line begins without one.
        char line[cnc::mdi::MAX_LINE];
        const int n = k_snprintf(line, sizeof(line), "G43 H%u\n", static_cast<unsigned>(row() + 1));
        code(line + n, sizeof(line) - static_cast<size_t>(n));
        (void)run(line);
    } else if (strcmp(verb, "clear_external") == 0) {
        if (cnc::interp::g_runtime.executing(cnc::mdi::Service::channel())) { say("Stop the program first"); return; }
        for (size_t i = 0; i < cnc::offsets::AXIS_COUNT; ++i) (void)table().set_external_axis(i, 0.0f);
        say("The external offset is 0 in every axis");
    }
}

int bind_index(const char* name) noexcept {
    for (int i = 0; i < Field0; ++i) if (strcmp(name, kNames[i]) == 0) return i;
    int n = numbered(name, "field:", Field0, kFields);
    if (n < 0) n = numbered(name, "pick:", Pick0, kFields);
    if (n < 0) n = numbered(name, "cycle:", Cycle0, kCycles);
    if (n < 0) n = numbered(name, "result:", Result0, kResults);
    if (n < 0) n = numbered(name, "line:", Line0, kLines);
    return n;
}

void text(int bind, char* out, size_t size) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    out[0] = '\0';
    const auto& p = probe();
    const auto field = [&](size_t i) {
        if (!uses(kCycle[g_state.cycle], i)) k_snprintf(out, size, "---");
        else if (i == Into) k_snprintf(out, size, "%s", kInto[static_cast<size_t>(g_state.value[i])]);
        else show(g_state.value[i], kField[i].digits, out, size);
    };
    if (bind >= Line0) { kernel::util::safe_strcpy(out, p.line(static_cast<size_t>(bind - Line0)), size); return; }
    if (bind >= Result0) {
        const auto& r = kResult[bind - Result0];
        if (p.given(r.v)) show(p.var(r.v), 4, out, size); else k_snprintf(out, size, "---");
        return;
    }
    if (bind >= Pick0) return;
    if (bind >= Field0) { field(static_cast<size_t>(bind - Field0)); return; }
    switch (bind) {
        case Probe: {
            const size_t r = row();
            if (!p.present() || r == SIZE_MAX) { k_snprintf(out, size, "NO PROBE"); return; }
            const auto& t = table().tool_offsets()[r];
            const auto& changer = machine::toolchanger::g_service;
            const bool in = !changer.present() || (changer.known() && changer.tool() == r + 1);
            k_snprintf(out, size, "T%u  %s  %s", static_cast<unsigned>(r + 1), t.name[0] ? t.name : "PROBE", in ? "IN THE SPINDLE" : "IN THE MAGAZINE");
            return;
        }
        case On: k_snprintf(out, size, "%s", p.busy() ? "MEASURING" : p.on() ? "ON" : "OFF"); return;
        case Touch: k_snprintf(out, size, "%s", !p.on() ? "---" : p.touching() ? "TOUCHES" : "FREE"); return;
        case Battery: k_snprintf(out, size, "%s", !p.on() ? "---" : p.battery_low() ? "BATTERY LOW" : "BATTERY OK"); return;
        case Title: k_snprintf(out, size, "%s", kCycle[g_state.cycle].title); return;
        case Selected: k_snprintf(out, size, "%s", kField[g_state.field].name); return;
        case Value: field(g_state.field); return;
        case Code: code(out, size); return;
        case Ball: {
            const auto& b = p.stylus();
            if (b.round[0] <= 0.0f) k_snprintf(out, size, "NOT CALIBRATED ALL ROUND: P9802, THEN P9804");
            else k_snprintf(out, size, "OFF X %.4f  Y %.4f   RADIUS X %.4f  Y %.4f", static_cast<double>(b.off[0]), static_cast<double>(b.off[1]),
                            static_cast<double>(b.radius[0]), static_cast<double>(b.radius[1]));
            return;
        }
        case External: {
            const auto& e = table().external();
            k_snprintf(out, size, "X %.4f  Y %.4f  Z %.4f  A %.4f  C %.4f", static_cast<double>(e.axis[0]), static_cast<double>(e.axis[1]),
                       static_cast<double>(e.axis[2]), static_cast<double>(e.axis[3]), static_cast<double>(e.axis[5]));
            return;
        }
        case Message:
            if (g_state.ran && !p.busy()) {
                const auto mdi = cnc::mdi::g_service.snapshot();
                if (mdi.status == cnc::mdi::Status::Error) { kernel::util::safe_strcpy(out, mdi.message, size); return; }
            }
            kernel::util::safe_strcpy(out, g_state.ran || g_state.message[0] == '\0' ? p.message() : g_state.message, size);
            return;
        default: return;
    }
}

int32_t value(int bind) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    if (bind >= Cycle0 && bind < Result0) return g_state.cycle == static_cast<size_t>(bind - Cycle0) ? 1 : 0;
    if (bind >= Pick0 && bind < Cycle0) return g_state.field == static_cast<size_t>(bind - Pick0) ? 1 : 0;
    if (bind == On) return probe().on() ? 1 : 0;
    return 0;
}

} // namespace kernel::ui::measure_page
