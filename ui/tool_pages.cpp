// SPDX-License-Identifier: MIT OR Apache-2.0
#include "tool_pages.hpp"

#include "operator_api.hpp"

#include "../cnc/interpreter.hpp"
#include "../cnc/mdi.hpp"
#include "../cnc/offsets.hpp"
#include "../machine/toolchanger.hpp"
#include "../machine/toollibrary.hpp"
#include "../machine/toollife.hpp"
#include "../machine/toolpods.hpp"
#include "../machine/toolsetter.hpp"
#include "../machine/spindlelock.hpp"
#include "../miniOS.hpp"
#include "../motion/motion.hpp"
#include "../util.hpp"

#include <cstring>

namespace kernel::ui::tool_pages {

namespace {

using cnc::offsets::ToolKind;
using kernel::util::k_snprintf;
using machine::toollibrary::Item;

enum Bind : int {
    Selected = 0, Detail, Field, Value, Kind, Item1, Item2, Ext, Message, InSpindle, Page,
    Target, TargetName, Changer, Step, StepText, Problem, ChangerStopped,
    Lock, Table, TableOn, Speed, Modes, Feed, Limit, Setter, ByHand, Job, Extra,
    ArmAngle, ArmPark, ArmGrip, ArmSwap, Pocket,
    LifeUsed, LifeField, LifeLimit, LifeSide, LifeLength,
    Row0,
    Angle0 = Row0 + static_cast<int>(kRows) * 2,
    Pocket0 = Angle0 + static_cast<int>(kAngles) * 2,      // four each: name, selected, life, due
};
constexpr const char* kNames[] = {
    "selected", "detail", "field", "value", "kind", "item", "item_size", "ext", "message", "in_spindle", "page",
    "target", "target_name", "changer", "step", "step_text", "problem", "changer_stopped",
    "lock", "table", "table_on", "speed", "modes", "feed", "limit", "setter", "by_hand", "job", "extra",
    "arm_angle", "arm_park", "arm_grip", "arm_swap", "pocket",
    "life_used", "life_field", "life_limit", "life_side", "life_length",
};
static_assert(sizeof(kNames) / sizeof(kNames[0]) == Row0);
static_assert(Pocket0 + static_cast<int>(kPockets) * 4 == kBinds);

enum class Edit : uint8_t { Length = 0, Radius, Reach, Angle, Extra };

struct State {
    size_t   tool = 0;             // row of the table
    size_t   page = 0;
    size_t   item = 0;             // of the library
    uint8_t  job = 0;              // what MEASURE and CHECK do: the P of M37
    uint8_t  ext = 0;
    Edit     field = Edit::Length;
    uint16_t target = 1;
    int32_t  rpm = 200;            // of the table
    uint8_t  life = 0;             // what + and - of POCKETS change: the limit, the wear on the side, on the length
    bool     ran = false;          // the message is MDI's, which runs the line
    char     message[64]{};
};
State g_state;                     // guarded by g_lock
kernel::core::Spinlock g_lock;

constexpr size_t kTools = cnc::offsets::TOOL_OFFSET_COUNT;
const cnc::offsets::ToolOffset& tool(size_t row) noexcept { return cnc::offsets::g_service.tool_offsets()[row]; }
const auto& library() noexcept { return machine::toollibrary::g_service; }

void say(const char* text) noexcept {
    kernel::util::safe_strcpy(g_state.message, text, sizeof(g_state.message));
    g_state.ran = false;
}

const char* kind_name(ToolKind k) noexcept {
    return k == ToolKind::Turn ? "TURNING" : k == ToolKind::Drill ? "DRILL" : k == ToolKind::Probe ? "PROBE" : k == ToolKind::Hob ? "HOB" : k == ToolKind::Skive ? "SKIVING" : k == ToolKind::Master ? "MASTER" : "MILL";
}

// The spindle's own positions (M19), 0 if it has none.
const motion::Axis* spindle() noexcept {
    const int32_t i = operator_api::spindle_axis_index();
    return i < 0 ? nullptr : &motion::g_motion.axis(static_cast<size_t>(i));
}
int32_t steps() noexcept { return spindle() ? static_cast<int32_t>(spindle()->turn.steps) : 0; }
int32_t locked_at() noexcept {
    int32_t mdeg = -1;
    if (machine::spindlelock::g_service.locked(&mdeg)) return mdeg;
    const int32_t i = operator_api::spindle_axis_index();
    return i >= 0 && motion::g_motion.oriented(static_cast<size_t>(i), &mdeg) ? mdeg : -1;
}
const motion::Axis* table_axis(size_t* at = nullptr) noexcept {
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        const auto& a = motion::g_motion.axis(i);
        if (a.turn.max_rpm <= 0) continue;
        if (at) *at = i;
        return &a;
    }
    return nullptr;
}
cnc::interp::ChannelSnapshot program() noexcept { return cnc::interp::g_runtime.snapshot(cnc::mdi::Service::channel()); }

bool program_running() noexcept {
    for (size_t c = 0; c < cnc::programs::MAX_CHANNELS; ++c) if (cnc::interp::g_runtime.executing(c)) return true;
    return false;
}

// Hands a line to MDI. False if it does not take it; the message says why.
bool run(const char* line) noexcept {
    if (!operator_api::mode_allows_mdi()) { say("Choose MODE MDI first: this runs like an MDI line"); return false; }
    g_state.ran = true;
    return cnc::mdi::g_service.submit(line);
}

bool bring(size_t row) noexcept {
    const auto& changer = machine::toolchanger::g_service;
    if (!changer.present() || (changer.known() && changer.tool() == row + 1)) return true;
    char line[16];
    k_snprintf(line, sizeof(line), "T%u M6", static_cast<unsigned>(row + 1));
    return run(line);
}

void pick(size_t row) noexcept {
    if (row >= kTools) return;
    g_state.tool = row;
    g_state.page = row / kRows;
    const auto& t = tool(row);
    if (t.library >= 0) { g_state.item = static_cast<size_t>(t.library); g_state.ext = t.ext; }
    if (t.kind != ToolKind::Turn && (g_state.field == Edit::Reach || g_state.field == Edit::Angle)) g_state.field = Edit::Length;
}

void show_item(size_t idx) noexcept {
    g_state.item = idx;
    if (const Item* it = library().item(idx)) g_state.ext = it->ext;
}

// The next tool of another maker or another kind, or simply the next one.
void step_item(const char* what, int by) noexcept {
    const size_t n = library().count();
    if (n == 0) return;
    const Item* now = library().item(g_state.item);
    size_t i = g_state.item;
    for (size_t k = 0; k < n; ++k) {
        i = by > 0 ? (i + 1) % n : (i + n - 1) % n;
        const Item* it = library().item(i);
        if (*what == 'i' || (*what == 'm' && strcmp(it->maker, now->maker) != 0) || (*what == 'k' && it->kind != now->kind)) break;
    }
    show_item(i);
}

// The fifth size: the end radius of a mill, the width of a grooving insert, or how high
// the point of a threading one is.
bool has_extra(const cnc::offsets::ToolOffset& t) noexcept {
    return t.kind == ToolKind::Mill || (t.kind == ToolKind::Turn && (t.insert == 'G' || t.insert == 'E'));
}
float extra(const cnc::offsets::ToolOffset& t) noexcept { return t.kind == ToolKind::Turn ? t.width : t.corner; }

void change_value(double by) noexcept {
    auto& table = cnc::offsets::g_service;
    const size_t row = g_state.tool;
    const auto t = tool(row);
    const bool turn = t.kind == ToolKind::Turn;
    if (program_running()) { say("Stop the program first"); return; }
    if (!turn && (g_state.field == Edit::Reach || g_state.field == Edit::Angle)) { say("Only a turning tool has this"); return; }
    if (g_state.field == Edit::Angle) {
        const int32_t n = steps();
        if (n == 0) { say("This spindle cannot be locked"); return; }
        const int32_t one = 360'000 / n;
        (void)table.set_tool_kind(row, t.kind, (t.angle_mdeg + (by > 0 ? one : 360'000 - one)) % 360'000, nullptr);
        return;
    }
    if (g_state.field == Edit::Extra) {
        const float v = extra(t) + static_cast<float>(by);
        if (v < 0.0f || (!turn && v > t.radius)) { say(v < 0.0f ? "This must not be negative" : "Not more than the radius"); return; }
        (void)table.set_tool_shape(row, turn ? t.corner : v, turn ? v : t.width);
        say("");
        return;
    }
    float length = t.length, radius = t.radius, reach = t.length_x;
    float& f = g_state.field == Edit::Length ? length : g_state.field == Edit::Radius ? radius : reach;
    f += static_cast<float>(by);
    if (radius < 0.0f || reach < 0.0f) { say("This must not be negative"); return; }
    (void)table.set_tool_value(row, length, radius, t.wear);
    (void)table.set_tool_length_vec(row, reach, t.length_y, length);
    (void)table.set_tool_measured(row, false);
    say("");
}

// The tool that belongs in pocket `n` of the page, 0 = there is no such pocket. Without a
// changer: the lines of the tool table.
uint16_t in_pocket(size_t n) noexcept {
    if (!machine::toolchanger::g_service.present()) return n < kTools ? static_cast<uint16_t>(n + 1) : 0;
    const auto* pod = machine::toolpods::g_service.pod(machine::toolpods::g_service.changer().pod);
    const uint16_t t = pod && n < pod->station_count ? pod->stations[n].virtual_tool : 0;
    return t <= kTools ? t : 0;
}

const char* side_name(const cnc::offsets::ToolOffset& t) noexcept { return t.kind == ToolKind::Turn ? "REACH" : "RADIUS"; }

void change_life(int by) noexcept {
    const auto t = tool(g_state.tool);
    if (t.kind == ToolKind::Probe || t.kind == ToolKind::Master) { say("It does not cut, so it does not wear"); return; }
    if (g_state.life != 0 && t.limit_h == 0) { say("Set the hours first: the wear is what is gone by then"); return; }
    int v[3] = {t.limit_h, t.side_um, t.length_um};
    v[g_state.life] += by;
    if (v[0] < 0) v[0] = 0;
    if (!machine::toollife::g_service.set(g_state.tool, static_cast<uint16_t>(v[0]), static_cast<int16_t>(v[1]), static_cast<int16_t>(v[2]))) {
        say("Not more than 999 hours, or 500 um");
        return;
    }
    say(g_state.life != 0 && v[g_state.life] > 0 ? "Mind the sign: a tool that wears gets smaller, so minus" : "");
}

void set_kind(ToolKind kind) noexcept {
    auto& table = cnc::offsets::g_service;
    const auto t = tool(g_state.tool);
    if (program_running()) { say("Stop the program first"); return; }
    (void)table.set_tool_kind(g_state.tool, kind, kind == ToolKind::Turn ? t.angle_mdeg : 0, nullptr);
    if (kind != ToolKind::Turn) {
        (void)table.set_tool_length_vec(g_state.tool, 0.0f, 0.0f, t.length);
        g_state.field = Edit::Length;
    }
    say("");
}

void put_in() noexcept {
    if (program_running()) { say("Stop the program first"); return; }
    const Item* it = library().item(g_state.item);
    if (const char* why = machine::toollibrary::g_service.load(g_state.tool, g_state.item, g_state.ext)) {
        char msg[64];
        k_snprintf(msg, sizeof(msg), "Not changed: %s", why);
        say(msg);
        return;
    }
    char msg[64];
    k_snprintf(msg, sizeof(msg), "T%u is %s. MEASURE it before use", static_cast<unsigned>(g_state.tool + 1), it->code);
    say(msg);
}

void save() noexcept {
    say(operator_api::save_setup() ? "Tool table saved in setup.cfg; SERVICE, LOAD SETUP reads it"
                                   : "NOT SAVED: no card, or it is full");
}

void turn_table(bool clockwise) noexcept {
    const motion::Axis* t = table_axis();
    if (!t) { say("This table cannot turn"); return; }
    char line[24];
    k_snprintf(line, sizeof(line), "G97 M%d S%ld P2", clockwise ? 3 : 4, static_cast<long>(g_state.rpm));
    (void)run(line);
}

void answer(const char* why, const char* done) noexcept {
    if (!why) { say(done); return; }
    char msg[64];
    k_snprintf(msg, sizeof(msg), "Not done: %s", why);
    say(msg);
}

bool starts(const char* s, const char* with, const char*& rest) noexcept {
    const size_t n = strlen(with);
    if (strncmp(s, with, n) != 0) return false;
    rest = s + n;
    return true;
}

double number(const char* s) noexcept {
    size_t at = 0;
    return kernel::util::parse_double_at(s, at);
}

void row_text(size_t row, char* out, size_t size) noexcept {
    if (row >= kTools) { out[0] = '\0'; return; }
    const auto& t = tool(row);
    char name[17];
    kernel::util::safe_strcpy(name, t.name, sizeof(name));
    const bool turn = t.kind == ToolKind::Turn;
    char reach[12] = "", angle[8] = "";
    if (turn) {
        k_snprintf(reach, sizeof(reach), "%.4f", static_cast<double>(t.length_x));
        k_snprintf(angle, sizeof(angle), "%.1f", t.angle_mdeg / 1000.0);
    }
    k_snprintf(out, size, "T%-3u%-16s%10.4f%9.4f%9s%7s %s", static_cast<unsigned>(row + 1), name,
               static_cast<double>(t.length), static_cast<double>(t.radius), reach, angle, t.measured ? "YES" : "NO");
}

} // namespace

void action(const char* verb) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    auto& s = g_state;
    auto& changer = machine::toolchanger::g_service;
    const char* rest = "";
    if (starts(verb, "select:", rest)) {
        pick(s.page * kRows + static_cast<size_t>(rest[0] - '0'));
        say("");
    } else if (strcmp(verb, "page:next") == 0) {
        if ((s.page + 1) * kRows < kTools) ++s.page;
    } else if (strcmp(verb, "page:prev") == 0) {
        if (s.page > 0) --s.page;
    } else if (starts(verb, "field:", rest)) {
        if (rest[0] < '0' || rest[0] > '4') return;
        if (rest[0] == '4' && !has_extra(tool(s.tool))) { say("This tool has no such size"); return; }
        if ((rest[0] == '2' || rest[0] == '3') && tool(s.tool).kind != ToolKind::Turn) { say("Only a turning tool has this"); return; }
        s.field = static_cast<Edit>(rest[0] - '0');
    } else if (starts(verb, "value:", rest)) {
        change_value(number(rest));
    } else if (starts(verb, "kind:", rest)) {
        if (rest[0] >= '0' && rest[0] <= '3') set_kind(static_cast<ToolKind>(rest[0] - '0'));
    } else if (starts(verb, "item:", rest)) {
        if (rest[0] == 'i' || rest[0] == 'm' || rest[0] == 'k') step_item(rest, rest[1] == '+' ? 1 : -1);
    } else if (starts(verb, "ext:", rest)) {
        s.ext = static_cast<uint8_t>(number(rest));
    } else if (strcmp(verb, "load") == 0) {
        put_in();
    } else if (strcmp(verb, "save") == 0) {
        save();
    } else if (strcmp(verb, "change") == 0) {
        if (!changer.present()) { say("No tool changer: use OFFSETS, CHANGE TOOL"); return; }
        if (changer.known() && changer.tool() == s.tool + 1) { say("This tool is in the spindle already"); return; }
        (void)bring(s.tool);
    } else if (strcmp(verb, "measure") == 0 || strcmp(verb, "check") == 0) {
        if (!machine::toolsetter::g_service.present()) { say("No tool setter on this machine"); return; }
        // CHECK has no wear of its own: it compares everything.
        const bool m37 = verb[0] == 'm';
        char line[12];
        k_snprintf(line, sizeof(line), "M%u P%u", m37 ? 37u : 38u, static_cast<unsigned>(!m37 && s.job == 5 ? 0 : s.job));
        if (bring(s.tool)) (void)run(line);
    } else if (starts(verb, "pocket:", rest)) {
        const uint16_t t = in_pocket(static_cast<size_t>(number(rest)));
        if (t == 0) return;
        pick(t - 1u);
        say("");
    } else if (starts(verb, "life_field:", rest)) {
        if (rest[0] >= '0' && rest[0] <= '2') s.life = static_cast<uint8_t>(rest[0] - '0');
    } else if (starts(verb, "life:", rest)) {
        change_life(static_cast<int>(number(rest)));
    } else if (strcmp(verb, "renew") == 0) {
        if (program_running()) { say("Stop the program first"); return; }
        machine::toollife::g_service.renew(s.tool);
        char msg[64];
        k_snprintf(msg, sizeof(msg), "T%u starts at 0 hours. MEASURE it before use", static_cast<unsigned>(s.tool + 1));
        say(msg);
    } else if (strcmp(verb, "fetch") == 0) {
        if (!changer.present()) { say("No tool changer: use OFFSETS, CHANGE TOOL"); return; }
        char line[12];
        k_snprintf(line, sizeof(line), "T%u", static_cast<unsigned>(s.tool + 1));
        (void)run(line);
    } else if (strcmp(verb, "wear") == 0) {
        if (!machine::toolsetter::g_service.present()) { say("No tool setter on this machine"); return; }
        if (bring(s.tool)) (void)run("M37 P5");
    } else if (starts(verb, "job:", rest)) {
        if (rest[0] >= '0' && rest[0] <= '6' && rest[0] != '3') s.job = static_cast<uint8_t>(rest[0] - '0');
    } else if (strcmp(verb, "calibrate") == 0 || strcmp(verb, "height") == 0) {
        if (!machine::toolsetter::g_service.present()) { say("No tool setter on this machine"); return; }
        // Brings the pin first, if the machine has one.
        size_t pin = 0;
        while (pin < kTools && tool(pin).kind != ToolKind::Master) ++pin;
        if (pin == kTools || bring(pin)) (void)run(verb[0] == 'h' ? "M37 P7" : "M37 P3");
    } else if (starts(verb, "target:", rest)) {
        const int n = static_cast<int>(s.target) + static_cast<int>(number(rest));
        s.target = static_cast<uint16_t>(n < 0 ? 0 : n > static_cast<int>(kTools) ? static_cast<int>(kTools) : n);
    } else if (strcmp(verb, "go") == 0) {
        if (!changer.present()) { say("No tool changer: use OFFSETS, CHANGE TOOL"); return; }
        char line[16];
        k_snprintf(line, sizeof(line), "T%u M6", static_cast<unsigned>(s.target));
        (void)run(line);
    } else if (strcmp(verb, "carry_on") == 0) {
        answer(changer.carry_on(), "Going on with the tool change");
    } else if (strcmp(verb, "give_up") == 0) {
        answer(changer.give_up(), "Given up. Park the arm by hand, then say what the spindle holds");
    } else if (strcmp(verb, "declare") == 0) {
        answer(changer.declare(s.target), s.target == 0 ? "The spindle is empty" : "Noted: this tool is in the spindle");
    } else if (starts(verb, "hand:", rest)) {
        if (program_running()) { say("Stop the program first"); return; }
        using Hand = machine::toolchanger::Service::Hand;
        const int n = rest[0] < '0' || rest[0] > '9' ? -1 : static_cast<int>(number(rest));
        if (n < 0 || n >= static_cast<int>(Hand::Count)) return;
        answer(changer.by_hand(static_cast<Hand>(n)), "Moving by hand");
    } else if (starts(verb, "nudge:", rest)) {
        if (program_running()) { say("Stop the program first"); return; }
        answer(changer.nudge(static_cast<float>(number(rest))), "Moving the arm");
    } else if (starts(verb, "teach:", rest)) {
        if (rest[0] < '0' || rest[0] > '2') return;
        if (program_running()) { say("Stop the program first"); return; }
        answer(changer.teach(static_cast<machine::toolchanger::Service::Place>(rest[0] - '0')), "Taken over. SAVE keeps it after power-off");
    } else if (strcmp(verb, "pocket_holds") == 0) {
        if (program_running()) { say("Stop the program first"); return; }
        answer(changer.pocket_holds(s.target), s.target == 0 ? "Noted: this pocket is empty" : "Noted. If it was listed elsewhere, the two have changed places");
    } else if (starts(verb, "lock:", rest)) {
        const int32_t n = steps(), k = static_cast<int32_t>(number(rest));
        if (n == 0) { say("This spindle cannot be locked"); return; }
        if (k >= n) return;
        char line[24];
        k_snprintf(line, sizeof(line), "M19 R%.3f", k * 360.0 / n);
        (void)run(line);
    } else if (strcmp(verb, "lock_tool") == 0) {
        (void)run("M19");
    } else if (strcmp(verb, "unlock") == 0) {
        (void)run("M18");
    } else if (strcmp(verb, "use_angle") == 0) {
        const int32_t at = locked_at();
        const uint16_t t = changer.tool();
        if (at < 0) { say("Lock the spindle first"); return; }
        if (t == 0 || !changer.known() || tool(t - 1u).kind != ToolKind::Turn) { say("There is no turning tool in the spindle"); return; }
        (void)cnc::offsets::g_service.set_tool_kind(t - 1u, ToolKind::Turn, at, nullptr);
        char msg[64];
        k_snprintf(msg, sizeof(msg), "T%u now cuts at %.1f degrees", static_cast<unsigned>(t), at / 1000.0);
        say(msg);
    } else if (starts(verb, "speed:", rest)) {
        const motion::Axis* t = table_axis();
        const int32_t top = t ? t->turn.max_rpm : 0;
        const int32_t n = s.rpm + static_cast<int32_t>(number(rest));
        s.rpm = n > top ? top : n < 10 ? 10 : n;
    } else if (strcmp(verb, "table:cw") == 0 || strcmp(verb, "table:ccw") == 0) {
        turn_table(verb[7] == 'w');
    } else if (strcmp(verb, "table:stop") == 0) {
        // At once and in any mode: MDI would wait for the line before it.
        size_t at = 0;
        if (table_axis(&at) && motion::g_motion.turning(at)) (void)motion::g_motion.set_axis_velocity(at, 0);
        if (program_running()) { operator_api::stop_motion("table stopped on the panel"); say("Stopped"); return; }
        if (operator_api::mode_allows_mdi()) (void)run("M5 P2");
        else say("The table stops. RESET makes it the C axis again");
    }
}

int bind_index(const char* name) noexcept {
    for (int i = 0; i < Row0; ++i) if (strcmp(name, kNames[i]) == 0) return i;
    // row:<n>:name, row:<n>:selected, angle:<n>:name, angle:<n>:on, pot:<n>:name, :selected, :life, :due
    if (strncmp(name, "pot:", 4) == 0) {
        size_t n = 0, i = 4;
        for (; name[i] >= '0' && name[i] <= '9' && n < 100; ++i) n = n * 10 + static_cast<size_t>(name[i] - '0');
        if (i == 4 || n >= kPockets || name[i] != ':') return -1;
        constexpr const char* kOf[4] = {"name", "selected", "life", "due"};
        for (int k = 0; k < 4; ++k) if (strcmp(name + i + 1, kOf[k]) == 0) return Pocket0 + static_cast<int>(n) * 4 + k;
        return -1;
    }
    const bool row = strncmp(name, "row:", 4) == 0;
    if (!row && strncmp(name, "angle:", 6) != 0) return -1;
    const char* p = name + (row ? 4 : 6);
    int n = 0;
    if (*p < '0' || *p > '9') return -1;
    while (*p >= '0' && *p <= '9' && n < 100) n = n * 10 + (*p++ - '0');
    if (*p++ != ':' || n >= static_cast<int>(row ? kRows : kAngles)) return -1;
    const int at = (row ? static_cast<int>(Row0) : static_cast<int>(Angle0)) + n * 2;
    if (strcmp(p, "name") == 0) return at;
    return strcmp(p, row ? "selected" : "on") == 0 ? at + 1 : -1;
}

void text(int bind, char* out, size_t size) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    const auto& s = g_state;
    const auto& t = tool(s.tool);
    const auto& changer = machine::toolchanger::g_service;
    const auto name_of = [&](uint16_t n) {
        if (n == 0) k_snprintf(out, size, "EMPTY");
        else k_snprintf(out, size, "T%u  %s", static_cast<unsigned>(n), n <= kTools ? tool(n - 1u).name : "");
    };
    out[0] = '\0';
    switch (bind) {
        case Selected: k_snprintf(out, size, "T%u  %s", static_cast<unsigned>(s.tool + 1), t.name); return;
        case Detail: {
            const Item* it = t.library < 0 ? nullptr : library().item(static_cast<size_t>(t.library));
            if (t.wear != 0.0f) { k_snprintf(out, size, "WEAR %.4f  %s", static_cast<double>(t.wear), it ? it->code : "entered by hand"); return; }
            if (!it) { k_snprintf(out, size, "%s, entered by hand", kind_name(t.kind)); return; }
            k_snprintf(out, size, "%s %s%s", it->maker, it->code, it->estimated ? ", partly estimated" : "");
            if (t.ext != 0) {
                char ext[24];
                k_snprintf(ext, sizeof(ext), " + %u extension", static_cast<unsigned>(t.ext));
                const size_t n = strlen(out);
                kernel::util::safe_strcpy(out + n, ext, size - n);
            }
            return;
        }
        case Value:
            if (s.field == Edit::Angle) k_snprintf(out, size, "%.1f", t.angle_mdeg / 1000.0);
            else k_snprintf(out, size, "%.4f", static_cast<double>(s.field == Edit::Length ? t.length : s.field == Edit::Radius ? t.radius : s.field == Edit::Extra ? extra(t) : t.length_x));
            return;
        case Item1:
            if (const Item* it = library().item(s.item)) k_snprintf(out, size, "%s  %s", it->maker, it->code);
            else k_snprintf(out, size, "No tool library");
            return;
        case Item2:
            if (const Item* it = library().item(s.item)) {
                const double l = static_cast<double>(it->length) + s.ext;
                if (it->kind == ToolKind::Turn) {
                    k_snprintf(out, size, "%s  H %.1f  X %.1f  INSERT %c  NOSE %.1f%s", it->name, l,
                               static_cast<double>(it->reach), it->insert, static_cast<double>(it->radius), it->estimated ? "  EST" : "");
                } else {
                    k_snprintf(out, size, "%s  H %.1f  DIAMETER %.1f%s", it->name, l, static_cast<double>(it->radius) * 2.0, it->estimated ? "  EST" : "");
                }
            }
            return;
        case Extra:
            k_snprintf(out, size, "%s", t.kind != ToolKind::Turn ? "END RAD" : t.insert == 'E' ? "POINT Z" : "WIDTH");
            return;
        case Message: {
            if (!s.ran) { kernel::util::safe_strcpy(out, s.message, size); return; }
            const auto mdi = cnc::mdi::g_service.snapshot();
            const char* what = machine::toolsetter::g_service.busy() ? machine::toolsetter::g_service.message() : mdi.message;
            k_snprintf(out, size, "%s: %s", mdi.last, what);
            return;
        }
        case InSpindle:
            if (!changer.present()) name_of(static_cast<uint16_t>(program().active_tool + 1));
            else if (changer.known()) name_of(changer.tool());
            else k_snprintf(out, size, "UNKNOWN");
            return;
        case Page: k_snprintf(out, size, "%u / %u", static_cast<unsigned>(s.page + 1), static_cast<unsigned>((kTools + kRows - 1) / kRows)); return;
        case Target: k_snprintf(out, size, "T%u", static_cast<unsigned>(s.target)); return;
        case TargetName: name_of(s.target); return;
        case Changer:
            if (!changer.present()) k_snprintf(out, size, "NO TOOL CHANGER");
            else if (!changer.known() && !changer.busy()) {
                if (changer.last() != 0) k_snprintf(out, size, "WHICH TOOL IS IN THE SPINDLE? LAST IT WAS T%u", static_cast<unsigned>(changer.last()));
                else k_snprintf(out, size, "SAY WHICH TOOL IS IN THE SPINDLE");
            }
            else k_snprintf(out, size, "%s", !changer.busy() ? "READY" : changer.state() == machine::toolchanger::State::Working ? "CHANGING" : "STOPPED PART WAY");
            return;
        case Step:
            if (changer.busy()) k_snprintf(out, size, "%u OF %u", static_cast<unsigned>(changer.step() + 1), static_cast<unsigned>(changer.steps()));
            else k_snprintf(out, size, "---");
            return;
        case StepText: k_snprintf(out, size, "%s", changer.busy() ? changer.step_text() : "---"); return;
        case Problem: k_snprintf(out, size, "%s", changer.problem()[0] ? changer.problem() : "---"); return;
        case Lock: {
            const int32_t at = locked_at();
            const motion::Axis* a = spindle();
            const auto& ring = machine::spindlelock::g_service;
            using RingState = machine::spindlelock::State;
            if (steps() == 0) k_snprintf(out, size, "THIS SPINDLE CANNOT BE LOCKED");
            else if (ring.present() && ring.state() == RingState::Failed) k_snprintf(out, size, "LOCK FAULT: %s", ring.problem());
            else if (ring.present() && ring.state() == RingState::Pressing) k_snprintf(out, size, "LOCKING");
            else if (ring.present() && ring.state() == RingState::Lifting) k_snprintf(out, size, "UNLOCKING");
            else if (at >= 0) k_snprintf(out, size, "%s AT %.1f", ring.present() && !ring.locked() ? "HELD BY THE MOTOR" : "LOCKED", at / 1000.0);
            else k_snprintf(out, size, "%s", a->target_velocity != 0 ? "TURNING" : "FREE");
            return;
        }
        case Table: {
            size_t at = 0;
            const motion::Axis* a = table_axis(&at);
            if (!a) k_snprintf(out, size, "THIS TABLE CANNOT TURN");
            else if (!motion::g_motion.turning(at)) k_snprintf(out, size, "C AXIS  %.4f", motion::g_motion.shown_position(at) / static_cast<double>(motion::COUNTS_PER_UNIT));
            else k_snprintf(out, size, "TURNING  %ld RPM", static_cast<long>(a->target_velocity));
            return;
        }
        case Speed: k_snprintf(out, size, "%ld", static_cast<long>(s.rpm)); return;
        case Modes: {
            const auto p = program();
            if (p.css) k_snprintf(out, size, "G96  %.0f m/min", static_cast<double>(p.css_speed));
            else k_snprintf(out, size, "G97  rpm");
            return;
        }
        case Feed: {
            const auto p = program();
            if (p.per_rev) k_snprintf(out, size, "G95  %.3f mm per turn", static_cast<double>(p.feed_rate));
            else k_snprintf(out, size, "G94  %lu mm/min", static_cast<unsigned long>(p.feed));
            return;
        }
        case Limit: {
            const auto p = program();
            const motion::Axis* a = table_axis();
            k_snprintf(out, size, "%ld RPM", static_cast<long>(p.rpm_limit > 0 ? p.rpm_limit : a ? a->turn.max_rpm : 0));
            return;
        }
        case Setter: {
            const auto& m = machine::toolsetter::g_service;
            k_snprintf(out, size, "%s", !m.present() ? "NO TOOL SETTER" : m.message()[0] ? m.message() : "READY");
            return;
        }
        case ByHand:
            if (!changer.present()) { k_snprintf(out, size, "---"); return; }
            k_snprintf(out, size, "C4 %s  ARM %.2f %s  F %s R %s  %s", changer.in_line() ? "IN" : "OUT", static_cast<double>(changer.arm()),
                       changer.arm_up() ? "UP" : changer.arm_locked() ? "DOWN, LOCKED" : "NOT LOCKED", changer.screen_state(false), changer.screen_state(true), changer.clamp_open() ? "LOOSE" : "CLAMPED");
            return;
        case ArmAngle:
        case ArmPark:
        case ArmGrip:
        case ArmSwap: {
            if (!changer.present()) { k_snprintf(out, size, "---"); return; }
            const auto& c = machine::toolpods::g_service.changer();
            k_snprintf(out, size, "%.4f", static_cast<double>(bind == ArmAngle ? changer.arm() : bind == ArmPark ? c.park : bind == ArmGrip ? c.grip : c.swap));
            return;
        }
        case Pocket: {
            const uint16_t n = changer.pocket_tool();
            if (!changer.present()) k_snprintf(out, size, "---");
            else if (n == 0) {
                const uint16_t w = changer.beside(changer.pocket());
                if (w != 0) k_snprintf(out, size, "POCKET %u  STAYS EMPTY BESIDE T%u", static_cast<unsigned>(changer.pocket()), static_cast<unsigned>(w));
                else k_snprintf(out, size, "POCKET %u  EMPTY", static_cast<unsigned>(changer.pocket()));
            }
            else if (n == changer.tool() && changer.known()) k_snprintf(out, size, "POCKET %u  EMPTY, FOR T%u", static_cast<unsigned>(changer.pocket()), static_cast<unsigned>(n));
            else k_snprintf(out, size, "POCKET %u  T%u  %s", static_cast<unsigned>(changer.pocket()), static_cast<unsigned>(n), n >= 1 && n <= kTools ? tool(n - 1u).name : "");
            return;
        }
        case LifeUsed: {
            const double h = t.used_s / 3600.0;
            if (t.kind == ToolKind::Probe || t.kind == ToolKind::Master) { k_snprintf(out, size, "IT DOES NOT CUT, SO IT DOES NOT WEAR"); return; }
            if (t.limit_h == 0) { k_snprintf(out, size, "HAS CUT %.2f H, NO LIMIT SET", h); return; }
            k_snprintf(out, size, "HAS CUT %.2f OF %u H   %s %+.3f  LENGTH %+.3f", h, static_cast<unsigned>(t.limit_h), side_name(t),
                       static_cast<double>(t.aged_side), static_cast<double>(t.aged_length));
            return;
        }
        case LifeLimit: k_snprintf(out, size, t.limit_h == 0 ? "HOURS OFF" : "HOURS %u", static_cast<unsigned>(t.limit_h)); return;
        case LifeSide: k_snprintf(out, size, "%s %+d um", side_name(t), static_cast<int>(t.side_um)); return;
        case LifeLength: k_snprintf(out, size, "LENGTH %+d um", static_cast<int>(t.length_um)); return;
        default: break;
    }
    if (bind >= Pocket0) {
        const size_t n = static_cast<size_t>(bind - Pocket0) / 4;
        const uint16_t held = in_pocket(n);
        if (held == 0) {
            const auto* pod = changer.present() ? machine::toolpods::g_service.pod(machine::toolpods::g_service.changer().pod) : nullptr;
            if (!pod || n >= pod->station_count || (bind - Pocket0) % 4 != 0) return;
            const char mark = changer.pocket() == n + 1 ? '>' : ' ';
            if (const uint16_t w = changer.beside(n + 1)) k_snprintf(out, size, "%2u%c BESIDE T%u", static_cast<unsigned>(n + 1), mark, static_cast<unsigned>(w));
            else k_snprintf(out, size, "%2u%c EMPTY", static_cast<unsigned>(n + 1), mark);
            return;
        }
        const auto& p = tool(held - 1u);
        if ((bind - Pocket0) % 4 == 0) {
            char name[16];
            kernel::util::safe_strcpy(name, p.name, sizeof(name));
            const bool here = changer.present() && changer.known() && changer.tool() == held;
            k_snprintf(out, size, "%2u%c T%-3u%s", static_cast<unsigned>(n + 1), here ? '*' : changer.present() && changer.pocket() == n + 1 ? '>' : ' ', static_cast<unsigned>(held), name);
        } else if (p.kind == ToolKind::Probe || p.kind == ToolKind::Master) {
            k_snprintf(out, size, "-");
        } else if (p.limit_h == 0) {
            k_snprintf(out, size, "%u H", static_cast<unsigned>(p.used_s / 3600u));
        } else if (p.due()) {
            k_snprintf(out, size, "CHANGE");
        } else {
            k_snprintf(out, size, "%u %%", static_cast<unsigned>(p.percent()));
        }
        return;
    }
    if (bind < Row0) { k_snprintf(out, size, "%ld", 0L); return; }
    if (bind < Angle0) { row_text(s.page * kRows + static_cast<size_t>(bind - Row0) / 2, out, size); return; }
    const int32_t n = steps(), k = (bind - Angle0) / 2;
    if (k < n) k_snprintf(out, size, "%.1f", k * 360.0 / n);
}

int32_t value(int bind) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    const auto& s = g_state;
    switch (bind) {
        case Field: return static_cast<int32_t>(s.field);
        case Kind: return static_cast<int32_t>(tool(s.tool).kind);
        case Ext: return s.ext;
        case Job: return s.job;
        case LifeField: return s.life;
        case ChangerStopped: return machine::toolchanger::g_service.state() == machine::toolchanger::State::Stopped ? 1 : 0;
        case TableOn: {
            size_t at = 0;
            const motion::Axis* a = table_axis(&at);
            if (!a || !motion::g_motion.turning(at) || a->target_velocity == 0) return 0;
            return a->target_velocity > 0 ? 1 : 2;
        }
        default: break;
    }
    if (bind >= Row0 && bind < Angle0) return (bind - Row0) % 2 == 1 && s.page * kRows + static_cast<size_t>(bind - Row0) / 2 == s.tool ? 1 : 0;
    if (bind >= Pocket0) {
        const uint16_t held = in_pocket(static_cast<size_t>(bind - Pocket0) / 4);
        const int of = (bind - Pocket0) % 4;
        return held == 0 ? 0 : of == 1 ? held == s.tool + 1 : of == 3 ? tool(held - 1u).due() : 0;
    }
    if (bind >= Angle0 && (bind - Angle0) % 2 == 1) {
        const int32_t n = steps(), at = locked_at();
        return n > 0 && at >= 0 && static_cast<int64_t>(at) * n == static_cast<int64_t>((bind - Angle0) / 2) * 360'000 ? 1 : 0;
    }
    return 0;
}

} // namespace kernel::ui::tool_pages
