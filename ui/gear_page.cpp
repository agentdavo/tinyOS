// SPDX-License-Identifier: MIT OR Apache-2.0
#include "gear_page.hpp"

#include "operator_api.hpp"

#include "../cnc/gear.hpp"
#include "../cnc/interpreter.hpp"
#include "../cnc/mdi.hpp"
#include "../cnc/offsets.hpp"
#include "../cnc/programs.hpp"
#include "../miniOS.hpp"
#include "../motion/motion.hpp"
#include "../machine/hobbing.hpp"
#include "../util.hpp"
#include "../util_math.hpp"

#include <cstring>
#ifdef __wasm__
#include "../hal/wasm/gear_load.hpp"
#endif

namespace kernel::ui::gear_page {

namespace {

using cnc::offsets::ToolKind;
using kernel::util::k_snprintf;

constexpr double kPi = 3.14159265358979323846;
constexpr const char* kProgram = "SKIVE.NGC";

enum Bind : int { Selected = 0, Value, Cutter, Check, Tolerance, Lock, Error, Peak, Limit, Spindle, Table, Progress, Message,
                  Code1, Code2, Set0, Set1, Use0, Use1, Hint, Estimate, MotorLoad, Trace, Field0 };
constexpr const char* kNames[] = {"selected", "value", "cutter", "check", "tolerance", "lock", "error", "peak", "limit", "spindle", "table", "progress", "message",
                                  "code1", "code2", "set0", "set1", "use0", "use1", "hint", "estimate", "load", "trace"};
static_assert(sizeof(kNames) / sizeof(kNames[0]) == Field0);
static_assert(Field0 + static_cast<int>(kFields) * 2 == kHobBase);

// The last four belong to the cutter and are kept in the tool table.
enum Id : size_t { Teeth, Hand, Module, Helix, Pressure, Tool, Top, Bottom, Rpm, Feed, Passes, Last, Crown, SyncLimit,
                   CutTeeth, CutModule, CutHelix, CutDiameter };
constexpr size_t kGearFields = CutTeeth;
struct FieldInfo { const char* name; double least, most; int digits; };
constexpr FieldInfo kField[kFields] = {
    {"TEETH OF THE GEAR", 8, 400, 0},  {"HAND: STRAIGHT, LEFT OR RIGHT", -1, 1, 0}, {"NORMAL MODULE, mm", 0.2, 10, 2},
    {"HELIX ANGLE, degrees", 0, 45, 3}, {"PRESSURE ANGLE, degrees", 10, 30, 1}, {"CUTTER, tool number T", 1, 99, 0},
    {"UPPER END OF THE TEETH, Z mm", -500, 500, 2}, {"LOWER END OF THE TEETH, Z mm", -500, 500, 2}, {"SPINDLE, rpm", 10, 12000, 0},
    {"FEED, mm PER TURN OF THE TABLE", 0.01, 5, 2}, {"NUMBER OF PASSES", 1, 50, 0}, {"LAST PASS, mm", 0, 1, 2},
    {"CROWN, um THINNER AT THE ENDS", -100, 100, 1}, {"SYNC LIMIT, um (0 = AUTO)", 0, 200, 1},
    {"CUTTER: TEETH", 8, 200, 0},      {"CUTTER: NORMAL MODULE, mm", 0.2, 10, 2}, {"CUTTER: HELIX, degrees, + IS RIGHT", -45, 45, 3},
    {"CUTTER: DIAMETER OVER THE TIPS, mm", 2, 400, 3},
};
constexpr double kStart[2][kGearFields] = {
    {40, 1, 2, 20, 20, 6, 0, -12, 1200, 0.06, 10, 0.1, 8, 0},                     // outside
    {61, 1, 1, 8, 20, 7, 0, -12, 3000, 0.06, 8, 0.1, 5, 0},                      // inside
};

struct State {
    double   value[2][kGearFields]{};
    bool     use[2] = {true, false};
    bool     filled = false;
    size_t   set = 0;                                        // 0 = teeth outside, 1 = inside
    size_t   field = Teeth;
    char     message[96]{};
};
State g_state;                     // guarded by g_lock
kernel::core::Spinlock g_lock;

void fill() noexcept {
    if (g_state.filled) return;
    for (size_t n = 0; n < 2; ++n) for (size_t i = 0; i < kGearFields; ++i) g_state.value[n][i] = kStart[n][i];
    g_state.filled = true;
}
void say(const char* text) noexcept { kernel::util::safe_strcpy(g_state.message, text, sizeof(g_state.message)); }

const cnc::offsets::ToolOffset& tool(size_t set) noexcept { return cnc::offsets::g_service.tool_offsets()[static_cast<size_t>(g_state.value[set][Tool]) - 1u]; }

double field_value(size_t set, size_t field) noexcept {
    const auto& t = tool(set);
    switch (field) {
        case CutTeeth: return t.teeth;
        case CutModule: return static_cast<double>(t.module);
        case CutHelix: return static_cast<double>(t.helix);
        case CutDiameter: return static_cast<double>(t.radius) * 2.0;
        default: return g_state.value[set][field];
    }
}
double v(size_t field) noexcept { return field_value(g_state.set, field); }
// With its sign, as M86 takes it: a right-handed helix is positive.
double helix(size_t set) noexcept { return g_state.value[set][Hand] * g_state.value[set][Helix]; }

const motion::Axis* table() noexcept {
    for (size_t i = 0; i < motion::MAX_AXES; ++i) if (motion::g_motion.axis(i).turn.max_rpm > 0) return &motion::g_motion.axis(i);
    return nullptr;
}

double crossing(size_t set, const cnc::offsets::ToolOffset& t) noexcept {        // of the axes, degrees
    const double c = static_cast<double>(t.helix), a = set == 1 ? c - helix(set) : c + helix(set);
    return a < 0.0 ? -a : a;
}

// The gear as M86 would take it, with tool `t`. Null, or what is wrong.
const char* plan_with(size_t set, const cnc::offsets::ToolOffset& t, cnc::gear::Gear& g, cnc::gear::Setup& s) noexcept {
    const auto& q = g_state.value[set];
    if (t.kind != ToolKind::Skive) return "this tool is no skiving cutter";
    const double off = q[Module] - static_cast<double>(t.module);
    if (off > 1e-4 || off < -1e-4) return "the cutter has another module";
    if (q[Hand] != 0.0 && q[Helix] == 0.0) return "enter the helix angle";
    if (q[Top] - q[Bottom] < 0.1) return "the upper end must be above the lower";
    g.teeth = static_cast<int>(q[Teeth]) * (set == 1 ? -1 : 1);
    g.module = q[Module];
    g.helix = helix(set) * kPi / 180.0;
    g.pressure = q[Pressure] * kPi / 180.0;
    g.cutter_teeth = t.teeth;
    g.cutter_helix = static_cast<double>(t.helix) * kPi / 180.0;
    g.cutter_radius = static_cast<double>(t.radius);
    if (const char* wrong = cnc::gear::plan(g, -1, s)) return wrong;
    if (q[Last] >= s.depth) return "the last pass is deeper than the teeth";
    const motion::Axis* c = table();
    if (!c) return "this table cannot turn";
    if (q[Rpm] * g.cutter_teeth / g.count() > c->turn.max_rpm) return "the table cannot follow this speed";
    const int32_t spindle = operator_api::spindle_axis_index();
    if (spindle >= 0 && q[Rpm] > motion::g_motion.axis(static_cast<size_t>(spindle)).natural_vmax_cps) return "the spindle is not that fast";
    return nullptr;
}
const char* plan(size_t set, cnc::gear::Gear& g, cnc::gear::Setup& s) noexcept { return plan_with(set, tool(set), g, s); }

// How fast the edges slide down the flanks, m/min: that is what cuts.
double cutting_speed(size_t set) noexcept {
    double sn = 0.0, cs = 1.0;
    kernel::util::math::sincos_d(crossing(set, tool(set)) * kPi / 180.0, sn, cs);
    return kPi * 2.0 * static_cast<double>(tool(set).radius) * g_state.value[set][Rpm] * sn / 1000.0;
}

void lock_code(size_t set, char* out, size_t size) noexcept {
    const auto& q = g_state.value[set];
    char limit[16] = "";
    if (q[SyncLimit] > 0.0) k_snprintf(limit, sizeof(limit), " Q%.1f", q[SyncLimit]);
    k_snprintf(out, size, "M86 I%d K%.3f J%.4f R%.3f%s", static_cast<int>(q[Teeth]) * (set == 1 ? -1 : 1), q[Module], helix(set), q[Pressure], limit);
}
void cut_code(size_t set, char* out, size_t size) noexcept {
    const auto& q = g_state.value[set];
    k_snprintf(out, size, "M87 Z%.3f R%.3f S%d F%.3f P%d I%.3f Q%.1f", q[Bottom], q[Top], static_cast<int>(q[Rpm]), q[Feed],
               static_cast<int>(q[Passes]), q[Last], q[Crown]);
}

// Takes the cutter of the tool table that fits this gear and crosses it nearest to 20
// degrees, which is the middle of what skiving is done at.
void find_cutter() noexcept {
    const auto& all = cnc::offsets::g_service.tool_offsets();
    size_t best = 0;
    double off = 1e9;
    for (size_t i = 0; i < all.size() && i < static_cast<size_t>(kField[Tool].most); ++i) {
        cnc::gear::Gear g{};
        cnc::gear::Setup s{};
        if (plan_with(g_state.set, all[i], g, s)) continue;
        const double d = crossing(g_state.set, all[i]) - 20.0, size = d < 0.0 ? -d : d;
        if (size < off) { off = size; best = i + 1; }
    }
    if (best == 0) { say("No cutter in the tool table fits: enter one, or load it on the TOOLS page"); return; }
    g_state.value[g_state.set][Tool] = static_cast<double>(best);
    char msg[96];
    k_snprintf(msg, sizeof(msg), "T%u fits. The axes cross at %.1f degrees", static_cast<unsigned>(best), crossing(g_state.set, all[best - 1]));
    say(msg);
}

// The cutter's own data, straight into the tool table.
void set_cutter(size_t field, double n) noexcept {
    const auto t = tool(g_state.set);
    const size_t row = static_cast<size_t>(g_state.value[g_state.set][Tool]) - 1u;
    auto& table = cnc::offsets::g_service;
    if (t.kind != ToolKind::Skive) { say("This T is another kind of tool. Press MAKE T A SKIVING CUTTER first"); return; }
    if (cnc::interp::g_runtime.executing(cnc::mdi::Service::channel())) { say("Stop the program first"); return; }
    if (field == CutDiameter) {
        (void)table.set_tool_value(row, t.length, static_cast<float>(n * 0.5), t.wear);
        (void)table.set_tool_measured(row, false);
        say("M37 will measure the diameter before the gear is cut");
        return;
    }
    const auto teeth = static_cast<uint16_t>(field == CutTeeth ? n : t.teeth);
    const double module = field == CutModule ? n : static_cast<double>(t.module), angle = field == CutHelix ? n : static_cast<double>(t.helix);
    (void)table.set_tool_teeth(row, teeth, static_cast<float>(angle), static_cast<float>(module));
    double sn = 0.0, cs = 1.0;
    kernel::util::math::sincos_d(angle * kPi / 180.0, sn, cs);
    (void)table.set_tool_value(row, t.length, static_cast<float>(module * teeth / (2.0 * cs) + 1.25 * module), t.wear);
    (void)table.set_tool_library(row, -1, t.ext, 0);
    (void)table.set_tool_measured(row, false);
    say("The diameter is now that of a standard cutter: correct it if yours differs");
}

void make_cutter() noexcept {
    const auto t = tool(g_state.set);
    const size_t row = static_cast<size_t>(g_state.value[g_state.set][Tool]) - 1u;
    if (t.kind == ToolKind::Skive) { say("It is one already"); return; }
    if (cnc::interp::g_runtime.executing(cnc::mdi::Service::channel())) { say("Stop the program first"); return; }
    (void)cnc::offsets::g_service.set_tool_kind(row, ToolKind::Skive, 0, "SKIVING CUTTER");
    (void)cnc::offsets::g_service.set_tool_teeth(row, 17, 0.0f, static_cast<float>(g_state.value[g_state.set][Module]));
    set_cutter(CutTeeth, 17);
    say("Now enter its teeth, module, helix and diameter");
}

void write() noexcept {
    const size_t channel = cnc::mdi::Service::channel();
    if (cnc::interp::g_runtime.executing(channel)) { say("Stop the program first"); return; }
    if (!g_state.use[0] && !g_state.use[1]) { say("Not written: switch OUTSIDE or INSIDE on"); return; }
    double root[2] = {0.0, 0.0};
    for (size_t n = 0; n < 2; ++n) {
        if (!g_state.use[n]) continue;
        cnc::gear::Gear g{};
        cnc::gear::Setup s{};
        if (const char* wrong = plan(n, g, s)) {
            char msg[96];
            k_snprintf(msg, sizeof(msg), "Not written: %s: %s", n == 1 ? "INSIDE" : "OUTSIDE", wrong);
            say(msg);
            return;
        }
        root[n] = n == 1 ? s.pitch_radius + 1.25 * g.module : s.pitch_radius - 1.25 * g.module;
    }
    if (g_state.use[0] && g_state.use[1] && root[0] - root[1] < 1.0) { say("Not written: no wall is left between the teeth inside and outside"); return; }
    char text[1024];
    size_t used = 0;
    const auto put = [&](const char* line) {
        if (used + strlen(line) + 2 > sizeof(text)) { used = sizeof(text); return; }        // caught below
        while (*line) text[used++] = *line++;
        text[used++] = '\n';
        text[used] = '\0';
    };
    char line[96];
    put("(WRITTEN BY THE PAGE GEAR)");
    put("G21 G90 G17 G94");
    for (size_t n = 0; n < 2; ++n) {
        if (!g_state.use[n]) continue;
        const auto& q = g_state.value[n];
        k_snprintf(line, sizeof(line), "(--- %s: %d TEETH, MODULE %.2f, %s ---)", n == 1 ? "INSIDE" : "OUTSIDE", static_cast<int>(q[Teeth]), q[Module],
                   q[Hand] == 0.0 ? "STRAIGHT" : q[Hand] > 0.0 ? "RIGHT" : "LEFT");
        put(line);
        k_snprintf(line, sizeof(line), "T%d M6", static_cast<int>(q[Tool]));
        put(line);
        put("M37");
        lock_code(n, line, sizeof(line));
        put(line);
        put("M8");
        cut_code(n, line, sizeof(line));
        put(line);
        put("M88");
        put("M9");                                           // the tool setter's laser needs it off
    }
    put("M30");
    if (!cnc::programs::g_store.write_program(kProgram, text) || !operator_api::select_program_by_name(channel, kProgram)) {
        say("Not written: the program store does not take it");
        return;
    }
    say("SKIVE.NGC is selected: look at it, then MODE AUTO, CYCLE START");
}

// Millionths of 6 degrees as an error at the pitch circle and as an angle.
void show_error(int32_t units, char* out, size_t size) noexcept {
    const auto& g = cnc::interp::g_runtime.gear(cnc::mdi::Service::channel());
    const double um = units * 6e-6 * kPi / 180.0 * g.setup.pitch_radius * 1000.0;
    k_snprintf(out, size, "%.2f um   %.2f arcsec", um, units * 6e-6 * 3600.0);
}

// The angle of an axis from the ring on it, from its motor if there is none.
void show_angle(const motion::Axis& a, char* out, size_t size) noexcept {
    double turns = 0.0;
    if (a.ring.fitted()) {
        if (!a.ring.good()) { k_snprintf(out, size, "NO ANSWER"); return; }
        const int64_t whole = 1ll << a.ring.bits;
        turns = static_cast<double>(((a.ring.counts % whole) + whole) % whole) / static_cast<double>(whole);
    } else if (a.drive) {
        constexpr int64_t kTurn = 60'000'000;
        const int64_t unit = a.turn.unit != 0 && a.drive->units_per_rev != 0 ? static_cast<int64_t>(a.drive->units_per_rev) * 1'000'000 : kTurn;
        const int64_t at = a.drive->fine_position() % unit;
        turns = static_cast<double>(at < 0 ? at + unit : at) / static_cast<double>(unit);
    }
    k_snprintf(out, size, "%.4f%s", turns * 360.0, a.ring.fitted() ? "" : "  MOTOR");
}

// Dedicated hob editor. Only the encoder readouts are shared with skiving.
namespace hob {
enum Field : size_t { Work, Mod, Beta, Starts, Vc, Rough, Finish, LimitUm, Count };
constexpr FieldInfo fields[Count] = {
    {"WORK TEETH  18 TO 32", 18, 32, 0}, {"NORMAL MODULE  0.50 TO 2.00", .5, cnc::gear::kHobMaxModule, 2},
    {"HELIX DEG  -10 LEFT TO +10 RIGHT", -10, 10, 2}, {"RH THREAD STARTS  1 OR 2", 1, 2, 0},
    {"CUTTING SPEED  10 TO 47.1 m/min", 10, 47.1, 1}, {"ROUGH  0.05 TO 1 mm/WORK REV", .05, 1, 2},
    {"FINISH  0.05 TO 1 mm/WORK REV", .05, 1, 2}, {"PHASE LIMIT  0.5 TO 200 um", .5, 200, 1}
};
struct Editor {
    double q[Count] = {20, 2, 0, 1, 34, .50, .30, 10};
    size_t field = Work;
    const char* message = "";
};
Editor editor;
enum Readout { Name, Current, Blank, Motion, Speed, Times, Rates, Ratio, First, Second, Status, FieldBase };
constexpr const char* names[] = {"name", "current", "blank", "motion", "speed", "times", "rates", "ratio", "first", "second", "status"};
static_assert(sizeof(names) / sizeof(names[0]) == FieldBase);
static_assert(kHobBase + FieldBase + 2*Count == kBinds);

struct Job {
    cnc::gear::Gear g{};
    cnc::gear::Setup s{};
    int rpm = 0;
    double table_rpm = 0;
    const char* plan() noexcept {
        const auto& q = editor.q;
        g.teeth = static_cast<int>(q[Work]);
        g.module = q[Mod];
        g.helix = q[Beta] * (kPi / 180);
        g.pressure = 20 * (kPi / 180);
        if (const char* why = cnc::gear::plan_hob(g, q[Starts], s)) return why;
        rpm = static_cast<int>(1000*q[Vc] / (kPi*cnc::gear::kHobDiameter) + .5);
        table_rpm = rpm*q[Starts] / g.teeth;
        return nullptr;
    }
    void setup(char* dst, size_t n) const noexcept {
        k_snprintf(dst, n, "M81 I%d K%.2f J%.2f R20 P%d Q%.1f", g.teeth, g.module, editor.q[Beta], g.cutter_teeth, editor.q[LimitUm]);
    }
    void cut(char* dst, size_t n) const noexcept {
        k_snprintf(dst, n, "M82 Z-2 R2 S%d F%.2f J%.2f I0.020", rpm, editor.q[Rough], editor.q[Finish]);
    }
};

#ifndef __wasm__
const char* hold() noexcept {
    const int i = operator_api::spindle_axis_index();
    return machine::hobbing::mapping(i < 0 ? nullptr : &motion::g_motion.axis(i), table());
}
#endif

void write() noexcept {
#ifndef __wasm__
    if (const char* why = hold()) { editor.message = why; return; }
#endif
    const size_t ch = cnc::mdi::Service::channel();
    if (cnc::interp::g_runtime.executing(ch)) { editor.message = "Stop the program first"; return; }
    Job job;
    if (const char* why = job.plan()) { editor.message = why; return; }
    char a[80], b[80], program[320];
    job.setup(a, sizeof(a));
    job.cut(b, sizeof(b));
#ifdef __wasm__
    k_snprintf(program, sizeof(program),
               "(SIM ONLY - 50 OD 22 BORE RH HOB)\nM85 P1\nG90 G21 G54 G94 G49 G80\nM5\nG28\nT18 M6\nM18\n%s\n%s\nM83\nG28\nM30\n", a, b);
    editor.message = cnc::programs::g_store.write_program("HOB.NGC", program) && operator_api::select_program_by_name(ch, "HOB.NGC")
        ? "HOB.NGC selected for simulation. Review before starting." : "Cannot write or select HOB.NGC";
#else
    const auto& p = machine::hobbing::setup;
    if (ch != 0 || job.g.teeth != 20 || job.g.module != 2 || job.g.helix != 0 || job.g.cutter_teeth != 1 ||
        job.rpm != p.rpm || editor.q[Rough] != p.rough || editor.q[Finish] != p.finish || editor.q[LimitUm] != p.phase_um) {
        editor.message = "Job differs from qualified first article";
        return;
    }
    k_snprintf(program, sizeof(program),
               "(PRESTAGED T18 - VERIFY G54 BLANK CENTRE)\nG90 G21 G54 G94 G49 G80\n%s\n%s\nM83\nM30\n", a, b);
    editor.message = cnc::programs::g_store.write_program("HOBRUN.NGC", program)
        ? "HOBRUN.NGC saved for review" : "Cannot write HOBRUN.NGC";
#endif
}

void action(const char* verb) noexcept {
    auto& e = editor;
    size_t at = 0;
    if (strncmp(verb, "field:", 6) == 0 && verb[6] >= '0' && verb[6] < '0' + Count && !verb[7]) {
        e.field = static_cast<size_t>(verb[6] - '0');
    } else if (strncmp(verb, "step:", 5) == 0) {
        const auto& f = fields[e.field];
        const double scale = f.digits == 2 ? 100 : f.digits == 1 ? 10 : 1;
        const double sum = e.q[e.field] * scale + kernel::util::parse_double_at(verb + 5, at);
        const double n = static_cast<int>(sum + (sum < 0 ? -.5 : .5)) / scale;
        e.q[e.field] = n < f.least ? f.least : n > f.most ? f.most : n;
        e.message = "Settings changed. Write again to update HOB.NGC.";
    } else if (strcmp(verb, "write") == 0) write();
    else if (strcmp(verb, "spur") == 0 || strcmp(verb, "helix") == 0) {
        e = Editor{};
        e.q[Beta] = verb[0] == 's' ? 0 : 6;
        e.message = "Example loaded. Write to update HOB.NGC.";
    }
}

void text(int id, char* out, size_t size) noexcept {
    const auto& q = editor.q;
    if (id == Name) { k_snprintf(out, size, "%s", fields[editor.field].name); return; }
    if (id == Status) { k_snprintf(out, size, "%s", editor.message); return; }
    if (id == Current || id >= FieldBase) {
        const size_t i = id == Current ? editor.field : static_cast<size_t>(id - FieldBase) / 2;
        if (i < Count) k_snprintf(out, size, fields[i].digits == 2 ? "%.2f" : fields[i].digits == 1 ? "%.1f" : "%.0f", q[i]);
        return;
    }
    Job j;
    if (const char* why = j.plan()) { k_snprintf(out, size, "%s", why); return; }
    const double pitch = 2*j.s.pitch_radius, travel = 4 + 2*j.s.overrun;
    const auto rate = [&](double f) { return j.table_rpm*f / (1 + f*j.s.turns_per_mm); };
    const double rough = rate(q[Rough]), finish = rate(q[Finish]);
    switch (id) {
        case Blank: k_snprintf(out, size, "BLANK %.3f    PITCH %.3f    ROOT %.3f mm", pitch + 2*j.g.module, pitch, pitch - 2.5*j.g.module); break;
        case Motion: k_snprintf(out, size, "A %.3f deg    X %.3f mm    DEPTH %.3f mm", j.s.tilt*180/kPi, j.s.centre, j.s.depth); break;
        case Speed: k_snprintf(out, size, "S %d rpm M4    C %.3f rpm    EDGES %.1f Hz", j.rpm, j.table_rpm, j.rpm*14.0/60); break;
        case Ratio: k_snprintf(out, size, "C/S -%d/%d    C %.5f deg/mm    LEAD %.3f deg", j.g.cutter_teeth, j.g.teeth, 360*j.s.turns_per_mm, j.g.cutter_helix*180/kPi); break;
        case Rates: k_snprintf(out, size, "ROUGH %.3f    FINISH %.3f mm/min    %.0f mm EACH", rough, finish, travel); break;
        case Times: k_snprintf(out, size, "FEED ONLY    %.2f + %.2f = %.2f min", travel/rough, travel/finish, travel/rough + travel/finish); break;
        case First: j.setup(out, size); break;
        case Second: j.cut(out, size); break;
    }
}
} // namespace hob

void show_field(size_t i, char* out, size_t size) noexcept {
    if (i >= CutTeeth && tool(g_state.set).kind != ToolKind::Skive) { k_snprintf(out, size, "---"); return; }
    if (i == Hand) { k_snprintf(out, size, "%s", v(i) == 0.0 ? "STRAIGHT" : v(i) > 0.0 ? "RIGHT" : "LEFT"); return; }
    if (i == Helix && v(Hand) == 0.0) { k_snprintf(out, size, "---"); return; }
    if (i == SyncLimit && v(i) == 0.0) { k_snprintf(out, size, "AUTO"); return; }
    if (kField[i].digits == 0) k_snprintf(out, size, "%d", static_cast<int>(v(i)));
    else if (kField[i].digits == 1) k_snprintf(out, size, "%.1f", v(i));
    else if (kField[i].digits == 2) k_snprintf(out, size, "%.2f", v(i));
    else k_snprintf(out, size, "%.3f", v(i));
}

} // namespace

void action(const char* verb) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    fill();
    if (strncmp(verb, "hob:", 4) == 0) { hob::action(verb + 4); return; }
    auto& s = g_state;
    size_t at = 0;
    if (strncmp(verb, "field:", 6) == 0) {
        const auto n = static_cast<size_t>(kernel::util::parse_double_at(verb + 6, at));
        if (n < kFields) s.field = n;
        say("");
    } else if (strncmp(verb, "step:", 5) == 0) {
        // Steps of the last digit shown, times 1, 10, 100.
        const auto& f = kField[s.field];
        double by = kernel::util::parse_double_at(verb + 5, at), scale = 1.0;
        for (int i = 0; i < f.digits; ++i) scale *= 10.0;
        if (s.field == Hand) by = by > 0 ? 1.0 : -1.0;
        const double sum = v(s.field) * scale + by;
        double n = static_cast<double>(static_cast<int64_t>(sum + (sum < 0 ? -0.5 : 0.5))) / scale;
        n = n < f.least ? f.least : n > f.most ? f.most : n;
        say("");
        if (s.field >= CutTeeth) { set_cutter(s.field, n); return; }
        s.value[s.set][s.field] = n;
        if (s.field == Hand && n != 0.0 && s.value[s.set][Helix] == 0.0) s.value[s.set][Helix] = 15.0;
    } else if (strcmp(verb, "set:0") == 0 || strcmp(verb, "set:1") == 0) {
        s.set = verb[4] == '1' ? 1 : 0;
        say("");
    } else if (strcmp(verb, "use:0") == 0 || strcmp(verb, "use:1") == 0) {
        const size_t n = verb[4] == '1' ? 1 : 0;
        s.use[n] = !s.use[n];
        s.set = n;
        say("");
    } else if (strcmp(verb, "find") == 0) {
        find_cutter();
    } else if (strcmp(verb, "make") == 0) {
        make_cutter();
    } else if (strcmp(verb, "write") == 0) {
        write();
    } else if (strcmp(verb, "clear_peak") == 0) {
        motion::g_motion.clear_sync_peak();
    }
}

int bind_index(const char* name) noexcept {
    if (strncmp(name, "hob:", 4) == 0) {
        name += 4;
        for (int i = 0; i < hob::FieldBase; ++i) if (strcmp(name, hob::names[i]) == 0) return kHobBase + i;
        if (strncmp(name, "field:", 6) || name[6] < '0' || name[6] >= '0' + hob::Count) return -1;
        const int base = kHobBase + hob::FieldBase + 2*(name[6] - '0');
        return strcmp(name+7, ":value") == 0 ? base : strcmp(name+7, ":selected") == 0 ? base+1 : -1;
    }
    for (int i = 0; i < Field0; ++i) if (strcmp(name, kNames[i]) == 0) return i;
    if (strncmp(name, "field:", 6) != 0) return -1;      // field:<n>:value, field:<n>:selected
    int n = 0;
    const char* p = name + 6;
    if (*p < '0' || *p > '9') return -1;
    while (*p >= '0' && *p <= '9' && n < 100) n = n * 10 + (*p++ - '0');
    if (n >= static_cast<int>(kFields)) return -1;
    return strcmp(p, ":value") == 0 ? Field0 + n * 2 : strcmp(p, ":selected") == 0 ? Field0 + n * 2 + 1 : -1;
}

void text(int bind, char* out, size_t size) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    fill();
    out[0] = '\0';
    if (bind >= kHobBase) { hob::text(bind - kHobBase, out, size); return; }
    const auto& link = motion::g_motion.sync_link();
    const auto& state = cnc::interp::g_runtime.gear(cnc::mdi::Service::channel());
    const bool on = link.on.load(std::memory_order_acquire);
    switch (bind) {
        case Selected: k_snprintf(out, size, "%s", kField[g_state.field].name); return;
        case Value: show_field(g_state.field, out, size); return;
        case Cutter: {
            const auto& t = tool(g_state.set);
            k_snprintf(out, size, "T%d  %s%s", static_cast<int>(v(Tool)), t.name[0] ? t.name : "EMPTY",
                       t.kind != ToolKind::Skive ? ": NO SKIVING CUTTER" : t.measured ? "   MEASURED" : "");
            return;
        }
        case Check: {
            cnc::gear::Gear g{};
            cnc::gear::Setup s{};
            if (const char* wrong = plan(g_state.set, g, s)) { k_snprintf(out, size, "NOT POSSIBLE: %s", wrong); return; }
            k_snprintf(out, size, "A %.1f deg    Vc %d m/min    TABLE %d rpm", s.tilt * 180.0 / kPi,
                       static_cast<int>(cutting_speed(g_state.set) + 0.5), static_cast<int>(v(Rpm) * g.cutter_teeth / g.count() + 0.5));
            return;
        }
        case Tolerance: {
            cnc::gear::Gear g{};
            cnc::gear::Setup s{};
            if (plan(g_state.set, g, s)) { k_snprintf(out, size, "---"); return; }
            const auto t = cnc::gear::grade5(g.module, 2.0 * s.pitch_radius, v(Top) - v(Bottom));
            k_snprintf(out, size, "PITCH %.1f   TOTAL %.1f   PROFILE %.1f   LEAD %.1f", t.pitch, t.total_pitch, t.profile, t.lead);
            return;
        }
        case Trace: {
#ifdef __wasm__
            const auto& p = ::hal::wasm::gear_load::model;
            if (p.limit) {
                k_snprintf(out,size,"%s S%.2f C%.2f Nm  DROP %.2f rpm  ERR %.3f um",
                    p.failed ? "LOST" : p.saturated ? "SAT" : p.hob ? "HOB PK" : "SKIVE PK",
                    p.s.peak,p.c.peak,p.s.droop,p.phase_peak*p.radius*2*kPi/60000);
                return;
            }
#endif
#ifndef __wasm__
            if (!state.on) if (const char* why = hob::hold()) { k_snprintf(out, size, "%s", why); return; }
#endif
            k_snprintf(out,size,"S + C LOAD IN %% OF PEAK   /   ERROR AT PITCH CIRCLE");
            return;
        }
        case MotorLoad: {
            // Operator API convention: signed tenths of one percent of peak.
            const auto load = [](const motion::Axis* a, char* dst) {
                if (!a || !a->drive || !a->torque_known.load(std::memory_order_relaxed)) {
                    k_snprintf(dst, 12, "---");
                    return;
                }
                k_snprintf(dst, 12, "%.1f%%", a->actual_torque_permille.load(std::memory_order_relaxed) / 10.0);
            };
            const int32_t i = operator_api::spindle_axis_index();
            char spindle[12], work[12];
            load(i < 0 ? nullptr : &motion::g_motion.axis(static_cast<size_t>(i)), spindle);
            load(table(), work);
            k_snprintf(out, size, "LOAD  S %s  C %s", spindle, work);
            return;
        }
        case Lock: {
            const char* lost = link.lost.load(std::memory_order_acquire);
            if (on) k_snprintf(out, size, "LOCKED  %d : %d", link.den, link.num < 0 ? -link.num : link.num);
            else k_snprintf(out, size, "%s", lost ? lost : "FREE");
            return;
        }
        case Error: if (on) show_error(link.error.load(std::memory_order_relaxed), out, size); else k_snprintf(out, size, "---"); return;
        case Peak: if (state.on) show_error(link.peak.load(std::memory_order_relaxed), out, size); else k_snprintf(out, size, "---"); return;
        case Limit: if (state.on) show_error(state.limit, out, size); else k_snprintf(out, size, "---"); return;
        case Spindle: {
            const int32_t i = operator_api::spindle_axis_index();
            if (i >= 0) show_angle(motion::g_motion.axis(static_cast<size_t>(i)), out, size);
            return;
        }
        case Table: if (const motion::Axis* t = table()) show_angle(*t, out, size); return;
        case Progress:
            if (state.cutting) k_snprintf(out, size, "%s %u OF %u", state.hob ? "HOB" : "SKIVE", static_cast<unsigned>(state.pass < state.passes ? state.pass + 1 : state.passes), static_cast<unsigned>(state.passes));
            else k_snprintf(out, size, "%s", state.on ? (state.hob ? "M81" : "M86") : "---");
            return;
        case Message: kernel::util::safe_strcpy(out, g_state.message, size); return;
        case Code1: lock_code(g_state.set, out, size); return;
        case Code2: cut_code(g_state.set, out, size); return;
        case Use0: k_snprintf(out, size, "%s", g_state.use[0] ? "IN PROGRAM" : "LEFT OUT"); return;
        case Use1: k_snprintf(out, size, "%s", g_state.use[1] ? "IN PROGRAM" : "LEFT OUT"); return;
        case Estimate: {
            cnc::gear::Gear g{};
            cnc::gear::Setup s{};
            if (plan(g_state.set, g, s)) { k_snprintf(out, size, "CHECK CUTTER AND WORK DATA"); return; }
            const double feed = v(Feed) * v(Rpm) * g.cutter_teeth / g.count();
            const double minutes = (v(Top) - v(Bottom) + 2*s.overrun) * v(Passes) / feed;
            k_snprintf(out, size, "C/S %d/%d   PITCH %.2f mm   %.1f mm/min   FEED %.2f min",
                       s.ratio_num, s.ratio_den, 2*s.pitch_radius, feed, minutes);
            return;
        }
        case Hint: {
            cnc::gear::Gear g{};
            cnc::gear::Setup s{};
            if (plan(g_state.set, g, s)) { k_snprintf(out, size, "BLANK ---"); return; }
            const double tip = 2.0 * (s.pitch_radius + (g_state.set == 1 ? -1.0 : 1.0) * g.module);
            k_snprintf(out, size, "%s %.3f   DEPTH %.2f   ROOM BELOW %.1f", g_state.set == 1 ? "BORE OF THE BLANK" : "BLANK OD", tip, s.depth, s.overrun);
            return;
        }
        default: break;
    }
    if (bind >= Field0 && (bind - Field0) % 2 == 0) show_field(static_cast<size_t>(bind - Field0) / 2, out, size);
}

int32_t value(int bind) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    if (bind >= kHobBase) {
        const int i = bind - kHobBase - hob::FieldBase;
        return i >= 0 && i % 2 == 1 && static_cast<size_t>(i / 2) == hob::editor.field;
    }
    if (bind >= Field0 && (bind - Field0) % 2 == 1) return static_cast<size_t>(bind - Field0) / 2 == g_state.field ? 1 : 0;
    if (bind == Set0 || bind == Set1) return g_state.set == static_cast<size_t>(bind - Set0) ? 1 : 0;
    if (bind == Use0 || bind == Use1) return g_state.use[bind - Use0] ? 1 : 0;
    if (bind == Lock) return motion::g_motion.sync_link().on.load(std::memory_order_acquire) ? 1 : 0;
    return 0;
}

} // namespace kernel::ui::gear_page
