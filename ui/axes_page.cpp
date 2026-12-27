// SPDX-License-Identifier: MIT OR Apache-2.0
#include "axes_page.hpp"

#include "operator_api.hpp"

#include "../cnc/interpreter.hpp"
#include "../cnc/mdi.hpp"
#include "../cnc/offsets.hpp"
#include "../cnc/programs.hpp"
#include "../machine/kincal.hpp"
#include "../machine/toolchanger.hpp"
#include "../machine/workprobe.hpp"
#include "../miniOS.hpp"
#include "../motion/motion.hpp"
#include "../util.hpp"
#include "../util_math.hpp"

#include <cstring>

namespace kernel::ui::axes_page {

namespace {

using cnc::offsets::ToolKind;
using kernel::util::k_snprintf;
using machine::kincal::PARAMS;
static_assert(kErrors == PARAMS);

constexpr const char* kProgram = "BALL5X.NGC";

enum Bind : int { Selected = 0, Value, Count, Before, After, Applied, Message, Field0,
                  Pick0 = Field0 + static_cast<int>(kFields),
                  Name0 = Pick0 + static_cast<int>(kFields),
                  Found0 = Name0 + static_cast<int>(kErrors),
                  Active0 = Found0 + static_cast<int>(kErrors),
                  Chart0 = Active0 + static_cast<int>(kErrors),
                  Check = Chart0 + static_cast<int>(kCharts), Drawn, Used, Straight, Note, LeanNote,
                  MoreName0, MoreFound0 = MoreName0 + static_cast<int>(kMore), MoreActive0 = MoreFound0 + static_cast<int>(kMore) };
constexpr const char* kNames[] = {"selected", "value", "count", "before", "after", "applied", "message"};
static_assert(sizeof(kNames) / sizeof(kNames[0]) == Field0);
static_assert(MoreActive0 + static_cast<int>(kMore) == kBinds && kMore == machine::kincal::MORE);

enum Id : size_t { Ball, X, Y, Z, From, To, Tilts, Turns };
struct FieldInfo { const char* name; double least, most; int digits; };
constexpr FieldInfo kField[kFields] = {
    {"DIAMETER OF THE BALL, mm", 5, 100, 4},
    {"X FROM THE MIDDLE OF THE TABLE, mm", -500, 500, 1}, {"Y FROM THE MIDDLE OF THE TABLE, mm", -500, 500, 1},
    {"CENTRE OF THE BALL OVER THE TABLE, mm", 10, 500, 1},
    {"TILT FROM, degrees", -120, 120, 0}, {"TILT TO, degrees", -120, 120, 0},
    {"HOW MANY TILTS", 2, 10, 0}, {"PLACES ROUND THE TABLE AT EACH TILT", 3, 12, 0},
};

struct State {
    double value[kFields] = {20, 135, 0, 100, -60, 30, 4, 6};    // a 20.0000 mm ball is the usual one, on a block near the edge
    size_t field = Ball;
    char   message[96]{};
};
State g_state;                     // guarded by g_lock
kernel::core::Spinlock g_lock;

auto& cal() noexcept { return machine::kincal::g_service; }
void say(const char* text) noexcept { kernel::util::safe_strcpy(g_state.message, text, sizeof(g_state.message)); }

size_t probe_row() noexcept {
    const auto& changer = machine::toolchanger::g_service;
    const auto& probe = machine::workprobe::g_service;
    if (changer.present() && changer.known() && changer.tool() != 0 && probe.is_probe(changer.tool() - 1u)) return changer.tool() - 1u;
    const auto& all = cnc::offsets::g_service.tool_offsets();
    for (size_t i = 0; i < all.size(); ++i) if (all[i].kind == ToolKind::Probe) return i;
    return SIZE_MAX;
}

void write() noexcept {
    const auto& v = g_state.value;
    const size_t channel = cnc::mdi::Service::channel(), row = probe_row();
    const int tilts = static_cast<int>(v[Tilts]), places = static_cast<int>(v[Turns]);
    if (!cal().present()) { say("Not written: this machine has no two rotary axes under its table"); return; }
    if (!machine::workprobe::g_service.present() || row == SIZE_MAX) { say("Not written: no row of the tool table is a probe"); return; }
    if (cnc::interp::g_runtime.executing(channel)) { say("Stop the program first"); return; }
    if (v[To] - v[From] < 20.0) { say("Not written: the tilts must be at least 20 degrees apart"); return; }
    if (v[X] * v[X] + v[Y] * v[Y] < 400.0) { say("Not written: the ball must stand 20 mm or more from the middle"); return; }
    if (tilts * places + 2 * (tilts - 1) > static_cast<int>(machine::kincal::Service::MAX_POSES)) { say("Not written: that is more than 60 positions"); return; }
    static char text[8192];                                     // guarded by g_lock
    size_t used = 0;
    const auto put = [&](const char* line) {
        if (used + strlen(line) + 2 > sizeof(text)) { used = sizeof(text); return; }
        while (*line) text[used++] = *line++;
        text[used++] = '\n';
        text[used] = '\0';
    };
    char line[96];
    put("(WRITTEN BY THE PAGE 5-AXIS)");
    put("(THE BALL STANDS ON THE TABLE, THE PROBE IS CALIBRATED, THE MACHINE IS WARM)");
    put("G21 G90 G17 G94");
    k_snprintf(line, sizeof(line), "T%u M6", static_cast<unsigned>(row + 1)); put(line);
    k_snprintf(line, sizeof(line), "G43 H%u", static_cast<unsigned>(row + 1)); put(line);
    put("G65 P9832");
    k_snprintf(line, sizeof(line), "G65 P9881 D%.4f X%.3f Y%.3f Z%.3f", v[Ball], v[X], v[Y], v[Z]); put(line);
    const double tilt = (v[To] - v[From]) / (tilts - 1), step = 360.0 / places;
    const auto pose = [&](double a, double c, const char* cycle) {
        put("G91 G28 Z0");
        k_snprintf(line, sizeof(line), "G90 G53 G0 %c%.3f %c%.3f", cal().letter(0), a, cal().letter(1), c);
        put(line);
        put(cycle);
    };
    for (int i = 0; i < tilts; ++i) {
        // Every other tilt runs back, so the table never has to unwind, and half a step
        // further round, so that twice as many places are seen.
        const bool back = (i & 1) != 0;
        for (int k = 0; k < places; ++k) pose(v[From] + tilt * i, step * (back ? places - 1 - k + 0.5 : k), "G65 P9880 K1");
        // Between two tilts two places that only check the result.
        if (i + 1 < tilts) for (int k = 0; k < 2; ++k) pose(v[From] + tilt * (i + 0.5), step * (((back ? k : 1 - k) * (places / 2)) + 0.25), "G65 P9880 K2 (only to check)");
    }
    put("G91 G28 Z0");
    put("G90");
    put("G65 P9833");
    k_snprintf(line, sizeof(line), "G53 G0 %c0 %c0", cal().letter(0), cal().letter(1)); put(line);
    put("G65 P9882");
    put("M30");
    if (used >= sizeof(text) || !cnc::programs::g_store.write_program(kProgram, text) || !operator_api::select_program_by_name(channel, kProgram)) {
        say("Not written: the program store does not take it");
        return;
    }
    say("BALL5X.NGC is selected: look at it, then MODE AUTO, CYCLE START");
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

bool is_angle(size_t i) noexcept { return i >= machine::kincal::SquareXY || (i & 2u) != 0; }

void show_error(size_t i, double v, double sure, char* out, size_t size) noexcept {
    const bool angle = is_angle(i);
    const double by = angle ? 1e6 : 1e3;
    if (sure > 0.0) k_snprintf(out, size, angle ? "%+.0f urad  +-%.0f" : "%+.1f um  +-%.1f", v * by, sure * by);
    else k_snprintf(out, size, angle ? "%+.0f urad" : "%+.1f um", v * by);
}

void show_more(size_t i, double v, double sure, char* out, size_t size) noexcept {
    using namespace machine::kincal;
    const char* unit = i == StretchY || i == StretchZ ? "um/m" : i == Droop ? "um" : "urad";
    const double by = i == Droop ? 1e3 : 1e6;
    if (sure > 0.0) k_snprintf(out, size, i == Droop ? "%+.1f %s  +-%.1f" : "%+.0f %s  +-%.0f", v * by, unit, sure * by);
    else k_snprintf(out, size, i == Droop ? "%+.1f %s" : "%+.0f %s", v * by, unit);
}

// ---- the charts ----

constexpr Color kSurface{10, 16, 29}, kFrame{45, 59, 80}, kGrid{30, 41, 59}, kInk{203, 213, 225}, kQuiet{148, 163, 184};
constexpr Color kBefore{217, 119, 6}, kAfter{14, 165, 233};

double size_of(double v) noexcept { return v < 0.0 ? -v : v; }
int32_t whole(double v) noexcept { return static_cast<int32_t>(v < 0.0 ? v - 0.5 : v + 0.5); }
// The next of 1, 2, 5, 10, 20 ... that is not less.
double round_up(double v) noexcept {
    double n = 0.001;
    for (int i = 0; n < v && i < 40; ++i) n *= i % 3 == 1 ? 2.5 : 2.0;
    return n;
}
void thick(Framebuffer& fb, int32_t x0, int32_t y0, int32_t x1, int32_t y1, Color c) noexcept {
    const bool flat = (x1 > x0 ? x1 - x0 : x0 - x1) >= (y1 > y0 ? y1 - y0 : y0 - y1);
    fb.draw_line(x0, y0, x1, y1, c);
    fb.draw_line(x0 + (flat ? 0 : 1), y0 + (flat ? 1 : 0), x1 + (flat ? 0 : 1), y1 + (flat ? 1 : 0), c);
}
void write_right(Framebuffer& fb, int32_t right, int32_t y, const char* s, Color c, uint32_t scale) noexcept {
    fb.draw_text_scaled(right - static_cast<int32_t>(strlen(s) * 8 * scale), y, s, c, kSurface, scale);
}
void write_middle(Framebuffer& fb, int32_t x, int32_t y, const char* s, Color c, uint32_t scale) noexcept {
    fb.draw_text_scaled(x - static_cast<int32_t>(strlen(s) * 4 * scale), y, s, c, kSurface, scale);
}

constexpr int kSteps = 48;
// How far the tip is off across the axis, um, once the axis runs from end to end.
struct Run { double at[kSteps + 1], width; };
void trace(const machine::kincal::Result& r, size_t n, bool after, Run& out) noexcept {
    double least = 1e9, most = -1e9;
    for (int i = 0; i <= kSteps; ++i) {
        const double p = r.found.from[n / 2] + (r.found.to[n / 2] - r.found.from[n / 2]) * i / kSteps;
        const double v = ((after ? r.used.curve(n, p) : 0.0) - r.found.curve(n, p)) * 1e3;
        out.at[i] = v;
        if (v < least) least = v;
        if (v > most) most = v;
    }
    out.width = most - least;
}
bool measured_after(const machine::kincal::Result& r) noexcept { return r.curves && r.with && r.used.straight(0); }

// Curve n of machine::kincal::Errors: axis n / 2 runs, one of the other two shows it.
void draw_curve(Framebuffer& fb, size_t n, int32_t x, int32_t y, int32_t w, int32_t h) noexcept {
    const auto& r = cal().result();
    const char run = "XYZ"[n / 2], off = "XYZ"[motion::Kernel::straight_target(n)];
    char s[64];
    k_snprintf(s, sizeof(s), "%c: OFF IN %c", run, off);
    fb.draw_text_scaled(x + 12, y + 8, s, kInk, kSurface, 2);
    const int32_t left = x + 52, right = x + w - 16, top = y + 48, foot = y + h - 30, mid = (top + foot) / 2;
    if (!r.done || !r.curves) {
        fb.draw_line(left, mid, right, mid, kFrame);
        write_middle(fb, (left + right) / 2, mid - 30, !r.done ? "NOT MEASURED YET" : "NEEDS 20 POSITIONS OR MORE", kQuiet, 1);
        return;
    }
    // One scale for all six, so that they can be compared.
    const bool with = measured_after(r);
    static Run a, b;                                            // guarded by g_lock
    double most = 0.0;
    for (size_t k = 0; k < machine::kincal::CURVES; ++k) for (int which = 0; which < (with ? 2 : 1); ++which) {
        trace(r, k, which == 1, a);
        for (const double v : a.at) if (size_of(v) > most) most = size_of(v);
    }
    const double scale = round_up(most * 1.15);
    const auto px = [&](double part) { return left + whole(part * (right - left)); };
    const auto py = [&](double um) { const double v = um > scale ? scale : um < -scale ? -scale : um; return mid - whole(v / scale * (foot - top) / 2); };
    for (int i = -2; i <= 2; ++i) fb.draw_line(left, py(scale * i / 2), right, py(scale * i / 2), i == 0 ? kFrame : kGrid);
    k_snprintf(s, sizeof(s), scale < 10.0 ? "%+.1f" : "%+.0f", scale); write_right(fb, left - 6, top - 8, s, kQuiet, 1);
    k_snprintf(s, sizeof(s), scale < 10.0 ? "%+.1f" : "%+.0f", -scale); write_right(fb, left - 6, foot - 8, s, kQuiet, 1);
    write_right(fb, left - 6, mid - 8, "um", kQuiet, 1);
    const double from = r.found.from[n / 2], to = r.found.to[n / 2];
    k_snprintf(s, sizeof(s), "%c%.0f", run, from); fb.draw_text(left, foot + 8, s, kQuiet, kSurface);
    k_snprintf(s, sizeof(s), "%c%.0f mm", run, to); write_right(fb, right, foot + 8, s, kQuiet, 1);
    trace(r, n, false, a);
    if (with) trace(r, n, true, b);
    // What each position showed, then the curve through them. The positions are those of
    // the last run, so they belong to the curve that was measured with it.
    for (size_t k = 0; k < cal().poses(); ++k) {
        double at, v;
        if (!cal().dot(k, n, at, v)) continue;
        const double part = (at - from) / (to - from);
        if (part < -0.02 || part > 1.02) continue;
        fb.draw_circle(px(part), py((with ? r.used.curve(n, at) - v : -v) * 1e3), 2, with ? kAfter : kBefore, true);
    }
    for (int which = 0; which < (with ? 2 : 1); ++which) for (int i = 0; i < kSteps; ++i) {
        const double* v = which == 0 ? a.at : b.at;
        thick(fb, px(static_cast<double>(i) / kSteps), py(v[i]), px(static_cast<double>(i + 1) / kSteps), py(v[i + 1]), which == 0 ? kBefore : kAfter);
    }
    if (with) k_snprintf(s, sizeof(s), "%.1f > %.1f um", a.width, b.width); else k_snprintf(s, sizeof(s), "%.1f um", a.width);
    write_right(fb, right, y + 8, s, kInk, 2);
}

// The space where the ball was as a box of lines, and what becomes of it on this machine:
// left without any correction, right with the one that was in use. X, Y and Z alone.
void draw_space(Framebuffer& fb, int32_t x, int32_t y, int32_t w, int32_t h) noexcept {
    const auto& r = cal().result();
    double from[3], to[3];
    char s[64];
    const bool there = cal().reach(from, to);
    fb.draw_line(x + w / 2, y + 12, x + w / 2, y + h - 12, kFrame);
    constexpr int N = 5;
    static float off[2][N * N * N][3];                          // guarded by g_lock
    double worst[2]{}, mean[2]{}, side = 1.0;
    if (there) for (int which = 0; which < 2; ++which) for (int n = 0; n < N * N * N; ++n) {
        const int at[3] = {n % N, n / N % N, n / (N * N)};
        double p[3], real[3], used[3]{}, sum = 0.0;
        for (int i = 0; i < 3; ++i) p[i] = from[i] + (to[i] - from[i]) * at[i] / (N - 1);
        cal().shift(r.found, p, real);
        if (which == 1) cal().shift(r.used, p, used);
        for (int i = 0; i < 3; ++i) { const double v = used[i] - real[i]; off[which][n][i] = static_cast<float>(v); sum += v * v; }
        const double d = kernel::util::math::sqrt_d(sum);
        mean[which] += d / (N * N * N);
        if (d > worst[which]) worst[which] = d;
    }
    // Seen from the front right, above: X to the right, Y away, Z up.
    constexpr double RX = 0.87, RY = 0.42, UX = -0.20, UY = 0.34, UZ = 0.92;
    double wide = 1.0, tall = 1.0;
    if (there) {
        double l[3];
        for (int i = 0; i < 3; ++i) { l[i] = to[i] - from[i]; if (l[i] > side) side = l[i]; }
        wide = l[0] * RX + l[1] * RY; tall = l[1] * UY + l[2] * UZ - l[0] * UX;
    }
    // Magnified so that the worst place moves by about an eighth of the box.
    double times = 1.0;
    if (there && worst[0] > 0.0) { times = round_up(side * 0.12 / worst[0]); if (times > side * 0.2 / worst[0]) times *= 0.5; }
    const int32_t room_w = w / 2 - 60, room_h = h - 130;
    const double fit = wide / room_w > tall / room_h ? room_w / wide : room_h / tall;
    for (int which = 0; which < 2; ++which) {
        const int32_t left = x + which * (w / 2), cx = left + w / 4, cy = y + 60 + room_h / 2;
        fb.fill_rect(left + 16, y + 14, 14, 14, which == 0 ? kBefore : kAfter);
        fb.draw_text_scaled(left + 40, y + 8, which == 0 ? "BEFORE" : "AFTER", kInk, kSurface, 2);
        const bool show = there && (which == 0 || r.with);
        if (!show) {
            write_middle(fb, cx, cy - 8, !there ? "NOT MEASURED YET" : "USE THE RESULT, THEN RUN THE BALL AGAIN", kQuiet, 1);
            continue;
        }
        k_snprintf(s, sizeof(s), "%.1f um", worst[which] * 1e3); write_right(fb, left + w / 2 - 16, y + 8, s, kInk, 2);
        const auto place = [&](int n, double by, int32_t& px, int32_t& py) {
            const int at[3] = {n % N, n / N % N, n / (N * N)};
            double q[3];
            for (int i = 0; i < 3; ++i) q[i] = (to[i] - from[i]) * (static_cast<double>(at[i]) / (N - 1) - 0.5) + by * static_cast<double>(off[which][n][i]);
            px = cx + whole((q[0] * RX + q[1] * RY) * fit);
            py = cy - whole((q[0] * UX + q[1] * UY + q[2] * UZ) * fit);
        };
        constexpr int kNext[3] = {1, N, N * N};
        for (int real = 0; real < 2; ++real) for (int n = 0; n < N * N * N; ++n) {
            const int at[3] = {n % N, n / N % N, n / (N * N)};
            for (int i = 0; i < 3; ++i) {
                // Every other line, or the box is full of them.
                if (at[i] == N - 1 || (at[(i + 1) % 3] & 1) != 0 || (at[(i + 2) % 3] & 1) != 0) continue;
                int32_t x0, y0, x1, y1;
                place(n, real * times, x0, y0); place(n + kNext[i], real * times, x1, y1);
                if (real == 0) fb.draw_line(x0, y0, x1, y1, kFrame); else thick(fb, x0, y0, x1, y1, which == 0 ? kBefore : kAfter);
            }
        }
        k_snprintf(s, sizeof(s), "worst %.1f um, mean %.1f um, drawn %.0f times larger", worst[which] * 1e3, mean[which] * 1e3, times);
        write_middle(fb, cx, y + h - 30, s, kQuiet, 1);
    }
}

} // namespace

int chart(int bind) noexcept { return bind >= Chart0 && bind < Check ? bind - Chart0 : -1; }

uint32_t changes() noexcept { return cal().changes(); }

void draw(Framebuffer& fb, int which, int32_t x, int32_t y, uint32_t w, uint32_t h) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    fb.fill_rect(x, y, w, h, kSurface);
    fb.draw_rect(x, y, w, h, kFrame);
    if (which < static_cast<int>(machine::kincal::CURVES)) draw_curve(fb, static_cast<size_t>(which), x, y, static_cast<int32_t>(w), static_cast<int32_t>(h));
    else draw_space(fb, x, y, static_cast<int32_t>(w), static_cast<int32_t>(h));
}

void action(const char* verb) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    auto& s = g_state;
    size_t at = 0;
    if (const int n = numbered(verb, "field:", 0, kFields); n >= 0) {
        s.field = static_cast<size_t>(n);
        say("");
    } else if (strncmp(verb, "step:", 5) == 0) {
        // In mm or degrees, but no less than the last digit shown.
        const auto& f = kField[s.field];
        double scale = 1.0;
        for (int i = 0; i < f.digits; ++i) scale *= 10.0;
        double by = kernel::util::parse_double_at(verb + 5, at) * scale;
        if (by > -1.0 && by < 1.0) by = by < 0.0 ? -1.0 : 1.0;
        const double sum = s.value[s.field] * scale + by;
        const double n = static_cast<double>(static_cast<int64_t>(sum + (sum < 0 ? -0.5 : 0.5))) / scale;
        s.value[s.field] = n < f.least ? f.least : n > f.most ? f.most : n;
        say("");
    } else if (strcmp(verb, "write") == 0) {
        write();
    } else if (strcmp(verb, "apply") == 0) {
        const char* why = cal().apply();
        say(why ? why : "In use from now on. SAVE the setup, then run the ball again to check");
    } else if (strcmp(verb, "clear") == 0) {
        const char* why = cal().clear();
        say(why ? why : "Back to the machine as it was drawn");
    }
}

int bind_index(const char* name) noexcept {
    for (int i = 0; i < Field0; ++i) if (strcmp(name, kNames[i]) == 0) return i;
    static constexpr const char* kLast[] = {"check", "drawn", "used", "straight", "note", "lean"};
    for (int i = Check; i < MoreName0; ++i) if (strcmp(name, kLast[i - Check]) == 0) return i;
    if (strcmp(name, "space") == 0) return Check - 1;
    int n = numbered(name, "field:", Field0, kFields);
    if (n < 0) n = numbered(name, "curve:", Chart0, kCharts - 1);
    if (n < 0) n = numbered(name, "pick:", Pick0, kFields);
    if (n < 0) n = numbered(name, "name:", Name0, kErrors);
    if (n < 0) n = numbered(name, "found:", Found0, kErrors);
    if (n < 0) n = numbered(name, "active:", Active0, kErrors);
    if (n < 0) n = numbered(name, "lean:name:", MoreName0, kMore);
    if (n < 0) n = numbered(name, "lean:found:", MoreFound0, kMore);
    if (n < 0) n = numbered(name, "lean:active:", MoreActive0, kMore);
    return n;
}

void text(int bind, char* out, size_t size) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    out[0] = '\0';
    const auto& c = cal();
    const auto& r = c.result();
    const auto field = [&](size_t i) {
        const int d = kField[i].digits;
        k_snprintf(out, size, d == 0 ? "%.0f" : d == 1 ? "%.1f" : "%.4f", g_state.value[i]);
    };
    const auto um = [&](bool there, double v) { if (there) k_snprintf(out, size, "%.1f um", v * 1e3); else k_snprintf(out, size, "---"); };
    if (bind >= MoreActive0) { show_more(static_cast<size_t>(bind - MoreActive0), c.in_force().more[bind - MoreActive0], 0.0, out, size); return; }
    if (bind >= MoreFound0) {
        const size_t i = static_cast<size_t>(bind - MoreFound0);
        const bool there = r.done && (i < machine::kincal::LEANS ? r.leans : r.sag);
        if (there) show_more(i, r.found.more[i], r.sure.more[i], out, size); else k_snprintf(out, size, "---");
        return;
    }
    if (bind >= MoreName0) { if (c.present()) c.name_more(static_cast<size_t>(bind - MoreName0), out, size); else k_snprintf(out, size, "---"); return; }
    if (bind >= Chart0) {
        switch (bind) {
            case Check: um(r.done && r.checks != 0, r.check_worst); return;
            case Drawn: um(r.done, r.drawn_worst); return;
            case Used: um(r.done && r.with, r.used_worst); return;
            case Straight: k_snprintf(out, size, "%s", motion::g_motion.geometry_enabled() && motion::g_motion.straightness_set() ? "IN USE" : "OFF"); return;
            case Note:
                if (!r.done) k_snprintf(out, size, c.collecting() ? "%u positions so far" : "Nothing measured yet: WRITE the program on the page 5-AXIS and run it.", static_cast<unsigned>(c.poses()));
                else if (!r.curves) k_snprintf(out, size, "%u positions show the 11 errors; 20 or more also show how straight the axes run.", static_cast<unsigned>(r.poses));
                else if (!measured_after(r)) k_snprintf(out, size, "BEFORE is measured. For AFTER: USE THE RESULT, then run the ball again.");
                else k_snprintf(out, size, "BEFORE and AFTER by %u positions, bow and S good to about %.1f um.", static_cast<unsigned>(r.poses), r.curve_sure * 1e3);
                return;
            case LeanNote:
                if (!r.done) k_snprintf(out, size, "Nothing measured yet: WRITE the program on the page 5-AXIS and run it.");
                else if (!r.leans) k_snprintf(out, size, "%u positions do not show these: use 4 tilts and 6 places round, or more.", static_cast<unsigned>(r.poses));
                else if (!r.sag) k_snprintf(out, size, "From %u positions. The sag of the table does not show: use more tilts.", static_cast<unsigned>(r.poses));
                else k_snprintf(out, size, "From %u positions of one ball, which are explained within %.1f um.", static_cast<unsigned>(r.poses), r.after_worst * 1e3);
                return;
            default: return;
        }
    }
    if (bind >= Active0) {
        const size_t i = static_cast<size_t>(bind - Active0);
        double v = c.applied().v[i];
        if (i >= machine::kincal::SquareXY) {
            const auto& m = motion::g_motion;
            v = m.geometry_enabled() ? m.get_geometry_error(i == machine::kincal::SquareXY ? "XY" : i == machine::kincal::SquareXZ ? "XZ" : "YZ") * 1e-6 : 0.0;
        }
        show_error(i, v, 0.0, out, size);
        return;
    }
    if (bind >= Found0) {
        const size_t i = static_cast<size_t>(bind - Found0);
        if (r.done) show_error(i, r.found.v[i], r.sure.v[i], out, size); else k_snprintf(out, size, "---");
        return;
    }
    if (bind >= Name0) { if (c.present()) c.name(static_cast<size_t>(bind - Name0), out, size); else k_snprintf(out, size, "---"); return; }
    if (bind >= Pick0) return;
    if (bind >= Field0) { field(static_cast<size_t>(bind - Field0)); return; }
    switch (bind) {
        case Selected: k_snprintf(out, size, "%s", kField[g_state.field].name); return;
        case Value: field(g_state.field); return;
        case Count:
            if (r.done) k_snprintf(out, size, "%u MEASURED", static_cast<unsigned>(r.poses));
            else k_snprintf(out, size, c.collecting() ? "%u SO FAR" : "NONE YET", static_cast<unsigned>(c.poses()));
            return;
        case Before: if (r.done) k_snprintf(out, size, "%.1f um", r.before_worst * 1e3); else k_snprintf(out, size, "---"); return;
        case After: if (r.done) k_snprintf(out, size, "%.1f um", r.after_worst * 1e3); else k_snprintf(out, size, "---"); return;
        case Applied: k_snprintf(out, size, "%s", c.any_applied() || motion::g_motion.geometry_enabled() ? "IN USE" : "AS DRAWN"); return;
        case Message: kernel::util::safe_strcpy(out, g_state.message, size); return;
        default: return;
    }
}

int32_t value(int bind) noexcept {
    kernel::core::ScopedLock lock(g_lock);
    if (bind >= Pick0 && bind < Name0) return g_state.field == static_cast<size_t>(bind - Pick0) ? 1 : 0;
    return 0;
}

} // namespace kernel::ui::axes_page
