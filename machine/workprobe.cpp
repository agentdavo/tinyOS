// SPDX-License-Identifier: MIT OR Apache-2.0

#include "workprobe.hpp"

#include "automation/signals.hpp"
#include "cnc/interpreter.hpp"
#include "cnc/offsets.hpp"
#include "miniOS.hpp"
#include "kincal.hpp"
#include "machine_registry.hpp"
#include "motion/motion.hpp"
#include "spindlelock.hpp"
#include "toolchanger.hpp"
#include "toolpods.hpp"
#include "toolsetter.hpp"
#include "ui/operator_api.hpp"
#include "util.hpp"
#include "util_math.hpp"

#include <cstdarg>

namespace machine::workprobe {

Service g_service;

namespace {

using cnc::offsets::ToolKind;
using kernel::util::math::atan2_d;
using kernel::util::math::kPiD;
using kernel::util::math::sincos_d;
using kernel::util::math::sqrt_d;

constexpr double kSlow = 0.5;                    // the touch that counts, mm/s
constexpr double kPast = 1.0;                    // and how far it looks behind the first one
constexpr double kOver = 10.0, kOverZ = 4.0;     // Q
constexpr double kClear = 5.0;                   // R
constexpr double kDefaultSpeed = 50.0;
constexpr double kDeepest = 1.0;                 // the stylus never gives way further than this, P9836
constexpr uint64_t kStartUs = 1'000'000, kAnswerUs = 200'000;
constexpr uint8_t kTries = 4;

enum Wrong : int { kFlagSize = 1, kFlagPosition = 2, kFlagUpper = 3, kFlagAngle = 4, kFlagTool = 5, kFlagStock = 6, kFlagTouched = 7 };

struct Cycle { int16_t number; bool on; const char* words; const char* needs; };
// G and P are on every line. `needs`: all of these; the rest is in wrong().
constexpr Cycle kCycles[] = {
    {9724, false, "FREV", ""},          {9730, false, "W", ""},
    {9801, true, "ZTQ", "ZT"},          {9802, true, "DZRQA", "D"},
    {9803, true, "DZRSQ", "D"},         {9804, true, "DZRSQ", "D"},
    {9810, true, "XYZFM", ""},          {9811, true, "XYZEFHMQSTUVW", ""},
    {9812, true, "XYZREFHMQSTUVW", ""}, {9814, true, "DZREFHMQSTUVW", "D"},
    {9815, true, "XYIJBHMQSUW", "XY"},  {9816, true, "XYIJBHMQSUW", "XY"},
    {9817, true, "XZQBSW", "XZ"},       {9818, true, "YZQBSW", "YZ"},
    {9819, true, "CDZKABEHMQRUW", "CD"},{9820, true, "XYZIJKQSUW", ""},
    {9821, true, "ADEFHMQSTUVW", "AD"}, {9822, true, "ADZREFHMQSTUVW", "AD"},
    {9823, true, "ABCDZREFHMQSTUVW", "ABCD"},
    {9830, false, "K", "K"},            {9831, false, "K", "K"},
    {9832, false, "", ""},              {9833, false, "", ""},
    {9834, false, "XYZADBEFHMSTUVW", ""}, {9835, false, "TMVCFZ", "TM"},
    {9836, true, "", ""},              {9843, true, "XYDABQSW", "D"},
    {9880, true, "DZAKHMQSUW", ""},     {9881, false, "DXYZ", "DXYZ"},
    {9882, false, "", ""},
};
const Cycle* find(long number) noexcept {
    for (const auto& c : kCycles) if (c.number == number) return &c;
    return nullptr;
}

double absd(double v) noexcept { return v < 0.0 ? -v : v; }
double hyp(double x, double y) noexcept { return sqrt_d(x * x + y * y); }
double mm(int32_t c) noexcept { return static_cast<double>(c) / motion::COUNTS_PER_UNIT; }
int32_t counts(double v) noexcept { v *= motion::COUNTS_PER_UNIT; return static_cast<int32_t>(v < 0 ? v - 0.5 : v + 0.5); }
double degrees(double rad) noexcept { return rad * 180.0 / kPiD; }
size_t spindle() noexcept { return static_cast<size_t>(kernel::ui::operator_api::spindle_axis_index()); }
void direction(double deg, double& x, double& y) noexcept {
    sincos_d(deg * kPiD / 180.0, y, x);
    if (absd(x) < 1e-9) x = 0.0;
    if (absd(y) < 1e-9) y = 0.0;
}
// Into -180 to 180, or to -90 to 90 for a line that has no front.
double turned(double deg, double half = 180.0) noexcept {
    while (deg > half) deg -= 2.0 * half;
    while (deg <= -half) deg += 2.0 * half;
    return deg;
}
uint64_t now_us() noexcept {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return t ? t->get_system_time_us() : 0;
}
bool input(const char* name) noexcept {
    bool v = false;
    return name[0] != '\0' && automation::signals::get_named_signal_bool(name, v) && v;
}

} // namespace

// ---- what the rest of the control asks ----

bool Service::present() const noexcept { return toolpods::g_service.probe().used; }
bool Service::known(long cycle) noexcept { return find(cycle) != nullptr; }
bool Service::touching() const noexcept { return on() && motion::g_motion.touch_active(1); }
bool Service::battery_low() const noexcept { return on() && input(toolpods::g_service.probe().battery); }
bool Service::is_probe(size_t row) noexcept {
    return row < cnc::offsets::TOOL_OFFSET_COUNT && cnc::offsets::g_service.tool_offsets()[row].kind == ToolKind::Probe;
}
const char* Service::tripped() noexcept {
    return tripped_.exchange(false, std::memory_order_acq_rel) ? "the probe touched something" : nullptr;
}
const char* Service::line(size_t back) const noexcept {
    return back < line_count_ ? lines_[(line_next_ + LINES - 1 - back) % LINES] : "";
}

void Service::bind_signal() const noexcept {
    const auto& s = toolpods::g_service.probe();
    if (!s.used) return;
    for (size_t i = 0; i < g_registry.signal_binding_count(); ++i) {
        const auto* b = g_registry.signal_binding(i);
        if (!b || !b->used || b->source != Registry::SignalSource::EcDi || b->master == 0xFF || b->slave == 0xFF) continue;
        if (kernel::util::kstrcmp(b->name, s.signal) == 0) motion::g_motion.bind_touch(b->master, b->slave, b->bit, 1);
    }
}

void Service::print(const char* fmt, ...) noexcept {
    va_list args;
    va_start(args, fmt);
    (void)kernel::util::k_vsnprintf(lines_[line_next_], sizeof(lines_[0]), fmt, args);
    va_end(args);
    line_next_ = (line_next_ + 1) % LINES;
    if (line_count_ < LINES) ++line_count_;
}

// ---- a line with G65 ----

double Service::pair(char c, size_t i) const noexcept {
    const size_t k = static_cast<size_t>(c - 'I');
    return i < w_.times[k] ? static_cast<double>(w_.ijk[k][i]) * unit_ : 0.0;
}

const char* Service::wrong() const noexcept {
    const Cycle& c = *find(cycle_);
    static char why[48];
    for (char letter = 'A'; letter <= 'Z'; ++letter) {
        if (letter == 'G' || letter == 'P') continue;
        bool allowed = false, needed = false;
        for (const char* p = c.words; *p; ++p) allowed |= *p == letter;
        for (const char* p = c.needs; *p; ++p) needed |= *p == letter;
        if (w_.is(letter) == allowed || (allowed && !needed)) continue;
        kernel::util::k_snprintf(why, sizeof(why), w_.is(letter) ? "P%ld does not take %c" : "P%ld needs %c", cycle_, letter);
        return why;
    }
    const int xyz = (w_.is('X') ? 1 : 0) + (w_.is('Y') ? 1 : 0) + (w_.is('Z') ? 1 : 0);
    if (cycle_ == 9810 && xyz == 0) return "P9810 needs X, Y or Z";
    if ((cycle_ == 9811 || cycle_ == 9820) && xyz != 1) return "one of X, Y and Z, please";
    if ((cycle_ == 9812 || cycle_ == 9843) && w_.is('X') == w_.is('Y')) return "either X or Y, please";
    if (w_.is('R') && cycle_ != 9724 && !w_.is('Z') && !w_.is('K')) return "R needs Z";
    if (w_.is('D') && w_.get('D') <= 0.0) return "D must be more than 0";
    if (cycle_ == 9819) {
        if (w_.is('Z') == w_.is('K')) return "either Z (bosses) or K (holes), please";
        const double n = w_.get('B', 1.0);
        if (n < 1.0 || n > 24.0 || n != static_cast<int>(n)) return "B must be 1 to 24 features";
    }
    if (cycle_ == 9820) {
        const char a = w_.is('X') ? 'J' : 'I', b = w_.is('Z') ? 'J' : 'K';
        const size_t na = w_.times[a - 'I'], nb = w_.times[b - 'I'];
        if (na == 0 || na != nb) return "each further point needs two of I, J, K";
        if (w_.times[0] + w_.times[1] + w_.times[2] != na + nb) return "I, J, K: not along the measured axis";
        if (na + 1 > Words::REPEAT) return "at most 6 points";
    }
    if (cycle_ == 9834) {
        const bool a = w_.is('A'), d = w_.is('D'), x = w_.is('X'), y = w_.is('Y'), z = w_.is('Z');
        const bool none = !a && !d && !x && !y && !z;
        if (none && (w_.has & ~(1u << 6 | 1u << 15)) != 0) return "P9834 needs X, Y, Z, or A and D";
        if ((x || y) && (a || d || z)) return "X and Y stand alone";
        if ((a && !d && !z) || (d && !a && !z) || (a && d && z)) return "two of A, D and Z, please";
        if (!none && !have_before_) return "no feature was kept (P9834 alone)";
        if (w_.is('T') && left_by_ == 0) return "T only after P9811 or P9821";
    }
    if (w_.is('S')) {
        const double s = w_.get('S');
        if (s < 0.0 || s > static_cast<double>(cnc::offsets::WORK_OFFSET_COUNT) || s != static_cast<int>(s)) return "S must be 0 to 6";
        if (w_.is('T')) return "S and T exclude each other";
    }
    if (w_.is('T')) {
        const double t = w_.get('T');
        if (t < 1.0 || t > static_cast<double>(cnc::offsets::TOOL_OFFSET_COUNT) || t != static_cast<int>(t)) return "T is not in the tool table";
        const bool probe = is_probe(static_cast<size_t>(t) - 1);
        if (cycle_ == 9801 ? !probe : probe) return probe ? "T is the probe" : "T is no probe";
    }
    if (w_.is('F') && cycle_ != 9810 && cycle_ != 9724 && (w_.get('F') <= 0.0 || w_.get('F') > 1.0)) return "F must be more than 0, up to 1";
    if (w_.is('E')) {
        const double e = w_.get('E');
        if (e < 1.0 || e > static_cast<double>(EXPERIENCE) || e != static_cast<int>(e)) return "E must be 1 to 20";
    }
    if (w_.is('K') && (cycle_ == 9830 || cycle_ == 9831)) {
        const double k = w_.get('K');
        if (k < 1.0 || k > static_cast<double>(STYLI) || k != static_cast<int>(k)) return "K must be 1 to 5";
    }
    if (cycle_ == 9835) {
        const double n = w_.get('M');
        if (n < 1.0 || n > static_cast<double>(SPC) || n != static_cast<int>(n)) return "M must be 1 to 32";
        if (left_by_ == 0) return "nothing was measured for a tool";
    }
    if (cycle_ == 9724 && ((w_.is('F') && (len('F') < 60.0 || len('F') > 6000.0)) || (w_.is('R') && (len('R') < 0.1 || len('R') > 4.0))))
        return "F must be 60 to 6000 and R 0.1 to 4 mm";
    if (cycle_ == 9802 && w_.is('A')) {
        if (w_.get('A') != 180.0) return "A must be 180: touch again with the spindle half a turn on";
        if (motion::g_motion.axis(spindle()).turn.steps == 0) return "A: this spindle cannot be held at an angle";
    }
    if ((cycle_ >= 9821 && cycle_ <= 9823) && stylus_.round[0] <= 0.0f) return "calibrate with P9804 first";
    if (cycle_ == 9817 && p_.way[1] == 0) return "this machine has no B axis";
    if (cycle_ == 9818 && p_.way[0] == 0) return "this machine has no A axis";
    if (cycle_ == 9843 && w_.is('S') && p_.way[2] == 0) return "this machine has no C axis";
    if (cycle_ == 9880) {
        if (w_.is('K') ? (w_.get('K') != 1.0 && w_.get('K') != 2.0) || w_.is('D') || w_.is('Z') || w_.is('S') : !w_.is('D') || !w_.is('Z')) return "P9880 needs D and Z, or K1 or K2 alone";
        double at[3];
        if (const char* why = w_.is('K') ? kincal::g_service.expect(at) : nullptr) return why;
    }
    return nullptr;
}

const char* Service::start(long cycle, const Words& w, const Place& p) noexcept {
    auto& m = motion::g_motion;
    const Cycle* c = find(cycle);
    if (!c) return "there is no such probing cycle";
    if (!present()) return "this machine has no workpiece probe";
    if (busy()) return "the probe is measuring already";
    w_ = w; p_ = p; cycle_ = cycle; unit_ = p.inch ? 25.4 : 1.0;
    if (const char* why = wrong()) return why;
    if (!is_probe(p.row) && (c->on || cycle == 9832)) return "the probe is not in the spindle";
    if (c->on || cycle == 9832) {
        if (!motion::Kernel::cycle_permitted()) return motion::Kernel::cycle_refusal();
        if (m.estop_latched() || m.stop_active() || m.hold_active()) return "the machine is stopped";
        if (toolsetter::g_service.busy() || toolchanger::g_service.busy()) return "a tool is being changed or measured";
    }
    if (c->on) {
        if (!on()) return "switch the probe on first (G65 P9832)";
        if (!p.length_on && cycle != 9801) return "the probe's length is not active (G43)";
        if (touching()) return "the probe is touching something already";
        // A P9802 with A180 that was stopped half way has left it the wrong way round.
        int32_t at = 0;
        if (m.axis(spindle()).turn.steps != 0 && !(m.oriented(spindle(), &at) && at == 0)) return "the spindle is not at 0 any more: G65 P9832 turns it back";
    }
    epoch_ = p.epoch ? p.epoch : m.stop_epoch();
    act_ = act_count_ = stage_ = step_ = hit_count_ = 0;
    phase_ = tries_ = 0;
    last_ = false;
    trial_ = trial_good_ = 0.0;
    // P9834 and P9835 work with what the last cycle found, and switching off keeps it.
    if (c->on) {
        shifted_ = 0; left_by_ = 0;
        if (cycle != 9810) { given_ = 0; for (double& v : var_) v = 0.0; }
        put(Flag, 0.0);
    }
    here(nominal_);
    if (cycle == 9810 && w_.is('F')) speed_ = static_cast<float>(len('F') / 60.0);
    since_us_ = now_us();
    kernel::util::k_snprintf(message_, sizeof(message_), "P%ld", cycle);
    state_.store(State::Working, std::memory_order_release);
    return nullptr;
}

void Service::abort() noexcept {
    if (busy()) stop();
    if (on()) output(false);
    on_.store(false, std::memory_order_release);
    state_.store(State::Idle, std::memory_order_release);
}

// ---- moving and touching ----

// Machine to program: where the spindle axis and the lowest point of the ball are.
void Service::here(double out[3]) const noexcept {
    for (size_t i = 0; i < 3; ++i) out[i] = mm(motion::g_motion.axis(i).commanded_position) - p_.zero[i];
}

// The radius of the ball for a touch in this direction.
double Service::ball(double dx, double dy) const noexcept {
    if (absd(dy) < 1e-6) return stylus_.radius[0];
    if (absd(dx) < 1e-6) return stylus_.radius[1];
    if (stylus_.round[0] <= 0.0f) {                  // between the two
        const double a = dx * dx / (dx * dx + dy * dy);
        return stylus_.radius[0] * a + stylus_.radius[1] * (1.0 - a);
    }
    double at = degrees(atan2_d(dy, dx)) / (360.0 / DIRECTIONS);
    if (at < 0.0) at += DIRECTIONS;
    const size_t i = static_cast<size_t>(at) % DIRECTIONS;
    const double part = at - static_cast<double>(static_cast<size_t>(at));
    return stylus_.round[i] * (1.0 - part) + stylus_.round[(i + 1) % DIRECTIONS] * part;
}

void Service::move(double x, double y, double z, double speed) noexcept {
    if (act_count_ < MAX_ACTS) acts_[act_count_++] = {false, {x, y, z}, speed > 0.0 ? speed : kDefaultSpeed, 0.0};
}
// To the face at x, y, z, straight from where the last act ends.
void Service::touch(double x, double y, double z) noexcept {
    if (act_count_ < MAX_ACTS) acts_[act_count_++] = {true, {x, y, z}, 0.0, -1.0};
}

// One side of something round or two-sided: from its centre to the face at `r`.
void Service::turn(int32_t millidegrees) noexcept {
    move(nominal_[0], nominal_[1], nominal_[2]);     // clear of everything
    acts_[act_count_++] = {false, {}, 0.0, -1.0, millidegrees};
}

void Service::side(double cx, double cy, double deg, double r) noexcept {
    double ux = 1.0, uy = 0.0;
    direction(deg, ux, uy);
    const double top = nominal_[2], x = cx + ux * r, y = cy + uy * r;
    if (!w_.is('Z') && !w_.is('K')) {
        move(cx, cy, top);
        touch(x, y, top);
        return;
    }
    // Holes on a circle are touched from their middle, K deep.
    const double clear = len('R', cycle_ == 9819 && w_.is('K') ? -r : kClear);
    const double away = ball(ux, uy) + absd(clear);
    double from = external() ? r + away : r - away;
    if (from < 0.0 && !external()) from = 0.0;
    const double z = len(w_.is('Z') ? 'Z' : 'K');
    move(cx + ux * from, cy + uy * from, top);
    move(cx + ux * from, cy + uy * from, z);
    touch(x, y, z);
    move(cx + ux * from, cy + uy * from, top);
}

// The k-th of four sides. Y is touched on the centre line that X has shown.
void Service::ring(size_t k, double cx, double cy, double r) noexcept {
    constexpr double at[4] = {0.0, 180.0, 90.0, 270.0};
    if ((k & 3) >= 2) {
        const Hit* h = hits_ + (hit_count_ - (k & 1)) - 2;
        cx = (h[0].at[0] + h[1].at[0]) * 0.5 - stylus_.off[0];
    }
    side(cx, cy, at[k & 3], r);
}

// The next acts of the cycle, or false if there are none.
bool Service::plan(size_t k) noexcept {
    const double x = nominal_[0], y = nominal_[1], z = nominal_[2], r = len('D') * 0.5;
    switch (cycle_) {
    case 9801:
        if (k > 0) return false;
        touch(x, y, len('Z'));
        return true;
    case 9810:
        if (k > 0) return false;
        move(len('X', x), len('Y', y), len('Z', z), speed_);
        return true;
    case 9811:
        if (k > 0) return false;
        touch(len('X', x), len('Y', y), len('Z', z));
        return true;
    case 9812:
        if (k > 1) return false;
        side(x, y, (w_.is('X') ? 0.0 : 90.0) + 180.0 * static_cast<double>(k), len(w_.is('X') ? 'X' : 'Y') * 0.5);
        return true;
    case 9802:
        // A180: once more with the spindle half a turn on, and back. The ball goes round
        // the spindle axis, the ring or pin does not, so nobody has to know where it is.
        if (w_.is('A') && k >= 4) {
            if (k == 4) { turn(180'000); return true; }
            if (k == 9) { turn(0); return true; }
            if (k > 9) return false;
            ring(k - 5, x, y, r);
            return true;
        }
        [[fallthrough]];
    case 9803: case 9814:
        if (k > 3) return false;
        ring(k, x, y, r);
        return true;
    case 9804: {
        if (k < 4) { ring(k, x, y, r); return true; }
        if (k >= 4 + DIRECTIONS) return false;
        double cx, cy, d;
        round_of(0, 4, cx, cy, d);
        side(cx - stylus_.off[0], cy - stylus_.off[1], static_cast<double>(k - 4) * 360.0 / DIRECTIONS, r);
        return true;
    }
    case 9815: case 9816:
        return plan_corner(k);
    case 9817: case 9818: {
        if (k > 1) return false;
        const double half = len(cycle_ == 9817 ? 'X' : 'Y') * (k == 0 ? 0.5 : -0.5);
        const double px = x + (cycle_ == 9817 ? half : 0.0), py = y + (cycle_ == 9818 ? half : 0.0);
        move(px, py, z);
        touch(px, py, len('Z'));
        return true;
    }
    case 9819: {
        const size_t n = static_cast<size_t>(w_.get('B', 1.0));
        if (k >= n * 4) return false;
        double ux, uy;
        direction(w_.get('A') + 360.0 / static_cast<double>(n) * static_cast<double>(k / 4), ux, uy);
        const double cx = x + ux * len('C') * 0.5, cy = y + uy * len('C') * 0.5;
        if ((k & 3) == 0) move(cx, cy, z);
        ring(k, cx, cy, r);
        return true;
    }
    case 9820: {
        const char a = w_.is('X') ? 'J' : 'I', b = w_.is('Z') ? 'J' : 'K';
        if (k > w_.times[a - 'I']) return false;
        double at[3] = {x, y, z};
        if (k > 0) {
            at[a - 'I'] = pair(a, k - 1);
            at[b - 'I'] = pair(b, k - 1);
            move(at[0], at[1], at[2]);
        }
        touch(len('X', at[0]), len('Y', at[1]), len('Z', at[2]));
        return true;
    }
    case 9821: {
        if (k > 0) return false;
        double ux, uy;
        direction(w_.get('A'), ux, uy);
        touch(x + ux * len('D'), y + uy * len('D'), z);
        return true;
    }
    case 9822:
        if (k > 1) return false;
        side(x, y, w_.get('A') + 180.0 * static_cast<double>(k), r);
        return true;
    case 9823:
        if (k > 2) return false;
        side(x, y, w_.get(static_cast<char>('A' + k)), r);
        return true;
    case 9836:
        // One touch as always, then single ones, faster and faster.
        if (k == 0) { touch(x, y, z - 2.0); return true; }
        if (k > 8 || (k > 1 && trial_good_ < 10.0 * static_cast<double>(k - 1))) return false;
        acts_[act_count_++] = {true, {x, y, hits_[0].at[2]}, 10.0 * static_cast<double>(k), 2.0};
        return true;
    case 9880:
        return plan_ball(k);
    case 9843: {
        if (k > 1) return false;
        const double half = len('D') * (k == 0 ? 0.5 : -0.5);
        const double px = x + (w_.is('Y') ? half : 0.0), py = y + (w_.is('X') ? half : 0.0);
        move(px, py, z);
        touch(len('X', px), len('Y', py), z);
        return true;
    }
    default:
        return false;
    }
}

// The face across Y first, then the one across X. The start is beside both; outside
// a corner the probe goes round it, as far behind the edge as it was in front.
bool Service::plan_corner(size_t k) noexcept {
    const double x = nominal_[0], y = nominal_[1], z = nominal_[2], cx = len('X'), cy = len('Y');
    const size_t ny = w_.is('I') ? 2 : 1, nx = w_.is('J') ? 2 : 1;
    if (k >= ny + nx) return false;
    const bool across_y = k < ny;
    const double more = across_y ? (k == 1 ? absd(len('I')) : 0.0) : k == ny + 1 ? absd(len('J')) : 0.0;
    double px = x, py = y;
    const double way_x = cycle_ == 9815 ? x - cx : cx - x, way_y = cycle_ == 9815 ? y - cy : cy - y;
    if (across_y) px = (cycle_ == 9815 ? x : 2.0 * cx - x) + (way_x < 0.0 ? -more : more);
    else py = (cycle_ == 9815 ? y : 2.0 * cy - y) + (way_y < 0.0 ? -more : more);
    if (k == ny) move(x, y, z);
    move(px, py, z);
    touch(across_y ? px : cx, across_y ? cy : py, z);
    return true;
}

bool Service::issue(const double to[3], double speed) noexcept {
    auto& m = motion::g_motion;
    int32_t targets[motion::MAX_AXES]{};
    double way = 0.0;
    for (size_t i = 0; i < 3; ++i) {
        const auto& a = m.axis(i);
        if (a.fault_latched || !a.enabled || !a.drive || !a.drive->live()) { fail("the drives are off"); return false; }
        targets[i] = counts(to[i] + p_.zero[i]);
        if (a.sw_limits_active && (targets[i] < a.sw_limit_neg_counts || targets[i] > a.sw_limit_pos_counts)) {
            fail("this is out of the machine's reach");
            return false;
        }
        const double d = static_cast<double>(targets[i]) - a.commanded_position;
        way += d * d;
    }
    m.arm_touch(1);
    if (way < 1.0) return true;
    motion::MoveInfo info{};
    info.seconds = sqrt_d(way) / (speed * motion::COUNTS_PER_UNIT);
    if (m.sync_move(7u, targets, 0, motion::um(10), 3, 20000, false, 0, nullptr, epoch_, &info)) return true;
    fail("a move was refused");
    return false;
}

bool Service::moving() const noexcept {
    const auto& m = motion::g_motion;
    if ((m.path_axes() & 7u) != 0) return true;
    for (size_t i = 0; i < 3; ++i) if (m.axis_stopping(i)) return true;
    return false;
}

void Service::stop() noexcept {
    for (size_t i = 0; i < 3; ++i) motion::g_motion.stop_axis(i);
}

void Service::output(bool on) noexcept {
    (void)automation::signals::set_named_signal_bool(toolpods::g_service.probe().output, on);
}

// ---- on and off ----

// Off, the interface shows neither a probe that is ready nor one at rest.
void Service::power() noexcept {
    const bool want = cycle_ == 9832;
    const auto& io = toolpods::g_service.probe();
    const uint64_t now = now_us();
    const bool silent = input(io.error) || motion::g_motion.touch_active(1);
    if (phase_ == 0) {
        if (want && motion::g_motion.axis(spindle()).turn.steps != 0) {
            auto& ring = spindlelock::g_service;
            using spindlelock::Got;
            if (tries_ == 0) { ring.begin(); tries_ = 1; }
            const Got held = ring.hold(0, epoch_);
            if (held == Got::Failed) fail(ring.problem());
            if (held != Got::Done) return;
        }
        if (!want) on_.store(false, std::memory_order_release);
        tries_ = 1;
        output(want);
        since_us_ = now;
        phase_ = 1;
        return;
    }
    if (now - since_us_ < kStartUs) return;
    if (phase_ == 2) { output(want); since_us_ = now; phase_ = 1; return; }
    if (silent != want) {
        on_.store(want, std::memory_order_release);
        was_touching_ = false;
        if (want) motion::g_motion.arm_touch(1);
        kernel::util::k_snprintf(message_, sizeof(message_), !want ? "the probe is off" : battery_low() ? "the probe is on, its battery is low" : "the probe is on");
        state_.store(State::Idle, std::memory_order_release);
        return;
    }
    if (tries_++ < kTries) { output(!want); since_us_ = now; phase_ = 2; return; }
    output(false);
    fail(want ? "the probe does not answer" : "the probe does not switch off");
}

// While nothing is measured: a probe that touches something stops the machine, and a
// spindle that got another tool needs no radio.
void Service::guard() noexcept {
    if (!on()) return;
    auto& m = motion::g_motion;
    const bool touches = m.touch_active(1);
    if (!is_probe(toolchanger::g_service.row())) { output(false); on_.store(false, std::memory_order_release); return; }
    if (toolsetter::g_service.busy() || toolchanger::g_service.busy()) { was_touching_ = true; return; }
    if (touches && !was_touching_) {
        // Also if everything stands: whoever moves it next must know.
        if ((m.path_axes() & 7u) != 0 || m.axis(0).target_velocity != 0 || m.axis(1).target_velocity != 0 || m.axis(2).target_velocity != 0) {
            // For the program that this stops. Without one nobody would ask, and a later
            // stop would get the blame.
            tripped_.store(cnc::interp::g_runtime.any_executing(), std::memory_order_release);
            m.stop_all();
        }
        kernel::util::k_snprintf(message_, sizeof(message_), "the probe touched something");
    }
    was_touching_ = touches;                         // it may be moved away again
}

// ---- the cycle ----

void Service::fail(const char* why) noexcept {
    stop();
    kernel::util::k_snprintf(message_, sizeof(message_), "P%ld: %s", cycle_, why);
    was_touching_ = true;
    state_.store(State::Failed, std::memory_order_release);
}

void Service::tick() noexcept {
    if (!busy()) { guard(); return; }
    auto& m = motion::g_motion;
    if (m.stop_epoch() != epoch_ || m.estop_latched()) { fail("stopped"); return; }
    if (m.channel(0).state == motion::ChannelState::Fault) { fail("an axis has a fault"); return; }
    if (m.hold_active() || !motion::Kernel::cycle_permitted()) return;
    if (cycle_ == 9832 || cycle_ == 9833) { power(); return; }
    if (!find(cycle_)->on) { finish(); return; }
    if (input(toolpods::g_service.probe().error)) { fail("the probe does not answer any more"); return; }
    work();
}

void Service::work() noexcept {
    auto& m = motion::g_motion;
    if (act_ == act_count_) {
        act_ = act_count_ = 0;
        if (last_) { finish(); return; }
        if (!plan(step_++)) {
            if (cycle_ == 9810) { finish(); return; }
            // Back to where it began, up first.
            double at[3];
            here(at);
            const double top = at[2] > nominal_[2] ? at[2] : nominal_[2];
            move(at[0], at[1], top);
            move(nominal_[0], nominal_[1], top);
            move(nominal_[0], nominal_[1], nominal_[2]);
            last_ = true;
        }
        if (act_count_ == 0) return;
        stage_ = phase_ = 0;
    }
    const Act& a = acts_[act_];
    if (a.turn >= 0) {
        auto& ring = spindlelock::g_service;
        if (phase_ == 0) { ring.begin(); phase_ = 1; }
        const auto held = ring.hold(a.turn, epoch_);
        if (held == spindlelock::Got::Failed) fail(ring.problem());
        if (held != spindlelock::Got::Done) return;
        since_us_ = now_us();
        phase_ = 0;
        ++act_;
        return;
    }
    const bool search = a.touch && (stage_ == 0 || stage_ == 2);
    if (phase_ == 0) {
        // The answer of the radio may be a little late.
        if (m.touch_active(1) && !(a.touch && (stage_ == 1 || stage_ == 3)) && !(cycle_ == 9810 && last_)) {
            if (now_us() - since_us_ > kAnswerUs) fail("the probe is touching something already");
            return;
        }
        double to[3] = {a.to[0], a.to[1], a.to[2]}, speed = a.speed;
        if (a.touch) {
            if (stage_ == 0) {
                here(from_);
                double d = 0.0;
                for (size_t i = 0; i < 3; ++i) {
                    dir_[i] = a.to[i] - from_[i];
                    // What rounding to whole counts leaves is no direction.
                    if (absd(dir_[i]) < 1.5 / motion::COUNTS_PER_UNIT) dir_[i] = 0.0;
                    d += dir_[i] * dir_[i];
                }
                d = sqrt_d(d);
                if (d < 1e-4) { fail("it starts on the face"); return; }
                for (double& v : dir_) v /= d;
                const bool flat = dir_[2] == 0.0;
                d -= flat ? ball(dir_[0], dir_[1]) : 0.0;
                if (d <= 0.0) { fail("it starts too close to the face"); return; }
                d += a.over >= 0.0 ? a.over : len('Q', flat ? kOver : kOverZ);
                for (size_t i = 0; i < 3; ++i) to[i] = from_[i] + dir_[i] * d;
                if (speed <= 0.0) speed = fast_;
            } else if (stage_ == 3) {
                for (size_t i = 0; i < 3; ++i) to[i] = from_[i];
                speed = kDefaultSpeed;
            } else {
                for (size_t i = 0; i < 3; ++i) to[i] = first_[i] + dir_[i] * (stage_ == 1 ? -back_ : kPast);
                speed = stage_ == 1 ? fast_ : kSlow;
            }
        }
        if (!issue(to, speed)) return;
        phase_ = 1;
        return;
    }
    if (phase_ == 1 && m.touched()) {
        if (search || (cycle_ == 9810 && !last_)) {
            stop();
            phase_ = 2;
            return;
        }
        // Leaving a face, the first cycles still have the trigger on.
        if (!a.touch && !last_) { fail("something is in the way"); return; }
    }
    if (moving()) return;
    since_us_ = now_us();
    if (phase_ == 1 && search) { fail(stage_ == 0 ? "there is nothing to touch" : "the second touch missed"); return; }
    double at[3];
    for (size_t i = 0; i < 3; ++i) at[i] = mm(m.touched_at(i)) - p_.zero[i];
    if (phase_ == 2 && cycle_ == 9810) {
        put(Flag, kFlagTouched);
        if (!w_.is('M')) { fail("something is in the way"); return; }
        // The program knows what to do. Clear of it again, the way it came.
        double d = 0.0;
        for (size_t i = 0; i < 3; ++i) { dir_[i] = at[i] - nominal_[i]; d += dir_[i] * dir_[i]; }
        d = sqrt_d(d);
        for (size_t i = 0; i < 3; ++i) at[i] -= dir_[i] * (d > 0.0 ? (d < back_ ? d : back_) / d : 0.0);
        act_ = act_count_ = 0;
        move(at[0], at[1], at[2], fast_);
        last_ = true;
        phase_ = 0;
        return;
    }
    phase_ = 0;
    if (!a.touch) { ++act_; return; }
    if (stage_ == 0) {
        for (size_t i = 0; i < 3; ++i) first_[i] = at[i];
        if (a.speed > 0.0) {                          // P9836
            double stands[3];
            here(stands);
            const double late = hits_[0].at[2] - at[2], deep = hits_[0].at[2] - stands[2];
            if (deep < kDeepest) {
                trial_good_ = a.speed;
                trial_ = (late > 0.0 ? late : 0.0) + 0.2;
            }
            stage_ = 3;
            return;
        }
    }
    if (stage_ == 2) {
        if (hit_count_ >= MAX_HITS) { fail("too many touches"); return; }
        Hit& h = hits_[hit_count_++];
        for (size_t i = 0; i < 3; ++i) h.dir[i] = dir_[i];
        h.ball[0] = at[0] + stylus_.off[0]; h.ball[1] = at[1] + stylus_.off[1]; h.ball[2] = at[2];
        const double r = dir_[2] == 0.0 ? ball(dir_[0], dir_[1]) : 0.0;
        for (size_t i = 0; i < 3; ++i) h.at[i] = h.ball[i] + dir_[i] * r;
    }
    if (++stage_ > 3) { stage_ = 0; ++act_; }
}

// ---- what it means ----

// The circle that the ball touched from inside or outside. Four points: 0, 180, 90
// and 270 degrees. The ball touches where the circle is square to it, which is not
// quite where it was sent.
void Service::round_of(size_t first, size_t n, double& cx, double& cy, double& d) const noexcept {
    const Hit* h = hits_ + first;
    double px[4]{}, py[4]{};
    for (size_t i = 0; i < n; ++i) { px[i] = h[i].at[0]; py[i] = h[i].at[1]; }
    cx = cy = d = 0.0;
    for (int again = 0; again < 4; ++again) {
        if (n == 4) {
            cx = (px[0] + px[1]) * 0.5; cy = (py[2] + py[3]) * 0.5;
        } else {
            const double ax = px[1] - px[0], ay = py[1] - py[0], bx = px[2] - px[0], by = py[2] - py[0];
            const double q = 2.0 * (ax * by - ay * bx), a2 = ax * ax + ay * ay, b2 = bx * bx + by * by;
            if (absd(q) < 1e-9) { cx = px[0]; cy = py[0]; d = 0.0; return; }
            cx = px[0] + (by * a2 - ay * b2) / q; cy = py[0] + (ax * b2 - bx * a2) / q;
        }
        double sum = 0.0;
        for (size_t i = 0; i < n; ++i) {
            double ux = h[i].ball[0] - cx, uy = h[i].ball[1] - cy;
            const double l = hyp(ux, uy);
            if (l < 1e-9) continue;
            ux /= l; uy /= l;
            // Towards the metal: outwards in a hole, inwards on a pin.
            const double way = ux * h[i].dir[0] + uy * h[i].dir[1] < 0.0 ? -1.0 : 1.0;
            const double r = ball(way * ux, way * uy) * way;
            px[i] = h[i].ball[0] + ux * r; py[i] = h[i].ball[1] + uy * r;
            sum += l + r;
        }
        d = 2.0 * sum / static_cast<double>(n);
    }
}

void Service::error(size_t axis, double by) noexcept { shift_[axis] = by; shifted_ |= 1u << axis; }
void Service::metal(double left, int kind, bool outside) noexcept {
    left_ = left; left_by_ = kind;
    put(Metal, outside ? 1.0 : -1.0);
}

const char* Service::calibrate() noexcept {
    double cx, cy, d;
    if (cycle_ == 9801) {
        const size_t row = static_cast<size_t>(w_.get('T')) - 1;
        const auto& t = cnc::offsets::g_service.tool_offsets()[row];
        // The program's zero has the length in it, if G43 was on.
        const double was = p_.length_on ? cnc::offsets::g_service.tool_offsets()[p_.row].length : 0.0;
        const double length = was + hits_[0].at[2] - len('Z');
        (void)cnc::offsets::g_service.set_tool_value(row, static_cast<float>(length), t.radius, t.wear);
        (void)cnc::offsets::g_service.set_tool_length_vec(row, 0.0f, 0.0f, static_cast<float>(length));
        (void)cnc::offsets::g_service.set_tool_measured(row, true);
        put(Z, length);
        kernel::util::k_snprintf(message_, sizeof(message_), "the probe is %.4f mm long", length);
        return nullptr;
    }
    // Where the spindle axis stood at a touch.
    const auto axis = [this](size_t i, size_t k) { return hits_[i].ball[k] - static_cast<double>(stylus_.off[k]); };
    if (cycle_ == 9802) {
        const double mx = (axis(0, 0) + axis(1, 0)) * 0.5, my = (axis(2, 1) + axis(3, 1)) * 0.5;
        // The middle of the ring or pin: where the cycle began, or half way between both.
        double wx = nominal_[0], wy = nominal_[1];
        if (w_.is('A')) {
            wx = (mx + (axis(4, 0) + axis(5, 0)) * 0.5) * 0.5;
            wy = (my + (axis(6, 1) + axis(7, 1)) * 0.5) * 0.5;
            put(ErrX, wx - nominal_[0]); put(ErrY, wy - nominal_[1]);
        }
        stylus_.off[0] = static_cast<float>(wx - mx);
        stylus_.off[1] = static_cast<float>(wy - my);
        put(X, stylus_.off[0]); put(Y, stylus_.off[1]);
        kernel::util::k_snprintf(message_, sizeof(message_), "the ball is off by X %.4f Y %.4f", wx - mx, wy - my);
        return nullptr;
    }
    const double size = len('D');
    cx = (hits_[0].ball[0] + hits_[1].ball[0]) * 0.5; cy = (hits_[2].ball[1] + hits_[3].ball[1]) * 0.5;
    const auto radius = [&](size_t i) {
        d = hyp(hits_[i].ball[0] - cx, hits_[i].ball[1] - cy);
        return external() ? d - size * 0.5 : size * 0.5 - d;
    };
    for (size_t i = 0; i < hit_count_; ++i) {
        if (radius(i) <= 0.0 || radius(i) > 10.0) return "D does not fit the ring or pin";
    }
    // Outside, a ball that is sent towards -X touches with its left side.
    if (cycle_ == 9803) {
        stylus_.radius[0] = static_cast<float>((radius(0) + radius(1)) * 0.5);
        stylus_.radius[1] = static_cast<float>((radius(2) + radius(3)) * 0.5);
        for (float& v : stylus_.round) v = 0.0f;
    } else {
        for (size_t i = 0; i < DIRECTIONS; ++i) stylus_.round[(i + (external() ? DIRECTIONS / 2 : 0)) % DIRECTIONS] = static_cast<float>(radius(4 + i));
        stylus_.radius[0] = (stylus_.round[0] + stylus_.round[6]) * 0.5f;
        stylus_.radius[1] = (stylus_.round[3] + stylus_.round[9]) * 0.5f;
    }
    put(X, cx); put(Y, cy); put(Size, 2.0 * static_cast<double>(stylus_.radius[0]));
    error(0, cx - nominal_[0]); error(1, cy - nominal_[1]);
    kernel::util::k_snprintf(message_, sizeof(message_), "ball radius X %.4f Y %.4f", static_cast<double>(stylus_.radius[0]), static_cast<double>(stylus_.radius[1]));
    return nullptr;
}

// ---- a ball ----

// Five touches, from above and from four sides at the height of its centre, and the same
// again from the centre they have shown: then every touch is square to the surface.
bool Service::plan_ball(size_t k) noexcept {
    constexpr double at[4] = {0.0, 180.0, 90.0, 270.0};
    if (k > 9) return false;
    const auto& cal = kincal::g_service;
    const double r = (w_.is('K') ? cal.size() : len('D')) * 0.5, rb = static_cast<double>(stylus_.radius[0]);
    const size_t part = k % 5;
    if (k == 0) {
        ball_[0] = nominal_[0]; ball_[1] = nominal_[1]; ball_[2] = len('Z');
        if (w_.is('K')) {
            (void)cal.expect(ball_);                 // start() has asked it
            for (size_t i = 0; i < 3; ++i) ball_[i] += p_.length[i] - p_.zero[i];
        }
        if (nominal_[2] < ball_[2] + r + kClear) { fail("the probe must begin above the ball"); return true; }
        move(ball_[0], ball_[1], nominal_[2]);
    } else if (part == 0) {
        double d;
        centre_of(hits_ + hit_count_ - 4, ball_[0], ball_[1], d);
    } else if (part == 1) {
        ball_[2] = hits_[hit_count_ - 1].at[2] - r;
    }
    const double above = ball_[2] + r + kClear;
    double ux = 0.0, uy = 0.0;
    if (part == 0) {
        move(ball_[0], ball_[1], above);
        touch(ball_[0], ball_[1], ball_[2] + r);
        move(ball_[0], ball_[1], above);
        return true;
    }
    // The program's Z is the lowest point of the stylus, the ball is touched by its middle.
    direction(w_.get('A', 45.0) + at[part - 1], ux, uy);
    const double from = r + rb + kClear, low = ball_[2] - rb;
    move(ball_[0] + ux * from, ball_[1] + uy * from, above);
    move(ball_[0] + ux * from, ball_[1] + uy * from, low);
    touch(ball_[0] + ux * r, ball_[1] + uy * r, low);
    move(ball_[0] + ux * from, ball_[1] + uy * from, above);
    return true;
}

// Two pairs of touches from opposite sides: what is off across a pair cancels in it.
void Service::centre_of(const Hit* h, double& x, double& y, double& d) const noexcept {
    x = y = d = 0.0;
    for (size_t i = 0; i < 4; i += 2) {
        const double ux = -h[i].dir[0], uy = -h[i].dir[1];
        const double a = h[i].ball[0] * ux + h[i].ball[1] * uy - ball(h[i].dir[0], h[i].dir[1]);
        const double b = h[i + 1].ball[0] * ux + h[i + 1].ball[1] * uy + ball(h[i + 1].dir[0], h[i + 1].dir[1]);
        x += ux * (a + b) * 0.5; y += uy * (a + b) * 0.5;
        d += (a - b) * 0.5;
    }
}

const char* Service::reckon_ball() noexcept {
    if (hit_count_ != 10) return "too few touches";
    auto& cal = kincal::g_service;
    const bool keep = w_.is('K');
    const double size = keep ? cal.size() : len('D');
    double c[3], d, want[3] = {nominal_[0], nominal_[1], len('Z')};
    centre_of(hits_ + 6, c[0], c[1], d);
    c[2] = hits_[5].at[2] - size * 0.5;
    if (keep) {
        (void)cal.expect(want);
        for (size_t i = 0; i < 3; ++i) want[i] += p_.length[i] - p_.zero[i];
    }
    for (size_t i = 0; i < 3; ++i) {
        put(static_cast<Var>(X + i), c[i]);
        put(static_cast<Var>(ErrX + i), c[i] - want[i]);
        error(i, c[i] - want[i]);
    }
    put(Size, d); put(ErrSize, d - size);
    if (!keep) return nullptr;
    if (absd(d - size) > 0.05) return "this is not the ball: its size does not fit";
    for (size_t i = 0; i < 3; ++i) c[i] += p_.zero[i] - p_.length[i];
    return cal.add(c, p_.length, w_.get('K') > 1.5);
}

const char* Service::reckon_corner() noexcept {
    const size_t ny = w_.is('I') ? 2 : 1, nx = w_.is('J') ? 2 : 1;
    // The line that the ball's centre followed along a face, then the face itself.
    struct Face { double x, y, ux, uy; } f[2];
    const auto along = [this](size_t i, Face& o) {
        o.ux = hits_[i + 1].ball[0] - hits_[i].ball[0]; o.uy = hits_[i + 1].ball[1] - hits_[i].ball[1];
        const double l = hyp(o.ux, o.uy);
        if (l > 0.0) { o.ux /= l; o.uy /= l; }
        return l > 0.1;
    };
    f[0].ux = 1.0; f[0].uy = 0.0; f[1].ux = 0.0; f[1].uy = 1.0;
    if ((ny == 2 && !along(0, f[0])) || (nx == 2 && !along(ny, f[1]))) return "I and J: the points are too close";
    // One face only: the corner has 90 degrees.
    if (ny == 2 && nx == 1) { f[1].ux = -f[0].uy; f[1].uy = f[0].ux; }
    if (ny == 1 && nx == 2) { f[0].ux = f[1].uy; f[0].uy = -f[1].ux; }
    for (size_t i = 0; i < 2; ++i) {
        const Hit& h = hits_[i == 0 ? 0 : ny];
        double qx = -f[i].uy, qy = f[i].ux;
        if (qx * h.dir[0] + qy * h.dir[1] < 0.0) { qx = -qx; qy = -qy; }
        const double r = ball(qx, qy);
        f[i].x = h.ball[0] + qx * r; f[i].y = h.ball[1] + qy * r;
    }
    const double det = f[0].ux * f[1].uy - f[0].uy * f[1].ux;
    if (absd(det) < 0.05) return "the two faces are parallel";
    const double t = ((f[1].x - f[0].x) * f[1].uy - (f[1].y - f[0].y) * f[1].ux) / det;
    put(X, f[0].x + f[0].ux * t); put(Y, f[0].y + f[0].uy * t);
    const double ax = turned(degrees(atan2_d(f[1].uy, f[1].ux)), 90.0), ay = turned(degrees(atan2_d(f[0].uy, f[0].ux)), 90.0);
    put(Angle, ax <= 0.0 ? ax + 180.0 : ax);         // of the face across X, from X+
    put(Size, ay);                                   // #188 and #192 hold the other one's
    put(ErrX, var_[X] - len('X')); put(ErrY, var_[Y] - len('Y'));
    put(ErrZ, ay);
    error(0, var_[ErrX]); error(1, var_[ErrY]);
    const double off_x = absd(var_[Angle] - 90.0), off_y = absd(ay);
    put(ErrAngle, off_x > off_y ? off_x : off_y);
    return nullptr;
}

// From the feature that P9834 alone has kept to the last one.
const char* Service::reckon_between() noexcept {
    double now[5];
    for (size_t i = 0; i < 5; ++i) now[i] = var_[i];
    const double dx = now[X] - before_[X], dy = now[Y] - before_[Y], dz = now[Z] - before_[Z], flat = hyp(dx, dy);
    shifted_ = 0;
    put(X, dx); put(Y, dy); put(Z, dz);
    if (w_.is('X') || w_.is('Y')) {
        const bool both = w_.is('X') && w_.is('Y');
        put(Size, both ? flat : w_.is('X') ? absd(dx) : absd(dy));
        put(ErrSize, var_[Size] - (both ? hyp(len('X'), len('Y')) : absd(len(w_.is('X') ? 'X' : 'Y'))));
        if (w_.is('X')) { put(ErrX, dx - len('X')); error(0, var_[ErrX]); }
        if (w_.is('Y')) { put(ErrY, dy - len('Y')); error(1, var_[ErrY]); }
        if (both) put(Angle, degrees(atan2_d(dy, dx)));
    } else if (w_.is('Z')) {
        put(ErrZ, dz - len('Z')); error(2, var_[ErrZ]);
        put(Size, w_.is('D') ? flat : absd(dz));
        put(ErrSize, w_.is('D') ? flat - len('D') : absd(dz) - absd(len('Z')));
        if (w_.is('A')) { put(Angle, degrees(atan2_d(dz, flat))); put(ErrAngle, turned(var_[Angle] - w_.get('A'))); }
    } else {
        double ux, uy;
        direction(w_.get('A'), ux, uy);
        put(Size, flat); put(ErrSize, flat - len('D'));
        put(Angle, degrees(atan2_d(dy, dx))); put(ErrAngle, turned(var_[Angle] - w_.get('A')));
        put(ErrX, dx - ux * len('D')); put(ErrY, dy - uy * len('D'));
        error(0, var_[ErrX]); error(1, var_[ErrY]);
    }
    return nullptr;
}

const char* Service::reckon() noexcept {
    const Hit& h = hits_[0];
    double cx, cy, d;
    switch (cycle_) {
    case 9811: {
        const size_t i = w_.is('X') ? 0 : w_.is('Y') ? 1 : 2;
        const double e = h.at[i] - len(static_cast<char>('X' + i));
        put(static_cast<Var>(X + i), h.at[i]);
        put(static_cast<Var>(ErrX + i), e);
        put(ErrSize, e);
        error(i, e);
        metal(-e * h.dir[i], i == 2 ? 2 : 1, true);
        return nullptr;
    }
    case 9812: case 9822: {
        const Hit& g = hits_[1];
        const bool y = w_.is('Y');
        cx = (h.at[0] + g.at[0]) * 0.5; cy = (h.at[1] + g.at[1]) * 0.5;
        put(Size, hyp(h.at[0] - g.at[0], h.at[1] - g.at[1]));
        put(ErrSize, var_[Size] - (cycle_ == 9822 ? len('D') : len(y ? 'Y' : 'X')));
        const double ex = cx - nominal_[0], ey = cy - nominal_[1];
        if (cycle_ == 9822) {
            // Along the angle only: across it nothing was measured.
            double ux, uy;
            direction(w_.get('A'), ux, uy);
            const double e = ex * ux + ey * uy;
            put(ErrX, e * ux); put(ErrY, e * uy);
            put(X, nominal_[0] + e * ux); put(Y, nominal_[1] + e * uy);
            error(0, e * ux); error(1, e * uy);
        } else if (y) { put(Y, cy); put(ErrY, ey); error(1, ey); }
        else { put(X, cx); put(ErrX, ex); error(0, ex); }
        metal(external() ? var_[ErrSize] * 0.5 : -var_[ErrSize] * 0.5, 1, external());
        return nullptr;
    }
    case 9814: case 9823:
        round_of(0, cycle_ == 9814 ? 4 : 3, cx, cy, d);
        put(X, cx); put(Y, cy); put(Size, d);
        put(ErrX, cx - nominal_[0]); put(ErrY, cy - nominal_[1]); put(ErrSize, d - len('D'));
        error(0, var_[ErrX]); error(1, var_[ErrY]);
        metal(external() ? var_[ErrSize] * 0.5 : -var_[ErrSize] * 0.5, 1, external());
        return nullptr;
    case 9815: case 9816:
        return reckon_corner();
    case 9817: case 9818: {
        const size_t i = cycle_ == 9817 ? 1 : 0;             // B or A
        const double rise = h.at[2] - hits_[1].at[2], over = len(i ? 'X' : 'Y');
        const double slope = degrees(atan2_d(rise, absd(over))) * (over < 0.0 ? -1.0 : 1.0) * (i ? -1.0 : 1.0);
        put(Z, (h.at[2] + hits_[1].at[2]) * 0.5);
        put(ErrSize, rise);
        put(ErrAngle, slope * p_.way[i]);
        put(Angle, p_.turn[i] + var_[ErrAngle]);
        error(3 + i, var_[ErrAngle]);
        return nullptr;
    }
    case 9819: {
        const size_t n = static_cast<size_t>(w_.get('B', 1.0));
        double worst = -1.0;
        for (size_t i = 0; i < n; ++i) {
            double ux, uy;
            round_of(i * 4, 4, cx, cy, d);
            const double a = w_.get('A') + 360.0 / static_cast<double>(n) * static_cast<double>(i);
            direction(a, ux, uy);
            const double ex = cx - nominal_[0] - ux * len('C') * 0.5, ey = cy - nominal_[1] - uy * len('C') * 0.5;
            print("%u: X%.4f Y%.4f D%.4f, off %.4f", static_cast<unsigned>(i + 1), cx, cy, d, hyp(ex, ey));
            // The worst one decides.
            const double bad = 2.0 * hyp(ex, ey) + absd(d - len('D'));
            if (bad <= worst) continue;
            worst = bad;
            put(X, cx); put(Y, cy); put(Size, d); put(Angle, a);
            put(ErrX, ex); put(ErrY, ey); put(ErrSize, d - len('D'));
        }
        return nullptr;
    }
    case 9820: {
        const size_t i = w_.is('X') ? 0 : w_.is('Y') ? 1 : 2;
        const double at = len(static_cast<char>('X' + i));
        double most = -1e9, least = 1e9;
        for (size_t k = 0; k < hit_count_; ++k) {
            const double left = (at - hits_[k].at[i]) * h.dir[i];
            if (left > most) most = left;
            if (left < least) least = left;
        }
        put(ErrAngle, most); put(Least, least); put(Position, most - least);
        put(static_cast<Var>(X + i), at - least * h.dir[i]);
        error(i, -least * h.dir[i]);
        return nullptr;
    }
    case 9821: {
        d = (h.at[0] - nominal_[0]) * h.dir[0] + (h.at[1] - nominal_[1]) * h.dir[1];
        put(X, h.at[0]); put(Y, h.at[1]); put(Size, d); put(ErrSize, d - len('D'));
        put(ErrX, var_[ErrSize] * h.dir[0]); put(ErrY, var_[ErrSize] * h.dir[1]);
        error(0, var_[ErrX]); error(1, var_[ErrY]);
        metal(-var_[ErrSize], 1, true);
        return nullptr;
    }
    case 9843: {
        const double dx = h.ball[0] - hits_[1].ball[0], dy = h.ball[1] - hits_[1].ball[1];
        put(Angle, degrees(atan2_d(dy, dx)));
        put(ErrSize, w_.is('X') ? dx : dy);
        put(ErrAngle, turned(var_[Angle] - w_.get('A', w_.is('X') ? 90.0 : 0.0), 90.0));
        error(5, var_[ErrAngle] * p_.way[2]);
        return nullptr;
    }
    case 9834:
        return reckon_between();
    case 9880:
        return reckon_ball();
    default:
        return nullptr;
    }
}

// Tolerances and offsets. Null, or why the program must stop.
// Takes metal that a tool left off its length, or off its radius: of a turning tool that is
// its reach, not the radius of its nose. A tool that left metal is smaller than the table says.
const char* Service::correct(size_t row, float by) noexcept {
    auto& table = cnc::offsets::g_service;
    const auto t = table.tool_offsets()[row];
    const bool length = left_by_ == 2, reach = !length && t.kind == ToolKind::Turn;
    if (!length && !reach && t.radius < by) {
        put(Flag, kFlagTool);
        return "the tool would get a negative radius";
    }
    const float to = t.length - (length ? by : 0.0f);
    (void)table.set_tool_value(row, to, t.radius - (length || reach ? 0.0f : by), t.wear);
    (void)table.set_tool_length_vec(row, t.length_x - (reach ? by : 0.0f), t.length_y, to);
    print("T%u %s changed by %.4f", static_cast<unsigned>(row + 1), length ? "length" : reach ? "reach" : "radius", static_cast<double>(-by));
    return nullptr;
}

const char* Service::judge() noexcept {
    static char why[64];
    auto& table = cnc::offsets::g_service;
    const bool sized = given(ErrSize) && cycle_ != 9817 && cycle_ != 9818 && cycle_ != 9843;
    if (w_.is('E') && left_by_ != 0) {
        // What experience adds to the measured size.
        const double e = experience_[static_cast<size_t>(w_.get('E')) - 1];
        var_[Size] += given(Size) ? e : 0.0;
        var_[ErrSize] += e;
        left_ += e * (cycle_ == 9811 ? -(hits_[0].dir[0] + hits_[0].dir[1] + hits_[0].dir[2]) : cycle_ == 9821 ? -1.0 : 0.5 * var_[Metal]);
    }
    if (given(ErrX) || given(ErrY)) {
        if (cycle_ != 9820) put(Position, 2.0 * hyp(var_[ErrX], var_[ErrY]));
    }
    if (w_.is('U')) {
        const double u = absd(len('U'));
        double worst = cycle_ == 9820 ? var_[ErrAngle] : sized ? absd(var_[ErrSize]) : 0.0;
        if (cycle_ != 9820) for (const Var v : {ErrX, ErrY}) if (absd(var_[v]) > worst) worst = absd(var_[v]);
        if (worst > u) {
            put(Flag, cycle_ == 9820 && w_.is('S') ? kFlagStock : kFlagUpper);
            kernel::util::k_snprintf(why, sizeof(why), "off by %.4f, over U: nothing changed", worst);
            return why;
        }
    }
    if (w_.is('T') && left_by_ != 0 && !(w_.is('V') && absd(left_) < absd(len('V')))) {
        const size_t row = static_cast<size_t>(w_.get('T')) - 1;
        if (const char* wrong = correct(row, static_cast<float>(left_ * w_.get('F', 1.0)))) return wrong;
    }
    if (w_.is('S')) {
        const size_t s = static_cast<size_t>(w_.get('S'));
        for (size_t i = 0; i < cnc::offsets::AXIS_COUNT; ++i) {
            if ((shifted_ >> i & 1u) == 0) continue;
            const float by = static_cast<float>(shift_[i]);
            if (s == 0) (void)table.set_external_axis(i, table.external().axis[i] + by);
            else (void)table.set_work_axis(s - 1, i, table.work_offsets()[p_.work].value.axis[i] + by);
        }
    }
    if (w_.is('H') && sized && absd(var_[ErrSize]) > absd(len('H'))) {
        put(Flag, kFlagSize);
        kernel::util::k_snprintf(why, sizeof(why), "the size is off by %.4f", var_[ErrSize]);
        return why;
    }
    if (w_.is('M') && given(Position) && var_[Position] > absd(len('M'))) {
        put(Flag, kFlagPosition);
        kernel::util::k_snprintf(why, sizeof(why), "the position is off by %.4f", var_[Position] * 0.5);
        return why;
    }
    if (w_.is('B') && cycle_ != 9819 && cycle_ != 9823 && given(ErrAngle) && absd(var_[ErrAngle]) > absd(w_.get('B'))) {
        put(Flag, kFlagAngle);
        kernel::util::k_snprintf(why, sizeof(why), "the angle is off by %.4f", var_[ErrAngle]);
        return why;
    }
    return nullptr;
}

void Service::report() noexcept {
    static constexpr struct { Var v; const char* name; } kShown[] = {
        {X, "X"}, {Y, "Y"}, {Z, "Z"}, {Size, "size"}, {Angle, "angle"}, {ErrX, "X off"}, {ErrY, "Y off"},
        {ErrZ, "Z off"}, {ErrSize, "size off"}, {ErrAngle, "angle off"}};
    size_t n = 0;
    message_[0] = '\0';
    const bool corner = cycle_ == 9815 || cycle_ == 9816, stock = cycle_ == 9820;
    if (stock) {
        kernel::util::k_snprintf(message_, sizeof(message_), "stock %.4f to %.4f, uneven by %.4f", var_[Least], var_[ErrAngle], var_[Position]);
    } else for (const auto& s : kShown) {
        if (!given(s.v) || (corner && (s.v == Size || s.v == ErrZ))) continue;
        const int k = kernel::util::k_snprintf(message_ + n, sizeof(message_) - n, "%s%s %.4f", n ? "  " : "", s.name, var_[s.v]);
        if (k < 0 || n + static_cast<size_t>(k) >= sizeof(message_)) break;
        n += static_cast<size_t>(k);
    }
    if (!w_.is('W')) return;
    if (w_.get('W') >= 2.0) { ++part_; feature_ = 0; }
    ++feature_;
    print("part %u, feature %u: P%ld", part_, feature_, cycle_);
    print("%s", message_);
}

void Service::finish() noexcept {
    const char* why = nullptr;
    switch (cycle_) {
    case 9810: break;
    case 9724:
        if (w_.is('F')) fast_ = static_cast<float>(len('F') / 60.0);
        if (w_.is('R')) back_ = static_cast<float>(len('R'));
        if (w_.is('E')) experience_[static_cast<size_t>(w_.get('E')) - 1] = static_cast<float>(len('V'));
        kernel::util::k_snprintf(message_, sizeof(message_), "touches with F%.0f, backs off %.2f mm", static_cast<double>(fast_) * 60.0, static_cast<double>(back_));
        break;
    case 9730:
        if (w_.get('W') >= 2.0) { ++part_; feature_ = 0; }
        print("part %u", part_);
        break;
    case 9830: kept_[static_cast<size_t>(w_.get('K')) - 1] = stylus_; break;
    case 9831:
        if (kept_[static_cast<size_t>(w_.get('K')) - 1].radius[0] <= 0.0f) why = "nothing was kept there";
        else stylus_ = kept_[static_cast<size_t>(w_.get('K')) - 1];
        break;
    case 9881: {
        const double at[3] = {len('X'), len('Y'), len('Z')};
        why = kincal::g_service.begin(len('D'), at);
        kernel::util::k_snprintf(message_, sizeof(message_), "a new calibration of the axes");
        break;
    }
    case 9882: {
        auto& cal = kincal::g_service;
        why = cal.solve();
        if (why) break;
        const auto& r = cal.result();
        kernel::util::k_snprintf(message_, sizeof(message_), "%u positions, off by up to %.4f mm, the fit by %.4f", static_cast<unsigned>(r.poses), r.before_worst, r.after_worst);
        print("%s", message_);
        break;
    }
    case 9801: case 9802: case 9803: case 9804:
        why = calibrate();
        if (!why && w_.is('S')) why = judge();
        break;
    case 9835: {
        // Only after C parts in a row that are out by V, and then by their average.
        auto& s = spc_[static_cast<size_t>(w_.get('M')) - 1];
        const size_t row = static_cast<size_t>(w_.get('T')) - 1;
        if (absd(left_) <= absd(len('V'))) { s = {}; break; }
        s.sum += static_cast<float>(left_); ++s.n;
        if (s.n < w_.get('C', 3.0)) break;
        const float by = s.sum / static_cast<float>(s.n) * static_cast<float>(w_.get('F', 1.0));
        s = {};
        if (w_.is('Z') && left_by_ != 2) { why = "Z: no length was measured"; break; }
        why = correct(row, by);
        break;
    }
    case 9836:
        if (trial_good_ <= 0.0) { why = "even F600 is too fast"; break; }
        kernel::util::k_snprintf(message_, sizeof(message_), "best: G65 P9724 F%.0f R%.2f", trial_good_ * 60.0, trial_);
        put(Size, trial_); put(X, trial_good_ * 60.0);
        print("%s", message_);
        break;
    case 9834:
        if (!w_.is('X') && !w_.is('Y') && !w_.is('Z') && !w_.is('A') && !w_.is('D')) {
            for (size_t i = 0; i < 5; ++i) before_[i] = var_[i];
            have_before_ = true;
            break;
        }
        [[fallthrough]];
    default:
        why = reckon();
        if (why) break;
        if (cycle_ == 9834) {
            // The tool that made the second face, by what the distance is off: too far is
            // metal left if that face looks away from the first one.
            const double out = -(hits_[0].dir[0] * var_[X] + hits_[0].dir[1] * var_[Y] + hits_[0].dir[2] * var_[Z]);
            if (left_by_ != 0) left_ = out < 0.0 ? -var_[ErrSize] : var_[ErrSize];
        }
        why = judge();
        report();
        break;
    }
    if (!why) { state_.store(State::Idle, std::memory_order_release); return; }
    put(Fault, 1.0);
    char keep[64];
    kernel::util::k_snprintf(keep, sizeof(keep), "%s", why);
    fail(keep);
}

} // namespace machine::workprobe
