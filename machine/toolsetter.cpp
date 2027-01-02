// SPDX-License-Identifier: MIT OR Apache-2.0

#include "toolsetter.hpp"

#include "automation/signals.hpp"
#include "cnc/offsets.hpp"
#include "machine_registry.hpp"
#include "motion/motion.hpp"
#include "spindlelock.hpp"
#include "toolpods.hpp"
#include "ui/operator_api.hpp"
#include "util.hpp"
#include "util_math.hpp"

namespace machine::toolsetter {

Service g_service;

namespace {

using cnc::offsets::ToolKind;

constexpr double kFast = 40.0, kSearch = 8.0;            // mm/s; 8 = 480 mm/min
constexpr double kSlow = 1.0, kSlowTurning = 1.0 / 6.0;  // the second touch
constexpr double kNear = 10.0;                           // search from here, mm
constexpr double kPast = 5.0;                            // and as far behind it
constexpr double kBeside = 5.0;                          // tip below the disc's top
constexpr double kBack = 0.3;
constexpr double kLargest = 25.0;                        // radius of a tool not yet measured

// Use the same approach envelope for selecting the number of passes and
// planning them. A nominally small new cutter can still need the full search.
constexpr double side_reach(double radius, double nominal, bool known) noexcept {
    return radius + (known ? nominal : nominal + 2.0 > kLargest ? nominal + 2.0 : kLargest);
}
constexpr int32_t kRpm = -800;                           // backwards
// In a beam each edge shows only once per turn, so: fast round, slowly in.
constexpr double kSlowLaser = 0.04, kBackLaser = 0.12;
constexpr int32_t kRpmLaser = 3000;
constexpr int32_t kEdgeToBeam = 270'000;                 // the edge points along +Y

constexpr double kBehind = 0.5;                          // the edge of an insert, where its width is taken
constexpr double kSharp = 0.004;                         // an end radius cannot be told from none

constexpr size_t kLengthLegs = 6, kSideLegs = 7, kCornerLegs = 5, kWidthLegs = 12, kHeights = 3;

double counts(double mm) noexcept { return mm * motion::COUNTS_PER_UNIT; }
double mm(int32_t c) noexcept { return static_cast<double>(c) / motion::COUNTS_PER_UNIT; }
int32_t whole(double c) noexcept { return static_cast<int32_t>(c < 0 ? c - 0.5 : c + 0.5); }
size_t spindle() noexcept { return static_cast<size_t>(kernel::ui::operator_api::spindle_axis_index()); }
const cnc::offsets::ToolOffset& tool(size_t row) noexcept { return cnc::offsets::g_service.tool_offsets()[row]; }

bool rotary_cutter(ToolKind kind) noexcept {
#ifdef __wasm__
    // The virtual setter models the hob's swept envelope. Physical hob
    // probing needs a qualified approach to the teeth and arbor first.
    if (kind == ToolKind::Hob) return true;
#endif
    return kind == ToolKind::Mill || kind == ToolKind::Skive || kind == ToolKind::Master;
}

// A turning tool that reaches nowhere has its tip on the spindle axis.
bool has_side(const cnc::offsets::ToolOffset& t) noexcept {
    return rotary_cutter(t.kind) || (t.kind == ToolKind::Turn && t.length_x > 0.0f);
}
// A machine that has a calibration pin is calibrated with nothing else.
bool have_master() noexcept {
    for (const auto& t : cnc::offsets::g_service.tool_offsets()) if (t.kind == ToolKind::Master) return true;
    return false;
}
bool of_setter(Job job) noexcept { return job == Job::Calibrate || job == Job::Height; }
// How deep beside the disc the widest part of a tool gets: a round insert is widest
// at its radius, a square one that stands on its corner about 9 mm up.
double beside(const cnc::offsets::ToolOffset& t) noexcept {
    const double radius = static_cast<double>(t.radius), corner = static_cast<double>(t.corner), width = static_cast<double>(t.width);
    if (t.kind == ToolKind::Drill) return radius * 0.6 + 2.0;      // above its point
    if (t.kind != ToolKind::Turn && corner + 1.0 > kBeside) return corner + 1.0;
    if (t.insert == 'E' || t.insert == 'G') return width * (t.insert == 'G' ? 0.5 : 1.0);
    return t.kind != ToolKind::Turn ? kBeside : t.insert == 'S' ? kBeside + 5.0 : kBeside + (t.insert == 'R' ? radius * 0.5 : 0.0);
}

// The end radius to expect, and the heights above the tip to look at it.
double expected(const cnc::offsets::ToolOffset& t) noexcept { return static_cast<double>(t.kind == ToolKind::Turn ? t.radius : t.corner); }
double height(const cnc::offsets::ToolOffset& t, size_t i) noexcept {
    constexpr double part[kHeights] = {0.15, 0.3, 0.5};
    const double c = expected(t);
    return part[i] * (c > 0.2 ? c : 0.2);
}

} // namespace

void Service::bind_signal() const noexcept {
    const auto& s = toolpods::g_service.setter();
    if (!s.used) return;
    for (size_t i = 0; i < g_registry.signal_binding_count(); ++i) {
        const auto* b = g_registry.signal_binding(i);
        if (!b || !b->used || b->source != Registry::SignalSource::EcDi || b->master == 0xFF || b->slave == 0xFF) continue;
        if (kernel::util::kstrcmp(b->name, s.signal) == 0) motion::g_motion.bind_touch(b->master, b->slave, b->bit);
    }
}

bool Service::present() const noexcept { return toolpods::g_service.setter().used; }

const char* Service::start(size_t row, Job job, bool check, float limit_mm) noexcept {
    auto& m = motion::g_motion;
    if (!present()) return "no tool setter";
    if (busy()) return "already measuring";
    if (row >= cnc::offsets::TOOL_OFFSET_COUNT) return "not in the tool table";
    if (!motion::Kernel::cycle_permitted()) return motion::Kernel::cycle_refusal();
    if (m.estop_latched() || m.stop_active() || m.hold_active()) return "the machine is stopped";
    for (size_t i = 0; i < 3; ++i) {
        const auto& a = m.axis(i);
        if (a.fault_latched || !a.enabled || !a.drive || !a.drive->live()) return "the drives are off";
    }
    const bool laser = toolpods::g_service.setter().laser;
    bool wet = false;
    if (laser && ((automation::signals::get_named_signal_bool("coolant_flood", wet) && wet) ||
                  (automation::signals::get_named_signal_bool("coolant_mist", wet) && wet))) return "coolant blocks the beam (M9 first)";
    if (m.touch_active()) return laser ? "something is in the beam" : "its signal is on already";
    if (m.axis(spindle()).mode == motion::Mode::CSV && m.axis(spindle()).velocity_goal != 0) return "stop the spindle first";
    const auto& t = tool(row);
    if (t.kind == ToolKind::Turn && t.length_x < 0.0f) return "the reach must not be negative";
    const bool lathe = t.kind == ToolKind::Turn;
    if (t.kind == ToolKind::Probe) return "a probe is not measured here";
    if (of_setter(job) && t.kind != ToolKind::Master && have_master()) return "only with the calibration pin";
    if (!of_setter(job) && t.kind == ToolKind::Master) return "this is the pin: M37 P3 or P7";
    if (job == Job::Corner || job == Job::Width || (job == Job::Side && t.kind == ToolKind::Drill)) {
        if (!laser) return "only a laser setter can do this";
    }
    if (job == Job::Corner) {
        if (t.kind != ToolKind::Mill && !lathe) return "this tool has no end radius";
        if (lathe && t.length_x <= 0.0f) return "its nose is on the spindle axis";
        if (lathe && (t.insert == 'S' || t.insert == 'E' || t.insert == 'G')) return "not with this insert";
    }
    if (job == Job::Width) {
        if (!lathe || (t.insert != 'G' && t.insert != 'E')) return "only for grooving and threading inserts";
        if (t.width <= 0.0f) return "the table has no width for it";
    }
    if (job == Job::Side && !has_side(t) && t.kind != ToolKind::Drill) return "this tool has no side to measure";
    if (job == Job::Side && !t.measured) return "measure its length first";
    if (job == Job::Wear && !t.measured) return "measure it when it is new";
    row_ = row; job_ = job; check_ = check;
    limit_ = limit_mm > 0.0f ? limit_mm : !check ? 0.0f : of_setter(job) ? 0.01f : job == Job::Length ? 0.5f : job == Job::Corner ? 0.05f : 0.2f;
    length_too_ = job != Job::Side;
    z_hit_ = toolpods::g_service.setter().z + t.length;
    laser_ = laser; middle_ = 0.0;
    turning_ = rotary_cutter(t.kind) || (laser && t.kind == ToolKind::Drill);
    detail_ = 0.0f;
    lock_mdeg_ = laser ? kEdgeToBeam : t.angle_mdeg;
    dx_ = laser ? 0.0 : 1.0; dy_ = laser ? 1.0 : 0.0;
    nominal_ = t.kind == ToolKind::Turn ? t.length_x : t.radius;
    if (t.kind == ToolKind::Turn) {
        double s = 0.0, c = 1.0;
        kernel::util::math::sincos_d(lock_mdeg_ * kernel::util::math::kPiD / 180'000.0, s, c);
        dx_ = c; dy_ = -s;                        // the spindle turns clockwise from above
    }
    // From both sides the place of the beam falls out. Where the axis has no room for that behind it,
    // the tool is taken from the front alone, and the place counts that M37 P3 found.
    const auto& across = m.axis(laser ? 1 : 0);
    const auto& at = toolpods::g_service.setter();
    const double behind = mm(across.sw_limit_pos_counts) - static_cast<double>(laser ? at.y : at.x);
    const bool known = t.measured || of_setter(job) || check || t.kind == ToolKind::Drill;
    one_side_ = !of_setter(job) && t.kind != ToolKind::Turn && across.sw_limits_active &&
                behind - side_reach(at.radius, nominal_, known) < 2.0;
    leg_ = 0; phase_ = 0;
    epoch_ = m.stop_epoch();
    spindlelock::g_service.begin();
    kernel::util::k_snprintf(message_, sizeof(message_), "measuring T%u", static_cast<unsigned>(t.tool));
    state_.store(State::Working, std::memory_order_release);
    return nullptr;
}

size_t Service::sides() const noexcept {
    const auto& t = tool(row_);
    if (job_ == Job::Length || job_ == Job::Height) return 0;
    if (job_ == Job::Side && t.kind == ToolKind::Drill) return one_side_ ? 1 : 2;
    return !has_side(t) ? 0 : t.kind == ToolKind::Turn || one_side_ ? 1 : 2;      // a cutter from both sides
}

Service::Place Service::place(size_t n) const noexcept {
    const size_t down = check_ && job_ == Job::Length ? 4 : length_too_ ? kLengthLegs : 2;
    if (n < down) return {Part::Length, n, 0};
    n -= down;
    if (n < sides() * kSideLegs) return {Part::Side, n % kSideLegs, n / kSideLegs};
    n -= sides() * kSideLegs;
    if (job_ == Job::Corner) {
        if (n < kHeights * kCornerLegs) return {Part::Corner, n % kCornerLegs, n / kCornerLegs};
        n -= kHeights * kCornerLegs;
    }
    if (job_ == Job::Width) {
        if (n < kWidthLegs) return {Part::Width, n, 0};
        n -= kWidthLegs;
    }
    return {n == 0 ? Part::Up : Part::Done, 0, 0};
}

// Backing off, the first cycles may still have the trigger on.
bool Service::leaves(size_t n) const noexcept {
    const Place at = place(n);
    switch (at.part) {
        case Part::Length: return at.k == 0 || at.k == 4;
        case Part::Side:   return (at.k == 0 && length_too_) || at.k == 4 || at.k == 6;
        case Part::Corner: return at.k == 2 || at.k == 4;
        case Part::Width:  return at.k == 3 || at.k == 5 || at.k == 9 || at.k == 11;
        default:           return true;
    }
}

// The way of the tool. The spindle axis is where X and Y are; Z is the position
// of the tip of the zero tool, `length` above that of this one.
bool Service::leg(size_t n, Leg& out) noexcept {
    const auto& s = toolpods::g_service.setter();
    const auto& t = tool(row_);
    const auto& m = motion::g_motion;
    const bool lathe = t.kind == ToolKind::Turn;
    const bool known = t.measured || of_setter(job_) || check_;
    const double here[3] = {mm(m.axis(0).commanded_position), mm(m.axis(1).commanded_position), mm(m.axis(2).commanded_position)};
    const double slow = !turning_ ? kSlow : laser_ ? kSlowLaser : kSlowTurning;
    const double back = laser_ ? kBackLaser : kBack;
    const Place at = place(n);
    // `d` from the spindle axis to the setter, on this way in.
    const double way = lathe || sides() < 2 || (at.part == Part::Side && at.pass == 0) ? 1.0 : -1.0;
    const auto go = [&](double d, double z, double v, bool search) {
        out = {s.x - way * dx_ * d, s.y - way * dy_ * d, z, v, search};
    };
    // How far beside the tool a search begins: kNear, or less where the axis ends before that.
    const auto near = [&](double d) {
        const auto& a = m.axis(dy_ != 0.0 ? 1 : 0);
        const double beam = dy_ != 0.0 ? s.y : s.x, dir = -way * (dy_ != 0.0 ? dy_ : dx_);
        const double room = (dir > 0.0 ? mm(a.sw_limit_pos_counts) - beam : beam - mm(a.sw_limit_neg_counts)) - d;
        return d + (a.sw_limits_active && room >= 2.0 && room < kNear ? room : kNear);
    };
    switch (at.part) {
    case Part::Length: {
        // Over the disc with an edge: a cutter has none in its middle. A beam sees them all.
        // It passes the middle of the nose of a turning tool, which is as low as the tool
        // gets; right at its end, an insert a little short would never break it.
        const double nose = !laser_ || nominal_ <= 0.0 ? 0.0 : t.insert == 'E' ? 4.0 : t.insert == 'G' ? 1.0 : t.radius > 0.3f ? static_cast<double>(t.radius) : 0.3;
        const double off = lathe ? nominal_ - nose : !laser_ && (t.kind == ToolKind::Mill || t.kind == ToolKind::Skive) && nominal_ > 3.0 ? nominal_ - 2.0 : 0.0;
        const double x = s.x - dx_ * off, y = s.y - dy_ * off, top = s.z + t.length;
        const bool quick = check_ && job_ == Job::Length;
        // Only the clear traverse to 2 mm above the beam on a measured tool.
        const double approach = quick && laser_ && t.measured ? 110.0 : 100.0;
        switch (at.k) {
            case 0: out = {here[0], here[1], here[2] > s.z_safe ? here[2] : static_cast<double>(s.z_safe), 200.0, false}; break;
            case 1: out = {x, y, s.z_safe, 200.0, false}; break;
            case 2: out = {x, y, quick ? top + 2.0 : known ? top + kNear : s.z_safe, approach, false}; break;
            // One that was never measured can end anywhere below.
            case 3: out = {x, y, quick ? top - limit_ : known ? top - kPast : mm(m.axis(2).sw_limit_neg_counts) + 1.0, known ? kSearch : kFast, true}; break;
            case 4: out = {x, y, first_ + back, kFast, false}; break;
            default: out = {x, y, first_ - 1.0, slow, true}; break;
        }
        return true;
    }
    case Part::Side: {
        const bool sure = known || lathe || t.kind == ToolKind::Drill;
        const double reach = side_reach(s.radius, nominal_, sure), above = z_hit_ + kBeside, z = z_hit_ - beside(t);
        switch (at.k) {
            case 0: out = {here[0], here[1], above, 100.0, false}; break;
            case 1: go(near(reach), above, 100.0, false); break;
            case 2: go(near(reach), z, kFast, false); break;
            case 3: go(sure ? reach - kPast : s.radius, z, kSearch, true); break;
            case 4: go(first_ + back, z, kFast, false); break;
            case 5: go(first_ - 1.0, z, slow, true); break;
            default: go(near(first_), z, kFast, false); break;
        }
        return true;
    }
    case Part::Corner: {
        const double z = z_hit_ - height(t, at.pass), most = lathe ? expected(t) * 2.0 + 1.0 : nominal_;
        switch (at.k) {
            case 0: go(edge_ + 1.0, z, kFast, false); break;
            case 1: go(edge_ > most ? edge_ - most : 0.0, z, kSearch, true); break;
            case 2: go(first_ + back, z, kFast, false); break;
            case 3: go(first_ - 1.0, z, slow, true); break;
            default: go(edge_ + 1.0, z, kFast, false); break;
        }
        return true;
    }
    case Part::Width: {
        // The lower face from above, then the upper one from below.
        const double d = edge_ - kBehind, under = z_hit_ - t.width - (t.insert == 'G' ? 2.0 : 4.0);
        switch (at.k) {
            case 0: go(edge_ + 2.0, z_hit_ + 2.0, kFast, false); break;
            case 1: go(d, z_hit_ + 2.0, kFast, false); break;
            case 2: go(d, z_hit_ - 3.0, kSearch, true); break;
            case 3: go(d, first_ + back, kFast, false); break;
            case 4: go(d, first_ - 1.0, slow, true); break;
            case 5: go(edge_ + 2.0, here[2], kFast, false); break;
            case 6: go(edge_ + 2.0, under, kFast, false); break;
            case 7: go(d, under, kFast, false); break;
            case 8: go(d, z_hit_, kSearch, true); break;
            case 9: go(d, first_ - back, kFast, false); break;
            case 10: go(d, first_ + 1.0, slow, true); break;
            default: go(edge_ + 2.0, here[2], kFast, false); break;
        }
        return true;
    }
    case Part::Up:
        out = {here[0], here[1], s.z_safe, 200.0, false};
        return true;
    default:
        return false;
    }
}

// Keeps what a touch found: a height, or the distance of the spindle from the
// middle of the disc.
void Service::take(size_t n) noexcept {
    const auto& s = toolpods::g_service.setter();
    auto& m = motion::g_motion;
    const Place at = place(n);
    if (at.part == Part::Length || at.part == Part::Width) {
        first_ = mm(m.touched_at(2));
        if (at.part == Part::Length && at.k == 5) z_hit_ = first_;
        if (at.part == Part::Width && at.k == 4) low_ = first_;
        if (at.part == Part::Width && at.k == 10) high_ = first_;
        return;
    }
    const double ex = s.x - mm(m.touched_at(0)), ey = s.y - mm(m.touched_at(1));
    const double d = ex * dx_ + ey * dy_;
    first_ = d < 0 ? -d : d;
    if (at.part == Part::Corner) {
        if (at.k != 3) return;
        // A circle that touches both the end and the side: `back` behind the side at
        // `up` above the end, it has the radius back + up + sqrt(2 back up).
        const double back = edge_ - first_, up = height(tool(row_), at.pass);
        round_[at.pass] = back < kSharp ? -1.0 : back + up + kernel::util::math::sqrt_d(2.0 * back * up);
        return;
    }
    if (at.k != 5) return;
    edge_ = first_;
    if (at.pass == 0) { second_ = d; return; }
    middle_ = (second_ + d) * 0.5;
    second_ = (second_ - d) * 0.5;
}

void Service::end_motion() noexcept {
    for (size_t i = 0; i < 3; ++i) motion::g_motion.stop_axis(i);
    (void)motion::g_motion.set_axis_velocity(spindle(), 0);
}

int32_t Service::held_at(size_t row) const noexcept {
    const auto& t = tool(row);
    return t.kind != ToolKind::Turn ? -1 : toolpods::g_service.setter().laser ? kEdgeToBeam : t.angle_mdeg;
}

void Service::fail(const char* why) noexcept {
    end_motion();
    kernel::util::k_snprintf(message_, sizeof(message_), "T%u: %s", static_cast<unsigned>(tool(row_).tool), why);
    state_.store(State::Failed, std::memory_order_release);
}

void Service::finish() noexcept {
    (void)motion::g_motion.set_axis_velocity(spindle(), 0);
    const auto& s = toolpods::g_service.setter();
    const auto& t = tool(row_);
    auto& table = cnc::offsets::g_service;
    const bool lathe = t.kind == ToolKind::Turn;
    if (of_setter(job_)) { finish_setter(); return; }
    length_ = length_too_ ? static_cast<float>(z_hit_ - s.z) : t.length;
    side_   = sides() != 0 ? static_cast<float>(second_ - s.radius) : lathe ? t.length_x : t.radius;
    char why[48];
    if (const char* wrong = judge(why, sizeof(why))) { fail(wrong); return; }
    const char* what = lathe ? "reach" : "radius";
    float shown = side_;
    if (job_ == Job::Corner) { what = "end radius"; shown = detail_; }
    if (job_ == Job::Width) { what = t.insert == 'G' ? "width" : "point at"; shown = detail_; }
    if (!check_) {
        const float wear = job_ == Job::Wear ? t.wear + t.length - t.aged_length - length_ : job_ == Job::Measure || job_ == Job::Length ? 0.0f : t.wear;
        if (job_ == Job::Wear) { what = "wear"; shown = wear; }
        (void)table.set_tool_value(row_, length_, lathe ? job_ == Job::Corner ? detail_ : t.radius : side_, wear);
        (void)table.set_tool_length_vec(row_, lathe ? side_ : 0.0f, 0.0f, length_);
        (void)table.set_tool_shape(row_, !lathe && job_ == Job::Corner ? detail_ : t.corner, job_ == Job::Width ? detail_ : t.width);
        (void)table.set_tool_measured(row_, true);
        if (job_ == Job::Wear && limit_ > 0.0f && wear > limit_) {
            kernel::util::k_snprintf(why, sizeof(why), "worn by %.3f mm, more than %.3f", static_cast<double>(wear), static_cast<double>(limit_));
            fail(why);
            return;
        }
    }
    if (check_ && job_ == Job::Length) kernel::util::k_snprintf(message_, sizeof(message_), "T%u is there and whole", static_cast<unsigned>(t.tool));
    else kernel::util::k_snprintf(message_, sizeof(message_), "T%u length %.4f %s %.4f", static_cast<unsigned>(t.tool), static_cast<double>(length_), what, static_cast<double>(shown));
    state_.store(State::Idle, std::memory_order_release);
}

// Where the setter is, and how far that is from where it was before.
void Service::finish_setter() noexcept {
    const auto& s = toolpods::g_service.setter();
    const auto& t = tool(row_);
    const bool wide = laser_ && has_side(t) && job_ == Job::Calibrate;
    // The beam also gets its place in Y and the width at which it counts as broken.
    const double up = z_hit_ - t.length - s.z, back = wide ? -middle_ * dy_ : 0.0;
    const double thick = wide ? second_ - t.radius - s.radius : 0.0;
    if (check_) {
        double worst = up;
        const double others[2] = {back, thick};
        for (const double d : others) if ((d < 0 ? -d : d) > (worst < 0 ? -worst : worst)) worst = d;
        if ((worst < 0 ? -worst : worst) > static_cast<double>(limit_)) {
            char why[48];
            kernel::util::k_snprintf(why, sizeof(why), "the setter is off by %.4f mm", worst);
            fail(why);
            return;
        }
    } else {
        toolpods::g_service.set_setter_place(s.x, static_cast<float>(s.y + back), static_cast<float>(s.z + up));
        if (wide) toolpods::g_service.set_setter_radius(static_cast<float>(s.radius + thick));
    }
    if (wide) kernel::util::k_snprintf(message_, sizeof(message_), "setter %s: Z %.4f  Y %.4f  dia %.4f", check_ ? "is off by" : "moved", up, back, 2.0 * thick);
    else kernel::util::k_snprintf(message_, sizeof(message_), "setter %s: Z %.4f", check_ ? "is off by" : "moved", up);
    state_.store(State::Idle, std::memory_order_release);
}

// Works out `detail_`, and says what is wrong with the tool, or null.
const char* Service::judge(char* why, size_t size) noexcept {
    const auto& t = tool(row_);
    if (job_ == Job::Corner) {
        double sum = 0.0, least = 1e9, most = 0.0;
        int n = 0;
        for (const double r : round_) if (r >= 0.0) { sum += r; ++n; if (r < least) least = r; if (r > most) most = r; }
        // Above its rounding the edge is straight and says nothing; one or two are left then.
        detail_ = n == 0 ? 0.0f : static_cast<float>(sum / n);
        if (n > 1 && most - least > 0.02 + 0.05 * detail_) return "its end is not round, chipped?";
    }
    if (job_ == Job::Width) detail_ = static_cast<float>(t.insert == 'G' ? low_ - high_ : z_hit_ - (low_ + high_) * 0.5);
    // The reach was taken at the height the table gives for the point. Beside the real
    // one, a 60 degree point is shorter.
    if (job_ == Job::Width && t.insert == 'E') side_ += kernel::util::math::absf(detail_ - t.width) * 1.7320508f;
    if (!check_ || job_ == Job::Length) return nullptr;
    float worst = 0.0f;
    const auto look = [&](float is, float was) {
        const float d = is - was;
        if (kernel::util::math::absf(d) > kernel::util::math::absf(worst)) worst = d;
    };
    if (length_too_) look(length_, t.length);
    if (sides() != 0) look(side_, t.kind == ToolKind::Turn ? t.length_x : t.radius);
    if (kernel::util::math::absf(worst) <= limit_ && job_ == Job::Corner) look(detail_, static_cast<float>(expected(t)));
    if (kernel::util::math::absf(worst) <= limit_ && job_ == Job::Width) look(detail_, t.width);
    if (kernel::util::math::absf(worst) <= limit_) return nullptr;
    kernel::util::k_snprintf(why, size, "off by %.3f mm, broken?", static_cast<double>(worst));
    return why;
}

void Service::tick() noexcept {
    if (!busy()) return;
    auto& m = motion::g_motion;
    if (m.stop_epoch() != epoch_ || m.estop_latched()) { fail("stopped"); return; }
    if (m.channel(0).state == motion::ChannelState::Fault) { fail("an axis has a fault"); return; }
    if (m.hold_active() || !motion::Kernel::cycle_permitted()) return;
    Leg to{};
    if (!leg(leg_, to)) { finish(); return; }
    if (phase_ == 0) {
        // Before it goes down: the spindle turns backwards, or is locked.
        if (leg_ == 1) {
            auto& s = m.axis(spindle());
            auto& ring = spindlelock::g_service;
            using spindlelock::Got;
            if (turning_) {
                const Got up = ring.lift();
                if (up == Got::Failed) fail(ring.problem());
                if (up != Got::Done) return;
                const int32_t rpm = laser_ ? kRpmLaser : kRpm;
                if (s.target_velocity != rpm) { (void)m.set_axis_velocity(spindle(), rpm, epoch_); return; }
            } else if (tool(row_).kind == ToolKind::Turn && s.turn.steps != 0) {
                const Got held = ring.hold(lock_mdeg_, epoch_);
                if (held == Got::Failed) fail(ring.problem());
                if (held != Got::Done) return;
            }
        }
        goal_[0] = whole(counts(to.x)); goal_[1] = whole(counts(to.y)); goal_[2] = whole(counts(to.z));
        double way = 0.0;
        for (size_t i = 0; i < 3; ++i) {
            const auto& a = m.axis(i);
            if (a.sw_limits_active && (goal_[i] < a.sw_limit_neg_counts || goal_[i] > a.sw_limit_pos_counts)) {
                fail("the setter is out of reach");
                return;
            }
            const double d = static_cast<double>(goal_[i]) - a.commanded_position;
            way += d * d;
        }
        m.arm_touch();                            // also if it is there already: forgets the last touch
        if (way > 0.0) {
            int32_t targets[motion::MAX_AXES]{};
            for (size_t i = 0; i < 3; ++i) targets[i] = goal_[i];
            motion::MoveInfo info{};
            info.seconds = kernel::util::math::sqrt_d(way) / counts(to.mm_s);
            if (!m.sync_move(7u, targets, 0, motion::um(10), 3, 20000, false, 0, nullptr, epoch_, &info)) {
                fail("a move was refused");
                return;
            }
        }
        phase_ = 1;
        return;
    }
    if (phase_ == 1 && m.touched()) {
        if (!to.search && !leaves(leg_)) { fail("touched the setter on the way"); return; }
        if (to.search) {
            for (size_t i = 0; i < 3; ++i) m.stop_axis(i);
            phase_ = 2;
            return;
        }
    }
    if ((m.path_axes() & 7u) != 0) return;
    for (size_t i = 0; i < 3; ++i) if (m.axis_stopping(i)) return;
    if (phase_ == 1 && to.search) { fail(check_ && job_ == Job::Length ? "too short or missing: broken" : "not found at the setter, broken?"); return; }
    if (phase_ == 2) take(leg_);
    phase_ = 0;
    ++leg_;
}

} // namespace machine::toolsetter
