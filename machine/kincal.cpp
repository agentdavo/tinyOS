// SPDX-License-Identifier: MIT OR Apache-2.0

#include "kincal.hpp"

#include "cnc/interpreter.hpp"
#include "cnc/offsets.hpp"
#include "fs/vfs.hpp"
#include "motion/motion.hpp"
#include "toolchanger.hpp"
#include "toolpods.hpp"
#include "util.hpp"
#include "util_math.hpp"

namespace machine::kincal {

Service g_service;

namespace {

using kernel::util::math::sincos_d;
using kernel::util::math::sqrt_d;
using render::kinematic::AxisType;

constexpr double kRad = 0.017453292519943295;
constexpr double kReading = 0.0005;                  // how sure one reading of the ball is, mm
constexpr double kMoved = 0.02;                      // a fit worse than this is no geometry, mm

double absd(double v) noexcept { return v < 0.0 ? -v : v; }
double degrees_of(size_t axis) noexcept {
    return static_cast<double>(motion::g_motion.axis(axis).commanded_position) / motion::g_motion.counts_per_unit(static_cast<uint8_t>(axis));
}
void cross(const double a[3], const double b[3], double out[3]) noexcept {
    out[0] = a[1] * b[2] - a[2] * b[1]; out[1] = a[2] * b[0] - a[0] * b[2]; out[2] = a[0] * b[1] - a[1] * b[0];
}
// q turned by `deg` about the unit vector u through p.
void turn(double q[3], const double p[3], const double u[3], double deg) noexcept {
    double sn = 0.0, cs = 1.0, d[3], s[3];
    sincos_d(deg * kRad, sn, cs);
    for (int i = 0; i < 3; ++i) d[i] = q[i] - p[i];
    cross(u, d, s);
    const double along = (u[0] * d[0] + u[1] * d[1] + u[2] * d[2]) * (1.0 - cs);
    for (int i = 0; i < 3; ++i) q[i] = p[i] + d[i] * cs + s[i] * sn + u[i] * along;
}

// The two shapes of a curve. Neither has a mean or a slope: those are the place of the
// rotary axes and the squares.
double shape(size_t k, double t) noexcept { return k == 0 ? t * t - 1.0 / 3.0 : t * (t * t - 0.6); }
double along(double from, double to, double at) noexcept {
    const double t = to > from ? (2.0 * at - from - to) / (to - from) : 0.0;
    return t < -1.0 ? -1.0 : t > 1.0 ? 1.0 : t;
}
// The motion kernel moves axes 0, 1 and 2 as X, Y and Z.
double units(size_t axis) noexcept { return motion::g_motion.counts_per_unit(static_cast<uint8_t>(axis)); }
int32_t rounded(double v) noexcept { return static_cast<int32_t>(v < 0.0 ? v - 0.5 : v + 0.5); }
double length_of(const double v[3]) noexcept { return sqrt_d(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
// How much further than its encoder says the tilting table has turned, radians.
double twist(const Errors& e, double tilt) noexcept {
    if (e.more[TwistSin] == 0.0 && e.more[TwistCos] == 0.0) return 0.0;
    double sn = 0.0, cs = 1.0;
    sincos_d(tilt * kRad, sn, cs);
    return e.more[TwistSin] * sn + e.more[TwistCos] * (cs - 1.0);
}
static_assert(static_cast<size_t>(motion::Kernel::LEANS) == LEANS && static_cast<size_t>(motion::Kernel::StretchZ) == StretchZ);

} // namespace

double Errors::curve(size_t n, double at) const noexcept {
    const size_t a = n / 2;
    if (!straight(a)) return 0.0;
    const double t = along(from[a], to[a], at);
    return bow[n][0] * shape(0, t) + bow[n][1] * shape(1, t);
}

// What X, Y and Z are moved by at these places of the axes. motion::Kernel::geometry_shift
// has the same in whole counts.
void Service::shift_of(const Errors& e, const double at[3], double tilt, double by[3]) const noexcept {
    by[0] = 0.0; by[1] = e.v[SquareXY] * at[0]; by[2] = e.v[SquareXZ] * at[0] + e.v[SquareYZ] * at[1];
    for (size_t n = 0; n < CURVES; ++n) by[motion::Kernel::straight_target(n)] += e.curve(n, at[n / 2]);
    const double* m = e.more;
    if (e.straight(0) && e.straight(1)) {
        const double tip = at[2] - length_[2], u = along(e.from[0], e.to[0], at[0]), v = along(e.from[1], e.to[1], at[1]);
        by[0] += (m[PitchX] * u + m[RollY] * v) * tip;
        by[1] += m[StretchY] * at[1] + m[YawY] * v * at[0] - (m[RollX] * u + m[PitchY] * v) * tip;
        by[2] += m[StretchZ] * tip - m[RollY] * v * at[0];
    }
    if (m[Droop] != 0.0) {
        double sn = 0.0, cs = 1.0;
        sincos_d(2.0 * tilt * kRad, sn, cs);
        by[line_[0].e[0]] += m[Droop] * sn;
        by[line_[0].e[1]] += m[Droop] * (cs - 1.0);
    }
}

bool Service::load(bool use) noexcept {
    const char* tsv = nullptr;
    size_t len = 0;
    present_ = false;
    if (!kernel::vfs::lookup("system/machine/kinematic_default_5axis.tsv", tsv, len) || !render::kinematic::load_chain_from_tsv(live_, tsv, len)) return false;
    return attach(live_, use);
}

bool Service::attach(const render::kinematic::KinematicChain& chain, bool use) noexcept {
    present_ = false;
    nominal_ = chain;
    use_ = use;
    const auto f = render::kinematic::find_tool_frames(nominal_);
    if (f.tool_link < 0 || f.work_link < 0) return false;
    for (int i = f.tool_link; i >= 0; i = nominal_.axes[i].parent_index) if (nominal_.axes[i].type == AxisType::Rotary) return false;
    // From the table down to the base.
    size_t n = 0;
    work_ = static_cast<size_t>(f.work_link);
    for (int i = f.work_link; i >= 0; i = nominal_.axes[i].parent_index) {
        const auto& a = nominal_.axes[i];
        if (a.type == AxisType::Linear) return false;        // a table that also slides: not here yet
        if (a.type != AxisType::Rotary) continue;
        if (n == 2 || a.motion_axis < 0) return false;
        Line& l = line_[1 - n++];
        l.link = static_cast<size_t>(i);
        l.axis = static_cast<size_t>(a.motion_axis);
        l.letter = a.name[0];
        const double d[3] = {a.axis_direction.x, a.axis_direction.y, a.axis_direction.z};
        const double len = sqrt_d(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        if (len <= 0.0) return false;
        size_t k = 0;
        for (size_t j = 0; j < 3; ++j) { l.dir[j] = d[j] / len; if (absd(d[j]) > absd(d[k])) k = j; l.at[j] = 0.0; }
        l.e[0] = static_cast<uint8_t>((k + 1) % 3); l.e[1] = static_cast<uint8_t>((k + 2) % 3);
        for (int j = i; j >= 0; j = nominal_.axes[j].parent_index) {
            const auto& o = nominal_.axes[j].origin_offset;
            l.at[0] += static_cast<double>(o.x); l.at[1] += static_cast<double>(o.y); l.at[2] += static_cast<double>(o.z);
        }
    }
    if (n != 2 || nominal_.axis_count >= render::kinematic::MAX_AXES) return false;
    present_ = true;
    rebuild();
    return true;
}

// The chain with its rotary axes where they really are. With both at 0 the table's own
// frame must still be the machine's, so a link that takes the shift back ends it.
void Service::rebuild() noexcept {
    live_ = nominal_;
    double off[2][3]{};
    for (size_t n = 0; n < 2; ++n) {
        const double* v = applied_.v + 4 * n;
        const Line& l = line_[n];
        double w[3]{}, u[3];
        for (size_t k = 0; k < 2; ++k) { off[n][l.e[k]] = v[k]; w[l.e[k]] = v[2 + k]; }
        cross(w, l.dir, u);
        for (size_t i = 0; i < 3; ++i) u[i] += l.dir[i];
        const double len = sqrt_d(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
        live_.axes[l.link].axis_direction = {static_cast<float>(u[0] / len), static_cast<float>(u[1] / len), static_cast<float>(u[2] / len)};
    }
    const auto shift = [](render::gles1::Vec3f& o, double x, double y, double z) {
        o.x += static_cast<float>(x); o.y += static_cast<float>(y); o.z += static_cast<float>(z);
    };
    shift(live_.axes[line_[0].link].origin_offset, off[0][0], off[0][1], off[0][2]);
    shift(live_.axes[line_[1].link].origin_offset, off[1][0] - off[0][0], off[1][1] - off[0][1], off[1][2] - off[0][2]);
    auto& face = live_.axes[live_.axis_count];
    face = {};
    kernel::util::k_snprintf(face.name, sizeof(face.name), "face");
    face.parent_index = static_cast<int8_t>(work_);
    shift(face.origin_offset, -off[1][0], -off[1][1], -off[1][2]);
    ++live_.axis_count;
    if (use_ || any_applied()) cnc::interp::g_runtime.set_tcp_chain(&live_);
    else if (cnc::interp::g_runtime.tcp_chain() == &live_) cnc::interp::g_runtime.set_tcp_chain(nullptr);
}

// From the table to the machine, or back.
void Service::carry(const double x[], const double t[2], double q[3], bool back) const noexcept {
    double p[2][3], u[2][3];
    for (size_t n = 0; n < 2; ++n) {
        const double* v = x + 4 * n;
        const Line& l = line_[n];
        double w[3]{};
        for (size_t i = 0; i < 3; ++i) p[n][i] = l.at[i];
        for (size_t k = 0; k < 2; ++k) { p[n][l.e[k]] += v[k]; w[l.e[k]] = v[2 + k]; }
        cross(w, l.dir, u[n]);
        for (size_t i = 0; i < 3; ++i) u[n][i] += l.dir[i];
        const double len = sqrt_d(u[n][0] * u[n][0] + u[n][1] * u[n][1] + u[n][2] * u[n][2]);
        for (double& c : u[n]) c /= len;
    }
    if (back) { turn(q, p[0], u[0], -t[0]); turn(q, p[1], u[1], -t[1]); }
    else      { turn(q, p[1], u[1], t[1]);  turn(q, p[0], u[0], t[0]); }
}

// How far the ball was from where these errors would put it. `as_set`: from where the
// control expects it now, with all that is corrected.
void Service::miss(const double x[], const Pose& p, bool as_set, double r[3]) const noexcept {
    double q[3] = {x[BALL], x[BALL + 1], x[BALL + 2]}, by[3];
    if (as_set) {
        carry(x, p.turn, q, false);
        for (size_t i = 0; i < 3; ++i) r[i] = p.at[i] - q[i];
        return;
    }
    const Errors e = errors_of(x, from_, to_);
    const double t[2] = {p.held + twist(e, p.turn[0]) / kRad, p.turn[1]};
    carry(x, t, q, false);
    shift_of(e, p.axis, p.turn[0], by);
    for (size_t i = 0; i < 3; ++i) r[i] = p.put[i] - q[i] - by[i];
}

// Least squares over the unknowns in `free`, the others stay. False if the positions do
// not tell them apart.
bool Service::fit(double x[], const uint8_t free[], size_t n, bool as_set, double sure[]) noexcept {
    static double a[ALL][ALL], b[ALL], inv[ALL][ALL];        // only one program probes at a time
    for (int round = 0; round < 8; ++round) {
        double sum = 0.0;
        size_t rows = 0;
        for (size_t i = 0; i < n; ++i) { b[i] = 0.0; for (size_t j = 0; j < n; ++j) a[i][j] = 0.0; }
        for (size_t k = 0; k < count_; ++k) {
            const Pose& p = pose_[k];
            if (p.check) continue;
            double r[3], g[ALL][3]{};
            miss(x, p, as_set, r);
            for (size_t i = 0; i < n; ++i) {
                const size_t f = free[i];
                if (f >= SquareXY && f < EXTRA) {            // these are in there as they are
                    if (f == SquareXY) g[i][1] = -p.axis[0];
                    else if (f < BOW) g[i][2] = -p.axis[f - SquareXZ];
                    else {
                        const size_t c = (f - BOW) / SHAPES;
                        g[i][motion::Kernel::straight_target(c)] = -shape((f - BOW) % SHAPES, along(from_[c / 2], to_[c / 2], p.axis[c / 2]));
                    }
                    continue;
                }
                constexpr double h = 1e-4;
                double hi[3], lo[3];
                const double was = x[f];
                x[f] = was + h; miss(x, p, as_set, hi);
                x[f] = was - h; miss(x, p, as_set, lo);
                x[f] = was;
                for (size_t c = 0; c < 3; ++c) g[i][c] = (hi[c] - lo[c]) / (2.0 * h);
            }
            for (size_t c = 0; c < 3; ++c) {
                ++rows;
                sum += r[c] * r[c];
                for (size_t i = 0; i < n; ++i) { b[i] -= g[i][c] * r[c]; for (size_t j = 0; j < n; ++j) a[i][j] += g[i][c] * g[j][c]; }
            }
        }
        // What the designer says about the sag counts like one more reading, as sure as he is.
        if (const auto& known = toolpods::g_service.sag(); known.used) {
            const double said[3] = {known.twist * 1e-9, known.twist_level * 1e-9, known.droop * 1e-6};
            for (size_t i = 0; i < n; ++i) {
                if (free[i] < EXTRA + TwistSin || free[i] >= BALL) continue;
                const size_t k = free[i] - (EXTRA + TwistSin);
                const double w = kReading / (k < 2 ? known.twist_sure * 1e-9 : known.droop_sure * 1e-6), r = (x[free[i]] - said[k]) * w;
                ++rows;
                sum += r * r; b[i] -= w * r; a[i][i] += w * w;
            }
        }
        if (rows <= n) return false;
        // Scaled, so that millimetres and radians count the same, then turned around by
        // Gauss-Jordan. The matrix is symmetric and positive: the diagonal is the pivot.
        double scale[ALL];
        for (size_t i = 0; i < n; ++i) { if (a[i][i] < 1e-9) return false; scale[i] = 1.0 / sqrt_d(a[i][i]); }
        for (size_t i = 0; i < n; ++i) for (size_t j = 0; j < n; ++j) { a[i][j] *= scale[i] * scale[j]; inv[i][j] = i == j ? 1.0 : 0.0; }
        for (size_t i = 0; i < n; ++i) {
            const double d = a[i][i];
            if (d < 1e-4) return false;
            for (size_t j = 0; j < n; ++j) { a[i][j] /= d; inv[i][j] /= d; }
            for (size_t k = 0; k < n; ++k) {
                if (k == i) continue;
                const double m = a[k][i];
                for (size_t j = 0; j < n; ++j) { a[k][j] -= m * a[i][j]; inv[k][j] -= m * inv[i][j]; }
            }
        }
        double most = 0.0;
        for (size_t i = 0; i < n; ++i) {
            double by = 0.0;
            for (size_t j = 0; j < n; ++j) by += inv[i][j] * scale[i] * scale[j] * b[j];
            x[free[i]] += by;
            if (absd(by) > most) most = absd(by);
        }
        if (sure) for (size_t i = 0; i < n; ++i) sure[free[i]] = sqrt_d(sum / static_cast<double>(rows - n) * inv[i][i]) * scale[i];
        if (most < 1e-9) break;
    }
    return true;
}

Service::Square Service::square() noexcept {
    const auto& m = motion::g_motion;
    if (!m.geometry_enabled()) return {};
    return {m.get_geometry_error("XY"), m.get_geometry_error("XZ"), m.get_geometry_error("YZ"), true};
}

void Service::turns(double out[2]) const noexcept { for (size_t n = 0; n < 2; ++n) out[n] = degrees_of(line_[n].axis); }

const char* Service::begin(double size, const double ball[3]) noexcept {
    if (!present_) return "this machine has no two rotary axes under its table";
    if (size < 5.0 || size > 100.0) return "D must be 5 to 100 mm";
    size_ = size;
    for (size_t i = 0; i < 3; ++i) ball_[i] = ball[i];
    count_ = 0;
    ++changes_;
    result_ = {};
    then_ = square();
    collecting_ = true;
    return nullptr;
}

const char* Service::expect(double at[3]) const noexcept {
    if (!collecting_) return "begin with G65 P9881";
    double t[2];
    turns(t);
    for (size_t i = 0; i < 3; ++i) at[i] = ball_[i];
    carry(applied_.v, t, at, false);
    return nullptr;
}

const char* Service::add(const double at[3], const double length[3], bool check) noexcept {
    if (!collecting_) return "begin with G65 P9881";
    if (count_ >= MAX_POSES) return "at most 60 positions";
    Pose& p = pose_[count_++];
    turns(p.turn);
    p.check = check;
    p.held = p.turn[0] + motion::g_motion.tilt_shift() / motion::g_motion.counts_per_unit(static_cast<uint8_t>(line_[0].axis));
    int32_t c[3], by[3];
    for (size_t i = 0; i < 3; ++i) {
        p.at[i] = ball_[i] = at[i];
        length_[i] = length[i];
        p.axis[i] = at[i] + length[i];
        c[i] = rounded(p.axis[i] * units(i));
    }
    // What the motion kernel moves them by there.
    motion::g_motion.geometry_shift(c[0], c[1], c[2], by);
    for (size_t i = 0; i < 3; ++i) p.put[i] = at[i] + by[i] / units(i);
    carry(applied_.v, p.turn, ball_, true);                  // the next one is found from here
    ++changes_;
    return nullptr;
}

// The errors that the control puts right at this moment.
Errors Service::in_force() const noexcept {
    Errors e = applied_;
    const Square now = square();
    e.v[SquareXY] = now.xy * 1e-6; e.v[SquareXZ] = now.xz * 1e-6; e.v[SquareYZ] = now.yz * 1e-6;
    if (!now.on || !motion::g_motion.straightness_set()) {
        for (size_t a = 0; a < 3; ++a) e.from[a] = e.to[a] = 0.0;
        for (double& m : e.more) m = 0.0;
    }
    return e;
}

// One more fit, from x on, with the curves and the first `more` of the other errors free too.
bool Service::attempt(double x[], double sure[], size_t curves, size_t more) noexcept {
    static double y[ALL], s[ALL];
    static uint8_t free[ALL];
    size_t n = 0;
    for (size_t i = 0; i < ALL; ++i) {
        y[i] = x[i]; s[i] = 0.0;
        if (i >= BOW && i < BOW + curves) y[i] = 0.0;
        if (i < BOW + curves || i >= BALL || (i >= EXTRA && i < EXTRA + more)) free[n++] = static_cast<uint8_t>(i);
    }
    if (!fit(y, free, n, false, s)) return false;
    for (size_t i = 0; i < ALL; ++i) { x[i] = y[i]; sure[i] = s[i]; }
    return true;
}

const char* Service::solve() noexcept {
    if (!collecting_) return "begin with G65 P9881";
    size_t used = 0;
    for (size_t k = 0; k < count_; ++k) used += pose_[k].check ? 0 : 1;
    if (used < MIN_POSES) return "too few positions of the ball";
    const Square now = square();
    if (now.on != then_.on || now.xy != then_.xy || now.xz != then_.xz || now.yz != then_.yz) return "the geometry was changed in between";
    const auto judge = [this](const double x[], bool as_set, bool check, double& rms, double& worst) {
        double sum = 0.0;
        size_t n = 0;
        worst = 0.0;
        for (size_t k = 0; k < count_; ++k) {
            if (pose_[k].check != check) continue;
            double r[3];
            miss(x, pose_[k], as_set, r);
            const double d = length_of(r);
            sum += d * d; ++n;
            if (d > worst) worst = d;
        }
        rms = n != 0 ? sqrt_d(sum / static_cast<double>(n)) : 0.0;
        return n;
    };
    Result out{};
    out.used = in_force();
    out.with = any_applied() || now.on;
    static double x[ALL], sure[ALL];
    static uint8_t free[ALL];
    for (size_t i = 0; i < ALL; ++i) { x[i] = sure[i] = 0.0; free[i] = static_cast<uint8_t>(i); }
    // As the machine is set now: only the place of the ball is free.
    for (size_t i = 0; i < LINES; ++i) x[i] = applied_.v[i];
    for (size_t i = 0; i < 3; ++i) x[BALL + i] = ball_[i];
    if (!fit(x, free + BALL, 3, true, nullptr)) return "the positions make no sense";
    (void)judge(x, true, false, out.before_rms, out.before_worst);
    // Then the 11 errors. The others stay as they are in use, if they are.
    for (size_t i = SquareXY; i < PARAMS; ++i) x[i] = out.used.v[i];
    for (size_t a = 0; a < 3; ++a) { from_[a] = out.used.from[a]; to_[a] = out.used.to[a]; }
    for (size_t c = 0; c < CURVES; ++c) for (size_t k = 0; k < SHAPES; ++k) x[BOW + c * SHAPES + k] = out.used.straight(c / 2) ? out.used.bow[c][k] : 0.0;
    for (size_t i = 0; i < MORE; ++i) x[EXTRA + i] = out.used.more[i];
    if (!attempt(x, sure, 0, 0)) return "these positions do not show all errors: use two tilts, and turn the table all round at each";
    if (used >= CURVE_POSES) {
        double f[3], t[3];
        bool wide = true;
        for (size_t a = 0; a < 3; ++a) {
            f[a] = from_[a]; t[a] = to_[a];
            from_[a] = 1e9; to_[a] = -1e9;
            for (size_t k = 0; k < count_; ++k) if (!pose_[k].check) {
                if (pose_[k].axis[a] < from_[a]) from_[a] = pose_[k].axis[a];
                if (pose_[k].axis[a] > to_[a]) to_[a] = pose_[k].axis[a];
            }
            wide = wide && to_[a] - from_[a] >= 20.0;
        }
        constexpr size_t kCurves = CURVES * SHAPES;
        if (wide && attempt(x, sure, kCurves, 0)) {
            out.curves = true;
            if (used >= LEAN_POSES) {
                out.leans = attempt(x, sure, kCurves, LEANS);
                out.sag = out.leans && attempt(x, sure, kCurves, MORE);
            }
            for (size_t i = BOW; i < EXTRA; ++i) if (sure[i] > out.curve_sure) out.curve_sure = sure[i];
        } else for (size_t a = 0; a < 3; ++a) { from_[a] = f[a]; to_[a] = t[a]; }
    }
    out.poses = judge(x, false, false, out.after_rms, out.after_worst);
    out.checks = judge(x, false, true, out.check_rms, out.check_worst);
    out.found = errors_of(x, from_, to_);
    out.sure = errors_of(sure, from_, to_);
    for (size_t i = 0; i < ALL; ++i) x_[i] = x[i];
    volume(out);
    out.done = true;
    result_ = out;
    collecting_ = false;
    ++changes_;
    return nullptr;
}

Errors Service::errors_of(const double x[], const double from[3], const double to[3]) noexcept {
    Errors e{};
    for (size_t i = 0; i < PARAMS; ++i) e.v[i] = x[i];
    for (size_t n = 0; n < CURVES; ++n) for (size_t k = 0; k < SHAPES; ++k) e.bow[n][k] = x[BOW + n * SHAPES + k];
    for (size_t i = 0; i < MORE; ++i) e.more[i] = x[EXTRA + i];
    for (size_t a = 0; a < 3; ++a) { e.from[a] = from[a]; e.to[a] = to[a]; }
    return e;
}

void Service::off(const Errors& real, const Errors& used, const double w[3], const double t[2], double e[3]) const noexcept {
    double q[3] = {w[0], w[1], w[2]}, axis[3], put[3], is[3];
    carry(used.v, t, q, false);
    for (size_t i = 0; i < 3; ++i) axis[i] = q[i] + length_[i];
    shift_of(used, axis, t[0], put);
    shift_of(real, axis, t[0], is);
    for (size_t i = 0; i < 3; ++i) q[i] += put[i] - is[i];
    const double turned[2] = {t[0] + (twist(real, t[0]) - twist(used, t[0])) / kRad, t[1]};
    carry(real.v, turned, q, true);
    for (size_t i = 0; i < 3; ++i) e[i] = q[i] - w[i];
}

void Service::shift(const Errors& e, const double axis[3], double by[3]) const noexcept { shift_of(e, axis, 0.0, by); }

void Service::tick() const noexcept {
    const size_t row = toolchanger::g_service.present() ? toolchanger::g_service.row() : cnc::interp::g_runtime.channel_state(0).active_tool;
    const auto& tools = cnc::offsets::g_service.tool_offsets();
    motion::g_motion.set_tool_reach(row < tools.size() ? rounded(static_cast<double>(tools[row].length) * units(2)) : 0);
}

// Where the ball stood, half as far out and over the middle, at five tilts and twelve
// places round, once the work zero is set at the ball with both axes at 0.
void Service::volume(Result& r) const noexcept {
    double least = 1e9, most = -1e9;
    for (size_t k = 0; k < count_; ++k) { const double t = pose_[k].turn[0]; if (t < least) least = t; if (t > most) most = t; }
    for (int which = 0; which < 2; ++which) {
        static const Errors none{};
        const Errors& used = which == 0 ? none : r.used;
        double worst = 0.0, sum = 0.0, zero[3], e[3];
        const double level[2] = {0.0, 0.0};
        off(r.found, used, x_ + BALL, level, zero);
        int n = 0;
        for (int out = 0; out < 3; ++out) for (int i = 0; i < 5; ++i) for (int j = 0; j < 12; ++j, ++n) {
            const double w[3] = {x_[BALL] * 0.5 * out, x_[BALL + 1] * 0.5 * out, x_[BALL + 2]}, t[2] = {least + (most - least) * i / 4.0, 30.0 * j};
            off(r.found, used, w, t, e);
            for (size_t c = 0; c < 3; ++c) e[c] -= zero[c];
            const double d = length_of(e);
            sum += d;
            if (d > worst) worst = d;
        }
        (which == 0 ? r.drawn_worst : r.used_worst) = worst;
        (which == 0 ? r.drawn_mean : r.used_mean) = sum / n;
    }
}

bool Service::reach(double from[3], double to[3]) const noexcept {
    if (!result_.done) return false;
    for (size_t a = 0; a < 3; ++a) {
        from[a] = 1e9; to[a] = -1e9;
        for (size_t k = 0; k < count_; ++k) {
            const double at = pose_[k].axis[a];
            if (at < from[a]) from[a] = at;
            if (at > to[a]) to[a] = at;
        }
    }
    return true;
}

bool Service::dot(size_t k, size_t n, double& at, double& v) const noexcept {
    if (!result_.done || !result_.curves || k >= count_ || n >= CURVES) return false;
    double r[3];
    miss(x_, pose_[k], false, r);
    at = pose_[k].axis[n / 2];
    v = result_.found.curve(n, at) + r[motion::Kernel::straight_target(n)];
    return true;
}

// Hands the curves to the motion kernel, which has them in force with the squares.
bool Service::straighten() noexcept {
    using motion::Kernel;
    static int32_t table[Kernel::STRAIGHT_TABLES][Kernel::STRAIGHT_POINTS];
    const Errors& e = applied_;
    if (!e.straight(0) || !e.straight(1) || !e.straight(2)) { motion::g_motion.clear_straightness(); motion::g_motion.clear_leans(); return true; }
    int32_t from[3], to[3];
    for (size_t a = 0; a < 3; ++a) { from[a] = rounded(e.from[a] * units(a)); to[a] = rounded(e.to[a] * units(a)); }
    for (size_t n = 0; n < CURVES; ++n) for (size_t i = 0; i < Kernel::STRAIGHT_POINTS; ++i) {
        const double at = e.from[n / 2] + (e.to[n / 2] - e.from[n / 2]) * static_cast<double>(i) / static_cast<double>(Kernel::STRAIGHT_POINTS - 1);
        table[n][i] = rounded(e.curve(n, at) * units(Kernel::straight_target(n)));
    }
    int32_t lean[Kernel::LEANS];
    for (size_t i = 0; i < Kernel::LEANS; ++i) { if (absd(e.more[i]) > 0.002) return false; lean[i] = rounded(e.more[i] * 1e9); }
    if (!motion::g_motion.set_straightness(from, to, table) || !motion::g_motion.set_leans(lean)) return false;
    if (!present_) return true;
    // Half a turn each way, more than any table tilts.
    static int32_t sag[3][Kernel::STRAIGHT_POINTS];
    const Line& l = line_[0];
    constexpr double kEnd = 120.0;
    for (size_t i = 0; i < Kernel::STRAIGHT_POINTS; ++i) {
        const double a = -kEnd + 2.0 * kEnd * static_cast<double>(i) / static_cast<double>(Kernel::STRAIGHT_POINTS - 1);
        double sn = 0.0, cs = 1.0;
        sincos_d(2.0 * a * kRad, sn, cs);
        sag[0][i] = rounded(-twist(e, a) / kRad * units(l.axis));
        sag[1][i] = rounded(e.more[Droop] * sn * units(l.e[0]));
        sag[2][i] = rounded(e.more[Droop] * (cs - 1.0) * units(l.e[1]));
    }
    return motion::g_motion.set_tilt_sag(l.axis, l.e[0], l.e[1], rounded(-kEnd * units(l.axis)), rounded(kEnd * units(l.axis)), sag);
}

const char* Service::refuse() const noexcept {
    if (!present_) return "this machine has no two rotary axes under its table";
    for (size_t c = 0; c < cnc::programs::MAX_CHANNELS; ++c) if (cnc::interp::g_runtime.executing(c)) return "stop the program first";
    if (motion::g_motion.path_axes() != 0 || motion::g_motion.stop_active()) return "the machine is moving";
    return nullptr;
}

const char* Service::apply() noexcept {
    if (const char* why = refuse()) return why;
    if (!result_.done) return "nothing was measured";
    if (result_.after_worst > kMoved) return "the ball does not fit any geometry: is it loose?";
    auto& m = motion::g_motion;
    const auto micro = [](double v) { return static_cast<int32_t>(v * 1e6 + (v < 0.0 ? -0.5 : 0.5)); };
    const int32_t xy = micro(result_.found.v[SquareXY]), xz = micro(result_.found.v[SquareXZ]), yz = micro(result_.found.v[SquareYZ]);
    for (const int32_t v : {xy, xz, yz}) if (v > motion::MAX_SQUARE_URAD || v < -motion::MAX_SQUARE_URAD) return "X, Y and Z are too far from square: that is a job for a spanner";
    const Errors was = applied_;
    applied_ = result_.found;
    if (!straighten()) {
        applied_ = was;
        (void)straighten();
        return "the axes are too far from straight, or were not measured far enough";
    }
    if (!m.set_geometry_error("XY", xy) || !m.set_geometry_error("XZ", xz) || !m.set_geometry_error("YZ", yz) || !m.enable_geometry(true)) return "the motion kernel refused";
    rebuild();
    collecting_ = false;
    ++changes_;
    return nullptr;
}

const char* Service::clear() noexcept {
    if (const char* why = refuse()) return why;
    auto& m = motion::g_motion;
    (void)m.set_geometry_error("XY", 0); (void)m.set_geometry_error("XZ", 0); (void)m.set_geometry_error("YZ", 0);
    (void)m.enable_geometry(false);
    applied_ = {};
    (void)straighten();
    rebuild();
    collecting_ = false;
    ++changes_;
    return nullptr;
}

void Service::restore(const Errors& e) noexcept {
    applied_ = e;
    if (!straighten()) motion::g_motion.clear_straightness();
    if (present_) rebuild();
    ++changes_;
}

bool Service::any_applied() const noexcept {
    for (size_t i = 0; i < LINES; ++i) if (applied_.v[i] != 0.0) return true;
    return applied_.straight(0);
}

void Service::name(size_t param, char* out, size_t size) const noexcept {
    static constexpr const char* kSquare[] = {"X TO Y", "X TO Z", "Y TO Z"};
    if (param >= SquareXY) { kernel::util::k_snprintf(out, size, "%s, FROM SQUARE", param < PARAMS ? kSquare[param - SquareXY] : "?"); return; }
    const Line& l = line_[param / 4];
    kernel::util::k_snprintf(out, size, "%c: LINE %s %c", l.letter, param % 4 < 2 ? "OFF IN" : "TILTED ABOUT", "XYZ"[l.e[param % 2]]);
}

void Service::name_more(size_t which, char* out, size_t size) const noexcept {
    static constexpr const char* kName[MORE] = {"X: PITCH (ABOUT Y)", "X: ROLL (ABOUT X)", "Y: PITCH (ABOUT X)", "Y: ROLL (ABOUT Y)", "Y: YAW (ABOUT Z)",
                                                "Y LONGER THAN X", "Z LONGER THAN X", "TWIST ON ITS SIDE", "TWIST UPSIDE DOWN", "DROOP"};
    if (which >= MORE) { kernel::util::k_snprintf(out, size, "?"); return; }
    if (which < TwistSin) kernel::util::k_snprintf(out, size, "%s", kName[which]);
    else kernel::util::k_snprintf(out, size, "%c: %s", line_[0].letter, kName[which]);
}

} // namespace machine::kincal
