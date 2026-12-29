// SPDX-License-Identifier: MIT OR Apache-2.0
#include "gear.hpp"

#include "util_math.hpp"

namespace cnc::gear {

using kernel::util::math::kPiD;
using kernel::util::math::sincos_d;
using kernel::util::math::sqrt_d;

double tan_d(double v) noexcept {
    double s = 0.0, c = 1.0;
    sincos_d(v, s, c);
    return s / c;
}

const char* plan_hob(Gear& g, double starts, Setup& out) noexcept {
    constexpr double deg = kPiD / 180.0;
    if (!(g.module >= 0.5 && g.module <= kHobMaxModule)) return "hob module K0.5..2";
    if (g.teeth < 18 || g.teeth > 32 || (starts != 1 && starts != 2) ||
        !(g.helix >= -10*deg && g.helix <= 10*deg) ||
        !(g.pressure >= 20*deg - 1e-12 && g.pressure <= 20*deg + 1e-12))
        return "hob I18..32 J-10..10 R20 P1..2";

    // Starts set the electronic ratio. The 14 gashes only set edge frequency.
    g.cutter_teeth = static_cast<int>(starts);
    g.cutter_radius = kHobDiameter / 2;
    const double pitch = g.cutter_radius - 1.25*g.module;
    const double sn = starts*g.module / (2*pitch);
    g.cutter_helix = kernel::util::math::atan2_d(sn, sqrt_d(1 - sn*sn));
    double sw, cw;
    sincos_d(g.helix, sw, cw);
    out = Setup{};
    out.tilt = -90*deg + g.cutter_helix - g.helix;
    out.spindle = -1;
    out.ratio_num = -g.cutter_teeth;
    out.ratio_den = g.teeth;
    out.pitch_radius = g.module*g.teeth / (2*cw);
    out.centre = out.pitch_radius + pitch;
    out.depth = 2.25*g.module;
    // Round the projected tooth engagement up to whole mm, plus 2 mm each end.
    const double chord = sqrt_d(out.depth * (kHobDiameter - out.depth));
    const int whole = static_cast<int>(chord);
    out.overrun = whole + (chord > whole ? 3 : 2);
    out.turns_per_mm = sw / (kPiD*g.module*g.teeth);
    return nullptr;
}

const char* plan(const Gear& g, int prefer, Setup& out) noexcept {
    const int zw = g.count(), zc = g.cutter_teeth;
    if (zw < 8 || zw > 1000) return "the gear needs 8 to 1000 teeth";
    if (!(g.module >= 0.2 && g.module <= 10.0)) return "the module must be 0.2 to 10";
    if (!(g.pressure > 0.17 && g.pressure < 0.53)) return "pressure angle: 10 to 30 degrees";
    if (!(g.helix > -0.79 && g.helix < 0.79)) return "the helix can be 45 degrees at most";
    if (zc < 8 || g.cutter_radius <= 0.0) return "the cutter's data are missing";
    double sw = 0.0, cw = 1.0, sc = 0.0, cc = 1.0;
    sincos_d(g.helix, sw, cw);
    sincos_d(g.cutter_helix, sc, cc);
    const double rw = g.module * zw / (2.0 * cw), rc = g.module * zc / (2.0 * cc);
    const double addendum = g.cutter_radius - rc;
    if (addendum < 0.9 * g.module || addendum > 1.6 * g.module) return "the cutter does not suit this module";
    if (g.internal() && rc > 0.8 * rw) return "the cutter is too large for this gear";

    // Both teeth point the same way where they touch: at +X of the work that is a tilt
    // of -(b + bc), or bc - b inside a ring, and the opposite at -X.
    Setup s{};
    const double at_plus = g.internal() ? g.cutter_helix - g.helix : -(g.helix + g.cutter_helix);
    const double size = at_plus < 0.0 ? -at_plus : at_plus;
    if (size < 5.0 * kPiD / 180.0 || size > 30.5 * kPiD / 180.0) return "gear and cutter must cross at 5 to 30 degrees";
    s.side = (at_plus < 0.0) == (prefer < 0) ? 1 : -1;
    s.tilt = s.side * at_plus;
    // The front of the cutter must go first: this way the edges slide down the work.
    const int work_ccw = at_plus < 0.0 ? 1 : -1;
    s.spindle = g.internal() ? -work_ccw : work_ccw;
    s.ratio_num = g.internal() ? zc : -zc;
    s.ratio_den = zw;

    s.pitch_radius = rw;
    s.depth = 2.25 * g.module;
    s.centre = g.internal() ? rw + 1.25 * g.module - g.cutter_radius : rw - 1.25 * g.module + g.cutter_radius;
    const double rho = rw * rc / (g.internal() ? rw - rc : rw + rc);
    s.overrun = 1.0 + tan_d(size) * sqrt_d(2.0 * s.depth * rho);
    s.turns_per_mm = sw / (kPiD * g.module * zw);

    // With the spindle at zero a tooth of the cutter points to +X. Where the work
    // touches it is at the cutter's far side if the two are beside each other.
    const double tooth = (s.side > 0) != g.internal() ? kPiD : 0.0;
    const double where = s.side > 0 ? 0.0 : kPiD;
    s.start = -where + tooth * s.ratio_num / s.ratio_den;
    out = s;
    return nullptr;
}

Tolerance grade5(double m, double d, double b) noexcept {
    const double rm = sqrt_d(m), rd = sqrt_d(d), rb = sqrt_d(b);
    return {0.3 * (m + 0.4 * rd) + 4.0, 0.3 * m + 1.25 * rd + 7.0, 3.2 * rm + 0.22 * rd + 0.7, 0.1 * rd + 0.63 * rb + 4.2};
}

} // namespace cnc::gear
