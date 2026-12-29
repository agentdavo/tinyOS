// SPDX-License-Identifier: MIT OR Apache-2.0
// Incremental disturbances about the simulator's ideal unloaded position
// trajectories. This model does not set drive gains on a real machine.
#pragma once
#include "cnc/interpreter.hpp"
#include "util_math.hpp"

namespace hal::wasm::gear_load {
using namespace kernel::util::math;
constexpr double tau = 2*kPiD, dt = .00025;
inline double mag(double x) { return x < 0 ? -x : x; }
inline double max(double a, double b) { return a > b ? a : b; }
inline double clip(double v, double bound) { return v > bound ? bound : v < -bound ? -bound : v; }
inline int32_t nearest(double x) { return static_cast<int32_t>(x < 0 ? x-.5 : x+.5); }

// Error relative to the ideal move, in radians. PI on speed is PD on
// position error. Saturate total effort including the no-load losses.
struct Servo {
    double lag{}, rate{}, motor{}, request{}, peak{}, peak_cut{}, droop{};
    int32_t step(double load, double sign, double inertia, double hz, double base, double limit, int cpr) {
        const double wn = tau*hz;
        request = base + inertia*(wn*wn*lag + 1.6*wn*rate);
        motor = clip(request,limit);
        rate += dt*(load + base - motor)/inertia;
        lag = clip(lag + dt*rate, .25);
        peak = max(peak,mag(motor));
        peak_cut = max(peak_cut,mag(load));
        droop = max(droop,sign*rate*60/tau);
        return nearest(lag*cpr/tau);
    }
};

struct Model {
    Servo s{}, c{};
    bool active{}, feeding{}, saturated{}, failed{}, hob{};
    int pass = -1;
    int32_t phase_peak{}, limit{};
    double radius{}, spindle_cut{}, work_cut{}, load_scale = 1, kc = 1700;
    double s_hz = 160, c_hz = 80, transverse = .15;
    double s_factor{}, c_factor{}, s_sign{}, c_sign{}, c_rpm{}, speed{}, previous{};
    int edges{}, tick{};
    // Bin each tooth space by the axial position where its annulus enters.
    // The cumulative areas make this independent of display and step rates.
    static constexpr int N = 384;
    double area[N+1]{}, reach{};

    template<class Gear>
    void prepare(const Gear& g) {
        const auto& w = g.gear;
        const auto& a = g.setup;
        pass = g.pass;
        const double m = w.module, r = a.pitch_radius, z = w.count();
        double sb,cb,sa,ca,st,ct,sc,cc;
        sincos_d(w.helix,sb,cb);
        sincos_d(w.pressure,sa,ca);
        sincos_d(a.tilt,st,ct);
        sincos_d(w.cutter_helix,sc,cc);
        const double tan_at = sa/(ca*cb), at = atan2_d(tan_at,1);
        const double rb = r/sqrt_d(1+tan_at*tan_at), normal = rb/sqrt_d(1+sb*sb*(rb/r)*(rb/r)/(cb*cb));
        const double rt = hob ? w.cutter_radius-1.25*m : m*w.cutter_teeth/(2*cc);
        const double ratio = w.cutter_teeth/z;
        s_sign = a.spindle;
        c_sign = s_sign*(a.ratio_num < 0 ? -1 : 1);
        edges = hob ? 14 : w.cutter_teeth;
        c_rpm = g.rpm*ratio/(1+g.feed*a.turns_per_mm);
        // Per radian of spindle travel, in the tangent plane. x follows
        // the work velocity. An uncertain transverse force rotates the
        // resultant without changing its power. Either shaft may assist.
        const double u = rt*ct, v = rt*mag(st), work = r*c_rpm/g.rpm;
        const double x = u-work, norm2 = max(.000001,x*x+v*v);
        const double fx = (x-transverse*v)/norm2, fy = (v+transverse*x)/norm2;
        s_factor = u*fx+v*fy;
        c_factor = -r*fx;
        const double depth = a.depth-g.allowance;
        const auto left = [&](int p) {
            if (p < 0) return a.depth;
            if (p+1 >= g.passes) return g.allowance;
            return g.allowance+g.finish+(depth-g.finish)*(1-sqrt_d((p+1.0)/(g.passes-1)));
        };
        const double before = left(pass-1), now = left(pass);
        const double side = w.internal() ? -1 : 1;
        reach = a.overrun;
        for (double& b : area) b = 0;
        for (int i=0;i<N;++i) {
            const double d = (i+.5)*a.depth/N;
            const double R = r+side*(d-1.25*m);
            const double tan_t = sqrt_d(max(0,R*R/(rb*rb)-1));
            const double half = kPiD/(2*z)+side*(tan_t-atan2_d(tan_t,1)-tan_at+at);
            const auto gap = [&](double stock) { return d < stock ? 0.0 : max(0,half-stock*sa/normal); };
            const double da = 2*R*z*(gap(now)-gap(before))*a.depth/N;
            if (da <= 0) continue;
            const double h = d-now;
            const double offset = hob ? sqrt_d(max(0,h*(2*w.cutter_radius-h))) :
                (reach-1)*sqrt_d(h/a.depth);
            const int bin = static_cast<int>(offset*N/reach);
            area[bin < N ? bin+1 : N] += da;
        }
        for (int i=1;i<=N;++i) area[i] += area[i-1];
        speed = 0;
        tick = 0;
    }
    double integral(double h) const {
        if (h<=0) return 0;
        if (h>=reach) return area[N];
        const double at = N*h/reach;
        const int i = static_cast<int>(at);
        return area[i]+(at-i)*(area[i+1]-area[i]);
    }
    template<class Gear>
    void advance(const Gear& g, double axial, double angle, int32_t error, bool lost) {
        if (lost && active) failed = true;
        if (!g.cutting) { active = feeding = false; return; }
        if (!active) {
            s = {}; c = {}; pass = -1;
            saturated = failed = false;
            hob = g.hob;
            radius = g.setup.pitch_radius;
            phase_peak = 0;
            limit = g.limit;
            active = true;
        }
        if (g.pass < g.passes && pass != g.pass) prepare(g);
        feeding = g.step==5 || g.step==6;
        if (feeding && mag(error)>phase_peak) phase_peak = static_cast<int32_t>(mag(error));
        double demand = 0;
        if (feeding) {
            if (tick++ == 0) previous = axial;
            // Filter actual axial travel to suppress count quantisation.
            speed += .0125*((previous-axial)/dt-speed);
            previous = axial;
            const double section = integral(axial-g.bottom)-integral(axial-g.top);
            const double ripple = 1+.20*sin_approx(static_cast<float>(angle*edges - tau*static_cast<int>(angle*edges/tau)));
            // Kienzle screening assumption h=20 um and mc=0.25.
            demand = load_scale*kc*2.65914795*section*max(0,speed)*ripple/(1000*tau*g.rpm/60);
        } else speed=0;
        spindle_cut = demand*s_factor*s_sign;
        work_cut = demand*c_factor*c_sign;
    }
};
inline Model model;
} // namespace hal::wasm::gear_load
