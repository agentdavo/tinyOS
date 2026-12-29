// SPDX-License-Identifier: MIT OR Apache-2.0
// Geometry of power skiving. The cutter stands upright, the table tilts under it, and
// the common normal of the two axes is X. Lengths in mm, angles in radians, seen from
// above; a helix is positive if it is right-handed.

#ifndef CNC_GEAR_HPP
#define CNC_GEAR_HPP

namespace cnc::gear {

struct Gear {
    int    teeth = 0;                   // negative: internal
    double module = 0.0;                // normal
    double helix = 0.0;
    double pressure = 0.0;              // normal
    int    cutter_teeth = 0;
    double cutter_helix = 0.0;
    double cutter_radius = 0.0;         // over the tips
    bool   internal() const noexcept { return teeth < 0; }
    int    count() const noexcept { return teeth < 0 ? -teeth : teeth; }
};

struct Setup {
    double tilt = 0.0;                  // of the work's axis towards +Y
    int    side = 1;                    // the cutter is at +X or -X of the work
    int    spindle = 1;                 // 1 = clockwise, M3
    int    ratio_num = 0;               // turns of the table, clockwise, per turn of the
    int    ratio_den = 1;               // spindle, clockwise
    double pitch_radius = 0.0;
    double centre = 0.0;                // distance of the axes at full depth
    double depth = 0.0;
    double overrun = 0.0;               // beyond each end of the teeth
    double turns_per_mm = 0.0;          // of the table along the gear, for the helix
    double start = 0.0;                 // table, clockwise, for a tooth space at its zero
};

// Null, or what is wrong. `prefer`: the sign of the tilt the machine has more room for.
const char* plan(const Gear& g, int prefer, Setup& out) noexcept;

// Virtual RH hob with a 22 mm bore. M81 and the operator page share this geometry.
constexpr double kHobDiameter = 50.0;
constexpr double kHobMaxModule = 2.0;
const char* plan_hob(Gear& g, double starts, Setup& out) noexcept;

// ISO 1328-1 (1995), grade 5, micrometres. Written down from memory of the formulas and
// not checked against the standard: compare them before a gear is accepted by them.
struct Tolerance { double pitch, total_pitch, profile, lead; };
Tolerance grade5(double module, double pitch_diameter, double width) noexcept;

double tan_d(double v) noexcept;

} // namespace cnc::gear

#endif
