// SPDX-License-Identifier: MIT OR Apache-2.0
// Where the axes of a five-axis machine really are, found with a ball on its table.
//
// The probe measures the centre of the ball at several angles of the two rotary axes
// under the table (G65 P9881, P9880 K1, P9882). From where the ball went, a least
// squares fit finds the 11 errors that an assembled machine has, named as in ISO 230-1:
//   for each rotary axis, where its line runs (2) and which way it points (2)
//   how far X, Y and Z are from square to each other (3)
// and where the ball stands (3), which nobody has to know. With 20 positions or more it
// also finds how straight X, Y and Z run where the ball has been: a bow and an S for each
// of the six curves. Positions that are only there to check take no part in the fit.
//
// Once applied, tool tip control (G43.4) turns about the real lines, and the motion
// kernel moves X, Y and Z a little so that the three are square and straight. Straight only
// where the ball has been: beyond that the last value stays. The size of the errors along
// an axis, such as the pitch of a screw, is not in here: a ball does not show them apart
// from its own place.
#pragma once

#include "render/kinematic_model.hpp"

#include <cstddef>
#include <cstdint>

namespace machine::kincal {

// Lines in mm, angles in radians. "First" is the rotary axis next to the base. Off and
// tilt go by the two machine axes that are square to it, in the order X, Y, Z, X.
enum Param : uint8_t { FirstOff0 = 0, FirstOff1, FirstTilt0, FirstTilt1, SecondOff0, SecondOff1, SecondTilt0, SecondTilt1, SquareXY, SquareXZ, SquareYZ, PARAMS };
inline constexpr size_t LINES = SquareXY;           // the part that is about the rotary axes
inline constexpr size_t CURVES = 6, SHAPES = 2;     // straightness: X in Y, X in Z, Y in X, Y in Z, Z in X, Z in Y

struct Errors {
    double v[PARAMS]{};
    double bow[CURVES][SHAPES]{};                   // mm: t^2 - 1/3 and t^3 - 0.6 t, with t from -1 to 1
    double from[3]{}, to[3]{};                      // where X, Y and Z were measured, mm; from = to: not at all
    // What has to be added to the other axis at `at` of the curve's own.
    double curve(size_t n, double at) const noexcept;
    bool   straight(size_t axis) const noexcept { return to[axis] > from[axis]; }
};

struct Result {
    bool   done = false;
    Errors found{}, sure{};                         // and how sure each one is (one sigma)
    double before_rms = 0.0, before_worst = 0.0;    // how far the ball was from where it should be, mm
    double after_rms = 0.0, after_worst = 0.0;
    double check_rms = 0.0, check_worst = 0.0;      // the same for positions that the fit has not seen
    size_t poses = 0, checks = 0;
    bool   curves = false;                          // straightness was found too
    double curve_sure = 0.0;                        // the least certain of its numbers, mm
    // What was corrected while the ball was measured. `with`: anything at all.
    Errors used{};
    bool   with = false;
    // The tip over the table, anywhere where the ball was: as the machine was drawn, and
    // with `used`. Worst and mean, mm.
    double drawn_worst = 0.0, drawn_mean = 0.0, used_worst = 0.0, used_mean = 0.0;
};

class Service {
public:
    static constexpr size_t MAX_POSES = 60, MIN_POSES = 7, CURVE_POSES = 20;

    // The machine as it was drawn. `use` hands it to tool tip control at once; without,
    // that happens when a calibration is applied. False: not two rotary axes under the table.
    bool attach(const render::kinematic::KinematicChain& chain, bool use) noexcept;
    // The same with the machine's kinematics file.
    bool load(bool use) noexcept;
    bool present() const noexcept { return present_; }
    // Letter of the rotary axis, 0 = the one next to the base.
    char letter(size_t which) const noexcept { return line_[which & 1].letter; }

    // A new set of positions. `ball`: about where it is, mm from the middle of the table.
    const char* begin(double size, const double ball[3]) noexcept;
    bool   collecting() const noexcept { return collecting_; }
    double size() const noexcept { return size_; }
    // Where it should be now that the rotary axes stand as they do; machine position of
    // the tool tip. Null, or why nobody knows.
    const char* expect(double at[3]) const noexcept;
    // `length`: from the tip to the place that machine zero was set with, mm. `check`: only
    // to see whether the result also holds there.
    const char* add(const double at[3], const double length[3], bool check) noexcept;
    const char* solve() noexcept;

    size_t poses() const noexcept { return count_; }
    const Result& result() const noexcept { return result_; }
    const Errors& applied() const noexcept { return applied_; }
    bool   any_applied() const noexcept;
    const char* apply() noexcept;
    const char* clear() noexcept;                   // back to the drawing
    // How far the tip is from where a program wants it over the table, mm: a machine that
    // is `real` and corrects `used`, at the place w of the table and these angles.
    void   off(const Errors& real, const Errors& used, const double w[3], const double turn[2], double e[3]) const noexcept;
    // What X, Y and Z are moved by where the axes stand there; the tip of an axis left alone
    // is off by minus that.
    void   shift(const Errors& e, const double axis[3], double by[3]) const noexcept;
    // The part of X, Y and Z that the ball has reached, places of the axes; false without a result.
    bool   reach(double from[3], double to[3]) const noexcept;
    double tip(size_t axis) const noexcept { return length_[axis]; }    // from the place of the axis down to the tip
    Errors in_force() const noexcept;               // what is put right at this moment
    // Where position k has shown curve n: `at` along its axis, `v` as Errors::curve(). For the page.
    bool   dot(size_t k, size_t n, double& at, double& v) const noexcept;
    uint32_t changes() const noexcept { return changes_; }

    // From a saved setup: all but square, which the motion kernel keeps.
    void   restore(const Errors& e) noexcept;

    // "A LINE IN Y", "XY SQUARE".
    void   name(size_t param, char* out, size_t size) const noexcept;

private:
    struct Line { size_t link = 0, axis = 0; char letter = '?'; uint8_t e[2]{}; double at[3]{}, dir[3]{}; };
    // `at`: the ball as the control sees it, `put`: with all that is corrected, `axis`: where
    // X, Y and Z stood.
    struct Pose { double turn[2]; double at[3], put[3], axis[3]; bool check; };
    struct Square { int32_t xy = 0, xz = 0, yz = 0; bool on = false; };
    static constexpr size_t BOW = PARAMS, BALL = BOW + CURVES * SHAPES, ALL = BALL + 3;    // the unknowns

    static Square square() noexcept;
    static Errors errors_of(const double x[], const double from[3], const double to[3]) noexcept;
    bool straighten() noexcept;
    void volume(Result& r) const noexcept;
    void turns(double out[2]) const noexcept;
    void carry(const double x[], const double turn[2], double q[3], bool back) const noexcept;
    void miss(const double x[], const Pose& p, bool as_set, double r[3]) const noexcept;
    bool fit(double x[], const uint8_t free[], size_t n, bool as_set, double sure[]) noexcept;
    void rebuild() noexcept;
    const char* refuse() const noexcept;

    render::kinematic::KinematicChain nominal_{}, live_{};
    bool   present_ = false, use_ = false;
    Line   line_[2]{};
    size_t work_ = 0;
    double size_ = 20.0;
    double ball_[3]{};
    bool   collecting_ = false;
    Square then_{};
    Pose   pose_[MAX_POSES]{};
    size_t count_ = 0;
    double from_[3]{}, to_[3]{};                    // where the ball was, for each axis
    double length_[3]{};                            // of the probe, as P9880 had it
    double x_[ALL]{};
    uint32_t changes_ = 0;
    Result result_{};
    Errors applied_{};
};

extern Service g_service;

} // namespace machine::kincal
