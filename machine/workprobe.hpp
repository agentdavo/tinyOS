// SPDX-License-Identifier: MIT OR Apache-2.0
// Measuring the workpiece with a touch probe in the spindle, such as a Renishaw RMP400
// with its radio interface RMI-Q, on a machine whose tool file has a `probe` line.
//
// Programs call the cycles as they would call Renishaw's Inspection Plus, with the same
// numbers and the same letters: G65 P98xx. The cycles themselves are miniOS's own.
//
//   P9832  on: turns the spindle to 0 and holds it, then wakes the probe      P9833  off
//   P9810  protected move X Y Z F; M1 only sets the flag if it touches
//   calibration:
//     P9801 Z T     length, on a face whose height is known
//     P9802 D (Z)   how far the ball is off the spindle axis, with the axis on the
//                   centre of a ring or pin
//     P9802 D Z A180   the same on a ring, pin or ball that is only about there: once
//                   more with the spindle half a turn on tells them apart
//     P9803 D (Z S) radius of the ball in X and Y
//     P9804 D (Z S) and in twelve directions, which P9821 to P9823 need
//     P9830 K, P9831 K   keep and fetch all of that for one of several styli
//   measuring:
//     P9811 X|Y|Z   a face            P9812 X|Y (Z R)   web or pocket
//     P9814 D (Z R) bore or boss      P9815, P9816 X Y (I J)  corner inside, outside
//     P9821 A D     a face at an angle     P9822 A D (Z R)    web or pocket at an angle
//     P9823 A B C D (Z R)  bore or boss from three points
//     P9817 X Z, P9818 Y Z  slope along X or Y, for the rotary axis B or A
//     P9819 C D Z|K (A B)   holes or bosses on a pitch circle
//     P9820 X|Y|Z with pairs of I J K   how uneven the stock is
//     P9843 X|Y D (A)  angle of a face in the plane. With S, which is not in
//                   Renishaw's, it turns the work offset of C.
//     P9834         from the feature before the last to the last one
//   the axes of a five-axis machine, miniOS's own (machine/kincal.hpp):
//     P9880 D Z (A)   the centre of a ball, from above it; Z is the height of the centre.
//                   Its sides are touched at 45 degrees and so on, or from A on, clear of
//                   a stem that lies along X or Y.
//     P9881 D X Y Z   a new calibration: the ball and its centre on the table, from the
//                   middle of the table's face
//     P9880 K1      goes to where the ball should be now, measures it and keeps it
//     P9882         what is wrong with the axes. The page 5-AXIS shows and applies it.
//   and P9835 T M (a tool corrected from several parts), P9836 (how fast it may touch),
//   P9724 F R E V (settings), P9730 W (print).
//
//   S 1 to 6: put the error into G54 to G59, 0: into the external offset
//   T: into a tool; F: how much of it, 0 to 1; V: not below this
//   H size, M position, B angle: tolerances. U: beyond this nothing is updated.
//   E: a correction by experience, Q: how far behind the face it looks, R: clearance
//   W1: next feature in the report, W2: next part
//
// Without Z a bore or pocket is measured from where the probe stands. With Z the probe
// stands above; R is the clearance beside the faces, and minus means inside.
//
// Every face is touched twice, the second time slowly, always at the same speed: what
// the radio and the probe need to answer is then the same as in the calibration.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace machine::workprobe {

// The words of a G65 line. I, J and K may come several times.
struct Words {
    static constexpr size_t REPEAT = 6;
    uint32_t has = 0;
    float    v[26]{};
    float    ijk[3][REPEAT]{};
    uint8_t  times[3]{};
    bool is(char c) const noexcept { return (has >> (c - 'A') & 1u) != 0; }
    double get(char c, double other = 0.0) const noexcept { return is(c) ? static_cast<double>(v[c - 'A']) : other; }
};

// How the program looks at the machine where the line stands.
struct Place {
    double   zero[3]{};          // machine position of X0 Y0 Z0 with the tool's length, mm
    double   length[3]{};        // the part of zero that is the tool's length, mm
    double   turn[3]{};          // where A, B, C stand, degrees as programmed
    // Which way the work turns on them: 1 = clockwise for a plus, as on a table after
    // ISO 841, -1 = the other way, 0 = there is no such axis.
    int      way[3]{};
    size_t   work = 0;           // 0 = G54
    size_t   row = 0;            // of the tool in the spindle
    bool     length_on = false;  // G43
    bool     inch = false;
    uint32_t epoch = 0;
};

enum class State : uint8_t { Idle = 0, Working, Failed };

// What a cycle found, named after Renishaw's variables #185 to #199.
enum Var : uint8_t { X = 0, Y, Z, Size, Angle, ErrX, ErrY, ErrZ, ErrSize, ErrAngle, Least, Position, Metal, Flag, Fault, VARS };
inline constexpr int FIRST_VAR = 185;

class Service {
public:
    Service() noexcept { for (auto& k : kept_) k.radius[0] = 0.0f; }        // nothing kept yet

    static constexpr size_t DIRECTIONS = 12, STYLI = 5, EXPERIENCE = 20, SPC = 32, LINES = 24;
    struct Stylus {
        float off[2]{};                 // ball from the spindle axis, spindle at 0
        float radius[2]{3.0f, 3.0f};    // as it works in X and Y
        float round[DIRECTIONS]{};      // every 30 degrees; 0 = not calibrated
    };

    bool present() const noexcept;
    void bind_signal() const noexcept;
    static bool known(long cycle) noexcept;
    // Null, or why not.
    const char* start(long cycle, const Words& w, const Place& p) noexcept;
    void tick() noexcept;
    void abort() noexcept;              // off, without a complaint

    State state() const noexcept { return state_.load(std::memory_order_acquire); }
    bool busy() const noexcept { return state() == State::Working; }
    bool on() const noexcept { return on_.load(std::memory_order_acquire); }
    bool touching() const noexcept;
    bool battery_low() const noexcept;
    const char* message() const noexcept { return message_; }
    // The probe has just touched something nobody was measuring, and stopped the
    // machine. Once, then null.
    const char* tripped() noexcept;
    // Is this row of the tool table a probe, which must never turn?
    static bool is_probe(size_t row) noexcept;

    long  cycle() const noexcept { return cycle_; }
    double var(Var v) const noexcept { return var_[v]; }
    bool  given(Var v) const noexcept { return (given_ >> v & 1u) != 0; }
    size_t lines() const noexcept { return line_count_; }
    // 0 is the latest.
    const char* line(size_t back) const noexcept;

    const Stylus& stylus() const noexcept { return stylus_; }
    Stylus& stylus() noexcept { return stylus_; }
    Stylus& kept(size_t i) noexcept { return kept_[i < STYLI ? i : 0]; }
    float& fast() noexcept { return fast_; }
    float& back() noexcept { return back_; }
    float& experience(size_t i) noexcept { return experience_[i < EXPERIENCE ? i : 0]; }

private:
    struct Act { bool touch; double to[3]; double speed, over; int32_t turn = -1; };      // turn: the spindle to this angle instead, 0.001 degrees
    struct Hit { double ball[3], at[3], dir[3]; };
    static constexpr size_t MAX_HITS = 100, MAX_ACTS = 8;

    double len(char c, double other = 0.0) const noexcept { return w_.is(c) ? w_.get(c) * unit_ : other; }
    double pair(char c, size_t i) const noexcept;
    const char* wrong() const noexcept;
    void here(double out[3]) const noexcept;
    double ball(double dx, double dy) const noexcept;
    void move(double x, double y, double z, double speed = 0.0) noexcept;
    void touch(double x, double y, double z) noexcept;
    void turn(int32_t millidegrees) noexcept;
    void side(double cx, double cy, double degrees, double r) noexcept;
    void ring(size_t k, double cx, double cy, double r) noexcept;
    void round_of(size_t first, size_t n, double& cx, double& cy, double& d) const noexcept;
    bool plan(size_t k) noexcept;
    bool plan_corner(size_t k) noexcept;
    bool plan_ball(size_t k) noexcept;
    void centre_of(const Hit* four, double& x, double& y, double& d) const noexcept;
    const char* reckon_ball() noexcept;
    bool issue(const double to[3], double speed) noexcept;
    bool moving() const noexcept;
    void stop() noexcept;
    void power() noexcept;
    void output(bool on) noexcept;
    void work() noexcept;
    void guard() noexcept;
    void fail(const char* why) noexcept;
    void finish() noexcept;
    const char* reckon() noexcept;
    const char* reckon_corner() noexcept;
    const char* reckon_between() noexcept;
    const char* calibrate() noexcept;
    const char* judge() noexcept;
    const char* correct(size_t row, float by) noexcept;
    void error(size_t axis, double by) noexcept;
    void metal(double left, int kind, bool outside) noexcept;
    void put(Var v, double value) noexcept { var_[v] = value; given_ |= 1u << v; }
    void print(const char* fmt, ...) noexcept;
    void report() noexcept;
    bool external() const noexcept { return w_.is('R') && cycle_ != 9819 ? w_.get('R') > 0.0 : w_.is('Z'); }

    std::atomic<State> state_{State::Idle};
    std::atomic<bool>  on_{false}, tripped_{false};
    Words   w_{};
    Place   p_{};
    long    cycle_ = 0;
    double  unit_ = 1.0;
    double  nominal_[3]{};              // where the cycle began: spindle axis, end of the ball
    uint32_t epoch_ = 0;
    Act     acts_[MAX_ACTS]{};
    size_t  act_count_ = 0, act_ = 0, stage_ = 0, step_ = 0;
    bool    last_ = false;              // on the way back to the start
    uint8_t phase_ = 0;
    double  from_[3]{}, first_[3]{}, dir_[3]{};
    Hit     hits_[MAX_HITS]{};
    size_t  hit_count_ = 0;
    uint64_t since_us_ = 0;
    uint8_t tries_ = 0;
    bool    was_touching_ = false;
    float   speed_ = 50.0f;             // of protected moves, mm/s
    float   fast_ = 25.0f, back_ = 0.5f;
    double  trial_ = 0.0, trial_good_ = 0.0;   // P9836: how far to back off, how fast

    double   ball_[3]{};                // P9880: its centre as far as it is known
    double   var_[VARS]{};
    uint32_t given_ = 0;
    double   before_[5]{};              // P1 of P9834
    bool     have_before_ = false;
    double   shift_[6]{};               // what S adds to the offset of X Y Z A B C
    uint32_t shifted_ = 0;
    double   left_ = 0.0;               // metal the tool left on the face, minus = too deep
    int      left_by_ = 0;              // 1: by its radius, 2: by its length, 0: by no tool

    Stylus  stylus_{};
    Stylus  kept_[STYLI]{};
    float   experience_[EXPERIENCE]{};
    struct { float sum = 0.0f; uint16_t n = 0; } spc_[SPC]{};
    unsigned feature_ = 0, part_ = 1;
    char    message_[96]{};
    char    lines_[LINES][80]{};
    size_t  line_next_ = 0, line_count_ = 0;
};

extern Service g_service;

} // namespace machine::workprobe
