// SPDX-License-Identifier: MIT OR Apache-2.0
// Measuring the tool in the spindle on a tool setter, a touching one or a laser beam:
// M37 and M38, on a machine whose tool file has a `setter` line.
//
//   mill       length and radius, turning backwards so that the edges do not cut
//   drill      length, standing still; in a beam its diameter too, if asked for (P2)
//   turning    length and reach, with the spindle locked at the angle at which the
//              tool cuts, any of its positions: the disc is touched along the reach
//
// A laser beam runs along X, so a tool is measured across it, along Y. Everything but
// a turning tool turns at 3000 rpm and forwards; a turning tool is locked with its
// edge toward the beam, which may be another angle than the one it cuts at. Coolant
// would break the beam: it has to be off.
//
//   M37 P0  all of the above     P1  length      P2  radius or reach
//       P3  the setter itself, with the calibration pin (kind=master in the tool list,
//           with the length and diameter of its certificate): height, place, width
//       P7  only its height with that pin: quick, for when the spindle has grown warm
//       P4  end radius of a mill, or the nose radius of a turning tool
//       P5  all again, and how much shorter the tool got; Q = as much as it may, mm
//       P6  width of a grooving insert, or how high the point of a threading one is
//   M38 (Q) compares and writes nothing: P0, P2, P4, P6 as above; P3 and P7 with the pin,
//           whether the setter is still where it was;
//       P1  only whether the tool still gets to the beam, in one quick pass
// P4 and P6 and a drill's diameter need the beam.
//
// Every touch is made twice, the second time slowly, and the motion kernel keeps
// the position of the cycle in which the trigger came.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace machine::toolsetter {

enum class Job : uint8_t {
    Measure = 0,    // everything the kind of tool has
    Length,         // only the length
    Side,           // only the radius or the reach; the length has to be known
    Calibrate,      // the tool is known: finds the height of the setter with it
    Corner,         // end radius or nose radius, from three heights of it
    Wear,           // Measure, and the loss of length goes to the tool's wear
    Width,          // of a grooving insert; of a threading one the height of its point
    Height,         // Calibrate, but only the height of the setter
};

enum class State : uint8_t { Idle = 0, Working, Failed };

class Service {
public:
    bool present() const noexcept;
    // Has the motion kernel watch its input. Once, after the signals are loaded.
    void bind_signal() const noexcept;
    // `row` of the tool table. Null, or why not.
    // `check`: compares with the table, writes nothing and fails if it is more than
    // `limit_mm` off. For Wear, that is how much the tool may lose; 0 = any.
    const char* start(size_t row, Job job, bool check = false, float limit_mm = 0.0f) noexcept;
    void tick() noexcept;
    // Where a measurement leaves the spindle locked, millidegrees, or -1 if it does not.
    int32_t held_at(size_t row) const noexcept;

    State state() const noexcept { return state_.load(std::memory_order_acquire); }
    bool busy() const noexcept { return state() == State::Working; }
    const char* message() const noexcept { return message_; }
    // Of the last measurement, mm. `side` is the radius or the reach, `detail` the end
    // radius or the width.
    float length() const noexcept { return length_; }
    float side() const noexcept { return side_; }
    float detail() const noexcept { return detail_; }

private:
    struct Leg { double x, y, z; double mm_s; bool search; };
    // What the n-th leg belongs to, `k` in it and which `pass` of it this is.
    enum class Part : uint8_t { Length, Side, Corner, Width, Up, Done };
    struct Place { Part part; size_t k, pass; };
    Place place(size_t n) const noexcept;
    size_t sides() const noexcept;
    bool leaves(size_t n) const noexcept;       // it may still be touching at first
    const char* judge(char* why, size_t size) noexcept;
    bool leg(size_t n, Leg& out) noexcept;
    void take(size_t n) noexcept;
    void fail(const char* why) noexcept;
    void finish() noexcept;
    void finish_setter() noexcept;
    void end_motion() noexcept;

    std::atomic<State> state_{State::Idle};
    size_t   row_ = 0;
    Job      job_ = Job::Measure;
    bool     check_ = false;
    bool     length_too_ = true;        // the length is measured first
    float    limit_ = 0.0f;
    size_t   leg_ = 0;
    uint8_t  phase_ = 0;
    bool     turning_ = false;          // the spindle turns while it touches
    bool     laser_ = false;
    int32_t  lock_mdeg_ = 0;            // the spindle's angle for a turning tool
    double   middle_ = 0.0;             // how far the beam is from where it should be
    uint32_t epoch_ = 0;
    int32_t  goal_[3]{};
    double   dx_ = 1.0, dy_ = 0.0;      // the way from the spindle axis to the edge
    double   nominal_ = 0.0;            // radius or reach in the table
    bool     one_side_ = false;         // a wide cutter: the axis ends before it is past the beam
    double   z_hit_ = 0.0, first_ = 0.0, second_ = 0.0;
    double   edge_ = 0.0;               // from the beam to the spindle axis, last side touched
    double   round_[3]{};               // the end radius each height gives; < 0: no rounding there
    double   low_ = 0.0, high_ = 0.0;   // of the insert's faces
    float    length_ = 0.0f, side_ = 0.0f, detail_ = 0.0f;
    char     message_[64]{};
};

extern Service g_service;

} // namespace machine::toolsetter
