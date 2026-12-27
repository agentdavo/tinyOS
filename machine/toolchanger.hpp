// SPDX-License-Identifier: MIT OR Apache-2.0
// The automatic tool changer: M6 on a machine whose tool file has a `changer` line.
//
// One step at a time, from tick() (every 1 ms, on the thread of the interpreter).
// A step ends when the machine reports that it was done, never after a time. What
// stops the machine stops the change where it is, and carry_on() goes on with the
// same step. Until it has finished nothing else may move: the magazine may be
// under the spindle.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace machine::toolchanger {

enum class State : uint8_t { Idle = 0, Working, Stopped };

class Service {
public:
    // The machine has one.
    bool present() const noexcept;
    // Brings `tool` into the spindle, 0 = leaves it empty. Null, or why not.
    const char* start(uint16_t tool) noexcept;
    // Goes on after a stop. Null, or why not.
    const char* carry_on() noexcept;
    // Ends a change that cannot be finished: what is left is done by hand. The tool
    // in the spindle is unknown after it.
    const char* give_up() noexcept;
    void tick() noexcept;

    State state() const noexcept { return state_.load(std::memory_order_acquire); }
    // Working, or stopped half way: the axes belong to the change.
    bool busy() const noexcept { return state() != State::Idle; }
    uint16_t tool() const noexcept { return tool_.load(std::memory_order_acquire); }
    uint16_t target() const noexcept { return target_; }
    // miniOS cannot see which tool the spindle holds when it is switched on. The
    // operator says so once before the first change.
    bool known() const noexcept { return known_.load(std::memory_order_acquire); }
    const char* declare(uint16_t tool) noexcept;

    // One thing by hand, for setting up and after giving up a change. Each asks for
    // what makes it safe. Null once it has begun, or why not.
    enum class Hand : uint8_t { PocketBack = 0, PocketOn, SlideOut, SlideHome, DoorOpen, DoorShut, Clamp, Unclamp };
    const char* by_hand(Hand what) noexcept;
    // The pocket under the spindle's place, from 1, and where the slide stands, mm.
    size_t pocket() const noexcept;
    float  slide() const noexcept;
    // The tool is not held, or nothing says that it is: the spindle must not turn.
    bool clamp_open() const noexcept;
    bool door_open() const noexcept;

    size_t step() const noexcept { return step_.load(std::memory_order_relaxed); }
    static size_t steps() noexcept;
    const char* step_text() const noexcept;
    const char* problem() const noexcept { return problem_; }

private:
    bool enter() noexcept;
    bool done() noexcept;
    void next() noexcept;
    void stop(const char* why) noexcept;
    bool move(size_t axis, float to) noexcept;
    bool there(size_t axis) const noexcept;
    void select(uint16_t tool) noexcept;

    std::atomic<State>    state_{State::Idle};
    std::atomic<uint16_t> tool_{0};
    std::atomic<bool>     known_{false};
    std::atomic<size_t>   step_{0};
    uint16_t target_ = 0;
    size_t   from_ = 0, to_ = 0;             // stations
    bool     entered_ = false;
    bool     aligned_ = false;
    uint32_t epoch_ = 0;
    uint64_t until_us_ = 0;
    int32_t  goal_[32]{};
    char     problem_[48]{};
};

extern Service g_service;

} // namespace machine::toolchanger
