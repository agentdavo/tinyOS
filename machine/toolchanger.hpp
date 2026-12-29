// SPDX-License-Identifier: MIT OR Apache-2.0
// The automatic tool changer: M6 on a machine whose tool file has a `changer` line.
//
// One step at a time, from tick() (every 1 ms, on the thread of the interpreter).
// A step ends when the machine reports that it was done, never after a time. What
// stops the machine stops the change where it is, and carry_on() goes on with the
// same step. Until it has finished nothing else may move: the arm may hold the tool
// in the spindle.
//
// The arm puts the old tool where the new one was, so tools wander through the pockets.
// The list of the toolpods service follows them: the pocket of the tool in the spindle
// is the empty one.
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
    // The program will ask for `tool` next: its pocket comes round while the machine cuts.
    void prepare(uint16_t tool) noexcept { next_.store(tool, std::memory_order_release); }
    // Goes on after a stop. Null, or why not.
    const char* carry_on() noexcept;
    // Ends a change that cannot be finished: what is left is done by hand. The tool
    // in the spindle is unknown after it.
    const char* give_up() noexcept;
    void tick() noexcept;

    State state() const noexcept { return state_.load(std::memory_order_acquire); }
    // Working, or stopped half way: the axes belong to the change.
    bool busy() const noexcept { return state() != State::Idle; }
    // Between changes, but the arm was left out by hand or by a change given up: no axis
    // may move until it is parked again.
    bool arm_out() const noexcept;
    bool in_the_way() const noexcept { return busy() || arm_out(); }
    uint16_t tool() const noexcept { return tool_.load(std::memory_order_acquire); }
    // Its line in the tool table. Not the line picked on the panel: that one is only edited.
    size_t row() const noexcept;
    uint16_t target() const noexcept { return then_ != 0 ? then_ : target_; }
    // miniOS cannot see which tool the spindle holds when it is switched on. The
    // operator says so once before the first change.
    bool known() const noexcept { return known_.load(std::memory_order_acquire); }
    const char* declare(uint16_t tool) noexcept;
    // What it held when the list was last kept, as a hint after power-on.
    uint16_t last() const noexcept { return last_; }
    // The pocket at the change place holds `tool`, 0 = nothing: puts the list right.
    const char* pocket_holds(uint16_t tool) noexcept;
    // A tool too thick to have neighbours. The pockets beside its own stay empty, it always goes
    // back into its own, and it never crosses the arm with another: such a change is two.
    bool wide(uint16_t tool) const noexcept;
    // The wide tool that keeps this pocket (from 1) empty, or 0.
    uint16_t beside(size_t pocket) const noexcept;
    // Null, or why the magazine cannot hold `tool` with this diameter, mm.
    const char* room_for(uint16_t tool, float across) const noexcept;

    // One thing by hand, for setting up and after giving up a change. Each asks for
    // what makes it safe. Null once it has begun, or why not. ArmTools goes to the
    // tools, and with the arm down half a turn round.
    enum class Hand : uint8_t { PocketBack = 0, PocketOn, PotDown, PotUp, ArmPark, ArmTools, ArmDown, ArmUp, DoorOpen, DoorShut, Clamp, Unclamp, Count };
    const char* by_hand(Hand what) noexcept;
    // Setting up the arm: a small move, then its place is kept as one of its three.
    enum class Place : uint8_t { Park = 0, Grip, Swap, Count };
    const char* nudge(float degrees) noexcept;
    const char* teach(Place place) noexcept;

    // The pocket at the change place, from 1, and the tool the list has there.
    size_t   pocket() const noexcept;
    uint16_t pocket_tool() const noexcept;
    float    arm() const noexcept;               // degrees
    // The tool is not held, or nothing says that it is: the spindle must not turn.
    bool clamp_open() const noexcept;
    /** Why everything stands still: the tool in the spindle is gone. Until the next stop or RESET. */
    const char* tripped() const noexcept;
    bool door_open() const noexcept;
    bool arm_up() const noexcept;
    // The jaws hold their tools, or the arm has no switch that could tell.
    bool arm_locked() const noexcept;
    bool pot_up() const noexcept;                // each end of its cylinder has a switch, and
    bool pot_down() const noexcept;              // the other one has to be off
    // A pocket stands at the change place. The chain's motor cannot know that its belt jumped a tooth.
    bool in_line() const noexcept;

    size_t step() const noexcept { return step_.load(std::memory_order_relaxed); }
    static size_t steps() noexcept;
    const char* step_text() const noexcept;
    const char* problem() const noexcept { return problem_; }

    // Which tool is where, kept on the card. save_if_changed() may wait for the card:
    // call it from the panel's thread, never from tick().
    void load() noexcept;
    void save_if_changed() noexcept;

private:
    bool enter() noexcept;
    bool done() noexcept;
    void next() noexcept;
    void stop(const char* why) noexcept;
    void fetch() noexcept;
    bool move(size_t axis, float to) noexcept;
    bool swing(float to) noexcept;                         // the arm, like a cam
    bool turn_to(size_t station) noexcept;
    bool again() noexcept;                                 // the second half of a change that takes two
    bool there(size_t axis) const noexcept;
    void select(uint16_t tool) noexcept;
    bool clear_of_arm() const noexcept;
    bool in_reach(float by = 0.05f) const noexcept;
    bool tip(bool down) noexcept;
    void watch_pot() noexcept;
    void watch_clamp() noexcept;
    void watch_jaws() noexcept;
    bool closed() const noexcept;                          // the clamp, on a tool or on nothing

    std::atomic<State>    state_{State::Idle};
    std::atomic<uint16_t> tool_{0};
    std::atomic<uint16_t> next_{0};
    std::atomic<bool>     known_{false};
    std::atomic<uint32_t> trip_epoch_{0};
    std::atomic<bool>     changed_{false};
    std::atomic<size_t>   step_{0};
    uint16_t target_ = 0, old_ = 0, last_ = 0;
    uint16_t then_ = 0;                      // what comes in once the old tool is away
    size_t   station_ = 0;                   // the pot of this change
    bool     other_ = false;                 // the arm starts with its other end
    bool     entered_ = false;
    bool     aligned_ = false;
    uint8_t  gone_ms_ = 0;                   // for so long the clamp has been empty although it should hold a tool
    uint8_t  open_ms_ = 0;                   // for so long the jaws have not been locked while the arm swings its tools
    uint8_t  lost_ms_ = 0;                   // for so long the pot has not been where it has to be
    uint32_t epoch_ = 0;
    uint64_t until_us_ = 0;
    int32_t  goal_[32]{};
    char     problem_[48]{};
};

extern Service g_service;

} // namespace machine::toolchanger
