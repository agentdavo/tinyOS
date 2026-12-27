// SPDX-License-Identifier: MIT OR Apache-2.0
// The lock that holds the spindle for turning: a ring with teeth that oil presses into
// a toothed ring on the shaft and one on the housing at once, and that springs lift
// again. On a machine whose tool file has a `lock` line; without one the motor alone
// holds the spindle (M19).
//
// The ring must never meet a spindle that turns. From before the oil goes on until the
// input says that the ring is up, the motion kernel refuses every command to the
// spindle (Kernel::hold_spindle), whoever gives it. If the ring moves by itself,
// everything stops.
//
// hold() and lift() are asked again every tick until they say Done or Failed, by what
// runs on the thread of the interpreter: M19, M18, M3, M6, M37 and M86.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace machine::spindlelock {

enum class State : uint8_t { Up = 0, Settling, Pressing, Locked, Lifting, Failed };
enum class Got : uint8_t { Busy, Done, Failed };

class Service {
public:
    bool present() const noexcept;
    // Keeps the spindle still until the ring is known to be up. Once, after the
    // topology and the signals are loaded.
    void start_up() noexcept;
    void tick() noexcept;

    // Before the first hold() or lift() of an order: forgets what went wrong before.
    void begin() noexcept;
    // Turns the spindle at rest to an angle and presses the ring. Without a lock, Done
    // means that the motor holds it there.
    Got hold(int32_t millidegrees, uint32_t epoch) noexcept;
    // Afterwards the spindle may turn.
    Got lift() noexcept;

    State state() const noexcept { return state_.load(std::memory_order_acquire); }
    bool locked(int32_t* millidegrees = nullptr) const noexcept;
    // What hold() or lift() failed for, or why the machine stopped.
    const char* problem() const noexcept { return problem_; }
    // Why the lock has just stopped the machine, or null. Until RESET.
    const char* tripped() const noexcept;

private:
    void to(State s) noexcept;
    void fail(const char* why) noexcept;
    void no_input(const char* name) noexcept;
    void trip(const char* why) noexcept;
    void ring_up() noexcept;

    std::atomic<State>    state_{State::Up};
    std::atomic<int32_t>  mdeg_{0};
    std::atomic<uint32_t> trip_epoch_{0};
    uint32_t fail_epoch_ = 0;
    uint64_t until_us_ = 0;
    char     problem_[48]{};
};

extern Service g_service;

} // namespace machine::spindlelock
