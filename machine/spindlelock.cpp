// SPDX-License-Identifier: MIT OR Apache-2.0

#include "spindlelock.hpp"

#include "automation/signals.hpp"
#include "miniOS.hpp"
#include "motion/motion.hpp"
#include "toolpods.hpp"
#include "ui/operator_api.hpp"
#include "util.hpp"

namespace machine::spindlelock {

Service g_service;

namespace {

constexpr uint64_t kTimeoutUs = 2'000'000;
constexpr int64_t  kNear = 50'000;                           // 0.3 degrees, in millionths of a unit

uint64_t now_us() noexcept {
    auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_us() : 0;
}
bool on(const char* signal) noexcept {
    bool value = false;
    return automation::signals::get_named_signal_bool(signal, value) && value;
}
const toolpods::Lock& ring() noexcept { return toolpods::g_service.lock(); }
size_t spindle() noexcept { return static_cast<size_t>(kernel::ui::operator_api::spindle_axis_index()); }
// Both inputs have to agree: one that is stuck or has a broken wire proves nothing.
bool is_up() noexcept { return on(ring().unlocked) && !on(ring().locked); }
bool is_down() noexcept { return on(ring().locked) && !on(ring().unlocked); }

} // namespace

bool Service::present() const noexcept { return ring().used; }

void Service::to(State s) noexcept {
    until_us_ = now_us() + kTimeoutUs;
    state_.store(s, std::memory_order_release);
}

void Service::start_up() noexcept {
    if (!present()) return;
    motion::g_motion.keep_spindle(spindle());
    to(State::Lifting);
}

// The oil comes off, and the spindle stays held until the ring is up.
void Service::fail(const char* why) noexcept {
    (void)automation::signals::set_named_signal_bool(ring().output, false);
    motion::g_motion.keep_spindle(spindle());
    kernel::util::k_snprintf(problem_, sizeof(problem_), "%s", why);
    fail_epoch_ = motion::g_motion.stop_epoch();
    state_.store(State::Failed, std::memory_order_release);
}

void Service::no_input(const char* name) noexcept {
    char why[48];
    kernel::util::k_snprintf(why, sizeof(why), "no %s", name);
    fail(why);
}

void Service::trip(const char* why) noexcept {
    motion::g_motion.stop_all();
    fail(why);
    trip_epoch_.store(fail_epoch_, std::memory_order_release);
}

const char* Service::tripped() const noexcept {
    const uint32_t at = trip_epoch_.load(std::memory_order_acquire);
    return at != 0 && at == motion::g_motion.stop_epoch() ? problem_ : nullptr;
}

void Service::ring_up() noexcept {
    motion::g_motion.free_spindle(spindle());
    problem_[0] = '\0';
    state_.store(State::Up, std::memory_order_release);
}

void Service::begin() noexcept {
    if (state() == State::Failed) to(State::Lifting);
}

bool Service::locked(int32_t* millidegrees) const noexcept {
    if (state() != State::Locked) return false;
    if (millidegrees) *millidegrees = mdeg_.load(std::memory_order_relaxed);
    return true;
}

Got Service::lift() noexcept {
    if (!present() || state() == State::Up) return Got::Done;
    if (state() == State::Failed) return Got::Failed;
    if (state() == State::Settling) { state_.store(State::Up, std::memory_order_release); return Got::Done; }
    if (state() == State::Lifting) return Got::Busy;
    if (!automation::signals::set_named_signal_bool(ring().output, false)) { fail("its output is not switched"); return Got::Failed; }
    to(State::Lifting);
    return Got::Busy;
}

Got Service::hold(int32_t millidegrees, uint32_t epoch) noexcept {
    auto& m = motion::g_motion;
    const size_t s = spindle();
    int32_t at = -1;
    const bool there = m.oriented(s, &at) && at == millidegrees;
    const State now = present() ? state() : State::Up;
    if (now == State::Failed) return Got::Failed;
    if (now == State::Pressing || now == State::Lifting) return Got::Busy;
    if (now == State::Locked) return there ? Got::Done : lift() == Got::Failed ? Got::Failed : Got::Busy;
    if (!there) {
        if (now == State::Settling) state_.store(State::Up, std::memory_order_release);
        // Asked again until the spindle has come to rest.
        if (!m.axis(s).turn.aligning) (void)m.orient(s, millidegrees, epoch);
        return Got::Busy;
    }
    if (!present()) return Got::Done;
    if (static_cast<int64_t>(millidegrees) * ring().teeth % 360'000 != 0) { fail("its teeth do not fit at this angle"); return Got::Failed; }
    if (now == State::Up) { to(State::Settling); return Got::Busy; }
    // Where the shaft really is, not where it was sent.
    const int64_t off = m.spindle_off(s);
    if (off > kNear || off < -kNear || !m.hold_spindle(s)) {
        if (now_us() > until_us_) { fail("the spindle does not stand still"); return Got::Failed; }
        return Got::Busy;
    }
    mdeg_.store(millidegrees, std::memory_order_relaxed);
    if (!automation::signals::set_named_signal_bool(ring().output, true)) { fail("its output is not switched"); return Got::Failed; }
    to(State::Pressing);
    return Got::Busy;
}

void Service::tick() noexcept {
    if (!present()) return;
    switch (state()) {
        case State::Up:
        case State::Settling:
            if (!is_up()) trip("the spindle lock is not open");
            break;
        case State::Pressing:
            if (is_down()) {
                // The teeth now say where the shaft is; the motor must not pull at them.
                motion::g_motion.take_spindle(spindle());
                problem_[0] = '\0';
                state_.store(State::Locked, std::memory_order_release);
            } else if (now_us() > until_us_) {
                no_input(ring().locked);
            }
            break;
        case State::Locked:
            if (!is_down()) trip("the spindle lock let go");
            break;
        case State::Lifting:
            // Repeated: while a bus is down no output can be switched.
            (void)automation::signals::set_named_signal_bool(ring().output, false);
            if (is_up() && !on(ring().output)) ring_up();
            else if (now_us() > until_us_) no_input(ring().unlocked);
            break;
        case State::Failed:
            // RESET, or whatever else stopped the machine since, lets it try once more.
            if (motion::g_motion.stop_epoch() != fail_epoch_) to(State::Lifting);
            break;
    }
}

} // namespace machine::spindlelock
