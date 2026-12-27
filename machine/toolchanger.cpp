// SPDX-License-Identifier: MIT OR Apache-2.0

#include "toolchanger.hpp"

#include "automation/signals.hpp"
#include "cnc/offsets.hpp"
#include "miniOS.hpp"
#include "motion/motion.hpp"
#include "spindlelock.hpp"
#include "toolpods.hpp"
#include "ui/operator_api.hpp"
#include "util.hpp"

namespace machine::toolchanger {

Service g_service;

namespace {

enum Step : size_t {
    StopSpindle, RaiseZ, ToPosition, OpenDoor, DownToPocket, MagazineOut, Unclamp, LiftOff,
    Turn, ComeDown, Clamp, MagazineHome, CloseDoor, Leave, kSteps
};
constexpr const char* kText[kSteps] = {
    "STOPPING THE SPINDLE", "RAISING Z", "TO THE CHANGE POSITION", "OPENING THE MAGAZINE",
    "DOWN TO THE POCKET", "MAGAZINE OUT", "UNCLAMPING", "LIFTING OFF",
    "TURNING THE CAROUSEL", "DOWN ON THE TOOL", "CLAMPING", "MAGAZINE BACK",
    "CLOSING THE MAGAZINE", "RAISING Z"};
constexpr size_t kX = 0, kY = 1, kZ = 2;
constexpr int32_t kNear = 200;                               // 0.02 mm
constexpr uint64_t kInputTimeoutUs = 5'000'000;

uint64_t now_us() noexcept {
    auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_us() : 0;
}
bool on(const char* signal) noexcept {
    bool value = false;
    return automation::signals::get_named_signal_bool(signal, value) && value;
}
int32_t counts(float mm) noexcept {
    return static_cast<int32_t>(mm * static_cast<float>(motion::COUNTS_PER_UNIT) + (mm < 0 ? -0.5f : 0.5f));
}
size_t spindle() noexcept { return static_cast<size_t>(kernel::ui::operator_api::spindle_axis_index()); }

} // namespace

size_t Service::steps() noexcept { return kSteps; }
const char* Service::step_text() const noexcept {
    const size_t s = step();
    return state() == State::Idle ? (known() ? "READY" : "WHICH TOOL IS IN THE SPINDLE?") : s < kSteps ? kText[s] : "";
}
bool Service::present() const noexcept { return toolpods::g_service.changer().used; }

void Service::select(uint16_t tool) noexcept {
    tool_.store(tool, std::memory_order_release);
    if (tool != 0) (void)cnc::offsets::g_service.select_tool(static_cast<size_t>(tool - 1));
}

const char* Service::declare(uint16_t tool) noexcept {
    size_t pod = 0, station = 0;
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (tool != 0 && (!toolpods::g_service.lookup_virtual_tool(tool, pod, station) ||
                      pod != toolpods::g_service.changer().pod)) return "no pocket for this tool";
    select(tool);
    known_.store(true, std::memory_order_release);
    return nullptr;
}

const char* Service::start(uint16_t tool) noexcept {
    const auto& ch = toolpods::g_service.changer();
    size_t pod = 0;
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (!known()) return "say which tool is in the spindle first";
    if (tool != 0 && (!toolpods::g_service.lookup_virtual_tool(tool, pod, to_) || pod != ch.pod)) return "the tool is in no pocket";
    if (tool_ != 0 && (!toolpods::g_service.lookup_virtual_tool(tool_, pod, from_) || pod != ch.pod)) return "no pocket for the old tool";
    if (tool == tool_) return nullptr;
    if (!motion::Kernel::cycle_permitted()) return "the door is open";
    const uint8_t disc = static_cast<uint8_t>(toolpods::g_service.pod(ch.pod)->motion_axis);
    for (const size_t axis : {kX, kY, kZ, static_cast<size_t>(disc), static_cast<size_t>(ch.slide_axis), spindle()}) {
        const auto& a = motion::g_motion.axis(axis);
        if (a.fault_latched || !a.enabled || !a.drive || !a.drive->live()) return "the drives are off";
    }
    if (!there(ch.slide_axis)) {
        const int32_t off = motion::g_motion.axis(ch.slide_axis).commanded_position - counts(ch.slide_home);
        if (off > kNear || off < -kNear) return "the magazine is not home";
    }
    target_     = tool;
    epoch_      = motion::g_motion.stop_epoch();
    entered_    = false;
    problem_[0] = '\0';
    step_.store(StopSpindle, std::memory_order_relaxed);
    state_.store(State::Working, std::memory_order_release);
    return nullptr;
}

const char* Service::carry_on() noexcept {
    if (state() != State::Stopped) return "nothing to go on with";
    if (!motion::Kernel::cycle_permitted()) return "the door is open";
    if (motion::g_motion.estop_latched() || motion::g_motion.stop_active()) return "press RESET first";
    epoch_      = motion::g_motion.stop_epoch();
    entered_    = false;
    problem_[0] = '\0';
    state_.store(State::Working, std::memory_order_release);
    return nullptr;
}

const char* Service::give_up() noexcept {
    if (state() != State::Stopped) return "no change is stopped";
    known_.store(false, std::memory_order_release);
    problem_[0] = '\0';
    state_.store(State::Idle, std::memory_order_release);
    return nullptr;
}

size_t Service::pocket() const noexcept {
    const auto* pod = present() ? toolpods::g_service.pod(toolpods::g_service.changer().pod) : nullptr;
    if (!pod || pod->motion_axis < 0 || pod->station_count == 0) return 0;
    constexpr int32_t kTurn = 360 * motion::COUNTS_PER_UNIT;
    const int32_t part = kTurn / static_cast<int32_t>(pod->station_count);
    int32_t at = motion::g_motion.axis(static_cast<size_t>(pod->motion_axis)).commanded_position % kTurn;
    if (at < 0) at += kTurn;
    return static_cast<size_t>((at + part / 2) / part) % pod->station_count + 1;
}
float Service::slide() const noexcept {
    if (!present()) return 0.0f;
    return static_cast<float>(motion::g_motion.axis(toolpods::g_service.changer().slide_axis).actual_pos.load(std::memory_order_relaxed)) /
           static_cast<float>(motion::COUNTS_PER_UNIT);
}
bool Service::clamp_open() const noexcept {
    const auto& ch = toolpods::g_service.changer();
    return ch.used && (on(ch.unclamped) || !on(ch.clamped));
}
bool Service::door_open() const noexcept {
    const auto& ch = toolpods::g_service.changer();
    return ch.used && (ch.door[0] == '\0' || on(ch.door_opened));
}

const char* Service::by_hand(Hand what) noexcept {
    const auto& ch = toolpods::g_service.changer();
    auto& m = motion::g_motion;
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (m.estop_latched() || m.stop_active() || m.hold_active()) return "the machine is stopped";
    const auto at = [&](size_t axis) { return static_cast<float>(m.axis(axis).actual_pos.load(std::memory_order_relaxed)) / static_cast<float>(motion::COUNTS_PER_UNIT); };
    const auto near = [](float a, float b) { return a - b < 0.05f && b - a < 0.05f; };
    const auto& s = m.axis(spindle());
    if (s.mode == motion::Mode::CSV && (s.velocity_goal != 0 || s.target_velocity != 0)) return "stop the spindle first";
    const bool up = at(kZ) > ch.z + ch.lift - 0.05f;
    const bool in = near(slide(), ch.slide_home);
    // The tool in the spindle hangs down among those in the magazine.
    const bool clear = (known() && tool() == 0) || at(kY) < ch.y - 100.0f || at(kY) > ch.y + 100.0f;
    constexpr const char* kUp = "raise Z above the tools first";
    constexpr const char* kClear = "empty the spindle, or move Y 100 mm away";
    constexpr const char* kRefused = "the axis is off, or moving";
    switch (what) {
        case Hand::PocketBack:
        case Hand::PocketOn: {
            const auto& pod = *toolpods::g_service.pod(ch.pod);
            if (!in && !up) return kUp;
            if (!in && !clear) return kClear;
            const size_t n = pod.station_count, disc = static_cast<size_t>(pod.motion_axis);
            const size_t to = (pocket() - 1 + (what == Hand::PocketOn ? 1 : n - 1)) % n;
            constexpr int32_t kTurn = 360 * motion::COUNTS_PER_UNIT;
            const int32_t now = m.axis(disc).commanded_position;
            if (m.axis(disc).traj_state != motion::TrajState::Holding) return kRefused;
            int32_t off = (pod.stations[to].position_counts - now) % kTurn;
            if (off > kTurn / 2) off -= kTurn;
            if (off < -kTurn / 2) off += kTurn;
            return m.move_to(disc, now + off) ? nullptr : kRefused;
        }
        case Hand::SlideOut:
            if (!door_open()) return "open the shutter first";
            if (!up) return kUp;
            if (!clear) return kClear;
            return m.move_to(ch.slide_axis, counts(ch.slide_out)) ? nullptr : kRefused;
        case Hand::SlideHome:
            if (!door_open()) return "open the shutter first";
            // As in a change: off the tools, or with its own tool held in the open pocket.
            if (!up && !(near(at(kX), ch.x) && near(at(kY), ch.y) && near(at(kZ), ch.z) && !clamp_open())) return kUp;
            return m.move_to(ch.slide_axis, counts(ch.slide_home)) ? nullptr : kRefused;
        case Hand::DoorOpen:
        case Hand::DoorShut:
            if (ch.door[0] == '\0') return "there is no shutter";
            if (what == Hand::DoorShut && !in) return "the slide is not home";
            return automation::signals::set_named_signal_bool(ch.door, what == Hand::DoorOpen) ? nullptr : "its output is not wired";
        case Hand::Clamp:
        case Hand::Unclamp:
            // What it held falls, or stays in the pocket.
            if (what == Hand::Unclamp) known_.store(false, std::memory_order_release);
            return automation::signals::set_named_signal_bool(ch.unclamp, what == Hand::Unclamp) ? nullptr : "its output is not wired";
    }
    return "unknown";
}

void Service::stop(const char* why) noexcept {
    kernel::util::k_snprintf(problem_, sizeof(problem_), "%s", why);
    state_.store(State::Stopped, std::memory_order_release);
}

bool Service::move(size_t axis, float to) noexcept {
    goal_[axis] = counts(to);
    const auto& a = motion::g_motion.axis(axis);
    if (a.commanded_position == goal_[axis] && a.traj_state == motion::TrajState::Holding) return true;
    return motion::g_motion.move_to(axis, goal_[axis]);
}
bool Service::there(size_t axis) const noexcept {
    const auto& a = motion::g_motion.axis(axis);
    const int32_t off = a.actual_pos.load(std::memory_order_relaxed) - goal_[axis];
    return a.commanded_position == goal_[axis] && off <= kNear && off >= -kNear;
}

// Gives the orders of a step. False if one was refused.
bool Service::enter() noexcept {
    const auto& ch = toolpods::g_service.changer();
    const auto& pod = *toolpods::g_service.pod(ch.pod);
    const size_t disc = static_cast<size_t>(pod.motion_axis);
    const bool holds = tool_ != 0;
    // The nearest way round to a pocket.
    const auto turn_to = [&](size_t station) {
        constexpr int32_t kTurn = 360 * motion::COUNTS_PER_UNIT;
        const int32_t at = motion::g_motion.axis(disc).commanded_position;
        int32_t off = (pod.stations[station].position_counts - at) % kTurn;
        if (off > kTurn / 2) off -= kTurn;
        if (off < -kTurn / 2) off += kTurn;
        goal_[disc] = at + off;
        return off == 0 || motion::g_motion.move_to(disc, goal_[disc]);
    };
    const auto output = [](const char* name, bool value) {
        return automation::signals::set_named_signal_bool(name, value);
    };
    until_us_ = now_us() + kInputTimeoutUs;
    switch (step()) {
        case StopSpindle:
            aligned_ = false;
            spindlelock::g_service.begin();
            return motion::g_motion.set_axis_velocity(spindle(), 0);
        case RaiseZ:       return move(kZ, ch.z_safe);
        // The empty pocket comes round meanwhile, or the one with the new tool.
        case ToPosition:   return move(kX, ch.x) && move(kY, ch.y) && turn_to(holds ? from_ : to_);
        case OpenDoor:     return ch.door[0] == '\0' || output(ch.door, true);
        // An empty spindle stays above the shank.
        case DownToPocket: return move(kZ, holds ? ch.z : ch.z + ch.lift);
        case MagazineOut:  return move(ch.slide_axis, ch.slide_out);
        case Unclamp:      return output(ch.unclamp, true);
        case LiftOff:      return move(kZ, ch.z + ch.lift);
        case Turn:         return target_ == 0 || turn_to(to_);
        case ComeDown:     return target_ == 0 || move(kZ, ch.z);
        case Clamp:        return output(ch.unclamp, false);
        case MagazineHome: return move(ch.slide_axis, ch.slide_home);
        case CloseDoor:    return ch.door[0] == '\0' || output(ch.door, false);
        case Leave:        return move(kZ, ch.z_safe);
        default:           return false;
    }
}

bool Service::done() noexcept {
    const auto& ch = toolpods::g_service.changer();
    const size_t disc = static_cast<size_t>(toolpods::g_service.pod(ch.pod)->motion_axis);
    switch (step()) {
        case StopSpindle: {
            const auto& s = motion::g_motion.axis(spindle());
            if (s.mode == motion::Mode::CSV) return false;
            if (spindlelock::g_service.lift() != spindlelock::Got::Done) return false;
            if (s.turn.steps == 0) return true;
            if (!aligned_) { aligned_ = motion::g_motion.orient(spindle(), ch.angle_mdeg, epoch_); return false; }
            return motion::g_motion.oriented(spindle());
        }
        case RaiseZ: case DownToPocket: case LiftOff: case Leave: return there(kZ);
        case ToPosition:   return there(kX) && there(kY) && there(disc);
        case OpenDoor:     return ch.door[0] == '\0' || on(ch.door_opened);
        case MagazineOut: case MagazineHome: return there(ch.slide_axis);
        case Unclamp:      return on(ch.unclamped) && !on(ch.clamped);
        case Turn:         return target_ == 0 || there(disc);
        case ComeDown:     return target_ == 0 || there(kZ);
        case Clamp:        return on(ch.clamped) && !on(ch.unclamped);
        case CloseDoor:    return ch.door[0] == '\0' || on(ch.door_shut);
        default:           return false;
    }
}

void Service::next() noexcept {
    const size_t s = step();
    // Off the shank the old tool is the magazine's; clamped, the new one is ours.
    if (s == LiftOff) select(0);
    if (s == Clamp) select(target_);
    if (s + 1 >= kSteps) {
        state_.store(State::Idle, std::memory_order_release);
        return;
    }
    entered_ = false;
    step_.store(s + 1, std::memory_order_relaxed);
}

void Service::tick() noexcept {
    if (state() != State::Working) return;
    auto& m = motion::g_motion;
    if (m.stop_epoch() != epoch_ || m.estop_latched()) { stop("the machine was stopped"); return; }
    if (m.channel(0).state == motion::ChannelState::Fault) { stop("an axis has a fault"); return; }
    if (m.hold_active() || !motion::Kernel::cycle_permitted()) {
        until_us_ = now_us() + kInputTimeoutUs;
        return;
    }
    if (!entered_) {
        if (!enter()) { stop("a move was refused"); return; }
        entered_ = true;
        return;
    }
    if (done()) { next(); return; }
    const size_t s = step();
    if (s == StopSpindle && spindlelock::g_service.state() == spindlelock::State::Failed) { stop(spindlelock::g_service.problem()); return; }
    if ((s == OpenDoor || s == Unclamp || s == Clamp || s == CloseDoor) && now_us() > until_us_) {
        const auto& ch = toolpods::g_service.changer();
        char why[48];
        kernel::util::k_snprintf(why, sizeof(why), "no %s", s == OpenDoor ? ch.door_opened : s == CloseDoor ? ch.door_shut
                                                              : s == Unclamp ? ch.unclamped : ch.clamped);
        stop(why);
    }
}

} // namespace machine::toolchanger
