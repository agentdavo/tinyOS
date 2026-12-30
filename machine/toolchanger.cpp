// SPDX-License-Identifier: MIT OR Apache-2.0

#include "toolchanger.hpp"

#include "automation/signals.hpp"
#include "cnc/offsets.hpp"
#include "fs/vfs.hpp"
#include "miniOS.hpp"
#include "motion/motion.hpp"
#include "spindlelock.hpp"
#include "toollibrary.hpp"
#include "toollife.hpp"
#include "toolpods.hpp"
#include "ui/operator_api.hpp"
#include "util.hpp"
#include "workprobe.hpp"

namespace machine::toolchanger {

Service g_service;

namespace {

enum Step : size_t {
    StopSpindle, RaiseZ, ToPosition, Open, ToHeight, ArmIn, Unclamp, ArmLower,
    Swap, ArmRaise, Clamp, ArmBack, Close, Leave, kSteps
};
constexpr const char* kText[kSteps] = {
    "STOPPING THE SPINDLE", "RAISING Z", "TO THE CHANGE POSITION", "OPEN BOTH SCREENS",
    "SPINDLE TO THE ARM", "ARM TO THE TOOLS", "UNCLAMPING", "ARM DOWN WITH THE TOOLS",
    "SWAPPING", "ARM UP", "CLAMPING", "ARM TO ITS PARK PLACE",
    "CLOSE BOTH SCREENS", "RAISING Z"};
constexpr const char* kPath = "system/machine/magazine.cfg";
constexpr size_t kX = 0, kY = 1, kZ = 2;
constexpr int32_t kNear = 200;                               // 0.02 mm or degrees
constexpr uint64_t kInputTimeoutUs = 5'000'000;
constexpr uint8_t kLostMs = 10;                              // a switch may bounce for less
constexpr float kArmReach = 140.0f;                          // the arm sweeps no further in front of the change place, mm
constexpr float kTeachRange = 10.0f;                         // a taught angle this far from the old one is a mistake
constexpr float kPush = 0.15f;                               // further on than this, a jaw pushes the tool it holds aside
constexpr int32_t kTurn = 360 * motion::COUNTS_PER_UNIT;

uint64_t now_us() noexcept {
    auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_us() : 0;
}
bool on(const char* signal) noexcept {
    bool value = false;
    return automation::signals::get_named_signal_bool(signal, value) && value;
}
bool output(const char* name, bool value) noexcept { return automation::signals::set_named_signal_bool(name, value); }
int32_t counts(float v) noexcept {
    return static_cast<int32_t>(v * static_cast<float>(motion::COUNTS_PER_UNIT) + (v < 0 ? -0.5f : 0.5f));
}
float at(size_t axis) noexcept {
    return static_cast<float>(motion::g_motion.axis(axis).actual_pos.load(std::memory_order_relaxed)) / static_cast<float>(motion::COUNTS_PER_UNIT);
}
bool near(float a, float b, float by = 0.05f) noexcept { return a - b < by && b - a < by; }
size_t spindle() noexcept { return static_cast<size_t>(kernel::ui::operator_api::spindle_axis_index()); }
const toolpods::Changer& it() noexcept { return toolpods::g_service.changer(); }
size_t chain() noexcept { return static_cast<size_t>(toolpods::g_service.pod(it().pod)->motion_axis); }
// Where the arm parks with its other end in front.
float park2() noexcept { return it().swap - (it().grip - it().park); }
bool parked() noexcept { return near(at(it().arm_axis), it().park) || near(at(it().arm_axis), park2()); }
bool gripping() noexcept { return near(at(it().arm_axis), it().grip) || near(at(it().arm_axis), it().swap); }
bool still(size_t axis) noexcept {
    const auto state = motion::g_motion.axis(axis).traj_state;
    return state == motion::TrajState::Holding || state == motion::TrajState::Idle;
}
bool all_still() noexcept { return still(kX) && still(kY) && still(kZ) && still(chain()) && still(it().arm_axis); }
bool screen(bool rear, bool open) noexcept {
    const auto& ch = it();
    const bool a = on(rear ? ch.rear_open : ch.door_opened);
    const bool b = on(rear ? ch.rear_shut : ch.door_shut);
    return a != b && a == open;
}
bool shut() noexcept { return screen(false, false) && screen(true, false); }
bool screens(bool open) noexcept {
    const bool front = output(it().door, open);
    const bool rear = output(it().rear, open);
    return front && rear;
}

// Diameter of a tool, mm. The library's counts too: a radius edited in the table does not make
// a face mill any smaller.
float across(uint16_t tool) noexcept {
    if (tool == 0 || tool > cnc::offsets::TOOL_OFFSET_COUNT) return 0.0f;
    const auto& t = cnc::offsets::g_service.tool_offsets()[tool - 1];
    const auto side = [](cnc::offsets::ToolKind kind, float radius, float reach) { return kind == cnc::offsets::ToolKind::Turn ? reach : radius; };
    float r = side(t.kind, t.radius, t.length_x);
    const auto* item = t.library < 0 ? nullptr : toollibrary::g_service.item(static_cast<size_t>(t.library));
    if (item && side(item->kind, item->radius, item->reach) > r) r = side(item->kind, item->radius, item->reach);
    return 2.0f * r;
}
constexpr float kMeasured = 0.5f;                            // a measured tool may be this much over its nominal size
bool is_wide(float mm) noexcept { return it().wide > 0.0f && mm > it().wide + kMeasured; }

// Null, or what is wrong with the tools in the pockets, 0 = empty. `as`: one tool that is to
// be taken as `mm` thick.
constexpr const char* kBeside = "the pockets beside a wide tool must be empty";
const char* clash(const uint16_t* tools, size_t n, uint16_t as = 0, float mm = 0.0f) noexcept {
    for (size_t i = 0; i < n; ++i) {
        if (tools[i] == 0) continue;
        const float d = tools[i] == as ? mm : across(tools[i]);
        if (it().widest > 0.0f && d > it().widest + kMeasured) return "too wide for the magazine";
        if (is_wide(d) && n > 1 && (tools[(i + 1) % n] != 0 || tools[(i + n - 1) % n] != 0)) return kBeside;
    }
    return nullptr;
}
size_t list(uint16_t (&tools)[toolpods::Pod::MAX_STATIONS]) noexcept {
    const auto* pod = toolpods::g_service.pod(it().pod);
    for (size_t i = 0; i < pod->station_count; ++i) tools[i] = pod->stations[i].virtual_tool;
    return pod->station_count;
}

} // namespace

size_t Service::steps() noexcept { return kSteps; }
const char* Service::step_text() const noexcept {
    const size_t s = step();
    return state() == State::Idle ? (known() ? "READY" : "WHICH TOOL IS IN THE SPINDLE?") : s < kSteps ? kText[s] : "";
}
bool Service::present() const noexcept { return it().used; }

void Service::select(uint16_t tool) noexcept {
    tool_.store(tool, std::memory_order_release);
    if (tool != 0) (void)cnc::offsets::g_service.select_tool(static_cast<size_t>(tool - 1));
}

size_t Service::row() const noexcept {
    const uint16_t n = tool();
    return present() && known() && n != 0 ? static_cast<size_t>(n - 1) : cnc::offsets::g_service.active_tool();
}

const char* Service::declare(uint16_t tool) noexcept {
    size_t pod = 0, station = 0;
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (tool != 0 && (!toolpods::g_service.lookup_virtual_tool(tool, pod, station) || pod != it().pod)) return "no pocket for this tool";
    select(tool);
    known_.store(true, std::memory_order_release);
    changed_.store(true, std::memory_order_release);
    return nullptr;
}

const char* Service::pocket_holds(uint16_t tool) noexcept {
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (tool > cnc::offsets::TOOL_OFFSET_COUNT) return "there is no such tool";
    uint16_t tools[toolpods::Pod::MAX_STATIONS]{};
    const size_t n = list(tools), here = pocket() - 1;
    if (n == 0 || tools[here] == tool) return nullptr;
    size_t from = 0;
    while (from < n && (tool == 0 || tools[from] != tool)) ++from;
    // Listed in another pocket, the two change places. Otherwise the one listed here leaves the magazine.
    const uint16_t was = tools[here];
    if (from == n && was != 0 && known() && was == tool_) return "it is kept for the tool in the spindle";
    if (from < n) tools[from] = was;
    tools[here] = tool;
    if (const char* wrong = clash(tools, n)) return wrong;
    if (from < n) (void)toolpods::g_service.assign_virtual_tool(it().pod, from, was);
    (void)toolpods::g_service.assign_virtual_tool(it().pod, here, tool);
    changed_.store(true, std::memory_order_release);
    return nullptr;
}

bool Service::wide(uint16_t tool) const noexcept { return present() && is_wide(across(tool)); }
uint16_t Service::beside(size_t pocket) const noexcept {
    uint16_t tools[toolpods::Pod::MAX_STATIONS]{};
    const size_t n = present() ? list(tools) : 0;
    if (n < 2 || pocket == 0 || pocket > n) return 0;
    const uint16_t a = tools[pocket % n], b = tools[(pocket + n - 2) % n];
    return wide(a) ? a : wide(b) ? b : 0;
}
const char* Service::room_for(uint16_t tool, float mm) const noexcept {
    if (!present()) return nullptr;
    uint16_t tools[toolpods::Pod::MAX_STATIONS]{};
    const size_t n = list(tools);
    return clash(tools, n, tool, mm);
}

const char* Service::start(uint16_t tool) noexcept {
    size_t pod = 0;
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (workprobe::g_service.busy()) return "the probe is measuring";
    if (!known()) return "say which tool is in the spindle first";
    const auto& ch = it();
    if (tool != 0 && (!toolpods::g_service.lookup_virtual_tool(tool, pod, station_) || pod != ch.pod)) return "the tool is in no pocket";
    next_.store(0, std::memory_order_release);
    if (tool == tool_) return nullptr;
    // Its own pocket is the empty one.
    const bool two = tool != 0 && tool_ != 0 && (wide(tool) || wide(tool_));
    if ((tool == 0 || two) && (!toolpods::g_service.lookup_virtual_tool(tool_, pod, station_) || pod != ch.pod)) return "no pocket for the old tool";
    uint16_t tools[toolpods::Pod::MAX_STATIONS]{};
    const size_t n = list(tools);
    if (const char* wrong = clash(tools, n)) return wrong;
    if (!motion::Kernel::cycle_permitted()) return motion::Kernel::cycle_refusal();
    for (const size_t axis : {kX, kY, kZ, chain(), static_cast<size_t>(ch.arm_axis), spindle()}) {
        const auto& a = motion::g_motion.axis(axis);
        if (a.fault_latched || !a.enabled || !a.drive || !a.drive->live()) return "the drives are off";
    }
    if (!parked() || !arm_up()) return "the arm is not up and parked";
    if (!shut()) return "both screens must be shut";
    if (workprobe::g_service.on()) workprobe::g_service.abort();       // no radio in the magazine
    target_     = two ? 0 : tool;
    then_       = two ? tool : 0;
    old_        = tool_;
    other_      = near(at(ch.arm_axis), park2());
    epoch_      = motion::g_motion.stop_epoch();
    entered_    = false;
    problem_[0] = '\0';
    step_.store(StopSpindle, std::memory_order_relaxed);
    state_.store(State::Working, std::memory_order_release);
    changed_.store(true, std::memory_order_release);
    return nullptr;
}

const char* Service::carry_on() noexcept {
    if (state() != State::Stopped) return "nothing to go on with";
    if (!motion::Kernel::cycle_permitted()) return motion::Kernel::cycle_refusal();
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
    then_       = 0;
    problem_[0] = '\0';
    state_.store(State::Idle, std::memory_order_release);
    changed_.store(true, std::memory_order_release);
    return nullptr;
}

size_t Service::pocket() const noexcept {
    const auto* pod = present() ? toolpods::g_service.pod(it().pod) : nullptr;
    if (!pod || pod->station_count == 0) return 0;
    const int32_t part = kTurn / static_cast<int32_t>(pod->station_count);
    int32_t now = motion::g_motion.axis(chain()).commanded_position % kTurn;
    if (now < 0) now += kTurn;
    return static_cast<size_t>((now + part / 2) / part) % pod->station_count + 1;
}
uint16_t Service::pocket_tool() const noexcept {
    const size_t n = pocket();
    return n == 0 ? 0 : toolpods::g_service.pod(it().pod)->stations[n - 1].virtual_tool;
}
float Service::arm() const noexcept { return present() ? at(it().arm_axis) : 0.0f; }
bool Service::clamp_open() const noexcept { return present() && !closed(); }
bool Service::closed() const noexcept { return !on(it().unclamped) && (on(it().clamped) || (it().empty[0] != '\0' && on(it().empty))); }
bool Service::door_open() const noexcept { return present() && screen(false, true) && screen(true, true); }
const char* Service::screen_state(bool rear) const noexcept {
    if (screen(rear, true)) return "OPEN";
    if (screen(rear, false)) return "SHUT";
    return on(rear ? it().rear_open : it().door_opened) ? "FAULT" : "MOVING";
}
bool Service::arm_up() const noexcept { return on(it().arm_up) && !on(it().arm_down); }
bool Service::arm_locked() const noexcept { return it().arm_locked[0] == '\0' || on(it().arm_locked); }
bool Service::arm_out() const noexcept {
    // Not while it is still unknown where the arm is, or RESET could never bring it back.
    if (!present() || !motion::g_motion.axis(it().arm_axis).drive || !motion::g_motion.axis(it().arm_axis).drive->live()) return false;
    return !parked() || !arm_up();
}
bool Service::in_line() const noexcept { return on(it().in_line); }

// A drawbar that pulls a tool stops short of its end. If it reaches the end although a tool should be
// there, that has come out: everything stops, and an operator has to say what is in the spindle.
void Service::watch_clamp() noexcept {
    if (state() == State::Working || !known() || tool() == 0 || it().empty[0] == '\0' || !on(it().empty)) { gone_ms_ = 0; return; }
    if (++gone_ms_ < kLostMs) return;
    gone_ms_ = 0;
    motion::g_motion.stop_all();
    kernel::util::k_snprintf(problem_, sizeof(problem_), "T%u is gone: the clamp is empty", static_cast<unsigned>(tool()));
    known_.store(false, std::memory_order_release);
    changed_.store(true, std::memory_order_release);
    trip_epoch_.store(motion::g_motion.stop_epoch(), std::memory_order_release);
}
const char* Service::tripped() const noexcept {
    const uint32_t at = trip_epoch_.load(std::memory_order_acquire);
    return at != 0 && at == motion::g_motion.stop_epoch() ? problem_ : nullptr;
}

void Service::watch_transfer() noexcept {
    const auto& ch = it();
    const size_t s = step();
    const bool working = state() == State::Working;
    const bool indexing = !still(chain());
    const bool transfer = (working && s >= ToHeight && s <= ArmBack) || !still(ch.arm_axis) || !parked();
    const char* fault = nullptr;
    if ((on(ch.door_opened) && on(ch.door_shut)) || (on(ch.rear_open) && on(ch.rear_shut)))
        fault = "contradictory screen switches";
    else if (on(ch.arm_up) && on(ch.arm_down))
        fault = "contradictory arm switches";
    else if (indexing && (!parked() || !arm_up() || !shut()))
        fault = "index requires parked arm and shut screens";
    else if (transfer && (!in_line() || indexing))
        fault = "carrier moved: no pocket_in_line";
    else if (transfer && !door_open())
        fault = "screen open feedback lost";
    else if (working && s == Swap && !on(ch.arm_down))
        fault = "arm down feedback lost during swap";
    else if (working && (s == ArmIn || s == Unclamp || s == Clamp || s == ArmBack) && !arm_up())
        fault = "arm up feedback lost at transfer";
    if (!fault) return;
    if (indexing) motion::g_motion.stop_axis(chain());
    if (!still(ch.arm_axis)) motion::g_motion.stop_axis(ch.arm_axis);
    if (working) stop(fault);
    else kernel::util::k_snprintf(problem_, sizeof(problem_), "%s", fault);
}

// The arm swings its tools only while both jaws are locked: braking pulls at them where a jaw is open.
void Service::watch_jaws() noexcept {
    if (still(it().arm_axis) || arm_up() || arm_locked()) { open_ms_ = 0; return; }
    if (++open_ms_ < kLostMs) return;
    open_ms_ = 0;
    motion::g_motion.stop_axis(it().arm_axis);
    char why[48];
    kernel::util::k_snprintf(why, sizeof(why), "the jaws are not locked: no %s", it().arm_locked);
    if (state() == State::Working) stop(why);
    else kernel::util::k_snprintf(problem_, sizeof(problem_), "%s", why);
}

// The spindle where the arm swaps its tool, or out of the arm's way.
bool Service::in_reach(float by) const noexcept { return near(at(kX), it().x, by) && near(at(kY), it().y, by) && near(at(kZ), it().z, by); }
bool Service::clear_of_arm() const noexcept { return at(kY) < it().y - kArmReach || (known() && tool() == 0 && at(kZ) > it().z + 25.0f); }

const char* Service::by_hand(Hand what) noexcept {
    const auto& ch = it();
    auto& m = motion::g_motion;
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (m.estop_latched() || m.stop_active() || m.hold_active()) return "the machine is stopped";
    if (!motion::Kernel::cycle_permitted()) return motion::Kernel::cycle_refusal();
    const auto& s = m.axis(spindle());
    if (s.mode == motion::Mode::CSV && (s.velocity_goal != 0 || s.target_velocity != 0)) return "stop the spindle first";
    const bool raised = arm_up(), lowered = on(ch.arm_down) && !on(ch.arm_up), home = parked(), grip = gripping(), reach = in_reach();
    constexpr const char* kPark = "bring the arm to its park place first";
    constexpr const char* kAway = "bring the spindle to the arm, or move Y to the front";
    constexpr const char* kRefused = "the axis is off, or moving";
    constexpr const char* kWired = "its output is not wired";
    const float angle = at(ch.arm_axis);
    if (!all_still()) return kRefused;
    switch (what) {
        case Hand::PocketBack:
        case Hand::PocketOn: {
            if (!home || !raised || !shut()) return "park and raise arm, shut both screens";
            const size_t n = toolpods::g_service.pod(ch.pod)->station_count;
            return turn_to((pocket() - 1 + (what == Hand::PocketOn ? 1 : n - 1)) % n) ? nullptr : kRefused;
        }
        case Hand::ArmPark: {
            if (!raised) return "lift the arm first";
            if (home) return nullptr;
            if (!door_open() || !in_line() || !still(chain())) return "open both screens and align carrier";
            // Away from the tools only backwards, or the jaws drag them along.
            const bool second = angle > (ch.grip + ch.swap) * 0.5f;
            const float to = second ? park2() : ch.park, tools = second ? ch.swap : ch.grip;
            if ((angle > tools + 0.05f || angle < to)) return "would push the seated tools";
            // Backing off needs no exact place, and the axes cannot be moved to it either.
            if (!in_reach(1.0f) && !clear_of_arm()) return kAway;
            if (in_reach(1.0f) && clamp_open()) return "clamp the tool first";
            return m.move_smooth(ch.arm_axis, counts(to)) ? nullptr : kRefused;
        }
        case Hand::ArmTools:
            if (!door_open() || !in_line() || !still(chain())) return "open both screens and align carrier";
            if (!reach && !clear_of_arm()) return kAway;
            // With what it holds, half a turn; or on from where a change was given up.
            if (lowered && !arm_locked()) return "the jaws are not locked: lift the arm again";
            if (lowered) return m.move_smooth(ch.arm_axis, counts(near(angle, ch.swap) ? ch.grip : ch.swap)) ? nullptr : kRefused;
            if (!raised) return "lift the arm first";
            if (grip) return nullptr;
            if (!home) return kPark;
            if (!in_line() || !door_open()) return "check carrier and screens";
            return m.move_smooth(ch.arm_axis, counts(near(angle, ch.park) ? ch.grip : ch.swap)) ? nullptr : kRefused;
        case Hand::ArmDown:
        case Hand::ArmUp:
            if (!grip) return "bring the arm to the tools first";
            if (!in_line() || !door_open()) return "check carrier and screens";
            if (reach ? !(on(ch.unclamped) && !on(ch.clamped)) : !clear_of_arm()) return reach ? "unclamp the tool first" : kAway;
            if (what == Hand::ArmDown) known_.store(false, std::memory_order_release);
            return output(ch.lower, what == Hand::ArmDown) ? nullptr : kWired;
        case Hand::DoorOpen:
        case Hand::DoorShut:
            if (ch.door[0] == '\0') return "there is no shutter";
            if (!home || !raised) return kPark;
            return screens(what == Hand::DoorOpen) ? nullptr : kWired;
        case Hand::Clamp:
        case Hand::Unclamp:
            // What it held falls, or stays in the arm.
            if (what == Hand::Unclamp) known_.store(false, std::memory_order_release);
            return output(ch.unclamp, what == Hand::Unclamp) ? nullptr : kWired;
        case Hand::Count: break;
    }
    return "unknown";
}

const char* Service::nudge(float degrees) noexcept {
    const auto& ch = it();
    auto& m = motion::g_motion;
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    if (m.estop_latched() || m.stop_active() || m.hold_active()) return "the machine is stopped";
    if (!motion::Kernel::cycle_permitted()) return motion::Kernel::cycle_refusal();
    if (!arm_up()) return "lift the arm first";
    if (!door_open() || !in_line() || !still(chain())) return "open both screens and align carrier";
    if (!all_still()) return "an axis is off, or moving";
    const float to = static_cast<float>(m.axis(ch.arm_axis).commanded_position) / static_cast<float>(motion::COUNTS_PER_UNIT) + degrees;
    // Only round its places: anywhere else there is nothing to teach, and much to hit.
    bool there = false;
    for (const float p : {ch.park, park2(), ch.grip, ch.swap}) there = there || near(to, p, kTeachRange);
    if (!there) return "too far from its places";
    const float place = near(to, ch.grip, kTeachRange) ? ch.grip : ch.swap;
    if (degrees > 0.0f && near(to, place, kTeachRange) && to > place + kPush) return "it would push the tools: take the angle first";
    return m.move_to(ch.arm_axis, counts(to)) ? nullptr : "the axis is off, or moving";
}

const char* Service::teach(Place place) noexcept {
    const auto& ch = it();
    if (!present()) return "no tool changer";
    if (busy()) return "a tool change is not finished";
    const float now = static_cast<float>(motion::g_motion.axis(ch.arm_axis).commanded_position) / static_cast<float>(motion::COUNTS_PER_UNIT);
    const float old = place == Place::Park ? ch.park : place == Place::Grip ? ch.grip : ch.swap;
    if (!near(now, old, kTeachRange)) return "this is not near that place";
    toolpods::g_service.set_arm(place == Place::Park ? now : ch.park, place == Place::Grip ? now : ch.grip, place == Place::Swap ? now : ch.swap);
    return nullptr;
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
// From rest to rest without a jerk, or heavy tools would still swing when they go into spindle and pot.
bool Service::swing(float to) noexcept {
    const size_t axis = it().arm_axis;
    goal_[axis] = counts(to);
    const auto& a = motion::g_motion.axis(axis);
    if (a.commanded_position == goal_[axis] && a.traj_state == motion::TrajState::Holding) return true;
    return motion::g_motion.move_smooth(axis, goal_[axis]);
}
// The nearest way round to a pocket.
bool Service::turn_to(size_t station) noexcept {
    const size_t axis = chain();
    const int32_t now = motion::g_motion.axis(axis).commanded_position;
    int32_t off = (toolpods::g_service.pod(it().pod)->stations[station].position_counts - now) % kTurn;
    if (off > kTurn / 2) off -= kTurn;
    if (off < -kTurn / 2) off += kTurn;
    goal_[axis] = now + off;
    return off == 0 || motion::g_motion.move_to(axis, goal_[axis]);
}
bool Service::there(size_t axis) const noexcept {
    const auto& a = motion::g_motion.axis(axis);
    const int32_t off = a.actual_pos.load(std::memory_order_relaxed) - goal_[axis];
    return a.commanded_position == goal_[axis] && off <= kNear && off >= -kNear;
}

// Gives the orders of a step. False if one was refused.
bool Service::enter() noexcept {
    const auto& ch = it();
    until_us_ = now_us() + kInputTimeoutUs;
    switch (step()) {
        case StopSpindle:
            aligned_ = false;
            spindlelock::g_service.begin();
            return motion::g_motion.set_axis_velocity(spindle(), 0);
        case RaiseZ:       return move(kZ, ch.z_safe);
        case ToPosition:   return shut() && arm_up() && parked() && move(kX, ch.x) && move(kY, ch.y) && turn_to(station_);
        case Open:         return in_line() && still(chain()) && screens(true);
        case ToHeight:     return move(kZ, ch.z);
        case ArmIn:        return arm_up() && in_line() && door_open() && swing(other_ ? ch.swap : ch.grip);
        case Unclamp:      return output(ch.unclamp, true);
        // Up here the jaws are open. A switch that says otherwise would say so below too. Not where a
        // stop left the arm on its way.
        case ArmLower:     return (!arm_up() || ch.arm_locked[0] == '\0' || !arm_locked()) && output(ch.lower, true);
        case Swap:         return in_line() && door_open() && arm_locked() && swing(other_ ? ch.grip : ch.swap);
        case ArmRaise:     return output(ch.lower, false);
        case Clamp:        return output(ch.unclamp, false);
        case ArmBack:      return arm_up() && swing(other_ ? ch.park : park2());
        case Close:        return in_line() && arm_up() && parked() && screens(false);
        case Leave:        return move(kZ, ch.z_safe);
        default:           return false;
    }
}

bool Service::done() noexcept {
    const auto& ch = it();
    switch (step()) {
        case StopSpindle: {
            const auto& s = motion::g_motion.axis(spindle());
            if (s.mode == motion::Mode::CSV) return false;
            if (spindlelock::g_service.lift() != spindlelock::Got::Done) return false;
            if (s.turn.steps == 0) return true;
            if (!aligned_) { aligned_ = motion::g_motion.orient(spindle(), ch.angle_mdeg, epoch_); return false; }
            return motion::g_motion.oriented(spindle());
        }
        case RaiseZ: case ToHeight: case Leave: return there(kZ);
        case ToPosition:
            if (!there(kX) || !there(kY) || !there(chain()) || !still(chain())) { until_us_ = now_us() + kInputTimeoutUs; return false; }
            return in_line();
        case Open:         return door_open() && in_line();
        case ArmIn: case Swap: case ArmBack: return there(ch.arm_axis) && still(ch.arm_axis);
        case Unclamp:      return on(ch.unclamped) && !on(ch.clamped);
        case ArmLower:     return on(ch.arm_down) && !on(ch.arm_up) && arm_locked();
        case ArmRaise:     return arm_up();
        // Where the switch for it exists, closed on nothing is right only if no tool was to come.
        case Clamp:        return closed() && (ch.empty[0] == '\0' || on(ch.empty) == (target_ == 0));
        case Close:        return shut();
        default:           return false;
    }
}

void Service::next() noexcept {
    const size_t s = step();
    // Off the shank the old tool is the arm's; clamped, the new one is ours.
    if (s == ArmLower) select(0);
    if (s == ArmRaise && old_ != 0 && target_ != 0) (void)toolpods::g_service.trade_pockets(old_, target_);
    if (s == Clamp) {
        select(target_);
        if (target_ != 0) toollife::g_service.taken(target_ - 1u);
    }
    if (s == Close && then_ != 0) {
        if (!again()) stop("the tool is in no pocket");
        return;
    }
    if (s + 1 >= kSteps) {
        state_.store(State::Idle, std::memory_order_release);
        changed_.store(true, std::memory_order_release);
        return;
    }
    entered_ = false;
    step_.store(s + 1, std::memory_order_relaxed);
}

// The old tool is in its own pocket and the spindle empty: now the new one, from where the
// chain begins to turn. Everything else stands as it has to.
bool Service::again() noexcept {
    size_t pod = 0;
    if (!toolpods::g_service.lookup_virtual_tool(then_, pod, station_) || pod != it().pod) return false;
    target_  = then_;
    then_    = 0;
    old_     = 0;
    other_   = near(at(it().arm_axis), park2());
    entered_ = false;
    step_.store(ToPosition, std::memory_order_relaxed);
    return true;
}

// Brings the next pocket round while the machine works. Nothing waits for it: the change
// itself looks where the chain stands.
void Service::fetch() noexcept {
    const uint16_t want = next_.load(std::memory_order_acquire);
    if (want == 0) return;
    size_t pod = 0, station = 0;
    const auto& m = motion::g_motion;
    if (m.hold_active() || !motion::Kernel::cycle_permitted()) return;
    next_.store(0, std::memory_order_release);
    if (!present() || !known() || want == tool() || m.estop_latched() || m.stop_active() || !shut() || !arm_up() || !parked()) return;
    // Where a change takes two, the first pocket is that of the tool that goes away.
    const uint16_t first = tool() != 0 && (wide(want) || wide(tool())) ? tool() : want;
    if (toolpods::g_service.lookup_virtual_tool(first, pod, station) && pod == it().pod) (void)turn_to(station);
}

void Service::tick() noexcept {
    if (!present()) return;
    watch_transfer();
    watch_clamp();
    watch_jaws();
    if (state() == State::Idle) { fetch(); return; }
    if (state() != State::Working) return;
    auto& m = motion::g_motion;
    if (m.stop_epoch() != epoch_ || m.estop_latched()) { stop("the machine was stopped"); return; }
    if (m.channel(0).state == motion::ChannelState::Fault) { stop("an axis has a fault"); return; }
    if (m.hold_active() || !motion::Kernel::cycle_permitted()) {
        until_us_ = now_us() + kInputTimeoutUs;
        return;
    }
    if (!entered_) {
        if (!enter()) {
            char why[48] = "a move was refused";
            if (step() == Close && !in_line()) kernel::util::k_snprintf(why, sizeof(why), "the chain has moved: no pocket in line");

            else if (step() == ArmLower && arm_up() && arm_locked()) kernel::util::k_snprintf(why, sizeof(why), "%s is on with the arm up", it().arm_locked);
            else if (step() == Swap && !arm_locked()) kernel::util::k_snprintf(why, sizeof(why), "the jaws are not locked: no %s", it().arm_locked);
            stop(why);
            return;
        }
        entered_ = true;
        return;
    }
    if (done()) { next(); return; }
    const size_t s = step();
    if (s == StopSpindle && spindlelock::g_service.state() == spindlelock::State::Failed) { stop(spindlelock::g_service.problem()); return; }
    if (now_us() <= until_us_) return;
    const auto& ch = it();
    const char* missing = s == ToPosition ? ch.in_line : s == Open ? (!in_line() ? ch.in_line : screen(false, true) ? ch.rear_open : ch.door_opened) : s == Close ? (screen(false, false) ? ch.rear_shut : ch.door_shut)
                        : s == Unclamp ? ch.unclamped : s == Clamp ? ch.clamped : s == ArmLower ? (on(ch.arm_down) ? ch.arm_locked : ch.arm_down) : s == ArmRaise ? ch.arm_up : nullptr;
    if (!missing) return;
    char why[48];
    if (s == Clamp && closed()) kernel::util::k_snprintf(why, sizeof(why), target_ != 0 ? "clamped, but there is no tool" : "clamped a tool that should not be there");
    else kernel::util::k_snprintf(why, sizeof(why), "no %s", missing);
    stop(why);
}

// One line for each pocket, as pocket=tool, and what the spindle held.
void Service::save_if_changed() noexcept {
    if (!present() || !changed_.exchange(false, std::memory_order_acq_rel)) return;
    const auto* pod = toolpods::g_service.pod(it().pod);
    static char text[512];
    int used = kernel::util::k_snprintf(text, sizeof(text), "whole=%d\nspindle=%u\n", known() && !busy() ? 1 : 0, static_cast<unsigned>(tool()));
    for (size_t i = 0; i < pod->station_count && used > 0 && static_cast<size_t>(used) + 16 < sizeof(text); ++i) {
        used += kernel::util::k_snprintf(text + used, sizeof(text) - static_cast<size_t>(used), "%u=%u\n",
                                         static_cast<unsigned>(i + 1), static_cast<unsigned>(pod->stations[i].virtual_tool));
    }
    // Always as long: write_blob keeps a new copy in memory whenever a file grows.
    size_t end = used > 0 && static_cast<size_t>(used) < sizeof(text) ? static_cast<size_t>(used) : 0;
    while (end < sizeof(text)) text[end++] = '\n';
    (void)kernel::vfs::write_blob(kPath, text, sizeof(text), nullptr);
}

void Service::load() noexcept {
    const char* data = nullptr;
    size_t size = 0;
    static char text[512];
    if (!present()) return;
    if (!kernel::vfs::lookup(kPath, data, size) || !data || size == 0) {
        auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr;
        if (!fs || !fs->read(kPath, text, sizeof(text), &size) || size == 0) return;
        data = text;
    }
    const auto* pod = toolpods::g_service.pod(it().pod);
    const size_t n = pod->station_count;
    uint16_t tools[toolpods::Pod::MAX_STATIONS]{};
    bool seen[toolpods::Pod::MAX_STATIONS]{};
    long whole = 0, held = 0;
    size_t got = 0;
    for (size_t i = 0; i < size;) {
        const char* key = data + i;
        size_t len = 0;
        while (i < size && data[i] != '=' && data[i] != '\n') { ++i; ++len; }
        if (i >= size || data[i] != '=') { ++i; continue; }
        long value = 0;
        for (++i; i < size && data[i] >= '0' && data[i] <= '9' && value < 100'000; ++i) value = value * 10 + (data[i] - '0');
        while (i < size && data[i] != '\n') ++i;
        ++i;
        if (key[0] == 'w') { whole = value; continue; }
        if (key[0] == 's') { held = value; continue; }
        size_t pocket = 0;
        for (size_t k = 0; k < len && key[k] >= '0' && key[k] <= '9' && pocket < 1000; ++k) pocket = pocket * 10 + static_cast<size_t>(key[k] - '0');
        if (pocket < 1 || pocket > n || value > static_cast<long>(cnc::offsets::TOOL_OFFSET_COUNT)) continue;
        if (!seen[pocket - 1]) ++got;
        seen[pocket - 1] = true;
        tools[pocket - 1] = static_cast<uint16_t>(value);
    }
    // A line for every pocket, no tool twice, and nothing beside a wide one. The operator may have
    // taken tools out of the magazine or put others in, so it need not be those of the tool file.
    bool same = got == n && clash(tools, n) == nullptr;
    for (size_t i = 0; i < n && same; ++i) {
        for (size_t k = i + 1; k < n; ++k) same = same && (tools[i] == 0 || tools[k] != tools[i]);
    }
    if (!same) { early_uart_puts("[changer] magazine.cfg does not fit the tool file: the pockets are as in the tool file\n"); return; }
    for (size_t i = 0; i < n; ++i) (void)toolpods::g_service.assign_virtual_tool(it().pod, i, tools[i]);
    last_ = static_cast<uint16_t>(held);
    if (whole == 0) kernel::util::k_snprintf(problem_, sizeof(problem_), "last change not finished: check the pockets");
}

} // namespace machine::toolchanger
