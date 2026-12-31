// SPDX-License-Identifier: MIT OR Apache-2.0

#include "interpreter.hpp"

#include "../cnc/mdi.hpp"
#include "../cnc/offsets.hpp"
#include "../cnc/program_stream.hpp"
#include "../automation/macro_runtime.hpp"
#include "../automation/probe_runtime.hpp"
#include "../automation/signals.hpp"
#include "../ethercat/master.hpp"
#include "../machine/machine_topology.hpp"
#include "../render/machine_model.hpp"
#include "../ui/operator_api.hpp"
#include "../miniOS.hpp"
#include "../klog.hpp"
#include "../machine/kincal.hpp"
#include "../machine/mcodes.hpp"
#include "../machine/toolchanger.hpp"
#include "../machine/toollife.hpp"
#include "../machine/spindlehealth.hpp"
#include "../machine/toolpods.hpp"
#include "../machine/toolsetter.hpp"
#include "../machine/workprobe.hpp"
#include "../machine/spindlelock.hpp"
#include "../machine/spindlehealth.hpp"
#include "../machine/hobbing.hpp"
#include "../util.hpp"
#include "../util_math.hpp"

namespace cnc::interp {

namespace {

using kernel::util::math::absf;
using motion::um;
using kernel::util::math::atan2_d;
using kernel::util::math::sincos_d;
using kernel::util::math::sqrt_d;
using kernel::util::math::kPiD;

struct ParsedLine {
    bool set_absolute = false;
    bool absolute = true;
    bool set_inch_mode = false;
    bool inch_mode = false;
    bool set_plane = false;
    Plane plane = Plane::XY;
    bool set_motion_mode = false;
    MotionMode motion_mode = MotionMode::Rapid;
    bool set_exact_stop = false;
    bool exact_stop = false;
    int set_cutter_comp = -1;       // 0=G40, 1=G41, 2=G42
    int set_canned_cycle = -1;      // 0=G80, 81/82/83
    bool set_retract_mode = false;
    bool retract_r_plane = false;   // false=G98, true=G99
    bool g92_set = false;
    bool g92_cancel = false;
    bool dwell = false;
    bool machine_coordinates = false;
    int select_work = -1;
    bool home = false;
    bool tool_length_enable = false;
    bool tool_length_cancel = false;
    bool tcp_enable = false;
    bool tcp_cancel = false;
    long tool_word = -1;
    long h_word = -1;
    long d_word = -1;
    static constexpr size_t MAX_MCODES_PER_LINE = 4;
    long m_codes[MAX_MCODES_PER_LINE]{-1, -1, -1, -1};
    uint8_t m_code_count = 0;
    long p_word = -1;
    double p_float = 0.0;
    bool has_p = false;
    long q_word = -1;
    double q_float = 0.0;
    bool has_q = false;
    uint32_t feed = 0;
    double feed_rate = 0.0;
    bool set_feed = false;
    int contour_code = 0;           // 50 = G05, 51 = G05.1, -1 = another G05.x
    int32_t spindle = 0;
    bool set_spindle = false;
    bool axis_words[6]{};
    double axis_values[6]{};
    double i_word = 0.0;
    double j_word = 0.0;
    double k_word = 0.0;
    double r_word = 0.0;
    bool has_i = false;
    bool has_j = false;
    bool has_k = false;
    bool has_r = false;
    uint8_t g_code_count = 0;
    bool scaling_off = false;       // G50 / G50.1, which must stand without words
    int per_rev = -1;               // G95 = 1, G94 = 0
    int css = -1;                   // G96 = 1, G97 = 0
    double s_word = 0.0;
    // G65: P is the number of a probing cycle and every other word belongs to it.
    long call = -1;
    machine::workprobe::Words words{};
    // The first thing on the line that miniOS cannot do. Skipping it would cut
    // something else than was programmed, so the program stops there.
    char error[48]{};
};

inline int32_t round_to_i32(double v) noexcept {
    if (v >  2147483000.0) return  2147483000;
    if (v < -2147483000.0) return -2147483000;
    return static_cast<int32_t>(v >= 0.0 ? v + 0.5 : v - 0.5);
}

inline char to_upper_ascii(char c) noexcept {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 32) : c;
}

inline bool is_rotary_letter(char word) noexcept {
    return word == 'A' || word == 'B' || word == 'C';
}

void set_fault(Runtime::ChannelState& state, const char* reason) noexcept {
    // The panel reads the reason, from another thread, once it sees the state.
    state.fault_line = state.line;
    state.halted = false;
    kernel::util::safe_strcpy(state.fault_reason, reason ? reason : "fault",
                              sizeof(state.fault_reason));
    std::atomic_thread_fence(std::memory_order_release);
    state.state = State::Fault;
}

bool is_space(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

double arc_delta_for_mode(double start_angle, double end_angle, MotionMode mode) {
    double delta = end_angle - start_angle;
    // Start and end on the same point is a full turn, whatever the last bit says.
    constexpr double kSame = 1e-9;
    if (mode == MotionMode::ArcCW) {
        if (delta >= -kSame) delta -= 2.0 * kPiD;
    } else {
        if (delta <= kSame) delta += 2.0 * kPiD;
    }
    return delta;
}

bool solve_arc_center_from_radius(double start_u, double start_v,
                                  double end_u, double end_v,
                                  double radius_word,
                                  MotionMode mode,
                                  double& center_u, double& center_v) {
    const double chord_u = end_u - start_u;
    const double chord_v = end_v - start_v;
    const double chord = sqrt_d(chord_u * chord_u + chord_v * chord_v);
    const double half = chord * 0.5;
    double radius = radius_word < 0.0 ? -radius_word : radius_word;
    // A half circle whose R was rounded down.
    if (radius < half && radius > half - um(5)) radius = half;
    if (chord <= 0.0 || radius < half) return false;

    // Going clockwise by less than half a turn the centre is on the right.
    const double height = sqrt_d(radius * radius - half * half);
    const double side = ((mode == MotionMode::ArcCW) != (radius_word < 0.0)) ? -height : height;
    center_u = (start_u + end_u) * 0.5 - chord_v / chord * side;
    center_v = (start_v + end_v) * 0.5 + chord_u / chord * side;
    return true;
}

#define LINE_ERROR(parsed, ...) \
    do { if (!(parsed).error[0]) kernel::util::k_snprintf((parsed).error, sizeof((parsed).error), __VA_ARGS__); } while (0)

double parse_number(const char* s, size_t& idx, char word, ParsedLine& parsed) {
    while (is_space(s[idx])) ++idx;
    size_t digit = idx;
    if (s[digit] == '-' || s[digit] == '+') ++digit;
    if (s[digit] == '.') ++digit;
    if (s[digit] < '0' || s[digit] > '9') {
        LINE_ERROR(parsed, "%c has no number", word);
        return 0.0;
    }
    return kernel::util::parse_double_at(s, idx);
}

size_t axis_letter_index(char word) {
    switch (word) {
        case 'X': return 0;
        case 'Y': return 1;
        case 'Z': return 2;
        case 'A': return 3;
        case 'B': return 4;
        case 'C': return 5;
        default: return 6;
    }
}

} // namespace

// Forward declaration: parse_line is a file-scope static helper defined later
// in this TU (near tick_channel for locality). Needed here so Runtime member
// functions above that point — specifically Runtime::restart_at_line — can
// call it.
static bool parse_line(const char* s, ParsedLine& parsed);
static bool resolve_targets(Runtime::ChannelState& state, Runtime& runtime, size_t channel,
                            const ParsedLine& parsed, int32_t targets[motion::MAX_AXES],
                            uint64_t& axis_mask, int32_t out_tip_targets[3] = nullptr);

static void set_feed(Runtime::ChannelState& state, const ParsedLine& parsed) noexcept {
    if (!parsed.set_feed) return;
    state.feed = parsed.feed;
    state.feed_rate = parsed.feed_rate;
    state.feed_default = false;
}

static int spindle_axis() noexcept { return kernel::ui::operator_api::spindle_axis_index(); }

// The table that can turn like a lathe's chuck, or -1.
static int table_axis() noexcept {
    for (size_t i = 0; i < motion::MAX_AXES; ++i) if (motion::g_motion.axis(i).turn.max_rpm > 0) return static_cast<int>(i);
    return -1;
}

static bool turning_tool(const Runtime::ChannelState& state) noexcept {
    return offsets::g_service.tool_offsets()[state.active_tool].kind == offsets::ToolKind::Turn;
}

// What G94 to G97 and G50 S change. F means something else after G94 or G95, so
// the old one is not used any longer.
static void set_modes(Runtime::ChannelState& state, const ParsedLine& parsed) noexcept {
    if (parsed.per_rev >= 0 && state.per_rev != (parsed.per_rev == 1)) {
        state.per_rev = parsed.per_rev == 1;
        state.feed = 0;
        state.feed_rate = 0.0;
    }
    if (parsed.css == 0 && state.css) state.table_rpm = state.table_told;
    if (parsed.css >= 0) state.css = parsed.css == 1;
    if (!parsed.set_spindle) return;
    if (parsed.scaling_off) state.rpm_limit = parsed.spindle;
    else if (state.css) state.css_speed = parsed.s_word < 0.0 ? 0.0 : parsed.s_word;
    else if (state.table_on && parsed.m_code_count == 0) state.table_rpm = state.table_rpm < 0 ? -parsed.spindle : parsed.spindle;
}

// G05.1 Q1 [R1..R10] / G05 P10000 switch high-speed contouring on, G05.1 Q0 /
// G05 P0 off. Returns what is wrong with the line, or nullptr.
static void check_line(const Runtime& runtime, size_t channel, ParsedLine& parsed) noexcept;
// Longest line read, with the zero behind it.
static constexpr size_t kLineSize = 256;

static const char* set_contour(Runtime::ChannelState& state, const ParsedLine& parsed) noexcept {
    if (parsed.g_code_count > 1 || parsed.m_code_count != 0 || parsed.set_feed || parsed.set_spindle ||
        parsed.tool_word >= 0) return "G05 / G05.1 needs a line of its own";
    for (const bool word : parsed.axis_words) if (word) return "G05 / G05.1 needs a line of its own";
    bool on = false;
    double level = 5.0;
    if (parsed.contour_code == 51) {
        if (!parsed.has_q) return "G05.1 needs Q1 or Q0";
        if (parsed.q_float != 0.0 && parsed.q_float != 1.0) return "G05.1: only Q1 and Q0 are supported";
        on = parsed.q_float == 1.0;
        if (on && parsed.has_r) level = parsed.r_word;
        if (level < 1.0 || level > 10.0) return "G05.1 Q1: R must be 1 to 10";
    } else if (parsed.contour_code == 50) {
        if (!parsed.has_p || (parsed.p_float != 0.0 && parsed.p_float != 10000.0)) {
            return "G05: only P10000 and P0 are supported";
        }
        on = parsed.p_float != 0.0;
    } else {
        return "unknown G05 code";
    }
    state.contour_on = on;
    state.contour = static_cast<uint8_t>(level + 0.5);
    return nullptr;
}

Runtime g_runtime;

Runtime::Runtime() noexcept = default;

void Runtime::apply_tool_length(size_t channel) noexcept {
    auto& state = channels_[channel];
    const auto& t = offsets::g_service.tool_offsets()[state.length_tool];
    double x = t.length_x, y = t.length_y;
    if (t.kind == offsets::ToolKind::Turn) {
        // From the edge to the spindle axis. The spindle turns clockwise from above.
        double s = 0.0, c = 1.0;
        sincos_d((state.lock_mdeg >= 0 ? state.lock_mdeg : t.angle_mdeg) * kPiD / 180'000.0, s, c);
        x = -t.length_x * c;
        y = t.length_x * s;
    }
    const auto counts = [&](char word, double v) {
        uint8_t ax = 0;
        return round_to_i32(v * (resolve_axis_word(channel, word, ax) ? motion::g_motion.counts_per_unit(ax)
                                                                      : motion::DEFAULT_COUNTS_PER_UNIT));
    };
    state.tool_length_counts   = counts('Z', t.length);
    state.tool_length_x_counts = counts('X', x);
    state.tool_length_y_counts = counts('Y', y);
    refresh_tip(channel);
}

void Runtime::take_positions(size_t channel) noexcept {
    auto& state = channels_[channel];
    const uint64_t axes = program_axes(channel);
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        if (((axes >> i) & 1u) == 0 || motion::g_motion.turning(i)) continue;
        const int32_t at = motion::g_motion.axis(i).actual_pos.load(std::memory_order_relaxed);
        const int64_t off = static_cast<int64_t>(at) - state.targets[i];
        if (off > um(10) || off < -um(10)) state.targets[i] = at;
    }
    refresh_tip(channel);
}

uint64_t Runtime::now_us() const noexcept {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return t ? t->get_system_time_us() : 0;
}

bool Runtime::load_selected(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS || executing(channel)) return false;
    if (!programs::g_store.open_selected(channel)) return false;
    kernel::core::ScopedLock scan_lock(scan_lock_);
    auto& ch = channels_[channel];
    ch.program_index = programs::g_store.loaded(channel);
    if (const auto* p = programs::g_store.loaded_program(channel)) {
        stream::g_readers[channel].open(ch.program_index, p->text_size, p->text.data(), p->head_size);
    }
    ch.scan_target = 0;
    ch.text_offset = 0;
    ch.line = 0;
    ch.block = 0;
    ch.fault_line = 0;
    ch.fault_reason[0] = '\0';
    ch.barrier_token = 0;
    ch.barrier_mask = 0;
    ch.dwell_until_us = 0;
    ch.feed = 1000;
    ch.feed_rate = 1000.0;
    ch.feed_default = true;
    ch.contour_on = true;
    ch.contour = 5;
    ch.cut_line = 0;
    ch.fault_pending = false;
    if (ch.tcp_by_program) ch.tcp_active = ch.tcp_by_program = false;
    ch.spindle = 0;
    ch.absolute = true;
    ch.motion_mode = MotionMode::Rapid;
    ch.plane = Plane::XY;
    ch.inch_mode = false;
    ch.exact_stop = false;
    ch.cutter_comp = 0;
    ch.cutter_comp_tool = 0;
    ch.canned_cycle = 0;
    ch.retract_r_plane = false;
    ch.cycle_r_counts = 0;
    ch.cycle_z_counts = 0;
    ch.cycle_q_counts = 0;
    ch.cycle_p_ms = 0;
    for (int i = 0; i < 6; ++i) ch.g92_offset[i] = 0;
    ch.active_work = offsets::g_service.active_work();
    ch.active_tool = machine::toolchanger::g_service.row();
    ch.pending_tool = ch.active_tool;
    ch.pending_none = false;
    ch.length_tool = ch.active_tool;
    const int table = table_axis();
    ch.table_on = table >= 0 && motion::g_motion.turning(static_cast<size_t>(table)) &&
                  motion::g_motion.axis(static_cast<size_t>(table)).velocity_goal != 0;
    ch.table_rpm = ch.table_told = ch.table_on ? motion::g_motion.axis(static_cast<size_t>(table)).velocity_goal : 0;
    ch.css = ch.per_rev = false;
    ch.css_speed = 0.0;
    ch.rpm_limit = 0;
    const int spindle = spindle_axis();
    ch.spindle_on = spindle >= 0 && motion::g_motion.axis(static_cast<size_t>(spindle)).velocity_goal != 0;
    ch.lock_mdeg = -1;
    if (!motion::g_motion.oriented(static_cast<size_t>(spindle_axis()), &ch.lock_mdeg)) ch.lock_mdeg = -1;
    ch.wait_for = ChannelState::For::Macro;
    ch.off_after = 0;
    ch.tool_length_active = false;
    ch.tool_length_counts = 0;
    ch.tool_length_x_counts = 0;
    ch.tool_length_y_counts = 0;
    ch.coolant_mist = false;
    ch.coolant_flood = false;
    ch.sweep = Runtime::ChannelState::SweepState{};
    ch.cycle = Runtime::ChannelState::CycleState{};
    ch.gear = Runtime::ChannelState::GearState{};
    ch.off_after = 0;
    ch.coolant_off_after = ch.ending = ch.pausing = false;
    ch.restore = ChannelState::Restore{};
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        ch.targets[i] = motion::g_motion.axis(i).actual_pos.load(std::memory_order_relaxed);
    }
    refresh_tip(channel);
    ch.loaded = true;
    ch.state = State::Ready;
    return true;
}

static int32_t lock_angle(const Runtime::ChannelState& state, const ParsedLine& parsed) noexcept;

static const char* not_ready(const Runtime::ChannelState& ch) noexcept {
    if (machine::toolchanger::g_service.arm_out()) return "the tool arm is not parked: ARM TO PARK";
    const int table = table_axis();
    if (table < 0) return nullptr;
    const auto& a = motion::g_motion.axis(static_cast<size_t>(table));
    if (ch.table_on && !(motion::g_motion.turning(static_cast<size_t>(table)) && a.velocity_goal != 0)) {
        return "the table does not turn: start at M3 P2";
    }
    // Left as a spindle by a stop.
    if (!ch.table_on && motion::g_motion.turning(static_cast<size_t>(table)) &&
        !motion::g_motion.set_turning(static_cast<size_t>(table), false)) return "the table is still turning";
    return nullptr;
}

bool Runtime::start(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    auto& ch = channels_[channel];
    if (motion::g_motion.estop_latched() || !motion::Kernel::cycle_permitted()) return false;
    if (ch.state == State::Paused) {
        ch.wait_for = ChannelState::For::Restore;
        ch.state = State::WaitingMacro;
        return true;
    }
    if (executing(channel)) return false;
    // Another program may have been opened since: never go on in its middle.
    if (ch.program_index != programs::g_store.loaded(channel)) ch.loaded = false;
    if (scanning(channel)) return false;
    if (machine::toolchanger::g_service.busy() || machine::toolsetter::g_service.busy() || machine::workprobe::g_service.busy()) return false;
    if (!ch.loaded && !load_selected(channel)) return false;
    const char* wrong = not_ready(ch);
    char why[48];
    if (!wrong && restart_blocked(channel, why, sizeof(why))) wrong = why;
    if (wrong) {
        set_fault(ch, wrong);
        rewind(channel);
        return false;
    }
    ch.run_epoch = motion::g_motion.stop_epoch();
    ch.stopped_line = 0;
    if (ch.restore.ready) {
        ch.wait_for = ChannelState::For::Restore;
        ch.state = State::WaitingMacro;
        return true;
    }
    ch.state = State::Running;
    return true;
}

bool Runtime::start_all_loaded() noexcept {
    bool any = false;
    // A program that waits half way goes on alone: the other channel's may have ended,
    // and would begin again.
    for (size_t ch = 0; ch < programs::MAX_CHANNELS; ++ch) {
        const auto& st = channels_[ch];
        if (st.state != State::Paused && !(st.state == State::Ready && st.loaded && st.restore.ready)) continue;
        (void)start(ch);
        any = true;
    }
    if (any) return true;
    for (size_t ch = 0; ch < programs::MAX_CHANNELS; ++ch) {
        // The last MDI line stays selected on its channel. CYCLE START must not
        // run it again, least of all one the operator just aborted.
        const auto* program = programs::g_store.selected_program(ch);
        if (program && kernel::util::kstrcmp(program->name, mdi::kProgramName) == 0) continue;
        if (program || channels_[ch].loaded) {
            any |= start(ch);
        }
    }
    return any;
}

// Forget the interrupted run. `loaded` is dropped so the next start() reloads
// the program: it used to continue mid-program from targets the machine had
// never reached.
void Runtime::rewind(size_t channel) noexcept {
    auto& ch = channels_[channel];
    ch.sweep = ChannelState::SweepState{};
    ch.scan_target = 0;
    ch.fault_pending = false;
    ch.cycle = ChannelState::CycleState{};
    if (ch.gear.on) ch.table_on = false;                 // tick() takes the lock off
    ch.gear = ChannelState::GearState{};
    for (auto& out : ch.pending_outputs) out = ChannelState::PendingOutput{};
    ch.pending_outputs_count = 0;
    ch.off_after = 0;
    ch.coolant_off_after = ch.ending = ch.pausing = false;
    ch.restore = ChannelState::Restore{};
    ch.next_m = ch.after_count = 0;
    ch.wait_signal[0] = '\0';
    ch.loaded = false;
}

bool Runtime::any_executing() const noexcept {
    for (size_t c = 0; c < programs::MAX_CHANNELS; ++c) if (executing(c)) return true;
    return false;
}

bool Runtime::machine_at_work() const noexcept {
    return any_executing() || motion::g_motion.path_axes() != 0 || motion::g_motion.stop_active();
}

bool Runtime::executing(size_t channel) const noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    const State st = channels_[channel].state;
    return st == State::Running || st == State::WaitingBarrier ||
           st == State::WaitingMacro || st == State::Dwell || st == State::Paused;
}

void Runtime::program_changed(size_t idx) noexcept {
    for (size_t c = 0; c < programs::MAX_CHANNELS; ++c) {
        if (channels_[c].program_index != idx || executing(c)) continue;
        channels_[c].loaded = false;
        channels_[c].stopped_line = 0;
    }
}

bool Runtime::stop(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    kernel::core::ScopedLock scan_lock(scan_lock_);
    // Where the machine was, not where it was reading.
    if (executing(channel)) channels_[channel].line = channels_[channel].stopped_line = channels_[channel].cut_line;
    channels_[channel].state = State::Complete;
    rewind(channel);
    return true;
}

bool Runtime::halt_if_stopped(size_t channel) noexcept {
    auto& ch = channels_[channel];
    const bool estop = motion::g_motion.estop_latched();
    if (!estop && ch.run_epoch == motion::g_motion.stop_epoch()) return false;
    ch.line = ch.stopped_line = ch.cut_line;       // where the machine was, not where it was reading
    // Fault, not Complete: the job scheduler counts Complete as a finished part.
    const char* lost = ch.gear.on ? motion::g_motion.sync_link().lost.load(std::memory_order_acquire) : nullptr;
    if (!lost) lost = machine::spindlelock::g_service.tripped();
    if (!lost) lost = machine::toolchanger::g_service.tripped();
    if (!lost) lost = machine::workprobe::g_service.tripped();
    set_fault(ch, estop ? "E-STOP" : lost ? lost : "stopped by operator");
    ch.halted = !lost;
    rewind(channel);
    return true;
}

bool Runtime::set_tcp_active(size_t channel, bool active) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    auto& st = channels_[channel];
    st.tcp_active = active;
    refresh_tip(channel);
    return true;
}

bool Runtime::tcp_active(size_t channel) const noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    return channels_[channel].tcp_active;
}

bool Runtime::set_axis_map(size_t channel, char word, int8_t motion_axis) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    const size_t idx = axis_letter_index(to_upper_ascii(word));
    if (idx >= 6) return false;
    if (motion_axis < -1 || motion_axis >= static_cast<int8_t>(motion::MAX_AXES)) return false;
    axis_map_[channel][idx] = motion_axis;
    return true;
}

void Runtime::clear_axis_map(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS) return;
    for (size_t i = 0; i < 6; ++i) axis_map_[channel][i] = -1;
}

void Runtime::sync_axis_map_from_chain(const render::kinematic::KinematicChain& chain) noexcept {
    for (size_t ch = 0; ch < programs::MAX_CHANNELS; ++ch) clear_axis_map(ch);
    for (size_t i = 0; i < chain.axis_count; ++i) {
        const auto& ax = chain.axes[i];
        if (ax.motion_axis < 0 || ax.motion_axis >= static_cast<int8_t>(motion::MAX_AXES)) continue;
        if (ax.channel >= programs::MAX_CHANNELS) continue;
        if (ax.name[0] != '\0' && ax.name[1] == '\0') {
            (void)set_axis_map(ax.channel, ax.name[0], ax.motion_axis);
        }
    }
}

bool Runtime::restart_at_line(size_t channel, size_t target_line) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    if (!load_selected(channel)) return false;
    auto& state = channels_[channel];

    const auto* program = programs::g_store.loaded_program(channel);
    if (!program || !program->loaded) {
        set_fault(state, "no program loaded");
        return false;
    }

    if (target_line <= 1) return true;         // the top: load_selected did it
    kernel::core::ScopedLock scan_lock(scan_lock_);
    // As at the start of a program, whatever the machine is doing now.
    state.table_on = false;
    state.table_rpm = state.table_told = 0;
    state.lock_mdeg = -1;
    if (!scan_to(channel, target_line, static_cast<size_t>(-1))) {
        state.scan_target = target_line;       // tick() goes on with it
        return true;
    }
    return state.state == State::Ready;
}

bool Runtime::scanning(size_t channel) const noexcept {
    return channel < programs::MAX_CHANNELS && channels_[channel].scan_target != 0;
}

// Every axis a program on this channel can move: the channel's own, and any
// the loaded machine model maps a letter to.
uint64_t Runtime::program_axes(size_t channel) const noexcept {
    uint64_t mask = 0;
    const auto& ch = motion::g_motion.channel(channel);
    for (uint8_t i = 0; i < ch.axis_count; ++i) mask |= 1ull << ch.axis_indices[i];
    if (channel < programs::MAX_CHANNELS) {
        for (const int8_t ax : axis_map_[channel]) if (ax >= 0) mask |= 1ull << ax;
    }
    return mask;
}

// Moves read ahead with high-speed contouring off (G05.1 Q0).
static constexpr uint16_t kPlainLookahead = 40;

bool Runtime::channel_settled(size_t channel) const noexcept {
    // Look-ahead-aware "ready to dispatch the next block": the path queue has
    // room for one more move.
    if (channel >= motion::g_motion.channel_count()) return true;
    const auto& ch = motion::g_motion.channel(channel);
    if (ch.state != motion::ChannelState::Running) return false;
    for (uint8_t i = 0; i < ch.axis_count; ++i) {
        if (motion::g_motion.axis(ch.axis_indices[i]).mode == motion::Mode::Homing) return false;
    }
    if (channel < programs::MAX_CHANNELS && !channels_[channel].contour_on &&
        motion::g_motion.path_waiting(channel) >= kPlainLookahead) return false;
    return motion::g_motion.path_room(program_axes(channel));
}

// Everything queued has been executed and every axis is at rest. A turning
// spindle is no reason to wait.
bool Runtime::channel_motion_complete(size_t channel) const noexcept {
    if (channel >= motion::g_motion.channel_count()) return true;
    if (motion::g_motion.channel(channel).state != motion::ChannelState::Running) return false;
    const uint64_t axes = program_axes(channel);
    if ((motion::g_motion.path_axes() & axes) != 0) return false;
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        if ((axes & (1ull << i)) == 0) continue;
        const auto& axis = motion::g_motion.axis(i);
        if (axis.mode == motion::Mode::Homing) return false;
        if (axis.mode == motion::Mode::CSV && !axis.jog_limited) continue;
        if (axis.traj_state != motion::TrajState::Idle &&
            axis.traj_state != motion::TrajState::Holding) {
            return false;
        }
        if (motion::g_motion.axis_chain_count(i) > 0) return false;
    }
    return true;
}

bool Runtime::has_axis(size_t channel, char word) const noexcept {
    uint8_t axis = 0;
    if (!resolve_axis_word(channel, word, axis)) return false;
    if (channel < programs::MAX_CHANNELS && axis_map_[channel][axis_letter_index(word)] >= 0) return true;
    // A channel whose X, Y and Z are named has the axes that are named, no others.
    const auto& topo = machine::topology::g_service;
    uint32_t named = 0;
    for (size_t i = 0; i < topo.binding_count(); ++i) {
        const auto* b = topo.binding(i);
        if (!b || !b->used || b->role != machine::topology::Role::Servo || b->channel != channel) continue;
        if (b->axis_name[0] == '\0' || b->axis_name[1] != '\0') continue;
        const size_t letter = axis_letter_index(to_upper_ascii(b->axis_name[0]));
        if (letter < 6) named |= 1u << letter;
    }
    return (named & 7u) != 7u || (named & (1u << axis_letter_index(word))) != 0;
}

bool Runtime::resolve_axis_word(size_t channel, char word, uint8_t& axis_out) const noexcept {
    if (channel >= motion::g_motion.channel_count()) return false;
    const char uw = to_upper_ascii(word);
    const size_t letter_idx = axis_letter_index(uw);
    if (letter_idx >= 6) return false;

    // 1. Explicit per-channel override (from loaded KinematicChain or test harness).
    if (channel < programs::MAX_CHANNELS && axis_map_[channel][letter_idx] >= 0) {
        axis_out = static_cast<uint8_t>(axis_map_[channel][letter_idx]);
        return true;
    }

    // 2. Topology servo binding matching (channel, axis_name == word).
    const auto& topo = machine::topology::g_service;
    uint64_t topo_claimed_mask = 0;
    for (size_t i = 0; i < topo.binding_count(); ++i) {
        const auto* b = topo.binding(i);
        if (!b || !b->used || b->role != machine::topology::Role::Servo) continue;
        if (b->channel != channel || b->axis_index >= motion::MAX_AXES) continue;
        topo_claimed_mask |= (1ull << b->axis_index);
        if (b->axis_name[0] != '\0' && b->axis_name[1] == '\0' &&
            to_upper_ascii(b->axis_name[0]) == uw) {
            axis_out = b->axis_index;
            return true;
        }
    }

    // 3. Fallback: positional order in the channel's axis list, skipping any
    //    axis already claimed by a different topology-named letter on this channel.
    const auto& ch = motion::g_motion.channel(channel);
    static constexpr char kChannel0Order[] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
    static constexpr char kChannel1Order[] = {'X', 'Z', 'C', 'B', 'Y', 'A'};
    const char* order = channel == 0 ? kChannel0Order : kChannel1Order;
    for (uint8_t i = 0; i < ch.axis_count && i < 6; ++i) {
        if (order[i] == uw) {
            const uint8_t candidate = ch.axis_indices[i];
            if ((topo_claimed_mask & (1ull << candidate)) == 0) {
                axis_out = candidate;
                return true;
            }
            // Pick first unclaimed axis on this channel so e.g. ch1 'X' never
            // aliases topology-bound ch1 'C' (axis 16).
            for (uint8_t k = 0; k < ch.axis_count; ++k) {
                const uint8_t alt = ch.axis_indices[k];
                if ((topo_claimed_mask & (1ull << alt)) == 0) {
                    axis_out = alt;
                    return true;
                }
            }
        }
    }
    return false;
}

int Runtime::spindle_axis_for_channel(size_t channel) const noexcept {
    if (channel >= motion::g_motion.channel_count()) return -1;
    const auto& ch = motion::g_motion.channel(channel);
    if (channel == 1 && ch.axis_count > 2) return static_cast<int>(ch.axis_indices[2]);
    if (channel == 0 && ch.axis_count > 3) return static_cast<int>(ch.axis_indices[3]);
    return ch.axis_count > 0 ? static_cast<int>(ch.axis_indices[ch.axis_count - 1]) : -1;
}

static int32_t units_to_counts_for_axis(const Runtime::ChannelState& state,
                                        uint8_t axis_idx,
                                        double value,
                                        bool is_rotary = false) {
    // Per RS-274, G20 (inch mode) scales linear axes by 25.4 mm/in; rotary
    // axes (A/B/C) are always in degrees regardless of G20/G21.
    double scale = motion::g_motion.counts_per_unit(axis_idx);
    if (!is_rotary && state.inch_mode) scale *= 25.4;
    return round_to_i32(value * scale);
}

// Programmed feed in counts per second. The override is not in it: that acts
// on the moves in the queue, at the moment it is turned.
// G95: counts per turn of the spindle, and a move's `seconds` are turns.
static double feed_cps(const Runtime::ChannelState& state) noexcept {
    const double scale = motion::COUNTS_PER_UNIT * (state.inch_mode && !state.feed_default ? 25.4 : 1.0);
    return state.feed_rate * scale / (state.per_rev ? 1.0 : 60.0);
}

// Combined-axis Euclidean distance in counts for the participating axes.
static double combined_path_counts(const int32_t start[motion::MAX_AXES],
                                   const int32_t targets[motion::MAX_AXES],
                                   uint64_t axis_mask) noexcept {
    double sum_sq = 0.0;
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        if ((axis_mask & (1ull << i)) == 0) continue;
        const double d = static_cast<double>(targets[i]) - start[i];
        sum_sq += d * d;
    }
    return sqrt_d(sum_sq);
}

static double distance3(const int32_t a[3], const int32_t b[3]) noexcept {
    double sum_sq = 0.0;
    for (size_t i = 0; i < 3; ++i) {
        const double d = static_cast<double>(b[i]) - a[i];
        sum_sq += d * d;
    }
    return sqrt_d(sum_sq);
}

// A program must not leave the travel. Cutting the move short would leave a
// wrong part and nobody told, so it is an alarm.
static bool within_travel(Runtime::ChannelState& state, size_t channel, uint64_t mask,
                          const int32_t targets[motion::MAX_AXES]) noexcept {
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
        if ((mask & (1ull << ax)) == 0 || targets[ax] == state.targets[ax]) continue;
        const auto& a = motion::g_motion.axis(ax);
        if (!a.sw_limits_active ||
            (targets[ax] >= a.sw_limit_neg_counts && targets[ax] <= a.sw_limit_pos_counts)) continue;
        char name[8];
        kernel::util::k_snprintf(name, sizeof(name), "axis %u", static_cast<unsigned>(ax));
        static constexpr char kLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
        for (const char letter : kLetters) {
            uint8_t idx = 0;
            if (!g_runtime.resolve_axis_word(channel, letter, idx) || idx != ax) continue;
            name[0] = letter; name[1] = '\0';
            break;
        }
        char why[48];
        kernel::util::k_snprintf(why, sizeof(why), "soft limit: %s goes past its %s end", name,
                                 targets[ax] > a.sw_limit_pos_counts ? "+" : "-");
        set_fault(state, why);
        return false;
    }
    return true;
}

// Every move of a program goes to the path through here.
static bool queue_move(Runtime::ChannelState& state, size_t channel, uint64_t mask,
                       const int32_t targets[motion::MAX_AXES], bool rapid, double seconds) noexcept {
    if (!within_travel(state, channel, mask, targets)) return false;
    motion::MoveInfo info{};
    if (!rapid && state.per_rev) {
        const bool hob_feed = state.gear.hob && state.gear.cutting;
        const int by = state.table_on && !hob_feed ? table_axis() : spindle_axis();
        if (by < 0 || (state.table_on ? !state.css && state.table_rpm == 0 : !state.spindle_on || state.spindle == 0)) {
            set_fault(state, "G95: the spindle does not turn");
            return false;
        }
        info.rev_axis = static_cast<uint8_t>(by);
    }
    if (!rapid && state.table_on && turning_tool(state)) {
        int32_t at = -1;
        if (!motion::g_motion.oriented(static_cast<size_t>(spindle_axis()), &at)) {
            set_fault(state, "the turning tool is not locked (M19)");
            return false;
        }
        if (at != state.lock_mdeg) {
            set_fault(state, "the turning tool is locked elsewhere (M19)");
            return false;
        }
        if (machine::spindlelock::g_service.present() && !machine::spindlelock::g_service.locked()) {
            set_fault(state, "the spindle lock is open (M19)");
            return false;
        }
    }
    info.seconds = seconds;
    info.rate    = !state.override_active ? motion::MoveRate::Fixed
                 : rapid ? motion::MoveRate::Rapid : motion::MoveRate::Feed;
    info.contour = state.contour;
    info.line    = static_cast<uint32_t>(state.line);
    uint16_t block_id = 0;
    if (!motion::g_motion.sync_move(mask, targets, 0, um(10), 3, 20000, false, 0, &block_id,
                                    state.run_epoch, &info)) {
        set_fault(state, "move refused");
        return false;
    }
    if (block_id != 0) state.last_dispatched_block_id = block_id;
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
        if ((mask & (1ull << ax)) != 0) state.targets[ax] = targets[ax];
    }
    return true;
}

static int axis_offset_slot(char word) {
    switch (word) {
        case 'X': return 0;
        case 'Y': return 1;
        case 'Z': return 2;
        case 'A': return 3;
        case 'B': return 4;
        case 'C': return 5;
        default: return -1;
    }
}

// Codes that ask for what miniOS does anyway: arc centres from the start point (G91.1), and the end of something it
// does not have, so that is never on (G13.1, G15, G50, G50.1, G67, G69).
static bool g_word_is_normal(int tenths) noexcept {
    for (const int t : {131, 150, 500, 501, 670, 690, 911}) if (t == tenths) return true;
    return false;
}

// Decimals with a meaning of their own; any other one is not supported.
static bool g_word_known(int code, int frac) noexcept {
    if (frac != 0) return (code == 43 && frac == 4) || (code == 49 && frac == 1) || (code == 92 && frac == 1);
    if (code >= 0 && code <= 5) return true;
    if ((code >= 17 && code <= 21) || (code >= 53 && code <= 59) || (code >= 80 && code <= 83)) return true;
    for (const int c : {28, 40, 43, 49, 61, 64, 90, 91, 92, 94, 95, 96, 97, 98, 99}) if (c == code) return true;
    return false;
}

// `frac` is the decimal of the G-code: 4 in G43.4.
static void parse_g_word(int code, int frac, ParsedLine& parsed) {
    if (code == 5) {
        parsed.contour_code = frac == 0 ? 50 : frac == 1 ? 51 : -1;
    } else if (code == 0) {
        parsed.set_motion_mode = true;
        parsed.motion_mode = MotionMode::Rapid;
    } else if (code == 1) {
        parsed.set_motion_mode = true;
        parsed.motion_mode = MotionMode::Linear;
    } else if (code == 2) {
        parsed.set_motion_mode = true;
        parsed.motion_mode = MotionMode::ArcCW;
    } else if (code == 3) {
        parsed.set_motion_mode = true;
        parsed.motion_mode = MotionMode::ArcCCW;
    } else if (code == 4) {
        parsed.dwell = true;
    } else if (code == 17) {
        parsed.set_plane = true;
        parsed.plane = Plane::XY;
    } else if (code == 18) {
        parsed.set_plane = true;
        parsed.plane = Plane::XZ;
    } else if (code == 19) {
        parsed.set_plane = true;
        parsed.plane = Plane::YZ;
    } else if (code == 20) {
        parsed.set_inch_mode = true;
        parsed.inch_mode = true;
    } else if (code == 21) {
        parsed.set_inch_mode = true;
        parsed.inch_mode = false;
    } else if (code == 28) {
        parsed.home = true;
    } else if (code == 40) {
        parsed.set_cutter_comp = 0;
    } else if (code == 43) {
        // G43   — classic tool-length compensation enable.
        // G43.4 — 5-axis TCP enable (per Fanuc/ISO, also activates tool
        //         length offset H so G43.4 H1 works in one block).
        parsed.tool_length_enable = true;
        if (frac == 4) parsed.tcp_enable = true;
    } else if (code == 49) {
        // G49 cancels tool-length comp AND TCP; G49.1 cancels TCP only.
        parsed.tcp_cancel = true;
        if (frac != 1) parsed.tool_length_cancel = true;
    } else if (code == 53) {
        parsed.machine_coordinates = true;
    } else if (code >= 54 && code <= 59) {
        parsed.select_work = code - 54;
    } else if (code == 61) {
        parsed.set_exact_stop = true;
        parsed.exact_stop = true;
    } else if (code == 64) {
        parsed.set_exact_stop = true;
        parsed.exact_stop = false;
    } else if (code == 80) {
        parsed.set_canned_cycle = 0;
    } else if (code == 81 || code == 82 || code == 83) {
        parsed.set_canned_cycle = code;
    } else if (code == 90) {
        parsed.set_absolute = true;
        parsed.absolute = true;
    } else if (code == 91) {
        parsed.set_absolute = true;
        parsed.absolute = false;
    } else if (code == 92) {
        if (frac == 1) parsed.g92_cancel = true;
        else           parsed.g92_set = true;
    } else if (code == 94 || code == 95) {
        parsed.per_rev = code == 95;
    } else if (code == 96 || code == 97) {
        parsed.css = code == 96;
    } else if (code == 98) {
        parsed.set_retract_mode = true;
        parsed.retract_r_plane = false;
    } else if (code == 99) {
        parsed.set_retract_mode = true;
        parsed.retract_r_plane = true;
    }
}

// The text of a word for a message, without a long tail.
static int word_length(const char* s, size_t from, size_t to) noexcept {
    size_t n = from;
    while (n < to && !is_space(s[n])) ++n;
    if (n == from) n = to;
    return static_cast<int>(n - from < 12 ? n - from : 12);
}

// The words behind G65. They are numbers for the cycle: S is no speed here and T
// changes no tool.
static void parse_call(const char* s, size_t& i, ParsedLine& parsed) {
    auto& w = parsed.words;
    parsed.call = 0;
    while (s[i] != '\0' && s[i] != ';' && parsed.error[0] == '\0') {
        if (is_space(s[i])) { ++i; continue; }
        if (s[i] == '(') {
            while (s[i] != '\0' && s[i] != ')') ++i;
            if (s[i] == ')') ++i;
            continue;
        }
        const size_t word_at = i;
        const char word = to_upper_ascii(s[i++]);
        if (word < 'A' || word > 'Z' || word == 'G' || word == 'N' || word == 'O' || word == 'L') {
            while (s[i] && !is_space(s[i])) ++i;
            LINE_ERROR(parsed, "%.*s: not with G65", word_length(s, word_at, i), &s[word_at]);
            return;
        }
        const double v = parse_number(s, i, word, parsed);
        const size_t k = word >= 'I' && word <= 'K' ? static_cast<size_t>(word - 'I') : 3;
        if (w.is(word) && k == 3) { LINE_ERROR(parsed, "%c stands there twice", word); return; }
        w.has |= 1u << (word - 'A');
        w.v[word - 'A'] = static_cast<float>(v);
        if (k < 3) {
            if (w.times[k] >= machine::workprobe::Words::REPEAT) { LINE_ERROR(parsed, "too many %c", word); return; }
            w.ijk[k][w.times[k]++] = static_cast<float>(v);
        }
        if (word == 'P') parsed.call = v >= 1.0 && v < 100000.0 && v == static_cast<long>(v) ? static_cast<long>(v) : 0;
    }
    if (!machine::workprobe::Service::known(parsed.call)) LINE_ERROR(parsed, w.is('P') ? "G65 P%ld is not known here" : "G65 needs P", parsed.call);
}

static bool parse_line(const char* s, ParsedLine& parsed) {
    size_t i = 0;
    if (s[0] == '\xEF' && s[1] == '\xBB' && s[2] == '\xBF') i = 3;      // UTF-8 mark at the start of a file
    while (is_space(s[i])) ++i;
    if (s[i] == '\0' || s[i] == ';' || s[i] == '/' || s[i] == '%') return false;

    bool saw_any_word = false;
    bool in_comment = false;
    while (s[i] != '\0') {
        if (is_space(s[i])) { ++i; continue; }
        if (s[i] == ';') { in_comment = true; break; }
        // RS-274 inline parenthesized comment: skip to matching ')' and keep
        // parsing words that follow on the same block.
        if (s[i] == '(') {
            ++i;
            while (s[i] != '\0' && s[i] != ')') ++i;
            if (s[i] == ')') ++i;
            continue;
        }
        const size_t word_at = i;
        const char word = to_upper_ascii(s[i++]);
        if (word == 'N' || word == 'O') {
            (void)parse_number(s, i, word, parsed);
        } else if (word == 'G') {
            const bool first = !saw_any_word;
            saw_any_word = true;
            const double gv = parse_number(s, i, word, parsed);
            if (gv == 65.0) {
                if (!first) { LINE_ERROR(parsed, "G65 must be the first word"); return true; }
                parse_call(s, i, parsed);
                if (s[i] == ';') in_comment = true;
                break;
            }
            const double in_range = gv >= 0.0 && gv < 1000.0 ? gv * 10.0 : 0.5;
            const int tenths = static_cast<int>(in_range + 0.5);
            const bool whole = absf(static_cast<float>(in_range - tenths)) < 1e-3f;
            if (whole && g_word_is_normal(tenths)) {
                if (tenths == 500 || tenths == 501) parsed.scaling_off = true;
            } else if (whole && (g_word_known(tenths / 10, tenths % 10) || tenths / 10 == 5)) {
                parse_g_word(tenths / 10, tenths % 10, parsed);
            } else {
                LINE_ERROR(parsed, "G%.*s is not supported", word_length(s, word_at + 1, i), &s[word_at + 1]);
            }
            ++parsed.g_code_count;
        } else if (word == 'M') {
            saw_any_word = true;
            const double mv = parse_number(s, i, word, parsed);
            const long mc = mv >= 0.0 && mv < 100000.0 ? static_cast<long>(mv) : -1;
            if (static_cast<double>(mc) != mv) {
                LINE_ERROR(parsed, "M%.*s is not supported", word_length(s, word_at + 1, i), &s[word_at + 1]);
            } else if (parsed.m_code_count < ParsedLine::MAX_MCODES_PER_LINE) {
                parsed.m_codes[parsed.m_code_count++] = mc;
            } else {
                LINE_ERROR(parsed, "more than %u M-codes on one line", static_cast<unsigned>(ParsedLine::MAX_MCODES_PER_LINE));
            }
        } else if (word == 'F') {
            saw_any_word = true;
            const double fv = parse_number(s, i, word, parsed);
            parsed.feed_rate = fv > 0.0 && fv < 1e9 ? fv : 0.0;
            parsed.feed = static_cast<uint32_t>(parsed.feed_rate + 0.5);
            parsed.set_feed = true;
        } else if (word == 'S') {
            saw_any_word = true;
            parsed.s_word = parse_number(s, i, word, parsed);
            parsed.spindle = round_to_i32(parsed.s_word);
            parsed.set_spindle = true;
        } else if (word == 'P') {
            saw_any_word = true;
            parsed.p_float = parse_number(s, i, word, parsed);
            parsed.p_word = static_cast<long>(parsed.p_float);
            parsed.has_p = true;
        } else if (word == 'Q') {
            saw_any_word = true;
            parsed.q_float = parse_number(s, i, word, parsed);
            parsed.q_word = static_cast<long>(parsed.q_float);
            parsed.has_q = true;
        } else if (word == 'T') {
            saw_any_word = true;
            parsed.tool_word = static_cast<long>(parse_number(s, i, word, parsed));
        } else if (word == 'H') {
            saw_any_word = true;
            parsed.h_word = static_cast<long>(parse_number(s, i, word, parsed));
        } else if (word == 'D') {
            saw_any_word = true;
            parsed.d_word = static_cast<long>(parse_number(s, i, word, parsed));
        } else if (word == 'I') {
            saw_any_word = true;
            parsed.i_word = parse_number(s, i, word, parsed);
            parsed.has_i = true;
        } else if (word == 'J') {
            saw_any_word = true;
            parsed.j_word = parse_number(s, i, word, parsed);
            parsed.has_j = true;
        } else if (word == 'K') {
            saw_any_word = true;
            parsed.k_word = parse_number(s, i, word, parsed);
            parsed.has_k = true;
        } else if (word == 'R') {
            saw_any_word = true;
            parsed.r_word = parse_number(s, i, word, parsed);
            parsed.has_r = true;
        } else {
            const size_t axis = axis_letter_index(word);
            if (axis < 6) {
                saw_any_word = true;
                parsed.axis_words[axis] = true;
                parsed.axis_values[axis] = parse_number(s, i, word, parsed);
            } else {
                while (s[i] && !is_space(s[i]) && s[i] != ';' && s[i] != '(') ++i;
                if (word > ' ' && word < 127) {
                    LINE_ERROR(parsed, "%.*s is not supported", word_length(s, word_at, i), &s[word_at]);
                } else {
                    LINE_ERROR(parsed, "unknown character");
                }
            }
        }
    }
    if (!in_comment && i + 1 >= kLineSize) LINE_ERROR(parsed, "the line is longer than %u characters", static_cast<unsigned>(kLineSize - 2));
    bool axis = false;
    for (const bool w : parsed.axis_words) axis = axis || w;
    if (parsed.scaling_off && axis) LINE_ERROR(parsed, "G50 with axis words is not supported");
    if (parsed.scaling_off && parsed.set_spindle && (parsed.m_code_count != 0 || parsed.s_word < 1.0)) LINE_ERROR(parsed, "G50 S needs a line of its own");
    if (parsed.g92_set && !axis) LINE_ERROR(parsed, "G92 needs an axis word");
    return saw_any_word || parsed.error[0] != '\0';
}

// A word that names something this machine does not have.
static void check_line(const Runtime& runtime, size_t channel, ParsedLine& parsed) noexcept {
    static constexpr char kLetters[] = "XYZABC";
    bool named = false;
    for (const bool w : parsed.axis_words) named = named || w;
    for (size_t i = 0; i < 6; ++i) {
        // Machine zero may be in the middle of the table: G28 only goes where the
        // topology says it is safe.
        uint8_t axis = 0;
        if (parsed.home && (parsed.axis_words[i] || !named) && runtime.has_axis(channel, kLetters[i]) &&
            runtime.resolve_axis_word(channel, kLetters[i], axis) && !motion::g_motion.axis(axis).has_reference) {
            LINE_ERROR(parsed, "G28: %c has no reference point (home=)", kLetters[i]);
        }
        if (parsed.axis_words[i] && !parsed.dwell && !runtime.has_axis(channel, kLetters[i])) {
            LINE_ERROR(parsed, "this machine has no %c axis", kLetters[i]);
        }
    }
    constexpr long kTools = static_cast<long>(offsets::TOOL_OFFSET_COUNT);
    if (parsed.tool_word > kTools) LINE_ERROR(parsed, "T%ld is not in the tool table", parsed.tool_word);
    if (parsed.h_word > kTools) LINE_ERROR(parsed, "H%ld is not in the tool table", parsed.h_word);
    if (parsed.d_word > kTools) LINE_ERROR(parsed, "D%ld is not in the tool table", parsed.d_word);
    for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) {
        const long mc = parsed.m_codes[mi];
        machine::mcodes::Def def{};
        if (machine::mcodes::built_in(mc)) {
            char name[16];
            if (mc >= 81 && mc <= 83) {
#if !defined(__wasm__)
                if (!machine::hobbing::setup.valid()) LINE_ERROR(parsed, "physical hob setup is not qualified");
#endif
                if (parsed.m_code_count != 1 || parsed.g_code_count || (named && mc != 82))
                    LINE_ERROR(parsed, "hob M-code needs its own block");
                for (size_t i = 0; i < 6; ++i) if (i != 2 && parsed.axis_words[i])
                    LINE_ERROR(parsed, "only Z on M82");
            }
            if (mc == 85 && (parsed.m_code_count != 1 || named || parsed.home))
                LINE_ERROR(parsed, "M85 needs a separate block");
            if (mc == 85 && parsed.p_word > 1)
                LINE_ERROR(parsed, "M85 supports only P0 or P1");
            if (mc >= 62 && mc <= 65 &&
                (parsed.p_word < 0 || !automation::signals::aux_dout_signal_name(static_cast<uint32_t>(parsed.p_word), name, sizeof(name)))) {
                LINE_ERROR(parsed, "M%ld needs P0 to P%u", mc, static_cast<unsigned>(automation::signals::MAX_AUX_DOUT - 1));
            }
        } else if (machine::mcodes::reserved(mc)) {
            LINE_ERROR(parsed, "M%ld is not supported", mc);
        } else if (!machine::mcodes::g_service.find(mc, def) && !macros::g_runtime.has_mcode(mc)) {
            LINE_ERROR(parsed, "M%ld is not defined on this machine", mc);
        }
    }
}

static int32_t work_offset_counts(const Runtime::ChannelState& state, char word, uint8_t axis_idx) {
    const int slot = axis_offset_slot(word);
    if (slot < 0) return 0;
    return round_to_i32(offsets::g_service.zero(state.active_work, static_cast<size_t>(slot)) * motion::g_motion.counts_per_unit(axis_idx));
}

static int32_t tool_length_counts(const Runtime::ChannelState& state, char word) {
    if (!state.tool_length_active) return 0;
    switch (word) {
        case 'X': return state.tool_length_x_counts;
        case 'Y': return state.tool_length_y_counts;
        case 'Z': return state.tool_length_counts;
        default:  return 0;
    }
}

// Single-axis rotations. Each operates in place on (x, y, z) given the
// pre-computed cos/sin of the angle. Convention:
//   R_A (about +X / roll  — A axis word):
//     y' =  y * ca - z * sa,  z' =  y * sa + z * ca
//   R_B (about +Y / pitch — B axis word):
//     x' =  x * cb + z * sb,  z' = -x * sb + z * cb
//   R_C (about +Z / yaw   — C axis word):
//     x' =  x * cc - y * sc,  y' =  x * sc + y * cc
static inline void rot_a(double& x, double& y, double& z, double ca, double sa) {
    (void)x;
    const double ny = y * ca - z * sa;
    const double nz = y * sa + z * ca;
    y = ny; z = nz;
}
static inline void rot_b(double& x, double& y, double& z, double cb, double sb) {
    (void)y;
    const double nx =  x * cb + z * sb;
    const double nz = -x * sb + z * cb;
    x = nx; z = nz;
}
static inline void rot_c(double& x, double& y, double& z, double cc, double sc) {
    (void)z;
    const double nx = x * cc - y * sc;
    const double ny = x * sc + y * cc;
    x = nx; y = ny;
}

// Apply the composed rotation R to (vx, vy, vz) and write to (ox, oy, oz).
// Convention: token "XY" composes R = R_X · R_Y, i.e. apply Y FIRST then
// X. So CB applies B first, then C — same as the previous behaviour.
static void rotate_axes(double vx, double vy, double vz,
                        double ca, double sa,
                        double cb, double sb,
                        double cc, double sc,
                        Runtime::TcpOrder order,
                        double& ox, double& oy, double& oz) {
    double x = vx, y = vy, z = vz;
    switch (order) {
        case Runtime::TcpOrder::CB: rot_b(x, y, z, cb, sb); rot_c(x, y, z, cc, sc); break;
        case Runtime::TcpOrder::BC: rot_c(x, y, z, cc, sc); rot_b(x, y, z, cb, sb); break;
        case Runtime::TcpOrder::CA: rot_a(x, y, z, ca, sa); rot_c(x, y, z, cc, sc); break;
        case Runtime::TcpOrder::AC: rot_c(x, y, z, cc, sc); rot_a(x, y, z, ca, sa); break;
        case Runtime::TcpOrder::BA: rot_a(x, y, z, ca, sa); rot_b(x, y, z, cb, sb); break;
        case Runtime::TcpOrder::AB: rot_b(x, y, z, cb, sb); rot_a(x, y, z, ca, sa); break;
    }
    ox = x; oy = y; oz = z;
}

// Pure 5-axis TCP computation.
// Given a desired tool-tip position `tip_counts` (machine/work-frame counts,
// WITHOUT G43 tool length added), tool-length vector `tool_vec_counts`
// (pointing from tool tip to spindle reference along +Z for a straight tool),
// and rotary angles (A/B/C in counts at DEFAULT_COUNTS_PER_UNIT per degree):
//   - If a KinematicChain is attached (`set_tcp_chain`), solves the exact 3x3
//     linear Jacobian via `render::kinematic::solve_tcp_linear`.
//   - Head mode (rotaries carry the tool):
//       P_spindle = P_tip + R(A,B,C) * L_vec
//     At A=B=C=0, R=I so P_spindle = P_tip + (lx, ly, lz), matching 3-axis G43.
//   - Tail mode (rotaries carry the workpiece around `tcp_pivot`):
//       P_spindle = pivot + R(A,B,C) * (P_tip - pivot) + L_vec
//     Tool length is on the fixed spindle, NOT rotated with the table.
void Runtime::compute_tcp_target(const int32_t tip_counts[3],
                                 const int32_t tool_vec_counts[3],
                                 int32_t a_counts, int32_t b_counts, int32_t c_counts,
                                 int32_t out_spindle_counts[3]) const noexcept {
    const float cpu = motion::DEFAULT_COUNTS_PER_UNIT;
    if (tcp_chain_ && tcp_chain_->axis_count > 0) {
        render::kinematic::KinematicChain work_chain = *tcp_chain_;
        const render::kinematic::ToolFrames frames = render::kinematic::find_tool_frames(work_chain);
        for (size_t i = 0; i < work_chain.axis_count; ++i) {
            auto& ax = work_chain.axes[i];
            if (ax.type == render::kinematic::AxisType::Rotary) {
                if (ax.name[0] == 'A' && ax.name[1] == '\0') ax.position = static_cast<float>(a_counts) / cpu;
                else if (ax.name[0] == 'B' && ax.name[1] == '\0') ax.position = static_cast<float>(b_counts) / cpu;
                else if (ax.name[0] == 'C' && ax.name[1] == '\0') ax.position = static_cast<float>(c_counts) / cpu;
            }
        }
        const render::gles1::Vec3f target_tip_mm{
            static_cast<float>(tip_counts[0]) / cpu,
            static_cast<float>(tip_counts[1]) / cpu,
            static_cast<float>(tip_counts[2]) / cpu,
        };
        // Tool link +Z points into the spindle; straight tool of length L has tip at (0,0,-L).
        const render::gles1::Vec3f tool_tip_local_mm{
            -static_cast<float>(tool_vec_counts[0]) / cpu,
            -static_cast<float>(tool_vec_counts[1]) / cpu,
            -static_cast<float>(tool_vec_counts[2]) / cpu,
        };
        if (render::kinematic::solve_tcp_linear(work_chain, frames, target_tip_mm, tool_tip_local_mm, false)) {
            out_spindle_counts[0] = tip_counts[0];
            out_spindle_counts[1] = tip_counts[1];
            out_spindle_counts[2] = tip_counts[2];
            for (size_t i = 0; i < work_chain.axis_count; ++i) {
                const auto& ax = work_chain.axes[i];
                if (ax.type != render::kinematic::AxisType::Linear) continue;
                if (ax.name[0] == 'X' && ax.name[1] == '\0') out_spindle_counts[0] = round_to_i32(ax.position * cpu);
                else if (ax.name[0] == 'Y' && ax.name[1] == '\0') out_spindle_counts[1] = round_to_i32(ax.position * cpu);
                else if (ax.name[0] == 'Z' && ax.name[1] == '\0') out_spindle_counts[2] = round_to_i32(ax.position * cpu);
            }
            return;
        }
    }

    constexpr double kRad = kPiD / 180.0 / motion::COUNTS_PER_UNIT;
    double ca = 1.0, sa = 0.0, cb = 1.0, sb = 0.0, cc = 1.0, sc = 0.0;
    sincos_d(a_counts * kRad, sa, ca);
    sincos_d(b_counts * kRad, sb, cb);
    sincos_d(c_counts * kRad, sc, cc);

    if (tcp_mode_ == TcpMode::Head) {
        const double lx = static_cast<double>(tool_vec_counts[0]);
        const double ly = static_cast<double>(tool_vec_counts[1]);
        const double lz = static_cast<double>(tool_vec_counts[2]);
        double xw = 0.0, yw = 0.0, zw = 0.0;
        rotate_axes(lx, ly, lz, ca, sa, cb, sb, cc, sc, tcp_order_, xw, yw, zw);
        out_spindle_counts[0] = tip_counts[0] + round_to_i32(xw);
        out_spindle_counts[1] = tip_counts[1] + round_to_i32(yw);
        out_spindle_counts[2] = tip_counts[2] + round_to_i32(zw);
        return;
    }

    // Tail mode: rotate workpiece-frame tip around pivot, then add fixed spindle G43 length.
    const double dx = static_cast<double>(tip_counts[0] - tcp_pivot_x_);
    const double dy = static_cast<double>(tip_counts[1] - tcp_pivot_y_);
    const double dz = static_cast<double>(tip_counts[2] - tcp_pivot_z_);
    double rx = 0.0, ry = 0.0, rz = 0.0;
    rotate_axes(dx, dy, dz, ca, sa, cb, sb, cc, sc, tcp_order_, rx, ry, rz);
    out_spindle_counts[0] = tcp_pivot_x_ + round_to_i32(rx) + tool_vec_counts[0];
    out_spindle_counts[1] = tcp_pivot_y_ + round_to_i32(ry) + tool_vec_counts[1];
    out_spindle_counts[2] = tcp_pivot_z_ + round_to_i32(rz) + tool_vec_counts[2];
}

// The other way round. For given rotary angles compute_tcp_target() turns the tip
// and shifts it, so three unit steps give the turn; undo it, then once more to
// take out the rounding.
void Runtime::refresh_tip(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS) return;
    auto& st = channels_[channel];
    static constexpr char kLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
    int32_t at[6]{};
    for (size_t i = 0; i < 6; ++i) {
        uint8_t ax = 0;
        if (resolve_axis_word(channel, kLetters[i], ax)) at[i] = st.targets[ax];
    }
    const int32_t tool[3] = {st.tool_length_active ? st.tool_length_x_counts : 0,
                             st.tool_length_active ? st.tool_length_y_counts : 0,
                             st.tool_length_active ? st.tool_length_counts : 0};
    if (!st.tcp_active) {
        for (size_t i = 0; i < 3; ++i) st.tool_tip_pos[i] = at[i] - tool[i];
        return;
    }
    constexpr int32_t kStep = um(100'000);
    int32_t zero[3]{};
    int32_t origin[3]{};
    compute_tcp_target(zero, tool, at[3], at[4], at[5], origin);
    double turn[3][3]{};
    for (size_t k = 0; k < 3; ++k) {
        int32_t unit[3]{};
        int32_t image[3]{};
        unit[k] = kStep;
        compute_tcp_target(unit, tool, at[3], at[4], at[5], image);
        for (size_t i = 0; i < 3; ++i) turn[i][k] = static_cast<double>(image[i] - origin[i]) / kStep;
    }
    int32_t tip[3]{};
    for (int round = 0; round < 3; ++round) {
        int32_t image[3]{};
        compute_tcp_target(tip, tool, at[3], at[4], at[5], image);
        for (size_t k = 0; k < 3; ++k) {
            double d = 0.0;
            for (size_t i = 0; i < 3; ++i) d += turn[i][k] * (static_cast<double>(at[i]) - image[i]);
            tip[k] += round_to_i32(d);
        }
    }
    for (size_t i = 0; i < 3; ++i) st.tool_tip_pos[i] = tip[i];
}

static bool resolve_targets(Runtime::ChannelState& state,
                            Runtime& runtime,
                            size_t channel,
                            const ParsedLine& parsed,
                            int32_t targets[motion::MAX_AXES],
                            uint64_t& axis_mask,
                            int32_t out_tip_targets[3]) {
    axis_mask = 0;
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) targets[ax] = state.targets[ax];
    int32_t tip[3] = {state.tool_tip_pos[0], state.tool_tip_pos[1], state.tool_tip_pos[2]};

    static constexpr char kAxisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
    bool saw_axis = false;

    if (state.tcp_active && !parsed.machine_coordinates) {
        // TCP active: maintain tool-tip coordinates cleanly for BOTH G90 and G91
        // and for rotary-only / partial-axis moves, then solve spindle-ref XYZ.
        uint8_t x_idx = 0, y_idx = 0, z_idx = 0, a_idx = 0, b_idx = 0, c_idx = 0;
        const bool has_x = runtime.resolve_axis_word(channel, 'X', x_idx);
        const bool has_y = runtime.resolve_axis_word(channel, 'Y', y_idx);
        const bool has_z = runtime.resolve_axis_word(channel, 'Z', z_idx);
        const bool has_a = runtime.resolve_axis_word(channel, 'A', a_idx);
        const bool has_b = runtime.resolve_axis_word(channel, 'B', b_idx);
        const bool has_c = runtime.resolve_axis_word(channel, 'C', c_idx);

        for (size_t i = 0; i < 6; ++i) {
            if (!parsed.axis_words[i]) continue;
            uint8_t axis_idx = 0;
            if (!runtime.resolve_axis_word(channel, kAxisLetters[i], axis_idx)) continue;
            const bool rot = is_rotary_letter(kAxisLetters[i]);
            const int32_t delta = units_to_counts_for_axis(state, axis_idx, parsed.axis_values[i], rot);
            if (i < 3) {
                if (state.absolute) {
                    tip[i] = delta + work_offset_counts(state, kAxisLetters[i], axis_idx) + state.g92_offset[i];
                } else {
                    tip[i] = state.tool_tip_pos[i] + delta;
                }
            } else {
                if (state.absolute) {
                    targets[axis_idx] = delta + work_offset_counts(state, kAxisLetters[i], axis_idx) + state.g92_offset[i];
                } else {
                    targets[axis_idx] = state.targets[axis_idx] + delta;
                }
            }
            axis_mask |= (1ull << axis_idx);
            saw_axis = true;
        }

        if (saw_axis && has_x && has_y && has_z) {
            const int32_t tool_vec[3] = {
                state.tool_length_active ? state.tool_length_x_counts : 0,
                state.tool_length_active ? state.tool_length_y_counts : 0,
                state.tool_length_active ? state.tool_length_counts   : 0,
            };
            const int32_t a_cnt = has_a ? targets[a_idx] : 0;
            const int32_t b_cnt = has_b ? targets[b_idx] : 0;
            const int32_t c_cnt = has_c ? targets[c_idx] : 0;
            int32_t spindle_xyz[3]{};
            runtime.compute_tcp_target(tip, tool_vec, a_cnt, b_cnt, c_cnt, spindle_xyz);
            targets[x_idx] = spindle_xyz[0];
            targets[y_idx] = spindle_xyz[1];
            targets[z_idx] = spindle_xyz[2];
            // Rotary-only or partial-axis moves under TCP must also command any
            // linear axis whose required spindle-ref position changed!
            if (targets[x_idx] != state.targets[x_idx]) axis_mask |= (1ull << x_idx);
            if (targets[y_idx] != state.targets[y_idx]) axis_mask |= (1ull << y_idx);
            if (targets[z_idx] != state.targets[z_idx]) axis_mask |= (1ull << z_idx);
        }
        if (out_tip_targets) {
            out_tip_targets[0] = tip[0];
            out_tip_targets[1] = tip[1];
            out_tip_targets[2] = tip[2];
        }
        return saw_axis;
    }

    // Standard 3-axis / G53 path (TCP inactive or machine coordinates).
    for (size_t i = 0; i < 6; ++i) {
        if (!parsed.axis_words[i]) continue;
        uint8_t axis_idx = 0;
        if (!runtime.resolve_axis_word(channel, kAxisLetters[i], axis_idx)) continue;
        const bool rot = is_rotary_letter(kAxisLetters[i]);
        const int32_t delta = units_to_counts_for_axis(state, axis_idx, parsed.axis_values[i], rot);
        if (state.absolute) {
            int32_t target = delta;
            if (!parsed.machine_coordinates) {
                target += work_offset_counts(state, kAxisLetters[i], axis_idx);
                target += state.g92_offset[i];
                target += tool_length_counts(state, kAxisLetters[i]);
            }
            targets[axis_idx] = target;
        } else {
            targets[axis_idx] = state.targets[axis_idx] + delta;
        }
        axis_mask |= (1ull << axis_idx);
        saw_axis = true;
    }
    if (out_tip_targets) {
        uint8_t x_idx = 0, y_idx = 0, z_idx = 0;
        const int32_t lx = (state.tool_length_active && !parsed.machine_coordinates) ? state.tool_length_x_counts : 0;
        const int32_t ly = (state.tool_length_active && !parsed.machine_coordinates) ? state.tool_length_y_counts : 0;
        const int32_t lz = (state.tool_length_active && !parsed.machine_coordinates) ? state.tool_length_counts   : 0;
        out_tip_targets[0] = runtime.resolve_axis_word(channel, 'X', x_idx) ? (targets[x_idx] - lx) : tip[0];
        out_tip_targets[1] = runtime.resolve_axis_word(channel, 'Y', y_idx) ? (targets[y_idx] - ly) : tip[1];
        out_tip_targets[2] = runtime.resolve_axis_word(channel, 'Z', z_idx) ? (targets[z_idx] - lz) : tip[2];
    }
    return saw_axis;
}

// Is the tool or the table turned while G43.4 is on? What works in the machine's
// own planes is not possible then.
static bool tilted_tcp(const Runtime::ChannelState& state, const Runtime& runtime, size_t channel) noexcept {
    if (!state.tcp_active) return false;
    for (const char letter : {'A', 'B', 'C'}) {
        uint8_t ax = 0;
        if (runtime.resolve_axis_word(channel, letter, ax) && state.targets[ax] != 0) return true;
    }
    return false;
}

// Where every axis is after the share `t` (0..1) of a sweep.
static void sweep_point(const Runtime::ChannelState& state, const Runtime& runtime, double t,
                        int32_t targets[motion::MAX_AXES]) noexcept {
    const auto& sw = state.sweep;
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) targets[ax] = state.targets[ax];
    const auto between = [t](int32_t from, int32_t to) noexcept {
        return round_to_i32(from + (static_cast<double>(to) - from) * t);
    };
    int32_t p[3]{};
    for (size_t i = 0; i < 3; ++i) p[i] = between(sw.from[i], sw.to[i]);
    if (sw.arc && t < 1.0) {
        double s = 0.0, c = 1.0;
        sincos_d(sw.start_angle + sw.delta_angle * t, s, c);
        const double r = sw.radius + (sw.end_radius - sw.radius) * t;
        p[sw.u] = round_to_i32(sw.center_u + r * c);
        p[sw.v] = round_to_i32(sw.center_v + r * s);
    }
    int32_t turn[3]{};
    for (size_t i = 0; i < 3; ++i) {
        if (!sw.has_rot[i]) continue;
        turn[i] = between(sw.rot_from[i], sw.rot_to[i]);
        targets[sw.rot_axis[i]] = turn[i];
    }
    if (sw.tcp) {
        const int32_t tool[3] = {state.tool_length_active ? state.tool_length_x_counts : 0,
                                 state.tool_length_active ? state.tool_length_y_counts : 0,
                                 state.tool_length_active ? state.tool_length_counts : 0};
        const int32_t tip[3] = {p[0], p[1], p[2]};
        runtime.compute_tcp_target(tip, tool, turn[0], turn[1], turn[2], p);
    }
    for (size_t i = 0; i < 3; ++i) if (sw.has[i]) targets[sw.axis[i]] = p[i];
}

// How far a short move may be from the true curve, by contour level: 10 um at
// R1 (and with contouring off) down to 1 um at R10.
static double chord_tolerance(const Runtime::ChannelState& state) noexcept {
    static constexpr int32_t kTol[10] = {um(10), um(9), um(8), um(7), um(5), um(4), um(3), um(2), um(2), um(1)};
    return kTol[state.contour_on ? state.contour - 1u : 0u];
}

static constexpr double kMaxPieces = 8000.0;

// Fills in the axes of a sweep. `from` and `to` are the tool tip in G43.4 and the
// axes' own positions otherwise.
static void begin_sweep(Runtime::ChannelState& state, const Runtime& runtime, size_t channel,
                        const int32_t targets[motion::MAX_AXES], const int32_t tip[3], bool tcp) noexcept {
    auto& sw = state.sweep;
    sw = Runtime::ChannelState::SweepState{};
    sw.tcp = tcp;
    static constexpr char kLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
    for (size_t i = 0; i < 3; ++i) {
        sw.has[i] = runtime.resolve_axis_word(channel, kLetters[i], sw.axis[i]);
        if (sw.has[i]) {
            sw.from[i] = tcp ? state.tool_tip_pos[i] : state.targets[sw.axis[i]];
            sw.to[i]   = tcp ? tip[i] : targets[sw.axis[i]];
            sw.axis_mask |= 1ull << sw.axis[i];
        }
        sw.has_rot[i] = runtime.resolve_axis_word(channel, kLetters[3 + i], sw.rot_axis[i]);
        if (sw.has_rot[i]) {
            sw.rot_from[i] = state.targets[sw.rot_axis[i]];
            sw.rot_to[i]   = targets[sw.rot_axis[i]];
            if (sw.rot_from[i] != sw.rot_to[i]) sw.axis_mask |= 1ull << sw.rot_axis[i];
        }
    }
}

// In G43.4 the axes do not run straight while a rotary axis turns, only the tip
// does. Cut the line so short that nobody can tell.
static double tcp_pieces(const Runtime::ChannelState& state, const Runtime& runtime) noexcept {
    const auto& sw = state.sweep;
    double most = 0.0;
    for (size_t i = 0; i < 3; ++i) {
        const double d = static_cast<double>(sw.rot_to[i]) - sw.rot_from[i];
        if (sw.has_rot[i] && (d < 0.0 ? -d : d) > most) most = d < 0.0 ? -d : d;
    }
    if (most <= 0.0) return 1.0;
    double pieces = static_cast<double>(static_cast<int32_t>(most / um(1'000))) + 1.0;   // one degree at most
    if (pieces > kMaxPieces) pieces = kMaxPieces;
    // The middle of a piece is where it is furthest off.
    constexpr int kSamples = 12;
    double worst = 0.0;
    for (int n = 0; n < kSamples; ++n) {
        const double t0 = static_cast<double>(static_cast<int32_t>((pieces - 1.0) * n / (kSamples - 1))) / pieces;
        int32_t a[motion::MAX_AXES], b[motion::MAX_AXES], m[motion::MAX_AXES];
        sweep_point(state, runtime, t0, a);
        sweep_point(state, runtime, t0 + 0.5 / pieces, m);
        sweep_point(state, runtime, t0 + 1.0 / pieces, b);
        double sum = 0.0;
        for (size_t i = 0; i < 3; ++i) {
            if (!sw.has[i]) continue;
            const uint8_t ax = sw.axis[i];
            const double d = m[ax] - (static_cast<double>(a[ax]) + b[ax]) * 0.5;
            sum += d * d;
        }
        sum = sqrt_d(sum);
        if (sum > worst) worst = sum;
    }
    const double tol = chord_tolerance(state);
    if (worst > tol) pieces *= sqrt_d(worst / tol);
    return pieces;
}

// Checks the travel all along the sweep, so that a line that is not possible is
// not begun, and starts it.
static bool start_sweep(Runtime::ChannelState& state, const Runtime& runtime, size_t channel, double pieces) noexcept {
    auto& sw = state.sweep;
    if (pieces > kMaxPieces) pieces = kMaxPieces;
    sw.total_segments = static_cast<uint16_t>(static_cast<int32_t>(pieces - 1e-9) + 1);
    const uint16_t stride = static_cast<uint16_t>(sw.total_segments / 128u + 1u);
    for (uint32_t k = stride; ; k += stride) {
        const uint32_t at = k < sw.total_segments ? k : sw.total_segments;
        int32_t targets[motion::MAX_AXES];
        sweep_point(state, runtime, static_cast<double>(at) / sw.total_segments, targets);
        if (!within_travel(state, channel, sw.axis_mask, targets)) return false;
        if (at == sw.total_segments) break;
    }
    sw.active = true;
    return true;
}

static bool execute_axes(Runtime::ChannelState& state,
                         Runtime& runtime,
                         size_t channel,
                         const ParsedLine& parsed) {
    uint64_t axis_mask = 0;
    int32_t targets[motion::MAX_AXES]{};
    int32_t tip_targets[3]{};
    if (!resolve_targets(state, runtime, channel, parsed, targets, axis_mask,
                         tip_targets)) return false;

    // A valid G-code block that commands axes to their current position (e.g.
    // G0 X0 when already at X0) is a legal no-op, not a machine fault.
    bool any_delta = false;
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
        if ((axis_mask & (1ull << ax)) != 0 && targets[ax] != state.targets[ax]) {
            any_delta = true;
            break;
        }
    }
    const bool rapid = state.motion_mode == MotionMode::Rapid;
    const bool tcp = state.tcp_active && !parsed.machine_coordinates;
    if (any_delta) {
        double seconds = 0.0;
        if (!rapid) {
            if (state.feed_rate <= 0.0) {
                set_fault(state, "no feed rate (F)");
                return false;
            }
            // F is the speed of the tip; a move that only turns goes by its axes.
            double path = tcp ? distance3(state.tool_tip_pos, tip_targets) : 0.0;
            if (path <= 0.0) path = combined_path_counts(state.targets, targets, axis_mask);
            seconds = path / feed_cps(state);
        }
        if (tcp) {
            begin_sweep(state, runtime, channel, targets, tip_targets, true);
            state.sweep.seconds = seconds;
            const double pieces = tcp_pieces(state, runtime);
            if (pieces > 1.0) return start_sweep(state, runtime, channel, pieces);
        }
        if (!queue_move(state, channel, axis_mask, targets, rapid, seconds)) return false;
    }
    if (parsed.machine_coordinates) {
        runtime.refresh_tip(channel);
    } else {
        for (size_t i = 0; i < 3; ++i) state.tool_tip_pos[i] = tip_targets[i];
    }
    return true;
}

static bool plan_arc(Runtime::ChannelState& state,
                     Runtime& runtime,
                     size_t channel,
                     const ParsedLine& parsed) {
    int32_t targets[motion::MAX_AXES]{};
    int32_t tip[3]{};
    uint64_t axis_mask = 0;
    // Note: resolve_targets may return false for full-circle arcs like `G2 I10`
    // that omit X/Y words; targets[] is still initialized to state.targets[].
    if (!resolve_targets(state, runtime, channel, parsed, targets, axis_mask, tip)) {
        for (size_t i = 0; i < 3; ++i) tip[i] = state.tool_tip_pos[i];
    }

    // Right-handed plane axes (primary u, secondary v) so u x v = +normal:
    //   G17 (XY): u=X, v=Y, linear=Z (I, J)
    //   G18 (XZ): u=Z, v=X, linear=Y (K, I) — Z x X = +Y per ISO 6983 / RS-274
    //   G19 (YZ): u=Y, v=Z, linear=X (J, K)
    uint8_t u = 0, v = 1;
    double off_u = parsed.i_word, off_v = parsed.j_word;
    bool has_centre = parsed.has_i || parsed.has_j;
    if (state.plane == Plane::XZ) {
        u = 2; v = 0;
        off_u = parsed.k_word; off_v = parsed.i_word;
        has_centre = parsed.has_k || parsed.has_i;
    } else if (state.plane == Plane::YZ) {
        u = 1; v = 2;
        off_u = parsed.j_word; off_v = parsed.k_word;
        has_centre = parsed.has_j || parsed.has_k;
    }
    // In G43.4 the arc is one of the tool tip, in the frame of the work.
    begin_sweep(state, runtime, channel, targets, tip, state.tcp_active && !parsed.machine_coordinates);
    auto& sw = state.sweep;
    if (!sw.has[u] || !sw.has[v]) {
        set_fault(state, "arc plane axes unavailable");
        return false;
    }
    if (state.feed_rate <= 0.0) {
        set_fault(state, "no feed rate (F)");
        return false;
    }
    sw.arc = true;
    sw.u = u;
    sw.v = v;
    if (has_centre) {
        sw.center_u = static_cast<double>(sw.from[u]) + units_to_counts_for_axis(state, sw.axis[u], off_u);
        sw.center_v = static_cast<double>(sw.from[v]) + units_to_counts_for_axis(state, sw.axis[v], off_v);
    } else if (parsed.has_r) {
        if (!solve_arc_center_from_radius(sw.from[u], sw.from[v], sw.to[u], sw.to[v],
                                          units_to_counts_for_axis(state, sw.axis[u], parsed.r_word),
                                          state.motion_mode, sw.center_u, sw.center_v)) {
            set_fault(state, "invalid arc R radius");
            return false;
        }
    } else {
        set_fault(state, "arc missing I/J/K or R");
        return false;
    }
    const double su = sw.from[u] - sw.center_u, sv = sw.from[v] - sw.center_v;
    const double eu = sw.to[u] - sw.center_u,   ev = sw.to[v] - sw.center_v;
    sw.radius     = sqrt_d(su * su + sv * sv);
    sw.end_radius = sqrt_d(eu * eu + ev * ev);
    if (sw.radius <= 0.5) {
        set_fault(state, "zero arc radius");
        return false;
    }
    // Rounded I/J words leave the end a little off the circle, and the radius
    // is led over to it. More than that is a wrong program.
    const double off = sw.end_radius > sw.radius ? sw.end_radius - sw.radius : sw.radius - sw.end_radius;
    if (off > um(50) && off > sw.radius * 0.001) {
        set_fault(state, "arc radius mismatch");
        return false;
    }
    sw.start_angle = atan2_d(sv, su);
    sw.delta_angle = arc_delta_for_mode(sw.start_angle, atan2_d(ev, eu), state.motion_mode);
    const double sweep = sw.delta_angle < 0.0 ? -sw.delta_angle : sw.delta_angle;

    // A chord of angle a is r * a^2 / 8 off the arc. Small angles also keep the
    // axes from changing speed in steps, down to moves of 0.01 mm.
    double angle = sqrt_d(8.0 * chord_tolerance(state) / sw.radius);
    double fine = um(10) / sw.radius;
    if (fine < 0.02) fine = 0.02;
    if (angle > fine) angle = fine;
    double pieces = sweep / angle;
    if (pieces < 4.0) pieces = 4.0;
    if (sw.tcp) {
        const double need = tcp_pieces(state, runtime);
        if (need > pieces) pieces = need;
    }
    const uint8_t w = static_cast<uint8_t>(3 - u - v);
    const double round = sweep * (sw.radius + sw.end_radius) * 0.5;
    const double rise  = static_cast<double>(sw.to[w]) - sw.from[w];
    sw.seconds = sqrt_d(round * round + rise * rise) / feed_cps(state);
    return start_sweep(state, runtime, channel, pieces);
}

static bool advance_sweep(Runtime::ChannelState& state, Runtime& runtime, size_t channel) {
    auto& sw = state.sweep;
    if (!sw.active || sw.total_segments == 0) return false;
    ++sw.current_segment;
    int32_t targets[motion::MAX_AXES]{};
    sweep_point(state, runtime, static_cast<double>(sw.current_segment) / sw.total_segments, targets);
    if (combined_path_counts(state.targets, targets, sw.axis_mask) > 0.0 &&
        !queue_move(state, channel, sw.axis_mask, targets, state.motion_mode == MotionMode::Rapid,
                    sw.seconds / sw.total_segments)) return false;
    if (sw.current_segment >= sw.total_segments) {
        sw.active = false;
        if (sw.tcp) {
            for (size_t i = 0; i < 3; ++i) state.tool_tip_pos[i] = sw.to[i];
        } else {
            runtime.refresh_tip(channel);
        }
    }
    return true;
}

static bool plan_canned_cycle(Runtime::ChannelState& state,
                              Runtime& runtime,
                              size_t channel,
                              const ParsedLine& parsed) {
    uint8_t x_idx = 0, y_idx = 1, z_idx = 2;
    const bool has_x = runtime.resolve_axis_word(channel, 'X', x_idx);
    const bool has_y = runtime.resolve_axis_word(channel, 'Y', y_idx);
    if (tilted_tcp(state, runtime, channel)) {
        set_fault(state, "no drilling cycles in G43.4 with a tilt");
        return false;
    }
    if (!runtime.resolve_axis_word(channel, 'Z', z_idx)) {
        set_fault(state, "cycle missing Z axis");
        return false;
    }

    const int32_t z_off = parsed.machine_coordinates ? 0
        : (work_offset_counts(state, 'Z', z_idx) + state.g92_offset[2] + tool_length_counts(state, 'Z'));
    if (parsed.has_r) {
        const int32_t r_cnt = units_to_counts_for_axis(state, z_idx, parsed.r_word, false);
        state.cycle_r_counts = state.absolute ? (r_cnt + z_off) : (state.targets[z_idx] + r_cnt);
    }
    if (parsed.axis_words[2]) {
        const int32_t z_cnt = units_to_counts_for_axis(state, z_idx, parsed.axis_values[2], false);
        state.cycle_z_counts = state.absolute ? (z_cnt + z_off) : (state.targets[z_idx] + z_cnt);
    }
    if (parsed.has_q && parsed.q_float > 0.0) {
        state.cycle_q_counts = units_to_counts_for_axis(state, z_idx, parsed.q_float, false);
    }
    if (parsed.has_p && parsed.p_float >= 0.0) {
        state.cycle_p_ms = static_cast<uint64_t>(parsed.p_float + 0.5);
    }

    auto& cy = state.cycle;
    cy = Runtime::ChannelState::CycleState{};
    cy.active = true;
    cy.code = state.canned_cycle;
    cy.step = 0;
    cy.x_axis = x_idx;
    cy.y_axis = y_idx;
    cy.z_axis = z_idx;
    cy.has_x = has_x;
    cy.has_y = has_y;
    cy.initial_z = state.targets[z_idx];
    cy.r_plane_z = state.cycle_r_counts;
    cy.bottom_z = state.cycle_z_counts;
    cy.current_peck_z = cy.r_plane_z;
    cy.peck_q = state.cycle_q_counts;
    cy.dwell_ms = (cy.code == 82) ? state.cycle_p_ms : 0;
    cy.retract_to_r = state.retract_r_plane;

    cy.target_x = has_x ? state.targets[x_idx] : 0;
    cy.target_y = has_y ? state.targets[y_idx] : 0;
    if (has_x && parsed.axis_words[0]) {
        const int32_t dx = units_to_counts_for_axis(state, x_idx, parsed.axis_values[0], false);
        const int32_t x_off = parsed.machine_coordinates ? 0
            : (work_offset_counts(state, 'X', x_idx) + state.g92_offset[0] + tool_length_counts(state, 'X'));
        cy.target_x = state.absolute ? (dx + x_off) : (state.targets[x_idx] + dx);
    }
    if (has_y && parsed.axis_words[1]) {
        const int32_t dy = units_to_counts_for_axis(state, y_idx, parsed.axis_values[1], false);
        const int32_t y_off = parsed.machine_coordinates ? 0
            : (work_offset_counts(state, 'Y', y_idx) + state.g92_offset[1] + tool_length_counts(state, 'Y'));
        cy.target_y = state.absolute ? (dy + y_off) : (state.targets[y_idx] + dy);
    }
    // The whole hole has to be possible before any of it is drilled.
    int32_t targets[motion::MAX_AXES]{};
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) targets[ax] = state.targets[ax];
    if (has_x) targets[x_idx] = cy.target_x;
    if (has_y) targets[y_idx] = cy.target_y;
    const uint64_t mask = (has_x ? 1ull << x_idx : 0) | (has_y ? 1ull << y_idx : 0) | (1ull << z_idx);
    for (const int32_t z : {cy.r_plane_z, cy.bottom_z}) {
        targets[z_idx] = z;
        if (!within_travel(state, channel, mask, targets)) return false;
    }
    if (state.feed_rate <= 0.0) {
        set_fault(state, "no feed rate (F)");
        return false;
    }
    return true;
}

static bool advance_canned_cycle(Runtime::ChannelState& state, size_t channel, uint64_t now_us) {
    auto& cy = state.cycle;
    if (!cy.active) return false;

    auto dispatch_move = [&](uint64_t mask, const int32_t tgt[motion::MAX_AXES], bool feed_move) -> bool {
        bool delta = false;
        for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
            if ((mask & (1ull << ax)) != 0 && tgt[ax] != state.targets[ax]) { delta = true; break; }
        }
        if (!delta) return true;
        const double path = combined_path_counts(state.targets, tgt, mask);
        if (!queue_move(state, channel, mask, tgt, !feed_move, feed_move ? path / feed_cps(state) : 0.0)) return false;
        g_runtime.refresh_tip(channel);
        return true;
    };

    int32_t tgt[motion::MAX_AXES]{};
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) tgt[ax] = state.targets[ax];

    if (cy.step == 0) {
        // Step 0: Rapid XY to hole position.
        uint64_t mask = 0;
        if (cy.has_x) { tgt[cy.x_axis] = cy.target_x; mask |= (1ull << cy.x_axis); }
        if (cy.has_y) { tgt[cy.y_axis] = cy.target_y; mask |= (1ull << cy.y_axis); }
        cy.step = 1;
        return mask ? dispatch_move(mask, tgt, false) : true;
    }
    if (cy.step == 1) {
        // Step 1: Rapid Z to R plane.
        tgt[cy.z_axis] = cy.r_plane_z;
        cy.step = 2;
        return dispatch_move(1ull << cy.z_axis, tgt, false);
    }
    if (cy.step == 2) {
        // Step 2: Feed Z down (or next peck for G83).
        int32_t next_z = cy.bottom_z;
        if (cy.code == 83 && cy.peck_q > 0 && cy.current_peck_z > cy.bottom_z) {
            next_z = cy.current_peck_z - cy.peck_q;
            if (next_z < cy.bottom_z) next_z = cy.bottom_z;
            cy.current_peck_z = next_z;
            tgt[cy.z_axis] = next_z;
            cy.step = (next_z > cy.bottom_z) ? 5 : 3;  // 5 = peck chip-break retract to R
            return dispatch_move(1ull << cy.z_axis, tgt, true);
        }
        tgt[cy.z_axis] = cy.bottom_z;
        cy.step = 3;
        return dispatch_move(1ull << cy.z_axis, tgt, true);
    }
    if (cy.step == 5) {
        // Step 5 (G83 intermediate retract to R plane, then continue pecking).
        tgt[cy.z_axis] = cy.r_plane_z;
        cy.step = 2;
        return dispatch_move(1ull << cy.z_axis, tgt, false);
    }
    if (cy.step == 3) {
        // Step 3: Optional dwell at bottom (G82).
        cy.step = 4;
        if (cy.dwell_ms > 0) {
            state.dwell_until_us = now_us + cy.dwell_ms * 1000ULL;
            state.state = State::Dwell;
        }
        return true;
    }
    // Step 4: Rapid retract to G98 initial Z or G99 R plane.
    tgt[cy.z_axis] = cy.retract_to_r ? cy.r_plane_z : cy.initial_z;
    cy.active = false;
    return dispatch_move(1ull << cy.z_axis, tgt, false);
}

// G28: the named axes go to the point on the line at rapid, and from there to their
// reference points. Without axis words Z goes first, then all the others. In a `dry`
// run only the targets change.
static bool go_home(Runtime::ChannelState& state, Runtime& runtime, size_t channel,
                    const ParsedLine& parsed, bool dry) noexcept {
    static constexpr char kLetters[] = "XYZABC";
    bool named = false;
    for (const bool w : parsed.axis_words) named = named || w;
    if (named && state.tcp_active) { set_fault(state, "G28 X.. not with G43.4 (G49 first)"); return false; }
    int32_t to[motion::MAX_AXES]{};
    const auto go = [&](uint64_t mask) {
        bool any = false;
        for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) any = any || ((mask >> ax & 1u) != 0 && to[ax] != state.targets[ax]);
        if (!any) return true;
        if (!dry) return queue_move(state, channel, mask, to, true, 0.0);
        for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) if ((mask >> ax & 1u) != 0) state.targets[ax] = to[ax];
        return true;
    };
    uint64_t through = 0;
    int32_t tip[3]{};
    if (named && resolve_targets(state, runtime, channel, parsed, to, through, tip) && !go(through)) return false;
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) to[ax] = state.targets[ax];
    uint64_t first = 0, rest = 0;
    for (size_t i = 0; i < 6; ++i) {
        uint8_t ax = 0;
        if ((named && !parsed.axis_words[i]) || !runtime.has_axis(channel, kLetters[i]) ||
            !runtime.resolve_axis_word(channel, kLetters[i], ax) || !motion::g_motion.axis(ax).has_reference ||
            (i == 5 && state.table_on)) continue;
        to[ax] = motion::g_motion.axis(ax).reference_counts;
        (i == 2 && !named ? first : rest) |= 1ull << ax;
    }
    if (!go(first) || !go(rest)) return false;
    runtime.refresh_tip(channel);
    return true;
}

// An M-code of this machine that is to come after its line's motion.
static bool runs_after(long mc) noexcept {
    machine::mcodes::Def def{};
    return machine::mcodes::g_service.find(mc, def) && def.after;
}

// Runs an M-code that is not built in. False on a fault. If something has to be
// waited for, the state is WaitingMacro afterwards.
static bool run_machine_code(Runtime::ChannelState& state, size_t channel, long mc, uint64_t now_us) noexcept {
    machine::mcodes::Def def{};
    char why[48];
    bool ok = true;
    bool wait = false;
    if (!machine::mcodes::g_service.find(mc, def)) {
        ok = wait = macros::g_runtime.start_mcode(channel, static_cast<uint16_t>(mc));
    } else if (def.does == machine::mcodes::Does::Macro) {
        ok = wait = macros::g_runtime.start_by_id(channel, def.target);
    } else if (def.does != machine::mcodes::Does::Nothing) {
        if (!automation::signals::set_named_signal_bool(def.target, def.does == machine::mcodes::Does::On)) {
            kernel::util::k_snprintf(why, sizeof(why), "M%ld: output not switched", mc);
            set_fault(state, why);
            return false;
        }
    }
    if (!ok) {
        kernel::util::k_snprintf(why, sizeof(why), "M%ld: its macro cannot start now", mc);
        set_fault(state, why);
        return false;
    }
    state.wait_code = static_cast<uint16_t>(mc);
    if (def.wait[0]) {
        kernel::util::safe_strcpy(state.wait_signal, def.wait, sizeof(state.wait_signal));
        state.wait_value = def.wait_value;
        state.wait_until_us = now_us + def.timeout_ms * 1000ull;
        wait = true;
    }
    if (wait) state.state = State::WaitingMacro;
    return true;
}

// Does something that is not part of the path, right when the line is read?
static bool acts_at_once(const ParsedLine& parsed) noexcept {
    if (parsed.call >= 0) return true;
    if (parsed.home || parsed.dwell || parsed.css >= 0 || (parsed.scaling_off && parsed.set_spindle)) return true;
    if (parsed.set_spindle && parsed.m_code_count == 0) return true;
    for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) {
        switch (parsed.m_codes[mi]) {
            case 0: case 1: case 2: case 30:     // handled after the motion
            case 5: case 9:
            case 48: case 49:                    // override switch
            case 62: case 63:                    // tied to the path
                break;
            default:
                if (!runs_after(parsed.m_codes[mi])) return true;
        }
    }
    return false;
}

static void stop_spindle(Runtime::ChannelState& state) noexcept {
    state.spindle = 0;
    state.spindle_on = false;
    if (const int axis = spindle_axis(); axis >= 0) {
        (void)motion::g_motion.set_axis_velocity(static_cast<size_t>(axis), 0, state.run_epoch);
    }
}

// Starts the milling spindle at the speed of the program and the override knob.
static bool start_spindle(const Runtime::ChannelState& state, size_t channel) noexcept {
    const int axis = spindle_axis();
    if (axis < 0) return true;
    int32_t commanded = state.spindle;
    if (state.override_active && commanded != 0 && channel < motion::g_motion.channel_count()) {
        commanded = static_cast<int32_t>(static_cast<int64_t>(commanded) * motion::g_motion.channel(channel).overrides.spindle_permille / 1000);
    }
    return motion::g_motion.set_axis_velocity(static_cast<size_t>(axis), commanded, state.run_epoch);
}

// The spindle angle a line with M19 asks for: R, or where the loaded tool cuts.
static int32_t lock_angle(const Runtime::ChannelState& state, const ParsedLine& parsed) noexcept {
    if (!parsed.has_r) return offsets::g_service.tool_offsets()[state.active_tool].angle_mdeg;
    int32_t at = round_to_i32(parsed.r_word * 1000.0) % 360'000;
    return at < 0 ? at + 360'000 : at;
}

// The table's speed: S, or what S m/min makes at the X of the tool (G96). X zero
// is the middle of the table. Follows the tool and the override knob.
static int32_t table_speed(const Runtime::ChannelState& state, const Runtime& runtime, size_t channel, bool dry = false) noexcept {
    const auto& table = motion::g_motion.axis(static_cast<size_t>(table_axis()));
    double rpm = state.table_rpm < 0 ? -state.table_rpm : state.table_rpm;
    if (state.css) {
        uint8_t x = 0;
        if (!runtime.resolve_axis_word(channel, 'X', x)) return 0;
        double r = static_cast<double>(dry ? state.targets[x] : motion::g_motion.axis(x).commanded_position) - work_offset_counts(state, 'X', x) -
                   state.g92_offset[0] - (state.tool_length_active ? state.tool_length_x_counts : 0);
        r = (r < 0.0 ? -r : r) / motion::COUNTS_PER_UNIT;
        rpm = r > 0.01 ? state.css_speed * 1000.0 * (state.inch_mode ? 0.3048 : 1.0) / (2.0 * kPiD * r) : 1e6;
    }
    if (state.override_active && channel < motion::g_motion.channel_count()) {
        rpm = rpm * motion::g_motion.channel(channel).overrides.spindle_permille / 1000.0;
    }
    if (state.rpm_limit > 0 && rpm > state.rpm_limit) rpm = state.rpm_limit;
    if (rpm > table.turn.max_rpm) rpm = table.turn.max_rpm;
    return round_to_i32(state.table_rpm < 0 ? -rpm : rpm);
}

static void drive_table(Runtime::ChannelState& state, const Runtime& runtime, size_t channel) noexcept {
    if (!state.table_on || state.gear.on || state.wait_for == Runtime::ChannelState::For::TableOn ||
        state.wait_for == Runtime::ChannelState::For::TableOff) return;
    const int32_t rpm = table_speed(state, runtime, channel);
    if (rpm != state.table_told &&
        motion::g_motion.set_axis_velocity(static_cast<size_t>(table_axis()), rpm, state.run_epoch)) state.table_told = rpm;
}

// ----- power skiving: M86, M87, M88. The geometry is in gear.hpp.

static constexpr double kDeg = kPiD / 180.0;

// Where the axes are with the cutter `centre` mm beside the work's axis and `s` mm above
// its zero.
static void gear_place(const Runtime::ChannelState::GearState& g, double centre, double s,
                       int32_t targets[motion::MAX_AXES]) noexcept {
    targets[g.axis[0]] = round_to_i32(g.base[0] + g.along[0] * s + g.setup.side * centre * motion::COUNTS_PER_UNIT);
    targets[g.axis[1]] = round_to_i32(g.base[1] + g.along[1] * s);
    targets[g.axis[2]] = round_to_i32(g.base[2] + g.along[2] * s);
    targets[g.axis[3]] = g.tilt;
}

// M86 I<teeth, negative = internal> K<module> J<helix> R<pressure angle> Q<sync limit, um>
// P<angle of a tooth space>. Null, or why not.
#ifndef __wasm__
static const char* hob_ready(const Runtime::ChannelState& state, size_t channel) noexcept {
    auto& m = motion::g_motion;
    const int s = spindle_axis(), c = table_axis();
    if (const char* why = machine::hobbing::mapping(s < 0 ? nullptr : &m.axis(s), c < 0 ? nullptr : &m.axis(c))) return why;
    if (!motion::Kernel::cycle_permitted() || channel != 0 || channel >= m.channel_count()) return "hob cycle inhibited";
    const auto& overrides = m.channel(channel).overrides;
    if (overrides.spindle_permille != 1000 || overrides.feed_permille != 1000) return "hob overrides must be 100 percent";
    const auto& changer = machine::toolchanger::g_service;
    if (!changer.present() || changer.in_the_way() || !changer.known() || changer.tool() != 18 ||
        changer.row() != state.active_tool || changer.clamp_open()) return "verify T18 clamped and changer parked";
    const auto sense = [](const char* name, bool expected) {
        bool value = false;
        return automation::signals::get_named_signal_bool(name, value) && value == expected;
    };
    const auto& pod = machine::toolpods::g_service.changer();
    const auto& ring = machine::toolpods::g_service.lock();
    if (!sense("door_closed", true) || !sense(pod.clamped, true) || !sense(pod.unclamped, false) ||
        !sense(pod.empty, false)) return "check guard and tool retention";
    if (!machine::spindlelock::g_service.present() ||
        machine::spindlelock::g_service.state() != machine::spindlelock::State::Up ||
        !sense(ring.unlocked, true) || !sense(ring.locked, false)) return "verify spindle coupling released";
    const auto health = machine::spindlehealth::g_service.snapshot();
    if (!health.present || health.inhibit) return "spindle health not confirmed";
    if (state.active_work || state.tool_length_active || state.inch_mode || state.tcp_active) return "G54 G49 G21 required";
    for (auto d : state.g92_offset) if (d) return "remove G92 before hobbing";
    const auto& q = machine::hobbing::setup;
    const auto& t = offsets::g_service.tool_offsets()[state.active_tool];
    if (t.kind != offsets::ToolKind::Hob || t.radius != 25 || t.module != 2 || t.teeth != 1 ||
        t.length_x || t.length_y || t.length + pod.gauge_zero != q.tip_from_gauge ||
        pod.z_safe != q.safe_z || offsets::g_service.zero(0, 2) != q.work_z)
        return "hob tool or fixture differs from qualification";
    return nullptr;
}
#endif

static const char* begin_gear(Runtime::ChannelState& state, Runtime& runtime, size_t channel, const ParsedLine& parsed, bool hob = false) noexcept {
    auto& g = state.gear;
    g = Runtime::ChannelState::GearState{};
    auto& m = motion::g_motion;
    const int table = table_axis();
    const int spindle = spindle_axis();
    if (table < 0 || spindle < 0 || m.axis(static_cast<size_t>(spindle)).turn.steps == 0) return "not on this machine";
    static constexpr char kNeeds[4] = {'X', 'Y', 'Z', 'A'};
    for (size_t i = 0; i < 4; ++i) if (!runtime.resolve_axis_word(channel, kNeeds[i], g.axis[i])) return "it needs X, Y, Z and A";
    if (state.tcp_active) return "not with G43.4";
    if (state.inch_mode) return "G21 only";
    if (!parsed.has_i || !parsed.has_k) return "I (teeth) and K (module) are needed";
    const auto& tool = offsets::g_service.tool_offsets()[state.active_tool];
    if (!hob && tool.kind != offsets::ToolKind::Skive) return "the tool is no skiving cutter";
    const double off = parsed.k_word - tool.module;
    if (!hob && (off > 1e-4 || off < -1e-4)) return "the cutter has another module";
    g.gear.teeth = round_to_i32(parsed.i_word);
    if (g.gear.teeth != parsed.i_word) return "I must be a whole number";
    g.gear.module = parsed.k_word;
    g.gear.helix = (parsed.has_j ? parsed.j_word : 0.0) * kDeg;
    g.gear.pressure = (parsed.has_r ? parsed.r_word : 20.0) * kDeg;
    g.gear.cutter_teeth = tool.teeth;
    g.gear.cutter_helix = static_cast<double>(tool.helix) * kDeg;
    g.gear.cutter_radius = tool.radius;

    // Which way the machine's own axes go, from its kinematics.
    const auto counts = [](double mm) { return round_to_i32(mm * motion::COUNTS_PER_UNIT); };
    const int32_t none[3] = {0, 0, 0}, up[3] = {0, 0, counts(100.0)}, beside[3] = {counts(100.0), 0, 0};
    int32_t p[3], q[3];
    runtime.compute_tcp_target(none, none, counts(10.0), 0, 0, p);
    runtime.compute_tcp_target(up, none, counts(10.0), 0, 0, q);
    const int leans = q[1] > p[1] ? 1 : -1;
    runtime.compute_tcp_target(none, none, 0, 0, counts(90.0), p);
    runtime.compute_tcp_target(beside, none, 0, 0, counts(90.0), q);
    g.clockwise = q[1] < p[1] ? 1 : -1;
    const auto& tilt = m.axis(g.axis[3]);
    const int roomy = tilt.sw_limits_active && -static_cast<int64_t>(tilt.sw_limit_neg_counts) > tilt.sw_limit_pos_counts ? -1 : 1;
    if (hob) {
        if (const char* wrong = gear::plan_hob(g.gear, parsed.has_p ? parsed.p_float : 0, g.setup)) return wrong;
#ifdef __wasm__
        // M37 measures up to 0.15 mm gauge and 0.03 mm radius variation
        // on the virtual holder. Allow setter resolution only on measured tools.
        const double dr = tool.radius - gear::kHobDiameter / 2;
        const double dl = tool.length + machine::toolpods::g_service.changer().gauge_zero - 120;
        if (tool.kind != offsets::ToolKind::Hob ||
            !(tool.measured ? dr >= -0.033 && dr <= 0.033 && dl >= -0.153 && dl <= 0.153 : dr == 0 && dl == 0))
            return "load the 50 mm simulation hob (T18 M6)";
        g.setup.centre += dr;
        g.gear.cutter_radius = tool.radius;
#else
        if (const char* why = hob_ready(state, channel)) return why;
        if (g.gear.teeth != 20 || g.gear.module != 2 || g.gear.helix != 0 || g.gear.cutter_teeth != 1 ||
            !parsed.has_q || parsed.q_float != machine::hobbing::setup.phase_um) return "unqualified hob geometry or phase limit";
        for (const auto ax : g.axis) if (!m.axis(ax).drive || !m.axis(ax).sw_limits_active) return "verify XYZA limits";
#endif
        g.hob = true;
    } else if (const char* wrong = gear::plan(g.gear, roomy * leans, g.setup)) return wrong;
    g.tilt = counts(leans * g.setup.tilt / kDeg);

    // The work turns about the table's axis, whatever the work offset says of X and Y.
#ifdef __wasm__
    constexpr double centre = 20, fixture = 66; // G54 Z50 + 66 = Z116, 4 mm blank on the 114 mm stepped mandrel
#else
    constexpr double centre = machine::hobbing::setup.centre_from_tip, fixture = 0; // G54 at face centre
#endif
    const int32_t tool_vec[3] = {0, 0, counts(hob ? tool.length - centre : tool.length)};
    const int32_t zero = work_offset_counts(state, 'Z', g.axis[2]) + state.g92_offset[2] + (hob ? counts(fixture) : 0);
    runtime.compute_tcp_target(none, none, 0, 0, 0, p);
    runtime.compute_tcp_target(none, none, 0, 0, counts(180.0), q);
    const int32_t foot[3] = {(p[0] + q[0]) / 2, (p[1] + q[1]) / 2, zero};
    const int32_t head[3] = {foot[0], foot[1], zero + counts(200.0)};
    runtime.compute_tcp_target(foot, tool_vec, g.tilt, 0, 0, p);
    runtime.compute_tcp_target(head, tool_vec, g.tilt, 0, 0, q);
    for (size_t i = 0; i < 3; ++i) { g.base[i] = p[i]; g.along[i] = (static_cast<double>(q[i]) - p[i]) / 200.0; }

    const auto fine = gear::grade5(g.gear.module, 2.0 * g.setup.pitch_radius, 20.0);
    g.limit_um = parsed.has_q ? parsed.q_float : fine.pitch * 0.5;
    if (!(g.limit_um >= 0.5 && g.limit_um <= 200.0)) return "Q: 0.5 to 200 um";
    const double circle = 2.0 * kPiD * g.setup.pitch_radius * 1000.0;
    g.limit = round_to_i32(g.limit_um / circle * 60e6);
    g.phase = (!hob && parsed.has_p ? parsed.p_float / 360.0 : 0.0) * g.clockwise + g.setup.start / (2.0 * kPiD);
    g.on = true;
    return nullptr;
}

// Where M87 is beside the work, clear of it, and above or below it.
static double gear_beside(const Runtime::ChannelState::GearState& g) noexcept {
    const double room = g.gear.module * 0.5 + 0.5;
    return g.gear.internal() ? g.setup.centre - g.setup.depth - room : g.setup.centre + g.setup.depth + room;
}

// Turns of the table for the helix, per count of a slide.
static double helix_per_count(const Runtime::ChannelState::GearState& g, size_t axis) noexcept {
    double size = 0.0;
    for (const double v : g.along) size += v * v;
    return g.setup.turns_per_mm * g.along[axis] / size;
}

static void spindle_lock_fault(Runtime::ChannelState& state, const char* name) noexcept {
    char why[48];
    kernel::util::k_snprintf(why, sizeof(why), "%s: %s", name, machine::spindlelock::g_service.problem());
    set_fault(state, why);
}

// Spindle to zero, the table to the angle that goes with it, then the lock.
static bool lock_gear(Runtime::ChannelState& state, size_t channel) noexcept {
    auto& g = state.gear;
    auto& m = motion::g_motion;
    const size_t table = static_cast<size_t>(table_axis()), spindle = static_cast<size_t>(spindle_axis());
    const auto wanted = [&]() {
        double turns = g.phase;
        for (size_t i = 1; i <= 2; ++i) turns += helix_per_count(g, i) * (m.axis(g.axis[i]).commanded_position - g.base[i]);
        return turns * g.clockwise;                          // the way C counts
    };
    switch (g.step) {
        case 0:
            if (m.turning(table)) { (void)m.set_turning(table, false); return false; }
            if (const auto up = machine::spindlelock::g_service.lift(); up != machine::spindlelock::Got::Done) {
                if (up == machine::spindlelock::Got::Failed) spindle_lock_fault(state, "M86");
                return false;
            }
            if (int32_t at = -1; !m.oriented(spindle, &at) || at != 0) {
                if (!m.axis(spindle).turn.aligning) (void)m.orient(spindle, 0, state.run_epoch);
                return false;
            }
            state.lock_mdeg = 0;
            g.step = 1;
            return false;
        case 1: {
            const double turn = 360.0 * motion::COUNTS_PER_UNIT;
            double off = wanted() * turn - m.axis(table).commanded_position;
            const double whole = off / turn;
            off -= turn * static_cast<double>(static_cast<int64_t>(whole + (whole < 0.0 ? -0.5 : 0.5)));
            int32_t targets[motion::MAX_AXES];
            for (size_t i = 0; i < motion::MAX_AXES; ++i) targets[i] = state.targets[i];
            targets[table] = round_to_i32(m.axis(table).commanded_position + off);
            if (!queue_move(state, channel, 1ull << table, targets, true, 0.0)) return false;
            g.step = 2;
            return false;
        }
        case 2:
            if (!g_runtime.channel_motion_complete(channel)) return false;
            if (!m.set_turning(table, true)) { set_fault(state, "M86: the table is not ready"); return false; }
            g.step = 3;
            return false;
        default: {
            if (!m.turning(table)) return false;
            motion::Kernel::SyncRequest r{};
            r.cutter = static_cast<uint8_t>(spindle);
            r.work = static_cast<uint8_t>(table);
            r.num = g.setup.ratio_num * g.clockwise;
            r.den = g.setup.ratio_den;
            r.limit = g.limit * 20;
            r.require_rings = g.hob;
#ifndef __wasm__
            if (g.hob) {
                r.torque_trip[0] = machine::hobbing::setup.spindle_trip_permille;
                r.torque_trip[1] = machine::hobbing::setup.table_trip_permille;
            }
#endif
            for (size_t i = 0; i < 2; ++i) {
                r.slide[i] = g.axis[i + 1];
                r.per_count[i] = helix_per_count(g, i + 1) * g.clockwise * 60e6;
                r.slide_zero[i] = round_to_i32(g.base[i + 1]);
            }
            const double phase = g.phase * g.clockwise * 60e6;
            r.phase = static_cast<int64_t>(phase + (phase < 0.0 ? -0.5 : 0.5));
            if (const char* wrong = m.lock_table(r, state.run_epoch)) {
                char why[48];
                kernel::util::k_snprintf(why, sizeof(why), "M86: %s", wrong);
                set_fault(state, why);
                return false;
            }
            m.clear_sync_peak();
            g.step = 0;
            state.table_on = true;
            state.css = false;
            return true;
        }
    }
}

// M87 Z<lower end> R<upper end> S<rpm> F<mm per turn of the gear> P<passes> I<last pass, mm>
// Q<crown, um> K<allowance on the radius, mm>.
static const char* begin_skiving(Runtime::ChannelState& state, size_t channel, const ParsedLine& parsed) noexcept {
    auto& g = state.gear;
    auto& m = motion::g_motion;
    if (!parsed.axis_words[2] || !parsed.has_r) return "Z and R, the ends of the teeth, are needed";
    if (!parsed.set_spindle || !parsed.set_feed || parsed.feed_rate <= 0.0) return "S and F are needed";
    g.bottom = parsed.axis_values[2];
    g.top = parsed.r_word;
    if (g.top - g.bottom < 0.1 || g.top - g.bottom > 500.0) return "R must be above Z";
    g.passes = parsed.has_p ? static_cast<uint8_t>(parsed.p_word < 1 || parsed.p_word > 50 ? 0 : parsed.p_word) : 4;
    if (g.passes == 0) return "P: 1 to 50 passes";
    g.finish = parsed.has_i ? parsed.i_word : 0.1;
    g.crown = parsed.has_q ? parsed.q_float : 0.0;
    g.allowance = parsed.has_k ? parsed.k_word : 0.0;
    if (g.finish < 0.0 || g.finish >= g.setup.depth) return "I: the last pass is too deep";
    if (g.crown < -100.0 || g.crown > 100.0) return "Q: a crown of 100 um at most";
    if (g.allowance < -1.0 || g.allowance >= g.setup.depth - g.finish) return "K: too large";
    if (g.hob) {
        if (g.top != 2 || g.bottom != -2 || !parsed.has_j || parsed.j_word < .05 ||
            parsed.j_word > 1 || parsed.feed_rate < .05 || parsed.feed_rate > 1 ||
            parsed.has_p || parsed.has_k || parsed.has_q || !parsed.has_i || parsed.i_word != .020 ||
            parsed.spindle < 60 || parsed.spindle > 300) return "Z-2 R2 S60..300 F/J.05..1 I.020";
        double sa, ca;
        sincos_d(g.gear.pressure,sa,ca);
        g.finish = parsed.i_word / sa;
#ifndef __wasm__
        if (const char* why = hob_ready(state, channel)) return why;
        const auto& profile = machine::hobbing::setup;
        if (parsed.spindle != profile.rpm || parsed.feed_rate != profile.rough || parsed.j_word != profile.finish)
            return "unqualified hob speed or feed";
#endif
        g.finish_feed = parsed.j_word;
        g.passes = 2;
    }
    g.feed = parsed.feed_rate;
    if (g.feed > 5.0) return "F: 5 mm per turn of the gear at most";
    g.rpm = parsed.spindle < 0 ? -parsed.spindle : parsed.spindle;
    if (state.override_active) g.rpm = static_cast<int32_t>(static_cast<int64_t>(g.rpm) * m.channel(channel).overrides.spindle_permille / 1000);
    const int32_t table_rpm = round_to_i32(static_cast<double>(g.rpm) * g.gear.cutter_teeth / g.gear.count());
    if (g.rpm <= 0 || g.rpm > m.axis(static_cast<size_t>(spindle_axis())).natural_vmax_cps || table_rpm > m.axis(static_cast<size_t>(table_axis())).turn.max_rpm) {
        return "S is more than the table can follow";
    }
    if (table_rpm == 0) return "S is too low";
    const auto& z = m.axis(g.axis[2]);
    const auto& changer = machine::toolpods::g_service.changer();
    g.z_safe = changer.used ? round_to_i32(changer.z_safe * static_cast<double>(motion::COUNTS_PER_UNIT)) : z.sw_limits_active ? z.sw_limit_pos_counts : 0;
    if (g.z_safe == 0) return "there is no safe height";
    // All of it has to be possible before any of it is cut.
    uint64_t mask = 0;
    for (const uint8_t ax : g.axis) mask |= 1ull << ax;
    int32_t targets[motion::MAX_AXES];
    for (size_t i = 0; i < motion::MAX_AXES; ++i) targets[i] = state.targets[i];
    for (const double s : {g.top + g.setup.overrun, g.bottom - g.setup.overrun}) {
        for (const double c : {g.setup.centre, g.setup.centre + g.setup.depth + 2.0}) {
            gear_place(g, c, s, targets);
            if (targets[g.axis[2]] >= g.z_safe) return "the work is too high";
            if (!within_travel(state, channel, mask, targets)) return "";
        }
    }
    g.chords = g.crown == 0.0 ? 1 : 40;
    g.pass = g.chord = g.step = 0;
    g.cutting = true;
    state.table_rpm = table_rpm;
    state.spindle = g.rpm * g.setup.spindle;
    m.clear_sync_peak();
    return nullptr;
}

// Distance of the axes in pass `pass` at `s` mm.
static double gear_centre(const Runtime::ChannelState::GearState& g, double s) noexcept {
    const double depth = g.setup.depth - g.allowance;
    double left = 0.0;                                       // of the depth
    if (g.pass + 1 < g.passes) {
        left = g.finish + (depth - g.finish) * (1.0 - sqrt_d((g.pass + 1.0) / (g.passes - 1.0)));
    }
    left += g.allowance;
    if (g.crown != 0.0) {
        // Thinner towards the ends. Going in by d moves a flank by d sin(a).
        double sn = 0.0, cs = 1.0;
        sincos_d(g.gear.pressure, sn, cs);
        double t = (2.0 * s - g.top - g.bottom) / (g.top - g.bottom);
        t = t > 1.0 ? 1.0 : t < -1.0 ? -1.0 : t;
        left -= g.crown * 1e-3 * t * t / sn;
    }
    return g.gear.internal() ? g.setup.centre - left : g.setup.centre + left;
}

static bool advance_skiving(Runtime::ChannelState& state, size_t channel, uint64_t now_us) noexcept {
    auto& g = state.gear;
    auto& m = motion::g_motion;
    const size_t spindle = static_cast<size_t>(spindle_axis());
    if (const char* lost = m.sync_link().lost.load(std::memory_order_acquire); lost || !m.sync_link().on.load(std::memory_order_acquire)) {
        set_fault(state, lost ? lost : "the table is no longer locked to the spindle");
        return false;
    }
    const uint64_t x = 1ull << g.axis[0], y = 1ull << g.axis[1], z = 1ull << g.axis[2], a = 1ull << g.axis[3];
    const double high = g.top + g.setup.overrun, low = g.bottom - g.setup.overrun;
    const double beside = gear_beside(g);
    int32_t targets[motion::MAX_AXES];
    for (size_t i = 0; i < motion::MAX_AXES; ++i) targets[i] = state.targets[i];
    // The cut itself is queued without gaps, everything else step by step.
    if (g.step == 5 && g.chord != 0 ? !g_runtime.channel_settled(channel) : !g_runtime.channel_motion_complete(channel)) return true;
    const auto rapid = [&](uint64_t mask) { return queue_move(state, channel, mask, targets, true, 0.0); };
    switch (g.step) {
        case 0:
            g.step = 1;
            if (state.targets[g.axis[2]] >= g.z_safe) return true;
            targets[g.axis[2]] = g.z_safe;
            return rapid(z);
        case 1:
            gear_place(g, beside, high, targets);
            g.step = 2;
            return rapid(x | y | a);
        case 2:
            gear_place(g, beside, high, targets);
            g.step = 3;
            g.since_us = 0;
            return rapid(z);
        case 3: {
            const int32_t goal = g.rpm * g.setup.spindle;
            if (g.since_us == 0) {
                if (!m.set_axis_velocity(spindle, goal, state.run_epoch)) { set_fault(state, "M87: the spindle does not start"); return false; }
                g.since_us = now_us;
                return true;
            }
            // Up to speed, and the two together again.
            const int32_t error = m.sync_link().error.load(std::memory_order_relaxed);
            if (m.axis(spindle).target_velocity == goal && (error < 0 ? -error : error) * 2 <= g.limit) {
                if (now_us - g.since_us < 300'000) return true;
                g.step = 4;
            } else if (m.axis(spindle).target_velocity == goal && now_us - g.since_us > 20'000'000) {
                set_fault(state, "M87: spindle and table do not settle");
                return false;
            } else if (m.axis(spindle).target_velocity != goal && !m.hold_active()) {
                g.since_us = now_us;
            }
            return true;
        }
        case 4:
            gear_place(g, gear_centre(g, high), high, targets);
            m.watch_sync(g.limit, true);
            g.chord = 0;
            g.step = 5;
            return rapid(x);
        case 5: {
            const auto at = [&](unsigned k) { return high + (low - high) * k / g.chords; };
            ++g.chord;
            const double s = at(g.chord);
            gear_place(g, gear_centre(g, s), s, targets);
            const bool was = state.per_rev;
            state.per_rev = true;
            // G95 reads integer rpm. Reference the hob spindle so 10.8 work
            // rpm is not truncated to 10. On the descending stroke one mm
            // needs 1/F work turns plus the helix correction in master space.
            double turns = (high - low) / g.chords / g.feed;
            if (g.hob) turns *= (1 + g.feed*g.setup.turns_per_mm) * g.gear.teeth / g.gear.cutter_teeth;
            const bool ok = queue_move(state, channel, x | y | z, targets, false, turns);
            state.per_rev = was;
            if (g.chord >= g.chords) g.step = 6;
            return ok;
        }
        case 6:
            m.watch_sync(g.limit * 20, false);
            gear_place(g, beside, low, targets);
            g.step = 7;
            return rapid(x);
        case 7:
            gear_place(g, beside, high, targets);
            ++g.pass;
            if (g.hob) g.feed = g.finish_feed;
            g.step = g.pass < g.passes ? 4 : 8;
            return rapid(y | z);
        case 8:
            (void)m.set_axis_velocity(spindle, 0, state.run_epoch);
            targets[g.axis[2]] = g.z_safe;
            g.step = 9;
            return rapid(z);
        default:
            if (m.axis(spindle).target_velocity != 0) return true;
            g.cutting = false;
            g.step = 0;
            state.spindle = state.table_rpm = 0;
            state.spindle_on = false;
            // F meant something else here.
            state.feed = 0;
            state.feed_rate = 0.0;
            g_runtime.refresh_tip(channel);
            return true;
    }
}

// G92: where the tool is gets the coordinates on the line.
static void shift_zero(Runtime::ChannelState& state, const Runtime& runtime, size_t channel, const ParsedLine& parsed) noexcept {
    static constexpr char kLetters[] = "XYZABC";
    for (size_t i = 0; i < 6; ++i) {
        uint8_t ax = 0;
        if (!parsed.axis_words[i] || !runtime.resolve_axis_word(channel, kLetters[i], ax)) continue;
        const int32_t here = i < 3 ? state.tool_tip_pos[i] : state.targets[ax];
        state.g92_offset[i] = here - work_offset_counts(state, kLetters[i], ax) -
                              units_to_counts_for_axis(state, ax, parsed.axis_values[i], is_rotary_letter(kLetters[i]));
    }
}

static bool bring_back(Runtime::ChannelState& state, Runtime& runtime, size_t channel) noexcept;

// Something other than a macro or an input that a line waits for. True once it
// has happened; it can also end in a fault.
static bool waited(Runtime::ChannelState& state, Runtime& runtime, size_t channel) noexcept {
    using For = Runtime::ChannelState::For;
    auto& m = motion::g_motion;
    char why[48];
    switch (state.wait_for) {
        case For::Changer: {
            const auto& c = machine::toolchanger::g_service;
            if (c.state() == machine::toolchanger::State::Working) return false;
            if (c.state() == machine::toolchanger::State::Stopped) {
                kernel::util::k_snprintf(why, sizeof(why), "M6: %s", c.problem());
                set_fault(state, why);
                return false;
            }
            state.lock_mdeg = machine::toolpods::g_service.changer().angle_mdeg;
            break;
        }
        case For::Setter:
            if (machine::toolsetter::g_service.busy()) return false;
            if (machine::toolsetter::g_service.state() == machine::toolsetter::State::Failed) {
                set_fault(state, machine::toolsetter::g_service.message());
                return false;
            }
            if (!m.oriented(static_cast<size_t>(spindle_axis()), &state.lock_mdeg)) state.lock_mdeg = -1;
            break;
        case For::Probe: {
            const auto& p = machine::workprobe::g_service;
            if (p.busy()) return false;
            if (p.state() == machine::workprobe::State::Failed) {
                set_fault(state, p.message());
                return false;
            }
            if (!m.oriented(static_cast<size_t>(spindle_axis()), &state.lock_mdeg)) state.lock_mdeg = -1;
            break;
        }
        case For::Lock:
        case For::Unlock:
        case For::SpindleOn: {
            auto& ring = machine::spindlelock::g_service;
            using machine::spindlelock::Got;
            const auto got = state.wait_for == For::Lock ? ring.hold(state.lock_mdeg, state.run_epoch) : ring.lift();
            if (got == Got::Failed) spindle_lock_fault(state, state.wait_for == For::Lock ? "M19" : state.wait_for == For::Unlock ? "M18" : "M3");
            if (got != Got::Done) return false;
            if (state.wait_for == For::SpindleOn && !start_spindle(state, channel)) { set_fault(state, "M3: the spindle does not start"); return false; }
            break;
        }
        case For::TableOn:
            if (!m.turning(static_cast<size_t>(table_axis()))) return false;
            state.table_on = true;
            state.table_told = 0;
            state.wait_for = For::TableSpeed;
            return false;
        case For::TableSpeed: {
            const int32_t off = m.axis(static_cast<size_t>(table_axis())).target_velocity - state.table_told;
            if (state.table_told != 0 ? off > 1 || off < -1 : table_speed(state, runtime, channel) != 0) return false;
            state.wait_for = For::Macro;
            return true;                       // the axes have not moved
        }
        case For::TableOff: {
            const size_t t = static_cast<size_t>(table_axis());
            if (m.axis(t).mode == motion::Mode::CSV) return false;
            if (m.turning(t)) { (void)m.set_turning(t, false); return false; }
            state.table_on = false;
            if (state.gear.on) state.lock_mdeg = -1;          // M86 had it at 0, M87 turned it
            state.gear = Runtime::ChannelState::GearState{};
            state.table_rpm = state.table_told = 0;
            state.css = false;
            break;
        }
        case For::GearLock:
            if (!lock_gear(state, channel)) return false;
            break;
        case For::Restore:
            if (!bring_back(state, runtime, channel)) return false;
            break;
        case For::Macro: break;
    }
    state.wait_for = For::Macro;
    runtime.take_positions(channel);
    if (state.tool_length_active) runtime.apply_tool_length(channel);
    return true;
}

// A line with G65. Null, or why its cycle does not begin.
static const char* begin_probing(Runtime::ChannelState& state, Runtime& runtime, size_t channel, const ParsedLine& parsed) noexcept {
    if (state.tcp_active) return "not with G43.4 (G49 first)";
    if (state.cutter_comp != 0) return "not with G41 or G42 (G40 first)";
    if (state.table_on || state.gear.on) return "the table is turning or locked";
    if (state.spindle_on && parsed.call != 9833) return "the spindle is turning (M5 first)";
    if (channel != 0) return "only in channel 0";
    machine::workprobe::Place at{};
    static constexpr char kLetters[] = "XYZABC";
    for (size_t i = 0; i < 6; ++i) {
        uint8_t axis = 0;
        if (!runtime.has_axis(channel, kLetters[i]) || !runtime.resolve_axis_word(channel, kLetters[i], axis)) {
            if (i < 3) return "the machine needs X, Y and Z for it";
            continue;
        }
        const double zero = static_cast<double>(work_offset_counts(state, kLetters[i], axis)) + state.g92_offset[i] + tool_length_counts(state, kLetters[i]);
        const double per = motion::g_motion.counts_per_unit(axis);
        if (i < 3) { at.zero[i] = zero / per; at.length[i] = tool_length_counts(state, kLetters[i]) / static_cast<double>(per); continue; }
        at.turn[i - 3] = (motion::g_motion.axis(axis).commanded_position - zero) / per;
        at.way[i - 3] = 1;
        if (const auto* chain = runtime.tcp_chain()) {
            const char name[2] = {kLetters[i], '\0'};
            const size_t n = render::kinematic::find_axis_by_name(*chain, name);
            if (n < chain->axis_count) {
                const auto& d = chain->axes[n].axis_direction;
                at.way[i - 3] = d.x + d.y + d.z > 0.0f ? -1 : 1;
            }
        }
    }
    at.work = state.active_work;
    at.row = machine::toolchanger::g_service.present() ? machine::toolchanger::g_service.row() : state.active_tool;
    at.length_on = state.tool_length_active;
    at.inch = state.inch_mode;
    at.epoch = state.run_epoch;
    if (const char* wrong = machine::workprobe::g_service.start(parsed.call, parsed.words, at)) return wrong;
    if (parsed.call == 9832) { state.spindle = 0; state.spindle_on = false; }
    return nullptr;
}

// The door and the ladder's inhibit hold whatever is working, not just the
// start button. A machine that stands still is left alone, so that it can be
// jogged while it is being set up.
static void enforce_interlock() noexcept {
    if (motion::Kernel::cycle_permitted()) return;
    bool working = macros::g_runtime.moving() || probe::g_runtime.active() ||
                   machine::toolchanger::g_service.state() == machine::toolchanger::State::Working ||
                   machine::toolsetter::g_service.busy() || machine::workprobe::g_service.busy() ||
                   motion::g_motion.spindle_commanded();
    // At M0 the door may be opened: nothing turns and nothing moves.
    for (size_t c = 0; c < programs::MAX_CHANNELS; ++c) working |= g_runtime.executing(c) && g_runtime.snapshot(c).state != State::Paused;
    if (working) motion::g_motion.interlock_hold();
}

// The channel runs a line the operator typed.
static bool in_mdi(size_t channel) noexcept {
    const auto* own = programs::g_store.loaded_program(channel);
    return own && kernel::util::kstrcmp(own->name, mdi::kProgramName) == 0;
}

// Notes what is on, but for what the line switches off itself, for bring_back().
static void set_aside(Runtime::ChannelState& state, bool spindle_off, bool table_off, bool coolant_off) noexcept {
    auto& r = state.restore;
    r.ready     = true;
    r.s_word    = spindle_off ? 0 : state.spindle;
    r.spindle   = state.spindle_on ? r.s_word : 0;
    r.table     = state.table_on && !table_off;
    r.table_rpm = r.table ? state.table_rpm : 0;
    r.css       = r.table && state.css;
    r.mist      = !coolant_off && state.coolant_mist;
    r.flood     = !coolant_off && state.coolant_flood;
}

// Lines or short moves handled in one tick (1 ms).
static constexpr size_t kMovesPerTick = 16;

enum class Took : uint8_t { Line, Nothing, Fault };
static void apply_modes(Runtime::ChannelState& state, Runtime& runtime, size_t channel, const ParsedLine& parsed) noexcept;
static bool changes_tool(const ParsedLine& parsed) noexcept {
    for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) if (parsed.m_codes[mi] == 6) return true;
    return false;
}

// Reads the next line and applies what it changes for the lines after it. Its
// M-codes and its motion are left to tick_channel.
static Took take_line(Runtime::ChannelState& state, Runtime& runtime, size_t channel, ParsedLine& parsed) noexcept {
    char line[kLineSize];
    size_t next_offset = state.text_offset;
    switch (stream::g_readers[channel].line(state.text_offset, line, sizeof(line), next_offset)) {
        case stream::Got::Line: break;
        case stream::Got::Wait: return Took::Nothing;
        case stream::Got::Failed:
            set_fault(state, "the program file cannot be read");
            return Took::Fault;
    }

    parsed = ParsedLine{};
    const bool has_code = parse_line(line, parsed);
    if (has_code) check_line(runtime, channel, parsed);
    // A line is read long before the machine gets to it. What does not travel
    // with the path has to wait here until the machine has caught up.
    if (has_code && acts_at_once(parsed) && !runtime.channel_motion_complete(channel)) return Took::Nothing;
    size_t outputs = 0;
    for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) outputs += parsed.m_codes[mi] == 62 || parsed.m_codes[mi] == 63;
    if (state.pending_outputs_count + outputs > Runtime::ChannelState::MAX_PENDING_OUTPUTS) return Took::Nothing;
    state.text_offset = next_offset;
    ++state.line;
    if (!has_code) return Took::Nothing;

    ++state.block;

    if (parsed.error[0]) {
        set_fault(state, parsed.error);
        return Took::Fault;
    }
    if (parsed.contour_code != 0) {
        if (const char* wrong = set_contour(state, parsed)) {
            set_fault(state, wrong);
            return Took::Fault;
        }
        return Took::Nothing;
    }
    if (state.table_on) {
        if (parsed.axis_words[5]) { set_fault(state, "C is turning as a spindle (M5 first)"); return Took::Fault; }
        if (parsed.tcp_enable) { set_fault(state, "no G43.4 while the table turns"); return Took::Fault; }
    }
    if (parsed.select_work >= 0 &&
        !offsets::g_service.select_work(static_cast<size_t>(parsed.select_work))) {
        set_fault(state, "invalid work offset");
        return Took::Fault;
    }
    apply_modes(state, runtime, channel, parsed);
    // A T on its own: its pocket comes round while the machine goes on cutting.
    if (parsed.tool_word > 0 && !changes_tool(parsed)) machine::toolchanger::g_service.prepare(static_cast<uint16_t>(parsed.tool_word));
    return Took::Line;
}

// What a line changes for itself and the lines after it, without its M-codes.
static void apply_modes(Runtime::ChannelState& state, Runtime& runtime, size_t channel, const ParsedLine& parsed) noexcept {
    if (parsed.set_absolute) state.absolute = parsed.absolute;
    if (parsed.set_inch_mode) state.inch_mode = parsed.inch_mode;
    if (parsed.set_plane) state.plane = parsed.plane;
    if (parsed.set_motion_mode) {
        state.motion_mode = parsed.motion_mode;
        state.canned_cycle = 0;
    }
    if (parsed.set_exact_stop) state.exact_stop = parsed.exact_stop;
    if (parsed.set_cutter_comp >= 0) {
        state.cutter_comp = static_cast<uint8_t>(parsed.set_cutter_comp);
        if (parsed.d_word > 0 && parsed.d_word <= static_cast<long>(offsets::TOOL_OFFSET_COUNT)) {
            state.cutter_comp_tool = static_cast<size_t>(parsed.d_word - 1);
        }
    }
    if (parsed.set_canned_cycle >= 0) state.canned_cycle = static_cast<uint8_t>(parsed.set_canned_cycle);
    if (parsed.set_retract_mode) state.retract_r_plane = parsed.retract_r_plane;
    set_modes(state, parsed);
    set_feed(state, parsed);
    if (parsed.set_spindle && !state.css && !state.table_on && !parsed.scaling_off) {
        // A new S does not turn it round.
        state.spindle = state.spindle_on && state.spindle < 0 && parsed.spindle > 0 ? -parsed.spindle : parsed.spindle;
    }

    if (parsed.select_work >= 0) state.active_work = static_cast<size_t>(parsed.select_work);

    if (parsed.tool_word >= 0) state.pending_none = parsed.tool_word == 0;
    if (parsed.tool_word > 0 && parsed.tool_word <= static_cast<long>(offsets::TOOL_OFFSET_COUNT)) {
        state.pending_tool = static_cast<size_t>(parsed.tool_word - 1);
    }
    if (parsed.tool_length_cancel) {
        state.tool_length_active = false;
        state.tool_length_counts = 0;
        state.tool_length_x_counts = 0;
        state.tool_length_y_counts = 0;
    }
    if (parsed.tool_length_enable) {
        size_t tool = state.active_tool;
        if (parsed.h_word > 0 && parsed.h_word <= static_cast<long>(offsets::TOOL_OFFSET_COUNT)) {
            tool = static_cast<size_t>(parsed.h_word - 1);
        }
        state.tool_length_active = true;
        state.length_tool = tool;
        runtime.apply_tool_length(channel);
    }
    if (parsed.tcp_cancel) state.tcp_active = state.tcp_by_program = false;
    if (parsed.tcp_enable) state.tcp_active = state.tcp_by_program = true;
    if (parsed.tcp_cancel || parsed.tcp_enable || parsed.tool_length_enable || parsed.tool_length_cancel) {
        runtime.refresh_tip(channel);
    }
}

// ----- going on in the middle of a program
//
// dry_line() is a line as tick_channel would run it, on the interpreter's own state
// alone: no axis moves, no output is switched. What the machine has to do to match goes
// into `restore`, and bring_back() does it in a safe order. A new M-code needs a place in
// both. `node scripts/wasm_restart_test.js` compares the two after every line.

using Restore = Runtime::ChannelState::Restore;

static bool note_output(Runtime::ChannelState& state, const char* name, bool on, long mc, bool by_hand) noexcept {
    auto& r = state.restore;
    uint8_t i = 0;
    while (i < r.output_count && kernel::util::kstrcmp(r.outputs[i].name, name) != 0) ++i;
    if (i == Restore::MAX_OUTPUTS) { set_fault(state, "too many outputs before this line"); return false; }
    if (i == r.output_count) ++r.output_count;
    auto& out = r.outputs[i];
    kernel::util::safe_strcpy(out.name, name, sizeof(out.name));
    out.on = on;
    out.code = static_cast<uint16_t>(mc);
    // A part must not fall, and a drawer must not run into something, because of a restart.
    out.by_hand = by_hand || kernel::util::kstrcmp(name, "chuck_clamp") == 0;
    return true;
}

// Axes of the letters in `words` (bit 0 = X).
static uint64_t axes_of(const Runtime& runtime, size_t channel, unsigned words) noexcept {
    uint64_t mask = 0;
    for (size_t i = 0; i < 6; ++i) {
        uint8_t ax = 0;
        if ((words >> i & 1u) != 0 && runtime.has_axis(channel, "XYZABC"[i]) && runtime.resolve_axis_word(channel, "XYZABC"[i], ax)) mask |= 1ull << ax;
    }
    return mask;
}
static constexpr unsigned kX = 1, kY = 2, kZ = 4, kA = 8, kC = 32, kAll = 63;

static void dry_place(Runtime::ChannelState& state, const Runtime& runtime, size_t channel, char letter, double mm) noexcept {
    uint8_t ax = 0;
    if (!runtime.resolve_axis_word(channel, letter, ax)) return;
    state.targets[ax] = round_to_i32(mm * motion::COUNTS_PER_UNIT);
    state.restore.known |= 1ull << ax;
    state.restore.lost &= ~(1ull << ax);
}

static bool dry_macro(Runtime::ChannelState& state, Runtime& runtime, size_t channel, size_t idx, long mc) noexcept {
    auto& r = state.restore;
    bool listed = false;
    for (uint8_t i = 0; i < r.macro_count; ++i) listed = listed || r.macros[i] == mc;
    if (!listed && r.macro_count < Restore::MAX_MACROS) r.macros[r.macro_count++] = static_cast<uint16_t>(mc);
    for (size_t k = 0; const auto* step = macros::g_runtime.step(idx, k); ++k) {
        if (step->kind == macros::StepKind::Set && step->value_type == machine::SymbolType::Bool && machine::mcodes::is_output(step->symbol)) {
            if (!note_output(state, step->symbol, step->value.bool_value, mc, true)) return false;
        } else if (step->kind == macros::StepKind::Move) {
            const int ax = macros::g_runtime.axis_of(*step);
            if (ax < 0) continue;
            state.targets[ax] = step->alt_value.int_value;
            r.known |= 1ull << ax;
            r.lost &= ~(1ull << ax);
        }
    }
    runtime.refresh_tip(channel);
    return true;
}

static void dry_table_off(Runtime::ChannelState& state, const Runtime& runtime, size_t channel) noexcept {
    state.table_on = state.css = false;
    state.table_rpm = state.table_told = 0;
    state.restore.known &= ~axes_of(runtime, channel, kC);        // it stops anywhere
}

// False on a fault. `rest` is cleared by a code that takes the whole line.
static bool dry_code(Runtime::ChannelState& state, Runtime& runtime, size_t channel, const ParsedLine& parsed, long mc, bool& rest) noexcept {
    auto& r = state.restore;
    char why[48];
    const auto refuse = [&](const char* text) {
        kernel::util::k_snprintf(why, sizeof(why), "M%ld: %s", mc, text);
        set_fault(state, why);
        return false;
    };
    switch (mc) {
        case 0: case 1: return true;
        case 2: case 30:
            kernel::util::k_snprintf(why, sizeof(why), "the program ends in line %lu", static_cast<unsigned long>(state.line));
            set_fault(state, why);
            return false;
        case 3: case 4: {
            int32_t speed = parsed.set_spindle ? parsed.spindle : parsed.p_word == 2 ? state.table_rpm : state.spindle;
            if (speed < 0) speed = -speed;
            if (parsed.p_word == 2) {
                state.table_on = true;
                state.table_rpm = (state.css ? 1 : speed) * (mc == 4 ? -1 : 1);
                r.known &= ~axes_of(runtime, channel, kC);
            } else {
                state.spindle = mc == 4 ? -speed : speed;
                state.spindle_on = speed != 0;
                state.lock_mdeg = -1;
                r.ring = false;
            }
            return true;
        }
        case 5:
            if (parsed.p_word != 2) state.spindle = 0;
            if (parsed.p_word != 1 && state.table_on) dry_table_off(state, runtime, channel);
            return true;
        case 6: {
            const uint16_t want = state.pending_none ? 0 : static_cast<uint16_t>(state.pending_tool + 1u);
            if (!machine::toolchanger::g_service.present()) {
                state.active_tool = state.pending_tool;
                if (state.tool_length_active) state.length_tool = state.active_tool;
            } else {
                if (want != 0) state.active_tool = state.length_tool = state.pending_tool;
                else state.tool_length_active = false;
                if (!r.tool_known || r.tool != want) {
                    const auto& c = machine::toolpods::g_service.changer();
                    // Mirror a real exchange. A same-tool M6 keeps its coolant modes.
                    state.coolant_flood = state.coolant_mist = false;
                    state.spindle = 0;
                    state.spindle_on = false;
                    state.lock_mdeg = c.angle_mdeg;
                    r.ring = false;
                    r.probe_line = 0;               // the change switches it off
                    dry_place(state, runtime, channel, 'X', static_cast<double>(c.x));
                    dry_place(state, runtime, channel, 'Y', static_cast<double>(c.y));
                    dry_place(state, runtime, channel, 'Z', static_cast<double>(c.z_safe));
                }
            }
            r.tool_known = true;
            r.tool = machine::toolchanger::g_service.present() ? want : static_cast<uint16_t>(state.active_tool + 1u);
            if (state.tool_length_active) runtime.apply_tool_length(channel); else runtime.refresh_tip(channel);
            return true;
        }
        case 7: state.coolant_mist = true; return true;
        case 8: state.coolant_flood = true; return true;
        case 9: state.coolant_mist = state.coolant_flood = false; return true;
        case 10: case 11: return note_output(state, "chuck_clamp", mc == 10, mc, true);
        case 18:
            state.lock_mdeg = -1;
            r.ring = false;
            return true;
        case 19:
            state.lock_mdeg = lock_angle(state, parsed);
            state.spindle = 0;
            state.spindle_on = false;
            r.ring = true;
            if (state.tool_length_active) runtime.apply_tool_length(channel);
            return true;
        case 37: case 38: {
            // It is at the setter, where depends on what it found.
            const size_t row = parsed.h_word > 0 ? static_cast<size_t>(parsed.h_word - 1) : state.active_tool;
            state.spindle = 0;
            state.spindle_on = false;
            state.lock_mdeg = machine::toolsetter::g_service.held_at(row);
            r.ring = state.lock_mdeg >= 0;
            r.known &= ~axes_of(runtime, channel, kX | kY);
            dry_place(state, runtime, channel, 'Z', static_cast<double>(machine::toolpods::g_service.setter().z_safe));
            if (state.tool_length_active) runtime.apply_tool_length(channel); else runtime.refresh_tip(channel);
            return true;
        }
        case 48: state.override_active = true; return true;
        case 49: state.override_active = false; return true;
        case 62: case 63: case 64: case 65: {
            char name[16];
            if (!automation::signals::aux_dout_signal_name(static_cast<uint32_t>(parsed.p_word), name, sizeof(name))) return true;
            if (bool on = false; !automation::signals::get_named_signal_bool(name, on)) return true;      // not on this machine
            return note_output(state, name, mc == 62 || mc == 64, mc, false);
        }
        case 81: case 82: case 83: return refuse("restart before the hob cycle");
        case 85:
            // A dry replay cannot prove engagement or reconstruct a partially
            // finished tooth. Re-enter from a clear approach before the check.
            return refuse("restart before the spindle lock check");
        case 86:
            rest = false;
            if (const char* wrong = begin_gear(state, runtime, channel, parsed)) return refuse(wrong);
            state.spindle = 0;
            state.spindle_on = false;
            state.lock_mdeg = -1;
            r.ring = false;
            r.gear_line = state.line;
            r.known &= ~axes_of(runtime, channel, kC);
            return true;
        case 87: {
            rest = false;
            if (!state.gear.on) return refuse("M86 first");
            if (const char* wrong = begin_skiving(state, channel, parsed)) return wrong[0] ? refuse(wrong) : false;
            auto& g = state.gear;
            gear_place(g, gear_beside(g), g.top + g.setup.overrun, state.targets);
            state.targets[g.axis[2]] = g.z_safe;
            g.cutting = false;
            state.spindle = state.table_rpm = 0;
            state.spindle_on = false;
            state.feed = 0;
            state.feed_rate = 0.0;
            r.known |= axes_of(runtime, channel, kX | kY | kZ | kA);
            r.lost &= ~axes_of(runtime, channel, kX | kY | kZ | kA);
            runtime.refresh_tip(channel);
            return true;
        }
        case 88:
            if (!state.gear.on) return true;
            state.gear = Runtime::ChannelState::GearState{};
            state.spindle = 0;
            state.spindle_on = false;
            dry_table_off(state, runtime, channel);
            return true;
        default: break;
    }
    if (mc >= 100 && (mc <= 110 || mc == 200)) return refuse("it waits for the other channel");
    machine::mcodes::Def def{};
    size_t idx = 0;
    if (!machine::mcodes::g_service.find(mc, def)) return !macros::g_runtime.find_mcode(mc, idx) || dry_macro(state, runtime, channel, idx, mc);
    if (def.does == machine::mcodes::Does::Macro) return !macros::g_runtime.find_macro(def.target, idx) || dry_macro(state, runtime, channel, idx, mc);
    return def.does == machine::mcodes::Does::Nothing || note_output(state, def.target, def.does == machine::mcodes::Does::On, mc, false);
}

// The measuring cycles end where they began, and what they found is in the offsets
// already: a restart does not measure again.
static void dry_probing(Runtime::ChannelState& state, Runtime& runtime, size_t channel, const ParsedLine& parsed) noexcept {
    auto& r = state.restore;
    if (parsed.call == 9832) {
        r.probe_line = state.line;
        state.spindle = 0;
        state.spindle_on = false;
        if (motion::g_motion.axis(static_cast<size_t>(spindle_axis())).turn.steps != 0) { state.lock_mdeg = 0; r.ring = true; }
        if (state.tool_length_active) runtime.apply_tool_length(channel);
    } else if (parsed.call == 9833) {
        r.probe_line = 0;
    } else if (parsed.call == 9810) {
        for (size_t i = 0; i < 3; ++i) {
            const char letter = static_cast<char>('X' + i);
            uint8_t axis = 0;
            if (!parsed.words.is(letter) || !runtime.resolve_axis_word(channel, letter, axis)) continue;
            state.targets[axis] = units_to_counts_for_axis(state, axis, parsed.words.get(letter), false) + work_offset_counts(state, letter, axis) +
                                  state.g92_offset[i] + tool_length_counts(state, letter);
            r.known |= 1ull << axis;
            r.lost &= ~(1ull << axis);
        }
        runtime.refresh_tip(channel);
    }
}

static bool dry_line(Runtime::ChannelState& state, Runtime& runtime, size_t channel, const ParsedLine& parsed) noexcept {
    auto& r = state.restore;
    if (parsed.call >= 0) { dry_probing(state, runtime, channel, parsed); return true; }
    if (parsed.css == 0 && state.css && state.table_on) state.table_told = table_speed(state, runtime, channel, true);
    apply_modes(state, runtime, channel, parsed);
    // M5, M9 and some of the machine's own come after the motion.
    const auto late = [](long mc) { return mc == 5 || mc == 9 || mc == 62 || mc == 63 || runs_after(mc); };
    bool rest = true;
    for (uint8_t mi = 0; mi < parsed.m_code_count && rest; ++mi) {
        if (!late(parsed.m_codes[mi]) && !dry_code(state, runtime, channel, parsed, parsed.m_codes[mi], rest)) return false;
    }
    unsigned words = 0;
    for (unsigned i = 0; i < 6; ++i) words |= parsed.axis_words[i] ? 1u << i : 0u;
    const uint64_t named = axes_of(runtime, channel, words);
    if (!rest) return true;

    if (parsed.g92_cancel) {
        for (auto& shift : state.g92_offset) shift = 0;
    } else if (parsed.g92_set) {
        if ((named & ~r.known) != 0) { set_fault(state, "G92: where the axis stood is not known"); return false; }
        shift_zero(state, runtime, channel, parsed);
    } else if (parsed.home) {
        if (!go_home(state, runtime, channel, parsed, true)) return false;
        const uint64_t at = words == 0 ? axes_of(runtime, channel, state.table_on ? kAll & ~kC : kAll) : named;
        r.known |= at;
        r.lost &= ~at;
    } else if (!parsed.dwell) {
        const uint64_t before = r.known;
        // Where a G91 move from an unknown place ends is unknown as well.
        if (state.absolute || parsed.machine_coordinates) {
            r.known |= named;
            r.lost &= ~named;
        } else if (const uint64_t from_nowhere = named & ~r.known; from_nowhere != 0) {
            if (r.lost == 0) r.lost_line = state.line;
            r.lost |= from_nowhere;
        }
        if (state.canned_cycle != 0 && (words != 0 || parsed.has_r)) {
            // The Z word is the bottom of the hole. It ends above, where it began or at R.
            if (!plan_canned_cycle(state, runtime, channel, parsed)) return false;
            auto& cy = state.cycle;
            if (cy.has_x) state.targets[cy.x_axis] = cy.target_x;
            if (cy.has_y) state.targets[cy.y_axis] = cy.target_y;
            state.targets[cy.z_axis] = cy.retract_to_r ? cy.r_plane_z : cy.initial_z;
            if (!cy.retract_to_r && (before >> cy.z_axis & 1u) == 0) r.known &= ~(1ull << cy.z_axis);
            cy = Runtime::ChannelState::CycleState{};
            runtime.refresh_tip(channel);
        } else {
            int32_t targets[motion::MAX_AXES]{};
            int32_t tip[3]{};
            uint64_t mask = 0;
            if (resolve_targets(state, runtime, channel, parsed, targets, mask, tip)) {
                for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) state.targets[ax] = targets[ax];
                for (size_t i = 0; i < 3; ++i) state.tool_tip_pos[i] = tip[i];
                if (parsed.machine_coordinates) runtime.refresh_tip(channel);
            }
        }
    }
    uint8_t z = 0;
    if (runtime.resolve_axis_word(channel, 'Z', z) && (r.known >> z & 1u) != 0 && state.targets[z] > r.highest) r.highest = state.targets[z];
    for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) {
        if (late(parsed.m_codes[mi]) && !dry_code(state, runtime, channel, parsed, parsed.m_codes[mi], rest)) return false;
    }
    return true;
}

bool Runtime::scan_to(size_t channel, size_t target_line, size_t max_lines) noexcept {
    auto& state = channels_[channel];
    const auto* program = programs::g_store.loaded_program(channel);
    const auto fail = [&](const char* why) {
        if (why) set_fault(state, why);
        rewind(channel);
        return true;
    };
    if (!program) return fail("no program loaded");
    while (state.line + 1 < target_line && state.text_offset < program->text_size) {
        if (max_lines-- == 0) return false;
        char line[kLineSize];
        size_t next_offset = state.text_offset;
        switch (stream::g_readers[channel].line(state.text_offset, line, sizeof(line), next_offset)) {
            case stream::Got::Line: break;
            case stream::Got::Wait: return false;
            case stream::Got::Failed: return fail("the program file cannot be read");
        }
        state.text_offset = next_offset;
        ++state.line;

        ParsedLine parsed{};
        if (!parse_line(line, parsed)) continue;
        check_line(*this, channel, parsed);
        if (parsed.error[0]) return fail(parsed.error);
        if (parsed.contour_code != 0) {
            if (const char* wrong = set_contour(state, parsed)) return fail(wrong);
            continue;
        }
        if (!dry_line(state, *this, channel, parsed)) return fail(nullptr);
    }
    if (state.text_offset >= program->text_size) return fail("the program has no such line");
    return finish_scan(channel);
}

// The state at the line is known: keep what the machine has to be brought to.
bool Runtime::finish_scan(size_t channel) noexcept {
    auto& state = channels_[channel];
    auto& r = state.restore;
    char why[48]{};
    const uint64_t all = axes_of(*this, channel, kAll);
    if (state.gear.on) {
        kernel::util::k_snprintf(why, sizeof(why), "inside gear cutting: start at line %lu", static_cast<unsigned long>(r.gear_line));
    } else if (r.probe_line != 0) {
        kernel::util::k_snprintf(why, sizeof(why), "the probe is on: start at line %lu", static_cast<unsigned long>(r.probe_line));
    } else if (r.lost != 0) {
        char letter = '?';
        for (unsigned i = 6; i-- > 0;) if ((axes_of(*this, channel, 1u << i) & r.lost) != 0) letter = "XYZABC"[i];
        kernel::util::k_snprintf(why, sizeof(why), "%c: G91 in line %lu from an unknown place", letter, static_cast<unsigned long>(r.lost_line));
    } else if (state.tcp_active && r.known != 0 && (all & ~r.known) != 0) {
        // The tip's place depends on every axis.
        char letter = '?';
        for (unsigned i = 6; i-- > 0;) if ((axes_of(*this, channel, 1u << i) & ~r.known) != 0) letter = "XYZABC"[i];
        kernel::util::k_snprintf(why, sizeof(why), "G43.4 is on and %c was never placed", letter);
    }
    if (why[0]) {
        set_fault(state, why);
        rewind(channel);
        return true;
    }
    set_aside(state, false, false, false);
    r.whole = true;
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        r.to[i] = state.targets[i];
        state.targets[i] = motion::g_motion.axis(i).actual_pos.load(std::memory_order_relaxed);
    }
    refresh_tip(channel);
    // Nothing of it is on yet.
    state.spindle = r.s_word;
    state.spindle_on = false;
    state.table_rpm = state.table_told = 0;
    state.table_on = state.css = state.coolant_mist = state.coolant_flood = false;
    // text_offset now points at target_line; the next line taken is that one.
    state.block = state.line;
    state.scan_target = 0;
    state.state = State::Ready;
    return true;
}

size_t Runtime::stopped_line(size_t channel) const noexcept {
    if (channel >= programs::MAX_CHANNELS || executing(channel)) return 0;
    const auto& ch = channels_[channel];
    return ch.program_index == programs::g_store.selected(channel) && !in_mdi(channel) ? ch.stopped_line : 0;
}

bool Runtime::restart_blocked(size_t channel, char* why, size_t size) const noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    const auto& r = channels_[channel].restore;
    if (!r.ready || !r.whole) return false;
    for (uint8_t i = 0; i < r.output_count; ++i) {
        const auto& out = r.outputs[i];
        bool on = false;
        if (!out.by_hand || (automation::signals::get_named_signal_bool(out.name, on) && on == out.on)) continue;
        kernel::util::k_snprintf(why, size, "do M%u first: %s is %s", static_cast<unsigned>(out.code), out.name, on ? "on" : "off");
        return true;
    }
    const auto& changer = machine::toolchanger::g_service;
    if (r.tool_known && changer.present() && !changer.known()) {
        kernel::util::k_snprintf(why, size, "say which tool is in the spindle first");
        return true;
    }
    return false;
}

// The last of the way down is slow: the tool may be in a pocket, or against the work.
static constexpr int32_t kSlowWay = um(10'000);
static constexpr double kSlowMmMin = 500.0;

// One step of it. True when everything is as the program expects it; it can also end in
// a fault.
static bool bring_back(Runtime::ChannelState& state, Runtime& runtime, size_t channel) noexcept {
    using Step = Restore::Step;
    auto& r = state.restore;
    auto& m = motion::g_motion;
    char why[48];
    // In HOLD this is false, so nothing new begins.
    if (!runtime.channel_motion_complete(channel)) return false;
    const uint64_t now = [] { auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr; return t ? t->get_system_time_us() : 0ull; }();
    const auto next = [&](Step step) { r.step = step; r.asked = false; r.next = 0; r.until_us = 0; return false; };
    const auto refuse = [&](const char* text) {
        kernel::util::k_snprintf(why, sizeof(why), "restart: %s", text);
        set_fault(state, why);
        return false;
    };
    // The program's G95 and M49 are not for this.
    const auto go = [&](uint64_t mask, const int32_t* to, double seconds) {
        const bool rev = state.per_rev, knob = state.override_active;
        state.per_rev = false;
        state.override_active = true;
        const bool ok = queue_move(state, channel, mask, to, seconds <= 0.0, seconds);
        state.per_rev = rev;
        state.override_active = knob;
        return ok;
    };
    int32_t to[motion::MAX_AXES];
    const uint64_t z_bit = axes_of(runtime, channel, kZ);
    uint8_t z = 0;
    (void)runtime.resolve_axis_word(channel, 'Z', z);
    const int spindle = spindle_axis(), table = table_axis();
    auto& ring = machine::spindlelock::g_service;

    switch (r.step) {
        case Step::Up: {
            if (!r.whole) return next(Step::Turn);
            if (!offsets::g_service.select_work(state.active_work)) return refuse("invalid work offset");
            // Left on by the operator, perhaps.
            if (spindle >= 0 && !m.spindle_held(static_cast<size_t>(spindle))) (void)m.set_axis_velocity(static_cast<size_t>(spindle), 0, state.run_epoch);
            runtime.take_positions(channel);
            for (size_t i = 0; i < motion::MAX_AXES; ++i) to[i] = state.targets[i];
            if (z_bit != 0) {
                const auto& a = m.axis(z);
                const auto& changer = machine::toolpods::g_service.changer();
                int32_t high = changer.used ? round_to_i32(static_cast<double>(changer.z_safe) * motion::COUNTS_PER_UNIT)
                             : a.sw_limits_active ? a.sw_limit_pos_counts : r.highest;
                if (high > to[z]) {
                    to[z] = high;
                    if (!go(z_bit, to, 0.0)) return false;
                }
            }
            return next(Step::Tool);
        }
        case Step::Tool: {
            auto& c = machine::toolchanger::g_service;
            if (!r.tool_known) return next(Step::Outputs);
            if (!c.present()) {
                (void)offsets::g_service.select_tool(static_cast<size_t>(r.tool - 1));
                return next(Step::Outputs);
            }
            if (!r.asked) {
                r.asked = true;
                if (const char* wrong = c.start(r.tool)) {
                    kernel::util::k_snprintf(why, sizeof(why), "T%u M6: %s", static_cast<unsigned>(r.tool), wrong);
                    set_fault(state, why);
                }
                return false;
            }
            if (c.state() == machine::toolchanger::State::Working) return false;
            if (c.state() == machine::toolchanger::State::Stopped) {
                kernel::util::k_snprintf(why, sizeof(why), "M6: %s", c.problem());
                set_fault(state, why);
                return false;
            }
            return next(Step::Outputs);
        }
        case Step::Outputs: {
            if (r.next >= r.output_count) return next(Step::Over);
            const auto& out = r.outputs[r.next];
            bool on = false;
            if (!r.asked) {
                if (out.by_hand || (automation::signals::get_named_signal_bool(out.name, on) && on == out.on)) { ++r.next; return false; }
                if (!automation::signals::set_named_signal_bool(out.name, out.on)) {
                    kernel::util::k_snprintf(why, sizeof(why), "M%u: output not switched", static_cast<unsigned>(out.code));
                    set_fault(state, why);
                    return false;
                }
                r.asked = true;
            }
            machine::mcodes::Def def{};
            if (machine::mcodes::g_service.find(out.code, def) && def.wait[0]) {
                if (r.until_us == 0) r.until_us = now + def.timeout_ms * 1000ull;
                if (!automation::signals::get_named_signal_bool(def.wait, on) || on != def.wait_value) {
                    if (now < r.until_us) return false;
                    kernel::util::k_snprintf(why, sizeof(why), "M%u: no %s", static_cast<unsigned>(out.code), def.wait);
                    set_fault(state, why);
                    return false;
                }
            }
            r.asked = false;
            r.until_us = 0;
            ++r.next;
            return false;
        }
        case Step::Over: {
            // Above everything: the table first turns back into an axis if it was a spindle.
            if (table >= 0 && m.turning(static_cast<size_t>(table))) return false;
            runtime.take_positions(channel);
            for (size_t i = 0; i < motion::MAX_AXES; ++i) to[i] = state.targets[i];
            const uint64_t mask = r.known & ~z_bit & axes_of(runtime, channel, kAll);
            bool any = false;
            for (size_t i = 0; i < motion::MAX_AXES; ++i) {
                if ((mask >> i & 1u) == 0) continue;
                any = any || r.to[i] != to[i];
                to[i] = r.to[i];
            }
            if (any && !go(mask, to, 0.0)) return false;
            return next(Step::Lock);
        }
        case Step::Lock: {
            if (!r.asked) { ring.begin(); r.asked = true; }
            const auto got = r.ring ? ring.hold(state.lock_mdeg, state.run_epoch) : ring.lift();
            if (got == machine::spindlelock::Got::Failed) spindle_lock_fault(state, r.ring ? "M19" : "M18");
            if (got != machine::spindlelock::Got::Done) return false;
            // M6 leaves it turned to the changer's angle, held by the motor.
            if (!r.ring && state.lock_mdeg >= 0 && r.spindle == 0 && spindle >= 0 && m.axis(static_cast<size_t>(spindle)).turn.steps != 0) {
                if (int32_t at = -1; !m.oriented(static_cast<size_t>(spindle), &at) || at != state.lock_mdeg) {
                    if (!m.axis(static_cast<size_t>(spindle)).turn.aligning) (void)m.orient(static_cast<size_t>(spindle), state.lock_mdeg, state.run_epoch);
                    return false;
                }
            }
            return next(Step::Turn);
        }
        case Step::Turn:
            state.spindle = r.s_word;
            state.spindle_on = r.spindle != 0;
            if (r.spindle != 0) {
                if (machine::toolchanger::g_service.clamp_open()) return refuse("the tool is not clamped");
                if (!start_spindle(state, channel)) return refuse("the spindle does not start");
            }
            if (r.table && (table < 0 || !m.set_turning(static_cast<size_t>(table), true))) return refuse("the table is not ready");
            return next(Step::Table);
        case Step::Table:
            if (r.table) {
                if (!m.turning(static_cast<size_t>(table))) return false;
                state.table_on = true;                 // drive_table() starts it
                state.table_told = 0;
                state.table_rpm = r.table_rpm;
                state.css = r.css;
            }
            return next(Step::Speed);
        case Step::Speed: {
            if (r.spindle != 0) {
                const auto& s = m.axis(static_cast<size_t>(spindle));
                if (s.target_velocity != s.velocity_goal) return false;
            }
            if (r.table) {
                const int32_t off = m.axis(static_cast<size_t>(table)).target_velocity - state.table_told;
                if (state.table_told != 0 ? off > 1 || off < -1 : table_speed(state, runtime, channel) != 0) return false;
            }
            return next(Step::Coolant);
        }
        case Step::Coolant:
            if ((r.mist || r.flood) && machine::toolchanger::g_service.present() &&
                !machine::toolchanger::g_service.screen_shut())
                return refuse("close the front screen before restoring coolant");
            state.coolant_mist = r.mist;
            state.coolant_flood = r.flood;
            if (r.whole || r.mist) (void)automation::signals::set_named_signal_bool("coolant_mist", r.mist);
            if (r.whole || r.flood) (void)automation::signals::set_named_signal_bool("coolant_flood", r.flood);
            return next(r.whole ? Step::Down : Step::Done);
        case Step::Down:
        case Step::Last: {
            const bool last = r.step == Step::Last;
            if ((r.known & z_bit) == 0) return next(Step::Done);
            for (size_t i = 0; i < motion::MAX_AXES; ++i) to[i] = state.targets[i];
            const int64_t way = static_cast<int64_t>(state.targets[z]) - r.to[z];
            to[z] = !last && way > kSlowWay ? r.to[z] + kSlowWay : r.to[z];
            if (way != 0 && (last || way < 0 || way > kSlowWay)) {
                const double mm = static_cast<double>(way) / motion::COUNTS_PER_UNIT;
                if (!go(z_bit, to, last ? mm * 60.0 / kSlowMmMin : 0.0)) return false;
            }
            return next(last ? Step::Done : Step::Last);
        }
        case Step::Done:
            break;
    }
    r = Restore{};
    return true;
}


bool Runtime::tick_channel(size_t channel) noexcept {
    auto& state = channels_[channel];
    if (state.state == State::Idle || state.state == State::Complete || state.state == State::Fault) return true;
    if (state.scan_target != 0) return true;

#ifndef __wasm__
    if (state.gear.on && state.gear.hob) {
        if (const char* why = hob_ready(state, channel)) {
            motion::g_motion.stop_all();
            set_fault(state, why);
            return false;
        }
    }
#endif
    // A faulted axis has dropped the moves; the program cannot go on.
    if (state.state != State::Ready && channel < motion::g_motion.channel_count() &&
        motion::g_motion.channel(channel).state == motion::ChannelState::Fault) {
        state.line = state.cut_line;
        set_fault(state, "axis or sync fault");
        rewind(channel);
        return false;
    }

    if (state.state == State::WaitingBarrier) {
        if (channel < motion::g_motion.channel_count() &&
            motion::g_motion.channel(channel).state == motion::ChannelState::Running) {
            state.state = State::Running;
        }
        return true;
    }
    if (state.state == State::WaitingMacro) {
        char why[48];
        if (state.wait_signal[0]) {
            bool value = false;
            if (automation::signals::get_named_signal_bool(state.wait_signal, value) && value == state.wait_value) {
                state.wait_signal[0] = '\0';
                state.state = State::Running;
            } else if (now_us() >= state.wait_until_us) {
                kernel::util::k_snprintf(why, sizeof(why), "M%u: no %s", static_cast<unsigned>(state.wait_code), state.wait_signal);
                set_fault(state, why);
                return false;
            }
            return true;
        }
        if (state.wait_for != ChannelState::For::Macro) {
            if (waited(state, *this, channel)) state.state = State::Running;
            return state.state != State::Fault;
        }
        if (macros::g_runtime.channel_fault(channel)) {
            const char* said = macros::g_runtime.channel_state(channel).message;
            kernel::util::k_snprintf(why, sizeof(why), "M%u: %s", static_cast<unsigned>(state.wait_code), said[0] ? said : "macro fault");
            set_fault(state, why);
            return false;
        }
        if (macros::g_runtime.channel_done(channel)) {
            take_positions(channel);
            state.state = State::Running;
        }
        return true;
    }
    if (state.state == State::Dwell) {
        if (now_us() >= state.dwell_until_us) state.state = State::Running;
        return true;
    }
    if (state.state == State::Ready || state.state == State::Paused) return true;
    const uint16_t completed = motion::g_motion.channel_completed_block_id(channel);
    if (state.pending_outputs_count > 0) {
        const bool fully_complete = channel_motion_complete(channel);
        uint8_t kept = 0;
        for (uint8_t k = 0; k < state.pending_outputs_count; ++k) {
            auto& slot = state.pending_outputs[k];
            if (!slot.used) continue;
            const bool gate_passed =
                (slot.gate_block_id == 0) ? fully_complete
                                          : (completed != 0 && !motion::g_motion.path_block_pending(slot.gate_block_id) &&
                                             static_cast<int16_t>(completed - slot.gate_block_id) >= 0);
            if (gate_passed) {
                (void)automation::signals::set_named_signal_bool(slot.name, slot.on);
                slot.used = false;
                continue;
            }
            if (kept != k) state.pending_outputs[kept] = slot;
            ++kept;
        }
        state.pending_outputs_count = kept;
    }
    if (state.fault_pending) {
        if (channel_motion_complete(channel)) state.state = State::Fault;
        return true;
    }
    if (state.exact_stop ? !channel_motion_complete(channel) : !channel_settled(channel)) return true;
    if (state.gear.cutting) return advance_skiving(state, channel, now_us());
    if (state.cycle.active) {
        if (!channel_motion_complete(channel)) return true;
        if (!advance_canned_cycle(state, channel, now_us())) {
            return false;
        }
        return true;
    }
    if (state.sweep.active) {
        for (size_t n = 0; n < kMovesPerTick && state.sweep.active && channel_settled(channel); ++n) {
            if (!advance_sweep(state, *this, channel)) return false;
        }
        return true;
    }

    // What the last line wanted done after its motion.
    if (state.next_m == 0 && (state.off_after != 0 || state.coolant_off_after || state.after_count != 0 || state.pausing || state.ending)) {
        if (!channel_motion_complete(channel) || state.pending_outputs_count > 0) return true;
        // A program ends with nothing turning; a line of MDI does not end anything.
        if (state.ending && !in_mdi(channel)) state.off_after = 3;
        // M0: everything off, so that the door can be opened. CYCLE START switches on
        // again what is on now.
        if (state.pausing && !state.restore.ready) {
            set_aside(state, (state.off_after & 1u) != 0, (state.off_after & 2u) != 0, state.coolant_off_after);
            state.off_after = 3;
            state.coolant_off_after = true;
        }
        if ((state.off_after & 1u) != 0) stop_spindle(state);
        const bool table_off = (state.off_after & 2u) != 0 && state.table_on;
        state.off_after = 0;
        if (state.coolant_off_after) {
            state.coolant_mist = false;
            state.coolant_flood = false;
            (void)automation::signals::set_named_signal_bool("coolant_mist", false);
            (void)automation::signals::set_named_signal_bool("coolant_flood", false);
        }
        state.coolant_off_after = false;
        if (table_off) {
            (void)motion::g_motion.set_axis_velocity(static_cast<size_t>(table_axis()), 0, state.run_epoch);
            state.wait_for = ChannelState::For::TableOff;
            state.state = State::WaitingMacro;
            return true;
        }
        while (state.after_count != 0) {
            const long mc = state.after_codes[0];
            --state.after_count;
            for (uint8_t i = 0; i < state.after_count; ++i) state.after_codes[i] = state.after_codes[i + 1];
            if (!run_machine_code(state, channel, mc, now_us())) return false;
            if (state.state != State::Running) return true;
        }
        if (state.pausing) {
            state.pausing = false;
            state.state = State::Paused;
            return true;
        }
        if (state.ending) {
            // The next start reads the program from the top again.
            rewind(channel);
            state.state = State::Complete;
        }
        return true;
    }

    const auto* program = programs::g_store.loaded_program(channel);
    if (!program || !program->loaded) {
        set_fault(state, "no program loaded");
        return false;
    }
    if (state.text_offset >= program->text_size) {
        state.ending = true;
        return true;
    }

    // An M-code that has to wait leaves the rest of its line for afterwards.
    static ParsedLine lines[programs::MAX_CHANNELS];
    ParsedLine& parsed = lines[channel];
    const uint8_t first_m = state.next_m;
    state.next_m = 0;
    if (first_m == 0) {
        const Took took = take_line(state, *this, channel, parsed);
        if (took != Took::Line) return took == Took::Nothing;
    }
    if (parsed.call >= 0) {
        if (const char* wrong = begin_probing(state, *this, channel, parsed)) {
            char text[96];
            kernel::util::k_snprintf(text, sizeof(text), "P%ld: %s", parsed.call, wrong);
            set_fault(state, text);
            return false;
        }
        state.wait_for = ChannelState::For::Probe;
        state.state = State::WaitingMacro;
        return true;
    }

    // Execute all M-codes on this line in order. Non-blocking M-codes (M3/4/5,
    // M6, M7/8/9, M10/11, M48/49, M62-65) do NOT suppress motion words on the
    // same block (e.g. `M3 S1200 M8 G0 X10`). M5, M9 and the program end come
    // after the block's own motion: a cut must not finish with a dead spindle.
    for (uint8_t mi = first_m; mi < parsed.m_code_count; ++mi) {
        const long mc = parsed.m_codes[mi];
        if (mc == 2 || mc == 30) {
            state.ending = true;
            continue;
        }
        if (mc == 0 || mc == 1) {
            if (mc == 1 && !optional_stop()) continue;
            if (in_mdi(channel)) { state.ending = true; continue; }      // a line of its own
            if (state.gear.on) { set_fault(state, "M0: the table is locked (M88 first)"); return false; }
            state.pausing = true;
            continue;
        }
        if (mc == 5) { state.off_after |= parsed.p_word == 1 ? 1u : parsed.p_word == 2 ? 2u : 3u; continue; }
        const auto wait = [&](ChannelState::For what) {
            state.wait_for = what;
            state.state = State::WaitingMacro;
            state.next_m = static_cast<uint8_t>(mi + 1);
            return true;
        };
        const auto refuse = [&](const char* what, const char* why) {
            char text[48];
            kernel::util::k_snprintf(text, sizeof(text), "%s: %s", what, why);
            set_fault(state, text);
            return false;
        };
        if (state.gear.on && (mc == 3 || mc == 4 || mc == 6 || mc == 18 || mc == 19 || mc == 37 || mc == 38 || mc == 81 || mc == 86)) {
            char name[8];
            kernel::util::k_snprintf(name, sizeof(name), "M%ld", mc);
            return refuse(name, "the table is locked (M88 first)");
        }
        if (mc == 85) {
            // M19 alone can be orientation-only on a machine without a ring.
            // A stationary shaping tool requires a positively confirmed coupling.
            int32_t at = -1;
            auto& ring = machine::spindlelock::g_service;
            // P1 is a simulator-only setup guard before any machine motion.
            // It never grants permission to cut. Plain M85 checks every stroke.
            if (parsed.p_word == 1) {
#if defined(__wasm__)
                if (ring.present()) continue;
#endif
                return refuse("M85", "virtual button demo only");
            }
            if (state.table_on || state.gear.on || state.spindle_on || state.lock_mdeg < 0 ||
                !ring.present() || !ring.locked(&at) || at != state.lock_mdeg)
                return refuse("M85", "confirmed spindle lock required (M19)");
            continue;
        }
        if (mc == 81 || mc == 86) {
            if (state.table_on) return refuse("M86", "the table is turning (M5 first)");
            if (const char* wrong = begin_gear(state, *this, channel, parsed, mc == 81)) return refuse(mc == 81 ? "M81" : "M86", wrong);
            (void)motion::g_motion.set_axis_velocity(static_cast<size_t>(spindle_axis()), 0, state.run_epoch);
            state.spindle = 0;
            state.spindle_on = false;
            state.lock_mdeg = -1;
            state.state = State::WaitingMacro;
            state.wait_for = ChannelState::For::GearLock;
            state.next_m = 0;
            machine::spindlelock::g_service.begin();
            return true;
        }
        if (mc == 82 || mc == 87) {
            if (!state.gear.on || state.gear.hob != (mc == 82))
                return mc == 82 ? refuse("M82", "M81 first") : refuse("M87", "M86 first");
            const char* wrong = begin_skiving(state, channel, parsed);
            if (!wrong) return true;
            return wrong[0] ? refuse(mc == 82 ? "M82" : "M87", wrong) : false;
        }
        if (mc == 83 || mc == 88) {
            if (!state.gear.on) continue;
            if (state.gear.hob != (mc == 83)) return refuse("release", state.gear.hob ? "use M83" : "use M88");
            stop_spindle(state);
            return wait(ChannelState::For::TableOff);
        }
        if (mc == 19) {
            const int axis = spindle_axis();
            const uint16_t steps = axis < 0 ? 0 : motion::g_motion.axis(static_cast<size_t>(axis)).turn.steps;
            if (steps == 0) return refuse("M19", "this spindle cannot be locked");
            const int32_t at = lock_angle(state, parsed);
            if (static_cast<int64_t>(at) * steps % 360'000 != 0) {
                char text[48];
                kernel::util::k_snprintf(text, sizeof(text), "M19: R must be a multiple of %.1f", 360.0 / steps);
                set_fault(state, text);
                return false;
            }
            (void)motion::g_motion.set_axis_velocity(static_cast<size_t>(axis), 0, state.run_epoch);
            state.spindle = 0;
            state.spindle_on = false;
            state.lock_mdeg = at;
            machine::spindlelock::g_service.begin();
            return wait(ChannelState::For::Lock);
        }
        if (mc == 18) {
            if (state.table_on) return refuse("M18", "the table is turning (M5 first)");
            state.lock_mdeg = -1;
            machine::spindlelock::g_service.begin();
            return wait(ChannelState::For::Unlock);
        }
        if (mc == 37 || mc == 38) {
            auto& setter = machine::toolsetter::g_service;
            using machine::toolsetter::Job;
            const char* name = mc == 38 ? "M38" : "M37";
            const long p = parsed.p_word < 0 ? 0 : parsed.p_word;
            if (p > 7 || (mc == 38 && p == 5)) return refuse(name, mc == 38 ? "P is 0 to 4, 6 or 7" : "P is 0 to 7");
            if (parsed.has_q && parsed.q_float < 0) return refuse(name, "Q must not be negative");
            const size_t row = parsed.h_word > 0 ? static_cast<size_t>(parsed.h_word - 1) : state.active_tool;
            const char* wrong = setter.start(row, static_cast<Job>(p), mc == 38, parsed.has_q ? static_cast<float>(parsed.q_float) : 0.0f);
            if (wrong) return refuse(name, wrong);
            state.spindle = 0;                 // it is stopped afterwards
            return wait(ChannelState::For::Setter);
        }
        if (mc == 9) { state.coolant_off_after = true; continue; }
        if (mc == 6 && state.table_on) return refuse("M6", "the table is turning (M5 first)");
        if (mc == 6 && machine::toolchanger::g_service.present()) {
            const uint16_t want = state.pending_none ? 0 : static_cast<uint16_t>(state.pending_tool + 1u);
            char name[16];
            kernel::util::k_snprintf(name, sizeof(name), "T%u M6", static_cast<unsigned>(want));
            if (const char* wrong = machine::toolchanger::g_service.start(want)) return refuse(name, wrong);
            if (want != 0) state.active_tool = state.length_tool = state.pending_tool;
            else state.tool_length_active = false;
            if (!machine::toolchanger::g_service.busy()) {                // it is in the spindle, which goes on as it was
                if (state.tool_length_active) apply_tool_length(channel);
                continue;
            }
            // M6 with a real exchange cancels flood and mist before approach.
            // A following cut must request M7/M8 again, as after M9.
            state.coolant_flood = state.coolant_mist = false;
            (void)automation::signals::set_named_signal_bool("coolant_flood", false);
            (void)automation::signals::set_named_signal_bool("coolant_mist", false);
            state.spindle = 0;
            state.spindle_on = false;
            return wait(ChannelState::For::Changer);
        }
        if (mc == 6) {
            if (!offsets::g_service.select_tool(state.pending_tool)) {
                set_fault(state, "tool select failed");
                return false;
            }
            state.active_tool = state.pending_tool;
            if (state.tool_length_active) {
                state.length_tool = state.active_tool;
                apply_tool_length(channel);
            }
            continue;
        }
        if ((mc == 7 || mc == 8) && machine::toolchanger::g_service.present() &&
            !machine::toolchanger::g_service.screen_shut())
            return refuse(mc == 7 ? "M7" : "M8", "close the front screen first");
        if (mc == 7) {
            state.coolant_mist = true;
            (void)automation::signals::set_named_signal_bool("coolant_mist", true);
            continue;
        }
        if (mc == 8) {
            state.coolant_flood = true;
            (void)automation::signals::set_named_signal_bool("coolant_flood", true);
            continue;
        }
        if (mc == 10) {
            (void)automation::signals::set_named_signal_bool("chuck_clamp", true);
            continue;
        }
        if (mc == 11) {
            (void)automation::signals::set_named_signal_bool("chuck_clamp", false);
            continue;
        }
        if (mc == 62 || mc == 63 || mc == 64 || mc == 65) {
            const uint32_t idx = static_cast<uint32_t>(parsed.p_word);
            char name[16];
            if (!automation::signals::aux_dout_signal_name(idx, name, sizeof(name))) continue;
            const bool on = (mc == 62 || mc == 64);
            const bool sync_to_motion_end = (mc == 62 || mc == 63);
            if (sync_to_motion_end) {
                if (state.pending_outputs_count < ChannelState::MAX_PENDING_OUTPUTS) {
                    auto& slot = state.pending_outputs[state.pending_outputs_count];
                    kernel::util::safe_strcpy(slot.name, name, sizeof(slot.name));
                    slot.on = on;
                    slot.used = true;
                    slot.gate_block_id = state.last_dispatched_block_id;
                    ++state.pending_outputs_count;
                }
            } else {
                (void)automation::signals::set_named_signal_bool(name, on);
            }
            continue;
        }
        if (mc == 3 || mc == 4) {
            if (ethercat::g_master_a.is_deadline_faulted() ||
                ethercat::g_master_b.is_deadline_faulted()) {
                continue;
            }
            if (parsed.p_word == 2) {
                const int table = table_axis();
                if (table < 0) return refuse("M3 P2", "this table cannot turn");
                if (state.tcp_active) return refuse("M3 P2", "not with G43.4");
                const double want = parsed.set_spindle ? parsed.s_word : state.css ? state.css_speed : state.table_rpm;
                const double size = want < 0.0 ? -want : want;
                if (size <= 0.0) return refuse("M3 P2", "no speed (S)");
                const int32_t top = motion::g_motion.axis(static_cast<size_t>(table)).turn.max_rpm;
                if (!state.css && size > top) {
                    char text[48];
                    kernel::util::k_snprintf(text, sizeof(text), "the table turns at %ld rpm at most", static_cast<long>(top));
                    set_fault(state, text);
                    return false;
                }
                // With G96 only the sign counts.
                state.table_rpm = round_to_i32(state.css ? 1.0 : size) * (mc == 4 ? -1 : 1);
                if (state.table_on) return wait(ChannelState::For::TableSpeed);
                if (!motion::g_motion.set_turning(static_cast<size_t>(table), true)) return refuse("M3 P2", "the table is not ready");
                return wait(ChannelState::For::TableOn);
            }
            if (turning_tool(state)) return refuse(mc == 4 ? "M4" : "M3", "not with a turning tool");
            if (machine::toolpods::g_service.probe().used && machine::workprobe::Service::is_probe(state.active_tool)) return refuse(mc == 4 ? "M4" : "M3", "the probe must not turn");
            if (machine::toolchanger::g_service.clamp_open()) return refuse(mc == 4 ? "M4" : "M3", "the tool is not clamped");
            state.lock_mdeg = -1;
            if (spindle_axis() >= 0) {
                int32_t speed = parsed.set_spindle ? parsed.spindle : state.spindle;
                if (speed < 0) speed = -speed;
                state.spindle = (mc == 4) ? -speed : speed;
                state.spindle_on = speed != 0;
                machine::spindlelock::g_service.begin();
                if (speed != 0 && machine::spindlelock::g_service.lift() != machine::spindlelock::Got::Done) return wait(ChannelState::For::SpindleOn);
                (void)start_spindle(state, channel);
            }
            continue;
        }
        if (mc == 48) { state.override_active = true;  continue; }
        if (mc == 49) { state.override_active = false; continue; }
        if (mc == 100 || mc == 110 || mc == 200 || (mc >= 101 && mc <= 109)) {
            const uint16_t default_token = static_cast<uint16_t>(
                (mc * 1000l + static_cast<long>(state.line)) & 0xFFFF);
            const uint16_t token = static_cast<uint16_t>(
                parsed.p_word >= 0 ? parsed.p_word : default_token);
            const uint8_t mask = static_cast<uint8_t>(parsed.q_word >= 0 ? parsed.q_word : 0x3);
            const bool ok = motion::g_motion.arrive_at_barrier(channel, token, mask, motion::um(10), 3, 20000, state.run_epoch);
            if (!ok) {
                set_fault(state, "barrier arrive failed");
                return false;
            }
            state.barrier_token = token;
            state.barrier_mask = mask;
            state.state = State::WaitingBarrier;
            state.next_m = static_cast<uint8_t>(mi + 1);
            return true;
        }
        if (runs_after(mc)) {
            if (state.after_count < ParsedLine::MAX_MCODES_PER_LINE) state.after_codes[state.after_count++] = static_cast<uint16_t>(mc);
            continue;
        }
        if (!run_machine_code(state, channel, mc, now_us())) return false;
        if (state.state != State::Running) {
            state.next_m = static_cast<uint8_t>(mi + 1);
            return true;
        }
    }

    // S alone changes the speed of a spindle that turns.
    if (parsed.set_spindle && state.spindle_on && !state.css && !state.table_on && !parsed.scaling_off &&
        (state.off_after & 1u) == 0 && !start_spindle(state, channel)) {
        set_fault(state, "S: the spindle does not take it");
        return false;
    }

    if (parsed.g92_cancel) {
        for (int k = 0; k < 6; ++k) state.g92_offset[k] = 0;
        return true;
    }
    if (parsed.g92_set) {
        shift_zero(state, *this, channel, parsed);
        return true;
    }

    if (parsed.home) {
        return go_home(state, *this, channel, parsed, false);
    }

    if (parsed.dwell) {
        uint64_t dwell_us = 0;
        if (parsed.has_p && parsed.p_float > 0.0) {
            dwell_us = static_cast<uint64_t>(parsed.p_float * 1000.0);
        } else if (parsed.axis_words[0] && parsed.axis_values[0] > 0.0) {
            // RS-274 allows `G4 X<seconds>` as an alternate dwell specifier.
            dwell_us = static_cast<uint64_t>(parsed.axis_values[0] * 1'000'000.0);
        }
        state.dwell_until_us = now_us() + dwell_us;
        state.state = State::Dwell;
        return true;
    }

    const bool any_axis_word =
        parsed.axis_words[0] || parsed.axis_words[1] || parsed.axis_words[2] ||
        parsed.axis_words[3] || parsed.axis_words[4] || parsed.axis_words[5];

    if (state.canned_cycle != 0 && (any_axis_word || parsed.has_r)) {
        return plan_canned_cycle(state, *this, channel, parsed);
    }

    const bool is_arc_mode =
        (state.motion_mode == MotionMode::ArcCW || state.motion_mode == MotionMode::ArcCCW);
    const bool has_arc_words = parsed.has_i || parsed.has_j || parsed.has_k || parsed.has_r;
    if (any_axis_word || (is_arc_mode && has_arc_words)) {
        const bool ok = is_arc_mode
            ? plan_arc(state, *this, channel, parsed)
            : execute_axes(state, *this, channel, parsed);
        if (!ok) {
            if (state.state != State::Fault) set_fault(state, "motion execution failed");
            return false;
        }
    }
    return true;
}

void Runtime::tick() noexcept {
    enforce_interlock();
    machine::spindlelock::g_service.tick();
    machine::toolchanger::g_service.tick();
    machine::toollife::g_service.tick();
    machine::spindlehealth::g_service.tick();
    machine::toolsetter::g_service.tick();
    machine::workprobe::g_service.tick();
    machine::kincal::g_service.tick();
    // A program that was stopped leaves the table locked; it comes off at rest.
    if (motion::g_motion.sync_link().on.load(std::memory_order_acquire)) {
        bool wanted = false;
        for (size_t c = 0; c < programs::MAX_CHANNELS; ++c) wanted |= channels_[c].gear.on && executing(c);
        if (!wanted) (void)motion::g_motion.set_turning(static_cast<size_t>(table_axis()), false);
    }
    for (size_t channel = 0; channel < programs::MAX_CHANNELS; ++channel) {
        if (scanning(channel)) {
            // A few lines at a time: this thread also watches the door.
            kernel::core::ScopedLock scan_lock(scan_lock_);
            if (const size_t target = channels_[channel].scan_target) (void)scan_to(channel, target, 500);
        }
        const bool executing = this->executing(channel);
        auto& ch = channels_[channel];
        if ((ch.coolant_mist || ch.coolant_flood) && machine::toolchanger::g_service.present() &&
            !machine::toolchanger::g_service.screen_shut()) {
            ch.coolant_mist = ch.coolant_flood = false;
            (void)automation::signals::set_named_signal_bool("coolant_mist", false);
            (void)automation::signals::set_named_signal_bool("coolant_flood", false);
            if (executing) {
                motion::g_motion.stop_all();
                set_fault(ch, "coolant off: front screen shut feedback lost");
                continue;
            }
        }
        if (executing && halt_if_stopped(channel)) continue;
        if (executing && !motion::Kernel::cycle_permitted()) continue;
        if (executing) drive_table(channels_[channel], *this, channel);
        // Let a stop finish ramping before dispatching (a program started
        // right after RESET, or while a released jog slows down).
        if (executing && motion::g_motion.stop_active()) continue;
        auto& state = channels_[channel];
        const bool axis_fault = channel < motion::g_motion.channel_count() &&
            motion::g_motion.channel(channel).state == motion::ChannelState::Fault;
        uint32_t cut = 0;
        if (executing && !axis_fault) {
            state.cut_line = motion::g_motion.path_line(channel, cut) ? cut : state.line;
        }
        for (size_t n = 0; n < kMovesPerTick; ++n) {
            const size_t offset   = state.text_offset;
            const bool   sweeping = state.sweep.active;
            (void)tick_channel(channel);
            // The stop may have landed while the line above was dispatched.
            if (executing && halt_if_stopped(channel)) break;
            if (executing && state.state == State::Fault) {
                // Found while reading ahead: finish the good moves first.
                if (!axis_fault && !state.fault_pending && !channel_motion_complete(channel)) {
                    state.state = State::Running;
                    state.fault_pending = true;
                } else {
                    state.stopped_line = state.fault_line;
                    rewind(channel);     // never go on behind the bad line
                }
                break;
            }
            if (state.state != State::Running) break;
            if (state.text_offset == offset && (!sweeping || state.sweep.active)) break;
        }
    }
}

ChannelSnapshot Runtime::snapshot(size_t channel) const noexcept {
    ChannelSnapshot snap{};
    snap.channel = channel;
    if (channel >= programs::MAX_CHANNELS) return snap;
    const auto& st = channels_[channel];
    snap.state = st.state;
    snap.program_index = st.program_index;
    snap.line = executing(channel) ? st.cut_line : st.line;
    snap.block = st.block;
    snap.barrier_token = st.barrier_token;
    snap.barrier_mask = st.barrier_mask;
    snap.feed = st.feed;
    snap.spindle = st.spindle;
    snap.absolute = st.absolute;
    snap.motion_mode = st.motion_mode;
    snap.plane = st.plane;
    snap.inch_mode = st.inch_mode;
    snap.active_work = st.active_work;
    snap.active_tool = st.active_tool;
    snap.tool_length_active = st.tool_length_active;
    snap.table_on = st.table_on;
    snap.table_rpm = st.table_told;
    snap.css = st.css;
    snap.css_speed = static_cast<float>(st.css_speed);
    snap.rpm_limit = st.rpm_limit;
    snap.per_rev = st.per_rev;
    snap.feed_rate = static_cast<float>(st.feed_rate);
    snap.lock_mdeg = st.lock_mdeg;
    snap.tcp_active = st.tcp_active;
    snap.exact_stop = st.exact_stop;
    snap.canned_cycle = st.canned_cycle;
    snap.cutter_comp = st.cutter_comp;
    snap.coolant_mist = st.coolant_mist;
    snap.coolant_flood = st.coolant_flood;
    snap.halted = st.halted;
    snap.fault_line = st.fault_pending ? 0 : st.fault_line;
    snap.fault_reason = st.fault_pending ? "" : st.fault_reason;
    if (const auto* program = programs::g_store.loaded_program(channel)) snap.program_name = program->name;
    return snap;
}

void Runtime::thread_entry(void*) {
    for (;;) {
        g_runtime.tick();
        auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
        if (t) {
            const uint64_t target = t->get_system_time_us() + 1000ULL;
            t->wait_until_ns(target * 1000ULL);
        }
    }
}

namespace {

static bool wait_channel_complete_and_settled(size_t channel, uint64_t timeout_ms, State goal = State::Complete) noexcept {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    const uint64_t start_us = t ? t->get_system_time_us() : 0;
    const uint64_t limit_us = timeout_ms * 1000ULL;
    for (uint32_t iter = 0; iter < 30000; ++iter) {
        const auto snap = g_runtime.snapshot(channel);
        if (snap.state == State::Fault) return false;
        if (snap.state == goal) {
            bool all_idle = motion::g_motion.path_axes() == 0;
            if (channel < motion::g_motion.channel_count()) {
                const auto& ch = motion::g_motion.channel(channel);
                for (uint8_t i = 0; i < ch.axis_count; ++i) {
                    const uint8_t ax = ch.axis_indices[i];
                    if (motion::g_motion.axis(ax).mode == motion::Mode::Homing) { all_idle = false; break; }
                    if (motion::g_motion.axis_chain_count(ax) != 0) { all_idle = false; break; }
                    const auto st = motion::g_motion.axis(ax).traj_state;
                    if (st != motion::TrajState::Holding &&
                        st != motion::TrajState::Idle) {
                        all_idle = false;
                        break;
                    }
                }
            }
            if (all_idle) return true;
        }
        if (t) {
            const uint64_t now = t->get_system_time_us();
            if (now - start_us >= limit_us) return false;
            t->wait_until_ns((now + 2000ULL) * 1000ULL);
        } else {
            return false;
        }
    }
    return false;
}

static void wait_axes_settled(size_t channel, uint64_t timeout_ms) noexcept {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    const uint64_t start_us = t ? t->get_system_time_us() : 0;
    const uint64_t limit_us = timeout_ms * 1000ULL;
    for (uint32_t iter = 0; iter < 5000; ++iter) {
        bool all_idle = motion::g_motion.path_axes() == 0;
        if (channel < motion::g_motion.channel_count()) {
            const auto& ch = motion::g_motion.channel(channel);
            for (uint8_t i = 0; i < ch.axis_count; ++i) {
                const uint8_t ax = ch.axis_indices[i];
                if (motion::g_motion.axis_chain_count(ax) != 0) { all_idle = false; break; }
                const auto st = motion::g_motion.axis(ax).traj_state;
                if (st != motion::TrajState::Holding &&
                    st != motion::TrajState::Idle) {
                    all_idle = false;
                    break;
                }
            }
        }
        if (all_idle) return;
        if (t) {
            const uint64_t now = t->get_system_time_us();
            if (now - start_us >= limit_us) return;
            t->wait_until_ns((now + 2000ULL) * 1000ULL);
        } else {
            return;
        }
    }
}

static int32_t axis_actual(uint8_t ax) noexcept {
    return motion::g_motion.axis(ax).actual_pos.load(std::memory_order_relaxed);
}

static bool near_i32(int32_t a, int32_t b, int32_t tol) noexcept {
    const int32_t d = a - b;
    return (d < 0 ? -d : d) <= tol;
}

} // namespace

int run_cnc_sim_selftest(kernel::hal::UARTDriverOps* uart) noexcept {
    uint32_t fails = 0;
    auto check = [&](const char* name, bool ok) {
        if (!ok) {
            ++fails;
            if (uart) {
                uart->puts("  [FAIL] cnc.");
                uart->puts(name);
                uart->puts("\n");
            }
        }
    };

    // 1. RS-274 Parser & modal tokens.
    {
        ParsedLine p{};
        const bool ok1 = parse_line("N10 (lead comment) g1 x10.5 (mid) y-2.5 f600 ; tail", p);
        check("parse_inline_comment_case",
              ok1 && p.set_motion_mode && p.motion_mode == MotionMode::Linear &&
              p.axis_words[0] && absf(static_cast<float>(p.axis_values[0] - 10.5)) < 1e-3f &&
              p.axis_words[1] && absf(static_cast<float>(p.axis_values[1] + 2.5)) < 1e-3f &&
              p.set_feed && p.feed == 600);

        ParsedLine p_skip{};
        check("parse_block_delete_and_percent",
              !parse_line("/ G0 X100", p_skip) && !parse_line("%", p_skip));

        ParsedLine p_multi{};
        const bool ok2 = parse_line("M3 S1800 M8 G0 X5", p_multi);
        check("parse_multi_mcode_with_motion",
              ok2 && p_multi.m_code_count == 2 && p_multi.m_codes[0] == 3 &&
              p_multi.m_codes[1] == 8 && p_multi.set_spindle && p_multi.spindle == 1800 &&
              p_multi.axis_words[0] && absf(static_cast<float>(p_multi.axis_values[0] - 5.0)) < 1e-3f);

        ParsedLine p_tcp{};
        const bool ok3 = parse_line("G43.4 H2 G98 G83 X1 Y2 Z-10 R2 Q3", p_tcp);
        check("parse_g43_4_and_g83",
              ok3 && p_tcp.tcp_enable && p_tcp.tool_length_enable && p_tcp.h_word == 2 &&
              p_tcp.set_canned_cycle == 83 && p_tcp.set_retract_mode && !p_tcp.retract_r_plane &&
              p_tcp.has_r && absf(p_tcp.r_word - 2.0) < 1e-3 &&
              p_tcp.has_q && absf(p_tcp.q_word - 3.0f) < 1e-3f);

        ParsedLine p_g49{};
        const bool ok4 = parse_line("G49 G80 G92.1 G61 G40 D3", p_g49);
        check("parse_g49_g80_g92_1_g61_g40",
              ok4 && p_g49.tool_length_cancel && p_g49.tcp_cancel &&
              p_g49.set_canned_cycle == 0 && p_g49.g92_cancel &&
              p_g49.set_exact_stop && p_g49.set_cutter_comp == 0 && !p_g49.error[0] && p_g49.d_word == 3);
    }

    // What cannot be done is said, not skipped.
    {
        static constexpr struct { const char* line; const char* error; } kBad[] = {
            {"G84 X1", "G84 is not supported"}, {"G41 D1", "G41 is not supported"}, {"G54.1 P2", "G54.1 is not supported"},
            {"G1 X#1", "X has no number"}, {"G1 U2.5 X1", "U2.5 is not supported"}, {"M89", "M89 is not defined on this machine"},
            {"M98 P1", "M98 is not supported"}, {"M62 P8", "M62 needs P0 to P7"},
            {"M85 X1", "M85 needs a separate block"}, {"M85 P2", "M85 supports only P0 or P1"},
            {"G90 G94 G97 G69 G91.1 G1 X 5 Y+.5 M8 M300", ""}, {"O12 (G84) ; M88", ""},
        };
        for (const auto& k : kBad) {
            ParsedLine p{};
            (void)parse_line(k.line, p);
            check_line(g_runtime, 0, p);
            check(k.line, kernel::util::kstrcmp(p.error, k.error) == 0);
        }
    }

    // The machine's own M-codes: wrong ones are refused, the table keeps order.
    {
        using namespace machine::mcodes;
        static Service table;
        const auto def = [](uint16_t n, Does does, const char* target) {
            Def d{};
            d.number = n; d.does = does;
            kernel::util::safe_strcpy(d.target, target, sizeof(d.target));
            return d;
        };
        check("mcodes_put", !table.put(def(70, Does::On, "air_blast_cmd"), 0) && !table.put(def(20, Does::Nothing, ""), 0) &&
                            !table.put(def(500, Does::Macro, "drawer_open"), 0));
        check("mcodes_refused", table.put(def(8, Does::Nothing, ""), 0) && table.put(def(99, Does::Nothing, ""), 0) &&
                                table.put(def(300, Does::Nothing, ""), 0) && table.put(def(70, Does::Nothing, ""), 0) &&
                                table.put(def(21, Does::On, "door_closed"), 0) && table.put(def(21, Does::On, "estop"), 0));
        Def at{};
        check("mcodes_order", table.count() == 3 && table.at(0, at) && at.number == 20 && table.at(2, at) && at.number == 500);
        check("mcodes_renumber", !table.put(def(71, Does::Off, "air_blast_cmd"), 70) && !table.find(70, at) && table.find(71, at) &&
                                 at.does == Does::Off && table.remove(20) && table.count() == 2);
    }

    // 2. Unified counts-per-unit & encoder resolution separation.
    {
        const float def_cpu = motion::g_motion.counts_per_unit(0);
        check("cpu_default", absf(def_cpu - motion::DEFAULT_COUNTS_PER_UNIT) < 1e-3f);

        constexpr size_t kScratchAx = motion::MAX_AXES - 1;
        const float orig_cpu = motion::g_motion.counts_per_unit(kScratchAx);
        motion::g_motion.set_counts_per_unit(kScratchAx, motion::DEFAULT_COUNTS_PER_UNIT);
        motion::g_motion.set_encoder_resolution(kScratchAx, 6400);
        const float after_cpu = motion::g_motion.counts_per_unit(kScratchAx);
        motion::g_motion.set_counts_per_unit(kScratchAx, orig_cpu);
        check("encoder_res_preserves_cpu", absf(after_cpu - motion::DEFAULT_COUNTS_PER_UNIT) < 1e-3f);
    }

    // 3. Analytic 5-axis TCP math (Head sign + Tail pivot).
    {
        const auto orig_mode  = g_runtime.tcp_mode();
        const auto orig_order = g_runtime.tcp_order();
        const auto* orig_chain = g_runtime.tcp_chain();
        int32_t orig_px = 0, orig_py = 0, orig_pz = 0;
        g_runtime.tcp_pivot(orig_px, orig_py, orig_pz);

        g_runtime.set_tcp_chain(nullptr);
        g_runtime.set_tcp_mode(Runtime::TcpMode::Head);
        g_runtime.set_tcp_order(Runtime::TcpOrder::CB);

        const int32_t tip[3] = {um(50'000), um(20'000), um(30'000)};
        const int32_t lvec[3] = {0, 0, um(100'000)}; // 100 mm straight tool
        int32_t sp0[3]{}, sp90[3]{}, spm90[3]{};
        g_runtime.compute_tcp_target(tip, lvec, 0, 0, 0, sp0);
        g_runtime.compute_tcp_target(tip, lvec, 0, um(90'000), 0, sp90);
        g_runtime.compute_tcp_target(tip, lvec, 0, um(-90'000), 0, spm90);

        // Head B=0 must match 3-axis G43: Z_spindle = Z_tip + L.
        check("tcp_head_b0",
              near_i32(sp0[0], um(50'000), um(20)) && near_i32(sp0[1], um(20'000), um(20)) && near_i32(sp0[2], um(130'000), um(20)));
        // Head B=+90 deg: R_y(+90)*(0,0,L) = (+L, 0, 0) -> X_spindle = X_tip + L, Z_spindle = Z_tip.
        check("tcp_head_b90",
              near_i32(sp90[0], um(150'000), um(50)) && near_i32(sp90[1], um(20'000), um(20)) && near_i32(sp90[2], um(30'000), um(50)));
        check("tcp_head_bm90",
              near_i32(spm90[0], um(-50'000), um(50)) && near_i32(spm90[1], um(20'000), um(20)) && near_i32(spm90[2], um(30'000), um(50)));

        // Tail mode: C=+90 deg rotates workpiece (100,0,0) -> (0,100,0) + fixed spindle L=50 in +Z.
        g_runtime.set_tcp_mode(Runtime::TcpMode::Tail);
        g_runtime.set_tcp_order(Runtime::TcpOrder::CA);
        g_runtime.set_tcp_pivot(0, 0, 0);
        const int32_t t_tip[3] = {um(100'000), 0, 0};
        const int32_t t_lvec[3] = {0, 0, um(50'000)};
        int32_t t_sp[3]{};
        g_runtime.compute_tcp_target(t_tip, t_lvec, 0, 0, um(90'000), t_sp);
        check("tcp_tail_c90",
              near_i32(t_sp[0], 0, um(50)) && near_i32(t_sp[1], um(100'000), um(50)) && near_i32(t_sp[2], um(50'000), um(20)));

        // 4. Kinematic-chain-backed 5-axis TCP (Mill5Axis B/C trunnion + MillTurn B-head).
        {
            static render::kinematic::KinematicChain ch5;
            render::kinematic::create_standard_machine(ch5, render::kinematic::MachineType::Mill5Axis);
            const auto fr5 = render::kinematic::find_tool_frames(ch5);
            const size_t bi5 = render::kinematic::find_axis_by_name(ch5, "B");
            const size_t ci = render::kinematic::find_axis_by_name(ch5, "C");
            if (bi5 < ch5.axis_count) ch5.axes[bi5].position = 25.0f;
            if (ci < ch5.axis_count) ch5.axes[ci].position = 40.0f;
            const render::gles1::Vec3f target_mm{45.0f, -20.0f, 35.0f};
            const render::gles1::Vec3f tip_local{0.0f, 0.0f, -80.0f};
            const bool solved5 = render::kinematic::solve_tcp_linear(ch5, fr5, target_mm, tip_local, false);
            const auto pose5 = render::kinematic::compute_tool_pose(ch5, fr5, tip_local);
            const float err5 = sqrt_d(
                (pose5.position.x - target_mm.x) * (pose5.position.x - target_mm.x) +
                (pose5.position.y - target_mm.y) * (pose5.position.y - target_mm.y) +
                (pose5.position.z - target_mm.z) * (pose5.position.z - target_mm.z));
            check("tcp_chain_mill5axis", solved5 && err5 < 0.05f);

            // Runtime chain hook round-trip.
            g_runtime.set_tcp_chain(&ch5);
            const int32_t tip_c[3] = {um(45'000), um(-20'000), um(35'000)};
            const int32_t lv_c[3]  = {0, 0, um(80'000)};
            int32_t sp_c[3]{};
            g_runtime.compute_tcp_target(tip_c, lv_c, 0, um(25'000), um(40'000), sp_c);
            const size_t xi = render::kinematic::find_axis_by_name(ch5, "X");
            const size_t yi = render::kinematic::find_axis_by_name(ch5, "Y");
            const size_t zi = render::kinematic::find_axis_by_name(ch5, "Z");
            const int32_t ex = (xi < ch5.axis_count) ? round_to_i32(ch5.axes[xi].position * motion::DEFAULT_COUNTS_PER_UNIT) : 0;
            const int32_t ey = (yi < ch5.axis_count) ? round_to_i32(ch5.axes[yi].position * motion::DEFAULT_COUNTS_PER_UNIT) : 0;
            const int32_t ez = (zi < ch5.axis_count) ? round_to_i32(ch5.axes[zi].position * motion::DEFAULT_COUNTS_PER_UNIT) : 0;
            check("tcp_runtime_chain_hook",
                  near_i32(sp_c[0], ex, um(20)) && near_i32(sp_c[1], ey, um(20)) && near_i32(sp_c[2], ez, um(20)));

            static render::kinematic::KinematicChain chmt;
            render::kinematic::create_standard_machine(chmt, render::kinematic::MachineType::MillTurn2Channel);
            const auto frmt = render::kinematic::find_tool_frames(chmt);
            const size_t bi = render::kinematic::find_axis_by_name(chmt, "B");
            if (bi < chmt.axis_count) chmt.axes[bi].position = 35.0f;
            const bool solvedmt = render::kinematic::solve_tcp_linear(chmt, frmt, target_mm, tip_local, false);
            const auto posemt = render::kinematic::compute_tool_pose(chmt, frmt, tip_local);
            const float errmt = sqrt_d(
                (posemt.position.x - target_mm.x) * (posemt.position.x - target_mm.x) +
                (posemt.position.y - target_mm.y) * (posemt.position.y - target_mm.y) +
                (posemt.position.z - target_mm.z) * (posemt.position.z - target_mm.z));
            check("tcp_chain_millturn_bhead", solvedmt && errmt < 0.05f);
        }

        g_runtime.set_tcp_chain(orig_chain);
        g_runtime.set_tcp_pivot(orig_px, orig_py, orig_pz);
        g_runtime.set_tcp_mode(orig_mode);
        g_runtime.set_tcp_order(orig_order);
    }

    // 5-8. Live closed-loop sim_mode G-code execution, arcs, canned cycles,
    //      G43.4/G49/G91, G28, M0, restart_at_line, fault reporting, and Preview.
    {
        // Snapshot & save state we mutate so we restore cleanly on exit.
        const size_t orig_sel0 = programs::g_store.selected(0);
        // The text of a large program is in its file: nothing to put back.
        const auto* orig_p0 = programs::g_store.selected_program(0);
        if (orig_p0 && orig_p0->large()) orig_p0 = nullptr;
        static char saved_name[64]{};
        static char saved_text[programs::MAX_PROGRAM_SIZE]{};
        if (orig_p0) {
            kernel::util::safe_strcpy(saved_name, orig_p0->name, sizeof(saved_name));
            const size_t n = orig_p0->head_size < sizeof(saved_text) - 1 ? orig_p0->head_size : sizeof(saved_text) - 1;
            for (size_t i = 0; i < n; ++i) saved_text[i] = orig_p0->text[i];
            saved_text[n] = '\0';
        }
        const size_t orig_wcs = offsets::g_service.active_work();
        const size_t orig_tool = offsets::g_service.active_tool();
        const auto orig_g54 = offsets::g_service.work_offsets()[0].value;
        const auto orig_t1  = offsets::g_service.tool_offsets()[0];
        const bool orig_sim = motion::g_motion.sim_mode();
        const uint8_t orig_lag = motion::g_motion.sim_lag_shift();

        motion::g_motion.set_sim_mode(true);
        motion::g_motion.set_sim_lag_shift(0);
        (void)offsets::g_service.select_work(0);
        (void)offsets::g_service.set_work_axis(0, 0, 0.0f);
        (void)offsets::g_service.set_work_axis(0, 1, 0.0f);
        (void)offsets::g_service.set_work_axis(0, 2, 0.0f);

        uint8_t x_ax = 0, y_ax = 1, z_ax = 2;
        (void)g_runtime.resolve_axis_word(0, 'X', x_ax);
        (void)g_runtime.resolve_axis_word(0, 'Y', y_ax);
        (void)g_runtime.resolve_axis_word(0, 'Z', z_ax);

        // Program A: Full RS-274 + reverse look-ahead + arcs (G17/G18/full) + G83 + G20 + G92.
        static constexpr char kProgA[] =
            "%\n"
            "(CNC sim self-test program)\n"
            "G21 G90 G17 G54\n"
            "M3 S1200 M8 G0 X10 Y5 Z15\n"
            "(inline) g1 x0 y0 z10 f30000 ; reversal X10->X0\n"
            "G1 X0 Y0 Z10\n"
            "G2 X10 Y0 I5 F30000\n"
            "G2 I5 F30000\n"
            "G18 G3 X0 Z10 I-5 F30000\n"
            "G17 G98 G83 X5 Y5 Z2 R8 Q3 F30000\n"
            "G80\n"
            "G20 G1 X0.5 F1200\n"
            "G21 G92 X0\n"
            "G1 X5 F30000\n"
            "G92.1\n"
            "M9 M5 M30\n"
            "%\n";

        const char* slot_name = saved_name[0] ? saved_name : "selftest.ngc";
        (void)programs::g_store.write_program(slot_name, kProgA);
        (void)g_runtime.load_selected(0);
        (void)g_runtime.start(0);
        const bool ok_a = wait_channel_complete_and_settled(0, 30000);
        const auto snap_a = g_runtime.snapshot(0);
        const int32_t ax_x = axis_actual(x_ax);
        const int32_t ax_y = axis_actual(y_ax);
        const int32_t ax_z = axis_actual(z_ax);
        const bool pass_a = ok_a && snap_a.state == State::Complete && snap_a.fault_line == 0 &&
                            near_i32(ax_x, um(17'700), um(30)) && near_i32(ax_y, um(5'000), um(30)) && near_i32(ax_z, um(10'000), um(30));
        if (!pass_a && uart) {
            char dbuf[160];
            kernel::util::k_snprintf(dbuf, sizeof(dbuf),
                "    diag progA: ok=%d st=%u line=%zu flt=%zu(%s) xyz=(%ld,%ld,%ld)\n",
                ok_a ? 1 : 0, static_cast<unsigned>(snap_a.state), snap_a.line,
                snap_a.fault_line, snap_a.fault_reason ? snap_a.fault_reason : "-",
                static_cast<long>(ax_x), static_cast<long>(ax_y), static_cast<long>(ax_z));
            uart->puts(dbuf);
        }
        check("sim_gcode_full_pipeline", pass_a);

        // Program B: G43.4 H1 loads tool length + TCP, G91 moves exact delta, G49 cancels both.
        (void)offsets::g_service.set_tool_value(0, 50.0f, 5.0f, 0.0f);
        (void)offsets::g_service.set_tool_length_vec(0, 0.0f, 0.0f, 50.0f);
        static constexpr char kProgB[] =
            "G21 G90 G54\n"
            "T1 M6\n"
            "G43.4 H1\n"
            "G0 X10 Y0 Z10\n"
            "G91 G1 X5 F30000\n"
            "G49\n"
            "M30\n";
        (void)programs::g_store.write_program(slot_name, kProgB);
        // Verify restart_at_line(0, 4) restores G43.4 + tool length active + H1.
        const bool restart_ok = g_runtime.restart_at_line(0, 4);
        const auto snap_r = g_runtime.snapshot(0);
        check("restart_restores_g43_4",
              restart_ok && snap_r.state == State::Ready &&
              snap_r.tcp_active && snap_r.tool_length_active);

        (void)g_runtime.load_selected(0);
        (void)g_runtime.start(0);
        const bool ok_b = wait_channel_complete_and_settled(0, 8000);
        const auto snap_b = g_runtime.snapshot(0);
        check("sim_tcp_g43_4_g91_g49",
              ok_b && snap_b.state == State::Complete &&
              !snap_b.tcp_active && !snap_b.tool_length_active &&
              near_i32(axis_actual(x_ax), um(15'000), um(30)));

        // Program C: G28 goes through X0 Y0 Z0 to the reference points.
        const uint8_t home_ax[3] = {x_ax, y_ax, z_ax};
        const int32_t home_at[3] = {um(5'000), um(-3'000), um(8'000)};
        bool had[3]{};
        int32_t was[3]{};
        for (size_t i = 0; i < 3; ++i) {
            auto& ax = motion::g_motion.axis(home_ax[i]);
            had[i] = ax.has_reference;
            was[i] = ax.reference_counts;
            ax.has_reference = true;
            ax.reference_counts = home_at[i];
        }
        static constexpr char kProgC[] = "G28 X0 Y0 Z0\nM30\n";
        (void)programs::g_store.write_program(slot_name, kProgC);
        (void)g_runtime.load_selected(0);
        (void)g_runtime.start(0);
        const bool ok_c = wait_channel_complete_and_settled(0, 12000);
        const bool pass_c = ok_c &&
                            axis_actual(x_ax) == home_at[0] &&
                            axis_actual(y_ax) == home_at[1] &&
                            axis_actual(z_ax) == home_at[2];
        for (size_t i = 0; i < 3; ++i) {
            auto& ax = motion::g_motion.axis(home_ax[i]);
            ax.has_reference = had[i];
            ax.reference_counts = was[i];
        }
        if (!pass_c && uart) {
            char dbuf[128];
            kernel::util::k_snprintf(dbuf, sizeof(dbuf),
                "    diag progC: ok=%d xyz=(%ld,%ld,%ld)\n",
                ok_c ? 1 : 0,
                static_cast<long>(axis_actual(x_ax)),
                static_cast<long>(axis_actual(y_ax)),
                static_cast<long>(axis_actual(z_ax)));
            uart->puts(dbuf);
        }
        check("sim_g28_reference", pass_c);

        // M0 waits, START goes on; and a start at line 5 has X and Y from the lines before it.
        static constexpr char kProgP[] =
            "G21 G90 G54\n"
            "G0 X10\n"
            "G91 G0 Y4\n"
            "G90 G0 X2 Y4\n"
            "G91 G0 X1\n"
            "M0\n"
            "G0 X6\n"
            "M30\n";
        (void)programs::g_store.write_program(slot_name, kProgP);
        const auto at_pause = [&] {
            return wait_channel_complete_and_settled(0, 8000, State::Paused) && g_runtime.executing(0) &&
                   near_i32(axis_actual(x_ax), um(3'000), um(30)) && near_i32(axis_actual(y_ax), um(4'000), um(30));
        };
        const auto to_end = [&] { return g_runtime.start(0) && wait_channel_complete_and_settled(0, 8000) && near_i32(axis_actual(x_ax), um(9'000), um(30)); };
        check("m0_pauses_and_goes_on", g_runtime.load_selected(0) && g_runtime.start(0) && at_pause() && to_end());
        check("restart_places_axes", g_runtime.restart_at_line(0, 5) && g_runtime.start(0) && at_pause() && to_end());
        check("restart_refused_from_nowhere", !g_runtime.restart_at_line(0, 4) && g_runtime.snapshot(0).state == State::Fault);

        // Program D: Bad arc radius mismatch sets State::Fault + fault_line + fault_reason.
        static constexpr char kProgBad[] =
            "G21 G90 G17\n"
            "G0 X0 Y0 Z0\n"
            "G2 X50 Y0 I1 J0 F1000\n";
        const bool wrote_bad = programs::g_store.write_program(slot_name, kProgBad);
        const bool loaded_bad = g_runtime.load_selected(0);
        const bool started_bad = g_runtime.start(0);
        const bool ok_bad = wait_channel_complete_and_settled(0, 5000);
        const auto snap_bad = g_runtime.snapshot(0);
        const bool pass_bad = !ok_bad && snap_bad.state == State::Fault &&
                              snap_bad.fault_line == 3 && snap_bad.fault_reason != nullptr;
        if (!pass_bad && uart) {
            char dbuf[160];
            kernel::util::k_snprintf(dbuf, sizeof(dbuf),
                "    diag bad arc: wrote=%d loaded=%d started=%d done=%d state=%u line=%lu reason=%s\n",
                wrote_bad ? 1 : 0, loaded_bad ? 1 : 0, started_bad ? 1 : 0, ok_bad ? 1 : 0,
                static_cast<unsigned>(snap_bad.state),
                static_cast<unsigned long>(snap_bad.fault_line),
                snap_bad.fault_reason ? snap_bad.fault_reason : "-");
            uart->puts(dbuf);
        }
        check("fault_diagnostics_arc_mismatch", pass_bad);
        (void)g_runtime.stop(0);

        // 8. Program Preview: WCS offset applied + rapid/linear/arc modes + length/time estimates.
        (void)offsets::g_service.set_work_axis(0, 0, 10.0f);
        (void)offsets::g_service.set_work_axis(0, 1, 20.0f);
        (void)offsets::g_service.set_work_axis(0, 2, 5.0f);
        static constexpr char kProgPrev[] =
            "G21 G90 G17 G54\n"
            "G0 X0 Y0 Z10\n"
            "G1 X20 Y0 F1000\n"
            "G2 X20 Y20 I0 J10\n"
            "G83 X10 Y10 Z-5 R2 Q3\n"
            "G80\n";
        // The UI can rebuild the preview in place. Inspect a single generation
        // under the store lock and keep the point array off the kernel stack.
        static programs::Preview preview{};
        const bool wrote = programs::g_store.write_program(slot_name, kProgPrev);
        const bool copied = wrote && programs::g_store.selected_preview(0, preview);
        bool saw_rapid = false, saw_linear = false, saw_arc = false;
        if (copied) {
            for (size_t i = 0; i < preview.point_count; ++i) {
                const uint8_t m = preview.point_modes[i];
                if (m == programs::PREVIEW_MODE_RAPID)  saw_rapid = true;
                if (m == programs::PREVIEW_MODE_LINEAR) saw_linear = true;
                if (m == programs::PREVIEW_MODE_ARC)    saw_arc = true;
            }
        }
        check("preview_written_and_valid", copied && preview.valid);
        check("preview_wcs_and_modes", copied &&
              absf(preview.work_offset_mm.x - 10.0f) < 1e-2f &&
              preview.max.x >= 29.9f && saw_rapid && saw_linear && saw_arc);
        check("preview_lengths_and_time", copied && preview.rapid_length_mm > 0.0f &&
              preview.cut_length_mm > 0.0f && preview.estimated_time_s > 0.0f);

        // Restore offsets, program slot, and zero axes cleanly.
        (void)offsets::g_service.set_work_axis(0, 0, orig_g54.axis[0]);
        (void)offsets::g_service.set_work_axis(0, 1, orig_g54.axis[1]);
        (void)offsets::g_service.set_work_axis(0, 2, orig_g54.axis[2]);
        (void)offsets::g_service.select_work(orig_wcs);
        (void)offsets::g_service.set_tool_value(0, orig_t1.length, orig_t1.radius, orig_t1.wear);
        (void)offsets::g_service.set_tool_length_vec(0, orig_t1.length_x, orig_t1.length_y, orig_t1.length);
        (void)offsets::g_service.select_tool(orig_tool);
        if (saved_name[0]) {
            (void)programs::g_store.write_program(saved_name, saved_text);
        }
        (void)programs::g_store.select(0, orig_sel0);
        (void)g_runtime.stop(0);
        motion::g_motion.set_sim_lag_shift(orig_lag);
        motion::g_motion.set_sim_mode(orig_sim);
        wait_axes_settled(0, 500);
    }

    // 9. 3D Wireframe edge deduplication + 2D/near-plane clipping + styled polyline.
    {
        render::machine::MeshPart cube{};
        render::machine::create_cube(cube, 20.0f, 20.0f, 20.0f, {0xff, 0xff, 0xff, 0xff});
        render::machine::MeshPart cyl{};
        render::machine::create_cylinder(cyl, 10.0f, 30.0f, 12, {0x80, 0xc0, 0xff, 0xff});
        check("mesh_edge_dedup",
              cube.edge_index_count == 24 && cyl.edge_index_count > 0 &&
              cyl.edge_index_count < cyl.index_count * 2);

        static uint32_t fb_buf[64 * 64];
        render::gles1::Renderer r;
        r.bind_framebuffer({fb_buf, 64, 64, 64, nullptr, 0});
        r.clear(0xFF000000u);
        r.set_projection_matrix(render::gles1::make_perspective(0.785398f, 1.0f, 0.1f, 5000.0f));
        r.set_view_matrix(render::gles1::make_look_at({60.0f, 60.0f, 60.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}));
        r.set_model_matrix(render::gles1::Mat4::identity());
        r.set_flat_color({0x40, 0xd0, 0xff, 0xff});
        const bool w_ok = r.draw_mesh_wireframe(render::machine::mesh_view(cube));
        const render::gles1::Vec3f pts[4] = {
            {-10.0f, -10.0f, 0.0f}, {10.0f, -10.0f, 0.0f},
            {10.0f, 10.0f, 10.0f},  {100000.0f, 100000.0f, -50.0f},
        };
        const uint8_t modes[4] = {0, 1, 2, 3};
        const bool p_ok = r.draw_polyline_modes(
            pts, modes, 4,
            {0xff, 0xb0, 0x30, 0xff}, {0x38, 0xd8, 0xff, 0xff}, {0x38, 0xe8, 0x90, 0xff});
        const bool t_ok = r.draw_axes_triad({0.0f, 0.0f, 0.0f}, 15.0f);
        const bool b_ok = r.draw_bbox({-12.0f, -12.0f, -12.0f}, {12.0f, 12.0f, 12.0f}, {0x80, 0x80, 0x80, 0xff});

        uint32_t lit = 0;
        for (size_t i = 0; i < 64 * 64; ++i) {
            if (fb_buf[i] != 0xFF000000u) ++lit;
        }
        check("renderer_wireframe_modes_clip", w_ok && p_ok && t_ok && b_ok && lit > 20);

        // Clean up heap buffers allocated for test primitives.
        if (cube.vertices) {
            render::gles1::unregister_mesh_edges(cube.indices);
            operator delete(cube.vertices);
        }
        if (cyl.vertices) {
            render::gles1::unregister_mesh_edges(cyl.indices);
            operator delete(cyl.vertices);
        }
    }

    if (uart) {
        char buf[120];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "cnc test: parser/cpu/tcp/chain/sim/preview/3d, %u failures => %s\n",
            static_cast<unsigned>(fails), fails == 0 ? "PASSED" : "FAILED");
        uart->puts(buf);
    }
    return fails == 0 ? 0 : 1;
}

} // namespace cnc::interp
