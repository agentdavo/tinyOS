// SPDX-License-Identifier: MIT OR Apache-2.0

#include "interpreter.hpp"

#include "../cnc/mdi.hpp"
#include "../cnc/offsets.hpp"
#include "../automation/macro_runtime.hpp"
#include "../automation/probe_runtime.hpp"
#include "../automation/signals.hpp"
#include "../ethercat/master.hpp"
#include "../machine/machine_topology.hpp"
#include "../render/machine_model.hpp"
#include "../ui/operator_api.hpp"
#include "../miniOS.hpp"
#include "../klog.hpp"
#include "../util.hpp"
#include "../util_math.hpp"

namespace cnc::interp {

namespace {

using kernel::util::math::absf;
using kernel::util::math::sqrt_approx;
using kernel::util::math::sin_approx;
using kernel::util::math::cos_approx;
using kernel::util::math::atan2_approx;
using kernel::util::math::acos_approx;
using kernel::util::math::clampf;
using kernel::util::math::kPi;
using kernel::util::math::kTwoPi;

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
    float p_float = 0.0f;
    bool has_p = false;
    long q_word = -1;
    float q_float = 0.0f;
    bool has_q = false;
    uint32_t feed = 0;
    bool set_feed = false;
    int32_t spindle = 0;
    bool set_spindle = false;
    bool axis_words[6]{};
    float axis_values[6]{};
    float i_word = 0.0f;
    float j_word = 0.0f;
    float k_word = 0.0f;
    float r_word = 0.0f;
    bool has_i = false;
    bool has_j = false;
    bool has_k = false;
    bool has_r = false;
};

inline int32_t round_to_i32(float v) noexcept {
    return v >= 0.0f ? static_cast<int32_t>(v + 0.5f) : static_cast<int32_t>(v - 0.5f);
}

inline char to_upper_ascii(char c) noexcept {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 32) : c;
}

inline bool is_rotary_letter(char word) noexcept {
    return word == 'A' || word == 'B' || word == 'C';
}

void set_fault(Runtime::ChannelState& state, const char* reason) noexcept {
    state.state = State::Fault;
    state.fault_line = state.line;
    kernel::util::safe_strcpy(state.fault_reason, reason ? reason : "fault",
                              sizeof(state.fault_reason));
}

bool is_space(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

float arc_delta_for_mode(float start_angle, float end_angle, MotionMode mode) {
    float delta = end_angle - start_angle;
    if (mode == MotionMode::ArcCW) {
        if (delta >= 0.0f) delta -= kTwoPi;
    } else {
        if (delta <= 0.0f) delta += kTwoPi;
    }
    return delta;
}

bool solve_arc_center_from_radius(float start_u, float start_v,
                                  float end_u, float end_v,
                                  float radius_word,
                                  MotionMode mode,
                                  float& center_u, float& center_v) {
    const float chord_u = end_u - start_u;
    const float chord_v = end_v - start_v;
    const float chord = sqrt_approx(chord_u * chord_u + chord_v * chord_v);
    const float radius = absf(radius_word);
    if (chord <= 0.0f || radius < (chord * 0.5f)) return false;

    const float mid_u = (start_u + end_u) * 0.5f;
    const float mid_v = (start_v + end_v) * 0.5f;
    const float half = chord * 0.5f;
    const float height = sqrt_approx(radius * radius - half * half);
    const float perp_u = -chord_v / chord;
    const float perp_v = chord_u / chord;

    const float cand_u[2] = {mid_u + perp_u * height, mid_u - perp_u * height};
    const float cand_v[2] = {mid_v + perp_v * height, mid_v - perp_v * height};
    int best = 0;
    float best_score = -1.0f;
    const bool want_long = radius_word < 0.0f;
    for (int idx = 0; idx < 2; ++idx) {
        const float start_angle = atan2_approx(start_v - cand_v[idx], start_u - cand_u[idx]);
        const float end_angle = atan2_approx(end_v - cand_v[idx], end_u - cand_u[idx]);
        const float delta = arc_delta_for_mode(start_angle, end_angle, mode);
        const bool long_arc = absf(delta) > kPi;
        const float score = long_arc == want_long ? absf(delta) : -absf(delta);
        if (score > best_score) {
            best_score = score;
            best = idx;
        }
    }
    center_u = cand_u[best];
    center_v = cand_v[best];
    return true;
}

float parse_float_token(const char* s, size_t& idx) {
    return kernel::util::parse_float_at(s, idx);
}

void copy_line(const char* text, size_t text_size, size_t offset, char* out, size_t out_size, size_t& next_offset) {
    size_t i = 0;
    next_offset = offset;
    while (next_offset < text_size && (text[next_offset] == '\n' || text[next_offset] == '\r')) ++next_offset;
    while (next_offset < text_size && text[next_offset] != '\n' && text[next_offset] != '\r' &&
           i + 1 < out_size) {
        out[i++] = text[next_offset++];
    }
    out[i] = '\0';
    while (next_offset < text_size && text[next_offset] != '\n' && text[next_offset] != '\r') ++next_offset;
    while (next_offset < text_size && (text[next_offset] == '\n' || text[next_offset] == '\r')) ++next_offset;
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

Runtime g_runtime;

Runtime::Runtime() noexcept = default;

uint64_t Runtime::now_us() const noexcept {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return t ? t->get_system_time_us() : 0;
}

bool Runtime::load_selected(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS || executing(channel)) return false;
    if (!programs::g_store.open_selected(channel)) return false;
    auto& ch = channels_[channel];
    ch.program_index = programs::g_store.loaded(channel);
    ch.text_offset = 0;
    ch.line = 0;
    ch.block = 0;
    ch.fault_line = 0;
    ch.fault_reason[0] = '\0';
    ch.barrier_token = 0;
    ch.barrier_mask = 0;
    ch.dwell_until_us = 0;
    ch.feed = 1000;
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
    ch.active_tool = offsets::g_service.active_tool();
    ch.pending_tool = ch.active_tool;
    ch.tool_length_active = false;
    ch.tool_length_counts = 0;
    ch.tool_length_x_counts = 0;
    ch.tool_length_y_counts = 0;
    ch.coolant_mist = false;
    ch.coolant_flood = false;
    ch.arc = Runtime::ChannelState::ArcState{};
    ch.cycle = Runtime::ChannelState::CycleState{};
    ch.spindle_off_after = ch.coolant_off_after = ch.ending = false;
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        ch.targets[i] = motion::g_motion.axis(i).actual_pos.load(std::memory_order_relaxed);
    }
    uint8_t x_idx = 0, y_idx = 0, z_idx = 0;
    ch.tool_tip_pos[0] = resolve_axis_word(channel, 'X', x_idx) ? ch.targets[x_idx] : 0;
    ch.tool_tip_pos[1] = resolve_axis_word(channel, 'Y', y_idx) ? ch.targets[y_idx] : 0;
    ch.tool_tip_pos[2] = resolve_axis_word(channel, 'Z', z_idx) ? ch.targets[z_idx] : 0;
    ch.loaded = true;
    ch.state = State::Ready;
    return true;
}

bool Runtime::start(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    auto& ch = channels_[channel];
    if (motion::g_motion.estop_latched() || !motion::Kernel::cycle_permitted()) return false;
    if (executing(channel)) return false;
    // Another program may have been opened since: never go on in its middle.
    if (ch.program_index != programs::g_store.loaded(channel)) ch.loaded = false;
    if (!ch.loaded && !load_selected(channel)) return false;
    ch.run_epoch = motion::g_motion.stop_epoch();
    ch.state = State::Running;
    return true;
}

bool Runtime::start_all_loaded() noexcept {
    bool any = false;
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
    ch.arc = ChannelState::ArcState{};
    ch.cycle = ChannelState::CycleState{};
    for (auto& out : ch.pending_outputs) out = ChannelState::PendingOutput{};
    ch.pending_outputs_count = 0;
    ch.spindle_off_after = ch.coolant_off_after = ch.ending = false;
    ch.loaded = false;
}

bool Runtime::executing(size_t channel) const noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    const State st = channels_[channel].state;
    return st == State::Running || st == State::WaitingBarrier ||
           st == State::WaitingMacro || st == State::Dwell;
}

void Runtime::program_changed(size_t idx) noexcept {
    for (size_t c = 0; c < programs::MAX_CHANNELS; ++c) {
        if (channels_[c].program_index == idx && !executing(c)) channels_[c].loaded = false;
    }
}

bool Runtime::stop(size_t channel) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    channels_[channel].state = State::Complete;
    rewind(channel);
    return true;
}

bool Runtime::halt_if_stopped(size_t channel) noexcept {
    auto& ch = channels_[channel];
    const bool estop = motion::g_motion.estop_latched();
    if (!estop && ch.run_epoch == motion::g_motion.stop_epoch()) return false;
    // Fault, not Complete: the job scheduler counts Complete as a finished part.
    set_fault(ch, estop ? "E-STOP" : "stopped by operator");
    rewind(channel);
    return true;
}

bool Runtime::set_tcp_active(size_t channel, bool active) noexcept {
    if (channel >= programs::MAX_CHANNELS) return false;
    auto& st = channels_[channel];
    if (active && !st.tcp_active) {
        uint8_t x_idx = 0, y_idx = 0, z_idx = 0;
        const int32_t sx = resolve_axis_word(channel, 'X', x_idx) ? st.targets[x_idx] : 0;
        const int32_t sy = resolve_axis_word(channel, 'Y', y_idx) ? st.targets[y_idx] : 0;
        const int32_t sz = resolve_axis_word(channel, 'Z', z_idx) ? st.targets[z_idx] : 0;
        st.tool_tip_pos[0] = sx - (st.tool_length_active ? st.tool_length_x_counts : 0);
        st.tool_tip_pos[1] = sy - (st.tool_length_active ? st.tool_length_y_counts : 0);
        st.tool_tip_pos[2] = sz - (st.tool_length_active ? st.tool_length_counts   : 0);
    }
    st.tcp_active = active;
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
        state.state = State::Fault;
        return false;
    }

    // target_line == 0 means "start from the top" — load_selected already did it.
    while (state.line < target_line && state.text_offset < program->text_size) {
        char line[256];
        size_t next_offset = state.text_offset;
        copy_line(program->text.data(), program->text_size, state.text_offset,
                  line, sizeof(line), next_offset);
        state.text_offset = next_offset;
        ++state.line;

        ParsedLine parsed{};
        if (!parse_line(line, parsed)) continue;

        // Modal-only application. Mirrors tick_channel's state updates but
        // skips anything that would command motion or external peripherals:
        //   - no motion::g_motion calls (move_to, set_axis_velocity, homing,
        //     barriers)
        //   - no macros::g_runtime.start_mcode
        //   - no offsets::g_service.select_tool (physical tool change)
        //   - dwell just decays; M0/M1/M2/M30 ignored (dry scan runs through)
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
        if (parsed.set_feed) state.feed = parsed.feed;
        if (parsed.set_spindle) state.spindle = parsed.spindle;

        if (parsed.select_work >= 0) {
            state.active_work = static_cast<size_t>(parsed.select_work);
            (void)offsets::g_service.select_work(state.active_work);
        }

        if (parsed.tool_word > 0 &&
            parsed.tool_word <= static_cast<long>(offsets::TOOL_OFFSET_COUNT)) {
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
            if (parsed.h_word > 0 &&
                parsed.h_word <= static_cast<long>(offsets::TOOL_OFFSET_COUNT)) {
                tool = static_cast<size_t>(parsed.h_word - 1);
            }
            state.tool_length_active = true;
            const auto& tos = offsets::g_service.tool_offsets()[tool];
            uint8_t ax_x = 0, ax_y = 1, ax_z = 2;
            const float cx = resolve_axis_word(channel, 'X', ax_x) ? motion::g_motion.counts_per_unit(ax_x) : motion::DEFAULT_COUNTS_PER_UNIT;
            const float cy = resolve_axis_word(channel, 'Y', ax_y) ? motion::g_motion.counts_per_unit(ax_y) : motion::DEFAULT_COUNTS_PER_UNIT;
            const float cz = resolve_axis_word(channel, 'Z', ax_z) ? motion::g_motion.counts_per_unit(ax_z) : motion::DEFAULT_COUNTS_PER_UNIT;
            state.tool_length_counts   = round_to_i32(tos.length   * cz);
            state.tool_length_x_counts = round_to_i32(tos.length_x * cx);
            state.tool_length_y_counts = round_to_i32(tos.length_y * cy);
        }
        if (parsed.tcp_cancel) (void)set_tcp_active(channel, false);
        if (parsed.tcp_enable) (void)set_tcp_active(channel, true);

        for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) {
            const long mc = parsed.m_codes[mi];
            if (mc == 6) {
                state.active_tool = state.pending_tool;
                if (state.tool_length_active) {
                    const auto& tos = offsets::g_service.tool_offsets()[state.active_tool];
                    uint8_t ax_x = 0, ax_y = 1, ax_z = 2;
                    const float cx = resolve_axis_word(channel, 'X', ax_x) ? motion::g_motion.counts_per_unit(ax_x) : motion::DEFAULT_COUNTS_PER_UNIT;
                    const float cy = resolve_axis_word(channel, 'Y', ax_y) ? motion::g_motion.counts_per_unit(ax_y) : motion::DEFAULT_COUNTS_PER_UNIT;
                    const float cz = resolve_axis_word(channel, 'Z', ax_z) ? motion::g_motion.counts_per_unit(ax_z) : motion::DEFAULT_COUNTS_PER_UNIT;
                    state.tool_length_counts   = round_to_i32(tos.length   * cz);
                    state.tool_length_x_counts = round_to_i32(tos.length_x * cx);
                    state.tool_length_y_counts = round_to_i32(tos.length_y * cy);
                }
            } else if (mc == 7) {
                state.coolant_mist = true;
            } else if (mc == 8) {
                state.coolant_flood = true;
            } else if (mc == 9) {
                state.coolant_mist = false;
                state.coolant_flood = false;
            } else if (mc == 3 || mc == 4 || mc == 5) {
                int32_t speed = parsed.set_spindle ? parsed.spindle : state.spindle;
                if (speed < 0) speed = -speed;
                if (mc == 5) state.spindle = 0;
                else state.spindle = (mc == 4) ? -speed : speed;
            } else if (mc == 48) {
                state.override_active = true;
            } else if (mc == 49) {
                state.override_active = false;
            }
        }

        if (parsed.g92_cancel) {
            for (int k = 0; k < 6; ++k) state.g92_offset[k] = 0;
            continue;
        }
        if (parsed.g92_set) {
            static constexpr char kAxisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
            for (size_t word_idx = 0; word_idx < 6; ++word_idx) {
                if (!parsed.axis_words[word_idx]) continue;
                uint8_t axis_idx = 0;
                if (!resolve_axis_word(channel, kAxisLetters[word_idx], axis_idx)) continue;
                const float cpu = motion::g_motion.counts_per_unit(axis_idx);
                const float scale = (!is_rotary_letter(kAxisLetters[word_idx]) && state.inch_mode)
                    ? (cpu * 25.4f) : cpu;
                const int32_t prog_cnt = round_to_i32(parsed.axis_values[word_idx] * scale);
                const int32_t wcs_cnt = (word_idx < offsets::AXIS_COUNT)
                    ? round_to_i32(offsets::g_service.work_offsets()[state.active_work].value.axis[word_idx] * cpu)
                    : 0;
                state.g92_offset[word_idx] = state.targets[axis_idx] - wcs_cnt - prog_cnt;
            }
            continue;
        }

        // Track axis targets so "where the program thinks we are" reflects
        // everything up to target_line (including WCS, G92, and tool length).
        if (parsed.axis_words[0] || parsed.axis_words[1] || parsed.axis_words[2] ||
            parsed.axis_words[3] || parsed.axis_words[4] || parsed.axis_words[5]) {
            static constexpr char kAxisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
            for (size_t word_idx = 0; word_idx < 6; ++word_idx) {
                if (!parsed.axis_words[word_idx]) continue;
                uint8_t axis_idx = 0;
                if (!resolve_axis_word(channel, kAxisLetters[word_idx], axis_idx)) continue;
                if (axis_idx >= motion::MAX_AXES) continue;
                const float cpu = motion::g_motion.counts_per_unit(axis_idx);
                const float scale = (!is_rotary_letter(kAxisLetters[word_idx]) && state.inch_mode)
                    ? (cpu * 25.4f) : cpu;
                const int32_t counts = round_to_i32(parsed.axis_values[word_idx] * scale);
                if (state.absolute) {
                    int32_t target = counts;
                    if (!parsed.machine_coordinates) {
                        if (word_idx < offsets::AXIS_COUNT) {
                            target += round_to_i32(
                                offsets::g_service.work_offsets()[state.active_work].value.axis[word_idx] * cpu);
                        }
                        target += state.g92_offset[word_idx];
                        if (state.tool_length_active) {
                            if (word_idx == 0) target += state.tool_length_x_counts;
                            else if (word_idx == 1) target += state.tool_length_y_counts;
                            else if (word_idx == 2) target += state.tool_length_counts;
                        }
                    }
                    state.targets[axis_idx] = target;
                    if (word_idx < 3) {
                        int32_t tip = target;
                        if (state.tool_length_active && !parsed.machine_coordinates) {
                            if (word_idx == 0) tip -= state.tool_length_x_counts;
                            else if (word_idx == 1) tip -= state.tool_length_y_counts;
                            else if (word_idx == 2) tip -= state.tool_length_counts;
                        }
                        state.tool_tip_pos[word_idx] = tip;
                    }
                } else {
                    state.targets[axis_idx] += counts;
                    if (word_idx < 3) state.tool_tip_pos[word_idx] += counts;
                }
            }
        }
    }

    if (state.line < target_line) {
        // Target line beyond program end — leave at EOF but signal Complete
        // so the operator sees that they asked for a line past the program.
        state.state = State::Complete;
        return false;
    }

    // text_offset now points at target_line; next tick_channel will execute it.
    state.block = state.line;  // resync block counter to match
    state.state = State::Ready;
    return true;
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

bool Runtime::channel_settled(size_t channel) const noexcept {
    // Look-ahead-aware "ready to dispatch the next block": the path queue has
    // room for one more move.
    if (channel >= motion::g_motion.channel_count()) return true;
    const auto& ch = motion::g_motion.channel(channel);
    if (ch.state != motion::ChannelState::Running) return false;
    for (uint8_t i = 0; i < ch.axis_count; ++i) {
        if (motion::g_motion.axis(ch.axis_indices[i]).mode == motion::Mode::Homing) return false;
    }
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
                                        float value,
                                        bool is_rotary = false) {
    const float cpu = motion::g_motion.counts_per_unit(axis_idx);
    // Per RS-274, G20 (inch mode) scales linear axes by 25.4 mm/in; rotary
    // axes (A/B/C) are always in degrees regardless of G20/G21.
    const float scale = (!is_rotary && state.inch_mode) ? (cpu * 25.4f) : cpu;
    return round_to_i32(value * scale);
}

static uint32_t feed_cps_for_state(const Runtime::ChannelState& state,
                                   size_t channel) noexcept {
    if (state.feed == 0) return 0;
    const float cpu = motion::DEFAULT_COUNTS_PER_UNIT;
    const double scale = state.inch_mode ? (static_cast<double>(cpu) * 25.4) : static_cast<double>(cpu);
    uint64_t cps = static_cast<uint64_t>((static_cast<double>(state.feed) * scale) / 60.0 + 0.5);
    if (state.override_active && channel < motion::g_motion.channel_count()) {
        const uint16_t permille = motion::g_motion.channel(channel).overrides.feed_permille;
        cps = (cps * permille) / 1000u;
    }
    return static_cast<uint32_t>(cps);
}

// Combined-axis Euclidean distance in counts for the participating axes.
// Used to derive min_t_final_us = path / feed_cps so sync_move stretches
// the move to honour the F-word when an axis-aligned move would otherwise
// run at axis-vmax (faster than F when the move has multiple axis words).
static uint32_t combined_path_counts(const int32_t start[motion::MAX_AXES],
                                     const int32_t targets[motion::MAX_AXES],
                                     uint64_t axis_mask) noexcept {
    // Accumulate the squared deltas in double. A single full-range axis
    // delta (~4.3e9 counts) squared is ~1.8e19, which overflows int64 (the
    // original code's signed-UB bug) and, summed over axes, uint64. double
    // holds each square to ~1e-16 relative error — far finer than the float
    // sqrt the result goes through — without the 128-bit arithmetic that
    // pulled libgcc's __floatuntidf in.
    double sum_sq = 0.0;
    for (size_t i = 0; i < motion::MAX_AXES; ++i) {
        if ((axis_mask & (1ull << i)) == 0) continue;
        const int64_t d = static_cast<int64_t>(targets[i]) - start[i];
        const double ad = static_cast<double>(d < 0 ? -d : d);
        sum_sq += ad * ad;
    }
    return static_cast<uint32_t>(sqrt_approx(static_cast<float>(sum_sq)));
}

static int axis_offset_slot(char word) {
    switch (word) {
        case 'X': return 0;
        case 'Y': return 1;
        case 'Z': return 2;
        case 'A': return 3;
        default: return -1;
    }
}

static motion::HomingPlan default_homing_plan() {
    motion::HomingPlan plan{};
    plan.trigger = motion::TriggerSource::LimitSwitch;
    plan.fast_speed_cps = 10000;
    plan.creep_speed_cps = 1000;
    plan.backoff_counts = 1000;
    plan.timeout_ms = 5000;
    return plan;
}

// `frac` is the first decimal digit of the G-code (43.4 → frac=4, 49.1 →
// frac=1). Most G-codes are integer (frac == 0) and the existing dispatch
// runs unchanged. Decimal cases (G43.4 / G49.1) route into separate
// ParsedLine flags so executor logic stays a flat set of if-statements.
static void parse_g_word(int code, int frac, ParsedLine& parsed) {
    if (code == 0) {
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
    } else if (code == 28 || code == 30) {
        parsed.home = true;
    } else if (code == 40) {
        parsed.set_cutter_comp = 0;
    } else if (code == 41) {
        parsed.set_cutter_comp = 1;
    } else if (code == 42) {
        parsed.set_cutter_comp = 2;
    } else if (code == 43) {
        // G43          — classic tool-length compensation enable.
        // G43.4 / G43.5 — 5-axis TCP enable (per Fanuc/ISO, also activates tool
        //                 length offset H so G43.4 H1 works in one block).
        parsed.tool_length_enable = true;
        if (frac == 4 || frac == 5) parsed.tcp_enable = true;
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
    } else if (code == 98) {
        parsed.set_retract_mode = true;
        parsed.retract_r_plane = false;
    } else if (code == 99) {
        parsed.set_retract_mode = true;
        parsed.retract_r_plane = true;
    }
}

static bool parse_line(const char* s, ParsedLine& parsed) {
    size_t i = 0;
    while (is_space(s[i])) ++i;
    if (s[i] == '\0' || s[i] == ';' || s[i] == '/' || s[i] == '%') return false;

    bool saw_any_word = false;
    while (s[i] != '\0') {
        if (is_space(s[i])) { ++i; continue; }
        if (s[i] == ';') break;
        // RS-274 inline parenthesized comment: skip to matching ')' and keep
        // parsing words that follow on the same block.
        if (s[i] == '(') {
            ++i;
            while (s[i] != '\0' && s[i] != ')') ++i;
            if (s[i] == ')') ++i;
            continue;
        }
        const char word = to_upper_ascii(s[i++]);
        if (word == 'N') {
            (void)parse_float_token(s, i);
        } else if (word == 'G') {
            saw_any_word = true;
            const float gv = parse_float_token(s, i);
            const int   gi = static_cast<int>(gv);
            const float gf = gv - static_cast<float>(gi);
            int frac = static_cast<int>(gf * 10.0f + 0.5f);
            if (frac >= 10) frac = 9;
            if (frac < 0)   frac = 0;
            parse_g_word(gi, frac, parsed);
        } else if (word == 'M') {
            saw_any_word = true;
            const long mc = static_cast<long>(parse_float_token(s, i));
            if (parsed.m_code_count < ParsedLine::MAX_MCODES_PER_LINE) {
                parsed.m_codes[parsed.m_code_count++] = mc;
            }
        } else if (word == 'F') {
            saw_any_word = true;
            const float fv = parse_float_token(s, i);
            parsed.feed = fv > 0.0f ? static_cast<uint32_t>(fv + 0.5f) : 0u;
            parsed.set_feed = true;
        } else if (word == 'S') {
            saw_any_word = true;
            parsed.spindle = round_to_i32(parse_float_token(s, i));
            parsed.set_spindle = true;
        } else if (word == 'P') {
            saw_any_word = true;
            parsed.p_float = parse_float_token(s, i);
            parsed.p_word = static_cast<long>(parsed.p_float);
            parsed.has_p = true;
        } else if (word == 'Q') {
            saw_any_word = true;
            parsed.q_float = parse_float_token(s, i);
            parsed.q_word = static_cast<long>(parsed.q_float);
            parsed.has_q = true;
        } else if (word == 'T') {
            saw_any_word = true;
            parsed.tool_word = static_cast<long>(parse_float_token(s, i));
        } else if (word == 'H') {
            saw_any_word = true;
            parsed.h_word = static_cast<long>(parse_float_token(s, i));
        } else if (word == 'D') {
            saw_any_word = true;
            parsed.d_word = static_cast<long>(parse_float_token(s, i));
        } else if (word == 'I') {
            saw_any_word = true;
            parsed.i_word = parse_float_token(s, i);
            parsed.has_i = true;
        } else if (word == 'J') {
            saw_any_word = true;
            parsed.j_word = parse_float_token(s, i);
            parsed.has_j = true;
        } else if (word == 'K') {
            saw_any_word = true;
            parsed.k_word = parse_float_token(s, i);
            parsed.has_k = true;
        } else if (word == 'R') {
            saw_any_word = true;
            parsed.r_word = parse_float_token(s, i);
            parsed.has_r = true;
        } else {
            const size_t axis = axis_letter_index(word);
            if (axis < 6) {
                saw_any_word = true;
                parsed.axis_words[axis] = true;
                parsed.axis_values[axis] = parse_float_token(s, i);
            } else {
                while (s[i] && !is_space(s[i]) && s[i] != ';' && s[i] != '(') ++i;
            }
        }
    }
    return saw_any_word;
}

static int32_t work_offset_counts(const Runtime::ChannelState& state, char word, uint8_t axis_idx) {
    const int slot = axis_offset_slot(word);
    if (slot < 0) return 0;
    const auto& work = offsets::g_service.work_offsets()[state.active_work];
    return round_to_i32(work.value.axis[slot] * motion::g_motion.counts_per_unit(axis_idx));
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
static inline void rot_a(float& x, float& y, float& z, float ca, float sa) {
    (void)x;
    const float ny = y * ca - z * sa;
    const float nz = y * sa + z * ca;
    y = ny; z = nz;
}
static inline void rot_b(float& x, float& y, float& z, float cb, float sb) {
    (void)y;
    const float nx =  x * cb + z * sb;
    const float nz = -x * sb + z * cb;
    x = nx; z = nz;
}
static inline void rot_c(float& x, float& y, float& z, float cc, float sc) {
    (void)z;
    const float nx = x * cc - y * sc;
    const float ny = x * sc + y * cc;
    x = nx; y = ny;
}

// Apply the composed rotation R to (vx, vy, vz) and write to (ox, oy, oz).
// Convention: token "XY" composes R = R_X · R_Y, i.e. apply Y FIRST then
// X. So CB applies B first, then C — same as the previous behaviour.
static void rotate_axes(float vx, float vy, float vz,
                        float ca, float sa,
                        float cb, float sb,
                        float cc, float sc,
                        Runtime::TcpOrder order,
                        float& ox, float& oy, float& oz) {
    float x = vx, y = vy, z = vz;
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

    const float alpha_rad = (static_cast<float>(a_counts) / cpu) * kernel::util::math::kDegToRad;
    const float beta_rad  = (static_cast<float>(b_counts) / cpu) * kernel::util::math::kDegToRad;
    const float gamma_rad = (static_cast<float>(c_counts) / cpu) * kernel::util::math::kDegToRad;
    const float ca = cos_approx(alpha_rad), sa = sin_approx(alpha_rad);
    const float cb = cos_approx(beta_rad),  sb = sin_approx(beta_rad);
    const float cc = cos_approx(gamma_rad), sc = sin_approx(gamma_rad);

    if (tcp_mode_ == TcpMode::Head) {
        const float lx = static_cast<float>(tool_vec_counts[0]);
        const float ly = static_cast<float>(tool_vec_counts[1]);
        const float lz = static_cast<float>(tool_vec_counts[2]);
        float xw = 0.0f, yw = 0.0f, zw = 0.0f;
        rotate_axes(lx, ly, lz, ca, sa, cb, sb, cc, sc, tcp_order_, xw, yw, zw);
        out_spindle_counts[0] = tip_counts[0] + round_to_i32(xw);
        out_spindle_counts[1] = tip_counts[1] + round_to_i32(yw);
        out_spindle_counts[2] = tip_counts[2] + round_to_i32(zw);
        return;
    }

    // Tail mode: rotate workpiece-frame tip around pivot, then add fixed spindle G43 length.
    const float dx = static_cast<float>(tip_counts[0] - tcp_pivot_x_);
    const float dy = static_cast<float>(tip_counts[1] - tcp_pivot_y_);
    const float dz = static_cast<float>(tip_counts[2] - tcp_pivot_z_);
    float rx = 0.0f, ry = 0.0f, rz = 0.0f;
    rotate_axes(dx, dy, dz, ca, sa, cb, sb, cc, sc, tcp_order_, rx, ry, rz);
    out_spindle_counts[0] = tcp_pivot_x_ + round_to_i32(rx) + tool_vec_counts[0];
    out_spindle_counts[1] = tcp_pivot_y_ + round_to_i32(ry) + tool_vec_counts[1];
    out_spindle_counts[2] = tcp_pivot_z_ + round_to_i32(rz) + tool_vec_counts[2];
}

static bool resolve_targets(Runtime::ChannelState& state,
                            Runtime& runtime,
                            size_t channel,
                            const ParsedLine& parsed,
                            int32_t targets[motion::MAX_AXES],
                            uint64_t& axis_mask,
                            int32_t out_tip_targets[3] = nullptr) {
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
    if (!any_delta) {
        state.tool_tip_pos[0] = tip_targets[0];
        state.tool_tip_pos[1] = tip_targets[1];
        state.tool_tip_pos[2] = tip_targets[2];
        return true;
    }

    uint64_t min_t_final_us = 0;
    if (state.motion_mode != MotionMode::Rapid) {
        const uint32_t feed_cps = feed_cps_for_state(state, channel);
        if (feed_cps > 0) {
            uint32_t path_counts;
            if (state.tcp_active) {
                const int64_t dx = static_cast<int64_t>(tip_targets[0]) - state.tool_tip_pos[0];
                const int64_t dy = static_cast<int64_t>(tip_targets[1]) - state.tool_tip_pos[1];
                const int64_t dz = static_cast<int64_t>(tip_targets[2]) - state.tool_tip_pos[2];
                auto sq = [](int64_t v) -> double {
                    const double a = static_cast<double>(v < 0 ? -v : v);
                    return a * a;
                };
                const double sum_sq = sq(dx) + sq(dy) + sq(dz);
                path_counts = static_cast<uint32_t>(sqrt_approx(static_cast<float>(sum_sq)));
            } else {
                path_counts = combined_path_counts(state.targets, targets, axis_mask);
            }
            if (path_counts > 0) {
                min_t_final_us = (static_cast<uint64_t>(path_counts) * 1'000'000ULL) / feed_cps;
            }
        }
    } else if (state.override_active && channel < motion::g_motion.channel_count()) {
        // Honour channel rapid override (permille < 1000 slows G0).
        const uint16_t rapid_pm = motion::g_motion.channel(channel).overrides.rapid_permille;
        if (rapid_pm > 0 && rapid_pm < 1000u) {
            uint64_t max_t = 0;
            for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
                if ((axis_mask & (1ull << ax)) == 0) continue;
                const auto& a = motion::g_motion.axis(ax);
                const int32_t vmax = a.natural_vmax_cps > 0 ? a.natural_vmax_cps : a.vmax_cps;
                if (vmax <= 0) continue;
                const int64_t d = static_cast<int64_t>(targets[ax]) - state.targets[ax];
                const uint64_t ad = static_cast<uint64_t>(d < 0 ? -d : d);
                const uint64_t eff_v = (static_cast<uint64_t>(vmax) * rapid_pm) / 1000u;
                if (eff_v == 0) continue;
                const uint64_t t_us = (ad * 1'000'000ULL) / eff_v;
                if (t_us > max_t) max_t = t_us;
            }
            min_t_final_us = max_t;
        }
    }

    uint16_t block_id = 0;
    const bool ok = motion::g_motion.sync_move(
        axis_mask, targets, 0, 1, 3, 20000, false, min_t_final_us, &block_id, state.run_epoch);
    if (!ok) {
        set_fault(state, "sync_move failed");
        return false;
    }
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
        if ((axis_mask & (1ull << ax)) != 0) state.targets[ax] = targets[ax];
    }
    state.tool_tip_pos[0] = tip_targets[0];
    state.tool_tip_pos[1] = tip_targets[1];
    state.tool_tip_pos[2] = tip_targets[2];
    if (block_id != 0) state.last_dispatched_block_id = block_id;
    return true;
}

static bool plan_arc(Runtime::ChannelState& state,
                     Runtime& runtime,
                     size_t channel,
                     const ParsedLine& parsed) {
    int32_t targets[motion::MAX_AXES]{};
    uint64_t axis_mask = 0;
    // Note: resolve_targets may return false for full-circle arcs like `G2 I10`
    // that omit X/Y words; targets[] is still initialized to state.targets[].
    (void)resolve_targets(state, runtime, channel, parsed, targets, axis_mask);

    // Right-handed plane axes (primary u, secondary v) so u x v = +normal:
    //   G17 (XY): u=X, v=Y, linear=Z (I, J)
    //   G18 (XZ): u=Z, v=X, linear=Y (K, I) — Z x X = +Y per ISO 6983 / RS-274
    //   G19 (YZ): u=Y, v=Z, linear=X (J, K)
    char primary_letter = 'X';
    char secondary_letter = 'Y';
    char linear_letter = 'Z';
    float center_primary_off = 0.0f;
    float center_secondary_off = 0.0f;
    bool has_primary_off = false;
    bool has_secondary_off = false;
    switch (state.plane) {
        case Plane::XY:
            primary_letter = 'X'; secondary_letter = 'Y'; linear_letter = 'Z';
            center_primary_off = parsed.i_word; center_secondary_off = parsed.j_word;
            has_primary_off = parsed.has_i; has_secondary_off = parsed.has_j;
            break;
        case Plane::XZ:
            primary_letter = 'Z'; secondary_letter = 'X'; linear_letter = 'Y';
            center_primary_off = parsed.k_word; center_secondary_off = parsed.i_word;
            has_primary_off = parsed.has_k; has_secondary_off = parsed.has_i;
            break;
        case Plane::YZ:
            primary_letter = 'Y'; secondary_letter = 'Z'; linear_letter = 'X';
            center_primary_off = parsed.j_word; center_secondary_off = parsed.k_word;
            has_primary_off = parsed.has_j; has_secondary_off = parsed.has_k;
            break;
    }
    uint8_t primary_axis = 0;
    uint8_t secondary_axis = 0;
    if (!runtime.resolve_axis_word(channel, primary_letter, primary_axis) ||
        !runtime.resolve_axis_word(channel, secondary_letter, secondary_axis)) {
        set_fault(state, "arc plane axes unavailable");
        return false;
    }

    uint8_t linear_axis = 0;
    const bool has_linear_axis = runtime.resolve_axis_word(channel, linear_letter, linear_axis);
    const int32_t start_primary = state.targets[primary_axis];
    const int32_t start_secondary = state.targets[secondary_axis];
    const int32_t start_linear = has_linear_axis ? state.targets[linear_axis] : 0;
    const int32_t end_primary = targets[primary_axis];
    const int32_t end_secondary = targets[secondary_axis];
    const int32_t end_linear = has_linear_axis ? targets[linear_axis] : 0;
    int32_t center_primary = 0;
    int32_t center_secondary = 0;
    if (has_primary_off || has_secondary_off) {
        center_primary = start_primary + units_to_counts_for_axis(state, primary_axis, center_primary_off, false);
        center_secondary = start_secondary + units_to_counts_for_axis(state, secondary_axis, center_secondary_off, false);
    } else if (parsed.has_r) {
        float solved_u = 0.0f;
        float solved_v = 0.0f;
        const float r_counts = static_cast<float>(units_to_counts_for_axis(state, primary_axis, parsed.r_word, false));
        if (!solve_arc_center_from_radius(static_cast<float>(start_primary), static_cast<float>(start_secondary),
                                          static_cast<float>(end_primary), static_cast<float>(end_secondary),
                                          r_counts, state.motion_mode, solved_u, solved_v)) {
            set_fault(state, "invalid arc R radius");
            return false;
        }
        center_primary = round_to_i32(solved_u);
        center_secondary = round_to_i32(solved_v);
    } else {
        set_fault(state, "arc missing I/J/K or R");
        return false;
    }
    const float start_dx = static_cast<float>(start_primary - center_primary);
    const float start_dy = static_cast<float>(start_secondary - center_secondary);
    const float end_dx = static_cast<float>(end_primary - center_primary);
    const float end_dy = static_cast<float>(end_secondary - center_secondary);
    const float radius = sqrt_approx(start_dx * start_dx + start_dy * start_dy);
    const float end_radius = sqrt_approx(end_dx * end_dx + end_dy * end_dy);
    if (radius <= 0.5f) {
        set_fault(state, "zero arc radius");
        return false;
    }
    const float rad_tol = (radius * 0.05f > 5.0f) ? (radius * 0.05f) : 5.0f;
    if (absf(radius - end_radius) > rad_tol) {
        set_fault(state, "arc radius mismatch");
        return false;
    }

    const float start_angle = atan2_approx(start_dy, start_dx);
    const float end_angle = atan2_approx(end_dy, end_dx);
    const float delta_angle = arc_delta_for_mode(start_angle, end_angle, state.motion_mode);
    constexpr float kChordTolCounts = 1.0f;
    uint16_t segments = 4;
    if (radius > kChordTolCounts) {
        const float ratio = 1.0f - kChordTolCounts / radius;
        const float theta_max = 2.0f * acos_approx(ratio);
        if (theta_max > 1e-4f) {
            const float n = absf(delta_angle) / theta_max;
            int32_t want = static_cast<int32_t>(n) + 1;
            if (want < 4) want = 4;
            if (want > 256) want = 256;
            segments = static_cast<uint16_t>(want);
        }
    }

    auto& arc = state.arc;
    arc.active = true;
    arc.primary_axis = primary_axis;
    arc.secondary_axis = secondary_axis;
    arc.linear_axis = linear_axis;
    arc.has_linear_axis = has_linear_axis;
    arc.axis_mask = axis_mask | (1ull << primary_axis) | (1ull << secondary_axis);
    if (has_linear_axis && (parsed.axis_words[axis_letter_index(linear_letter)] || start_linear != end_linear)) {
        arc.axis_mask |= (1ull << linear_axis);
    }
    arc.start_primary = start_primary;
    arc.start_secondary = start_secondary;
    arc.start_linear = start_linear;
    arc.end_primary = end_primary;
    arc.end_secondary = end_secondary;
    arc.end_linear = end_linear;
    arc.center_primary = center_primary;
    arc.center_secondary = center_secondary;
    arc.radius = radius;
    arc.start_angle = start_angle;
    arc.delta_angle = delta_angle;
    arc.total_segments = segments;
    arc.current_segment = 0;
    return true;
}

static bool advance_arc(Runtime::ChannelState& state, size_t channel) {
    auto& arc = state.arc;
    if (!arc.active || arc.total_segments == 0) return false;
    ++arc.current_segment;
    const bool last = arc.current_segment >= arc.total_segments;
    int32_t targets[motion::MAX_AXES]{};
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) targets[ax] = state.targets[ax];

    if (last) {
        targets[arc.primary_axis] = arc.end_primary;
        targets[arc.secondary_axis] = arc.end_secondary;
        if (arc.has_linear_axis) targets[arc.linear_axis] = arc.end_linear;
    } else {
        const float t = static_cast<float>(arc.current_segment) / static_cast<float>(arc.total_segments);
        const float angle = arc.start_angle + arc.delta_angle * t;
        targets[arc.primary_axis] = arc.center_primary + round_to_i32(arc.radius * cos_approx(angle));
        targets[arc.secondary_axis] = arc.center_secondary + round_to_i32(arc.radius * sin_approx(angle));
        if (arc.has_linear_axis) {
            const float linear = static_cast<float>(arc.start_linear) +
                                 static_cast<float>(arc.end_linear - arc.start_linear) * t;
            targets[arc.linear_axis] = round_to_i32(linear);
        }
    }

    bool any_delta = false;
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
        if ((arc.axis_mask & (1ull << ax)) != 0 && targets[ax] != state.targets[ax]) {
            any_delta = true;
            break;
        }
    }
    if (!any_delta) {
        if (last) arc.active = false;
        return true;
    }

    const uint32_t feed_cps = feed_cps_for_state(state, channel);
    uint64_t min_t_final_us = 0;
    if (feed_cps > 0) {
        const float arc_seg_len =
            arc.radius * absf(arc.delta_angle) /
            static_cast<float>(arc.total_segments);
        float linear_seg_len = 0.0f;
        if (arc.has_linear_axis) {
            linear_seg_len = static_cast<float>(arc.end_linear - arc.start_linear) /
                             static_cast<float>(arc.total_segments);
            if (linear_seg_len < 0.0f) linear_seg_len = -linear_seg_len;
        }
        const float combined = sqrt_approx(
            arc_seg_len * arc_seg_len + linear_seg_len * linear_seg_len);
        if (combined > 0.0f) {
            min_t_final_us = static_cast<uint64_t>(
                (combined * 1'000'000.0f) / static_cast<float>(feed_cps));
        }
    }

    uint16_t arc_block_id = 0;
    const bool ok = motion::g_motion.sync_move(
        arc.axis_mask, targets, 0, 1, 3, 20000, false, min_t_final_us, &arc_block_id, state.run_epoch);
    if (!ok) {
        set_fault(state, "arc sync_move failed");
        return false;
    }
    if (arc_block_id != 0) state.last_dispatched_block_id = arc_block_id;
    for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
        if ((arc.axis_mask & (1ull << ax)) != 0) state.targets[ax] = targets[ax];
    }
    if (last) {
        uint8_t x_idx = 0, y_idx = 1, z_idx = 2;
        if (g_runtime.resolve_axis_word(channel, 'X', x_idx)) {
            state.tool_tip_pos[0] = state.targets[x_idx] - tool_length_counts(state, 'X');
        }
        if (g_runtime.resolve_axis_word(channel, 'Y', y_idx)) {
            state.tool_tip_pos[1] = state.targets[y_idx] - tool_length_counts(state, 'Y');
        }
        if (g_runtime.resolve_axis_word(channel, 'Z', z_idx)) {
            state.tool_tip_pos[2] = state.targets[z_idx] - tool_length_counts(state, 'Z');
        }
        arc.active = false;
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
    if (parsed.has_q && parsed.q_float > 0.0f) {
        state.cycle_q_counts = units_to_counts_for_axis(state, z_idx, parsed.q_float, false);
    }
    if (parsed.has_p && parsed.p_float >= 0.0f) {
        state.cycle_p_ms = static_cast<uint64_t>(parsed.p_float + 0.5f);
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
        uint64_t min_t = 0;
        if (feed_move) {
            const uint32_t fcps = feed_cps_for_state(state, channel);
            if (fcps > 0) {
                const uint32_t path = combined_path_counts(state.targets, tgt, mask);
                if (path > 0) min_t = (static_cast<uint64_t>(path) * 1'000'000ULL) / fcps;
            }
        }
        uint16_t bid = 0;
        if (!motion::g_motion.sync_move(mask, tgt, 0, 1, 3, 20000, false, min_t, &bid, state.run_epoch)) {
            set_fault(state, "cycle sync_move failed");
            return false;
        }
        if (bid != 0) state.last_dispatched_block_id = bid;
        for (size_t ax = 0; ax < motion::MAX_AXES; ++ax) {
            if ((mask & (1ull << ax)) != 0) state.targets[ax] = tgt[ax];
        }
        if (cy.has_x && (mask & (1ull << cy.x_axis))) {
            state.tool_tip_pos[0] = state.targets[cy.x_axis] - tool_length_counts(state, 'X');
        }
        if (cy.has_y && (mask & (1ull << cy.y_axis))) {
            state.tool_tip_pos[1] = state.targets[cy.y_axis] - tool_length_counts(state, 'Y');
        }
        if (mask & (1ull << cy.z_axis)) {
            state.tool_tip_pos[2] = state.targets[cy.z_axis] - tool_length_counts(state, 'Z');
        }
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

static bool execute_home(Runtime::ChannelState& state,
                         Runtime& runtime,
                         size_t channel,
                         const ParsedLine& parsed) {
    if (channel >= motion::g_motion.channel_count()) return false;
    const auto& ch = motion::g_motion.channel(channel);
    const motion::HomingPlan plan = default_homing_plan();
    bool started = false;
    static constexpr char kAxisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
    for (uint8_t i = 0; i < ch.axis_count; ++i) {
        bool included = true;
        if (parsed.axis_words[0] || parsed.axis_words[1] || parsed.axis_words[2] ||
            parsed.axis_words[3] || parsed.axis_words[4] || parsed.axis_words[5]) {
            included = false;
            for (size_t word_idx = 0; word_idx < 6; ++word_idx) {
                uint8_t resolved = 0;
                if (parsed.axis_words[word_idx] &&
                    runtime.resolve_axis_word(channel, kAxisLetters[word_idx], resolved) &&
                    resolved == ch.axis_indices[i]) {
                    included = true;
                    break;
                }
            }
        }
        if (!included) continue;
        const uint8_t ax = ch.axis_indices[i];
        if (!motion::g_motion.start_homing(ax, plan, state.run_epoch)) return false;
        state.targets[ax] = 0;
        for (size_t w = 0; w < 3; ++w) {
            uint8_t resolved = 0;
            if (runtime.resolve_axis_word(channel, kAxisLetters[w], resolved) && resolved == ax) {
                state.tool_tip_pos[w] = 0;
            }
        }
        started = true;
    }
    return started;
}

// Does something that is not part of the path, right when the line is read?
static bool acts_at_once(const ParsedLine& parsed) noexcept {
    if (parsed.home || parsed.dwell) return true;
    for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) {
        switch (parsed.m_codes[mi]) {
            case 0: case 1: case 2: case 30:     // handled after the motion
            case 5: case 9:
            case 48: case 49:                    // override switch
            case 62: case 63:                    // tied to the path
                break;
            default:
                return true;
        }
    }
    return false;
}

static void stop_spindle(Runtime::ChannelState& state) noexcept {
    state.spindle = 0;
    const int spindle_axis = kernel::ui::operator_api::spindle_axis_index();
    if (spindle_axis >= 0) {
        (void)motion::g_motion.set_axis_velocity(static_cast<size_t>(spindle_axis), 0, state.run_epoch);
    }
}

// The door and the ladder's inhibit hold whatever is working, not just the
// start button. A machine that stands still is left alone, so that it can be
// jogged while it is being set up.
static void enforce_interlock() noexcept {
    if (motion::Kernel::cycle_permitted()) return;
    bool working = macros::g_runtime.moving() || probe::g_runtime.active() ||
                   motion::g_motion.spindle_commanded();
    for (size_t c = 0; c < programs::MAX_CHANNELS; ++c) working |= g_runtime.executing(c);
    if (working) motion::g_motion.interlock_hold();
}

bool Runtime::tick_channel(size_t channel) noexcept {
    auto& state = channels_[channel];
    if (state.state == State::Idle || state.state == State::Complete || state.state == State::Fault) return true;

    // A faulted axis has dropped the moves; the program cannot go on.
    if (state.state != State::Ready && channel < motion::g_motion.channel_count() &&
        motion::g_motion.channel(channel).state == motion::ChannelState::Fault) {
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
        if (macros::g_runtime.channel_fault(channel)) {
            state.state = State::Fault;
            return false;
        }
        if (macros::g_runtime.channel_done(channel)) {
            state.state = State::Running;
        }
        return true;
    }
    if (state.state == State::Dwell) {
        if (now_us() >= state.dwell_until_us) state.state = State::Running;
        return true;
    }
    if (state.state == State::Ready) return true;
    if (state.exact_stop ? !channel_motion_complete(channel) : !channel_settled(channel)) return true;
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
    if (state.cycle.active) {
        if (!channel_motion_complete(channel)) return true;
        if (!advance_canned_cycle(state, channel, now_us())) {
            return false;
        }
        return true;
    }
    if (state.arc.active) {
        for (size_t guard = 0; guard < motion::Axis::CHAIN_DEPTH * 2; ++guard) {
            if (!channel_settled(channel)) break;
            if (!state.arc.active) break;
            if (!advance_arc(state, channel)) {
                return false;
            }
        }
        return true;
    }

    // What the last line wanted done after its motion.
    if (state.spindle_off_after || state.coolant_off_after || state.ending) {
        if (!channel_motion_complete(channel) || state.pending_outputs_count > 0) return true;
        if (state.spindle_off_after) stop_spindle(state);
        if (state.coolant_off_after) {
            state.coolant_mist = false;
            state.coolant_flood = false;
            (void)automation::signals::set_named_signal_bool("coolant_mist", false);
            (void)automation::signals::set_named_signal_bool("coolant_flood", false);
        }
        state.spindle_off_after = state.coolant_off_after = false;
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

    char line[256];
    size_t next_offset = state.text_offset;
    copy_line(program->text.data(), program->text_size, state.text_offset, line, sizeof(line), next_offset);

    ParsedLine parsed{};
    const bool has_code = parse_line(line, parsed);
    // A line is read long before the machine gets to it. What does not travel
    // with the path has to wait here until the machine has caught up.
    if (has_code && acts_at_once(parsed) && !channel_motion_complete(channel)) return true;
    state.text_offset = next_offset;
    ++state.line;
    if (!has_code) return true;

    ++state.block;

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
    if (parsed.set_feed) state.feed = parsed.feed;
    if (parsed.set_spindle) state.spindle = parsed.spindle;

    if (parsed.select_work >= 0 &&
        !offsets::g_service.select_work(static_cast<size_t>(parsed.select_work))) {
        set_fault(state, "invalid work offset");
        return false;
    }
    if (parsed.select_work >= 0) state.active_work = static_cast<size_t>(parsed.select_work);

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
        const auto& tos = offsets::g_service.tool_offsets()[tool];
        uint8_t ax_x = 0, ax_y = 1, ax_z = 2;
        const float cx = resolve_axis_word(channel, 'X', ax_x) ? motion::g_motion.counts_per_unit(ax_x) : motion::DEFAULT_COUNTS_PER_UNIT;
        const float cy = resolve_axis_word(channel, 'Y', ax_y) ? motion::g_motion.counts_per_unit(ax_y) : motion::DEFAULT_COUNTS_PER_UNIT;
        const float cz = resolve_axis_word(channel, 'Z', ax_z) ? motion::g_motion.counts_per_unit(ax_z) : motion::DEFAULT_COUNTS_PER_UNIT;
        state.tool_length_counts   = round_to_i32(tos.length   * cz);
        state.tool_length_x_counts = round_to_i32(tos.length_x * cx);
        state.tool_length_y_counts = round_to_i32(tos.length_y * cy);
    }
    if (parsed.tcp_cancel) (void)set_tcp_active(channel, false);
    if (parsed.tcp_enable) (void)set_tcp_active(channel, true);

    if (parsed.g92_cancel) {
        for (int k = 0; k < 6; ++k) state.g92_offset[k] = 0;
        return true;
    }
    if (parsed.g92_set) {
        static constexpr char kAxisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
        for (size_t word_idx = 0; word_idx < 6; ++word_idx) {
            if (!parsed.axis_words[word_idx]) continue;
            uint8_t axis_idx = 0;
            if (!resolve_axis_word(channel, kAxisLetters[word_idx], axis_idx)) continue;
            const bool rot = is_rotary_letter(kAxisLetters[word_idx]);
            const int32_t prog_cnt = units_to_counts_for_axis(state, axis_idx, parsed.axis_values[word_idx], rot);
            const int32_t wcs_cnt = work_offset_counts(state, kAxisLetters[word_idx], axis_idx);
            const int32_t cur = (word_idx < 3) ? state.tool_tip_pos[word_idx] : state.targets[axis_idx];
            state.g92_offset[word_idx] = cur - wcs_cnt - prog_cnt;
        }
        return true;
    }

    if (parsed.home) {
        if (!execute_home(state, *this, channel, parsed)) {
            set_fault(state, "homing start failed");
            return false;
        }
        return true;
    }

    // Execute all M-codes on this line in order. Non-blocking M-codes (M3/4/5,
    // M6, M7/8/9, M10/11, M48/49, M62-65) do NOT suppress motion words on the
    // same block (e.g. `M3 S1200 M8 G0 X10`). M5, M9 and the program end come
    // after the block's own motion: a cut must not finish with a dead spindle.
    for (uint8_t mi = 0; mi < parsed.m_code_count; ++mi) {
        const long mc = parsed.m_codes[mi];
        if (mc == 0 || mc == 1 || mc == 2 || mc == 30) {
            state.ending = true;
            continue;
        }
        if (mc == 5) { state.spindle_off_after = true; continue; }
        if (mc == 9) { state.coolant_off_after = true; continue; }
        if (mc == 6) {
            if (!offsets::g_service.select_tool(state.pending_tool)) {
                set_fault(state, "tool select failed");
                return false;
            }
            state.active_tool = state.pending_tool;
            if (state.tool_length_active) {
                const auto& tos = offsets::g_service.tool_offsets()[state.active_tool];
                uint8_t ax_x = 0, ax_y = 1, ax_z = 2;
                const float cx = resolve_axis_word(channel, 'X', ax_x) ? motion::g_motion.counts_per_unit(ax_x) : motion::DEFAULT_COUNTS_PER_UNIT;
                const float cy = resolve_axis_word(channel, 'Y', ax_y) ? motion::g_motion.counts_per_unit(ax_y) : motion::DEFAULT_COUNTS_PER_UNIT;
                const float cz = resolve_axis_word(channel, 'Z', ax_z) ? motion::g_motion.counts_per_unit(ax_z) : motion::DEFAULT_COUNTS_PER_UNIT;
                state.tool_length_counts   = round_to_i32(tos.length   * cz);
                state.tool_length_x_counts = round_to_i32(tos.length_x * cx);
                state.tool_length_y_counts = round_to_i32(tos.length_y * cy);
            }
            continue;
        }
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
            if (parsed.p_word < 0) continue;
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
            const int spindle_axis = kernel::ui::operator_api::spindle_axis_index();
            if (spindle_axis >= 0) {
                int32_t speed = parsed.set_spindle ? parsed.spindle : state.spindle;
                if (speed < 0) speed = -speed;
                state.spindle = (mc == 4) ? -speed : speed;
                int32_t commanded = state.spindle;
                if (state.override_active && commanded != 0 &&
                    channel < motion::g_motion.channel_count()) {
                    const uint16_t permille =
                        motion::g_motion.channel(channel).overrides.spindle_permille;
                    commanded = static_cast<int32_t>(
                        (static_cast<int64_t>(commanded) * permille) / 1000);
                }
                motion::g_motion.set_axis_velocity(static_cast<size_t>(spindle_axis), commanded, state.run_epoch);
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
            const bool ok = motion::g_motion.arrive_at_barrier(channel, token, mask, 1, 3, 20000, state.run_epoch);
            if (!ok) {
                set_fault(state, "barrier arrive failed");
                return false;
            }
            state.barrier_token = token;
            state.barrier_mask = mask;
            state.state = State::WaitingBarrier;
            return true;
        }
        if (mc >= 300 && mc <= 399) {
            if (!macros::g_runtime.start_mcode(channel, static_cast<uint16_t>(mc))) {
                set_fault(state, "macro start failed");
                return false;
            }
            state.state = State::WaitingMacro;
            return true;
        }
    }

    if (parsed.dwell) {
        uint64_t dwell_us = 0;
        if (parsed.has_p && parsed.p_float > 0.0f) {
            dwell_us = static_cast<uint64_t>(parsed.p_float * 1000.0f);
        } else if (parsed.axis_words[0] && parsed.axis_values[0] > 0.0f) {
            // RS-274 allows `G4 X<seconds>` as an alternate dwell specifier.
            dwell_us = static_cast<uint64_t>(parsed.axis_values[0] * 1'000'000.0f);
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
    for (size_t channel = 0; channel < programs::MAX_CHANNELS; ++channel) {
        const bool executing = this->executing(channel);
        if (executing && halt_if_stopped(channel)) continue;
        if (executing && !motion::Kernel::cycle_permitted()) continue;
        // Let a stop finish ramping before dispatching (a program started
        // right after RESET, or while a released jog slows down).
        if (executing && motion::g_motion.stop_active()) continue;
        (void)tick_channel(channel);
        // The stop may have landed while the line above was dispatched.
        if (executing) (void)halt_if_stopped(channel);
    }
}

ChannelSnapshot Runtime::snapshot(size_t channel) const noexcept {
    ChannelSnapshot snap{};
    snap.channel = channel;
    if (channel >= programs::MAX_CHANNELS) return snap;
    const auto& st = channels_[channel];
    snap.state = st.state;
    snap.program_index = st.program_index;
    snap.line = st.line;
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
    snap.tcp_active = st.tcp_active;
    snap.exact_stop = st.exact_stop;
    snap.canned_cycle = st.canned_cycle;
    snap.cutter_comp = st.cutter_comp;
    snap.coolant_mist = st.coolant_mist;
    snap.coolant_flood = st.coolant_flood;
    snap.fault_line = st.fault_line;
    snap.fault_reason = st.fault_reason;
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

static bool wait_channel_complete_and_settled(size_t channel, uint64_t timeout_ms) noexcept {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    const uint64_t start_us = t ? t->get_system_time_us() : 0;
    const uint64_t limit_us = timeout_ms * 1000ULL;
    for (uint32_t iter = 0; iter < 30000; ++iter) {
        const auto snap = g_runtime.snapshot(channel);
        if (snap.state == State::Fault) return false;
        if (snap.state == State::Complete) {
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
              p.axis_words[0] && absf(p.axis_values[0] - 10.5f) < 1e-3f &&
              p.axis_words[1] && absf(p.axis_values[1] + 2.5f) < 1e-3f &&
              p.set_feed && p.feed == 600);

        ParsedLine p_skip{};
        check("parse_block_delete_and_percent",
              !parse_line("/ G0 X100", p_skip) && !parse_line("%", p_skip));

        ParsedLine p_multi{};
        const bool ok2 = parse_line("M3 S1800 M8 G0 X5", p_multi);
        check("parse_multi_mcode_with_motion",
              ok2 && p_multi.m_code_count == 2 && p_multi.m_codes[0] == 3 &&
              p_multi.m_codes[1] == 8 && p_multi.set_spindle && p_multi.spindle == 1800 &&
              p_multi.axis_words[0] && absf(p_multi.axis_values[0] - 5.0f) < 1e-3f);

        ParsedLine p_tcp{};
        const bool ok3 = parse_line("G43.4 H2 G98 G83 X1 Y2 Z-10 R2 Q3", p_tcp);
        check("parse_g43_4_and_g83",
              ok3 && p_tcp.tcp_enable && p_tcp.tool_length_enable && p_tcp.h_word == 2 &&
              p_tcp.set_canned_cycle == 83 && p_tcp.set_retract_mode && !p_tcp.retract_r_plane &&
              p_tcp.has_r && absf(p_tcp.r_word - 2.0f) < 1e-3f &&
              p_tcp.has_q && absf(p_tcp.q_word - 3.0f) < 1e-3f);

        ParsedLine p_g49{};
        const bool ok4 = parse_line("G49 G80 G92.1 G61 G41 D3", p_g49);
        check("parse_g49_g80_g92_1_g61_g41",
              ok4 && p_g49.tool_length_cancel && p_g49.tcp_cancel &&
              p_g49.set_canned_cycle == 0 && p_g49.g92_cancel &&
              p_g49.set_exact_stop && p_g49.set_cutter_comp == 1 && p_g49.d_word == 3);
    }

    // 2. Unified counts-per-unit & encoder resolution separation.
    {
        const float def_cpu = motion::g_motion.counts_per_unit(0);
        check("cpu_default_100", absf(def_cpu - motion::DEFAULT_COUNTS_PER_UNIT) < 1e-3f);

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

        const int32_t tip[3] = {5000, 2000, 3000};
        const int32_t lvec[3] = {0, 0, 10000}; // 100 mm straight tool
        int32_t sp0[3]{}, sp90[3]{}, spm90[3]{};
        g_runtime.compute_tcp_target(tip, lvec, 0, 0, 0, sp0);
        g_runtime.compute_tcp_target(tip, lvec, 0, 9000, 0, sp90);
        g_runtime.compute_tcp_target(tip, lvec, 0, -9000, 0, spm90);

        // Head B=0 must match 3-axis G43: Z_spindle = Z_tip + L.
        check("tcp_head_b0",
              near_i32(sp0[0], 5000, 2) && near_i32(sp0[1], 2000, 2) && near_i32(sp0[2], 13000, 2));
        // Head B=+90 deg: R_y(+90)*(0,0,L) = (+L, 0, 0) -> X_spindle = X_tip + L, Z_spindle = Z_tip.
        check("tcp_head_b90",
              near_i32(sp90[0], 15000, 5) && near_i32(sp90[1], 2000, 2) && near_i32(sp90[2], 3000, 5));
        check("tcp_head_bm90",
              near_i32(spm90[0], -5000, 5) && near_i32(spm90[1], 2000, 2) && near_i32(spm90[2], 3000, 5));

        // Tail mode: C=+90 deg rotates workpiece (100,0,0) -> (0,100,0) + fixed spindle L=50 in +Z.
        g_runtime.set_tcp_mode(Runtime::TcpMode::Tail);
        g_runtime.set_tcp_order(Runtime::TcpOrder::CA);
        g_runtime.set_tcp_pivot(0, 0, 0);
        const int32_t t_tip[3] = {10000, 0, 0};
        const int32_t t_lvec[3] = {0, 0, 5000};
        int32_t t_sp[3]{};
        g_runtime.compute_tcp_target(t_tip, t_lvec, 0, 0, 9000, t_sp);
        check("tcp_tail_c90",
              near_i32(t_sp[0], 0, 5) && near_i32(t_sp[1], 10000, 5) && near_i32(t_sp[2], 5000, 2));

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
            const float err5 = sqrt_approx(
                (pose5.position.x - target_mm.x) * (pose5.position.x - target_mm.x) +
                (pose5.position.y - target_mm.y) * (pose5.position.y - target_mm.y) +
                (pose5.position.z - target_mm.z) * (pose5.position.z - target_mm.z));
            check("tcp_chain_mill5axis", solved5 && err5 < 0.05f);

            // Runtime chain hook round-trip.
            g_runtime.set_tcp_chain(&ch5);
            const int32_t tip_c[3] = {4500, -2000, 3500};
            const int32_t lv_c[3]  = {0, 0, 8000};
            int32_t sp_c[3]{};
            g_runtime.compute_tcp_target(tip_c, lv_c, 0, 2500, 4000, sp_c);
            const size_t xi = render::kinematic::find_axis_by_name(ch5, "X");
            const size_t yi = render::kinematic::find_axis_by_name(ch5, "Y");
            const size_t zi = render::kinematic::find_axis_by_name(ch5, "Z");
            const int32_t ex = (xi < ch5.axis_count) ? round_to_i32(ch5.axes[xi].position * 100.0f) : 0;
            const int32_t ey = (yi < ch5.axis_count) ? round_to_i32(ch5.axes[yi].position * 100.0f) : 0;
            const int32_t ez = (zi < ch5.axis_count) ? round_to_i32(ch5.axes[zi].position * 100.0f) : 0;
            check("tcp_runtime_chain_hook",
                  near_i32(sp_c[0], ex, 2) && near_i32(sp_c[1], ey, 2) && near_i32(sp_c[2], ez, 2));

            static render::kinematic::KinematicChain chmt;
            render::kinematic::create_standard_machine(chmt, render::kinematic::MachineType::MillTurn2Channel);
            const auto frmt = render::kinematic::find_tool_frames(chmt);
            const size_t bi = render::kinematic::find_axis_by_name(chmt, "B");
            if (bi < chmt.axis_count) chmt.axes[bi].position = 35.0f;
            const bool solvedmt = render::kinematic::solve_tcp_linear(chmt, frmt, target_mm, tip_local, false);
            const auto posemt = render::kinematic::compute_tool_pose(chmt, frmt, tip_local);
            const float errmt = sqrt_approx(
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
    //      G43.4/G49/G91, G28 homing, restart_at_line, fault reporting, and Preview.
    {
        // Snapshot & save state we mutate so we restore cleanly on exit.
        const size_t orig_sel0 = programs::g_store.selected(0);
        const auto* orig_p0 = programs::g_store.selected_program(0);
        static char saved_name[64]{};
        static char saved_text[programs::MAX_PROGRAM_SIZE]{};
        if (orig_p0) {
            kernel::util::safe_strcpy(saved_name, orig_p0->name, sizeof(saved_name));
            const size_t n = orig_p0->text_size < sizeof(saved_text) - 1 ? orig_p0->text_size : sizeof(saved_text) - 1;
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
                            near_i32(ax_x, 1770, 3) && near_i32(ax_y, 500, 3) && near_i32(ax_z, 1000, 3);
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
              near_i32(axis_actual(x_ax), 1500, 3));

        // Program C: G28 simulated homing completes cleanly and zeroes actual_pos.
        static constexpr char kProgC[] = "G28 X0 Y0 Z0\nM30\n";
        (void)programs::g_store.write_program(slot_name, kProgC);
        (void)g_runtime.load_selected(0);
        (void)g_runtime.start(0);
        const bool ok_c = wait_channel_complete_and_settled(0, 12000);
        const bool pass_c = ok_c &&
                            axis_actual(x_ax) == 0 &&
                            axis_actual(y_ax) == 0 &&
                            axis_actual(z_ax) == 0;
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
        check("sim_g28_homing", pass_c);

        // Program D: Bad arc radius mismatch sets State::Fault + fault_line + fault_reason.
        static constexpr char kProgBad[] =
            "G21 G90 G17\n"
            "G0 X0 Y0 Z0\n"
            "G2 X50 Y0 I1 J0 F1000\n";
        (void)programs::g_store.write_program(slot_name, kProgBad);
        (void)g_runtime.load_selected(0);
        (void)g_runtime.start(0);
        const bool ok_bad = wait_channel_complete_and_settled(0, 5000);
        const auto snap_bad = g_runtime.snapshot(0);
        check("fault_diagnostics_arc_mismatch",
              !ok_bad && snap_bad.state == State::Fault &&
              snap_bad.fault_line == 3 && snap_bad.fault_reason != nullptr);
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
        (void)programs::g_store.write_program(slot_name, kProgPrev);
        const auto* prev_entry = programs::g_store.selected_program(0);
        bool saw_rapid = false, saw_linear = false, saw_arc = false;
        if (prev_entry) {
            for (size_t i = 0; i < prev_entry->preview.point_count; ++i) {
                const uint8_t m = prev_entry->preview.point_modes[i];
                if (m == programs::PREVIEW_MODE_RAPID)  saw_rapid = true;
                if (m == programs::PREVIEW_MODE_LINEAR) saw_linear = true;
                if (m == programs::PREVIEW_MODE_ARC)    saw_arc = true;
            }
        }
        check("preview_wcs_and_modes",
              prev_entry && prev_entry->preview.valid &&
              absf(prev_entry->preview.work_offset_mm.x - 10.0f) < 1e-2f &&
              prev_entry->preview.max.x >= 29.9f &&
              saw_rapid && saw_linear && saw_arc &&
              prev_entry->preview.rapid_length_mm > 0.0f &&
              prev_entry->preview.cut_length_mm > 0.0f &&
              prev_entry->preview.estimated_time_s > 0.0f);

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
