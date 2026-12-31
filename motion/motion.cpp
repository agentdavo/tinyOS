// SPDX-License-Identifier: MIT OR Apache-2.0
//
// Motion kernel implementation. See motion.hpp for the design rationale.

#include "motion.hpp"
#include "miniOS.hpp"
#include "util.hpp"
#include "automation/signals.hpp"
#include "diag/jitter.hpp"
#include "ethercat/cia402.hpp"
#include "ethercat/master.hpp"
#include "machine/machine_registry.hpp"
#include "machine/machine_topology.hpp"
#include "../util_math.hpp"

#include <cstdlib>

extern "C" void early_uart_puts(const char*);

namespace motion {

Kernel g_motion;

// -----------------------------------------------------------------------------
// Kernel ctor — install two default channels split at MAX_AXES/2 (Phase 9.3).
//
// Today's default topology: ch0 "mill" owns axes 0..MAX_AXES/2-1 (16 axes),
// ch1 "lathe" owns axes MAX_AXES/2..MAX_AXES-1 (16 axes). This is the
// mill-turn layout the precision-budget design targets; real deployments
// will override it via the topology config file (task 9.8). Behaviourally
// equivalent to the pre-9.3 single-channel kernel for any workload that
// only touches axes 0..15 — ch1 simply sits idle.
// -----------------------------------------------------------------------------
Kernel::Kernel() noexcept : masters_{&ethercat::g_master_a, &ethercat::g_master_b} {
    static_assert(MAX_AXES <= 255, "axis_indices is uint8_t");
    static_assert(MAX_AXES % 2 == 0, "split assumes an even MAX_AXES");
    constexpr size_t half = MAX_AXES / 2;

    auto& ch0 = channels_[0];
    ch0.name[0]='m'; ch0.name[1]='i'; ch0.name[2]='l'; ch0.name[3]='l'; ch0.name[4]=0;
    for (size_t i = 0; i < half; ++i) {
        ch0.axis_indices[i] = static_cast<uint8_t>(i);
    }
    ch0.axis_count = static_cast<uint8_t>(half);
    ch0.state      = ChannelState::Running;

    auto& ch1 = channels_[1];
    ch1.name[0]='l'; ch1.name[1]='a'; ch1.name[2]='t'; ch1.name[3]='h'; ch1.name[4]='e'; ch1.name[5]=0;
    for (size_t i = 0; i < half; ++i) {
        ch1.axis_indices[i] = static_cast<uint8_t>(half + i);
    }
    ch1.axis_count = static_cast<uint8_t>(half);
    ch1.state      = ChannelState::Running;

    channel_count_ = 2;
}

namespace {

// Delegates to TimerDriverOps::wait_until_ns — HAL picks busy-spin vs WFI.
inline void wait_until_us(uint64_t target_us) {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    if (!t) return;
    t->wait_until_ns(target_us * 1000ULL);
}

inline uint64_t now_us() {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return t ? t->get_system_time_us() : 0;
}

// Status-word bit masks per CiA-402 (0x6041).
constexpr uint16_t SW_READY_TO_SWITCH_ON = 1u << 0;
constexpr uint16_t SW_SWITCHED_ON        = 1u << 1;
constexpr uint16_t SW_OPERATION_ENABLED  = 1u << 2;
constexpr uint16_t SW_FAULT              = 1u << 3;
constexpr uint16_t SW_VOLTAGE_ENABLED    = 1u << 4;
constexpr uint16_t SW_QUICK_STOP_N       = 1u << 5;   // 0 = quick-stop active
constexpr uint16_t SW_SWITCH_ON_DISABLED = 1u << 6;

} // namespace

// -----------------------------------------------------------------------------
// DriveStateMachine
// -----------------------------------------------------------------------------

DriveState DriveStateMachine::decode(uint16_t s) const noexcept {
    // Unified with `cia402::decode_state` — the motion-side enum is a
    // 1:1 mapping of the ethercat-side enum, we just re-tag. The
    // cia402 implementation handles the full CiA-402 §6.3 state
    // transition table; the older motion-side variant disagreed on
    // FaultReactionActive (`0x004F == 0x000F && !SOD`) vs the
    // cia402-side (`0x000F == 0x000F`). Trusting the ethercat
    // implementation since it's what the drive-side FSA walker
    // (`cia402::controlword_for_transition`) expects.
    switch (cia402::decode_state(s)) {
        case cia402::State::NotReadyToSwitchOn:  return DriveState::NotReady;
        case cia402::State::SwitchOnDisabled:    return DriveState::SwitchOnDisabled;
        case cia402::State::ReadyToSwitchOn:     return DriveState::ReadyToSwitchOn;
        case cia402::State::SwitchedOn:          return DriveState::SwitchedOn;
        case cia402::State::OperationEnabled:    return DriveState::OperationEnabled;
        case cia402::State::QuickStopActive:     return DriveState::QuickStopActive;
        case cia402::State::FaultReactionActive: return DriveState::FaultReactionActive;
        case cia402::State::Fault:               return DriveState::Fault;
    }
    return DriveState::NotReady;
}

uint16_t DriveStateMachine::next_control_word(uint16_t status, Mode mode) const noexcept {
    using CB = ControlwordBuilder;
    uint16_t cw = 0;
    const DriveState cur = decode(status);
    switch (cur) {
        case DriveState::Fault:
            // Pulse Fault-Reset; other bits cleared.
            cw = CB::FAULT_RESET;
            break;
        case DriveState::SwitchOnDisabled:
            // Step 1 of the two-step handshake: bits 1,2 up (shutdown command).
            cw = CB::ENABLE_VOLTAGE | CB::QUICK_STOP_N;
            break;
        case DriveState::ReadyToSwitchOn:
            // Switch On: add bit 0.
            cw = CB::SWITCH_ON | CB::ENABLE_VOLTAGE | CB::QUICK_STOP_N;
            break;
        case DriveState::SwitchedOn:
            // Enable Operation: add bit 3.
            cw = CB::SWITCH_ON | CB::ENABLE_VOLTAGE | CB::QUICK_STOP_N | CB::ENABLE_OPERATION;
            break;
        case DriveState::OperationEnabled:
            // Hold the operation-enabled pattern steady.
            cw = CB::SWITCH_ON | CB::ENABLE_VOLTAGE | CB::QUICK_STOP_N | CB::ENABLE_OPERATION;
            break;
        case DriveState::QuickStopActive:
            // Disable Voltage to exit quick-stop cleanly.
            cw = 0;
            break;
        case DriveState::FaultReactionActive:
        case DriveState::NotReady:
        default:
            cw = 0;
            break;
    }

    // Task 1.6 — servo-on is a two-step handshake. The drive MUST see
    // SwitchedOn before we add ENABLE_OPERATION; raising bits 0..3
    // simultaneously from SwitchOnDisabled skips the Switched-On latch
    // and the ClearPath rejects the transition (see clearpath_ec.md
    // "Servo-on is a two-step handshake"). The switch above never emits
    // all four bits except from the SwitchedOn / OperationEnabled
    // branches, which is exactly where the handshake allows it; if a
    // future edit breaks that, trap here in debug so it's caught at
    // source rather than as a mysterious drive Fault.
    const uint16_t enable_mask = CB::SWITCH_ON | CB::ENABLE_VOLTAGE |
                                  CB::QUICK_STOP_N | CB::ENABLE_OPERATION;
    if ((cw & enable_mask) == enable_mask &&
        cur != DriveState::SwitchedOn &&
        cur != DriveState::OperationEnabled) {
        // Refuse the illegal one-shot enable rather than trapping the whole
        // kernel on the motor-control hot path. Stripping ENABLE_OPERATION
        // keeps the drive in a safe, non-operational state (it can still
        // progress the normal handshake on a later cycle); a __builtin_trap
        // here would crash every axis on one drive's unexpected statusword.
        cw &= static_cast<uint16_t>(~CB::ENABLE_OPERATION);
    }

    return CB::sanitize(cw, mode);
}

uint16_t DriveStateMachine::stop_control_word(StopAction action, Mode mode) const noexcept {
    using CB = ControlwordBuilder;
    uint16_t cw = 0;
    switch (action) {
        case StopAction::QuickStop:
            // Clear bit 2 (QUICK_STOP_N = 0 triggers quick stop).
            cw = CB::ENABLE_VOLTAGE;
            break;
        case StopAction::Halt:
            // Halt requires Operation-Enabled bits plus bit 8.
            cw = CB::SWITCH_ON | CB::ENABLE_VOLTAGE | CB::QUICK_STOP_N |
                 CB::ENABLE_OPERATION | CB::HALT;
            break;
        case StopAction::Disable:
            // Shutdown pattern - bits 1,2 only.
            cw = CB::ENABLE_VOLTAGE | CB::QUICK_STOP_N;
            break;
        case StopAction::FaultReaction:
        case StopAction::Abort:
            cw = 0;  // Disable Voltage
            break;
    }
    return CB::sanitize(cw, mode);
}

// -----------------------------------------------------------------------------
// HomingEngine
// -----------------------------------------------------------------------------

const char* HomingEngine::phase_name(Phase p) noexcept {
    switch (p) {
        case Phase::Idle:       return "idle";
        case Phase::Fast:       return "fast";
        case Phase::Creep:      return "creep";
        case Phase::Triggered:  return "triggered";
        case Phase::BackingOff: return "backoff";
        case Phase::Done:       return "done";
        case Phase::Fault:      return "fault";
    }
    return "?";
}

void HomingEngine::start(const HomingPlan& plan) noexcept {
    plan_        = plan;
    phase_       = Phase::Fast;
    trigger_pos_ = 0;
    prev_level_  = false;
}

void HomingEngine::abort() noexcept {
    phase_ = Phase::Idle;
}

HomingEngine::Phase HomingEngine::step(uint16_t status,
                                       int32_t  pos,
                                       int16_t  torque_permille) noexcept {
    // Extract the trigger level. In a real build this would route to the
    // correct PDO slot per TriggerSource; for the kernel shape we compose the
    // "is the trigger asserted?" boolean.
    bool level = false;
    switch (plan_.trigger) {
        case TriggerSource::LimitSwitch:
            // Use bit 11/12 of statusword as a stand-in for limit inputs.
            level = (status & (plan_.approach_positive ? (1u << 14) : (1u << 15))) != 0;
            break;
        case TriggerSource::IndexPulse:
        case TriggerSource::TouchProbe:
            level = (status & (1u << 13)) != 0;  // Manufacturer-specific probe.
            break;
        case TriggerSource::TorqueThreshold: {
            int16_t t = torque_permille < 0 ? int16_t(-torque_permille) : torque_permille;
            level = t >= plan_.torque_threshold_permille;
            break;
        }
        case TriggerSource::EncoderPosition:
            // Reach a target absolute position with the right sign.
            level = plan_.approach_positive ? (pos >= plan_.backoff_counts)
                                            : (pos <= plan_.backoff_counts);
            break;
    }
    const bool edge = plan_.rising_edge ? (level && !prev_level_)
                                        : (!level && prev_level_);
    prev_level_ = level;

    switch (phase_) {
        case Phase::Idle:
        case Phase::Done:
        case Phase::Fault:
            break;
        case Phase::Fast:
            if (edge) {
                trigger_pos_ = pos;
                phase_       = Phase::Triggered;
            }
            break;
        case Phase::Triggered:
            phase_ = Phase::BackingOff;
            break;
        case Phase::BackingOff: {
            const int32_t delta = pos - trigger_pos_;
            const int32_t need  = plan_.approach_positive ? -plan_.backoff_counts
                                                          :  plan_.backoff_counts;
            const bool reached = plan_.approach_positive ? (delta <= need)
                                                         : (delta >= need);
            if (reached) phase_ = Phase::Creep;
            break;
        }
        case Phase::Creep:
            // Creep until a confirm edge re-asserts the trigger.
            if (edge) phase_ = Phase::Done;
            break;
    }
    return phase_;
}

// -----------------------------------------------------------------------------
// Axis helpers
// -----------------------------------------------------------------------------

bool Axis::tick_brake(uint64_t t_now) noexcept {
    switch (brake_phase) {
        case BrakePhase::Released:
            return true;
        case BrakePhase::Releasing:
            if (t_now - brake_t_start_us >= brake.release_delay_us) {
                brake_phase = BrakePhase::Released;
                return true;
            }
            return false;
        case BrakePhase::Engaging:
            if (t_now - brake_t_start_us >= brake.engage_delay_us) {
                brake_phase = BrakePhase::Engaged;
            }
            return false;
        case BrakePhase::Engaged:
        default:
            return false;
    }
}

void Axis::brake_follows_power(bool on, uint64_t t_now) noexcept {
    const bool opening = brake_phase == BrakePhase::Released ||
                         brake_phase == BrakePhase::Releasing;
    if (on == opening) return;
    brake_phase      = on ? BrakePhase::Releasing : BrakePhase::Engaging;
    brake_t_start_us = t_now;
}

void Axis::request_stop(StopAction action, uint64_t t_now) noexcept {
    if (drive) return;   // its brake follows the drive, see brake_follows_power()
    const StopKind kind = stops.for_action(action);
    // Coast and DynamicBrake disable the amplifier immediately but we still
    // honour Delay Disable Time if an external brake needs to latch first.
    // Decel/PositionHold keep the servo engaged and don't engage the brake.
    switch (kind) {
        case StopKind::PositionHold:
        case StopKind::Decel:
            // Servo stays live; brake stays released.
            break;
        case StopKind::DynamicBrake:
        case StopKind::Coast:
            if (brake_phase == BrakePhase::Released || brake_phase == BrakePhase::Releasing) {
                brake_phase      = BrakePhase::Engaging;
                brake_t_start_us = t_now;
            }
            break;
    }
}

void Axis::on_connection_lost(uint64_t t_now) noexcept {
    connection_lost = true;
    if (mode == Mode::CSP) {
        // CSP abrupt-stops on connection loss regardless of 0x6007.
        brake_phase      = BrakePhase::Engaging;
        brake_t_start_us = t_now;
        return;
    }
    request_stop(StopAction::Abort, t_now);
}

// -----------------------------------------------------------------------------
// Trajectory generator — simple time-optimal trapezoid.
//
// Each 200 µs call advances the commanded position by one step of
//   v = v + a*dt   (clamped to +/- vmax)
//   p = p + v*dt
// with a braking check: if stopping from current v at the current accel would
// overshoot `target`, we decelerate this tick instead of accelerating.
//
// Integer-only; units are counts, counts/s, counts/s^2. dt_us is microseconds.
// -----------------------------------------------------------------------------
// S-curve trajectory with jerk limiting
// Uses jerk_cps3 for smooth acceleration/deceleration transitions
// -----------------------------------------------------------------------------
void Axis::step_trajectory(uint32_t dt_us, double smooth_dt_us) noexcept {
    if (traj_state == TrajState::Holding) {
        // If a reverse-direction (or zero-start) block is waiting in the chain
        // ring after a full stop, pop it now so it never strands in Holding.
        kernel::core::ScopedISRLock lock(chain_lock);
        if (chain_count > 0 && chain[chain_head].valid) {
            const ChainEntry& head = chain[chain_head];
            if (active_block_id != 0 && last_completed_block_id != active_block_id) {
                last_completed_block_id = active_block_id;
            }
            target            = head.target;
            vmax_cps          = head.vmax_cps > 0 ? head.vmax_cps : natural_vmax_cps;
            active_block_id   = head.block_id;
            restore_vmax_cps  = 0;
            chain[chain_head].valid = false;
            chain_head = (chain_head + 1) % CHAIN_DEPTH;
            --chain_count;
            traj_state = TrajState::MoveReady;
        } else {
            target_velocity = 0;
            current_accel_cps2 = 0;
            pos_frac_num = 0;
            return;
        }
    }
    if (traj_state == TrajState::Idle) {
        target_velocity = 0;
        current_accel_cps2 = 0;
        pos_frac_num = 0;
        return;
    }

    if (smooth_us != 0) { step_smooth(smooth_dt_us); return; }

    // Power skiving: if spindle indexer is active, compute indexed position
    if (spindle_indexer.active && spindle_indexer.configured) {
        const int32_t indexed_target = spindle_indexer.compute_indexed_position(
            target, commanded_position);
        target = indexed_target;
    }

    if (traj_state == TrajState::MoveReady) {
        target_velocity       = 0;
        current_accel_cps2    = 0;
        max_following_error   = 0;
        traj_start_pos        = commanded_position;
        prev_target_velocity  = 0;
        pos_frac_num          = 0;
        traj_state            = TrajState::Accel;
    }

    const int32_t dist = target - commanded_position;
    if (dist == 0 && target_velocity == 0) {
        traj_state = TrajState::Holding;
        pos_frac_num = 0;
        return;
    }

    const int32_t dir         = (dist > 0) ? 1 : -1;
    const int32_t abs_dist   = dir > 0 ? dist : -dist;
    const int32_t abs_v      = target_velocity >= 0 ? target_velocity : -target_velocity;

    // S-curve profiling with jerk limiting
    // Compute jerk-limited acceleration for this tick
    int32_t jerk_limited_accel = accel_cps2;
    if (jerk_cps3 > 0 && dt_us > 0) {
        int64_t da_max = (int64_t)jerk_cps3 * (int64_t)dt_us / 1'000'000LL;
        if (da_max < 1) da_max = 1;
        const int32_t da = static_cast<int32_t>(da_max);
        
        // Smoothly approach target acceleration
        if (current_accel_cps2 < accel_cps2) {
            current_accel_cps2 += da;
            if (current_accel_cps2 > accel_cps2) current_accel_cps2 = accel_cps2;
        } else if (current_accel_cps2 > accel_cps2) {
            current_accel_cps2 -= da;
            if (current_accel_cps2 < accel_cps2) current_accel_cps2 = accel_cps2;
        }
        jerk_limited_accel = current_accel_cps2;
    }

    // Distance to brake from current velocity using jerk-limited accel
    int64_t stop_dist = 0;
    if (jerk_limited_accel > 0) {
        stop_dist = (int64_t)abs_v * abs_v;
        stop_dist /= (2LL * jerk_limited_accel);
    }

    // Determine phase and acceleration
    bool decel = false;
    if (stop_dist >= abs_dist) {
        decel = true;
        traj_state = TrajState::Decel;
    } else if (abs_v >= vmax_cps) {
        traj_state = TrajState::ConstantVel;
    } else {
        traj_state = TrajState::Accel;
    }

    // Apply acceleration or deceleration. Sign is direction-aware:
    //   dir > 0 accel:   a_tick = +|a|   (velocity grows positive)
    //   dir > 0 decel:   a_tick = -|a|   (velocity shrinks toward 0)
    //   dir < 0 accel:   a_tick = -|a|   (velocity grows negative)
    //   dir < 0 decel:   a_tick = +|a|   (velocity climbs toward 0)
    // The prior form unconditionally accelerated positive, so any axis
    // commanded toward a negative target with dir<0 walked the wrong way.
    int32_t a_tick = (decel ? -dir : dir) * jerk_limited_accel;

    const int64_t dv_num = (int64_t)a_tick * (int64_t)dt_us;
    int32_t dv = (int32_t)(dv_num / 1'000'000LL);
    if (dv == 0 && a_tick != 0) dv = (a_tick > 0) ? 1 : -1;

    target_velocity += dv;

    // Clamp to vmax and keep a positive approach crawl speed toward target so
    // deceleration never reverses past zero or freezes short of target.
    const int32_t dv_mag = (dv >= 0) ? dv : -dv;
    const int32_t crawl_v = (vmax_cps > 0 && dv_mag > vmax_cps) ? vmax_cps
                          : (dv_mag > 0 ? dv_mag : 1);
    if (dir > 0) {
        if (target_velocity > vmax_cps) target_velocity = vmax_cps;
        if (decel && target_velocity < crawl_v) target_velocity = crawl_v;
    } else {
        if (target_velocity < -vmax_cps) target_velocity = -vmax_cps;
        if (decel && target_velocity > -crawl_v) target_velocity = -crawl_v;
    }

    // Integrate position with sub-count (1e-6 count) fractional carryover so
    // slow feedrates and low-speed deceleration steps never truncate to dp=0.
    pos_frac_num += (int64_t)target_velocity * (int64_t)dt_us;
    const int32_t dp = (int32_t)(pos_frac_num / 1'000'000LL);
    pos_frac_num -= (int64_t)dp * 1'000'000LL;

    int32_t new_pos = commanded_position + dp;
    bool reached_target = false;
    if (dir > 0 && new_pos >= target) {
        new_pos = target;
        reached_target = true;
    } else if (dir < 0 && new_pos <= target) {
        new_pos = target;
        reached_target = true;
    }
    commanded_position = new_pos;

    if (reached_target) {
        // Look-ahead chain pop. Peek the head of the chain ring:
        //  - Same direction: swap to its target/vmax/block_id WITHOUT zeroing
        //    velocity so chained blocks cruise smoothly through collinear seams.
        //  - Reverse / zero-delta: stop to velocity 0, retire the current block,
        //    and pop the queued entry into MoveReady so it begins on the next
        //    cycle instead of stranding forever in Holding.
        kernel::core::ScopedISRLock lock(chain_lock);
        if (chain_count > 0) {
            const ChainEntry& head = chain[chain_head];
            if (head.valid) {
                const int32_t chain_delta = head.target - commanded_position;
                const int32_t chain_dir = chain_delta > 0 ? 1 : (chain_delta < 0 ? -1 : 0);
                if (active_block_id != 0) {
                    last_completed_block_id = active_block_id;
                }
                target            = head.target;
                vmax_cps          = head.vmax_cps > 0 ? head.vmax_cps : natural_vmax_cps;
                active_block_id   = head.block_id;
                restore_vmax_cps  = 0;
                chain[chain_head].valid = false;
                chain_head = (chain_head + 1) % CHAIN_DEPTH;
                --chain_count;
                if (chain_dir == dir && chain_dir != 0) {
                    prev_target_velocity = target_velocity;
                    return;
                }
                // Direction reversal (or zero-length chained block): come to a
                // clean zero-velocity stop and start the popped block next tick.
                target_velocity      = 0;
                prev_target_velocity = 0;
                current_accel_cps2   = 0;
                pos_frac_num         = 0;
                traj_state = (chain_dir == 0) ? TrajState::Holding : TrajState::MoveReady;
                return;
            }
        }
        target_velocity = 0;
        pos_frac_num = 0;
    }

    if (commanded_position == target && target_velocity == 0) {
        // No chain or chain in opposite direction — full stop.
        traj_state = TrajState::Holding;
        current_accel_cps2 = 0;
        pos_frac_num = 0;
        if (active_block_id != 0 && last_completed_block_id != active_block_id) {
            last_completed_block_id = active_block_id;
        }
    }

    prev_target_velocity = target_velocity;
}

// Along 35 u^4 - 84 u^5 + 70 u^6 - 20 u^7, u from 0 to 1 over the time of the move.
static double smooth_speed(double u) noexcept { const double k = u * (1.0 - u); return 140.0 * k * k * k; }

void Axis::step_smooth(double dt_us) noexcept {
    if (traj_state == TrajState::MoveReady) {
        traj_start_pos      = commanded_position;
        smooth_gone_us      = 0;
        max_following_error = 0;
        pos_frac_num        = 0;
    }
    smooth_gone_us += dt_us;
    if (smooth_gone_us >= smooth_us) {
        commanded_position   = target;
        target_velocity      = 0;
        prev_target_velocity = 0;
        smooth_us            = 0;
        traj_state           = TrajState::Holding;
        if (active_block_id != 0) last_completed_block_id = active_block_id;
        return;
    }
    const double u = static_cast<double>(smooth_gone_us) / smooth_us;
    const double way = static_cast<double>(target) - traj_start_pos;
    const double part = u * u * u * u * (35.0 - u * (84.0 - u * (70.0 - 20.0 * u)));
    const double at = way * part;
    commanded_position   = traj_start_pos + static_cast<int32_t>(at + (at < 0.0 ? -0.5 : 0.5));
    target_velocity      = static_cast<int32_t>(way * smooth_speed(u) * 1e6 / smooth_us);
    prev_target_velocity = target_velocity;
    traj_state           = u < 0.5 ? TrajState::Accel : TrajState::Decel;
}

// -----------------------------------------------------------------------------
// CSV (Cyclic Synchronous Velocity) trajectory step
// For spindle velocity control: commanded_position += target_velocity * dt
// -----------------------------------------------------------------------------
// One velocity step from `from` to `to`, halted at a soft limit it would
// cross. An axis already outside the envelope is not pulled back in, and may
// always move toward it.
static int32_t halt_at_soft_limit(const Axis& a, int32_t from, int32_t to) noexcept {
    if (!a.sw_limits_active) return to;
    if (to > from && to > a.sw_limit_pos_counts) {
        return from > a.sw_limit_pos_counts ? from : a.sw_limit_pos_counts;
    }
    if (to < from && to < a.sw_limit_neg_counts) {
        return from < a.sw_limit_neg_counts ? from : a.sw_limit_neg_counts;
    }
    return to;
}

// Most an axis may change speed in one step of `dt_us`.
static int32_t max_speed_step(const Axis& a, uint32_t dt_us) noexcept {
    if (a.accel_cps2 <= 0) return INT32_MAX;
    const int64_t dv = static_cast<int64_t>(a.accel_cps2) * dt_us / 1'000'000LL;
    return dv < 1 ? 1 : static_cast<int32_t>(dv);
}

void Axis::step_csv_trajectory(uint32_t dt_us, bool hold) noexcept {
    // CSV mode: velocity_goal is the velocity setpoint (counts/s)
    // commanded_position accumulates based on velocity (no position target)
    int64_t goal = hold ? 0 : velocity_goal;
    const int64_t v = target_velocity;
    if (jog_limited && sw_limits_active && v != 0 && accel_cps2 > 0) {
        // Brake in time for the soft limit ahead.
        const int64_t room = v > 0
            ? static_cast<int64_t>(sw_limit_pos_counts) - commanded_position
            : static_cast<int64_t>(commanded_position) - sw_limit_neg_counts;
        if (room >= 0 && v * v >= 2LL * accel_cps2 * room) goal = 0;
    }
    // A minimum step of 1 rpm implies 4000 rpm/s at 250 us. Integrate
    // fractional rpm for the table and for a speed-limited sync master.
    // Keep target_velocity on the approach side until the goal is reached
    // so neither an at-speed barrier nor end_velocity_mode fires early.
    if (counts_turns() && accel_cps2 > 0 &&
        (static_cast<int64_t>(accel_cps2)*dt_us < 1'000'000 || turn.micro_rpm)) {
        constexpr int64_t unit = 1'000'000;
        const int64_t speed = v*unit + turn.micro_rpm;
        const int64_t dv = static_cast<int64_t>(accel_cps2)*dt_us;
        const int64_t want = goal*unit;
        const int64_t next = want > speed+dv ? speed+dv : want < speed-dv ? speed-dv : want;
        int64_t whole = next/unit;
        if (whole == goal && next != want) whole += next < want ? -1 : 1;
        target_velocity = static_cast<int32_t>(whole);
        turn.micro_rpm = static_cast<int32_t>(next-whole*unit);
        const int64_t phase = next*dt_us + turn.phase_remainder;
        pos_frac_num += phase/unit;
        turn.phase_remainder = static_cast<int32_t>(phase%unit);
    } else {
        const int64_t dv = max_speed_step(*this, dt_us);
        if (goal > v + dv) goal = v + dv;
        if (goal < v - dv) goal = v - dv;
        target_velocity = static_cast<int32_t>(goal);
        pos_frac_num += static_cast<int64_t>(target_velocity) * dt_us;
    }
    const int32_t dp = (int32_t)(pos_frac_num / 1'000'000LL);
    pos_frac_num -= (int64_t)dp * 1'000'000LL;

    const int32_t next = commanded_position + dp;
    const int32_t allowed = jog_limited
        ? halt_at_soft_limit(*this, commanded_position, next) : next;
    if (allowed != next) {
        velocity_goal   = 0;
        target_velocity = 0;
        pos_frac_num    = 0;
    }
    commanded_position = allowed;

    // Update target_pos mirror for CLI
    target_pos.store(commanded_position, std::memory_order_relaxed);
    end_velocity_mode_at_rest();
}

void Axis::end_velocity_mode_at_rest() noexcept {
    // Decel = set_axis_velocity(0) asked for it. A jog halted by a soft limit
    // stays in velocity mode until its button is released.
    if (traj_state != TrajState::Decel || target_velocity != 0) return;
    kernel::core::ScopedISRLock lock(chain_lock);
    if (mode == Mode::CSV && velocity_goal == 0) settle_locked();
}

// One spindle turn per second at most, a quarter of a second to get there.
void Axis::step_align(uint32_t dt_us) noexcept {
    constexpr double kTop = 60e6, kAccel = 240e6;             // millionths of a unit
    const double dt = dt_us * 1e-6;
    const int64_t at = static_cast<int64_t>(commanded_position) * 1'000'000 + fine_part;
    const double left = static_cast<double>(turn.goal - at), dist = left < 0 ? -left : left;
    double v = turn.speed + kAccel * dt;
    if (v > kTop) v = kTop;
    // The speed it can still stop from, reckoned a step early.
    const double stop = kAccel * dt * (kernel::util::math::sqrt_d(1.0 + 8.0 * dist / (kAccel * dt * dt)) - 1.0) * 0.5;
    if (v > stop) v = stop;
    turn.speed = v;
    const int64_t step = static_cast<int64_t>(v * dt);
    int64_t to = turn.goal;
    if (dist > static_cast<double>(step) && step > 0) to = at + (left < 0 ? -step : step);
    commanded_position = static_cast<int32_t>(to / 1'000'000);
    fine_part          = static_cast<int32_t>(to % 1'000'000);
    target             = commanded_position;
    if (to != turn.goal) return;
    turn.speed    = 0.0;
    turn.aligning = false;
    turn.aligned.store(true, std::memory_order_release);
}

int32_t Axis::braking_step(uint32_t dt_us) const noexcept {
    if (smooth_us != 0) {
        const double u = static_cast<double>(smooth_gone_us) / smooth_us, next = u + static_cast<double>(dt_us) / smooth_us;
        if (u < 0.5) return 0;
        const double way = static_cast<double>(target) - traj_start_pos;
        const double less = (smooth_speed(u) - (next < 1.0 ? smooth_speed(next) : 0.0)) * (way < 0.0 ? -way : way) * 1e6 / smooth_us;
        return static_cast<int32_t>(less);
    }
    int64_t accel = accel_cps2;
    if (jerk_cps3 > 0) {
        const int64_t reached = current_accel_cps2 +
            static_cast<int64_t>(jerk_cps3) * dt_us / 1'000'000LL;
        if (reached < accel) accel = reached;
    }
    if (accel < 1) accel = 1;
    const int64_t v = target_velocity < 0 ? -static_cast<int64_t>(target_velocity) : target_velocity;
    int64_t dist = static_cast<int64_t>(target) - commanded_position;
    if (dist < 0) dist = -dist;
    // One step early: calling it braking too soon only delays a hold by it.
    if (v * v / (2 * accel) < dist - v * dt_us / 1'000'000LL - 1) return 0;
    return static_cast<int32_t>(accel * dt_us / 1'000'000LL);
}

void Axis::flush_chain_locked() noexcept {
    for (auto& e : chain) e = ChainEntry{};
    chain_head  = 0;
    chain_count = 0;
}

void Axis::begin_stop(int32_t velocity) noexcept {
    kernel::core::ScopedISRLock lock(chain_lock);
    flush_chain_locked();
    if (mode == Mode::Homing) homing.abort();
    jog_deadline_us.store(0, std::memory_order_relaxed);
    current_accel_cps2 = 0;
    velocity_goal      = 0;
    target_velocity    = velocity;
    smooth_us          = 0;
}

bool Axis::step_stop(uint32_t dt_us) noexcept {
    int32_t v = target_velocity;
    if (turn.aligning) {
        turn.aligning = false;
        turn.speed    = 0.0;
    }
    if (v != 0) {
        const int32_t mag = v > 0 ? v : -v;
        const int32_t dv  = max_speed_step(*this, dt_us);
        const int32_t left = dv >= mag ? 0 : mag - dv;
        v = v > 0 ? left : -left;
        target_velocity = v;

        pos_frac_num += static_cast<int64_t>(v) * dt_us;
        const int32_t dp = static_cast<int32_t>(pos_frac_num / 1'000'000LL);
        pos_frac_num -= static_cast<int64_t>(dp) * 1'000'000LL;
        commanded_position = halt_at_soft_limit(*this, commanded_position,
                                                commanded_position + dp);
        if (v != 0) {
            traj_state = TrajState::Decel;
            return false;
        }
    }
    kernel::core::ScopedISRLock lock(chain_lock);
    settle_locked();
    return true;
}

void Axis::settle_locked() noexcept {
    turn.micro_rpm = turn.phase_remainder = 0;
    if (mode == Mode::CSV || mode == Mode::Homing) mode = Mode::CSP;
    target               = commanded_position;
    velocity_goal        = 0;
    target_velocity      = 0;
    prev_target_velocity = 0;
    current_accel_cps2   = 0;
    pos_frac_num         = 0;
    // The interrupted block did not complete, so it is not reported as
    // completed: outputs gated on it (M62/M63) must not fire.
    active_block_id      = 0;
    restore_vmax_cps     = 0;
    smooth_us            = 0;                    // or the rest of the move would come after the stop
    jog_limited          = false;
    jog_deadline_us.store(0, std::memory_order_relaxed);
    if (natural_vmax_cps > 0) vmax_cps = natural_vmax_cps;
    if (traj_state != TrajState::Idle) traj_state = TrajState::Holding;
}

// -----------------------------------------------------------------------------
// Spindle gearing: convert RPM ratio to position ratio
// For power skiving: leader (spindle) RPM → follower (B-axis) position
// k_eff = (leader_rpm * leader_counts_per_rev) / (follower_counts_per_rev)
// -----------------------------------------------------------------------------
int32_t Axis::compute_spindle_gear_position(int32_t leader_actual_pos,
                                             int32_t leader_counts_per_rev,
                                             int32_t follower_base,
                                             int32_t k_num,
                                             int32_t k_den) const noexcept {
    if (k_den == 0) return follower_base;
    // Guard the CPR divisor — a drive whose counts_per_rev was never set
    // (defaults to 0) would otherwise integer-divide by zero and trap.
    if (leader_counts_per_rev == 0) return follower_base;

    // Convert leader position to revolutions
    const int64_t leader_revs = leader_actual_pos / leader_counts_per_rev;

    // Apply ratio: follower = leader_revs * k_num / k_den * follower_counts
    // We compute in leader units then scale to follower
    const int64_t follower_pos_64 = (leader_revs * k_num) / k_den;

    return follower_base + static_cast<int32_t>(follower_pos_64);
}

// -----------------------------------------------------------------------------
// Kernel
// -----------------------------------------------------------------------------

void Kernel::request_mode(size_t i, Mode mode) noexcept {
    if (i >= MAX_AXES) return;
    axes_[i].mode = mode;
}

bool Kernel::start_homing(size_t i, const HomingPlan& plan, uint32_t epoch) noexcept {
    if (i >= MAX_AXES) return false;
    kernel::core::ScopedISRLock lock(axes_[i].chain_lock);
    if (command_refused(i, epoch) || on_any_path(i) || turning(i)) return false;
    axes_[i].mode = Mode::Homing;
    axes_[i].homing.start(plan);
    stats_.homings_started.fetch_add(1, std::memory_order_relaxed);
    return true;
}

// -----------------------------------------------------------------------------
// Stopping — see motion.hpp "Stopping" for the contract.
// -----------------------------------------------------------------------------

bool Kernel::axis_stopping(size_t i) const noexcept {
    return i < MAX_AXES && (stop_bits() & (kStopAll | (1ull << i))) != 0;
}

bool Kernel::command_refused(size_t i, uint32_t epoch) const noexcept {
    if ((stop_bits() & (kStopAll | (1ull << i))) != 0) return true;
    if (estop_latched_.load(std::memory_order_acquire)) return true;
    // The drive is moving the axis by itself.
    const auto* drive = axes_[i].drive;
    if (drive && drive->in_homing()) return true;
    if (axes_[i].turn.changing() || axes_[i].turn.aligning || axes_[i].slaved) return true;
    if (axes_[i].turn.held.load(std::memory_order_acquire)) return true;
    // Nothing may wait for a drive or a fault: it would start by itself later.
    if (axes_[i].fault_latched) return true;
    if (drive && (!axes_[i].enabled || !drive->live())) return true;
    if (const auto* g = gantry_of(i)) {
        // One side is never moved alone, or while the other one is off.
        if (i == g->secondary_axis) return true;
        const Axis& other = axes_[g->secondary_axis];
        if (other.fault_latched || g->squaring ||
            (other.drive && (!other.enabled || !other.drive->live()))) return true;
    }
    return epoch != 0 && epoch != stop_epoch_.load(std::memory_order_acquire);
}

void Kernel::bump_stop_epoch() noexcept {
    if (stop_epoch_.fetch_add(1, std::memory_order_acq_rel) + 1u == 0u) {
        stop_epoch_.fetch_add(1, std::memory_order_acq_rel);   // skip 0
    }
}

void Kernel::stop_axis(size_t i) noexcept {
    if (i < MAX_AXES) stop_request_.fetch_or(1ull << i, std::memory_order_acq_rel);
}

void Kernel::stop_all() noexcept {
    bump_stop_epoch();
    stop_request_.fetch_or(kStopAll | kStopAxes, std::memory_order_acq_rel);
}

void Kernel::trip_estop() noexcept {
    estop_latched_.store(true, std::memory_order_release);
    stop_all();
}

bool Kernel::reset_motion() noexcept {
    stop_all();   // refuses new commands until the reset below has finished
    if ((machine::g_registry.safety_mask() & machine::Registry::SAFETY_ESTOP) != 0) {
        return false;
    }
    // Masters first: a latched master re-faults every axis on the next cycle.
    for (auto* m : masters_) {
        m->clear_deadline_fault();
        m->clear_dc_sync_fault();
        m->rearm_drives();
    }
    for (size_t i = 0; i < MAX_AXES; ++i) {
        Axis& a = axes_[i];
        if (a.fault_latched || (a.drive && a.drive->is_tripped())) (void)fault_reset(i);
        if (a.drive && !a.kept_off) a.enabled = true;
        a.turn.wanted.store(false, std::memory_order_release);   // a table is an axis again
    }
    estop_latched_.store(false, std::memory_order_release);
    // The motion thread un-faults the channels once the latches are clear.
    stop_request_.fetch_or(kStopReset | kStopAll | kStopAxes, std::memory_order_acq_rel);
    return true;
}

void Kernel::bind_touch(uint8_t master, uint8_t slave, uint8_t bit, size_t trigger) noexcept {
    auto& in = touch_.in[trigger];
    in.slave = slave; in.bit = bit; in.master = master;
}

void Kernel::arm_touch(size_t trigger) noexcept {
    touch_.armed.store(false, std::memory_order_release);
    touch_.which.store(static_cast<uint8_t>(trigger), std::memory_order_release);
    touch_.hit.store(false, std::memory_order_release);
    touch_.armed.store(true, std::memory_order_release);
}

void Kernel::cycle_touch() noexcept {
    for (size_t i = 0; i < TRIGGERS; ++i) {
        const auto& in = touch_.in[i];
        if (in.master < 2) touch_level(machine::read_input_bit(in.master, in.slave, in.bit), i);
    }
    if (!touch_.armed.load(std::memory_order_acquire) || !touch_active(touch_.which.load(std::memory_order_acquire))) return;
    for (size_t i = 0; i < MAX_AXES; ++i) touch_.at[i] = axes_[i].actual_pos.load(std::memory_order_relaxed);
    touch_.armed.store(false, std::memory_order_release);
    touch_.hit.store(true, std::memory_order_release);
}

void Kernel::axis_at_rest(size_t i) noexcept {
    stopping_.fetch_and(~(1ull << i), std::memory_order_acq_rel);
}

void Kernel::cycle_stop(uint64_t t_now) noexcept {
    // Hold-to-run deadman.
    const uint32_t jogged = jog_axes_.load(std::memory_order_acquire);
    for (size_t i = 0; jogged != 0 && i < MAX_AXES; ++i) {
        if ((jogged & (1u << i)) == 0) continue;
        const uint64_t deadline = axes_[i].jog_deadline_us.load(std::memory_order_relaxed);
        if (deadline != 0 && t_now > deadline) stop_axis(i);
    }

    uint64_t requested = stop_request_.load(std::memory_order_acquire);
    if (requested != 0) {
        int32_t speed[MAX_AXES];
        {
            // The axes of a path stop together, or the others would carry on
            // off the line. Under the lock a move is either dropped here or
            // refused, because the bits are up before it is released.
            kernel::core::ScopedISRLock lock(path_lock_);
            const uint64_t axes = requested & kStopAxes;
            for (auto& p : paths_) if (p.owned & axes) requested |= p.owned;
            stopping_.fetch_or(requested, std::memory_order_acq_rel);
            stop_request_.fetch_and(~requested, std::memory_order_acq_rel);
            for (size_t i = 0; i < MAX_AXES; ++i) speed[i] = moving_velocity(i);
            for (auto& p : paths_) {
                if ((p.owned & requested) == 0) continue;
                for (size_t i = 0; i < MAX_AXES; ++i) {
                    if (p.owned & (1ull << i)) axes_[i].on_path = false;
                }
                path_axes_.fetch_and(~p.owned, std::memory_order_acq_rel);
                p.head = p.count = p.replan = 0;
                for (auto& n : p.of_channel) n = 0;
                p.owned   = 0;
                p.started = false;
                p.s = p.v = p.ramp = 0.0;
            }
        }
        if (requested & kStopAll) gear_settle_ = 0;
        const bool estop = estop_latched_.load(std::memory_order_acquire);
        for (size_t i = 0; i < MAX_AXES; ++i) {
            if ((requested & (1ull << i)) == 0) continue;
            Axis& a = axes_[i];
            if (estop) a.spin_velocity_cps = 0;
            a.begin_stop(speed[i]);
            // An axis no channel owns is never cycled, so finish it here.
            if (!owner_of(i) && a.step_stop(DEFAULT_PERIOD_US)) axis_at_rest(i);
        }
    }

    const uint64_t active = stopping_.load(std::memory_order_acquire);
    if ((active & kStopAll) == 0 || (active & kStopAxes) != 0) return;
    if (stop_request_.load(std::memory_order_acquire) != 0) return;
    for (const auto& g : gears_) {
        if (!g.in_use) continue;
        if (++gear_settle_ < kGearSettleCycles) return;
        break;
    }
    finish_stop_all((active & kStopReset) != 0);
    stopping_.fetch_and(~(kStopAll | kStopReset), std::memory_order_acq_rel);
}

const Channel* Kernel::owner_of(size_t i) const noexcept {
    for (size_t c = 0; c < channel_count_; ++c) {
        for (uint8_t k = 0; k < channels_[c].axis_count; ++k) {
            if (channels_[c].axis_indices[k] == i) return &channels_[c];
        }
    }
    return nullptr;
}

int32_t Kernel::moving_velocity(size_t i) const noexcept {
    if (axes_[i].on_path) return axes_[i].target_velocity;
    const Channel* ch = owner_of(i);
    if (!ch || ch->state == ChannelState::WaitingBarrier ||
        ch->state == ChannelState::Gearing) return 0;
    const Axis& a = axes_[i];
    if (a.mode == Mode::CSV) return a.target_velocity;   // ramped itself
    return static_cast<int32_t>(static_cast<int64_t>(a.target_velocity) *
                                ch->path_scale / Channel::kPathScaleOne);
}

uint32_t Kernel::next_path_scale(const Channel& ch) const noexcept {
    // An axis moves at scale * its stepper's velocity v. Pick the lowest
    // (hold) or highest (resume) scale that changes no axis's real speed by
    // more than its accel limit. The stepper's own change of v counts toward
    // that limit, so a move already braking for its target is left to it.
    constexpr int64_t kOne = Channel::kPathScaleOne;
    const int64_t now = ch.path_scale;
    if (now == (ch.holding ? 0 : kOne)) return ch.path_scale;
    const uint64_t stopping = stopping_.load(std::memory_order_relaxed);
    int64_t next = ch.holding ? 0 : kOne;
    for (uint8_t k = 0; k < ch.axis_count; ++k) {
        const uint8_t ai = ch.axis_indices[k];
        if (ai >= MAX_AXES || (stopping & (1ull << ai)) != 0) continue;
        const Axis& a = axes_[ai];
        if (a.on_path || a.mode == Mode::CSV || a.accel_cps2 <= 0) continue;
        if (a.traj_state != TrajState::Accel && a.traj_state != TrajState::ConstantVel &&
            a.traj_state != TrajState::Decel) continue;
        const int64_t v  = a.target_velocity < 0 ? -static_cast<int64_t>(a.target_velocity)
                                                 : a.target_velocity;
        const int64_t dv = max_speed_step(a, DEFAULT_PERIOD_US);
        const int64_t speed = v * now;            // real speed * kOne
        if (v == 0) continue;
        if (ch.holding) {
            if (speed <= dv * kOne) continue;     // can be at rest next cycle
            const int64_t after = v - a.braking_step(DEFAULT_PERIOD_US);
            int64_t need = (speed - dv * kOne + after - 1) / after;
            if (need > now) need = now;
            if (need > next) next = need;
        } else {
            int64_t allow = (speed + dv * kOne) / (v + (v < a.vmax_cps ? dv : 0));
            if (allow < now) allow = now;
            if (allow < next) next = allow;
        }
    }
    return static_cast<uint32_t>(next);
}

void Kernel::finish_stop_all(bool reset) noexcept {
    kernel::core::ScopedISRLock lock(sync_lock_);
    for (auto& b : barriers_) b.in_use = false;
    for (auto& g : gears_) {
        if (!g.in_use) continue;
        g.in_use = false;
        if (g.follower_axis >= MAX_AXES) continue;
        Axis& f = axes_[g.follower_axis];
        kernel::core::ScopedISRLock axis_lock(f.chain_lock);
        f.target          = f.commanded_position;
        f.target_velocity = 0;
    }
    // A wired door that is still open keeps its hold; the operator's own hold
    // and the ladder's have nothing left to hold.
    const bool door = safety_.door_was_asserted;
    resume_request_.store(false, std::memory_order_release);
    if (!door) spindle_hold_.store(false, std::memory_order_release);
    spindle_needed_.store(false, std::memory_order_release);
    const ChannelState free = door ? ChannelState::FeedHold : ChannelState::Running;
    for (size_t c = 0; c < channel_count_; ++c) {
        Channel& ch = channels_[c];
        ch.barrier_token = 0;
        ch.hold_pending  = false;
        switch (ch.state) {
            case ChannelState::WaitingBarrier:
            case ChannelState::Gearing:
            case ChannelState::FeedHold:
                ch.state = free;
                break;
            case ChannelState::Fault:
                // cycle_channel faults it again if an axis is still latched.
                if (reset) ch.state = free;
                break;
            default:
                break;
        }
    }
}

bool Kernel::jog(size_t i, int32_t velocity_cps, uint32_t hold_us) noexcept {
    if (i >= MAX_AXES || velocity_cps == 0 || turning(i)) return false;
    if (!set_axis_velocity(i, velocity_cps)) return false;
    auto& a = axes_[i];
    a.jog_limited = true;
    a.jog_deadline_us.store(hold_us ? now_us() + hold_us : 0, std::memory_order_relaxed);
    jog_axes_.fetch_or(1u << i, std::memory_order_release);
    return true;
}

bool Kernel::jog_keepalive(size_t i, uint32_t hold_us) noexcept {
    if (i >= MAX_AXES) return false;
    // Only extends a live deadline: an expired or stopped jog stays stopped.
    auto& deadline = axes_[i].jog_deadline_us;
    uint64_t seen = deadline.load(std::memory_order_relaxed);
    const uint64_t t = now_us();
    if (seen == 0 || t > seen) return false;
    return deadline.compare_exchange_strong(seen, t + hold_us, std::memory_order_relaxed);
}

void Kernel::request_stop(size_t i, StopAction action) noexcept {
    if (i >= MAX_AXES) return;
    axes_[i].request_stop(action, now_us());
}

void Kernel::on_connection_lost(size_t i) noexcept {
    if (i >= MAX_AXES) return;
    axes_[i].on_connection_lost(now_us());
    stats_.connection_losses.fetch_add(1, std::memory_order_relaxed);
}

bool Kernel::move_to(size_t i, int32_t position) noexcept {
    if (i >= MAX_AXES) return false;
    return queue_move(i, position, axes_[i].vmax_cps, /*block_id=*/0);
}

bool Kernel::queue_move(size_t i, int32_t position,
                        int32_t vmax_for_block,
                        uint16_t block_id,
                        uint32_t epoch) noexcept {
    if (i >= MAX_AXES) return false;
    auto& a = axes_[i];
    if (vmax_for_block <= 0) vmax_for_block = a.vmax_cps;
    // Software travel-limit enforcement. Without this the only thing stopping
    // an out-of-range target (a G-code/MDI/jog typo like X9999999) was the
    // physical limit switch — the axis would slam into the hard stop. Clamp
    // the commanded target into the configured envelope and count the event so
    // the operator sees it. Only active once arm_post_homing_limits set a sane
    // range (so pre-homing moves aren't pinned to the origin).
    if (a.sw_limits_active) {
        if (position < a.sw_limit_neg_counts) {
            position = a.sw_limit_neg_counts;
            stats_.soft_limit_clamps.fetch_add(1, std::memory_order_relaxed);
        } else if (position > a.sw_limit_pos_counts) {
            position = a.sw_limit_pos_counts;
            stats_.soft_limit_clamps.fetch_add(1, std::memory_order_relaxed);
        }
    }
    // Lock the chain ring + target latch against the RT thread's
    // step_trajectory pop. Without this the interpreter thread and the
    // motion thread race on chain_head/chain_count and can drop or
    // double-execute a block.
    kernel::core::ScopedISRLock lock(a.chain_lock);
    if (command_refused(i, epoch) || on_any_path(i) || turning(i)) return false;
    // An axis in velocity mode has no position target: `a.target` is left
    // over from its last positioning move. Queueing behind it sent a step jog
    // back to that old target first, so latch the new target directly.
    const bool was_velocity = a.mode == Mode::CSV;
    if (was_velocity) {
        a.flush_chain_locked();
        a.velocity_goal = 0;
    }
    a.jog_limited = false;
    a.jog_deadline_us.store(0, std::memory_order_relaxed);
    a.mode    = Mode::CSP;
    if (!a.drive) a.enabled = true;
    // Mid-flight: push into the chain ring (caller has already verified
    // there's room via axis_chain_room — overflow drops the OLDEST
    // pending entry rather than the freshest, so a runaway interpreter
    // loses look-ahead but never the immediately-next block).
    const bool mid_flight = !was_velocity &&
        a.traj_state != TrajState::Idle && a.traj_state != TrajState::Holding;
    if (mid_flight) {
        if (a.chain_count >= Axis::CHAIN_DEPTH) {
            // Overflow: rotate one entry off the front (oldest).
            a.chain_head = (a.chain_head + 1) % Axis::CHAIN_DEPTH;
            --a.chain_count;
        }
        const uint8_t slot =
            (a.chain_head + a.chain_count) % Axis::CHAIN_DEPTH;
        a.chain[slot].target   = position;
        a.chain[slot].vmax_cps = vmax_for_block;
        a.chain[slot].block_id = block_id;
        a.chain[slot].valid    = true;
        ++a.chain_count;
        return true;
    }
    // Idle or Holding: latch the target directly.
    a.target          = position;
    a.vmax_cps        = vmax_for_block;
    a.active_block_id = block_id;
    a.traj_state      = TrajState::MoveReady;
    return true;
}

bool Kernel::move_smooth(size_t i, int32_t position) noexcept {
    if (i >= MAX_AXES) return false;
    Axis& a = axes_[i];
    kernel::core::ScopedISRLock lock(a.chain_lock);
    if (command_refused(i, 0) || on_any_path(i) || turning(i) || a.mode == Mode::CSV || a.mode == Mode::Homing) return false;
    if (a.traj_state != TrajState::Idle && a.traj_state != TrajState::Holding) return false;
    if (a.chain_count > 0 || a.vmax_cps <= 0 || a.accel_cps2 <= 0) return false;
    if (a.sw_limits_active && (position < a.sw_limit_neg_counts || position > a.sw_limit_pos_counts)) return false;
    const double from = a.commanded_position, way = position > from ? position - from : from - position;
    // The curve's peaks: 2.1875 way/T, and 84/sqrt(125) way/T^2.
    const double by_speed = 2.1875 * way / a.vmax_cps, by_accel = kernel::util::math::sqrt_d(7.51319 * way / a.accel_cps2);
    a.mode            = Mode::CSP;
    if (!a.drive) a.enabled = true;
    a.jog_limited     = false;
    a.target          = position;
    a.active_block_id = 0;
    a.smooth_us       = static_cast<uint32_t>((by_speed > by_accel ? by_speed : by_accel) * 1e6) + 1u;
    a.traj_state      = TrajState::MoveReady;
    return true;
}

bool Kernel::axis_chain_room(size_t i) const noexcept {
    if (i >= MAX_AXES) return false;
    return axes_[i].chain_count < Axis::CHAIN_DEPTH;
}

uint8_t Kernel::axis_chain_count(size_t i) const noexcept {
    if (i >= MAX_AXES) return 0;
    return axes_[i].chain_count;
}

uint16_t Kernel::axis_active_block_id(size_t i) const noexcept {
    if (i >= MAX_AXES) return 0;
    return axes_[i].active_block_id;
}

uint16_t Kernel::channel_completed_block_id(size_t c) const noexcept {
    if (c >= channel_count_) return 0;
    return channels_[c].completed_block_id;
}

bool Kernel::set_junction_deviation(size_t c, int32_t counts) noexcept {
    if (c >= channel_count_) return false;
    if (counts < 0 || counts > um(100'000)) return false;
    channels_[c].overrides.junction_deviation_counts = counts;
    return true;
}

int32_t Kernel::junction_deviation(size_t c) const noexcept {
    if (c >= channel_count_) return 0;
    return channels_[c].overrides.junction_deviation_counts;
}

bool Kernel::set_axis_velocity(size_t i, int32_t velocity_cps, uint32_t epoch) noexcept {
    return command_velocity(i, velocity_cps, epoch, /*ramp=*/true);
}

bool Kernel::command_velocity(size_t i, int32_t velocity_cps, uint32_t epoch,
                              bool ramp) noexcept {
    if (i >= MAX_AXES) return false;
    auto& a = axes_[i];
    kernel::core::ScopedISRLock lock(a.chain_lock);
    if (velocity_cps == 0) {
        // Nothing to end unless the axis is in velocity mode, and a stop in
        // progress already ends it more gently.
        if (a.mode != Mode::CSV || axis_stopping(i)) return true;
        a.velocity_goal = 0;
        a.traj_state    = TrajState::Decel;
        if (!ramp || a.target_velocity == 0) a.settle_locked();
        return true;
    }
    if (command_refused(i, epoch) || on_any_path(i)) return false;
    if (a.turn.on.load(std::memory_order_acquire)) {
        if (velocity_cps > a.turn.max_rpm) velocity_cps = a.turn.max_rpm;
        if (velocity_cps < -a.turn.max_rpm) velocity_cps = -a.turn.max_rpm;
    }
    a.turn.aligned.store(false, std::memory_order_release);
    a.flush_chain_locked();
    a.jog_limited = false;
    a.jog_deadline_us.store(0, std::memory_order_relaxed);
    // Ramp from the speed the axis has now, whatever was moving it.
    if (a.mode != Mode::CSV) {
        a.target_velocity = moving_velocity(i);
        a.pos_frac_num    = a.counts_turns() ? a.fine_part : 0;
        a.active_block_id = 0;   // an interrupted block did not complete
    }
    a.velocity_goal = velocity_cps;
    if (!ramp || a.mode != Mode::CSV) {
        a.turn.micro_rpm = 0;
        a.turn.phase_remainder = 0;
    }
    if (!ramp) a.target_velocity = velocity_cps;
    a.mode = Mode::CSV;
    if (!a.drive) a.enabled = true;
    a.traj_state = TrajState::Accel;
    return true;
}

bool Kernel::set_turning(size_t i, bool on) noexcept {
    if (i >= MAX_AXES) return false;
    Axis& a = axes_[i];
    if (!on && a.slaved && !release_table()) return false;
    if (on && (a.turn.max_rpm == 0 || !a.drive || a.turn.unit == 0 || command_refused(i, 0))) return false;
    a.turn.wanted.store(on, std::memory_order_release);
    return true;
}

bool Kernel::turning(size_t i) const noexcept {
    return i < MAX_AXES && axes_[i].turn.on.load(std::memory_order_acquire);
}

void Kernel::take_rescale(Axis& a) noexcept {
    const bool on = a.drive->units_per_rev != a.turn.unit;
    {
        kernel::core::ScopedISRLock lock(a.chain_lock);
        a.commanded_position = a.drive->target_position;
        a.fine_part          = a.drive->target_part;
        a.outer_trim         = 0;
        a.actual_position_feedback = a.drive->actual_position;
        a.actual_pos.store(a.drive->actual_position, std::memory_order_relaxed);
        a.settle_locked();
        if (on) {
            a.turn.old_vmax  = a.natural_vmax_cps;
            a.turn.old_accel = a.accel_cps2;
            a.apply_drive_limits(a.turn.max_rpm, a.turn.accel_rpm);
        } else {
            a.apply_drive_limits(a.turn.old_vmax, a.turn.old_accel);
        }
        a.turn.aligned.store(false, std::memory_order_release);
        a.turn.on.store(on, std::memory_order_release);
    }
    a.drive->rescale_taken();
}

bool Kernel::orient(size_t i, int32_t millidegrees, uint32_t epoch) noexcept {
    if (i >= MAX_AXES) return false;
    Axis& a = axes_[i];
    kernel::core::ScopedISRLock lock(a.chain_lock);
    if (!a.counts_turns() || a.mode == Mode::CSV || a.target_velocity != 0 || command_refused(i, epoch)) return false;
    constexpr int64_t kTurn = 60'000'000;
    const int64_t at = static_cast<int64_t>(a.commanded_position) * 1'000'000 + a.fine_part;
    const int64_t angle = static_cast<int64_t>(millidegrees) * 1'000'000 / 6000;
    int64_t off = (angle - at) % kTurn;                        // the short way round
    if (off > kTurn / 2) off -= kTurn;
    if (off < -kTurn / 2) off += kTurn;
    a.turn.goal  = at + off;
    a.turn.speed = 0.0;
    a.turn.aligned.store(false, std::memory_order_release);
    a.turn.aligning = true;
    return true;
}

bool Kernel::oriented(size_t i, int32_t* millidegrees) const noexcept {
    if (i >= MAX_AXES || !axes_[i].turn.aligned.load(std::memory_order_acquire)) return false;
    if (millidegrees) {
        int64_t m = axes_[i].turn.goal % 60'000'000 * 6000 / 1'000'000;
        if (m < 0) m += 360'000;
        *millidegrees = static_cast<int32_t>(m);
    }
    return true;
}

// Under the lock of the commands: one is either finished here, or refused afterwards.
bool Kernel::hold_spindle(size_t i) noexcept {
    if (i >= MAX_AXES) return false;
    Axis& a = axes_[i];
    kernel::core::ScopedISRLock lock(a.chain_lock);
    if (!a.turn.aligned.load(std::memory_order_acquire) || a.mode == Mode::CSV || a.target_velocity != 0 || command_refused(i, 0)) return false;
    a.turn.held.store(true, std::memory_order_release);
    return true;
}

void Kernel::keep_spindle(size_t i) noexcept {
    if (i >= MAX_AXES) return;
    kernel::core::ScopedISRLock lock(axes_[i].chain_lock);
    axes_[i].turn.held.store(true, std::memory_order_release);
}

void Kernel::free_spindle(size_t i) noexcept {
    if (i < MAX_AXES) axes_[i].turn.held.store(false, std::memory_order_release);
}

void Kernel::take_spindle(size_t i) noexcept {
    if (i < MAX_AXES) axes_[i].turn.take.store(true, std::memory_order_release);
}

bool Kernel::spindle_held(size_t i) const noexcept {
    return i < MAX_AXES && axes_[i].turn.held.load(std::memory_order_acquire);
}

int64_t Kernel::spindle_off(size_t i) const noexcept {
    if (i >= MAX_AXES || !axes_[i].drive) return 0;
    return axes_[i].drive->fine_position() - axes_[i].turn.goal;
}

int32_t Kernel::shown_position(size_t i) const noexcept {
    if (i >= MAX_AXES) return 0;
    const int32_t at = axes_[i].actual_pos.load(std::memory_order_relaxed);
    if (!turning(i)) return at;
    int32_t part = at % 60;
    if (part >= 30) part -= 60;
    if (part < -30) part += 60;
    return part * 60'000;
}

void Kernel::set_encoder_resolution(size_t i, uint32_t cpr) noexcept {
    if (i >= MAX_AXES || cpr == 0) return;
    auto& a = axes_[i];
    a.counts_per_rev    = cpr;
    a.encoder.motor_cpr = cpr;
    // Keep counts_per_unit decoupled from raw motor CPR (which is typically
    // 6400..12800 counts/rev before ballscrew/gear reduction) so probing a
    // drive doesn't rescale G-code / DRO / kinematic units by 64x-128x.
    if (!(a.counts_per_unit > 0.0f)) {
        a.counts_per_unit = DEFAULT_COUNTS_PER_UNIT;
    }
}

float Kernel::counts_per_unit(size_t i) const noexcept {
    if (i >= MAX_AXES) return DEFAULT_COUNTS_PER_UNIT;
    const float cpu = axes_[i].counts_per_unit;
    return (cpu > 0.0f) ? cpu : DEFAULT_COUNTS_PER_UNIT;
}

void Kernel::set_counts_per_unit(size_t i, float cpu) noexcept {
    if (i >= MAX_AXES || !(cpu > 0.0f)) return;
    axes_[i].counts_per_unit = cpu;
}

void Kernel::configure_encoder(size_t i, uint8_t source,
                              uint32_t motor_cpr, uint32_t external_cpr,
                              uint32_t gear_num, uint32_t gear_den,
                              int32_t sign) noexcept {
    if (i >= MAX_AXES) return;
    auto& a = axes_[i];
    if (source <= 2) {
        a.encoder.source = static_cast<Axis::EncoderSource>(source);
    }
    a.encoder.motor_cpr = motor_cpr;
    a.encoder.external_cpr = external_cpr;
    a.encoder.gear_num = (gear_num > 0) ? gear_num : 1;
    a.encoder.gear_den = (gear_den > 0) ? gear_den : 1;
    a.encoder.sign = (sign >= 0) ? 1 : -1;
    if (motor_cpr > 0) {
        a.counts_per_rev = motor_cpr;
    }
}

void Kernel::configure_spindle_indexer(size_t i, uint16_t teeth, uint32_t cpr, int32_t offset) noexcept {
    if (i >= MAX_AXES) return;
    auto& a = axes_[i];
    a.spindle_indexer.configure(teeth, cpr, offset);
}

bool Kernel::engage_spindle_gear(size_t leader, size_t follower, int32_t k_num, int32_t k_den, uint16_t ramp) noexcept {
    if (leader >= MAX_AXES || follower >= MAX_AXES) return false;
    if (k_den == 0) return false;

    auto& leader_axis = axes_[leader];
    auto& follower_axis = axes_[follower];

    // Use the spindle gearing method for position conversion
    leader_axis.mode = Mode::CSV;
    follower_axis.mode = Mode::CSP;

    // Configure spindle indexer on follower with leader's counts per rev
    follower_axis.spindle_indexer.configure(
        static_cast<uint16_t>(k_num),
        leader_axis.counts_per_rev,
        0);

    // Engage regular gear link but override in cycle_axis for spindle indexing
    return engage_gear(static_cast<uint8_t>(leader), static_cast<uint8_t>(follower),
                        0, k_num, k_den, ramp);
}

bool Kernel::set_torque_limit(size_t i, uint16_t permille) noexcept {
    if (i >= MAX_AXES) return false;
    if (permille > 5000) return false;       // CiA-402 spec ceiling = 5x rated
    auto& a = axes_[i];
    if (!a.drive || a.station_addr == 0) return false;
    // Resolve which master owns this axis. Falls back to master A when no
    // topology binding exists — same fallback as the in-place 0x607D push,
    // and consistent with single-master legacy setups.
    ethercat::Master* m = &ethercat::g_master_a;
    const auto* binding = machine::topology::g_service.servo_binding_for_axis(i);
    if (binding && binding->master_id == 1) m = &ethercat::g_master_b;
    // 0x6072 "Max torque" is u16, permille of motor rated torque.
    uint8_t data[2] = {
        static_cast<uint8_t>(permille & 0xFFu),
        static_cast<uint8_t>((permille >> 8) & 0xFFu),
    };
    return m->send_sdo_download(a.station_addr, 0x6072, 0x00, data, 2);
}

bool Kernel::fault_reset(size_t i) noexcept {
    if (i >= MAX_AXES) return false;
    auto& a = axes_[i];
    if (!a.drive) {
        // No drive to reset, but the kernel latches faults of its own on
        // these axes (E-stop input, limit switches).
        const bool was_latched = a.fault_latched;
        a.fault_latched = false;
        return was_latched;
    }

    // The master's next cycle drops the drive's latch and pulses the reset
    // bit. `enabled` is left alone: an axis that was on comes back on.
    a.drive->request_reset();
    a.fault_reset_grace = 400;   // 100 ms for the pulse to reach the drive
    a.fault_latched = false;
    return true;
}

void Kernel::advance_axis(Axis& a, const ChannelStep& gate) noexcept {
    if (a.slaved) return;                        // cycle_sync moves it
    // Jog and spindle run in velocity mode on a hooked drive too; the
    // position stepper used to run instead and chased the last target.
    if (a.on_path) {
        a.commanded_position = a.path_position;
    } else if (a.mode == Mode::CSV) {
        const bool hold = a.jog_limited ? gate.hold : gate.spindle_hold;
        if (!gate.frozen) a.step_csv_trajectory(DEFAULT_PERIOD_US, hold);
    } else if (a.turn.aligning) {
        if (!gate.spindle_hold) a.step_align(DEFAULT_PERIOD_US);
    } else if (gate.path_us != 0 || (a.smooth_us && !gate.frozen && gate.path_scale)) {
        // Whole microseconds alternate during HOLD and resume. At 600 deg/s
        // a single us changes the arm command by six counts. Integrate
        // the exact fixed-point scale on the smooth trajectory instead.
        const double smooth_dt = a.smooth_us ? static_cast<double>(gate.path_scale) *
            DEFAULT_PERIOD_US / Channel::kPathScaleOne : 0.0;
        a.step_trajectory(gate.path_us, smooth_dt);
    }
}

void Kernel::cycle_axis(Axis& a, uint64_t t_now, const ChannelStep& gate) noexcept {
    const size_t self = static_cast<size_t>(&a - axes_.data());
    const int32_t from = a.commanded_position;
    a.ring.read();
    // A stop overrides the trajectory, including in a frozen channel.
    const bool stopping =
        (stopping_.load(std::memory_order_relaxed) & (1ull << self)) != 0;
    a.tick_brake(t_now);
    const uint16_t status = a.status_word.load(std::memory_order_relaxed);
    a.state = fsa_.decode(status);

    if (a.state == DriveState::Fault) {
        stats_.faults.fetch_add(1, std::memory_order_relaxed);
    }

    // What the drive is told comes from cia402::Drive::step(); an axis without
    // one shows what it would be told.
    if (a.drive) {
        a.control_word.store(a.drive->controlword, std::memory_order_relaxed);
    } else if (a.enabled && !a.connection_lost && a.brake_phase != BrakePhase::Engaged) {
        const uint16_t cw = fsa_.next_control_word(status, a.mode);
        a.control_word.store(cw, std::memory_order_relaxed);
    } else {
        // Engaged / lost: emit a sanitized Disable-Voltage controlword.
        a.control_word.store(
            fsa_.stop_control_word(StopAction::Disable, a.mode),
            std::memory_order_relaxed);
    }

    // Run hardware homing state machine when a real drive is attached (or sim
    // mode is disabled). When `a.drive == nullptr && sim_mode_`, the simulated
    // homing slewer below owns `Mode::Homing` and drives position smoothly to 0.
    if ((a.drive != nullptr || !sim_mode_.load(std::memory_order_relaxed)) &&
        a.mode == Mode::Homing && a.homing.phase() != HomingEngine::Phase::Idle) {
        const auto ph = a.homing.step(
            status,
            a.actual_pos.load(std::memory_order_relaxed),
            a.actual_torque_permille.load(std::memory_order_relaxed));
        if (ph == HomingEngine::Phase::Done) {
            stats_.homings_done.fetch_add(1, std::memory_order_relaxed);
            a.mode = Mode::CSP;
        }
    }

    // Task 2.4 — fire the pending 0x607D push when the drive confirms
    // Has-Homed (statusword bit 8) AND the operator armed limits via
    // `arm_post_homing_limits`. Fire-once: clear the pending flag so
    // subsequent cycles don't spam SDO writes. Statusword is the fresh
    // one this cycle (status variable above).
    if (a.sw_limits_pending && (status & (1u << 8)) && a.drive && a.station_addr != 0) {
        // Station addresses repeat across the two buses.
        const auto* binding = machine::topology::g_service.servo_binding_for_axis(self);
        auto& master = binding && binding->master_id == 1 ? ethercat::g_master_b
                                                          : ethercat::g_master_a;
        (void)master.push_software_limits(a.station_addr, a.sw_limit_neg_counts,
                                          a.sw_limit_pos_counts);
        a.sw_limits_pending = false;
    }

    // --- Drive I/O + trajectory gating --------------------------------------
    // Cross-core race note: motion runs on core 1, master on core 2. The
    // cia402::Drive fields are plain int32_t — not std::atomic — because the
    // master already treats them as "I own these for the duration of a
    // cycle". On RV64 a naturally-aligned 32-bit load/store is
    // single-copy atomic at the ISA level, so torn values are impossible;
    // the worst case is motion reads a value one LRW cycle stale (200 µs),
    // well inside the servo budget. We use __atomic_* built-ins to signal
    // intent without a type change in cia402.hpp.

    if (a.drive) {
        const int32_t fb = __atomic_load_n(&a.drive->actual_position,
                                           __ATOMIC_RELAXED) - a.comp;
        a.actual_position_feedback = fb;
        a.actual_pos.store(fb, std::memory_order_relaxed);
        a.actual_torque_permille.store(__atomic_load_n(&a.drive->actual_torque, __ATOMIC_RELAXED), std::memory_order_relaxed);
        a.torque_known.store(__atomic_load_n(&a.drive->torque_mapped, __ATOMIC_RELAXED), std::memory_order_relaxed);

        // Mirror the drive's statusword into the axis so fsa_.decode above
        // sees fresh data on the *next* cycle. (decode already ran earlier
        // in this tick with the previous cycle's value — that's fine; one
        // servo period of latency is the intended design.)
        a.status_word.store(a.drive->statusword, std::memory_order_relaxed);

        // Task 7.4/7.5 — decode hall sensors from digital_inputs (0x60FD).
        // This runs every cycle when the drive is live.
        const uint32_t din = __atomic_load_n(&a.drive->digital_inputs,
                                             __ATOMIC_RELAXED);
        (void)a.hall.decode(din);

        // Fault propagation: if the drive reports Fault or FaultReactionActive,
        // or goes off without being told to, latch the condition and stop the
        // axis. Clear via Kernel::fault_reset.
        // A latched master-side deadline fault forces every axis into the
        // same fault-reaction stop the drive itself would trigger — needed
        // because the slave may not have ack'd QuickStopActive yet on the
        // cycle we trip, and the drive->state read is one cycle stale.
        const bool master_dl_fault = any_bus_faulted();
        const bool drive_reports_fault = a.drive->is_tripped();
        const bool drive_fault = master_dl_fault ||
            (drive_reports_fault && a.fault_reset_grace == 0);
        if (a.fault_reset_grace > 0) --a.fault_reset_grace;
        if (drive_fault && !a.fault_latched) {
            a.fault_latched = true;
            // Forget the interrupted move, or it would replay by itself when
            // the drive is enabled again.
            stop_axis(self);
            // Task 1.5 — latch 0x603F at the instant we decide this is a fault
            // so CLI dumps can print a meaningful reason even after
            // fault_reset clears the drive-side state.
            a.last_error_code = a.drive->error_code;
            a.request_stop(StopAction::FaultReaction, t_now);
            stats_.faults.fetch_add(1, std::memory_order_relaxed);
            // Persist the fault-rising-edge into klog. early_uart_puts goes
            // through the platform UART driver, which klog::record hooks —
            // so the line lives in the postmortem ring even if the system
            // becomes unresponsive after this point. After a subsequent
            // fault_reset clears `last_error_code`, this log line is the
            // only place the operator can see what actually tripped.
            const size_t axis_idx = static_cast<size_t>(&a - axes_.data());
            char msg[160];
            kernel::util::k_snprintf(msg, sizeof(msg),
                "[motion] axis %zu FAULT err=0x%04x station=0x%04x src=%s\n",
                axis_idx,
                static_cast<unsigned>(a.last_error_code),
                static_cast<unsigned>(a.station_addr),
                master_dl_fault ? "master-deadline"
                                : (a.drive->state == cia402::State::FaultReactionActive
                                    ? "drive-reaction"
                                : (a.drive->state == cia402::State::Fault
                                    ? "drive-fault" : "drive-went-off")));
            early_uart_puts(msg);
        }
        // NB: we do NOT auto-clear fault_latched on drive recovery. The
        // operator must explicitly acknowledge via Kernel::fault_reset —
        // otherwise a drive that toggles Fault → OperationEnabled inside a
        // single `mpos` cycle would silently resume commanding motion
        // without anyone knowing there was a fault.

        // Safety gate: only run the trapezoidal generator while the drive is on
        // and its bus has not tripped. An axis that is faulted for any other
        // reason (limit switch, load encoder, the other bus) ramps down and is
        // then held where it stopped: a target that follows the feedback has
        // no holding torque, and a vertical axis would sink. Before enable (ReadyToSwitchOn/SwitchedOn/
        // NotReadyToSwitchOn/...) we mirror commanded_position to
        // actual_position so the first tick after enable doesn't
        // step-command a large delta.
        const bool drive_live = a.drive->live();
        a.brake_follows_power(a.drive->state == cia402::State::OperationEnabled, t_now);

        // While the drive homes itself the master owns its mode and target; the
        // axis only follows, so it carries on from there without a step.
        // It was made to count differently, and stands where it stood.
        if (a.drive->rescale_state() == cia402::Drive::Rescale::Done) take_rescale(a);
        const bool rescaling = a.drive->rescale_state() != cia402::Drive::Rescale::No;
        const bool homing_itself = a.drive->in_homing() || rescaling;

        if (rescaling) {
            if (stopping) axis_at_rest(self);
        } else if (homing_itself) {
            a.commanded_position =
                __atomic_load_n(&a.drive->target_position, __ATOMIC_RELAXED) - a.outer_trim;
            {
                kernel::core::ScopedISRLock lock(a.chain_lock);
                a.flush_chain_locked();
                a.settle_locked();
            }
            if (stopping) axis_at_rest(self);
        } else if (drive_live) {
            // Task 9.4 — `gate` keeps commanded_position still while the
            // owning channel is stalled at a barrier/gearing primitive or on
            // hold. Trajectory state (target, target_velocity, traj_state)
            // is preserved so the move resumes cleanly on release.
            if (stopping) {
                if (a.step_stop(DEFAULT_PERIOD_US)) axis_at_rest(self);
            } else if (a.brake_phase == BrakePhase::Released &&
                       (!a.fault_latched || axis_stopping(self))) {
                // A fault's own stop starts next cycle; until then keep moving.
                advance_axis(a, gate);
            }
            // The teeth of a lock moved the shaft a little. No more than a degree: that
            // would not be the lock.
            if (a.turn.take.exchange(false, std::memory_order_acq_rel) && a.turn.aligned.load(std::memory_order_acquire)) {
                const int64_t is = a.drive->fine_position(), off = is - a.turn.goal;
                if (off < 166'667 && off > -166'667) {
                    a.commanded_position = static_cast<int32_t>(is / 1'000'000);
                    a.fine_part          = static_cast<int32_t>(is % 1'000'000);
                    a.target             = a.commanded_position;
                }
            }
            const int32_t ferr  = a.commanded_position - fb;
            const int32_t aferr = ferr >= 0 ? ferr : -ferr;
            if (aferr > a.max_following_error) a.max_following_error = aferr;

            // Task 9.6 — once a sync-scaled move lands in Holding AND
            // there's nothing left in the chain ring, restore the axis's
            // natural cap so subsequent un-coordinated moves (CLI jog,
            // MDI single-axis) don't inherit the prior block's
            // coordinated scale. With a non-empty chain we leave the
            // active vmax alone — the next pop will overwrite it with
            // the queued block's own pre-scaled value.
            if (a.traj_state == TrajState::Holding && a.chain_count == 0 &&
                a.natural_vmax_cps > 0 && a.vmax_cps != a.natural_vmax_cps) {
                a.vmax_cps         = a.natural_vmax_cps;
                a.restore_vmax_cps = 0;
            }

            // Task 7.6 — cycle-counter watchdog. If the publisher hasn't
            // bumped `samples_received` since the last cycle, the sample
            // is stale this tick. After `max_stale_cycles` consecutive
            // stale cycles (default 2) we invalidate the channel and let
            // the decay-trim path run out below.
            //
            // Task 7.8 — any persistent load-side error (EL5042 status
            // bit, watchdog expiry) raises the Axis's own fault_latched
            // so downstream (motion dump, brake FSA, connection-loss)
            // treats it identically to a drive-side fault.
            if (a.load.configured) {
                const bool fresh_this_cycle =
                    a.load.samples_received != a.load.samples_last_seen;
                if (fresh_this_cycle) {
                    a.load.samples_last_seen = a.load.samples_received;
                    a.load.stale_cycles      = 0;
                } else if (a.load.stale_cycles < 0xFFu) {
                    ++a.load.stale_cycles;
                }
                const bool stale = a.load.stale_cycles >= a.load.max_stale_cycles;
                a.load.valid = fresh_this_cycle && !a.load.error_latched && !stale;
                // Fault fan-out — the load side counts as a drive-equivalent
                // fault so the motion kernel's stop matrix can kick in.
                if ((stale || a.load.error_latched) && !a.fault_latched) {
                    a.fault_latched  = true;
                    a.last_error_code = 0xFFDA; // vendor-internal ~ load-side
                    stop_axis(self);
                    a.request_stop(StopAction::FaultReaction, t_now);
                    stats_.faults.fetch_add(1, std::memory_order_relaxed);
                    const size_t axis_idx =
                        static_cast<size_t>(&a - axes_.data());
                    char msg[128];
                    kernel::util::k_snprintf(msg, sizeof(msg),
                        "[motion] axis %zu FAULT load-feedback %s\n",
                        axis_idx,
                        a.load.error_latched ? "error-bit" : "watchdog-stale");
                    early_uart_puts(msg);
                }
            }

            // Task 7.4/7.5 — outer PI on load-side feedback. Runs only when
            // `load.configured` (the bus_config helper flips this on once
            // an EL5042 BiSS-C is bound to this axis) AND this cycle's
            // load sample is valid. Output is a small trim added to the
            // CSP target below; the inner ClearPath loop still closes on
            // motor-shaft position, the outer loop just nudges it.
            if (a.load.configured && a.load.valid) {
                // Scaled load position in axis counts.
                const int64_t lp_scaled =
                    (a.load.raw_position * a.load.scale_num) / a.load.scale_den;
                a.load_position_counts =
                    static_cast<int32_t>(a.load.sign * (lp_scaled - a.load.offset_counts));

                // Outer error = load - commanded. If the load trails, the
                // trim is positive (pushes motor forward) until they match.
                const int32_t lerr = a.load_position_counts - a.commanded_position - a.comp;
                a.load_following_error = lerr;

                // PI. Gains scaled ×1000 so `kp_ppm=500` means +0.5 trim-count
                // per load-count of error. Integrator is anti-wind-up clipped
                // to ±trim_cap_counts * 1000 so it can never dominate.
                a.load.integral += static_cast<int64_t>(lerr);
                const int64_t int_cap = static_cast<int64_t>(a.load.trim_cap_counts) * 1000;
                if (a.load.integral >  int_cap) a.load.integral =  int_cap;
                if (a.load.integral < -int_cap) a.load.integral = -int_cap;
                int64_t raw_trim = (static_cast<int64_t>(a.load.kp_ppm) * lerr
                                   + static_cast<int64_t>(a.load.ki_ppm) * a.load.integral
                                      / 1000) / 1000;
                // Cap magnitude.
                if (raw_trim >  a.load.trim_cap_counts) raw_trim =  a.load.trim_cap_counts;
                if (raw_trim < -a.load.trim_cap_counts) raw_trim = -a.load.trim_cap_counts;
                // Slew-limit per cycle:
                //   max_step = trim_slew_cps * dt_us / 1e6
                const int32_t max_step = static_cast<int32_t>(
                    (static_cast<int64_t>(a.load.trim_slew_cps) * DEFAULT_PERIOD_US) / 1'000'000LL);
                const int32_t step_cap = max_step > 0 ? max_step : 1;
                int32_t trim = static_cast<int32_t>(raw_trim);
                if (trim - a.load.last_trim >  step_cap) trim = a.load.last_trim + step_cap;
                if (trim - a.load.last_trim < -step_cap) trim = a.load.last_trim - step_cap;
                a.load.last_trim = trim;
                a.outer_trim     = trim;
            } else if (a.load.configured && !a.load.valid) {
                // Sample invalid — freeze the trim (don't keep integrating
                // a stale error) and decay back toward zero over the slew
                // limit so a recovered encoder doesn't snap.
                const int32_t max_step = static_cast<int32_t>(
                    (static_cast<int64_t>(a.load.trim_slew_cps) * DEFAULT_PERIOD_US) / 1'000'000LL);
                const int32_t step_cap = max_step > 0 ? max_step : 1;
                if (a.load.last_trim > 0) {
                    a.load.last_trim = (a.load.last_trim > step_cap)
                        ? (a.load.last_trim - step_cap) : 0;
                } else if (a.load.last_trim < 0) {
                    a.load.last_trim = (a.load.last_trim < -step_cap)
                        ? (a.load.last_trim + step_cap) : 0;
                }
                a.outer_trim = a.load.last_trim;
            } else {
                a.outer_trim = 0;
            }
        } else {
            // Off or quick-stopping: follow the feedback, and forget whatever
            // was still queued so that nothing runs when the drive comes on.
            a.commanded_position = fb;
            a.fine_part          = 0;
            a.turn.aligning      = false;
            a.turn.aligned.store(false, std::memory_order_release);
            a.outer_trim         = 0;
            a.load.last_trim     = 0;
            {
                kernel::core::ScopedISRLock lock(a.chain_lock);
                a.flush_chain_locked();
                a.settle_locked();
            }
            if (stopping) axis_at_rest(self);
        }

        // Power follows the operator's intent, but a moving axis is brought to
        // rest before it is switched off.
        a.drive->request_power(!a.connection_lost &&
                               (a.enabled || (drive_live && axis_stopping(self))));

        // Task 7.5 — final setpoint = inner-loop commanded + outer-loop trim.
        // `outer_trim` is zero unless the load pipeline is configured AND
        // this cycle's sample was valid; cap + slew limiting already
        // happened so we just add. The ClearPath's inner CSP loop closes
        // on this summed value; the motor shaft chases it, and the load
        // encoder tells the outer loop how well it's keeping up.
        const int32_t final_target = a.commanded_position + a.outer_trim + a.comp;
        a.target_pos.store(final_target, std::memory_order_relaxed);
        if (!homing_itself && !a.slaved) {
            // At speed the drive gets the fraction of a unit too. What is left of it
            // at the end is given back within 50 ms, not in one step.
            if (a.mode == Mode::CSV && a.target_velocity != 0) a.fine_part = static_cast<int32_t>(a.pos_frac_num);
            else if (!a.counts_turns()) a.fine_part = a.fine_part > 5000 ? a.fine_part - 5000 : a.fine_part < -5000 ? a.fine_part + 5000 : 0;
            a.drive->set_target(final_target, a.fine_part);
            if (a.turn.changing() && !stopping && a.mode != Mode::CSV && a.traj_state != TrajState::Decel &&
                (a.traj_state == TrajState::Holding || a.traj_state == TrajState::Idle) &&
                a.chain_count == 0 && !on_any_path(self) && a.turn.unit != 0) {
                const uint32_t units = a.turn.wanted.load(std::memory_order_acquire) ? a.turn.unit / 60000u : a.turn.unit;
                a.drive->ask_rescale(units, static_cast<int64_t>(a.drive->encoder_per_rev) * 3'600'000 / a.turn.unit);
            }
            if (a.drive->mode_op != cia402::Mode::CyclicSyncPosition) {
                a.drive->mode_op = cia402::Mode::CyclicSyncPosition;
            }
        }
    } else {
        // No hardware drive hooked.
        const bool sim = sim_mode_.load(std::memory_order_relaxed);
        if (stopping) {
            if (a.step_stop(DEFAULT_PERIOD_US)) axis_at_rest(self);
        } else if (a.mode == Mode::Homing && sim &&
                   a.homing.phase() != HomingEngine::Phase::Idle &&
                   a.homing.phase() != HomingEngine::Phase::Done &&
                   a.homing.phase() != HomingEngine::Phase::Fault) {
            // Simulated homing: smoothly slew commanded_position back to 0 at
            // fast_speed_cps (floored to 1 m/s so QEMU sim homes promptly),
            // then latch Homing Done + statusword bit 8.
            int32_t speed = a.homing.plan().fast_speed_cps > 0
                ? a.homing.plan().fast_speed_cps : um(1'000'000);
            if (speed < um(1'000'000)) speed = um(1'000'000);
            int32_t step = static_cast<int32_t>(
                (static_cast<int64_t>(speed) * DEFAULT_PERIOD_US) / 1'000'000LL);
            if (step < 1) step = 1;
            if (a.commanded_position > step) {
                a.commanded_position -= step;
            } else if (a.commanded_position < -step) {
                a.commanded_position += step;
            } else {
                a.commanded_position = 0;
                a.target             = 0;
                a.target_velocity    = 0;
                a.pos_frac_num       = 0;
                a.traj_state         = TrajState::Holding;
                a.homing.force_done();
                a.mode = Mode::CSP;
                stats_.homings_done.fetch_add(1, std::memory_order_relaxed);
                const uint16_t sw = a.status_word.load(std::memory_order_relaxed);
                a.status_word.store(static_cast<uint16_t>(sw | (1u << 8)),
                                    std::memory_order_relaxed);
            }
        } else {
            // CSV / CSP / dry-run trajectory step.
            advance_axis(a, gate);
            if (a.traj_state == TrajState::Holding && a.chain_count == 0 &&
                a.natural_vmax_cps > 0 && a.vmax_cps != a.natural_vmax_cps) {
                a.vmax_cps         = a.natural_vmax_cps;
                a.restore_vmax_cps = 0;
            }
        }

        a.target_pos.store(a.commanded_position, std::memory_order_relaxed);

        // Task 9.9 — optional synthetic spin for gear-harness validation.
        if (a.spin_velocity_cps != 0) {
            const int64_t dp = (static_cast<int64_t>(a.spin_velocity_cps) *
                                DEFAULT_PERIOD_US) / 1'000'000LL;
            a.actual_position_feedback += static_cast<int32_t>(dp);
            a.actual_pos.store(a.actual_position_feedback, std::memory_order_relaxed);
        } else if (sim) {
            // Closed-loop simulation loopback: mirror commanded_position into
            // actual_position_feedback (with optional exponential lag shift) so
            // G-code programs, MDI, jog, and barriers drive the 3D machine view
            // and DRO end-to-end without physical EtherCAT drives.
            const uint8_t lag = sim_lag_shift_.load(std::memory_order_relaxed);
            if (lag == 0) {
                a.actual_position_feedback = a.commanded_position;
            } else {
                const int32_t err = a.commanded_position - a.actual_position_feedback;
                const int32_t thresh = 1 << lag;
                if (err > -thresh && err < thresh) {
                    a.actual_position_feedback = a.commanded_position;
                } else {
                    a.actual_position_feedback += (err >> lag);
                }
            }
            a.actual_pos.store(a.actual_position_feedback, std::memory_order_relaxed);
        }
    }
    note_step(a, from);
}

void Kernel::note_step(Axis& a, int32_t from) noexcept {
    const int32_t moved  = a.commanded_position - from;
    const int32_t change = moved > a.last_step ? moved - a.last_step : a.last_step - moved;
    a.last_step = moved;
    if (change > a.peak_step_change.load(std::memory_order_relaxed)) {
        a.peak_step_change.store(change, std::memory_order_relaxed);
    }
}

void Kernel::cycle_channel(Channel& ch, uint64_t t_now) noexcept {
    // Task 9.4 / 9.5 / 9.7 — a channel that's waiting at a barrier or geared
    // to a leader must hold its axes' commanded positions while the motion
    // FSA and drive I/O keep pumping. Trajectory advancement is the only
    // thing suppressed. Operator-initiated feedhold slows it to a standstill.
    // A fault during a hold must not set the other axes moving again.
    if (ch.state != ChannelState::Fault) ch.holding = ch.state == ChannelState::FeedHold;
    ChannelStep gate{};
    gate.hold = ch.holding;
    gate.spindle_hold = spindle_hold_.load(std::memory_order_acquire);
    if (ch.state == ChannelState::WaitingBarrier || ch.state == ChannelState::Gearing) {
        gate.frozen  = true;
        gate.path_us = 0;
    } else {
        ch.path_scale = next_path_scale(ch);
        gate.path_scale = ch.path_scale;
        const uint32_t us = ch.path_scale * DEFAULT_PERIOD_US + ch.path_frac;
        gate.path_us = us / Channel::kPathScaleOne;
        ch.path_frac = us % Channel::kPathScaleOne;
        if (ch.path_scale == 0) gate.path_us = 0;
    }
    // Task 9.7 — per-channel fault domain. If any owned axis has its
    // fault_latched flag set, the channel goes to Fault *but only this
    // channel* — the other channels are untouched unless an active sync
    // primitive ties them in (9.4 timeout / explicit propagation). The
    // Running / Fault flip is one-way until the operator clears the
    // fault_reset on the offending axis.
    bool any_fault = false;
    for (uint8_t k = 0; k < ch.axis_count; ++k) {
        const uint8_t ai = ch.axis_indices[k];
        if (ai >= MAX_AXES) continue;
        cycle_axis(axes_[ai], t_now, gate);
        if (axes_[ai].fault_latched) any_fault = true;
    }
    if (any_fault && ch.state != ChannelState::Fault &&
        ch.state != ChannelState::WaitingBarrier &&
        ch.state != ChannelState::Gearing) {
        // FeedHold + Running both fall to Fault; the other two are
        // sync-primitive-owned and the arbiter decides their fate.
        ch.state = ChannelState::Fault;
        // Nothing it was doing may carry on by itself.
        stop_paths_of(static_cast<size_t>(&ch - channels_.data()));
    }
}

// Task 9.4 — helper: return true iff every axis owned by `ch` is within
// `tolerance_counts` of its commanded position. The arbiter uses this to
// decide whether a barrier participant has converged for this cycle.
static bool channel_is_stable(const Channel& ch,
                              const std::array<Axis, MAX_AXES>& axes,
                              int32_t tolerance_counts) noexcept {
    for (uint8_t k = 0; k < ch.axis_count; ++k) {
        const uint8_t ai = ch.axis_indices[k];
        if (ai >= MAX_AXES) continue;
        const auto& a = axes[ai];
        const int32_t ferr = a.commanded_position - a.actual_position_feedback;
        const int32_t abs_ferr = ferr >= 0 ? ferr : -ferr;
        if (abs_ferr > tolerance_counts) return false;
    }
    return true;
}

bool Kernel::arrive_at_barrier(size_t channel_idx,
                               uint16_t token,
                               uint8_t participants_mask,
                               int32_t tolerance_counts,
                               uint16_t stable_cycles_required,
                               uint16_t max_wait_cycles,
                               uint32_t epoch) noexcept {
    if (channel_idx >= channel_count_) return false;
    const uint8_t my_bit = static_cast<uint8_t>(1u << channel_idx);
    if ((participants_mask & my_bit) == 0) return false;

    // finish_stop_all() clears the table under this lock, so an arrival is
    // either cancelled by the stop or refused here.
    kernel::core::ScopedISRLock lock(sync_lock_);
    if ((stop_bits() & kStopAll) != 0 || estop_latched() ||
        (epoch != 0 && epoch != stop_epoch())) return false;

    // Find existing slot with this token, or allocate a fresh one.
    Barrier* slot = nullptr;
    for (auto& b : barriers_) {
        if (b.in_use && b.token == token) { slot = &b; break; }
    }
    if (!slot) {
        for (auto& b : barriers_) {
            if (!b.in_use) { slot = &b; break; }
        }
        if (!slot) return false; // barrier table full

        slot->in_use                 = true;
        slot->token                  = token;
        slot->participants_mask      = participants_mask;
        slot->arrivals_mask          = 0;
        slot->released               = 0;
        slot->tolerance_counts       = tolerance_counts;
        slot->stable_cycles_required = stable_cycles_required;
        slot->max_wait_cycles        = max_wait_cycles;
        slot->created_cycle          = stats_.cycles.load(std::memory_order_relaxed);
        for (auto& s : slot->stable_cycles) s = 0;
    } else if (slot->participants_mask != participants_mask) {
        // Late joiner with a different expected participant set — reject
        // rather than silently merge. Prevents two independently-written
        // interpreters from colliding on the same token by accident.
        return false;
    }

    slot->arrivals_mask = static_cast<uint8_t>(slot->arrivals_mask | my_bit);

    // Stall the channel and remember which token it's stalled on. The
    // arbiter flips state back to Running at release time.
    channels_[channel_idx].state         = ChannelState::WaitingBarrier;
    channels_[channel_idx].barrier_token = token;
    return true;
}

bool Kernel::configure_load_feedback(size_t axis_idx,
                                     int64_t scale_num, int64_t scale_den,
                                     int32_t sign,
                                     int32_t trim_cap_counts,
                                     int32_t trim_slew_cps,
                                     int16_t kp_ppm, int16_t ki_ppm,
                                     uint8_t max_stale_cycles) noexcept {
    if (axis_idx >= MAX_AXES) return false;
    if (scale_den == 0) return false;
    if (sign != 1 && sign != -1) return false;
    auto& a = axes_[axis_idx];
    a.load.scale_num         = scale_num;
    a.load.scale_den         = scale_den;
    a.load.sign              = sign;
    a.load.offset_counts     = 0;
    a.load.trim_cap_counts   = trim_cap_counts;
    a.load.trim_slew_cps     = trim_slew_cps;
    a.load.kp_ppm            = kp_ppm;
    a.load.ki_ppm            = ki_ppm;
    a.load.max_stale_cycles  = max_stale_cycles;
    a.load.integral          = 0;
    a.load.last_trim         = 0;
    a.load.samples_received  = 0;
    a.load.samples_last_seen = 0;
    a.load.stale_cycles      = 0;
    a.load.error_latched     = false;
    a.load.raw_position      = 0;
    a.load.valid             = false;
    a.load.configured        = true;
    a.outer_trim             = 0;
    a.load_position_counts   = 0;
    a.load_following_error   = 0;
    return true;
}

bool Kernel::push_load_sample(size_t axis_idx, int64_t raw_position,
                              bool error) noexcept {
    if (axis_idx >= MAX_AXES) return false;
    auto& a = axes_[axis_idx];
    if (!a.load.configured) return false;
    a.load.raw_position = raw_position;
    // Sample is fresh (even if error is flagged — the publisher has spoken
    // this cycle). `error_latched` drives the invalid path downstream.
    a.load.samples_received = static_cast<uint16_t>(a.load.samples_received + 1);
    a.load.error_latched    = error;
    return true;
}

bool Kernel::enable_axis(size_t axis_idx) noexcept {
    if (axis_idx >= MAX_AXES) return false;
    axes_[axis_idx].kept_off = false;
    axes_[axis_idx].enabled  = true;
    if (const auto* g = gantry_of(axis_idx)) {       // both sides or neither
        Axis& other = axes_[axis_idx == g->primary_axis ? g->secondary_axis : g->primary_axis];
        other.kept_off = false;
        other.enabled  = true;
    }
    return true;
}

bool Kernel::disable_axis(size_t axis_idx) noexcept {
    if (axis_idx >= MAX_AXES) return false;
    auto& a = axes_[axis_idx];
    if (a.drive) stop_axis(axis_idx);   // before `enabled`, which cuts the power at rest
    a.kept_off = true;
    a.enabled  = false;
    a.request_stop(StopAction::Disable, now_us());
    if (const auto* g = gantry_of(axis_idx)) {
        Axis& other = axes_[axis_idx == g->primary_axis ? g->secondary_axis : g->primary_axis];
        if (!other.kept_off) return disable_axis(static_cast<size_t>(&other - axes_.data()));
    }
    return true;
}

bool Kernel::arm_post_homing_limits(size_t axis_idx,
                                    int32_t neg_limit,
                                    int32_t pos_limit) noexcept {
    if (axis_idx >= MAX_AXES) return false;
    auto& a = axes_[axis_idx];
    a.sw_limit_neg_counts = neg_limit;
    a.sw_limit_pos_counts = pos_limit;
    a.sw_limits_pending   = true;
    // Only treat the envelope as enforceable if it's a sane, non-empty range.
    a.sw_limits_active    = (neg_limit < pos_limit);
    return true;
}

bool Kernel::calibrate_load(size_t axis_idx) noexcept {
    if (axis_idx >= MAX_AXES) return false;
    auto& a = axes_[axis_idx];
    if (!a.load.configured) return false;
    if (a.load.samples_received == 0) return false;
    // Scaled load in axis counts (pre-offset). Solve for offset_counts such
    // that `sign * (scaled - offset) == commanded_position` at this instant.
    const int64_t scaled =
        (a.load.raw_position * a.load.scale_num) / a.load.scale_den;
    a.load.offset_counts = scaled -
        (static_cast<int64_t>(a.commanded_position) * a.load.sign);
    // Zero integrator + trim so the freshly-calibrated axis starts clean.
    a.load.integral  = 0;
    a.load.last_trim = 0;
    a.outer_trim     = 0;
    return true;
}

bool Kernel::set_spin_velocity(size_t axis_idx, int32_t velocity_cps) noexcept {
    if (axis_idx >= MAX_AXES) return false;
    // Safety gate — synthetic feedback is only safe on unhooked axes.
    if (axes_[axis_idx].drive != nullptr && velocity_cps != 0) return false;
    axes_[axis_idx].spin_velocity_cps = velocity_cps;
    return true;
}

bool Kernel::set_topology(const ChannelSpec* specs, size_t count) noexcept {
    if (!specs || count == 0 || count > MAX_CHANNELS) return false;

    // Validator pass — reject before touching live state. Every axis
    // index must appear in at most one channel and at most once per
    // channel; every channel must own at least one axis and every axis
    // index must be in range.
    bool claimed[MAX_AXES] = {};
    for (size_t c = 0; c < count; ++c) {
        const auto& s = specs[c];
        if (s.axis_count == 0) return false;
        if (s.axis_count > MAX_AXES) return false;
        for (uint8_t k = 0; k < s.axis_count; ++k) {
            const uint8_t ai = s.axis_indices[k];
            if (ai >= MAX_AXES) return false;
            if (claimed[ai]) return false; // duplicate ownership
            claimed[ai] = true;
        }
    }

    // Commit.
    for (size_t c = 0; c < count; ++c) {
        auto&       ch = channels_[c];
        const auto& s  = specs[c];
        // Copy name with null-termination guarantee.
        size_t n = 0;
        while (n < sizeof(ch.name) - 1 && s.name[n] != 0) {
            ch.name[n] = s.name[n]; ++n;
        }
        for (; n < sizeof(ch.name); ++n) ch.name[n] = 0;

        for (uint8_t k = 0; k < s.axis_count; ++k) ch.axis_indices[k] = s.axis_indices[k];
        ch.axis_count = s.axis_count;
        ch.state      = ChannelState::Running;
        ch.barrier_token = 0;
        ch.overrides = ChannelOverrides{};
    }
    // Retire any tail channels that were previously configured but are
    // absent from the new spec — they go Idle with zero axes so the tick
    // loop skips them.
    for (size_t c = count; c < MAX_CHANNELS; ++c) {
        channels_[c].axis_count = 0;
        channels_[c].state      = ChannelState::Idle;
        channels_[c].name[0]    = 0;
    }
    channel_count_ = count;
    return true;
}

bool Kernel::feedhold(size_t channel_idx, bool on) noexcept {
    if (channel_idx >= channel_count_) return false;
    kernel::core::ScopedISRLock lock(sync_lock_);
    auto& ch = channels_[channel_idx];
    if (on) {
        if (ch.state != ChannelState::Running) return false;
        ch.state = ChannelState::FeedHold;
        return true;
    }
    // After an interlock the spindle has to come back first: request_resume().
    if (ch.state != ChannelState::FeedHold || !cycle_permitted() || interlock_held() ||
        spindle_missing()) return false;
    ch.state = ChannelState::Running;
    return true;
}

bool Kernel::hold_all() noexcept {
    kernel::core::ScopedISRLock lock(sync_lock_);
    resume_request_.store(false, std::memory_order_release);
    if (spindle_commanded()) spindle_needed_.store(true, std::memory_order_release);
    else if (!hold_active()) spindle_needed_.store(false, std::memory_order_release);
    bool any = false;
    for (size_t c = 0; c < channel_count_; ++c) {
        Channel& ch = channels_[c];
        if (ch.state == ChannelState::Running) {
            ch.state = ChannelState::FeedHold;
        } else if (ch.state == ChannelState::WaitingBarrier ||
                   ch.state == ChannelState::Gearing) {
            ch.hold_pending = true;
        } else if (ch.state != ChannelState::FeedHold) {
            continue;
        }
        any = true;
    }
    return any;
}

void Kernel::interlock_hold() noexcept {
    spindle_hold_.store(true, std::memory_order_release);
    (void)hold_all();
}

bool Kernel::request_resume() noexcept {
    if (!cycle_permitted() || estop_latched() || !hold_active() || spindle_missing()) return false;
    resume_request_.store(true, std::memory_order_release);
    return true;
}

bool Kernel::hold_active() const noexcept {
    for (size_t c = 0; c < channel_count_; ++c) {
        if (channels_[c].state == ChannelState::FeedHold) return true;
    }
    return false;
}

bool Kernel::cycle_permitted() noexcept {
    using machine::Registry;
    return (machine::g_registry.safety_mask() &
            (Registry::SAFETY_DOOR_INTERLOCK | Registry::SAFETY_CYCLE_INHIBIT |
             Registry::SAFETY_DOOR_OPEN | Registry::SAFETY_SPINDLE)) == 0;
}

const char* Kernel::cycle_refusal() noexcept {
    using machine::Registry;
    const uint32_t m = machine::g_registry.safety_mask();
    return (m & (Registry::SAFETY_DOOR_OPEN | Registry::SAFETY_DOOR_INTERLOCK)) != 0 ? "the door is open"
         : (m & Registry::SAFETY_SPINDLE) != 0 ? "the spindle is held: see page SPINDLE"
         : (m & Registry::SAFETY_CYCLE_INHIBIT) != 0 ? "the ladder holds the machine" : "";
}

bool Kernel::spindle_commanded() const noexcept {
    for (size_t i = 0; i < MAX_AXES; ++i) {
        const Axis& a = axes_[i];
        if (a.mode == Mode::CSV && !a.jog_limited && a.velocity_goal != 0 && !a.fault_latched &&
            static_cast<int32_t>(i) != mpg_.driving_axis) return true;
    }
    return false;
}

bool Kernel::spindle_missing() const noexcept {
    return spindle_needed_.load(std::memory_order_acquire) && !spindle_commanded();
}

void Kernel::cycle_resume() noexcept {
    if (!resume_request_.load(std::memory_order_acquire)) return;
    if (!cycle_permitted() || spindle_missing()) {
        resume_request_.store(false, std::memory_order_release);
        return;
    }
    // The tool must turn before it cuts.
    spindle_hold_.store(false, std::memory_order_release);
    for (size_t i = 0; i < MAX_AXES; ++i) {
        const Axis& a = axes_[i];
        if (a.mode != Mode::CSV || a.jog_limited || a.fault_latched ||
            a.target_velocity == a.velocity_goal || axis_stopping(i)) continue;
        const Channel* ch = owner_of(i);
        if (ch && ch->state != ChannelState::WaitingBarrier &&
            ch->state != ChannelState::Gearing) return;
    }
    kernel::core::ScopedISRLock lock(sync_lock_);
    // HOLD or the door may have come back while the spindle ran up.
    if (!resume_request_.exchange(false, std::memory_order_acq_rel) || interlock_held()) return;
    for (size_t c = 0; c < channel_count_; ++c) {
        channels_[c].hold_pending = false;
        if (channels_[c].state == ChannelState::FeedHold) channels_[c].state = ChannelState::Running;
    }
}

bool Kernel::set_override(size_t channel_idx, OverrideKind which,
                          uint16_t permille) noexcept {
    if (channel_idx >= channel_count_) return false;
    auto& ov = channels_[channel_idx].overrides;
    switch (which) {
        case OverrideKind::Feed:    ov.feed_permille    = permille; break;
        case OverrideKind::Rapid:   ov.rapid_permille   = permille; break;
        case OverrideKind::Spindle: ov.spindle_permille = permille; break;
        default: return false;
    }
    return true;
}

static void cap_block(PathBlock& b) noexcept;

bool Kernel::sync_move(uint64_t axis_mask,
                       const int32_t targets[MAX_AXES],
                       uint16_t barrier_token,
                       int32_t  tolerance_counts,
                       uint16_t stable_cycles_required,
                       uint16_t max_wait_cycles,
                       bool     register_barrier,
                       uint64_t min_t_final_us,
                       uint16_t* out_block_id,
                       uint32_t epoch,
                       const MoveInfo* info) noexcept {
    if (out_block_id) *out_block_id = 0;
    if (axis_mask == 0 || !targets) return false;
    // Axes nothing has to happen for: a gantry's second side follows its first.
    for (const auto& g : gantrys_) {
        if (g.in_use && g.secondary_axis < MAX_AXES) axis_mask &= ~(1ull << g.secondary_axis);
    }
    uint8_t participants_mask = 0;
    size_t  lead = MAX_CHANNELS;
    for (size_t i = 0; i < MAX_AXES; ++i) {
        if ((axis_mask & (1ull << i)) != 0) participants_mask |= channel_bit_of(i);
    }
    for (size_t c = MAX_CHANNELS; c-- > 0;) if (participants_mask & (1u << c)) lead = c;
    if (lead == MAX_CHANNELS) return false;

    {
        kernel::core::ScopedISRLock lock(path_lock_);
        PathQueue& p = paths_[lead];
        // All or nothing, and an axis can only be on one path. A stop that
        // lands after this check finds the move in the queue and drops it.
        for (size_t i = 0; i < MAX_AXES; ++i) {
            const uint64_t bit = 1ull << i;
            if ((axis_mask & bit) == 0) continue;
            if (command_refused(i, epoch) || turning(i)) return false;
            if (axes_[i].mode == Mode::Homing) return false;
            if ((path_axes() & bit) != 0 && (p.owned & bit) == 0) return false;
        }
        if (p.count >= PathQueue::DEPTH) return false;

        PathBlock& b = p.at(p.count);
        b = PathBlock{};
        b.mask     = axis_mask;
        b.channels = participants_mask;
        bool moves = false;
        for (size_t i = 0; i < MAX_AXES; ++i) {
            const uint64_t bit = 1ull << i;
            if ((axis_mask & bit) == 0) continue;
            Axis& a = axes_[i];
            int32_t to = targets[i];
            if (a.sw_limits_active && (to < a.sw_limit_neg_counts || to > a.sw_limit_pos_counts)) {
                to = to < a.sw_limit_neg_counts ? a.sw_limit_neg_counts : a.sw_limit_pos_counts;
                stats_.soft_limit_clamps.fetch_add(1, std::memory_order_relaxed);
            }
            b.target[i] = to;
            if (p.owned & bit) {
                b.start[i] = p.end[i];
            } else {
                kernel::core::ScopedISRLock axis_lock(a.chain_lock);
                if (a.mode == Mode::CSV) {
                    b.start[i]  = a.commanded_position;   // `target` is stale
                } else if (a.chain_count > 0) {
                    b.start[i] = a.chain[(a.chain_head + a.chain_count - 1) % Axis::CHAIN_DEPTH].target;
                } else if (a.traj_state != TrajState::Idle && a.traj_state != TrajState::Holding) {
                    b.start[i] = a.target;
                } else {
                    b.start[i] = a.commanded_position;
                }
            }
            if (b.start[i] != to) moves = true;
        }
        if (moves) {
            if (!shape_block(b)) return false;
            if (min_t_final_us > 0) b.feed = b.length * 1e6 / static_cast<double>(min_t_final_us);
            if (info) {
                if (info->seconds > 0.0) b.feed = b.length / info->seconds;
                b.rate    = info->rate;
                b.contour = info->contour;
                b.line    = info->line;
                if (info->rev_axis < MAX_AXES && info->seconds > 0.0) {
                    b.rev_axis = info->rev_axis;
                    b.per_rev  = b.feed;
                    // For the planning: at the top speed of that spindle.
                    const Axis& s = axes_[info->rev_axis];
                    const int32_t top = s.turn.max_rpm > 0 ? s.turn.max_rpm : s.natural_vmax_cps;
                    b.feed = b.per_rev * (top > 0 ? top : 60) / 60.0;
                }
            }
            cap_block(b);
            // Take the axes. One that still does something else (a spindle, a
            // single-axis move) finishes that first; the path waits for it.
            for (size_t i = 0; i < MAX_AXES; ++i) {
                const uint64_t bit = 1ull << i;
                if ((axis_mask & bit) == 0) continue;
                p.end[i] = b.target[i];
                if (p.owned & bit) continue;
                Axis& a = axes_[i];
                kernel::core::ScopedISRLock axis_lock(a.chain_lock);
                if (a.mode == Mode::CSV) {
                    a.velocity_goal = 0;
                    a.traj_state    = TrajState::Decel;
                    b.from_rest     = true;
                } else {
                    a.mode = Mode::CSP;
                    if (a.chain_count > 0 || (a.traj_state != TrajState::Idle &&
                                              a.traj_state != TrajState::Holding)) b.from_rest = true;
                }
                a.jog_limited = false;
                a.jog_deadline_us.store(0, std::memory_order_relaxed);
                if (!a.drive) a.enabled = true;
                path_axes_.fetch_or(bit, std::memory_order_acq_rel);
            }
            p.owned |= axis_mask;
            b.id = next_block_id();
            if (out_block_id) *out_block_id = b.id;
            const double corner = p.count > 0 && !b.from_rest ? corner_speed(p.at(p.count - 1u), b) : 0.0;
            PathPlan& plan = p.plan(p.count);
            plan = PathPlan{2.0 * b.accel * b.length, corner * corner, 0.0, 0.0};
            for (size_t c = 0; c < MAX_CHANNELS; ++c) if (b.channels & (1u << c)) ++p.of_channel[c];
            ++p.count;
            plan_from(p, p.count - 1u, p.count);
        }
    }

    if (!register_barrier) return true;

    // Allocate a token if the caller didn't supply one. Monotonic counter
    // (relaxed fetch_add) — collision-free up to 2^16 sync moves. Skip 0
    // since callers treat that as "please allocate" and would loop.
    if (barrier_token == 0) {
        do {
            barrier_token = barrier_token_seq_.fetch_add(
                1, std::memory_order_relaxed);
        } while (barrier_token == 0);
    }
    // Every participating channel arrives at the barrier. They're all
    // about to freeze — but only *after* their moves begin, so the
    // setpoints already staged via move_to are the "end-of-move" target
    // against which the arbiter's tolerance check fires.
    bool barrier_ok = true;
    for (size_t c = 0; c < channel_count_; ++c) {
        if ((participants_mask & (1u << c)) == 0) continue;
        if (!arrive_at_barrier(c, barrier_token, participants_mask,
                               tolerance_counts,
                               stable_cycles_required,
                               max_wait_cycles, epoch)) {
            barrier_ok = false;
        }
    }
    return barrier_ok;
}

// -----------------------------------------------------------------------------
// Coordinated paths — one speed along the line for all axes of a move
// -----------------------------------------------------------------------------

namespace {
constexpr double kCycleS = Kernel::DEFAULT_PERIOD_US * 1e-6;
// At a corner no axis changes speed by more than it could in this many cycles.
// By contour level, 1 to 10; 5 is what a program gets unless it asks (G05.1).
constexpr double kCornerCycles[10] = {16.0, 14.0, 12.0, 10.0, 8.0, 6.0, 4.0, 3.0, 2.0, 1.0};
// Share of an axis's acceleration a curve made of short moves may use.
constexpr double kCurveShare[10] = {1.0, 1.0, 1.0, 1.0, 1.0, 0.8, 0.65, 0.5, 0.4, 0.3};

inline double root(double x) noexcept { return kernel::util::math::sqrt_d(x); }
inline double least(double a, double b) noexcept { return a < b ? a : b; }
inline double most(double a, double b) noexcept { return a > b ? a : b; }
inline double axis_accel(const Axis& a) noexcept {
    return a.accel_cps2 > 0 ? a.accel_cps2 : DEFAULT_ACCEL_CPS2;
}
inline double travel(const PathBlock& b, size_t i) noexcept {
    return static_cast<double>(b.target[i]) - static_cast<double>(b.start[i]);
}
} // namespace

uint8_t Kernel::channel_bit_of(size_t i) const noexcept {
    const Channel* ch = owner_of(i);
    return ch ? static_cast<uint8_t>(1u << (ch - channels_.data())) : 0;
}

bool Kernel::path_room(uint64_t axis_mask) const noexcept {
    uint8_t channels = 0;
    for (size_t i = 0; i < MAX_AXES; ++i) if (axis_mask & (1ull << i)) channels |= channel_bit_of(i);
    kernel::core::ScopedISRLock lock(path_lock_);
    for (size_t c = 0; c < MAX_CHANNELS; ++c) {
        if ((channels & (1u << c)) && paths_[c].count >= PathQueue::DEPTH) return false;
    }
    return true;
}

uint16_t Kernel::path_waiting(size_t c) const noexcept {
    if (c >= MAX_CHANNELS) return 0;
    const uint16_t n = paths_[c].count;
    return n > 0 ? static_cast<uint16_t>(n - 1u) : 0;
}

bool Kernel::path_feeding(size_t c) const noexcept {
    if (c >= MAX_CHANNELS) return false;
    kernel::core::ScopedISRLock lock(path_lock_);
    const PathQueue& p = paths_[c];
    if (p.count == 0) return false;
    const PathBlock& b = p.blocks[p.head];
    return b.rate != MoveRate::Rapid && (b.feed > 0.0 || b.per_rev > 0.0);
}

bool Kernel::path_line(size_t c, uint32_t& line) const noexcept {
    if (c >= MAX_CHANNELS) return false;
    kernel::core::ScopedISRLock lock(path_lock_);
    const PathQueue& p = paths_[c];
    if (p.count == 0) return false;
    line = p.blocks[p.head].line;
    return line != 0;
}

bool Kernel::path_block_pending(uint16_t id) const noexcept {
    kernel::core::ScopedISRLock lock(path_lock_);
    for (const auto& p : paths_) {
        if (p.count == 0) continue;
        // Ids grow along the queue, so halve the range until it is found.
        const uint16_t first = p.blocks[p.head].id;
        const auto after = [&](size_t k) noexcept {
            return static_cast<uint16_t>(p.blocks[(p.head + k) % PathQueue::DEPTH].id - first);
        };
        const uint16_t want = static_cast<uint16_t>(id - first);
        size_t lo = 0, hi = p.count - 1u;
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (after(mid) < want) lo = mid + 1u; else hi = mid;
        }
        if (after(lo) == want) return true;
    }
    return false;
}

// No faster than the knob can ever ask for. It also keeps the planning short: a
// change at the end of the queue only matters over the distance it takes to brake.
static void cap_block(PathBlock& b) noexcept {
    if (b.feed > 0.0) b.vmax = least(b.vmax, b.rate == MoveRate::Feed ? 2.0 * b.feed : b.feed);
}

// Length, speed and acceleration of the move from its start and target.
// False if an axis has no speed limit to go by.
bool Kernel::shape_block(PathBlock& b) const noexcept {
    double sum = 0.0;
    for (size_t i = 0; i < MAX_AXES; ++i) {
        if (b.mask & (1ull << i)) sum += travel(b, i) * travel(b, i);
    }
    b.length    = root(sum);
    b.vmax      = 1e12;
    b.accel     = 1e12;
    b.ramp_rate = 1.0 / kCycleS;
    for (size_t i = 0; i < MAX_AXES; ++i) {
        if ((b.mask & (1ull << i)) == 0 || b.start[i] == b.target[i]) continue;
        const Axis& a = axes_[i];
        const int32_t vmax = a.natural_vmax_cps > 0 ? a.natural_vmax_cps : a.vmax_cps;
        if (vmax <= 0) return false;
        const double d     = travel(b, i);
        const double share = b.length / (d < 0.0 ? -d : d);
        b.vmax  = least(b.vmax, vmax * share);
        b.accel = least(b.accel, axis_accel(a) * share);
        if (a.jerk_cps3 > 0) b.ramp_rate = least(b.ramp_rate, a.jerk_cps3 / axis_accel(a));
    }
    cap_block(b);
    return true;
}

double Kernel::corner_speed(const PathBlock& before, const PathBlock& after) const noexcept {
    if (before.length <= 0.0 || after.length <= 0.0) return 0.0;
    double v = least(before.vmax, after.vmax);
    double dot = 0.0;
    const size_t level = (before.contour > after.contour ? before.contour : after.contour) - 1u;
    const double jump_s = kCycleS * kCornerCycles[level < 10u ? level : 9u];
    const double share  = kCurveShare[level < 10u ? level : 9u];
    const double span   = 0.5 * (before.length + after.length);
    for (size_t i = 0; i < MAX_AXES; ++i) {
        const uint64_t bit = 1ull << i;
        if (((before.mask | after.mask) & bit) == 0) continue;
        const double u0 = (before.mask & bit) ? travel(before, i) / before.length : 0.0;
        const double u1 = (after.mask & bit) ? travel(after, i) / after.length : 0.0;
        dot += u0 * u1;
        const double turn = u1 > u0 ? u1 - u0 : u0 - u1;
        // The step in this axis's speed, and the acceleration it takes if every
        // move of this length turns as much: a curve cut into short moves.
        const double accel = axis_accel(axes_[i]);
        if (v * turn > accel * jump_s) v = accel * jump_s / turn;
        if (v * v * turn > accel * share * span) v = root(accel * share * span / turn);
    }
    // Turning back on itself: come to rest, so that the end is reached.
    return dot < -1e-9 ? 0.0 : v;
}

double PathQueue::wanted(const PathBlock& b) const noexcept {
    double top = b.per_rev > 0.0 ? least(b.per_rev * rpm / 60.0, b.vmax)
               : b.feed > 0.0 ? least(b.feed, b.vmax) : b.vmax;
    if (b.rate == MoveRate::Feed)  top = least(top * feed_permille * 1e-3, b.vmax);
    if (b.rate == MoveRate::Rapid) top = least(top * rapid_permille * 1e-3, b.vmax);
    return top;
}

// Speeds at the corners ahead, from block `last` backwards: each move must be
// able to brake from the speed it is entered at. It ends at the first block
// whose speeds stay the same, because nothing before that one changes either.
void Kernel::plan_from(PathQueue& p, size_t last, size_t limit) noexcept {
    for (size_t k = last; k >= 1 && limit-- > 0; --k) {
        PathPlan& now = p.plan(k);
        const bool   end  = k + 1u >= p.count;
        const double hard = least(now.corner, now.energy + (end ? 0.0 : p.plan(k + 1u).hard));
        const double want = least(p.wanted(p.at(k - 1u)), p.wanted(p.at(k)));
        const double soft = least(least(hard, want * want),
                                  now.energy + (end ? 0.0 : p.plan(k + 1u).soft));
        if (hard == now.hard && soft == now.soft && k != last && k > p.replan) break;
        now.hard = hard;
        now.soft = soft;
        if (p.replan == k) p.replan = static_cast<uint16_t>(k - 1u);
    }
}

// An override knob was turned: plan the queue again, a part of it per cycle.
void Kernel::follow_override(PathQueue& p) noexcept {
    size_t c = 0;
    while (c + 1u < channel_count_ && (p.at(0).channels & (1u << c)) == 0) ++c;
    const auto& now = channels_[c].overrides;
    if (now.feed_permille != p.feed_permille || now.rapid_permille != p.rapid_permille) {
        p.feed_permille  = now.feed_permille;
        p.rapid_permille = now.rapid_permille;
        p.replan = static_cast<uint16_t>(p.count - 1u);
    }
    if (const uint8_t s = p.at(0).rev_axis; s < MAX_AXES) {
        const Axis& a = axes_[s];
        const int32_t v = a.mode != Mode::CSV && !a.slaved ? 0 : a.target_velocity < 0 ? -a.target_velocity : a.target_velocity;
        const int32_t off = v > p.rpm ? v - p.rpm : p.rpm - v;
        if (off * 50 > p.rpm && p.replan == 0) p.replan = static_cast<uint16_t>(p.count - 1u);
        p.rpm = v;
    }
    constexpr size_t kPerCycle = 64;
    if (p.replan > 0) plan_from(p, p.replan, kPerCycle);
}

void Kernel::take_axes(const PathBlock& b) noexcept {
    for (size_t i = 0; i < MAX_AXES; ++i) {
        if ((b.mask & (1ull << i)) == 0 || axes_[i].on_path) continue;
        axes_[i].on_path             = true;
        axes_[i].path_position       = axes_[i].commanded_position;
        axes_[i].max_following_error = 0;
    }
}

// From rest: every axis has to be free, and the move is measured again from
// where the axes really are.
bool Kernel::start_block(PathQueue& p) noexcept {
    PathBlock& b = p.at(0);
    bool moved = false;
    for (size_t i = 0; i < MAX_AXES; ++i) {
        if ((b.mask & (1ull << i)) == 0) continue;
        const Axis& a = axes_[i];
        if (axis_stopping(i) || a.fault_latched) return false;
        if (a.drive && (!a.drive->live() || a.brake_phase != BrakePhase::Released)) return false;
        if (const auto* g = gantry_of(i)) {
            const Axis& other = axes_[g->secondary_axis];
            if (other.drive && (!other.drive->live() || other.brake_phase != BrakePhase::Released)) return false;
        }
        if (!a.on_path && (a.mode != Mode::CSP || a.chain_count > 0 ||
                           (a.traj_state != TrajState::Idle &&
                            a.traj_state != TrajState::Holding))) return false;
        if (b.start[i] != a.commanded_position) moved = true;
    }
    if (moved) {
        for (size_t i = 0; i < MAX_AXES; ++i) {
            if (b.mask & (1ull << i)) b.start[i] = axes_[i].commanded_position;
        }
        (void)shape_block(b);
        if (p.count > 1) {
            const PathBlock& next = p.at(1);
            const double corner = next.from_rest ? 0.0 : corner_speed(b, next);
            p.plan(1).corner = corner * corner;
            plan_from(p, 1, 1);
        }
    }
    take_axes(b);
    p.s = p.v = p.ramp = 0.0;
    p.started = true;
    return true;
}

void Kernel::emit_block(const PathBlock& b, double s, double v, TrajState st) noexcept {
    const bool   end   = s >= b.length;
    const double share = end ? 1.0 : s / b.length;
    for (size_t i = 0; i < MAX_AXES; ++i) {
        if ((b.mask & (1ull << i)) == 0) continue;
        Axis& a = axes_[i];
        const double d    = travel(b, i);
        const double part = d * share;
        a.path_position = end ? b.target[i]
            : b.start[i] + static_cast<int32_t>(part + (part < 0.0 ? -0.5 : 0.5));
        // Never 0 while it moves: the limit switches go by its sign.
        int32_t speed = b.length > 0.0 ? static_cast<int32_t>(v * d / b.length) : 0;
        if (speed == 0 && v > 0.0 && d != 0.0) speed = d > 0.0 ? 1 : -1;
        a.target          = b.target[i];
        a.target_velocity = speed;
        a.traj_state      = st;
        a.active_block_id = b.id;
    }
}

void Kernel::step_path(PathQueue& p) noexcept {
    bool hold = false;
    const uint8_t channels = p.at(0).channels;
    for (size_t c = 0; c < channel_count_; ++c) {
        const ChannelState st = channels_[c].state;
        if ((channels & (1u << c)) && (st == ChannelState::FeedHold ||
            st == ChannelState::WaitingBarrier || st == ChannelState::Gearing)) hold = true;
    }
    follow_override(p);
    if (!p.started && (hold || !start_block(p))) return;

    PathBlock* b = &p.at(0);
    const double dv   = b->accel * kCycleS;
    const double hard = p.count > 1 ? p.plan(1).hard : 0.0;
    const double soft = p.count > 1 ? p.plan(1).soft : 0.0;
    double v = p.v;
    if (hold) {
        v = most(v - dv, 0.0);
        p.ramp = 0.0;
    } else {
        p.ramp = least(p.ramp + b->ramp_rate * kCycleS, 1.0);
        v += dv * p.ramp;
        // Highest speed from which it still brakes to the next corner's after
        // this cycle.
        const double room  = 2.0 * b->accel * (b->length - p.s);
        const double want  = p.wanted(*b);
        const double limit = least(want, root(dv * dv + soft + room) - dv);
        if (v > limit) v = most(limit, p.v - dv);
        v = least(v, b->vmax);
        v = most(least(v, root(dv * dv + hard + room) - dv), least(dv, want));
        if (v <= p.v) p.ramp = 0.0;
    }
    const TrajState st = v > p.v ? TrajState::Accel
                       : v < p.v || hold ? TrajState::Decel : TrajState::ConstantVel;
    p.v  = v;
    p.s += v * kCycleS;

    while (p.s >= b->length) {
        const double over = p.s - b->length;
        for (size_t c = 0; c < channel_count_; ++c) {
            if (b->channels & (1u << c)) channels_[c].completed_block_id = b->id;
        }
        for (size_t i = 0; i < MAX_AXES; ++i) {
            if (b->mask & (1ull << i)) axes_[i].last_completed_block_id = b->id;
        }
        for (size_t c = 0; c < MAX_CHANNELS; ++c) if (b->channels & (1u << c)) --p.of_channel[c];
        p.head = static_cast<uint16_t>((p.head + 1u) % PathQueue::DEPTH);
        --p.count;
        if (p.replan > 0) --p.replan;
        const bool rest = p.count == 0 || p.plan(0).hard <= 0.0;
        emit_block(*b, b->length, 0.0, TrajState::Decel);
        if (rest) {
            p.s = p.v = p.ramp = 0.0;
            p.started = false;
            return;
        }
        b = &p.at(0);
        take_axes(*b);
        p.s = over;
    }
    emit_block(*b, p.s, v, st);
}

// The path has ended and its last positions have been put out.
void Kernel::release_path(PathQueue& p) noexcept {
    for (size_t i = 0; i < MAX_AXES; ++i) {
        const uint64_t bit = 1ull << i;
        if ((p.owned & bit) == 0) continue;
        Axis& a = axes_[i];
        kernel::core::ScopedISRLock axis_lock(a.chain_lock);
        if (a.on_path) {
            a.on_path = false;
            a.settle_locked();
        }
        path_axes_.fetch_and(~bit, std::memory_order_acq_rel);
    }
    p.owned = 0;
}

void Kernel::cycle_paths() noexcept {
    if (path_axes() == 0) return;
    kernel::core::ScopedISRLock lock(path_lock_);
    for (auto& p : paths_) {
        if (p.count > 0) {
            // A drive that went off or homes itself has left the path.
            for (size_t i = 0; i < MAX_AXES; ++i) {
                const Axis& a = axes_[i];
                if (a.on_path && (p.owned & (1ull << i)) && a.drive &&
                    (!a.drive->live() || a.drive->in_homing())) stop_axis(i);
            }
            step_path(p);
        } else if (p.owned != 0) {
            release_path(p);
        }
    }
}

void Kernel::stop_paths_of(size_t c) noexcept {
    kernel::core::ScopedISRLock lock(path_lock_);
    for (auto& p : paths_) {
        if (p.of_channel[c] > 0) stop_request_.fetch_or(p.owned, std::memory_order_acq_rel);
    }
}

bool Kernel::engage_gear(uint8_t leader_axis,
                         uint8_t follower_axis,
                         uint8_t follower_channel,
                         int32_t k_num,
                         int32_t k_den,
                         uint16_t ramp_cycles) noexcept {
    if (k_den == 0) return false;
    if (leader_axis >= MAX_AXES || follower_axis >= MAX_AXES) return false;
    if (follower_channel >= channel_count_) return false;
    kernel::core::ScopedISRLock lock(sync_lock_);
    if ((stop_bits() & kStopAll) != 0 || estop_latched()) return false;

    // Reject if the follower axis is already being driven by another link.
    for (const auto& g : gears_) {
        if (g.in_use && g.follower_axis == follower_axis && !g.disengaging)
            return false;
    }

    GearLink* slot = nullptr;
    for (auto& g : gears_) { if (!g.in_use) { slot = &g; break; } }
    if (!slot) return false;

    *slot = GearLink{};
    slot->in_use           = true;
    slot->leader_axis      = leader_axis;
    slot->follower_axis    = follower_axis;
    slot->follower_channel = follower_channel;
    slot->k_num            = k_num;
    slot->k_den            = k_den;
    // Snapshot bases at engagement so the geared expression is
    // zero-referenced to wherever the two axes are right now.
    slot->leader_base      = axes_[leader_axis].actual_position_feedback;
    slot->follower_base    = axes_[follower_axis].commanded_position;
    slot->ramp_total       = ramp_cycles;
    slot->ramp_done        = 0;
    slot->disengaging      = false;

    channels_[follower_channel].state = ChannelState::Gearing;
    return true;
}

bool Kernel::disengage_gear(uint8_t follower_axis, uint16_t ramp_cycles) noexcept {
    for (auto& g : gears_) {
        if (g.in_use && g.follower_axis == follower_axis && !g.disengaging) {
            g.disengaging = true;
            g.ramp_total  = ramp_cycles;
            g.ramp_done   = 0;
            return true;
        }
    }
    return false;
}

void Kernel::run_sync_arbiter(uint64_t /*t_now*/) noexcept {
    // Task 9.4 — walk each active barrier exactly once per cycle. Three
    // possible outcomes per slot:
    //   1. Not everyone arrived yet → keep waiting.
    //   2. Everyone arrived AND every participant has been within
    //      tolerance for >= stable_cycles_required cycles → atomically
    //      release all of them in THIS cycle.
    //   3. max_wait_cycles expired → fault every participant and free
    //      the slot. Partial release is forbidden (breaks threading).
    const uint64_t now_cycle = stats_.cycles.load(std::memory_order_relaxed);

    for (auto& b : barriers_) {
        if (!b.in_use) continue;

        const bool all_arrived = (b.arrivals_mask == b.participants_mask);

        if (all_arrived) {
            // Update per-channel stable-cycle counters for everyone who's
            // here. A cycle spent in-tolerance increments the counter; a
            // cycle spent out of tolerance resets it (convergence must be
            // sustained, not momentary).
            bool all_stable = true;
            for (size_t c = 0; c < channel_count_; ++c) {
                const uint8_t bit = static_cast<uint8_t>(1u << c);
                if ((b.participants_mask & bit) == 0) continue;
                if (channel_is_stable(channels_[c], axes_, b.tolerance_counts)) {
                    if (b.stable_cycles[c] < 0xFFFFu) b.stable_cycles[c]++;
                } else {
                    b.stable_cycles[c] = 0;
                    all_stable = false;
                }
                if (b.stable_cycles[c] < b.stable_cycles_required) all_stable = false;
            }

            if (all_stable) {
                // Atomic release — one pass sets every participant back to
                // Running in the same cycle before anything else runs.
                for (size_t c = 0; c < channel_count_; ++c) {
                    const uint8_t bit = static_cast<uint8_t>(1u << c);
                    if ((b.participants_mask & bit) == 0) continue;
                    channels_[c].state         = channels_[c].hold_pending
                        ? ChannelState::FeedHold : ChannelState::Running;
                    channels_[c].hold_pending  = false;
                    channels_[c].barrier_token = 0;
                }
                b.released = b.participants_mask;
                b.in_use   = false;   // free slot
                continue;
            }
        }

        // Phase B fault-fast-release — if any participant has already
        // transitioned to Fault, the others are now waiting on a peer that
        // will never arrive (or never converge). Releasing the rest into
        // Fault immediately keeps the operator from staring at "WaitingBarrier"
        // for the full max_wait_cycles budget when they could have been
        // alerted in the same cycle the trip happened. Same propagation
        // shape as a timeout, just earlier.
        bool any_participant_faulted = false;
        for (size_t c = 0; c < channel_count_; ++c) {
            const uint8_t bit = static_cast<uint8_t>(1u << c);
            if ((b.participants_mask & bit) == 0) continue;
            if (channels_[c].state == ChannelState::Fault) {
                any_participant_faulted = true;
                break;
            }
        }
        if (any_participant_faulted) {
            for (size_t c = 0; c < channel_count_; ++c) {
                const uint8_t bit = static_cast<uint8_t>(1u << c);
                if ((b.participants_mask & bit) == 0) continue;
                if (channels_[c].state == ChannelState::WaitingBarrier) {
                    channels_[c].state         = ChannelState::Fault;
                    channels_[c].barrier_token = 0;
                }
            }
            b.in_use = false;
            stats_.faults.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        // Timeout check (applies whether or not everyone arrived — a
        // channel that never shows up counts against the budget).
        if (now_cycle - b.created_cycle > b.max_wait_cycles) {
            for (size_t c = 0; c < channel_count_; ++c) {
                const uint8_t bit = static_cast<uint8_t>(1u << c);
                if ((b.participants_mask & bit) == 0) continue;
                channels_[c].state         = ChannelState::Fault;
                channels_[c].barrier_token = 0;
            }
            b.in_use = false;
            stats_.faults.fetch_add(1, std::memory_order_relaxed);
        }
    }

    // Task 9.5 — service gear links. For each active link, read the
    // leader's latched actual (from THIS cycle's LRW unpack), compute
    // the ramped ratio, write the follower's commanded position. The
    // follower's channel is in Gearing state so cycle_channel froze its
    // normal trajectory — the arbiter is the only writer of its
    // commanded_position while geared.
    for (auto& g : gears_) {
        if (!g.in_use) continue;
        if (g.leader_axis >= MAX_AXES || g.follower_axis >= MAX_AXES) {
            g.in_use = false; continue;
        }
        if (g.k_den == 0) { g.in_use = false; continue; }

        // A follower that has faulted or gone off stops on its own; its target
        // is no longer the leader's to set.
        const Axis& follower = axes_[g.follower_axis];
        if (follower.fault_latched || (follower.drive && !follower.drive->live())) {
            if (g.follower_channel < channel_count_) {
                channels_[g.follower_channel].state = ChannelState::Fault;
            }
            g.in_use = false;
            continue;
        }

        // Advance ramp. A step engage (ramp_total=0) jumps straight to k.
        if (g.ramp_total > 0 && g.ramp_done < g.ramp_total) {
            ++g.ramp_done;
        }

        // Effective numerator for this cycle.
        //   engaging:    k_eff = k_num * (ramp_done / ramp_total)
        //   disengaging: k_eff = k_num * ((ramp_total - ramp_done) / ramp_total)
        int64_t k_eff = g.k_num;
        if (g.ramp_total > 0) {
            const int64_t phase = g.disengaging
                ? static_cast<int64_t>(g.ramp_total - g.ramp_done)
                : static_cast<int64_t>(g.ramp_done);
            k_eff = (static_cast<int64_t>(g.k_num) * phase) / g.ramp_total;
        }

        const int32_t leader_now = axes_[g.leader_axis].actual_position_feedback;
        const int64_t delta      = static_cast<int64_t>(leader_now) - g.leader_base;
        const int64_t raw_tracked = (delta * k_eff) / g.k_den;
        constexpr int32_t CMD_MIN = -2000000000;
        constexpr int32_t CMD_MAX =  2000000000;
        int64_t tracked = raw_tracked;
        if (tracked > CMD_MAX) tracked = CMD_MAX;
        if (tracked < CMD_MIN) tracked = CMD_MIN;
        const int32_t fcmd = static_cast<int32_t>(g.follower_base + tracked);

        axes_[g.follower_axis].commanded_position = fcmd;
        // Drive::target_position is written at the tail of cycle_axis,
        // but the follower's channel was frozen this cycle — so push the
        // new commanded_position straight to the drive if it's hooked.
        // Without this the drive would see last-cycle's stale value.
        if (auto* d = axes_[g.follower_axis].drive) {
            d->set_target(fcmd, 0);
        }
        axes_[g.follower_axis].target_pos.store(fcmd, std::memory_order_relaxed);

        // Disengage: once the ramp-down completes, release the follower
        // channel back to Running and free the slot. The follower's
        // commanded_position stays where it ended up (tracked value).
        if (g.disengaging && g.ramp_done >= g.ramp_total) {
            if (g.follower_channel < channel_count_) {
                Channel& ch = channels_[g.follower_channel];
                ch.state = ch.hold_pending ? ChannelState::FeedHold : ChannelState::Running;
                ch.hold_pending = false;
            }
            g.in_use = false;
        }
    }

    // Gantry coupling — synchronize secondary to primary with offset correction.
    for (auto& g : gantrys_) {
        if (!g.in_use) continue;
        if (g.primary_axis >= MAX_AXES || g.secondary_axis >= MAX_AXES) {
            g.in_use = false; continue;
        }

        cycle_gantry(g);
    }
}

int64_t Kernel::slide_turn(const SyncLink& l, int32_t a, int32_t b) noexcept {
    const double t = l.per_count[0] * (static_cast<double>(a) - l.slide_zero[0]) +
                     l.per_count[1] * (static_cast<double>(b) - l.slide_zero[1]);
    return static_cast<int64_t>(t < 0.0 ? t - 0.5 : t + 0.5);
}

static int64_t gear_turn(int64_t turned, int32_t num, int32_t den) noexcept {
    // Whole turns of the spindle apart, or hours of cutting would overflow.
    const int64_t p = turned * num, q = p / den;
    return q - (p % den < 0 ? 1 : 0);
}

// A rotating hob must never silently fall back to motor angles. Check at
// admission and during every linked servo cycle, including speed changes.
static const char* hob_feedback(const Axis& s, const Axis& c, const int (&trip)[2]) noexcept {
    if (!s.ring.fitted() || !c.ring.fitted() || s.ring.input == c.ring.input ||
        s.ring.bits != 26 || c.ring.bits != 26 || !s.ring.good() || !c.ring.good() ||
        s.ring.stale || c.ring.stale || !s.ring.frame || s.ring.frame != c.ring.frame)
        return "hob requires fresh paired S/C rings";
    for (int i = 0; i < 2; ++i) {
        const auto& axis = i ? c : s;
        if (!axis.torque_known.load()) return "hob lost drive torque feedback";
        const int load = axis.actual_torque_permille.load();
        if (trip[i] && (load >= trip[i] || load <= -trip[i])) return "hob drive torque limit";
    }
    return nullptr;
}

const char* Kernel::lock_table(const SyncRequest& r, uint32_t epoch) noexcept {
    if (r.cutter >= MAX_AXES || r.work >= MAX_AXES || r.cutter == r.work || r.slide[0] >= MAX_AXES || r.slide[1] >= MAX_AXES ||
        r.num == 0 || r.den <= 0 || r.num > 2000 || r.num < -2000 || r.den > 2000 || r.limit <= 0) return "wrong numbers";
    Axis& c = axes_[r.cutter];
    Axis& w = axes_[r.work];
    kernel::core::ScopedISRLock lock(sync_lock_);
    if (sync_.on.load(std::memory_order_acquire)) return "it is locked already";
    if (command_refused(r.cutter, epoch) || command_refused(r.work, epoch)) return "a drive is off, or the machine is stopped";
    if (!c.drive || !w.drive || !c.turn.aligned.load(std::memory_order_acquire) || c.mode == Mode::CSV) return "the spindle is not locked";
    if (!w.turn.on.load(std::memory_order_acquire) || w.mode == Mode::CSV || w.target_velocity != 0) return "the table is not ready";
    for (const Axis* a : {&c, &w}) if (a->ring.fitted() && !a->ring.good()) return "an angle encoder does not answer";
    SyncLink& l = sync_;
    if (r.require_rings) {
        if (const char* why = hob_feedback(c, w, r.torque_trip)) return why;
    }
    l.require_rings = r.require_rings;
    for (int i = 0; i < 2; ++i) l.torque_trip[i] = r.torque_trip[i];
    l.cutter = r.cutter; l.work = r.work;
    l.num = r.num; l.den = r.den;
    l.limit.store(r.limit, std::memory_order_relaxed);
    l.watch.store(false, std::memory_order_relaxed);
    for (size_t i = 0; i < 2; ++i) { l.slide[i] = r.slide[i]; l.per_count[i] = r.per_count[i]; l.slide_zero[i] = r.slide_zero[i]; }
    const auto command = [](const Axis& a) { return static_cast<int64_t>(a.commanded_position) * 1'000'000 + a.fine_part; };
    const auto nearest = [](int64_t v) {                     // -half to half a turn
        v %= SyncLink::kTurn;
        return v > SyncLink::kTurn / 2 ? v - SyncLink::kTurn : v < -SyncLink::kTurn / 2 ? v + SyncLink::kTurn : v;
    };
    l.turned = nearest(command(c));
    const int64_t at = command(w);
    const int64_t want = r.phase + gear_turn(l.turned, l.num, l.den) +
                         slide_turn(l, axes_[l.slide[0]].commanded_position, axes_[l.slide[1]].commanded_position);
    const int64_t off = nearest(want - at);
    if (off > 2'000 || off < -2'000) return "the table is not at its start angle";     // 0.012 degrees
    l.phase = r.phase + (at + off - want);
    l.last_out = at;
    l.last_units = c.commanded_position;
    l.last_part = c.fine_part;
    // The encoders count on from here. A drive may stand a little beside its command.
    l.cutter_at = l.turned + nearest(c.drive->fine_position() - command(c));
    l.work_at = at + nearest(w.drive->fine_position() - at);
    l.cutter_from = c.ring.fitted() ? c.ring.counts : c.drive->fine_position();
    l.work_from = w.ring.fitted() ? w.ring.counts : w.drive->fine_position();
    l.trim = 0.0;
    l.bad = l.apart = 0;
    l.error.store(0, std::memory_order_relaxed);
    l.peak.store(0, std::memory_order_relaxed);
    l.lost.store(nullptr, std::memory_order_relaxed);
    // The spindle may only do what the table can follow.
    l.old_vmax = c.natural_vmax_cps;
    l.old_accel = c.accel_cps2;
    const int64_t n = l.num < 0 ? -l.num : l.num;
    const int64_t top = static_cast<int64_t>(w.turn.max_rpm) * l.den / n, accel = static_cast<int64_t>(w.turn.accel_rpm) * l.den / n;
    c.apply_drive_limits(static_cast<int32_t>(top < l.old_vmax ? top : l.old_vmax),
                         static_cast<int32_t>(accel < l.old_accel ? accel : l.old_accel));
    w.slaved = true;
    l.on.store(true, std::memory_order_release);
    return nullptr;
}

void Kernel::end_sync_locked(const char* why) noexcept {
    SyncLink& l = sync_;
    axes_[l.cutter].apply_drive_limits(l.old_vmax, l.old_accel);
    Axis& w = axes_[l.work];
    w.target_velocity = 0;
    w.slaved = false;
    l.lost.store(why, std::memory_order_release);
    l.on.store(false, std::memory_order_release);
}

bool Kernel::release_table() noexcept {
    kernel::core::ScopedISRLock lock(sync_lock_);
    if (!sync_.on.load(std::memory_order_acquire)) return true;
    const Axis& c = axes_[sync_.cutter];
    if (c.velocity_goal != 0 || c.target_velocity != 0 || axes_[sync_.work].target_velocity != 0) return false;
    end_sync_locked(nullptr);
    return true;
}

void Kernel::cycle_sync() noexcept {
    SyncLink& l = sync_;
    if (!l.on.load(std::memory_order_acquire)) return;
    kernel::core::ScopedISRLock lock(sync_lock_);
    if (!l.on.load(std::memory_order_acquire)) return;
    Axis& c = axes_[l.cutter];
    Axis& w = axes_[l.work];
    if (!c.drive || !w.drive || !c.drive->live() || !w.drive->live()) {
        // Nothing holds the teeth together any more: the rest stops too.
        end_sync_locked("a drive went off");
        if (!estop_latched()) stop_all();
        return;
    }
    const char* wrong = nullptr;
    if (l.require_rings) wrong = hob_feedback(c, w, l.torque_trip);
    if (c.fault_latched || w.fault_latched) wrong = "an axis has a fault";

    // The command. The spindle's own, this cycle.
    l.turned += static_cast<int64_t>(static_cast<int32_t>(static_cast<uint32_t>(c.commanded_position) - static_cast<uint32_t>(l.last_units))) * 1'000'000 +
                (c.fine_part - l.last_part);
    l.last_units = c.commanded_position;
    l.last_part = c.fine_part;
    const Axis& s0 = axes_[l.slide[0]];
    const Axis& s1 = axes_[l.slide[1]];
    const int64_t out = l.phase + gear_turn(l.turned, l.num, l.den) + slide_turn(l, s0.commanded_position, s1.commanded_position) +
                        static_cast<int64_t>(l.trim);
    w.commanded_position = static_cast<int32_t>(out / 1'000'000);
    w.fine_part          = static_cast<int32_t>(out % 1'000'000);
    w.target             = w.commanded_position;
    w.target_velocity    = static_cast<int32_t>((out - l.last_out) * (1'000'000 / DEFAULT_PERIOD_US) / 1'000'000);
    l.last_out = out;
    w.target_pos.store(w.commanded_position, std::memory_order_relaxed);
    w.drive->set_target(w.commanded_position, w.fine_part);

    // What the encoders show, all from one frame.
    const auto shown = [](const Axis& a, int64_t from, uint32_t& frame) {
        if (!a.ring.fitted()) return a.drive->fine_position(&frame) - from;
        frame = a.ring.frame;
        return a.ring.since(from);
    };
    for (const Axis* a : {&c, &w}) if (a->ring.fitted() && !a->ring.good()) wrong = "an angle encoder does not answer";
    uint32_t cutter_frame = 0, work_frame = 0;
    const int64_t cutter = l.cutter_at + shown(c, l.cutter_from, cutter_frame);
    const int64_t work   = l.work_at + shown(w, l.work_from, work_frame);
    if (cutter_frame == 0 || cutter_frame != work_frame) {
        if (l.apart < 40) ++l.apart; else if (!wrong) wrong = "the encoders are not read together";
        if (!wrong) return;
    } else {
        l.apart = 0;
        const int64_t ideal  = l.phase + gear_turn(cutter, l.num, l.den) +
                               slide_turn(l, s0.actual_position_feedback, s1.actual_position_feedback);
        int64_t error = work - ideal;
        if (error > 1'000'000'000) error = 1'000'000'000;
        if (error < -1'000'000'000) error = -1'000'000'000;
        const int32_t size = static_cast<int32_t>(error < 0 ? -error : error);
        l.error.store(static_cast<int32_t>(error), std::memory_order_relaxed);
        if (l.watch.load(std::memory_order_relaxed) && size > l.peak.load(std::memory_order_relaxed)) l.peak.store(size, std::memory_order_relaxed);
        // A lasting error, from a cut that loads one of the two more, goes in about 0.2 s.
        constexpr double kRate = 6.0 * DEFAULT_PERIOD_US * 1e-6, kMost = 100'000.0;    // 0.6 degrees
        l.trim -= static_cast<double>(error) * kRate;
        if (l.trim > kMost) l.trim = kMost;
        if (l.trim < -kMost) l.trim = -kMost;
        l.bad = size <= l.limit.load(std::memory_order_relaxed) ? 0 : l.bad < 8 ? static_cast<uint8_t>(l.bad + 1) : 8;
        if (l.bad >= 8) wrong = "spindle and table are out of step";
    }
    if (wrong && !l.lost.load(std::memory_order_relaxed)) {
        // They are still locked while they come to rest.
        l.lost.store(wrong, std::memory_order_release);
        l.bad = 0;
        stats_.faults.fetch_add(1, std::memory_order_relaxed);
        stop_all();
    }
}

void Kernel::cycle_gantry(GantryLink& g) noexcept {
    Axis& primary   = axes_[g.primary_axis];
    Axis& secondary = axes_[g.secondary_axis];
    const auto side_of = [&g](int32_t position) noexcept {     // where the secondary belongs
        const int64_t delta = static_cast<int64_t>(position) - g.primary_base;
        return static_cast<int32_t>(g.secondary_base + (delta * g.ratio_num) / g.ratio_den +
                                    g.offset_counts + g.offset_adjust);
    };
    const auto trip = [&](const char* why) noexcept {
        primary.fault_latched   = true;
        secondary.fault_latched = true;
        g.squaring = false;
        if (estop_latched()) return;
        // An E-stop alone lets the healthy side ramp down. The drives stop on
        // the spot, both sides in the same frame.
        for (auto* m : masters_) m->trip_fault("gantry out of step");
        trip_estop();
        stats_.faults.fetch_add(1, std::memory_order_relaxed);
        char msg[128];
        kernel::util::k_snprintf(msg, sizeof(msg),
            "[motion] GANTRY ax%u/ax%u stopped: %s (skew %ld counts)\n",
            static_cast<unsigned>(g.primary_axis), static_cast<unsigned>(g.secondary_axis),
            why, static_cast<long>(g.skew));
        early_uart_puts(msg);
    };

    // A new offset is where the side belongs from now on, and the way there is
    // skew to be taken out like any other: no jump.
    if (const int32_t d = g.adjust_request.load(std::memory_order_acquire); d != 0) {
        const int32_t offset = g.offset_adjust + d, settle = g.settle - d;
        if (offset > g.max_correction || offset < -g.max_correction) {
            g.adjust_request.store(0, std::memory_order_release);
        } else if (settle <= g.max_skew && settle >= -g.max_skew) {
            g.offset_adjust = offset;
            g.settle = settle;
            g.adjust_request.store(0, std::memory_order_release);
        }
    }

    g.skew = secondary.actual_position_feedback - side_of(primary.actual_position_feedback);

    // Both sides of a gantry stop together.
    if (primary.fault_latched != secondary.fault_latched && (primary.drive || secondary.drive)) {
        const bool dropped = (primary.drive && !primary.drive->live()) ||
                             (secondary.drive && !secondary.drive->live());
        if (dropped) {
            trip("the drive on one side dropped out");
        } else {
            primary.fault_latched   = true;
            secondary.fault_latched = true;
            stop_axis(g.primary_axis);
            stop_axis(g.secondary_axis);
        }
    }

    const auto magnitude = [](int32_t v) noexcept { return v < 0 ? -v : v; };
    int32_t moved = magnitude(primary.commanded_position - g.last_command);
    if (moved > um(1000)) moved = um(1000);
    g.last_command = primary.commanded_position;

    // With a drive off, this side stays where it is. It is held there when the
    // power comes back.
    if ((secondary.drive && !secondary.drive->live()) || (primary.drive && !primary.drive->live())) {
        g.settle = g.skew;
        g.settle_part = 0;
        g.skew_cycles = 0;
        g.squaring = false;
        if (secondary.drive && !secondary.drive->live()) return;
    } else {
        g.skew_cycles = magnitude(g.skew - g.settle) > g.max_skew
                            ? static_cast<uint8_t>(g.skew_cycles + 1) : 0;
        if (g.skew_cycles >= 3) {
            g.skew_cycles = 0;
            trip("the sides are out of step");
        } else if (magnitude(g.settle) > g.max_skew && !g.squaring) {
            primary.fault_latched   = true;
            secondary.fault_latched = true;
            if (!g.refused) {
                g.refused = true;
                early_uart_puts("[motion] GANTRY out of square: use gantry_square\n");
            }
        }
        // Taken out at a tenth of the axis's own speed, or at 5 mm/s
        // when the operator asked for it. `settle_part` is in thousandths of a count.
        g.settle_part += g.squaring ? um(5'000) / 1000 * static_cast<int32_t>(DEFAULT_PERIOD_US)
                                    : moved * 100;
        const int32_t part = g.settle_part / 1000;
        g.settle_part %= 1000;
        if (magnitude(g.settle) <= part) g.settle = 0;
        else g.settle += g.settle > 0 ? -part : part;
        if (g.settle == 0) {
            g.settle_part = 0;
            g.squaring = false;
            g.refused = false;
        }
    }

    const int32_t gantry_cmd = side_of(primary.commanded_position) + g.settle;
    secondary.commanded_position = gantry_cmd;
    if (auto* d = secondary.drive) {
        d->set_target(gantry_cmd + secondary.comp, 0);
    }
    secondary.target_pos.store(gantry_cmd, std::memory_order_relaxed);
}

void Kernel::run_loop() {
    auto* t = kernel::g_platform->get_timer_ops();
    uint64_t next_us = t->get_system_time_us();
    for (;;) {
        diag::rt::motion.sample(t->get_system_time_ns());

        next_us += DEFAULT_PERIOD_US;
        const uint64_t t_now = t->get_system_time_us();

        // Per-cycle pipeline (Phase 9.2 invariant):
        //   1. Advance each channel's axes in fixed order 0..N-1.
        //      Every command computed in step N reads state from step
        //      N-1's feedback; no channel may observe another channel's
        //      same-cycle state (motion/CHANNELS.md "Single cycle, all
        //      channels").
        //   2. Run the sync arbiter once — its decisions affect which
        //      channels progress next cycle; it never rewrites the
        //      commands already staged this cycle.
        //   3. Drive I/O commit is inlined at the tail of cycle_axis
        //      (writes to a.drive->target_position), so by the time
        //      wait_until_us runs every axis has published its setpoint.
        // MPG sample is taken before channels run so this cycle's command
        // velocity participates in the same trajectory pass as autonomous
        // motion. Velocity decays to zero next cycle if no fresh pulses
        // arrive — that's what makes the handwheel feel rate-tracking.
        cycle_mpg(t_now);
        // Hardware safety inputs (E-stop, limit switches, door interlock)
        // are polled here so any reaction (trip_fault / fault_latched /
        // feedhold) is observed by cycle_channel inside the SAME cycle —
        // no one-cycle latency window between detection and reaction.
        cycle_safety(t_now);
        // Stops requested by any thread (or by the two calls above) take
        // effect before this cycle's setpoints are computed.
        cycle_stop(t_now);
        cycle_resume();
    cycle_paths();
    cycle_compensation();

        for (size_t c = 0; c < channel_count_; ++c) {
            cycle_channel(channels_[c], t_now);
        }
        cycle_sync();
        cycle_touch();
        run_sync_arbiter(t_now);

        stats_.cycles.fetch_add(1, std::memory_order_relaxed);

        if (t->get_system_time_us() > next_us) {
            stats_.deadline_miss.fetch_add(1, std::memory_order_relaxed);
            next_us = t->get_system_time_us();
        } else {
            wait_until_us(next_us);
        }
    }
}

bool Kernel::any_bus_faulted() const noexcept {
    return masters_[0]->is_deadline_faulted() || masters_[1]->is_deadline_faulted();
}

#if MINIOS_FAKE_SLAVE
void Kernel::test_cycle(ethercat::Master& a, ethercat::Master& b) noexcept {
    masters_[0] = &a;
    masters_[1] = &b;
    const uint64_t t_now = now_us();
    cycle_safety(t_now);
    cycle_stop(t_now);
    cycle_resume();
    cycle_paths();
    cycle_compensation();
    for (size_t c = 0; c < channel_count_; ++c) cycle_channel(channels_[c], t_now);
    cycle_sync();
    cycle_touch();
    run_sync_arbiter(t_now);
}
#endif

#if defined(__wasm__)
// One pass of run_loop() without its timing; see Master::sim_cycle().
void Kernel::sim_cycle() noexcept {
    const uint64_t t_now = now_us();
    cycle_mpg(t_now);
    cycle_safety(t_now);
    cycle_stop(t_now);
    cycle_resume();
    cycle_paths();
    cycle_compensation();
    for (size_t c = 0; c < channel_count_; ++c) cycle_channel(channels_[c], t_now);
    cycle_sync();
    cycle_touch();
    run_sync_arbiter(t_now);
    stats_.cycles.fetch_add(1, std::memory_order_relaxed);
}
#endif

void Kernel::thread_entry(void* arg) {
    (void)arg;
    if (!kernel::g_platform) kernel::util::cpu_halt();
    g_motion.run_loop();
}

// -----------------------------------------------------------------------------
// Name helpers
// -----------------------------------------------------------------------------

const char* Kernel::mode_name(Mode m) noexcept {
    switch (m) {
        case Mode::None:   return "none";
        case Mode::CSP:    return "csp";
        case Mode::CSV:    return "csv";
        case Mode::CST:    return "cst";
        case Mode::PP:     return "pp";
        case Mode::PV:     return "pv";
        case Mode::TQ:     return "tq";
        case Mode::Homing: return "homing";
    }
    return "?";
}

const char* Kernel::drive_state_name(DriveState s) noexcept {
    switch (s) {
        case DriveState::NotReady:             return "not-ready";
        case DriveState::SwitchOnDisabled:     return "sw-on-disabled";
        case DriveState::ReadyToSwitchOn:      return "ready-to-sw-on";
        case DriveState::SwitchedOn:           return "switched-on";
        case DriveState::OperationEnabled:     return "op-enabled";
        case DriveState::QuickStopActive:      return "quick-stop";
        case DriveState::FaultReactionActive:  return "fault-react";
        case DriveState::Fault:                return "fault";
    }
    return "?";
}

const char* Kernel::brake_phase_name(BrakePhase p) noexcept {
    switch (p) {
        case BrakePhase::Released:  return "released";
        case BrakePhase::Releasing: return "releasing";
        case BrakePhase::Engaging:  return "engaging";
        case BrakePhase::Engaged:   return "engaged";
    }
    return "?";
}

const char* Kernel::stop_kind_name(StopKind k) noexcept {
    switch (k) {
        case StopKind::PositionHold: return "hold";
        case StopKind::DynamicBrake: return "dyn-brake";
        case StopKind::Coast:        return "coast";
        case StopKind::Decel:        return "decel";
    }
    return "?";
}

const char* Kernel::trigger_source_name(TriggerSource t) noexcept {
    switch (t) {
        case TriggerSource::LimitSwitch:     return "limit";
        case TriggerSource::IndexPulse:      return "index";
        case TriggerSource::TorqueThreshold: return "torque";
        case TriggerSource::EncoderPosition: return "encpos";
        case TriggerSource::TouchProbe:      return "probe";
    }
    return "?";
}

// -----------------------------------------------------------------------------
// CLI dump
// -----------------------------------------------------------------------------

void Kernel::dump_status(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[160];

    kernel::util::k_snprintf(buf, sizeof(buf),
        "motion cycles=%llu miss=%llu faults=%llu homing(s/d)=%llu/%llu conn-lost=%llu\n",
        (unsigned long long)stats_.cycles.load(std::memory_order_relaxed),
        (unsigned long long)stats_.deadline_miss.load(std::memory_order_relaxed),
        (unsigned long long)stats_.faults.load(std::memory_order_relaxed),
        (unsigned long long)stats_.homings_started.load(std::memory_order_relaxed),
        (unsigned long long)stats_.homings_done.load(std::memory_order_relaxed),
        (unsigned long long)stats_.connection_losses.load(std::memory_order_relaxed));
    uart->puts(buf);

    size_t active = 0;
    for (size_t i = 0; i < MAX_AXES; ++i) {
        const auto& a = axes_[i];
        const bool interesting =
            a.enabled ||
            a.mode != Mode::None ||
            a.state != DriveState::NotReady ||
            a.brake_phase != BrakePhase::Engaged ||
            a.homing.phase() != HomingEngine::Phase::Idle ||
            a.connection_lost;
        if (interesting) {
            ++active;
            const char* hm = a.homing.done() ? "hm=1" : "hm=0";
            uint32_t di = 0;
            if (a.drive) di = a.drive->digital_inputs;
            kernel::util::k_snprintf(buf, sizeof(buf),
                "  ax[%02zu] %s mode=%s fsa=%s brake=%s %s pos=%ld tgt=%ld sw=%04x cw=%04x di=%04x\n",
                i,
                a.enabled ? "en" : "--",
                mode_name(a.mode),
                drive_state_name(a.state),
                brake_phase_name(a.brake_phase),
                hm,
                (long)a.actual_pos.load(std::memory_order_relaxed),
                (long)a.target_pos.load(std::memory_order_relaxed),
                (unsigned)a.status_word.load(std::memory_order_relaxed),
                (unsigned)a.control_word.load(std::memory_order_relaxed),
                (unsigned)di);
            uart->puts(buf);

            if (a.mode == Mode::Homing &&
                a.homing.phase() != HomingEngine::Phase::Idle) {
                const auto& p = a.homing.plan();
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "         homing phase=%s trig=%s dir=%s fast=%ld creep=%ld "
                    "backoff=%ld tq_lim=%d%%\n",
                    HomingEngine::phase_name(a.homing.phase()),
                    trigger_source_name(p.trigger),
                    p.approach_positive ? "+" : "-",
                    (long)p.fast_speed_cps,
                    (long)p.creep_speed_cps,
                    (long)p.backoff_counts,
                    (int)(p.torque_threshold_permille / 10));
                uart->puts(buf);
            }
            if (a.connection_lost) uart->puts("         CONNECTION LOST\n");
            if (a.encoder.source != Axis::EncoderSource::Motor || 
                a.encoder.external_cpr > 0 || a.encoder.gear_num != 1 || a.encoder.gear_den != 1) {
                const char* src_name[] = {"motor", "external", "dual"};
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "         enc=%s m_cpr=%lu x_cpr=%lu gear=%u/%u s=%d\n",
                    src_name[static_cast<uint8_t>(a.encoder.source)],
                    (unsigned long)a.encoder.motor_cpr,
                    (unsigned long)a.encoder.external_cpr,
                    (unsigned)a.encoder.gear_num,
                    (unsigned)a.encoder.gear_den,
                    a.encoder.sign);
                uart->puts(buf);
            }
        }
    }
    if (active == 0) {
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  all %zu axes idle (mode=none fsa=not-ready brake=engaged)\n",
            (size_t)MAX_AXES);
        uart->puts(buf);
    }
}

void Kernel::dump_channels(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[160];
    auto state_name = [](ChannelState s) -> const char* {
        switch (s) {
            case ChannelState::Idle:           return "idle";
            case ChannelState::Running:        return "running";
            case ChannelState::FeedHold:       return "feedhold";
            case ChannelState::WaitingBarrier: return "barrier";
            case ChannelState::Gearing:        return "gearing";
            case ChannelState::Fault:          return "fault";
        }
        return "?";
    };
    kernel::util::k_snprintf(buf, sizeof(buf),
        "motion channels: %zu (max %zu)\n",
        channel_count_, (size_t)MAX_CHANNELS);
    uart->puts(buf);
    for (size_t c = 0; c < channel_count_; ++c) {
        const auto& ch = channels_[c];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  ch[%zu] name=%s state=%s axes=%u feed=%u%% rapid=%u%% spindle=%u%%\n",
            c,
            ch.name,
            state_name(ch.state),
            (unsigned)ch.axis_count,
            (unsigned)(ch.overrides.feed_permille / 10),
            (unsigned)(ch.overrides.rapid_permille / 10),
            (unsigned)(ch.overrides.spindle_permille / 10));
        uart->puts(buf);
        // One-line list of owned axis indices for sanity.
        char idxbuf[128];
        size_t pos = 0;
        idxbuf[pos++] = ' '; idxbuf[pos++] = ' '; idxbuf[pos++] = ' ';
        idxbuf[pos++] = ' '; idxbuf[pos++] = '[';
        for (uint8_t k = 0; k < ch.axis_count && pos + 6 < sizeof(idxbuf); ++k) {
            if (k) { idxbuf[pos++] = ','; idxbuf[pos++] = ' '; }
            pos += kernel::util::k_snprintf(idxbuf + pos, sizeof(idxbuf) - pos,
                                             "%u", (unsigned)ch.axis_indices[k]);
        }
        if (pos + 2 < sizeof(idxbuf)) {
            idxbuf[pos++] = ']'; idxbuf[pos++] = '\n'; idxbuf[pos] = '\0';
        } else {
            idxbuf[sizeof(idxbuf)-2] = '\n'; idxbuf[sizeof(idxbuf)-1] = '\0';
        }
        uart->puts(idxbuf);
    }
}

uint32_t Kernel::barrier_cycles_remaining(size_t channel_idx) const noexcept {
    if (channel_idx >= MAX_CHANNELS) return 0;
    const auto& ch = channels_[channel_idx];
    if (ch.state != ChannelState::WaitingBarrier) return 0;
    if (ch.barrier_token == 0) return 0;
    const uint64_t now_cycle = stats_.cycles.load(std::memory_order_relaxed);
    for (const auto& b : barriers_) {
        if (!b.in_use || b.token != ch.barrier_token) continue;
        if ((b.participants_mask & (1u << channel_idx)) == 0) continue;
        const uint64_t elapsed = now_cycle - b.created_cycle;
        if (elapsed >= b.max_wait_cycles) return 0;
        return static_cast<uint32_t>(b.max_wait_cycles - elapsed);
    }
    return 0;
}

void Kernel::dump_barriers(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[160];
    size_t shown = 0;
    for (size_t i = 0; i < MAX_BARRIERS; ++i) {
        const auto& b = barriers_[i];
        if (!b.in_use) continue;
        ++shown;
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  brk[%zu] token=0x%04x parts=0x%02x arrived=0x%02x "
            "tol=%ld stable_req=%u max_wait=%u age=%lu\n",
            i,
            (unsigned)b.token,
            (unsigned)b.participants_mask,
            (unsigned)b.arrivals_mask,
            (long)b.tolerance_counts,
            (unsigned)b.stable_cycles_required,
            (unsigned)b.max_wait_cycles,
            (unsigned long)(stats_.cycles.load(std::memory_order_relaxed) - b.created_cycle));
        uart->puts(buf);
        // Per-channel stable counters — one line, readable.
        char line[96];
        size_t pos = 0;
        line[pos++] = ' '; line[pos++] = ' '; line[pos++] = ' '; line[pos++] = ' ';
        line[pos++] = 's'; line[pos++] = 't'; line[pos++] = 'a'; line[pos++] = 'b';
        line[pos++] = 'l'; line[pos++] = 'e'; line[pos++] = ':'; line[pos++] = ' ';
        for (size_t c = 0; c < channel_count_ && pos + 16 < sizeof(line); ++c) {
            if (c) { line[pos++] = ','; line[pos++] = ' '; }
            pos += kernel::util::k_snprintf(line + pos, sizeof(line) - pos,
                                             "ch%zu=%u", c, (unsigned)b.stable_cycles[c]);
        }
        if (pos + 1 < sizeof(line)) { line[pos++] = '\n'; line[pos] = 0; }
        uart->puts(line);
    }
    if (shown == 0) uart->puts("  no active barriers\n");
}

void Kernel::dump_gears(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[192];
    size_t shown = 0;
    for (size_t i = 0; i < MAX_GEARS; ++i) {
        const auto& g = gears_[i];
        if (!g.in_use) continue;
        ++shown;
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  gear[%zu] leader=ax%u follower=ax%u ch%u k=%ld/%ld ramp=%u/%u %s\n"
            "      leader_base=%ld follower_base=%ld\n",
            i,
            (unsigned)g.leader_axis, (unsigned)g.follower_axis,
            (unsigned)g.follower_channel,
            (long)g.k_num, (long)g.k_den,
            (unsigned)g.ramp_done, (unsigned)g.ramp_total,
            g.disengaging ? "(disengaging)" : "",
            (long)g.leader_base, (long)g.follower_base);
        uart->puts(buf);

        // Task 9.9 — instantaneous phase error. The arbiter sets the
        // follower's commanded position each cycle from the leader sample;
        // under ideal conditions the follower's actual settles within one
        // following-error cycle of the commanded. The "expected" value
        // assumes the ramp is fully engaged; during ramp-in/out this
        // reports the instantaneous deviation which is expected to be
        // non-zero.
        if (g.leader_axis < MAX_AXES && g.follower_axis < MAX_AXES &&
            g.k_den != 0) {
            const int32_t la = axes_[g.leader_axis].actual_position_feedback;
            const int32_t fa = axes_[g.follower_axis].actual_position_feedback;
            const int64_t delta      = static_cast<int64_t>(la) - g.leader_base;
            const int64_t tracked    = (delta * g.k_num) / g.k_den;
            const int32_t fexpected  = static_cast<int32_t>(
                static_cast<int64_t>(g.follower_base) + tracked);
            const int32_t phase_err  = fa - fexpected;
            kernel::util::k_snprintf(buf, sizeof(buf),
                "      leader_actual=%ld follower_actual=%ld expected=%ld "
                "phase_err=%ld\n",
                (long)la, (long)fa, (long)fexpected, (long)phase_err);
            uart->puts(buf);
        }
    }
    if (shown == 0) uart->puts("  no active gear links\n");
}

int Kernel::engage_gantry(uint8_t primary, uint8_t secondary,
                          int32_t ratio_num, int32_t ratio_den,
                          int32_t offset) noexcept {
    if (primary >= MAX_AXES || secondary >= MAX_AXES || primary == secondary) return -1;
    if (ratio_den == 0) ratio_den = 1;
    for (auto& g : gantrys_) {
        if (!g.in_use) {
            g.in_use = true;
            g.primary_axis = primary;
            g.secondary_axis = secondary;
            g.ratio_num = ratio_num;
            g.ratio_den = ratio_den;
            g.offset_counts = offset;
            g.offset_adjust = 0;
            g.primary_base = axes_[primary].actual_position_feedback;
            g.secondary_base = axes_[secondary].actual_position_feedback;
            g.last_command = axes_[primary].commanded_position;
            g.skew = g.settle = g.settle_part = 0;
            g.skew_cycles = 0;
            g.squaring = g.refused = false;
            g.max_skew = GantryLink{}.max_skew;
            return static_cast<int>(&g - gantrys_.data());
        }
    }
    return -1;
}

int Kernel::engage_gantry_absolute(uint8_t primary, uint8_t secondary, int32_t max_skew) noexcept {
    const int slot = engage_gantry(primary, secondary, 1, 1, 0);
    if (slot < 0) return slot;
    auto& g = gantrys_[static_cast<size_t>(slot)];
    g.primary_base = g.secondary_base = 0;
    if (max_skew > 0) g.max_skew = max_skew;
    return slot;
}

bool Kernel::square_gantry(uint8_t secondary) noexcept {
    for (auto& g : gantrys_) {
        if (!g.in_use || g.secondary_axis != secondary) continue;
        const Axis& p = axes_[g.primary_axis];
        const Axis& s = axes_[g.secondary_axis];
        if (estop_latched() || stop_active()) return false;
        if ((p.drive && !p.drive->live()) || (s.drive && !s.drive->live())) return false;
        g.squaring = true;
        return true;
    }
    return false;
}

const GantryLink* Kernel::gantry_of(size_t axis) const noexcept {
    for (const auto& g : gantrys_) {
        if (g.in_use && (g.primary_axis == axis || g.secondary_axis == axis)) return &g;
    }
    return nullptr;
}

bool Kernel::disengage_gantry(uint8_t secondary) noexcept {
    for (auto& g : gantrys_) {
        if (g.in_use && g.secondary_axis == secondary) {
            g.in_use = false;
            return true;
        }
    }
    return false;
}

bool Kernel::adjust_gantry_offset(uint8_t secondary, int32_t delta) noexcept {
    for (auto& g : gantrys_) {
        if (g.in_use && g.secondary_axis == secondary) {
            // The cycle takes it over and closes the gap while the axis moves.
            if (delta > g.max_skew || delta < -g.max_skew) return false;
            int32_t none = 0;
            return g.adjust_request.compare_exchange_strong(none, delta);
        }
    }
    return false;
}

bool Kernel::set_gantry_max_correction(uint8_t secondary, int32_t max_corr) noexcept {
    if (max_corr < 0) max_corr = -max_corr;
    for (auto& g : gantrys_) {
        if (g.in_use && g.secondary_axis == secondary) {
            g.max_correction = max_corr;
            return true;
        }
    }
    return false;
}

void Kernel::dump_gantrys(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[192];
    size_t shown = 0;
    for (size_t i = 0; i < MAX_GANTRYS; ++i) {
        const auto& g = gantrys_[i];
        if (!g.in_use) continue;
        ++shown;
        const int32_t total_offset = g.offset_counts + g.offset_adjust;
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  gantry[%zu] primary=ax%u secondary=ax%u ratio=%ld/%ld "
            "offset=%ld adj=%ld total=%ld max=%ld\n",
            i,
            (unsigned)g.primary_axis, (unsigned)g.secondary_axis,
            (long)g.ratio_num, (long)g.ratio_den,
            (long)g.offset_counts, (long)g.offset_adjust,
            (long)total_offset, (long)g.max_correction);
        uart->puts(buf);
        if (g.primary_axis < MAX_AXES && g.secondary_axis < MAX_AXES) {
            const int32_t pa = axes_[g.primary_axis].actual_position_feedback;
            const int32_t sa = axes_[g.secondary_axis].actual_position_feedback;
            kernel::util::k_snprintf(buf, sizeof(buf),
                "      primary=%ld secondary=%ld skew=%ld max=%ld%s\n",
                (long)pa, (long)sa, (long)g.skew, (long)g.max_skew,
                g.squaring ? " squaring" : "");
            uart->puts(buf);
        }
    }
    if (shown == 0) uart->puts("  no active gantry links\n");
}

// ===== Linear Axis Calibration (Pitch Error Compensation) =====

int Kernel::add_cal_point(uint8_t axis, int32_t position, int32_t error) {
    if (axis >= MAX_AXES) return -1;
    auto& cal = linear_cal_[axis];
    if (cal.point_count >= MAX_CAL_POINTS) return -1;
    cal.points[cal.point_count++] = {position, error};
    return static_cast<int>(cal.point_count - 1);
}

bool Kernel::enable_linear_cal(uint8_t axis, bool enable) {
    if (axis >= MAX_AXES) return false;
    linear_cal_[axis].enabled = enable;
    return true;
}

int32_t Kernel::get_linear_correction(uint8_t axis, int32_t position) const {
    if (axis >= MAX_AXES) return 0;
    const auto& cal = linear_cal_[axis];
    if (!cal.enabled || cal.point_count < 2) return 0;

    // Find surrounding points and interpolate.
    // Points must be sorted by position (user's responsibility).
    int32_t prev_pos = cal.points[0].position_counts;
    int32_t prev_err = cal.points[0].error_counts;
    for (size_t i = 1; i < cal.point_count; ++i) {
        int32_t cur_pos = cal.points[i].position_counts;
        int32_t cur_err = cal.points[i].error_counts;
        if (position <= cur_pos) {
            if (cur_pos == prev_pos) return prev_err;
            // Linear interpolation
            int64_t frac = (static_cast<int64_t>(position - prev_pos) * 1000) / (cur_pos - prev_pos);
            return static_cast<int32_t>(prev_err + (frac * (cur_err - prev_err)) / 1000);
        }
        prev_pos = cur_pos;
        prev_err = cur_err;
    }
    // Beyond last point — return last error
    return prev_err;
}

void Kernel::dump_linear_cal(kernel::hal::UARTDriverOps* uart, uint8_t axis) const {
    if (!uart) return;
    if (axis >= MAX_AXES) { uart->puts("cal_linear: bad axis\n"); return; }
    char buf[128];
    const auto& cal = linear_cal_[axis];
    kernel::util::k_snprintf(buf, sizeof(buf),
        "linear_cal ax%u: enabled=%d points=%u\n",
        (unsigned)axis, (int)cal.enabled, (unsigned)cal.point_count);
    uart->puts(buf);
    for (size_t i = 0; i < cal.point_count; ++i) {
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  [%zu] pos=%ld err=%ld\n",
            i, (long)cal.points[i].position_counts, (long)cal.points[i].error_counts);
        uart->puts(buf);
    }
}

void Kernel::clear_linear_cal(uint8_t axis) {
    if (axis >= MAX_AXES) return;
    linear_cal_[axis] = LinearCalibration{};
    linear_cal_[axis].axis = axis;
}

bool Kernel::linear_cal_enabled(uint8_t axis) const {
    if (axis >= MAX_AXES) return false;
    return linear_cal_[axis].enabled;
}

uint16_t Kernel::linear_cal_point_count(uint8_t axis) const {
    if (axis >= MAX_AXES) return 0;
    return linear_cal_[axis].point_count;
}

CalPoint Kernel::linear_cal_point(uint8_t axis, uint16_t index) const {
    if (axis >= MAX_AXES) return CalPoint{};
    const auto& cal = linear_cal_[axis];
    if (index >= cal.point_count) return CalPoint{};
    return cal.points[index];
}

// ===== Rotary Axis Calibration =====

bool Kernel::set_rotary_index_offset(uint8_t axis, int32_t offset_counts) {
    if (axis >= MAX_AXES) return false;
    for (auto& rc : rotary_cal_) {
        if (!rc.enabled || rc.axis == 0xFF) {
            rc.enabled = true;
            rc.axis = axis;
            rc.index_offset_counts = offset_counts;
            return true;
        }
        if (rc.axis == axis) {
            rc.index_offset_counts = offset_counts;
            return true;
        }
    }
    return false;
}

bool Kernel::enable_rotary_cal(uint8_t axis, bool enable) {
    for (auto& rc : rotary_cal_) {
        if (rc.axis == axis) {
            rc.enabled = enable;
            return true;
        }
    }
    return false;
}

int32_t Kernel::get_rotary_correction(uint8_t axis) const {
    for (const auto& rc : rotary_cal_) {
        if (rc.enabled && rc.axis == axis) {
            return rc.index_offset_counts;
        }
    }
    return 0;
}

void Kernel::dump_rotary_cal(kernel::hal::UARTDriverOps* uart, uint8_t axis) const {
    if (!uart) return;
    char buf[96];
    for (const auto& rc : rotary_cal_) {
        if (rc.axis == axis || axis == 0xFF) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "rotary_cal ax%u: enabled=%d index_offset=%ld\n",
                (unsigned)rc.axis, (int)rc.enabled, (long)rc.index_offset_counts);
            uart->puts(buf);
        }
    }
}

// ===== Machine Geometry (Squareness) =====

bool Kernel::set_geometry_error(const char* pair, int32_t urad) {
    if (urad > MAX_SQUARE_URAD || urad < -MAX_SQUARE_URAD) return false;
    if (kernel::util::kstrcmp(pair, "xy") == 0 || kernel::util::kstrcmp(pair, "XY") == 0) {
        geometry_.xy_error_urad = urad; return true;
    }
    if (kernel::util::kstrcmp(pair, "xz") == 0 || kernel::util::kstrcmp(pair, "XZ") == 0) {
        geometry_.xz_error_urad = urad; return true;
    }
    if (kernel::util::kstrcmp(pair, "yz") == 0 || kernel::util::kstrcmp(pair, "YZ") == 0) {
        geometry_.yz_error_urad = urad; return true;
    }
    return false;
}

int32_t Kernel::get_geometry_error(const char* pair) const {
    if (kernel::util::kstrcmp(pair, "xy") == 0 || kernel::util::kstrcmp(pair, "XY") == 0) {
        return geometry_.xy_error_urad;
    }
    if (kernel::util::kstrcmp(pair, "xz") == 0 || kernel::util::kstrcmp(pair, "XZ") == 0) {
        return geometry_.xz_error_urad;
    }
    if (kernel::util::kstrcmp(pair, "yz") == 0 || kernel::util::kstrcmp(pair, "YZ") == 0) {
        return geometry_.yz_error_urad;
    }
    return 0;
}

bool Kernel::enable_geometry(bool enable) {
    geometry_.enabled = enable;
    return true;
}

void Kernel::dump_geometry(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[96];
    kernel::util::k_snprintf(buf, sizeof(buf),
        "geometry: enabled=%d XY=%ld urad XZ=%ld urad YZ=%ld urad\n",
        (int)geometry_.enabled,
        (long)geometry_.xy_error_urad,
        (long)geometry_.xz_error_urad,
        (long)geometry_.yz_error_urad);
    uart->puts(buf);
}

// ===== Sphere-based Volumetric Calibration =====

int Kernel::sphere_add_point(int32_t cmd_x, int32_t cmd_y, int32_t cmd_z,
                           int32_t act_x, int32_t act_y, int32_t act_z) {
    if (sphere_cal_.point_count >= MAX_SPHERE_PTS) return -1;
    auto& pt = sphere_cal_.points[sphere_cal_.point_count++];
    pt.cmd_x = cmd_x; pt.cmd_y = cmd_y; pt.cmd_z = cmd_z;
    pt.act_x = act_x; pt.act_y = act_y; pt.act_z = act_z;
    pt.valid = true;
    sphere_cal_.errors_computed = false;
    return static_cast<int>(sphere_cal_.point_count - 1);
}

// How far each axis is off and how that grows with X, Y and Z: least squares, one line
// per axis. Touches on one small ball say little about it, so this is only shown, never
// used; machine/kincal measures the geometry.
bool Kernel::sphere_compute_errors() {
    const size_t n = sphere_cal_.point_count;
    if (n < 7) return false;
    double slope[3][3]{};
    for (size_t axis = 0; axis < 3; ++axis) {
        double a[4][5]{};                                  // offset, then the slope over X, Y, Z
        for (size_t i = 0; i < n; ++i) {
            const auto& p = sphere_cal_.points[i];
            const double v[4] = {1.0, p.cmd_x * 1e-6, p.cmd_y * 1e-6, p.cmd_z * 1e-6};
            const double e = axis == 0 ? p.act_x - p.cmd_x : axis == 1 ? p.act_y - p.cmd_y : p.act_z - p.cmd_z;
            for (size_t r = 0; r < 4; ++r) { for (size_t c = 0; c < 4; ++c) a[r][c] += v[r] * v[c]; a[r][4] += v[r] * e; }
        }
        for (size_t k = 0; k < 4; ++k) {
            if (a[k][k] < 1e-9) return false;              // all points on one plane
            for (size_t r = 0; r < 4; ++r) {
                if (r == k) continue;
                const double m = a[r][k] / a[k][k];
                for (size_t c = k; c < 5; ++c) a[r][c] -= m * a[k][c];
            }
        }
        for (size_t k = 0; k < 3; ++k) slope[axis][k] = a[k + 1][4] / a[k + 1][k + 1];   // counts per million counts
    }
    const auto whole = [](double v) { return static_cast<int32_t>(v < 0.0 ? v - 0.5 : v + 0.5); };
    auto& e = sphere_cal_.errors;
    e.pos_x_urad = whole(slope[0][0]); e.pos_y_urad = whole(slope[1][1]); e.pos_z_urad = whole(slope[2][2]);
    e.sq_xy_urad = whole(slope[1][0] + slope[0][1]);
    e.sq_xz_urad = whole(slope[2][0] + slope[0][2]);
    e.sq_yz_urad = whole(slope[2][1] + slope[1][2]);
    sphere_cal_.errors_computed = true;
    return true;
}

void Kernel::dump_sphere_cal(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[128];
    kernel::util::k_snprintf(buf, sizeof(buf),
        "sphere_cal: diam=%.1fmm probe=%dµm hits=%d rapid=%dmmpm probe=%dmmpm pts=%zu computed=%d\n",
        (double)sphere_cal_.sphere_diam_mm,
        (int)sphere_cal_.probe_radius_um, (int)sphere_cal_.probe_hits,
        (int)sphere_cal_.rapid_speed_mm_min, (int)sphere_cal_.probe_speed_mm_min,
        sphere_cal_.point_count, (int)sphere_cal_.errors_computed);
    uart->puts(buf);

    if (sphere_cal_.errors_computed) {
        const auto& e = sphere_cal_.errors;
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  pos_err: X=%ld Y=%ld Z=%ld urad\n",
            (long)e.pos_x_urad, (long)e.pos_y_urad, (long)e.pos_z_urad);
        uart->puts(buf);
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  squareness: XY=%ld XZ=%ld YZ=%ld urad\n",
            (long)e.sq_xy_urad, (long)e.sq_xz_urad, (long)e.sq_yz_urad);
        uart->puts(buf);
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  straightness: Xy=%ld Xz=%ld Yx=%ld Yz=%ld Zx=%ld Zy=%ld urad\n",
            (long)e.str_x_y_urad, (long)e.str_x_z_urad,
            (long)e.str_y_x_urad, (long)e.str_y_z_urad,
            (long)e.str_z_x_urad, (long)e.str_z_y_urad);
        uart->puts(buf);
    }

    // Show measurement points
    for (size_t i = 0; i < sphere_cal_.point_count && i < 8; ++i) {
        const auto& pt = sphere_cal_.points[i];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  pt[%zu]: cmd(%ld,%ld,%ld) act(%ld,%ld,%ld)\n",
            i,
            (long)pt.cmd_x, (long)pt.cmd_y, (long)pt.cmd_z,
            (long)pt.act_x, (long)pt.act_y, (long)pt.act_z);
        uart->puts(buf);
    }
}

// Tables of STRAIGHT_POINTS from `from` to `to`, read at one place; beyond the ends the last value.
struct TableSpot {
    size_t i = 0;
    int64_t part = 0, all = 1;
    TableSpot(int32_t at, int32_t from, int32_t to) {
        all = static_cast<int64_t>(to) - from;
        int64_t u = static_cast<int64_t>(at) - from;
        u = (u < 0 ? 0 : u > all ? all : u) * static_cast<int64_t>(Kernel::STRAIGHT_POINTS - 1);
        i = static_cast<size_t>(u / all);
        if (i > Kernel::STRAIGHT_POINTS - 2) i = Kernel::STRAIGHT_POINTS - 2;
        part = u - static_cast<int64_t>(i) * all;
    }
    int32_t of(const int32_t t[]) const { return t[i] + static_cast<int32_t>((t[i + 1] - t[i]) * part / all); }
};

void Kernel::apply_compensation(int32_t& x, int32_t& y, int32_t& z) const {
    // The tables hold how far an axis is off (actual - commanded), so it goes the other way.
    if (linear_cal_[0].enabled) x -= get_linear_correction(0, x);
    if (linear_cal_[1].enabled) y -= get_linear_correction(1, y);
    if (linear_cal_[2].enabled) z -= get_linear_correction(2, z);
    int32_t by[3];
    geometry_shift(x, y, z, by);
    x += by[0]; y += by[1]; z += by[2];
}

void Kernel::geometry_shift(int32_t x, int32_t y, int32_t z, int32_t by[3]) const {
    by[0] = by[1] = by[2] = 0;
    if (!geometry_.enabled) return;
    by[1] = static_cast<int32_t>(static_cast<int64_t>(x) * geometry_.xy_error_urad / 1'000'000);
    by[2] = static_cast<int32_t>((static_cast<int64_t>(x) * geometry_.xz_error_urad + static_cast<int64_t>(y) * geometry_.yz_error_urad) / 1'000'000);
    if (sag_set_.load(std::memory_order_acquire)) {
        const TableSpot s(axes_[sag_axis_].commanded_position, sag_from_, sag_to_);
        for (size_t i = 0; i < 2; ++i) by[sag_moves_[i]] += s.of(sag_[1 + i]);
    }
    if (!straightness_set()) return;
    const int32_t at[3] = {x, y, z};
    for (size_t a = 0; a < 3; ++a) {
        if (straight_to_[a] <= straight_from_[a]) continue;
        const TableSpot s(at[a], straight_from_[a], straight_to_[a]);
        for (size_t n = 2 * a; n < 2 * a + 2; ++n) by[straight_target(n)] += s.of(straight_[n]);
    }
    if (!lean_set_.load(std::memory_order_acquire)) return;
    // How far each of the two has turned here: it grows evenly from the middle of the travel.
    const auto turned = [&](size_t lean, size_t a) {
        const int64_t all = static_cast<int64_t>(straight_to_[a]) - straight_from_[a];
        const int64_t u = 2 * static_cast<int64_t>(at[a]) - straight_from_[a] - straight_to_[a];
        return all <= 0 ? int64_t{0} : lean_[lean] * (u < -all ? -all : u > all ? all : u) / all;
    };
    const int64_t tip = static_cast<int64_t>(z) - reach_.load(std::memory_order_relaxed), roll_y = turned(RollY, 1);
    by[0] += static_cast<int32_t>((turned(PitchX, 0) + roll_y) * tip / 1'000'000'000);
    by[1] += static_cast<int32_t>(((lean_[StretchY] * static_cast<int64_t>(y)) + turned(YawY, 1) * x - (turned(RollX, 0) + turned(PitchY, 1)) * tip) / 1'000'000'000);
    by[2] += static_cast<int32_t>((lean_[StretchZ] * tip - roll_y * x) / 1'000'000'000);
}

int32_t Kernel::tilt_shift() const {
    if (!geometry_.enabled || !sag_set_.load(std::memory_order_acquire)) return 0;
    return TableSpot(axes_[sag_axis_].commanded_position, sag_from_, sag_to_).of(sag_[0]);
}

bool Kernel::set_leans(const int32_t lean[LEANS]) {
    for (size_t i = 0; i < LEANS; ++i) if (lean[i] > 2'000'000 || lean[i] < -2'000'000) return false;
    lean_set_.store(false, std::memory_order_release);
    for (size_t i = 0; i < LEANS; ++i) lean_[i] = lean[i];
    lean_set_.store(true, std::memory_order_release);
    return true;
}

bool Kernel::set_tilt_sag(size_t axis, size_t a, size_t b, int32_t from, int32_t to, const int32_t table[3][STRAIGHT_POINTS]) {
    if (axis < 3 || axis >= MAX_AXES || a > 2 || b > 2 || a == b || to <= from) return false;
    for (size_t n = 0; n < 3; ++n) for (size_t i = 0; i < STRAIGHT_POINTS; ++i) if (table[n][i] > um(200) || table[n][i] < -um(200)) return false;
    sag_set_.store(false, std::memory_order_release);
    if (sag_axis_ >= 3 && sag_axis_ != axis) axes_[sag_axis_].comp = 0;
    sag_axis_ = axis; sag_moves_[0] = a; sag_moves_[1] = b; sag_from_ = from; sag_to_ = to;
    for (size_t n = 0; n < 3; ++n) for (size_t i = 0; i < STRAIGHT_POINTS; ++i) sag_[n][i] = table[n][i];
    sag_set_.store(true, std::memory_order_release);
    return true;
}

void Kernel::clear_leans() {
    lean_set_.store(false, std::memory_order_release);
    sag_set_.store(false, std::memory_order_release);
}

bool Kernel::set_straightness(const int32_t from[3], const int32_t to[3], const int32_t table[STRAIGHT_TABLES][STRAIGHT_POINTS]) {
    // Two millimetres long at least, and 0.2 mm off at most: more is no error but a fault.
    for (size_t a = 0; a < 3; ++a) if (static_cast<int64_t>(to[a]) - from[a] < um(2000)) return false;
    for (size_t n = 0; n < STRAIGHT_TABLES; ++n) for (size_t i = 0; i < STRAIGHT_POINTS; ++i) if (table[n][i] > um(200) || table[n][i] < -um(200)) return false;
    straight_set_.store(false, std::memory_order_release);
    for (size_t a = 0; a < 3; ++a) { straight_from_[a] = from[a]; straight_to_[a] = to[a]; }
    for (size_t n = 0; n < STRAIGHT_TABLES; ++n) for (size_t i = 0; i < STRAIGHT_POINTS; ++i) straight_[n][i] = table[n][i];
    straight_set_.store(true, std::memory_order_release);
    return true;
}

void Kernel::clear_straightness() { straight_set_.store(false, std::memory_order_release); }

// Before the axes are moved. The correction follows where X, Y and Z are commanded to
// be. It grows by a few microns per millimetre at most; when a table is switched on, it
// comes in at 1.6 mm/s instead of in one step.
void Kernel::cycle_compensation() noexcept {
    constexpr int32_t kMost = um(1000), kStep = 4;
    int32_t p[3], q[3];
    for (size_t i = 0; i < 3; ++i) p[i] = q[i] = axes_[i].commanded_position;
    apply_compensation(q[0], q[1], q[2]);
    // The tilting table keeps the last of the four, even with nothing to undo: its share has to go again.
    for (size_t k = 0; k < 4; ++k) {
        if (k == 3 && sag_axis_ < 3) break;
        const size_t i = k < 3 ? k : sag_axis_;
        Axis& a = axes_[i];
        // The drive that homes itself is about to give its position another meaning.
        if (!a.drive || a.mode == Mode::Homing || a.counts_turns()) continue;
        int32_t goal = k < 3 ? q[i] - p[i] : tilt_shift();
        goal = goal > kMost ? kMost : goal < -kMost ? -kMost : goal;
        const int32_t by = goal - a.comp;
        a.comp += by > kStep ? kStep : by < -kStep ? -kStep : by;
    }
    for (const auto& g : gantrys_) {
        if (!g.in_use) continue;
        const int32_t c = axes_[g.primary_axis].comp;
        axes_[g.secondary_axis].comp = static_cast<int32_t>(static_cast<int64_t>(c) * g.ratio_num / g.ratio_den);
    }
}

void Kernel::dump_positions(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    char buf[160];
    auto traj_name = [](TrajState s) -> const char* {
        switch (s) {
            case TrajState::Idle:        return "idle";
            case TrajState::MoveReady:   return "ready";
            case TrajState::Accel:      return "accel";
            case TrajState::ConstantVel: return "cruise";
            case TrajState::Decel:      return "decel";
            case TrajState::Holding:     return "hold";
        }
        return "?";
    };
    size_t shown = 0;
    for (size_t i = 0; i < MAX_AXES; ++i) {
        const auto& a = axes_[i];
        // Show axis if it has a drive hooked or a non-idle trajectory.
        if (!a.drive && a.traj_state == TrajState::Idle) continue;
        ++shown;
        const int32_t ferr = a.commanded_position - a.actual_position_feedback;
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  ax[%02zu] traj=%s hm=%d cmd=%ld act=%ld tgt=%ld v=%ld a=%ld j=%ld ferr=%ld max_ferr=%lu cpr=%lu drive=%s%s\n",
            i,
            traj_name(a.traj_state),
            a.homing.done() ? 1 : 0,
            (long)a.commanded_position,
            (long)a.actual_position_feedback,
            (long)a.target,
            (long)a.target_velocity,
            (long)a.current_accel_cps2,
            (long)a.jerk_cps3,
            (long)ferr,
            (unsigned long)a.max_following_error,
            (unsigned long)a.counts_per_rev,
            a.drive ? "yes" : "no",
            a.fault_latched ? " FAULT" : "");
        uart->puts(buf);
        // Task 1.5 — print the decoded error code when a fault is latched
        // (or was latched and not yet cleared via fault_reset). Keeps the
        // `mpos` dump a single command that shows both motion state and
        // the drive's own "why am I faulted" answer.
        if (a.last_error_code != 0) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "         0x603F=0x%04x %s\n",
                (unsigned)a.last_error_code,
                cia402::error_text(a.last_error_code));
            uart->puts(buf);
        }
    }
    if (shown == 0) {
        uart->puts("  no axes hooked or moving\n");
    }
}

// -----------------------------------------------------------------------------
// MPG — manual pulse generator (handwheel)
// -----------------------------------------------------------------------------

void Kernel::wire_mpg_source(uint8_t master_id, uint16_t slave_index,
                             uint8_t byte_offset, uint8_t cpd) noexcept {
    // Re-binding from a different source must drop the prior baseline so
    // the first post-bind sample doesn't fire a spurious huge delta from
    // whatever the new slot happened to contain.
    mpg_.master_id.store(master_id, std::memory_order_relaxed);
    mpg_.slave_index.store(slave_index, std::memory_order_relaxed);
    mpg_.byte_offset.store(byte_offset, std::memory_order_relaxed);
    mpg_.counts_per_detent.store(cpd > 0 ? cpd : 1, std::memory_order_relaxed);
    mpg_.have_baseline = false;
    mpg_.bound.store(true, std::memory_order_release);
}

void Kernel::set_mpg_active(bool on) noexcept {
    if (on) mpg_.have_baseline = false;  // resume cleanly from current counter
    mpg_.active.store(on, std::memory_order_release);
}

void Kernel::set_mpg_target_axis(uint32_t axis_idx) noexcept {
    if (axis_idx >= MAX_AXES) return;
    mpg_.target_axis.store(axis_idx, std::memory_order_release);
}

void Kernel::set_mpg_scale(int32_t cps_per_detent) noexcept {
    mpg_.velocity_scale_cps_per_detent.store(cps_per_detent, std::memory_order_release);
}

void Kernel::simulate_mpg_delta(int32_t delta_counts) noexcept {
    mpg_.pending_simulated_delta.fetch_add(delta_counts, std::memory_order_acq_rel);
}

Kernel::MpgStatus Kernel::mpg_status() const noexcept {
    MpgStatus s{};
    s.bound        = mpg_.bound.load(std::memory_order_acquire);
    s.active       = mpg_.active.load(std::memory_order_acquire);
    s.target_axis  = mpg_.target_axis.load(std::memory_order_acquire);
    s.master_id    = mpg_.master_id.load(std::memory_order_relaxed);
    s.slave_index  = mpg_.slave_index.load(std::memory_order_relaxed);
    s.byte_offset  = mpg_.byte_offset.load(std::memory_order_relaxed);
    s.counts_per_detent = mpg_.counts_per_detent.load(std::memory_order_relaxed);
    s.velocity_scale_cps_per_detent =
        mpg_.velocity_scale_cps_per_detent.load(std::memory_order_relaxed);
    s.last_counter = mpg_.last_counter_pub.load(std::memory_order_acquire);
    s.last_delta   = mpg_.last_delta_pub.load(std::memory_order_acquire);
    return s;
}

// End the wheel's own velocity command. Without this the axis kept running at
// the last pulse's speed after the wheel stopped.
void Kernel::release_mpg_axis() noexcept {
    if (mpg_.driving_axis < 0) return;
    (void)command_velocity(static_cast<size_t>(mpg_.driving_axis), 0, 0, /*ramp=*/false);
    mpg_.driving_axis = -1;
}

void Kernel::cycle_mpg(uint64_t /*t_now*/) noexcept {
    // Hot path — runs every 250 µs whether bound or not. Front-load the
    // cheapest exit so an unconfigured kernel pays only one atomic read.
    if (!mpg_.bound.load(std::memory_order_acquire)) return;

    // Master deadline faults inhibit handwheel motion the same way they
    // inhibit autonomous motion — the operator must clear the fault
    // before the wheel reanimates the axis.
    if (any_bus_faulted()) {
        mpg_.have_baseline = false;
        release_mpg_axis();
        return;
    }

    // Sample the slave PDO. Decoupled from machine_registry's signal
    // pipeline so the per-cycle path stays lock-free and allocation-free.
    int32_t counter = 0;
    const uint8_t  master_id   = mpg_.master_id.load(std::memory_order_relaxed);
    const uint16_t slave_index = mpg_.slave_index.load(std::memory_order_relaxed);
    const uint8_t  byte_off    = mpg_.byte_offset.load(std::memory_order_relaxed);
    ethercat::Master* master =
        (master_id == 0) ? &ethercat::g_master_a :
        (master_id == 1) ? &ethercat::g_master_b : nullptr;
    if (master && slave_index < ethercat::MAX_SLAVES) {
        const auto& slot = master->slave(slave_index).tx_process_data;
        if (static_cast<size_t>(byte_off) + 4u <= slot.size()) {
            counter = static_cast<int32_t>(
                static_cast<uint32_t>(slot[byte_off + 0]) |
                (static_cast<uint32_t>(slot[byte_off + 1]) << 8) |
                (static_cast<uint32_t>(slot[byte_off + 2]) << 16) |
                (static_cast<uint32_t>(slot[byte_off + 3]) << 24));
        }
    }

    // Drain any benchtop-injected delta and synthesise a counter shift on
    // top of the real reading. Atomic-exchange so two CLI calls in flight
    // accumulate rather than overwriting each other.
    int32_t injected = mpg_.pending_simulated_delta.exchange(0, std::memory_order_acq_rel);

    int32_t delta_counter = 0;
    if (mpg_.have_baseline) {
        // 32-bit signed difference; well-defined wrap-around because the
        // subtraction is performed on the unsigned representations and
        // the natural-wrap result is what an operator's quadrature
        // counter produces at rollover.
        delta_counter = static_cast<int32_t>(
            static_cast<uint32_t>(counter) - static_cast<uint32_t>(mpg_.baseline_counter));
    }
    mpg_.baseline_counter = counter;
    mpg_.have_baseline    = true;

    delta_counter += injected;

    mpg_.last_counter_pub.store(counter, std::memory_order_release);
    mpg_.last_delta_pub.store(delta_counter, std::memory_order_release);

    if (delta_counter == 0 || !mpg_.active.load(std::memory_order_acquire)) {
        release_mpg_axis();
        return;
    }

    const uint8_t cpd = mpg_.counts_per_detent.load(std::memory_order_relaxed);
    const int32_t scale = mpg_.velocity_scale_cps_per_detent.load(std::memory_order_relaxed);
    if (cpd == 0 || scale == 0) return;

    // detents_q10 keeps fractional handwheel motion (slower than one
    // detent per cycle) without losing it to integer truncation.
    const int64_t detents_q10 = (static_cast<int64_t>(delta_counter) * 1024) / cpd;
    const int64_t velocity64  = (detents_q10 * scale) / 1024;
    int32_t velocity_cps = static_cast<int32_t>(velocity64);

    const uint32_t axis_idx = mpg_.target_axis.load(std::memory_order_acquire);
    if (axis_idx >= MAX_AXES) return;
    Axis& a = axes_[axis_idx];

    // Refuse to drive a faulted axis — operator must clear the fault
    // before the handwheel reanimates motion. Same gating as autonomous
    // moves.
    if (mpg_.driving_axis != static_cast<int32_t>(axis_idx)) release_mpg_axis();
    if (a.fault_latched) return;

    // Leave an axis alone while something else moves it: a program or step
    // jog in progress, homing, a held jog button or the spindle.
    if (mpg_.driving_axis < 0 &&
        (a.mode == Mode::Homing || a.mode == Mode::CSV ||
         (a.traj_state != TrajState::Idle && a.traj_state != TrajState::Holding))) {
        return;
    }
    // Not ramped: a detent is a pulse one cycle long, and a ramp would lose
    // most of its travel.
    mpg_.driving_axis = command_velocity(axis_idx, velocity_cps, 0, /*ramp=*/false)
        ? static_cast<int32_t>(axis_idx) : -1;
}

// -----------------------------------------------------------------------------
// Hardware safety poller — see motion.hpp::cycle_safety for the contract.
// -----------------------------------------------------------------------------
namespace {

// Names mirror devices/embedded_signals.tsv. Kept in a static table so the
// per-cycle poller compiles to a tight unrolled loop and the diagnostic
// dump shares one source of truth. Index 0..3 = X−/X+/Y−/Y+, 4..5 = Z±,
// 6..7 = A±. Mapping to axis indices follows the convention X=0, Y=1,
// Z=2, A=3 (set by motion_wiring TSV in practice; the safety poller
// only needs the kernel's axis index).
struct LimitBinding {
    const char* signal_name;
    uint32_t    safety_bit;
    uint8_t     axis_index;
    int8_t      direction;   // +1 = positive limit, -1 = negative limit
};
constexpr LimitBinding kLimitBindings[] = {
    {"limit_x_neg", machine::Registry::SAFETY_LIMIT_X_NEG, 0, -1},
    {"limit_x_pos", machine::Registry::SAFETY_LIMIT_X_POS, 0, +1},
    {"limit_y_neg", machine::Registry::SAFETY_LIMIT_Y_NEG, 1, -1},
    {"limit_y_pos", machine::Registry::SAFETY_LIMIT_Y_POS, 1, +1},
    {"limit_z_neg", machine::Registry::SAFETY_LIMIT_Z_NEG, 2, -1},
    {"limit_z_pos", machine::Registry::SAFETY_LIMIT_Z_POS, 2, +1},
    {"limit_a_neg", machine::Registry::SAFETY_LIMIT_A_NEG, 3, -1},
    {"limit_a_pos", machine::Registry::SAFETY_LIMIT_A_POS, 3, +1},
};

} // namespace

void Kernel::cycle_safety(uint64_t now_us) noexcept {
    // Lock-free single-atomic snapshot of all 10 hard-RT safety inputs so
    // hart 1 (dedicated motion core) never contends on machine::g_registry's
    // spinlock against core 0's UI/ladder/HMI threads.
    const uint32_t mask = machine::g_registry.safety_mask();
    if (mask == 0 && !safety_.door_was_asserted) return;

    // E-stop: highest-priority. Trip both masters unconditionally — the
    // call is idempotent so re-tripping every cycle while the button is
    // held costs only one log line on the first edge.
    const bool estop = (mask & machine::Registry::SAFETY_ESTOP) != 0;
    if (estop) {
        // Deterministic LOCAL stop first: latch every axis into FaultReaction
        // and engage its brake in THIS pass.
        for (size_t ai = 0; ai < MAX_AXES; ++ai) {
            Axis& a = axes_[ai];
            if (!a.fault_latched) {
                a.fault_latched = true;
                stats_.faults.fetch_add(1, std::memory_order_relaxed);
            }
            a.request_stop(StopAction::FaultReaction, now_us);
        }
        // Drop everything queued and refuse new motion until RESET. Axes
        // without a drive have no other gate: they used to carry on.
        if (!estop_latched()) trip_estop();
        // Then trip both masters (idempotent — one log line on the first edge).
        for (auto* m : masters_) m->trip_fault("hardware estop");
    }

    // Per-axis limits. Only fault when the operator is driving INTO the
    // limit; allow motion AWAY so they can jog off the hardstop.
    for (const auto& lb : kLimitBindings) {
        if ((mask & lb.safety_bit) == 0) continue;
        if (lb.axis_index >= MAX_AXES) continue;
        Axis& a = axes_[lb.axis_index];
        const int32_t v = a.target_velocity;
        const bool driving_into =
            (lb.direction > 0 && v > 0) ||
            (lb.direction < 0 && v < 0);
        if (driving_into && !a.fault_latched) {
            a.fault_latched = true;
            a.request_stop(StopAction::FaultReaction, now_us);
            stop_axis(lb.axis_index);
            stats_.faults.fetch_add(1, std::memory_order_relaxed);
        }
    }

    // Door interlock: rising edge holds every channel and stops the spindle.
    const bool door = (mask & machine::Registry::SAFETY_DOOR_INTERLOCK) != 0;
    if (door && !safety_.door_was_asserted) interlock_hold();
    safety_.door_was_asserted = door;
}

Kernel::SafetyStatus Kernel::safety_status() const noexcept {
    const uint32_t mask = machine::g_registry.safety_mask();
    SafetyStatus s{};
    s.estop            = (mask & machine::Registry::SAFETY_ESTOP) != 0;
    s.door_interlock   = (mask & machine::Registry::SAFETY_DOOR_INTERLOCK) != 0;
    s.master_a_faulted = ethercat::g_master_a.is_deadline_faulted();
    s.master_b_faulted = ethercat::g_master_b.is_deadline_faulted();
    s.estop_latched    = estop_latched();
    s.stopping         = stop_active();
    for (const auto& lb : kLimitBindings) {
        if (lb.axis_index >= MAX_AXES) continue;
        const bool v = (mask & lb.safety_bit) != 0;
        if (lb.direction > 0) s.limit_pos[lb.axis_index] = v;
        else                  s.limit_neg[lb.axis_index] = v;
    }
    return s;
}

void Kernel::dump_safety(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    const auto s = safety_status();
    char buf[160];
    kernel::util::k_snprintf(buf, sizeof(buf),
        "safety: estop=%s door_interlock=%s ec0=%s ec1=%s\n",
        s.estop          ? "ASSERTED" : "ok",
        s.door_interlock ? "ASSERTED" : "ok",
        s.master_a_faulted ? "FAULT" : "ok",
        s.master_b_faulted ? "FAULT" : "ok");
    uart->puts(buf);
    kernel::util::k_snprintf(buf, sizeof(buf),
        "  motion: %s%s\n",
        s.estop_latched ? "E-STOP LATCHED, press RESET" : "ready",
        s.stopping      ? " (stopping)" : "");
    uart->puts(buf);
    for (const auto& lb : kLimitBindings) {
        if (lb.axis_index >= MAX_AXES) continue;
        const bool v = (lb.direction > 0)
            ? s.limit_pos[lb.axis_index]
            : s.limit_neg[lb.axis_index];
        const Axis& a = axes_[lb.axis_index];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  %-12s axis=%u dir=%s state=%s axis_fault=%s\n",
            lb.signal_name,
            (unsigned)lb.axis_index,
            (lb.direction > 0) ? "+" : "-",
            v ? "ASSERTED" : "ok",
            a.fault_latched ? "LATCHED" : "ok");
        uart->puts(buf);
    }
}

void Kernel::dump_mpg(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    const auto s = mpg_status();
    char buf[160];
    if (!s.bound) {
        uart->puts("mpg: unbound (use motion_wiring or `mpg bind` to attach a slave)\n");
        return;
    }
    kernel::util::k_snprintf(buf, sizeof(buf),
        "mpg: %s axis=%lu master=%u slave=%u off=%u cpd=%u scale=%ld cps/detent\n",
        s.active ? "ACTIVE" : "idle",
        (unsigned long)s.target_axis,
        (unsigned)s.master_id, (unsigned)s.slave_index, (unsigned)s.byte_offset,
        (unsigned)s.counts_per_detent,
        (long)s.velocity_scale_cps_per_detent);
    uart->puts(buf);
    kernel::util::k_snprintf(buf, sizeof(buf),
        "     last_counter=%ld last_delta=%ld\n",
        (long)s.last_counter, (long)s.last_delta);
    uart->puts(buf);
}

} // namespace motion

// Strong definition of the emergency safe-stop hook declared weak in
// cpp_runtime_stubs.cpp. Called from heap_panic_oom() (and any other
// last-ditch path) to bring motion to a safe state before the kernel halts:
// request a fault-reaction stop on every axis and trip both EtherCAT masters.
// Kept dependency-light and idempotent so it's safe to call from a failing
// allocator context.
extern "C" void minios_emergency_safe_stop() {
    motion::g_motion.trip_estop();
    for (size_t ai = 0; ai < motion::MAX_AXES; ++ai) {
        motion::g_motion.request_stop(ai, motion::StopAction::FaultReaction);
    }
    ethercat::g_master_a.trip_fault("emergency safe stop");
    ethercat::g_master_b.trip_fault("emergency safe stop");
}
