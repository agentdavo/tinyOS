// SPDX-License-Identifier: MIT OR Apache-2.0
//
// 32-axis motion kernel for miniOS. This is the "shape" layer: it defines the
// public types that the rest of the codebase (CLI, EtherCAT master, trajectory
// planners) will depend on. The three design lessons baked into this API come
// from the Teknic ClearPath-EC brief (devices/clearpath_ec.md):
//
//   1. Composable homing FSA (approach dir x edge x trigger x backoff) rather
//      than hard-coded CiA-402 method numbers. Torque-threshold is a
//      first-class trigger so "home-on-hard-stop" composes naturally.
//
//   2. Per-mode Controlword masks + a CiA-402 DriveStateMachine that walks
//      Switch-On-Disabled -> Ready-to-Switch-On -> Switched-On ->
//      Operation-Enabled instead of letting callers poke bits directly.
//
//   3. Brake latency and stop matrix as first-class state: five configurable
//      stop actions, an explicit engaging -> servo_disable handshake gated by
//      Delay Disable Time, and ConnectionLost routed through the matrix (CSP
//      abrupt-stops regardless).
//
// Freestanding C++20, no heap, no exceptions, no RTTI.

#ifndef MOTION_MOTION_HPP
#define MOTION_MOTION_HPP

#include "hal.hpp"
#include "ethercat/encoder_input.hpp"
#include "ethercat/cia402.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace ethercat { class Master; }

namespace motion {

constexpr size_t MAX_AXES = 32;

// Motion counts per mm (linear axes) or degree (rotary ones): positions resolve
// to 0.0001. An int32 position reaches +-214 m.
constexpr int32_t COUNTS_PER_UNIT = 10'000;
// Thousandths of a mm or degree, in counts.
constexpr int32_t um(int32_t n) noexcept { return n * (COUNTS_PER_UNIT / 1000); }

// -----------------------------------------------------------------------------
// Mode / State enumerations
// -----------------------------------------------------------------------------

enum class Mode : uint8_t {
    None = 0,
    CSP,     // Cyclic Synchronous Position
    CSV,     // Cyclic Synchronous Velocity
    CST,     // Cyclic Synchronous Torque
    PP,      // Profile Position
    PV,      // Profile Velocity
    TQ,      // Profile Torque
    Homing,
};

// CiA-402 drive state as decoded from status_word (0x6041).
enum class DriveState : uint8_t {
    NotReady = 0,
    SwitchOnDisabled,
    ReadyToSwitchOn,
    SwitchedOn,
    OperationEnabled,
    QuickStopActive,
    FaultReactionActive,
    Fault,
};

// Stop-behaviour choices (maps to 0x605A/0x605C/0x605D/0x605E/0x6007 values).
enum class StopKind : uint8_t {
    PositionHold = 0,   // hold closed-loop at current position
    DynamicBrake,       // short motor windings
    Coast,              // disable amplifier, freewheel
    Decel,              // decelerate along a profile
};

// Five independent stop actions the motion kernel models explicitly.
enum class StopAction : uint8_t {
    QuickStop = 0,      // 0x605A
    Disable,            // 0x605C (controlled-shutdown action)
    Halt,               // 0x605D (controlword bit 8)
    FaultReaction,      // 0x605E
    Abort,              // 0x6007 (abort connection option - ignored in CSP)
};

// Source of the homing trigger edge.
enum class TriggerSource : uint8_t {
    LimitSwitch = 0,
    IndexPulse,
    TorqueThreshold,    // home-on-hard-stop (ClearPath methods -1/-2)
    EncoderPosition,
    TouchProbe,
};

// Brake engagement phase. The servo may not be disabled until the physical
// brake has had `engage_delay_us` to latch, hence the explicit intermediate
// `Engaging` state.
enum class BrakePhase : uint8_t {
    Released = 0,       // motor live, brake off
    Releasing,          // waiting release_delay_us after command
    Engaging,           // stop requested, waiting engage_delay_us before servo-off
    Engaged,            // brake latched, servo disabled
};

// -----------------------------------------------------------------------------
// Configuration / plan structures
// -----------------------------------------------------------------------------

struct HomingPlan {
    bool          approach_positive   = true;   // direction of fast-search move
    bool          rising_edge         = true;   // which edge of trigger counts
    TriggerSource trigger             = TriggerSource::LimitSwitch;
    int32_t       backoff_counts      = 0;      // move this far opposite after trigger
    int32_t       creep_speed_cps     = um(10'000);   // counts/s during confirm phase
    int32_t       fast_speed_cps      = um(100'000);  // counts/s during initial search
    // TorqueThreshold-specific: ClearPath 0x216B 'Hardstop Torque Maximum', in
    // permille of peak torque (500 = 50.0%).
    int16_t       torque_threshold_permille = 500;
    // Engineering timeout; 0 = none.
    uint32_t      timeout_ms          = 0;
};

struct BrakeConfig {
    uint32_t engage_delay_us  = 10000;  // 0x2170 Delay Disable Time default
    uint32_t release_delay_us = 5000;
};

// Stop matrix: one StopKind per StopAction, configurable per axis. Defaults
// below mirror ClearPath/typical CiA-402 safe defaults.
struct StopMatrix {
    StopKind quick_stop      = StopKind::Decel;
    StopKind disable         = StopKind::PositionHold;
    StopKind halt            = StopKind::Decel;
    StopKind fault_reaction  = StopKind::DynamicBrake;
    StopKind abort_connection = StopKind::DynamicBrake;

    constexpr StopKind for_action(StopAction a) const noexcept {
        switch (a) {
            case StopAction::QuickStop:     return quick_stop;
            case StopAction::Disable:       return disable;
            case StopAction::Halt:          return halt;
            case StopAction::FaultReaction: return fault_reaction;
            case StopAction::Abort:         return abort_connection;
        }
        return StopKind::DynamicBrake;
    }
};

// -----------------------------------------------------------------------------
// CiA-402 Controlword helpers
// -----------------------------------------------------------------------------

// Per-mode controlword masks. Some bits are only legal in certain modes:
//   - Halt (bit 8) is valid in PP/PV/TQ/HM only.
//   - External limits (bits 11/12) are ignored in CST/TQ.
// ControlwordBuilder applies the right mask for the active mode so callers
// never poke bits that the drive will ignore or reject.
struct ControlwordBuilder {
    // CiA-402 standard bits (0-3): SO / EV / QS / EO.
    static constexpr uint16_t SWITCH_ON        = 1u << 0;
    static constexpr uint16_t ENABLE_VOLTAGE   = 1u << 1;
    static constexpr uint16_t QUICK_STOP_N     = 1u << 2;  // 0 = quick stop
    static constexpr uint16_t ENABLE_OPERATION = 1u << 3;
    static constexpr uint16_t FAULT_RESET      = 1u << 7;
    static constexpr uint16_t HALT             = 1u << 8;
    static constexpr uint16_t HOMING_START     = 1u << 4;  // in Homing mode
    static constexpr uint16_t PP_NEW_SETPOINT  = 1u << 4;  // in PP mode
    static constexpr uint16_t EXT_LIMIT_POS    = 1u << 11;
    static constexpr uint16_t EXT_LIMIT_NEG    = 1u << 12;

    // Returns the mask of bits that are legal to set in `mode`. Any bits
    // outside the mask get cleared when the caller asks us to emit a CW.
    static constexpr uint16_t legal_mask(Mode mode) noexcept {
        uint16_t m = 0x008F;  // bits 0..3 and 7 always legal
        switch (mode) {
            case Mode::PP:     return m | HALT | PP_NEW_SETPOINT | EXT_LIMIT_POS | EXT_LIMIT_NEG;
            case Mode::PV:     return m | HALT | EXT_LIMIT_POS | EXT_LIMIT_NEG;
            case Mode::TQ:     return m | HALT;  // CST/TQ ignore ext limits
            case Mode::Homing: return m | HALT | HOMING_START | EXT_LIMIT_POS | EXT_LIMIT_NEG;
            case Mode::CSP:
            case Mode::CSV:    return m | EXT_LIMIT_POS | EXT_LIMIT_NEG;
            case Mode::CST:    return m;  // no halt, no ext limits
            case Mode::None:
            default:           return m;
        }
    }

    // Apply legality rules; clear any bit that is not legal in this mode.
    static constexpr uint16_t sanitize(uint16_t cw, Mode mode) noexcept {
        return cw & legal_mask(mode);
    }
};

// Walks the CiA-402 FSA one step at a time. next_control_word() is meant to be
// called every cycle: it looks at the drive's latest status word plus the
// desired target mode, and emits the controlword that advances the drive one
// state closer to Operation-Enabled (or keeps it there).
class DriveStateMachine {
public:
    DriveState decode(uint16_t status) const noexcept;

    // Returns the next controlword to send to advance toward Operation-Enabled
    // in `mode`. Bits outside the per-mode legal mask are cleared.
    uint16_t next_control_word(uint16_t status, Mode mode) const noexcept;

    // Compose a stop controlword for a given StopAction while in `mode`.
    uint16_t stop_control_word(StopAction action, Mode mode) const noexcept;
};

// -----------------------------------------------------------------------------
// Homing engine
// -----------------------------------------------------------------------------

class HomingEngine {
public:
    enum class Phase : uint8_t {
        Idle = 0,
        Fast,        // seeking trigger at fast_speed_cps
        Creep,       // confirming trigger at creep_speed_cps after back-off
        Triggered,   // trigger latched, about to back off
        BackingOff,  // applying backoff_counts in the opposite direction
        Done,
        Fault,
    };

    void  start(const HomingPlan& plan) noexcept;
    void  abort() noexcept;
    void  force_done() noexcept { phase_ = Phase::Done; }
    Phase step(uint16_t status, int32_t pos, int16_t torque_permille) noexcept;
    Phase phase() const noexcept { return phase_; }
    bool  done() const noexcept { return phase_ == Phase::Done; }
    const HomingPlan& plan() const noexcept { return plan_; }

    // Name helper for diagnostics.
    static const char* phase_name(Phase p) noexcept;

private:
    HomingPlan plan_{};
    Phase      phase_       = Phase::Idle;
    int32_t    trigger_pos_ = 0;
    bool       prev_level_  = false;
};

// -----------------------------------------------------------------------------
// Per-axis state
// -----------------------------------------------------------------------------

// Trajectory generator state for a "move to position" command.
enum class TrajState : uint8_t {
    Idle = 0,     // No commanded motion in progress.
    MoveReady,    // Target latched; next cycle begins accel.
    Accel,        // S-curve: accelerating (jerk limited)
    ConstantVel,  // S-curve: at max velocity
    Decel,        // S-curve: decelerating (jerk limited)
    Holding,      // At target; commanded_position == target.
};

// Default motion profile limits.
// TODO: follow-up reads these from the device DB (object 0x6083/0x6081/...).
constexpr int32_t DEFAULT_ACCEL_CPS2 = um(10'000'000);   // 10 m/s^2
constexpr int32_t DEFAULT_JERK_CPS3  = um(100'000'000);  // 100 m/s^3 (S-curve jerk)
constexpr int32_t DEFAULT_VMAX_CPS   = um(1'000'000);    // 1 m/s
// Canonical motion counts per user unit (mm for linear axes, deg for rotary).
// Shared across motion, cnc::interp, render::kinematic, and UI readouts so all
// subsystems agree on one scale (0.01 mm / 0.01 deg per count).
constexpr float   DEFAULT_COUNTS_PER_UNIT = COUNTS_PER_UNIT;

struct Axis {
    // ---- Hot line (cache-line 0) -------------------------------------------
    // Fields touched every 250 µs motion tick. Grouped at the head of the
    // struct under `alignas(64)` so a single cache-line fetch covers all of
    // them — iterating 32 axes per cycle keeps misses bounded to 32 lines
    // instead of 4×32=128 under the previous scatter-layout. Kept in
    // read-order of `cycle_axis` to minimise false dependencies.
    //
    //   offset 0    drive*          (8 B)  — first read: null-check
    //   offset 8    commanded_position    (4 B)
    //   offset 12   actual_position_feedback (4 B)
    //   offset 16   target          (4 B) — latched setpoint
    //   offset 20   target_velocity (4 B)
    //   offset 24   status_word     (2 B, atomic) — decoded via fsa_
    //   offset 26   control_word    (2 B, atomic) — emitted post-decode
    //   offset 28   actual_torque_permille (2 B, atomic)
    //   offset 30   traj_state      (1 B) — checked on every tick
    //   remaining bytes of the line = scratch for cold fields below.
    alignas(64) cia402::Drive* drive    = nullptr;
    uint16_t  station_addr              = 0;
    int32_t   commanded_position        = 0;
    int32_t   actual_position_feedback  = 0;
    int32_t   target                    = 0;
    int32_t   target_velocity           = 0;         // current cps
    std::atomic<uint16_t> status_word{0};            // 0x6041
    std::atomic<uint16_t> control_word{0};           // 0x6040
    std::atomic<int16_t>  actual_torque_permille{0}; // 0x6077: 0.1 % of peak torque
    TrajState traj_state                = TrajState::Idle;
    std::atomic<bool> torque_known{false};           // the drive reports it

    // S-curve state tracking (jerk-limited profiling)
    int32_t   current_accel_cps2       = 0;         // current acceleration
    int32_t   traj_start_pos           = 0;         // position when move started
    int32_t   decel_start_pos          = 0;         // position where decel begins
    int32_t   prev_target_velocity     = 0;        // for smooth velocity transitions
    int64_t   pos_frac_num             = 0;        // sub-count accumulator (units: 1e-6 counts)
    int32_t   fine_part                = 0;        // the same, as last sent to the drive
    // Kernel::move_smooth(): how long the move takes in all, 0 = not such a move, and how much
    // of that is over. HOLD and the feed knob slow that clock.
    uint32_t  smooth_us                = 0;
    double    smooth_gone_us           = 0;

    // Look-ahead chain ring (depth N). When a fresh `move_to` arrives
    // while the trajectory is mid-flight, the new {target, vmax} pair is
    // queued here instead of overwriting `target`. step_trajectory pops
    // the head at the moment the current target would have transitioned
    // to Holding, preserving velocity through same-direction transitions
    // and applying the popped block's pre-scaled vmax (so a coordinated
    // multi-axis block's scaling carries to the chain seam without
    // contaminating the next block's pace). Reverse-direction chain
    // entries fall through to a normal Holding stop and stay queued for
    // the next move_to to pick them up.
    struct ChainEntry {
        int32_t target   = 0;
        int32_t vmax_cps = 0;     // axis-side vmax to apply on swap
        uint16_t block_id = 0;    // tags the source block for M62/M63 sync drain
        bool    valid    = false;
    };
    static constexpr size_t CHAIN_DEPTH = 8;
    ChainEntry chain[CHAIN_DEPTH]{};
    uint8_t    chain_head            = 0;
    uint8_t    chain_count           = 0;
    // Guards the chain ring + target latch. queue_move runs on the
    // interpreter/CLI thread while step_trajectory pops on the RT motion
    // thread; without this the two race on chain_head/chain_count and can
    // drop or double-execute a motion block. Critical sections are tiny.
    kernel::core::Spinlock chain_lock;
    // Block id of the trajectory currently being executed (the active
    // target). 0 = no block tagged. Updated at each chain pop.
    uint16_t   active_block_id       = 0;
    // Greatest block id that has retired on this axis (chain pop seam
    // or chain-empty Holding seam). cycle_channel reduces these to a
    // per-channel completed_block_id once per cycle.
    uint16_t   last_completed_block_id = 0;
    // Set while a coordinated path moves this axis: the position comes from
    // Kernel::cycle_paths(), not from step_trajectory(). Motion thread only.
    bool       on_path               = false;
    int32_t    path_position         = 0;

    // ---- Warm line (cache-line 1) ------------------------------------------
    // Cross-core mirrors + frequently-read scalars that aren't strictly on
    // every cycle but are close. `actual_pos` / `target_pos` are diagnostic
    // mirrors of commanded_position / actual_position_feedback published
    // for the CLI `mpos` dump.
    std::atomic<int32_t>  actual_pos{0};             // 0x6064 (CLI mirror)
    std::atomic<int32_t>  target_pos{0};             // 0x607A / 0x60C1 (CLI mirror)
    int32_t   accel_cps2                = DEFAULT_ACCEL_CPS2;
    int32_t   jerk_cps3                 = DEFAULT_JERK_CPS3;
    int32_t   vmax_cps                  = DEFAULT_VMAX_CPS;
    // Boot-time native vmax. sync_move's coordinated scale overwrites
    // vmax_cps for the duration of a queued block; on chain-empty
    // Holding we restore from this so subsequent un-coordinated moves
    // (CLI jog, MDI single-axis) run at the axis's full cap rather than
    // inheriting an ancient block's scale. Set by hook_drive /
    // apply_drive_limits.
    int32_t   natural_vmax_cps          = DEFAULT_VMAX_CPS;
    int32_t   max_following_error       = 0;         // |commanded - actual| peak

    // Kernel-owned state (cold — read at state-transition events, not per tick).
    Mode        mode               = Mode::None;
    DriveState  state              = DriveState::NotReady;
    BrakeConfig brake              = {};
    BrakePhase  brake_phase        = BrakePhase::Engaged;
    uint64_t    brake_t_start_us   = 0;
    StopMatrix  stops              = {};
    bool        connection_lost    = false;
    // Operator's intent. An axis with a drive gets it from RESET or
    // enable_axis() only, never from a move; `kept_off` is a disable_axis()
    // that RESET must not undo.
    bool        enabled            = false;
    bool        kept_off           = false;

    HomingEngine homing            = {};

    // Encoder configuration - supports multiple setups:
    //   1. Motor encoder only (drive's built-in)
    //   2. External encoder only (BiSS at chuck/axis)
    //   3. Dual-loop (motor + external, with outer compensation)
    enum class EncoderSource : uint8_t {
        Motor = 0,     // Use motor encoder (default, simplest)
        External = 1,   // Use external encoder (direct drive)
        Dual = 2       // Dual-loop: external for position, motor for velocity
    };
    struct EncoderConfig {
        EncoderSource source = EncoderSource::Motor;
        uint32_t motor_cpr = 0;        // Motor encoder counts/rev (from drive 0x608F)
        uint32_t external_cpr = 0;     // External encoder CPR (EL5042, etc)
        uint32_t gear_num = 1;         // Gear ratio numerator
        uint32_t gear_den = 1;         // Gear ratio denominator (1:1 default)
        int32_t  sign = 1;            // ±1, flips direction if needed
    } encoder;

    // Legacy: counts_per_rev kept for compatibility, maps to motor_cpr
    uint32_t counts_per_rev        = 0;
    float    counts_per_unit       = DEFAULT_COUNTS_PER_UNIT;

    // Task 2.4 — per-axis pending software-position-limit push. The
    // operator arms these via `Kernel::arm_post_homing_limits(axis, neg,
    // pos)`; once `homing` transitions to Done AND statusword bit 8
    // (Has Homed) observes high, `cycle_axis` pushes them to the drive's
    // 0x607D:1 / :2 via SDO-download and clears `sw_limits_pending`.
    // Kept in-Axis rather than in the homing engine because the trigger
    // is a drive-side event (bit 8) and the push is a drive-side write.
    bool      sw_limits_pending         = false;
    // True once arm_post_homing_limits has configured a valid envelope.
    // queue_move enforces [neg, pos] only when this is set, so pre-homing
    // moves (where neg==pos==0) aren't spuriously clamped to the origin.
    bool      sw_limits_active          = false;
    int32_t   sw_limit_neg_counts       = 0;
    int32_t   sw_limit_pos_counts       = 0;

    // Where G28 goes, `home=` in the topology.
    bool      has_reference             = false;
    int32_t   reference_counts          = 0;

    // Task 9.6 — when a cross-channel sync_move scaled `vmax_cps` down so
    // this axis pins its pace to the slowest participant, `restore_vmax_cps`
    // carries the pre-scale value. cycle_axis restores it once the move
    // lands in Holding. Zero means "not currently scaled".
    int32_t   restore_vmax_cps          = 0;

    // Task 9.9 — simulated leader spin rate (counts per second). Non-zero
    // values cause `cycle_axis` to advance `actual_position_feedback` by
    // the per-cycle increment. Ignored when a drive is hooked.
    int32_t   spin_velocity_cps         = 0;

    // Operator jog. `jog_limited` marks a velocity move that must halt at the
    // soft limits (a spindle in CSV must not). `jog_deadline_us` is the
    // hold-to-run deadman: the motion thread stops the axis once that time
    // passes, so a jog dies with the UI that started it. 0 = no deadman.
    bool      jog_limited               = false;
    std::atomic<uint64_t> jog_deadline_us{0};
    // Velocity mode: the speed set_axis_velocity asked for. target_velocity
    // ramps toward it.
    int32_t   velocity_goal             = 0;
    // A spindle, or a rotary axis while it turns like one, counts 60 units per turn,
    // so that its speed is in rpm. The part of a unit is in `fine_part`.
    struct Turn {
        int32_t  max_rpm   = 0;        // 0: a spindle all the time, or no spindle
        int32_t  accel_rpm = 0;        // per second
        uint16_t steps     = 0;        // positions it can be locked at, 0 = none
        uint32_t unit      = 0;        // units_per_rev while it is positioned
        std::atomic<bool> wanted{false};
        std::atomic<bool> on{false};   // turning; false: positioned in degrees
        // Signed fractions for rotary CSV ramps below one rpm per tick.
        int32_t  micro_rpm = 0;
        int32_t  phase_remainder = 0;
        int32_t  old_vmax  = 0;
        int32_t  old_accel = 0;
        // Turning to an angle, in millionths of a unit.
        bool     aligning  = false;
        std::atomic<bool> aligned{false};
        int64_t  goal      = 0;
        double   speed     = 0.0;
        // A lock grips the shaft, or may: no commands. `take`: the command follows the
        // shaft once, to where the lock put it.
        std::atomic<bool> held{false};
        std::atomic<bool> take{false};
        bool changing() const noexcept { return wanted.load(std::memory_order_acquire) != on.load(std::memory_order_acquire); }
    } turn;
    bool counts_turns() const noexcept { return turn.on.load(std::memory_order_acquire) || (turn.max_rpm == 0 && turn.steps != 0); }
    void step_align(uint32_t dt_us) noexcept;
    // Smoothness of the setpoint actually produced: largest change between
    // two consecutive per-cycle moves, in counts, since last set to 0. A
    // ramp stays within rounding (2); `v` stopped dead shows v * 250 us.
    int32_t   last_step                 = 0;
    std::atomic<int32_t> peak_step_change{0};

    // Cycles left in which a drive still reporting Fault does not re-latch
    // `fault_latched`: the reset pulse needs a bus round trip to land.
    uint16_t  fault_reset_grace         = 0;

    // Fault propagation from the backing CiA-402 drive. Set when the drive
    // reports Fault / FaultReactionActive; cleared by Kernel::fault_reset
    // (which pulses CW_FAULT_RESET on the controlword PDO).
    bool      fault_latched             = false;

    // Task 1.5 — snapshot of 0x603F at the moment fault_latched flipped true.
    // Decoded via cia402::error_text() in dump_positions. Retained across
    // fault_reset so the operator can still see what happened after clearing.
    uint16_t  last_error_code           = 0;

    // (Drive pointer was hoisted to the hot cache-line at the top of this
    // struct — see the AxisHot block. Null == axis has no backing slave;
    // traj is still computed but not written anywhere, graceful no-op for
    // axes 2..31 on a one-slave bus.)

    // Task 7.4/7.5 — optional load-side feedback (EL5042 BiSS-C or similar
    // absolute encoder on the axis itself, not the motor shaft). When
    // present, a bounded-slew PI loop trims the CSP target to close on
    // load-side truth — catches backlash, ballscrew wind-up, thermal
    // growth, coupling slip.
    struct LoadFeedback {
        bool     configured        = false;   // has the pipeline been set up?
        bool     valid             = false;   // last sample trusted this cycle
        int64_t  raw_position      = 0;       // 64-bit from TxPDO (bits, not units)
        int64_t  scale_num         = 1;       // load_counts_per_unit numerator
        int64_t  scale_den         = 1;       // load_counts_per_unit denominator
        int32_t  sign              = 1;       // ±1, flips if encoder mounted reversed
        int64_t  offset_counts     = 0;       // captured at calibration
        // Outer-PI gains (integer, scaled ×1000 so 1 = 0.001 gain). Keep
        // modest — the inner ClearPath loop is the fast controller.
        int16_t  kp_ppm            = 500;     // 0.5 trim-count per load-count of error
        int16_t  ki_ppm            = 10;      // integral term
        int32_t  trim_cap_counts   = um(2'000);     // hard limit on trim magnitude
        int32_t  trim_slew_cps     = um(50'000);    // max rate of change of trim
        // Integrator + last trim for slew limit.
        int64_t  integral          = 0;
        int32_t  last_trim         = 0;
        // Watchdog (task 7.6) — `samples_received` is incremented by the
        // publisher (EL5042 PDO unpack or CLI axis_load_sample). Once per
        // motion cycle `cycle_axis` snapshots it into `samples_last_seen`
        // and if the value didn't change, bumps `stale_cycles`. A
        // `max_stale_cycles`-cycle streak invalidates the channel and
        // drives the trim back to zero. Resets on the first fresh sample.
        uint16_t samples_received    = 0;
        uint16_t samples_last_seen   = 0;
        uint8_t  stale_cycles        = 0;
        uint8_t  max_stale_cycles    = 2;

        // Task 7.8 — publisher can set `error_latched` directly (e.g. from
        // the EL5042 status bitfield) to force the outer loop into the
        // stale-decay path and propagate fault up to Axis::fault_latched.
        bool     error_latched       = false;
    } load;

    // Scaled load position in kernel axis counts (after sign/scale/offset).
    // Populated from `load.raw_position` each cycle when `load.configured`.
    int32_t   load_position_counts      = 0;
    int32_t   load_following_error      = 0;   // load_pos - commanded
    int32_t   outer_trim                = 0;   // last PI output, clipped
    // What the tables of the machine's own errors add to the drive's target: screw pitch
    // and squareness. Everything on this side of the drive, the feedback too, is without
    // it. Motion thread only.
    int32_t   comp                      = 0;

    // Power skiving support: B-axis (tool spindle) for index tooth positions.
    // When configured, the axis operates in dual-mode: CSP for normal motion,
    // plus indexed tooth positions derived from main spindle position.
    struct SpindleIndexer {
        bool     configured              = false;
        bool     active                 = false;
        uint16_t teeth_per_revolution   = 0;    // e.g. 20 for 20-TPI cutter
        uint32_t counts_per_rev          = 0;    // encoder resolution for this axis
        int32_t  index_offset_counts     = 0;    // tooth 0 position offset
        int32_t  current_tooth          = 0;    // which tooth is currently at cut
        int32_t  last_spindle_pos       = 0;    // for detecting wraparound

        // Configure the indexer with encoder resolution.
        void configure(uint16_t teeth, uint32_t cpr, int32_t offset) noexcept {
            teeth_per_revolution = teeth;
            counts_per_rev = cpr;
            index_offset_counts = offset;
            configured = true;
            active = true;
        }

        // Compute indexed position: given spindle position, compute where
        // the tool should be to cut at the current tooth.
        int32_t compute_indexed_position(int32_t spindle_pos,
                                          int32_t follower_base) const noexcept {
            if (!configured || teeth_per_revolution == 0 || counts_per_rev == 0) {
                return follower_base;
            }
            const int32_t counts_per_tooth = static_cast<int32_t>(counts_per_rev / teeth_per_revolution);
            if (counts_per_tooth == 0) return follower_base;
            // C truncates toward zero, so a negative spindle position yields a
            // negative tooth index and the follower jumps the wrong way. Take a
            // floored, non-negative modulo so the index is always in
            // [0, teeth_per_revolution).
            const int32_t teeth = static_cast<int32_t>(teeth_per_revolution);
            int32_t tooth = (spindle_pos / counts_per_tooth) % teeth;
            if (tooth < 0) tooth += teeth;
            const int32_t tooth_pos = tooth * counts_per_tooth + index_offset_counts;
            return follower_base + tooth_pos;
        }
    } spindle_indexer;

    // An absolute angle encoder on the axis itself, read through an EL5042. The drive
    // does not close its loop on it; it measures how well a SyncLink holds.
    struct Ring {
        const ethercat::EncoderInput* input = nullptr;
        uint8_t  bits     = 0;
        bool     reversed = false;
        bool     seen     = false;
        uint8_t  stale    = 0;         // cycles without a new reading
        uint32_t frame    = 0;         // the one that brought `last`
        int64_t  last     = 0;
        int64_t  counts   = 0;         // carried on over the turns
        static constexpr uint8_t kStale = 4;
        void attach(const ethercat::EncoderInput* in, uint8_t n, bool backwards) noexcept {
            *this = Ring{};
            input = in; bits = n; reversed = backwards;
        }
        bool fitted() const noexcept { return input != nullptr; }
        bool good() const noexcept { return seen && stale < kStale; }
        void read() noexcept {
            if (!input) return;
            int64_t raw = 0;
            const uint32_t now = input->position.get(raw);
            if (now == 0 || now == frame) { if (stale < 0xFF) ++stale; return; }
            frame = now;
            stale = 0;
            const int64_t turn = 1ll << bits;
            raw &= turn - 1;
            int64_t moved = seen ? raw - last : 0;
            if (moved > turn / 2) moved -= turn;
            if (moved < -turn / 2) moved += turn;
            counts += reversed ? -moved : moved;
            last = raw;
            seen = true;
        }
        // Millionths of a sixtieth of a turn since `from`.
        int64_t since(int64_t from) const noexcept {
            const int64_t d = counts - from, turn = 1ll << bits;
            return d / turn * 60'000'000 + d % turn * 60'000'000 / turn;
        }
    } ring;
    // Its command is made by a SyncLink, not by moves.
    bool slaved = false;

    // Hall sensor state decoded from digital_inputs (0x60FD bits 0-2).
    // Standard 3-phase hall pattern: 001(1), 011(3), 010(2), 110(6), 100(4), 101(5)
    struct HallDecoder {
        static constexpr uint32_t HALL_MASK = 0x07;
        uint8_t raw_state = 0;
        uint8_t electrical_angle = 0;
        bool valid = false;

        uint8_t decode(uint32_t digital_inputs) noexcept {
            raw_state = static_cast<uint8_t>(digital_inputs & HALL_MASK);
            if (raw_state == 0 || raw_state == 7) {
                valid = false;
                return 0;
            }
            valid = true;
            electrical_angle = (raw_state - 1) * 60;
            return electrical_angle;
        }
    } hall;

    // Advance the brake state machine by the current time; returns true iff
    // the axis is currently commanded live (brake released, servo on).
    bool tick_brake(uint64_t now_us) noexcept;
    // An axis with a drive: the drive works the brake, opening it when it is
    // switched on and closing it (holding for 0x2170) when it is switched off.
    void brake_follows_power(bool on, uint64_t now_us) noexcept;

    // Request a stop action. Picks the StopKind from the matrix and primes
    // the brake FSA. Does not touch control_word directly.
    void request_stop(StopAction action, uint64_t now_us) noexcept;

    // Signal ConnectionLost. In CSP this abrupt-stops regardless of the
    // abort_connection setting; other modes follow the stop matrix.
    void on_connection_lost(uint64_t now_us) noexcept;

    // Wire the axis to its backing CiA-402 drive. Called once from kernel_main
    // for each configured slave. Nullptr is valid (axis sits idle). The
    // vmax/accel overrides come from the device DB (OD 0x6081/0x6083) when
    // available; pass 0 to keep the compiled-in defaults.
    void hook_drive(cia402::Drive* d, uint16_t station,
                    int32_t vmax_override  = 0,
                    int32_t accel_override = 0) noexcept {
        if (drive != d) {
            if (drive) drive->request_power(false);
            enabled     = false;
            kept_off    = false;
            brake_phase = BrakePhase::Engaged;
        }
        drive = d;
        station_addr = station;
        if (vmax_override  > 0) {
            vmax_cps         = vmax_override;
            natural_vmax_cps = vmax_override;
        }
        if (accel_override > 0) accel_cps2 = accel_override;
    }

    // Apply runtime drive limit overrides (e.g. from SDO 0x6081 profile
    // velocity / 0x6083 profile acceleration). 0 means "leave unchanged" so
    // a partial read of one object can still apply. Caller is responsible
    // for upper-bound sanity (negative values are rejected).
    void apply_drive_limits(int32_t vmax_override,
                            int32_t accel_override) noexcept {
        if (vmax_override  > 0) {
            vmax_cps         = vmax_override;
            natural_vmax_cps = vmax_override;
        }
        if (accel_override > 0) accel_cps2 = accel_override;
    }

    // Advance the trapezoidal generator by `dt_us` microseconds and update
    // `commanded_position` + `traj_state`. Emits one new setpoint per call.
    void step_trajectory(uint32_t dt_us, double smooth_dt_us) noexcept;
    void step_smooth(double dt_us) noexcept;

    // CSV (Cyclic Synchronous Velocity) step for spindle and jog. Ramps
    // `target_velocity` toward `velocity_goal` at accel_cps2, or toward zero
    // while the channel is on hold.
    void step_csv_trajectory(uint32_t dt_us, bool hold) noexcept;
    // Leave velocity mode once a commanded zero has been reached.
    void end_velocity_mode_at_rest() noexcept;
    // At rest in CSP with the target at the commanded position. Caller holds
    // chain_lock.
    void settle_locked() noexcept;
    // Speed the position stepper may take off in its next step of `dt_us`;
    // 0 while it is not braking for its target.
    int32_t braking_step(uint32_t dt_us) const noexcept;

    // Drop every queued move. Caller holds chain_lock.
    void flush_chain_locked() noexcept;

    // Controlled stop, whatever mode the axis was in. begin_stop() forgets
    // everything queued; `velocity` is how fast the axis really moves now,
    // which is less than target_velocity while its channel is on hold.
    // step_stop() then ramps to zero and returns true once the axis is at
    // rest, in CSP, with its target equal to its commanded position.
    void begin_stop(int32_t velocity) noexcept;
    bool step_stop(uint32_t dt_us) noexcept;

    // Compute spindle gear position from leader spindle position.
    int32_t compute_spindle_gear_position(int32_t leader_actual_pos,
                                           int32_t leader_counts_per_rev,
                                           int32_t follower_base,
                                           int32_t k_num,
                                           int32_t k_den) const noexcept;
};

// -----------------------------------------------------------------------------
// Motion kernel
// -----------------------------------------------------------------------------

struct MotionStats {
    std::atomic<uint64_t> cycles{0};
    std::atomic<uint64_t> deadline_miss{0};
    std::atomic<uint64_t> faults{0};
    std::atomic<uint64_t> homings_started{0};
    std::atomic<uint64_t> homings_done{0};
    std::atomic<uint64_t> connection_losses{0};
    // Count of move targets clamped to a soft travel limit. A non-zero value
    // means a program/MDI/jog commanded past the configured envelope.
    std::atomic<uint64_t> soft_limit_clamps{0};
};

// -----------------------------------------------------------------------------
// Channel — an independent motion "machine" (Phase 9.1).
// -----------------------------------------------------------------------------
//
// A channel owns a list of axis indices into the global Kernel::axes_[] pool,
// plus its own coarse FSA state, per-channel overrides, and eventually a
// look-ahead queue + interpreter iterator. Axis ownership is exclusive: an
// axis belongs to exactly one channel (see motion/CHANNELS.md "Kernel-level
// correctness invariants").
//
// For Phase 9.1 there is exactly one channel and it owns every axis, so the
// runtime is behaviourally equivalent to the pre-channel flat kernel. 9.3
// adds a second channel; 9.4/9.5 add the sync-primitive state that lives
// next to channels_[] on the Kernel.

constexpr size_t MAX_CHANNELS = 2;          // mill + lathe on a mill-turn
constexpr size_t MAX_BARRIERS = 4;          // how many barriers can be in flight
constexpr size_t MAX_GEARS    = 4;          // how many gear-links can run concurrently
constexpr size_t MAX_GANTRYS  = 2;          // how many gantry pairs can run concurrently
constexpr int32_t MAX_SQUARE_URAD = 2000;   // 0.11 degrees: more is no error but a fault
constexpr size_t MAX_CAL_POINTS = 32;       // max calibration points per axis
constexpr size_t MAX_ROTARY_CAL = 4;        // max rotary axes with calibration
constexpr size_t MAX_SPHERE_PTS = 64;       // max sphere measurement points

// Volumetric error compensation — 21-error model for 3-axis machine
// Based on ISO 230-1 / ASME B5.54 machine tool calibration standard
struct VolumetricErrors {
    // Position errors (Xa, Ya, Za) — positioning accuracy
    int32_t pos_x_urad = 0;  // X axis position error (µrad)
    int32_t pos_y_urad = 0;
    int32_t pos_z_urad = 0;

    // Straightness errors (Xy, Xz, Yx, Yz, Zx, Zy) — linear deviation
    int32_t str_x_y_urad = 0;  // X axis straightness in Y direction
    int32_t str_x_z_urad = 0;  // X axis straightness in Z direction
    int32_t str_y_x_urad = 0;
    int32_t str_y_z_urad = 0;
    int32_t str_z_x_urad = 0;
    int32_t str_z_y_urad = 0;

    // Angular errors (pitch, yaw, roll) of each axis
    int32_t pitch_x_urad = 0;  // rotation around Y axis
    int32_t yaw_x_urad = 0;    // rotation around Z axis
    int32_t roll_x_urad = 0;   // rotation around X axis
    int32_t pitch_y_urad = 0;
    int32_t yaw_y_urad = 0;
    int32_t roll_y_urad = 0;
    int32_t pitch_z_urad = 0;
    int32_t yaw_z_urad = 0;
    int32_t roll_z_urad = 0;

    // Squareness errors (perpendicularity)
    int32_t sq_xy_urad = 0;  // X vs Y (Y is tilted relative to X)
    int32_t sq_xz_urad = 0;
    int32_t sq_yz_urad = 0;
};

struct SphereMeasPoint {
    int32_t cmd_x = 0, cmd_y = 0, cmd_z = 0;  // commanded position
    int32_t act_x = 0, act_y = 0, act_z = 0;  // measured position (from probe)
    bool    valid = false;
};

// Sphere-based calibration — measure at multiple positions, compute errors
struct SphereCalibration {
    float                   sphere_diam_mm = 20.0f;   // Renishaw sphere diameter
    int32_t                 probe_radius_um = 0;     // probe radius in micrometers
    int32_t                 probe_hits = 3;          // number of hits per point to average
    int32_t                 rapid_speed_mm_min = 1000;  // rapid move speed
    int32_t                 probe_speed_mm_min = 200;    // probing speed
    std::array<SphereMeasPoint, MAX_SPHERE_PTS> points{};
    size_t                  point_count = 0;
    VolumetricErrors        errors{};                 // computed volumetric errors
    bool                    errors_computed = false;
};

// Pitch error compensation (PEC) — linear axis ball screw mapping.
// Stores measured position error at known points; compensation is applied
// by interpolating between adjacent points at runtime.
struct CalPoint {
    int32_t position_counts = 0;  // commanded position
    int32_t error_counts    = 0;  // measured error (actual - commanded)
};

struct LinearCalibration {
    bool     enabled = false;
    uint8_t  axis    = 0xFF;
    uint16_t point_count = 0;
    std::array<CalPoint, MAX_CAL_POINTS> points{};
};

// Rotary axis calibration — index offset and gear ratio errors.
struct RotaryCalibration {
    bool     enabled = false;
    uint8_t  axis    = 0xFF;
    int32_t  index_offset_counts = 0;  // offset from index pulse to zero position
    int32_t  gear_error_counts    = 0;  // accumulated gear error over full revolution
    uint32_t counts_per_revolution = 360 * COUNTS_PER_UNIT;
};

// Machine geometry — squareness errors between axis pairs.
// Stores angular error (in microradians) between axis pairs: XY, XZ, YZ.
// XY = +100: the angle between X+ and Y+ is 90 degrees and 100 µrad, so Y has to move
// 0.1 mm per metre of X with it. X and Y are put right this way, Z is what they are square to.
struct MachineGeometry {
    bool    enabled = false;
    int32_t xy_error_urad = 0;   // X vs Y perpendicularity error (µrad)
    int32_t xz_error_urad = 0;   // X vs Z perpendicularity error (µrad)
    int32_t yz_error_urad = 0;   // Y vs Z perpendicularity error (µrad)
};

// Gantry coupling — synchronizes two axes (e.g., Y1/Y2 on a gantry table).
// The secondary axis follows the primary with an adjustable offset for
// mechanical alignment correction (counts).
//
// Both sides are commanded to the same place in the same cycle, and their
// encoders are compared: `skew` is how far the secondary is from where the
// primary says it should be. A skew the coupling did not ask for, or a drive
// that drops out on one side, stops the whole machine at once: while one side
// ramps down, the other would rack the bridge.
//
// `settle` is a skew found while the drives were off. RESET holds each side
// where it is. Up to `max_skew` it is taken out as the axis moves; more than
// that keeps the axis faulted until the operator calls square_gantry().
// The table of a gear skiving machine, locked to the spindle by the numbers of teeth
// (M86). Every cycle its angle is worked out anew from the angle of the spindle since
// tooth zero, in whole numbers, so no error adds up. For a helical gear the way along
// its axis turns it too. Angles here are millionths of a unit, 60 units a turn.
struct SyncLink {
    bool require_rings = false;
    int torque_trip[2]{};
    static constexpr int64_t kTurn = 60'000'000;
    std::atomic<bool> on{false};
    uint8_t  cutter = 0, work = 0;             // axes: the spindle, the table
    uint8_t  slide[2]{};                       // axes that move along the gear
    int32_t  num = 0, den = 1;                 // turns of the table per turn of the spindle
    double   per_count[2]{};                   // of the table per count of a slide
    int32_t  slide_zero[2]{};
    std::atomic<int32_t> limit{0};             // sync error that stops the machine
    std::atomic<bool> watch{false};            // cutting: keep the peak
    // state
    int64_t  turned = 0;                       // the spindle, since its tooth zero
    int64_t  phase = 0;                        // the table there, helix not counted
    int64_t  last_out = 0;
    int32_t  last_units = 0, last_part = 0;    // command of the spindle, last cycle
    int64_t  cutter_from = 0, work_from = 0;   // what the encoders showed at the start,
    int64_t  cutter_at = 0, work_at = 0;       // and where the axes were
    double   trim = 0.0;                       // takes out what the encoders show
    uint8_t  bad = 0;                          // cycles beyond the limit
    uint8_t  apart = 0;                        // cycles without two readings of one frame
    int32_t  old_vmax = 0, old_accel = 0;      // of the spindle
    std::atomic<int32_t> error{0}, peak{0};
    std::atomic<const char*> lost{nullptr};    // why it ended by itself
};

struct GantryLink {
    bool     in_use             = false;
    uint8_t  primary_axis       = 0;   // leader axis (Y1)
    uint8_t  secondary_axis     = 0;   // follower axis (Y2)
    int32_t  ratio_num          = 1;   // gear ratio numerator (default 1:1)
    int32_t  ratio_den          = 1;   // gear ratio denominator
    int32_t  offset_counts      = 0;   // static offset correction (counts)
    int32_t  offset_adjust      = 0;   // online adjustment (counts, ±1µm increments)
    int32_t  primary_base       = 0;   // snapshot at engage
    int32_t  secondary_base     = 0;   // snapshot at engage
    int32_t  max_correction     = um(100'000); // max correction range
    int32_t  max_skew           = um(500);  // 0.5 mm
    int32_t  skew               = 0;   // measured, secondary minus where it belongs
    int32_t  settle             = 0;   // the part of it the sides are being held at
    int32_t  settle_part        = 0;   // sub-count remainder of taking it out
    int32_t  last_command       = 0;   // primary's, last cycle
    uint8_t  skew_cycles        = 0;
    std::atomic<int32_t> adjust_request{0}; // from the CLI, until the cycle takes it
    bool     squaring           = false;
    bool     refused            = false; // told the operator that it is out of square
};

enum class ChannelState : uint8_t {
    Idle = 0,
    Running,
    FeedHold,
    WaitingBarrier,     // Phase 9.4 — placeholder for now
    Gearing,            // Phase 9.5 — placeholder for now
    Fault,
};

struct ChannelOverrides {
    // Scaled ×1000: 1000 = 100%, 500 = 50%. Integer so the math is exact
    // at 250 µs tick rate. Applied by the interpreter / look-ahead when it
    // lands; today nobody reads these, but they're part of the channel's
    // identity so they live here from the start.
    uint16_t feed_permille    = 1000;
    uint16_t rapid_permille   = 1000;
    uint16_t spindle_permille = 1000;
    // Junction deviation in axis counts (the "chord error budget" at a
    // direction change). Operators trade smoothness vs. accuracy via the
    // HMI slider — um(10) for accurate finishing,
    // um(1'000) for fast roughing. Currently informational; once
    // tier 1c lands a per-channel block queue, the planner consumes it
    // to compute corner velocities per the standard
    // v_corner = sqrt(a_max * deviation / (1 - cos(theta/2))) formula.
    int32_t  junction_deviation_counts = um(100);
};

struct Channel {
    // Human-readable tag used by CLI dumps and TSV config. Kept short.
    char         name[8]         = {'c','h','0',0,0,0,0,0};

    // Indices into Kernel::axes_[]. Channel owns each listed index
    // exclusively. axis_count is the live prefix length of axis_indices.
    uint8_t      axis_indices[MAX_AXES] = {};
    uint8_t      axis_count    = 0;

    ChannelState state         = ChannelState::Idle;
    ChannelOverrides overrides = {};

    // Placeholder for the look-ahead queue + interpreter iterator added in
    // 9.3. The flat Kernel currently commands axes directly via move_to(),
    // so there is nothing to buffer yet.

    // Task 9.4 — when state==WaitingBarrier, `barrier_token` is the
    // rendezvous token this channel is stalled on. The arbiter uses it to
    // correlate with the Barrier record in Kernel::barriers_.
    uint16_t     barrier_token = 0;
    // Greatest block id retired on any axis owned by this channel.
    // Bumped at chain pop and at chain-empty Holding so the M62/M63
    // sync drain can wait until "predecessor block done" without per-
    // axis polling.
    uint16_t     completed_block_id = 0;

    // Feedhold runs the channel's position moves on a slowed clock: every
    // axis is stepped with path_scale / kPathScaleOne of the real period, so
    // the tool slows down, stops and picks up again on the path it would have
    // taken anyway. Owned by the motion thread.
    static constexpr uint32_t kPathScaleOne = 1u << 20;
    uint32_t     path_scale = kPathScaleOne;
    uint32_t     path_frac  = 0;       // part of a microsecond carried over
    bool         holding    = false;   // on hold, also if a fault came after
    // HOLD pressed while a barrier or a gear link owns the channel: it takes
    // effect as soon as they let go.
    bool         hold_pending = false;
};

// What the feed and rapid override knobs do to a move.
enum class MoveRate : uint8_t { Fixed, Feed, Rapid };

// How a program wants a move made. `seconds` is what it takes at 100 % of the
// programmed feed; 0 = as fast as the axes allow.
struct MoveInfo {
    double   seconds = 0.0;
    MoveRate rate    = MoveRate::Fixed;
    uint8_t  contour = 5;              // 1 = fast corners .. 10 = accurate ones
    uint32_t line    = 0;              // program line, for the display
    // G95: `seconds` are then turns of this axis, a spindle, and the move goes as
    // fast as that turns. 0xFF = by the clock.
    uint8_t  rev_axis = 0xFF;
};

// One straight, coordinated move. The whole move has a single speed along its
// line, so every axis is on that line in every cycle.
struct PathBlock {
    uint64_t mask      = 0;            // axes that belong to the move
    uint8_t  channels  = 0;            // bit c: channel c owns one of them
    uint8_t  contour   = 5;
    MoveRate rate      = MoveRate::Fixed;
    uint16_t id        = 0;
    bool     from_rest = false;        // an axis was still busy when queued
    uint32_t line      = 0;
    int32_t  start[MAX_AXES]  = {};
    int32_t  target[MAX_AXES] = {};
    double   length    = 0.0;          // counts along the line
    double   feed      = 0.0;          // programmed speed, 0 = as fast as allowed
    double   per_rev   = 0.0;          // G95: counts per turn of `rev_axis`
    uint8_t  rev_axis  = 0xFF;
    double   vmax      = 0.0;          // speed no axis limit objects to
    double   accel     = 0.0;
    double   ramp_rate = 0.0;          // 1/s: how fast acceleration builds up
};

// The speed plan of one block, in squared speeds: no roots to take, and small
// enough to go through a full queue. `hard` keeps every axis within its limits
// at any override and is always obeyed. `soft` adds the programmed feeds at the
// override of the moment; after the knob was turned down the path can be faster
// than that, and slows down as quickly as the axes allow.
struct PathPlan {
    double energy = 0.0;               // 2 * accel * length
    double corner = 0.0;               // what the corner before the block allows
    double hard   = 0.0;               // planned at that corner
    double soft   = 0.0;
};

// Look-ahead queue of coordinated moves. One per channel; a move that spans
// channels sits in the queue of the lowest one. Guarded by Kernel::path_lock_.
struct PathQueue {
    static constexpr size_t DEPTH = 1024;   // active + waiting, a power of two
    PathBlock blocks[DEPTH]{};
    PathPlan  plans[DEPTH]{};
    uint16_t  head    = 0;
    uint16_t  count   = 0;
    uint16_t  replan  = 0;             // blocks 1..replan still have the old override
    uint16_t  of_channel[MAX_CHANNELS] = {};   // blocks each channel takes part in
    uint16_t  feed_permille  = 1000;   // the overrides `soft` was planned with
    uint16_t  rapid_permille = 1000;
    int32_t   rpm     = 0;             // of the active block's `rev_axis`
    bool      started = false;         // the active block has its axes
    uint64_t  owned   = 0;             // axes of every block still to finish
    int32_t   end[MAX_AXES] = {};      // where the owned axes will end up
    double    s    = 0.0;              // travelled in the active block
    double    v    = 0.0;              // speed along the line, counts/s
    double    ramp = 0.0;              // share of `accel` in use, 0..1

    PathBlock& at(size_t k) noexcept { return blocks[(head + k) % DEPTH]; }
    PathPlan&  plan(size_t k) noexcept { return plans[(head + k) % DEPTH]; }
    // Speed the program asks for in a block, with the overrides applied.
    double wanted(const PathBlock& b) const noexcept;
};

// Task 9.4 — cross-channel rendezvous (G10.1-style).
//
// Channels emit a `barrier_token` via `Kernel::arrive_at_barrier`. The
// arbiter holds each arriving channel (state = WaitingBarrier) at its
// commanded position until every participant's `|commanded - actual| <
// tolerance_counts` for `stable_cycles_required` consecutive cycles; then
// the arbiter atomically flips all participants back to Running in the
// same cycle (motion/CHANNELS.md invariant: partial release breaks
// threading). If a participant never converges, the arbiter raises
// `ChannelState::Fault` with a SyncTimeout on expiry.
//
// Tokens are 16-bit integer IDs at runtime (per the user's durable memory
// note). A future interpreter layer maps human-readable names onto these
// IDs at parse time; the kernel itself never sees a string.
struct Barrier {
    bool     in_use                   = false;   // slot occupancy
    uint16_t token                    = 0;
    uint8_t  participants_mask        = 0;       // bit i set => ch i is a participant
    uint8_t  arrivals_mask            = 0;       // bit i set => ch i has arrived
    uint8_t  released                 = 0;       // post-release: bit i => ch i already released (informational)
    int32_t  tolerance_counts         = um(10);  // per-axis |cmd-actual| bound
    uint16_t stable_cycles_required   = 3;       // ride out encoder noise + 1-cycle dead time
    uint16_t max_wait_cycles          = 20000;   // ~5 s at 250 µs
    uint64_t created_cycle            = 0;       // Kernel::stats_.cycles at creation

    // Per-participant state: consecutive cycles the channel has been
    // "within tolerance on every owned axis".
    uint16_t stable_cycles[MAX_CHANNELS] = {};
};

// Task 9.5 — electronic gearing / phase-lock.
//
// A GearLink makes `follower_axis` track `leader_axis` at ratio k=num/den:
//   follower.commanded[t] = follower_base + (k_num * (leader.actual[t] - leader_base)) / k_den
//
// Leader sample and follower command go out in the SAME cycle (motion/
// CHANNELS.md: threading gets ruined by one cycle of latency). Leader and
// follower may live in different channels — typical use is C1 spindle on
// the mill channel driving Z2 on the lathe channel for cross-threading.
//
// Engagement ramps the effective ratio linearly over `ramp_cycles_total`
// so the follower doesn't yank: k_eff = k * (ramp_done / ramp_total).
// Disengage mirrors this back down to zero. While gear is active, the
// follower's channel enters `ChannelState::Gearing` which freezes
// trajectory output (cycle_axis freeze path). The interpreter is
// forbidden from commanding the follower while geared — we treat that as
// a parse-time error in future work; no runtime fault today.
//
// Rational k (num/den int32) keeps the arithmetic integer. For a 1:1
// cross-threading link, k=1/1. For a 5 TPI → ballscrew lead, k could be
// follower_counts_per_rev / leader_counts_per_rev with both > 0.
struct GearLink {
    bool     in_use             = false;
    uint8_t  leader_axis        = 0;   // global axis index
    uint8_t  follower_axis      = 0;   // global axis index
    uint8_t  follower_channel   = 0;   // channel that gets frozen
    int32_t  k_num              = 1;
    int32_t  k_den              = 1;   // must be non-zero
    int32_t  leader_base        = 0;   // snapshot of leader.actual at engage
    int32_t  follower_base      = 0;   // snapshot of follower.commanded at engage
    uint16_t ramp_total         = 0;   // full ramp length in cycles; 0 = step
    uint16_t ramp_done          = 0;   // cycles elapsed since engage (capped at ramp_total)
    bool     disengaging        = false; // when true, ramp counts k down to 0
};

class Kernel {
public:
    // Servo period — must equal the EtherCAT master cycle so every LRW frame
    // carries a freshly computed setpoint. Lifted 200→250 µs in P0-b to meet
    // the ClearPath-EC minimum; stays coupled to ethercat::Master period and
    // devices/clearpath_ec.tsv 0x60C2.
    static constexpr uint32_t DEFAULT_PERIOD_US = 250;

    Kernel() noexcept;

    Axis&       axis(size_t i) noexcept       { return axes_[i]; }
    const Axis& axis(size_t i) const noexcept { return axes_[i]; }

    // Channel accessors. Phase 9.1 ships with channel_count() == 1 and
    // channel(0) owning every axis in axes_[]; 9.3 grows this.
    size_t         channel_count() const noexcept { return channel_count_; }
    Channel&       channel(size_t c) noexcept       { return channels_[c]; }
    const Channel& channel(size_t c) const noexcept { return channels_[c]; }

    const MotionStats& stats() const noexcept { return stats_; }
    const DriveStateMachine& fsa() const noexcept { return fsa_; }

    // Command helpers - higher-level than poking control_word.
    void request_mode(size_t axis_idx, Mode mode) noexcept;
    bool start_homing(size_t axis_idx, const HomingPlan& plan,
                      uint32_t epoch = 0) noexcept;
    void request_stop(size_t axis_idx, StopAction action) noexcept;
    void on_connection_lost(size_t axis_idx) noexcept;

    // ---- Stopping ----------------------------------------------------------
    //
    // The one place motion is stopped from. Every STOP / RESET / abort button,
    // CLI verb and safety input ends up in one of these calls. All of them
    // are lock-free, safe from any thread, and act on the next motion cycle:
    // queued moves are dropped, the axis ramps to rest at accel_cps2 (even in
    // a frozen channel) and nothing that was queued ever runs again.
    //
    // While an axis is stopping, new commands for it are refused (the command
    // helpers return false) instead of queueing behind the stop.
    //
    //   stop_axis    one axis (jog released, spindle stop)
    //   stop_all     every axis; also cancels barriers and gear links and
    //                releases FeedHold, since nothing is left to hold
    //   trip_estop   stop_all + latch: every motion command is refused until
    //                reset_motion()
    //   reset_motion stop_all, then clear master / axis / channel faults and
    //                the E-stop latch and re-arm quick-stopped drives. Never
    //                resumes motion. Switches on every axis drive that was not
    //                switched off by disable_axis(). Returns false, and leaves
    //                the latch and
    //                faults alone, while the E-stop input is still asserted.
    void stop_axis(size_t axis_idx) noexcept;
    void stop_all() noexcept;
    void trip_estop() noexcept;
    [[nodiscard]] bool reset_motion() noexcept;
    [[nodiscard]] bool estop_latched() const noexcept {
        return estop_latched_.load(std::memory_order_acquire);
    }
    // Any stop requested or still ramping / this axis only.
    // The triggers of the tool setter (0) and of the probe in the spindle (1). A
    // machine reads them from an input terminal in every cycle (bind_touch);
    // touch_level() is for one that has no terminal. From arm_touch() on, the first
    // cycle with this trigger set keeps where all axes were. One is armed at a time.
    static constexpr size_t TRIGGERS = 2;
    void bind_touch(uint8_t master, uint8_t slave, uint8_t bit, size_t trigger = 0) noexcept;
    void touch_level(bool on, size_t trigger = 0) noexcept { touch_.in[trigger].level.store(on, std::memory_order_release); }
    [[nodiscard]] bool touch_active(size_t trigger = 0) const noexcept { return touch_.in[trigger].level.load(std::memory_order_acquire); }
    void arm_touch(size_t trigger = 0) noexcept;
    [[nodiscard]] bool touched() const noexcept { return touch_.hit.load(std::memory_order_acquire); }
    [[nodiscard]] int32_t touched_at(size_t i) const noexcept { return i < MAX_AXES ? touch_.at[i] : 0; }

    [[nodiscard]] bool stop_active() const noexcept { return stop_bits() != 0; }
    [[nodiscard]] bool axis_stopping(size_t axis_idx) const noexcept;
    // Bumped by stop_all / trip_estop / reset_motion. A program captures it at
    // start and passes it with every command: one computed before a stop but
    // issued after it is refused. Never 0, which means "don't check".
    [[nodiscard]] uint32_t stop_epoch() const noexcept {
        return stop_epoch_.load(std::memory_order_acquire);
    }

    // ---- HOLD, door and resume ---------------------------------------------
    //
    //   hold_all        the operator's HOLD: every channel slows to a stop on
    //                   its path. The spindle keeps turning.
    //   interlock_hold  the same, and the spindle stops too (door, ladder).
    //   request_resume  the only way back. Refused while an interlock is open;
    //                   the spindle gets its speed back before any axis moves.
    bool hold_all() noexcept;
    void interlock_hold() noexcept;
    // Refused as well if the spindle was turning when the hold began and has
    // been stopped, or has faulted, since.
    bool request_resume() noexcept;
    [[nodiscard]] bool resuming() const noexcept {
        return resume_request_.load(std::memory_order_acquire);
    }
    // The spindle was stopped by an interlock and waits for request_resume().
    [[nodiscard]] bool interlock_held() const noexcept {
        return spindle_hold_.load(std::memory_order_acquire);
    }
    // Any channel on hold.
    [[nodiscard]] bool hold_active() const noexcept;
    // False while the door is open or the ladder inhibits the cycle. Checked
    // by everything that starts a program, macro, probe cycle or spindle.
    [[nodiscard]] static bool cycle_permitted() noexcept;
    // Why not, for the operator.
    static const char* cycle_refusal() noexcept;
    // An axis runs in velocity mode that is neither a jog nor the handwheel.
    [[nodiscard]] bool spindle_commanded() const noexcept;
    bool spindle_missing() const noexcept;

    // Hold-to-run jog: constant velocity until stop_axis(), a soft limit, or
    // `hold_us` without a jog_keepalive() (0 = no deadman, CLI use).
    bool jog(size_t axis_idx, int32_t velocity_cps, uint32_t hold_us) noexcept;
    // Returns false once the jog has ended, however it ended.
    bool jog_keepalive(size_t axis_idx, uint32_t hold_us) noexcept;

    // Commands a "move to position" on axis `axis_idx`. Sets the target,
    // transitions the axis to MoveReady, and the motion kernel begins
    // executing the trajectory next cycle. False if the move was refused
    // (axis stopping, E-stop latched).
    bool move_to(size_t axis_idx, int32_t position) noexcept;
    // The same from rest to rest like a cam: speed, acceleration and jerk are all zero at both
    // ends, so what hangs on the axis does not swing when it arrives. The axis's top speed
    // and acceleration are the peaks. False too while the axis moves.
    bool move_smooth(size_t axis_idx, int32_t position) noexcept;

    // Look-ahead variant: queues a move with a specific vmax (the
    // pre-coordinated value sync_move computed for this block) and a
    // block id (for M62/M63 motion-end-sync drains). When the axis is
    // mid-flight, the queued entry rides the chain ring; when it's
    // Idle/Holding, the entry latches as the active target.
    bool queue_move(size_t axis_idx, int32_t position,
                    int32_t vmax_for_block, uint16_t block_id,
                    uint32_t epoch = 0) noexcept;

    // Chain occupancy accessors. axis_chain_room returns true when the
    // chain ring has room for at least one more queued move; the
    // interpreter consults this per-participating-axis before
    // dispatching a new block. axis_chain_count is the number of
    // queued moves not yet active (informational; HMI surfaces it as
    // queue depth). axis_active_block_id is the block currently being
    // executed (0 = none / pre-block-id-tagging path).
    [[nodiscard]] bool     axis_chain_room(size_t axis_idx) const noexcept;
    [[nodiscard]] uint8_t  axis_chain_count(size_t axis_idx) const noexcept;
    [[nodiscard]] uint16_t axis_active_block_id(size_t axis_idx) const noexcept;

    // Most recently completed block id for `channel_idx`. Tracks the
    // greatest block id that has been observed retiring on any axis owned
    // by the channel (chain pop or chain-empty Holding). 0 = no block has
    // completed yet on this channel. Used by M62/M63 sync-drain to match
    // a pending output op to "predecessor block done".
    [[nodiscard]] uint16_t channel_completed_block_id(size_t channel_idx) const noexcept;

    // Coordinated moves (sync_move). An axis belongs to a path from the moment
    // a move is queued until it has come to rest at the end of the last one;
    // move_to, jog and homing are refused for it meanwhile.
    [[nodiscard]] uint64_t path_axes() const noexcept {
        return path_axes_.load(std::memory_order_acquire);
    }
    // Can one more move of these axes be queued?
    [[nodiscard]] bool     path_room(uint64_t axis_mask) const noexcept;
    // Moves waiting behind the active one in this channel's queue.
    [[nodiscard]] uint16_t path_waiting(size_t channel_idx) const noexcept;
    // Program line of the move being made. False if the queue is empty.
    [[nodiscard]] bool     path_line(size_t channel_idx, uint32_t& line) const noexcept;
    // Is the move being made one at a programmed feed, not a rapid one?
    [[nodiscard]] bool     path_feeding(size_t channel_idx) const noexcept;
    // Still queued or being executed?
    [[nodiscard]] bool     path_block_pending(uint16_t block_id) const noexcept;

    // Per-channel junction deviation (corner-error budget) in axis counts.
    // Configures how much chord error the planner will tolerate at a
    // direction change; smaller = sharper corners but lower corner
    // velocity. Default 0.1 mm. Range bound at
    // [0, 10000] (anything larger gives nothing useful and risks
    // pathological corner-velocity values).
    [[nodiscard]] bool    set_junction_deviation(size_t channel_idx, int32_t counts) noexcept;
    [[nodiscard]] int32_t junction_deviation(size_t channel_idx) const noexcept;

    // Makes a rotary axis with `turn.max_rpm` a spindle that set_axis_velocity
    // turns in rpm, or an axis again. It happens once the axis is at rest; until
    // `turning() == on` it takes no commands. RESET makes it an axis again.
    bool set_turning(size_t axis_idx, bool on) noexcept;
    bool turning(size_t axis_idx) const noexcept;
    // Turns a spindle at rest to an angle and holds it there. False if it is still
    // turning or may not move. `oriented` once it is there, with the angle.
    bool orient(size_t axis_idx, int32_t millidegrees, uint32_t epoch = 0) noexcept;
    bool oriented(size_t axis_idx, int32_t* millidegrees = nullptr) const noexcept;
    // For a lock that grips the shaft. hold_spindle: from now on every command is
    // refused; false if the spindle is not `oriented` and at rest. keep_spindle: the
    // same whatever it does, when nobody knows where the lock is. Only free_spindle
    // ends it. take_spindle: the motor's command becomes where the shaft is.
    bool hold_spindle(size_t axis_idx) noexcept;
    void keep_spindle(size_t axis_idx) noexcept;
    void free_spindle(size_t axis_idx) noexcept;
    void take_spindle(size_t axis_idx) noexcept;
    bool spindle_held(size_t axis_idx) const noexcept;
    // How far the shaft is from where `orient` sent it, millionths of a unit.
    int64_t spindle_off(size_t axis_idx) const noexcept;
    // Where an axis stands in its own units, turning or not (then -180..180 deg).
    int32_t shown_position(size_t axis_idx) const noexcept;

    // Locks a table that is `turning` to a spindle that is `oriented`, both at rest.
    // `phase`: the table's angle, millionths of a unit, with the spindle at zero and
    // the slides at slide_zero; it has to stand where that puts it. Null, or why not.
    struct SyncRequest {
        bool require_rings = false;
        int torque_trip[2]{};
        uint8_t cutter, work, slide[2];
        int32_t num, den, limit;
        double  per_count[2];
        int32_t slide_zero[2];
        int64_t phase;
    };
    const char* lock_table(const SyncRequest& r, uint32_t epoch) noexcept;
    // Both must be at rest again.
    bool release_table() noexcept;
    const SyncLink& sync_link() const noexcept { return sync_; }
    // The largest error allowed from now on, and whether to keep the peak: outside the
    // cut, while the two change their speed, a real drive lags more.
    void watch_sync(int32_t limit, bool cutting) noexcept {
        sync_.limit.store(limit, std::memory_order_relaxed);
        sync_.watch.store(cutting, std::memory_order_relaxed);
    }
    void clear_sync_peak() noexcept { sync_.peak.store(0, std::memory_order_relaxed); }
    // Where the slides put the table, on top of the turns of the spindle.
    static int64_t slide_turn(const SyncLink& l, int32_t a, int32_t b) noexcept;

    // Set axis velocity directly (for CSV spindle mode). Velocity is in
    // counts per second - the axis ramps to it at accel_cps2 and then rotates
    // at this rate continuously. Zero ramps down and then ends velocity mode;
    // it does not touch an axis that is running a positioning move (use
    // stop_axis for that).
    bool set_axis_velocity(size_t axis_idx, int32_t velocity_cps,
                           uint32_t epoch = 0) noexcept;

    // Operator-initiated fault clear. Drops the axis's latched fault flag and
    // the drive's own latch, which resets the drive and switches it back on if
    // the axis was on. Nothing else resets a drive.
    [[nodiscard]] bool fault_reset(size_t axis_idx) noexcept;

    // Set the per-axis torque limit (CiA-402 0x6072 "Max torque"). Units are
    // permille of motor rated torque (1000 = 100 %). Issues an SDO-download
    // immediately on the master that owns this axis's slave, so the limit
    // takes effect within a few cycles. Useful for finishing-cut limits
    // (drop to ~600 permille on probe approach so a crash doesn't snap the
    // probe stylus) and for safe-mode jog (cap to ~300 permille while the
    // door is open). Returns false if the axis has no drive hooked, or if
    // permille is out of [0, 5000] (5x rated as the spec ceiling). 0
    // restores the drive's stored default — does NOT disable torque entirely.
    [[nodiscard]] bool set_torque_limit(size_t axis_idx, uint16_t permille) noexcept;

    // Store an encoder resolution read from the drive (OD 0x608F via the
    // master's probe_encoder_resolution helper). Updates `counts_per_rev`
    // and `encoder.motor_cpr` without overwriting `counts_per_unit` (which
    // encodes the axis-side counts-per-mm/deg ratio after gear/ballscrew).
    void set_encoder_resolution(size_t axis_idx, uint32_t counts_per_rev) noexcept;

    // Canonical per-axis counts-per-unit (counts/mm or counts/deg). Always
    // returns a positive value, falling back to DEFAULT_COUNTS_PER_UNIT.
    [[nodiscard]] float counts_per_unit(size_t axis_idx) const noexcept;
    void set_counts_per_unit(size_t axis_idx, float cpu) noexcept;

    // Closed-loop simulation mode for axes without a backing hardware drive
    // (`drive == nullptr`). When enabled (default true), `cycle_axis` mirrors
    // `commanded_position` into `actual_position_feedback` / `actual_pos`
    // (with optional exponential lag `sim_lag_shift` > 0) and completes
    // simulated homing so G-code programs and MDI animate the 3D machine view
    // end-to-end. Completely inert on any axis with `drive != nullptr`.
    void set_sim_mode(bool enabled) noexcept {
        sim_mode_.store(enabled, std::memory_order_relaxed);
    }
    [[nodiscard]] bool sim_mode() const noexcept {
        return sim_mode_.load(std::memory_order_relaxed);
    }
    void set_sim_lag_shift(uint8_t shift) noexcept {
        sim_lag_shift_.store(shift > 6u ? 6u : shift, std::memory_order_relaxed);
    }
    [[nodiscard]] uint8_t sim_lag_shift() const noexcept {
        return sim_lag_shift_.load(std::memory_order_relaxed);
    }

    // Configure encoder source and parameters for flexible feedback configurations.
    // source: 0=motor (default), 1=external, 2=dual-loop
    // motor_cpr: motor encoder counts/rev (from drive 0x608F)
    // external_cpr: external encoder CPR (EL5042, EL5101, etc)
    // gear_num/gear_den: gear ratio between motor and external (e.g., 1/1 for direct drive)
    // sign: ±1 to flip direction if encoder mounted reversed
    void configure_encoder(size_t axis_idx, uint8_t source,
                          uint32_t motor_cpr, uint32_t external_cpr,
                          uint32_t gear_num, uint32_t gear_den,
                          int32_t sign) noexcept;

    // Configure spindle indexer for power skiving (B-axis tooth indexing).
    // teeth_per_rev: number of cutter teeth (e.g., 20 for 20-TPI)
    // counts_per_rev: encoder counts per revolution
    // tooth_offset: position offset for tooth 0
    void configure_spindle_indexer(size_t axis_idx, uint16_t teeth_per_rev,
                                    uint32_t counts_per_rev,
                                    int32_t tooth_offset) noexcept;

    // Engage spindle gear: leader spindle drives follower B-axis at ratio.
    // leader_axis: main spindle axis (CSV mode)
    // follower_axis: B-axis to index (CSP mode)
    // k_num/k_den: gear ratio (e.g., 1/1 for 1:1, 20/1 for 20 teeth)
    // ramp_cycles: ramp-up time in cycles
    bool engage_spindle_gear(size_t leader_axis, size_t follower_axis,
                              int32_t k_num, int32_t k_den,
                              uint16_t ramp_cycles) noexcept;

    // CLI dump for the `mpos` command — one line per axis that has a drive
    // hooked or a non-idle trajectory, showing commanded / actual / following
    // error.
    void dump_positions(kernel::hal::UARTDriverOps* uart) const;

    // Thread entry compatible with kernel::Scheduler::create_thread.
    static void thread_entry(void* arg);

    // CLI diagnostic dump (single-shot; safe to call from any thread).
    void dump_status(kernel::hal::UARTDriverOps* uart) const;

    // Names for diagnostics.
    static const char* mode_name(Mode m) noexcept;
    static const char* drive_state_name(DriveState s) noexcept;
    static const char* brake_phase_name(BrakePhase p) noexcept;
    static const char* stop_kind_name(StopKind k) noexcept;
    static const char* trigger_source_name(TriggerSource t) noexcept;

    // CLI `channels` dump — one line per channel + owned axes.
    void dump_channels(kernel::hal::UARTDriverOps* uart) const;

    // Task 7.4 — load-feedback configuration. `scale_num / scale_den` converts
    // raw encoder bits into axis counts (e.g. 1 000 000 Renishaw nm per axis
    // count would be `num=1, den=1_000_000` if axis counts are already in nm;
    // pick whatever unit convention the motion kernel uses). `sign` flips
    // mount polarity. Enables the pipeline — the outer PI will run as soon
    // as the first `push_load_sample` arrives. Returns false if the axis
    // index is out of range.
    [[nodiscard]] bool configure_load_feedback(size_t axis_idx,
                                               int64_t scale_num, int64_t scale_den,
                                               int32_t sign,
                                               int32_t trim_cap_counts = um(2'000),
                                               int32_t trim_slew_cps   = um(50'000),
                                               int16_t kp_ppm          = 500,
                                               int16_t ki_ppm          = 10,
                                               uint8_t max_stale_cycles = 2) noexcept;

    // Push a load-side raw sample. Called by the EL5042 PDO unpack path
    // once per LRW cycle; also callable from CLI for bench testing. Sets
    // `load.valid=true`, bumps the watchdog counter, and clears the
    // stale-cycles streak. `error` maps to the EL5042 per-channel error
    // bit — when true the arbiter treats the sample as invalid and
    // propagates the fault (task 7.8).
    [[nodiscard]] bool push_load_sample(size_t axis_idx,
                                        int64_t raw_position,
                                        bool error = false) noexcept;

    // Task 7.7 — calibration. Snapshots the current commanded_position as
    // the axis zero and solves for the offset that makes the scaled load
    // reading land on it this cycle. Subsequent cycles will show
    // `load_following_error ≈ 0` until motion or mechanical drift
    // separates them. Returns false if load isn't configured or no sample
    // has been received yet.
    [[nodiscard]] bool calibrate_load(size_t axis_idx) noexcept;

    // Task 2.4 hook — arm the software-limit push. `cycle_axis` watches
    // for statusword bit 8 (Has Homed) and fires the SDO writes once
    // the drive confirms the axis is anchored. Overwrites any previous
    // arming. `neg`/`pos` are axis counts.
    [[nodiscard]] bool arm_post_homing_limits(size_t axis_idx,
                                              int32_t neg_limit,
                                              int32_t pos_limit) noexcept;

    // Explicit servo enable / disable. Sets Axis::enabled; the CiA-402
    // walker in cycle_axis advances toward OperationEnabled when true
    // and toward Disable when false. Separate from `move_to` which
    // always enables as a side effect.
    [[nodiscard]] bool enable_axis(size_t axis_idx)  noexcept;
    [[nodiscard]] bool disable_axis(size_t axis_idx) noexcept;

    // Task 9.4 — barrier API.
    //
    // `arrive_at_barrier` is called by `channel_idx`'s controller (CLI or,
    // eventually, the interpreter) when its program stream hits a barrier
    // statement. If no barrier with that `token` exists yet, a slot is
    // allocated and the `participants_mask` installed; the caller is
    // responsible for supplying the participant list on first arrival.
    // Subsequent arrivals must match. Returns false iff the barrier table
    // is full or the arrivals have already been released.
    [[nodiscard]] bool arrive_at_barrier(size_t channel_idx,
                                         uint16_t token,
                                         uint8_t participants_mask,
                                         int32_t tolerance_counts = um(10),
                                         uint16_t stable_cycles_required = 3,
                                         uint16_t max_wait_cycles = 20000,
                                         uint32_t epoch = 0) noexcept;

    // CLI helper — dump active barriers (slot, token, participants, arrivals,
    // per-channel stable-cycle counters).
    void dump_barriers(kernel::hal::UARTDriverOps* uart) const;

    // Operator-side helper: cycles remaining before the barrier the given
    // channel is currently waiting on times out. Returns 0 when the
    // channel is not in WaitingBarrier or the barrier slot can't be
    // matched. Conversion to wall time is the caller's job — the kernel
    // intentionally exposes raw cycle counts so the UI side can decide
    // how to render (250 µs default → multiply by period_us / 1000).
    [[nodiscard]] uint32_t barrier_cycles_remaining(size_t channel_idx) const noexcept;

    // Task 9.6 — synchronous coordinated move across one or more channels.
    // `axis_mask` picks which axes participate (bit i = axis i). `targets[i]`
    // is the destination for axis i (only read for axes with a mask bit
    // set). The scheduler picks T_final = max over participating axes of
    // `|delta| / vmax_cps`, then rescales each axis's effective vmax so
    // the slowest pins the pace and the faster axes arrive together.
    // Barriers are posted automatically on every channel that owns a
    // participating axis — call returns `true` iff the barrier slot was
    // allocated; the CLI / interpreter can pass `barrier_token = 0` to
    // auto-allocate.
    //
    // Vmax is restored on each axis when its trajectory reaches Holding.
    // If `register_barrier` is true (default), the function also registers
    // a cross-channel barrier via `arrive_at_barrier` so motion commits
    // atomically on convergence.
    //
    // `min_t_final_us` is an optional path-velocity cap: when non-zero, the
    // computed T_final is clamped from below to this value, which slows the
    // whole move so the path-length / T_final ratio (the combined-axis path
    // velocity) matches the requested feedrate. Used by the interpreter to
    // enforce the F-word for both straight and helical moves; for an arc
    // segment, pass `combined_path_length_counts * 1e6 / feed_cps` so the
    // sqrt(chord² + linear²) helical feedrate matches the F-word setting.
    bool sync_move(uint64_t axis_mask,
                   const int32_t targets[MAX_AXES],
                   uint16_t barrier_token = 0,
                   int32_t  tolerance_counts = um(10),
                   uint16_t stable_cycles_required = 3,
                   uint16_t max_wait_cycles = 20000,
                   bool     register_barrier = true,
                   uint64_t min_t_final_us = 0,
                   uint16_t* out_block_id  = nullptr,
                   uint32_t epoch = 0,
                   const MoveInfo* info = nullptr) noexcept;

    // Task 9.7 — per-channel feedhold. `on=true` flips the channel into
    // FeedHold state at once; cycle_channel then slows its axes to rest along
    // their path, no axis changing speed faster than its accel_cps2. Axes in
    // velocity mode (spindle, jog) ramp down too. `on=false` returns the
    // channel to Running and ramps everything up again. Other channels are untouched — operators
    // can halt the mill channel without stalling the lathe channel.
    bool feedhold(size_t channel_idx, bool on) noexcept;

    // Task 9.8 — topology config. `ChannelSpec` is one channel's binding.
    // `set_topology(specs, count)` validates the full set (no axis in two
    // channels, no channel with zero axes, count ≤ MAX_CHANNELS) and
    // rewrites `channels_[]`. Returns false + leaves the kernel untouched
    // if validation fails. Binding is static — call once at boot.
    struct ChannelSpec {
        char    name[8];
        uint8_t axis_indices[MAX_AXES];
        uint8_t axis_count;
    };
    [[nodiscard]] bool set_topology(const ChannelSpec* specs, size_t count) noexcept;

    // Override selector. Values are permille (1000 = 100 %). Applied by
    // the interpreter / look-ahead when it wraps a move; today the
    // kernel just stores them, they don't yet affect trajectory math.
    enum class OverrideKind : uint8_t { Feed = 0, Rapid, Spindle };
    [[nodiscard]] bool set_override(size_t channel_idx, OverrideKind which, uint16_t permille) noexcept;

    // Task 9.5 — engage an electronic gear link. `leader` and `follower`
    // are global axis indices; `follower_channel` is the channel whose
    // state flips to Gearing (its trajectory output is frozen). k is
    // rational (num/den); `ramp_cycles` cycles linear blend from 0 to k
    // (pass 0 for a step change — usually a bad idea). Returns false
    // iff the gear table is full, k_den==0, or the follower axis is
    // already being geared by another link.
    bool engage_gear(uint8_t leader_axis,
                     uint8_t follower_axis,
                     uint8_t follower_channel,
                     int32_t k_num,
                     int32_t k_den,
                     uint16_t ramp_cycles = 100) noexcept;

    // Ramp the link down to zero over `ramp_cycles`, then free the slot
    // and return the follower channel to Running. Returns false iff no
    // link matches.
    bool disengage_gear(uint8_t follower_axis,
                        uint16_t ramp_cycles = 100) noexcept;

    // CLI helper — one line per active gear link.
    void dump_gears(kernel::hal::UARTDriverOps* uart) const;

    // Gantry coupling — ties two axes together (e.g., Y1/Y2 gantry).
    // primary_axis: leader (Y1), secondary_axis: follower (Y2).
    // ratio: gear ratio (num/den), offset: static offset correction (counts).
    // Returns slot index on success, -1 on failure.
    int engage_gantry(uint8_t primary_axis,
                      uint8_t secondary_axis,
                      int32_t ratio_num = 1,
                      int32_t ratio_den = 1,
                      int32_t offset = 0) noexcept;

    // The pair as the machine is built: positions that belong together are
    // equal, whatever the encoders say now. For absolute encoders.
    int engage_gantry_absolute(uint8_t primary_axis, uint8_t secondary_axis,
                               int32_t max_skew) noexcept;
    // Bring the secondary back in line, slowly. Only this moves one side alone.
    bool square_gantry(uint8_t secondary_axis) noexcept;
    // The link `axis` is part of, or nullptr.
    const GantryLink* gantry_of(size_t axis) const noexcept;

    // Disengage a gantry pair by secondary axis.
    bool disengage_gantry(uint8_t secondary_axis) noexcept;

    // Adjust gantry offset online (±1 count increments, capped at max_correction).
    // Use positive to move secondary forward, negative to move backward.
    bool adjust_gantry_offset(uint8_t secondary_axis, int32_t delta_counts) noexcept;

    // Set max correction range for a gantry.
    bool set_gantry_max_correction(uint8_t secondary_axis, int32_t max_correction) noexcept;

    // CLI helper — one line per active gantry link.
    void dump_gantrys(kernel::hal::UARTDriverOps* uart) const;

    // ===== Axis Calibration API =====

    // Linear PEC (pitch error compensation) — add point to calibration table.
    // Returns index on success, -1 if table full.
    int add_cal_point(uint8_t axis, int32_t position, int32_t error);

    // Enable/disable linear calibration for an axis.
    bool enable_linear_cal(uint8_t axis, bool enable);

    // Get linear compensation for a position (interpolates between points).
    int32_t get_linear_correction(uint8_t axis, int32_t position) const;

    // Dump linear calibration table.
    void dump_linear_cal(kernel::hal::UARTDriverOps* uart, uint8_t axis) const;

    // Clear linear calibration for an axis.
    void clear_linear_cal(uint8_t axis);

    // Read-only accessors for the operator UI surface — bound by widget
    // bind tokens "cal:pec:*". The CLI mutators (cal_add / cal_enable /
    // cal_clear) write the same backing arrays.
    bool linear_cal_enabled(uint8_t axis) const;
    uint16_t linear_cal_point_count(uint8_t axis) const;
    CalPoint linear_cal_point(uint8_t axis, uint16_t index) const;

    // Rotary calibration — set index offset.
    bool set_rotary_index_offset(uint8_t axis, int32_t offset_counts);

    // Enable/disable rotary calibration.
    bool enable_rotary_cal(uint8_t axis, bool enable);

    // Get rotary correction (index offset).
    int32_t get_rotary_correction(uint8_t axis) const;

    // Dump rotary calibration.
    void dump_rotary_cal(kernel::hal::UARTDriverOps* uart, uint8_t axis) const;

    // Machine geometry — squareness errors (in microradians).
    bool set_geometry_error(const char* pair, int32_t urad);
    int32_t get_geometry_error(const char* pair) const;
    bool enable_geometry(bool enable);
    void dump_geometry(kernel::hal::UARTDriverOps* uart) const;
    bool geometry_enabled() const { return geometry_.enabled; }

    // ===== Sphere-based Volumetric Calibration =====
    
    // Set sphere diameter (default 20.0mm for Renishaw)
    void sphere_set_diameter(float mm) { sphere_cal_.sphere_diam_mm = mm; }
    float sphere_diameter() const { return sphere_cal_.sphere_diam_mm; }
    
    // Set probe radius in micrometers
    void sphere_set_probe_radius(int32_t um) { sphere_cal_.probe_radius_um = um; }
    int32_t sphere_probe_radius() const { return sphere_cal_.probe_radius_um; }
    
    // Set number of hits to average per point (default 3)
    void sphere_set_probe_hits(int32_t hits) { sphere_cal_.probe_hits = (hits > 0 && hits <= 10) ? hits : 3; }
    int32_t sphere_probe_hits() const { return sphere_cal_.probe_hits; }
    
    // Set rapid/probe speeds in mm/min
    void sphere_set_rapid_speed(int32_t mm_min) { sphere_cal_.rapid_speed_mm_min = mm_min > 0 ? mm_min : 1000; }
    void sphere_set_probe_speed(int32_t mm_min) { sphere_cal_.probe_speed_mm_min = mm_min > 0 ? mm_min : 200; }
    int32_t sphere_rapid_speed() const { return sphere_cal_.rapid_speed_mm_min; }
    int32_t sphere_probe_speed() const { return sphere_cal_.probe_speed_mm_min; }
    
    // Add a sphere measurement point (averaging multiple hits) (use probe to touch sphere at position)
    // Returns point index or -1 if full
    int sphere_add_point(int32_t cmd_x, int32_t cmd_y, int32_t cmd_z,
                         int32_t act_x, int32_t act_y, int32_t act_z);

    // Operator-UI surface for the volumetric panel.
    size_t sphere_point_count() const { return sphere_cal_.point_count; }
    bool   sphere_errors_computed() const { return sphere_cal_.errors_computed; }

    // Clear all measurement points
    void sphere_clear_points() { sphere_cal_.point_count = 0; sphere_cal_.errors_computed = false; }
    
    // Compute volumetric errors from collected points
    // Uses least-squares fitting to compute 21 error parameters
    bool sphere_compute_errors();
    
    // Get individual error components
    int32_t sphere_error_pos_x() const { return sphere_cal_.errors.pos_x_urad; }
    int32_t sphere_error_pos_y() const { return sphere_cal_.errors.pos_y_urad; }
    int32_t sphere_error_pos_z() const { return sphere_cal_.errors.pos_z_urad; }
    int32_t sphere_error_sq_xy() const { return sphere_cal_.errors.sq_xy_urad; }
    int32_t sphere_error_sq_xz() const { return sphere_cal_.errors.sq_xz_urad; }
    int32_t sphere_error_sq_yz() const { return sphere_cal_.errors.sq_yz_urad; }
    
    // Dump sphere calibration status and errors
    void dump_sphere_cal(kernel::hal::UARTDriverOps* uart) const;

    // Apply all compensations to a commanded position (X, Y, Z).
    // Screw pitch (linear PEC), then squareness. See cycle_compensation().
    void apply_compensation(int32_t& x, int32_t& y, int32_t& z) const;
    // The second half of it alone, counts to add to Y and Z for square axes and to all
    // three for straight ones, with the axes at x, y, z. Nothing while the geometry is off.
    void geometry_shift(int32_t x, int32_t y, int32_t z, int32_t by[3]) const;
    // How X, Y and Z have to be moved so that each runs straight: along each of them a
    // table from `from` to `to`, counts; beyond that its last value stays. Table n belongs
    // to axis n / 2 and moves the other two in the order X, Y, Z. In force with the geometry.
    static constexpr size_t STRAIGHT_TABLES = 6, STRAIGHT_POINTS = 33;
    static constexpr size_t straight_target(size_t n) noexcept { const size_t axis = n / 2, k = n % 2; return k < axis ? k : k + 1; }
    bool set_straightness(const int32_t from[3], const int32_t to[3], const int32_t table[STRAIGHT_TABLES][STRAIGHT_POINTS]);
    void clear_straightness();
    bool straightness_set() const { return straight_set_.load(std::memory_order_acquire); }
    // How X and Y pitch, roll and yaw as they run, which counts for more the further the tool
    // tip is from their guides, and how much longer Y and Z are than X. In force with
    // straightness, over the same part of the axes.
    enum Lean : uint8_t { PitchX = 0, RollX, PitchY, RollY, YawY, StretchY, StretchZ, LEANS };
    // The first five: the turn at the end of the travel against the middle, nanoradians. The
    // others: nanometres per metre. False, and nothing changed, if one is beyond 2,000,000.
    bool set_leans(const int32_t lean[LEANS]);
    // A tilting table gives way under its own weight: tables like those of set_straightness(),
    // along rotary axis `axis`: added to itself, to X, Y or Z number a and to number b.
    bool set_tilt_sag(size_t axis, size_t a, size_t b, int32_t from, int32_t to, const int32_t table[3][STRAIGHT_POINTS]);
    void clear_leans();
    // From the place of Z down to the tool tip, counts: the length of the tool in the spindle.
    void set_tool_reach(int32_t counts) { reach_.store(counts, std::memory_order_relaxed); }
    // What the tilting table is moved by to undo its own twist, where it stands now.
    int32_t tilt_shift() const;

    // Task 9.9 — simulated continuous-rotation leader. When non-zero, each
    // cycle adds `velocity_cps * 250 µs / 1e6` counts to the axis's
    // `actual_position_feedback`. Pure simulation — only safe when the
    // axis has no backing drive (`drive == nullptr`); real drives would
    // reject the synthetic feedback. Zero disables. Used to validate
    // gear phase-lock without spinning a physical spindle.
    [[nodiscard]] bool set_spin_velocity(size_t axis_idx, int32_t velocity_cps) noexcept;

    // ---- Manual Pulse Generator (handwheel) -------------------------------
    //
    // A single MPG channel: an EtherCAT slave whose TxPDO carries a
    // 32-bit signed cumulative encoder counter. Once per master cycle the
    // motion kernel samples the counter, computes the delta vs the prior
    // sample, and (if active) drives the operator-selected axis at
    // `delta * velocity_scale_cps_per_detent / counts_per_detent` for
    // exactly that cycle. With no fresh pulses the velocity command
    // returns to zero on the next cycle, so the axis tracks handwheel
    // rate. Bound to a slave by `wire_mpg_source`; the operator picks
    // the target axis (default 0) and toggles `active` for setup-mode
    // safety. `simulate_mpg_delta` injects a synthetic delta for
    // benchtop testing without a real handwheel.
    struct MpgStatus {
        bool     bound                       = false;
        bool     active                      = false;
        uint32_t target_axis                 = 0;
        uint8_t  master_id                   = 0;
        uint16_t slave_index                 = 0;
        uint8_t  byte_offset                 = 0;
        uint8_t  counts_per_detent           = 4;
        int32_t  velocity_scale_cps_per_detent = um(10'000);
        int32_t  last_counter                = 0;
        int32_t  last_delta                  = 0;
    };

    void wire_mpg_source(uint8_t master_id, uint16_t slave_index,
                         uint8_t byte_offset, uint8_t counts_per_detent) noexcept;
    void set_mpg_active(bool on) noexcept;
    void set_mpg_target_axis(uint32_t axis_idx) noexcept;
    void set_mpg_scale(int32_t cps_per_detent) noexcept;
    void simulate_mpg_delta(int32_t delta_counts) noexcept;
    MpgStatus mpg_status() const noexcept;
    void dump_mpg(kernel::hal::UARTDriverOps* uart) const;

    // ---- Hardware safety poller -------------------------------------------
    //
    // Runs once per master cycle from `run_loop` (immediately after
    // `cycle_mpg`). Reads the named DI signals defined in
    // devices/embedded_signals.tsv and reacts:
    //   - estop asserted: trip_estop() plus trip_fault on both EtherCAT
    //     masters, the same latch as the on-screen E-STOP.
    //   - limit_<axis>_<dir> asserted AND the axis is being driven INTO the
    //     limit (commanded velocity sign matches the limit direction): latch
    //     axis fault and request StopAction::FaultReaction. Motion AWAY
    //     from a tripped limit is allowed so the operator can jog off.
    //   - door_interlock asserted: interlock_hold(). Does NOT auto-resume on
    //     door close — operator presses CYCLE START.
    //
    // Hot-path discipline: ~10 named-signal lookups per cycle (linear over
    // the registry today). No allocation, no blocking I/O. Idempotent —
    // trip_fault and fault_latched=true are safe to repeat. Snapshots door
    // state across calls so we only push fresh `feedhold(true)` on the
    // rising edge instead of every cycle while the door is open.
    void cycle_safety(uint64_t now_us) noexcept;

    // Snapshot of safety-input state for CLI / UI surfaces.
    struct SafetyStatus {
        bool estop                  = false;
        bool door_interlock         = false;
        bool limit_neg[MAX_AXES]    = {};
        bool limit_pos[MAX_AXES]    = {};
        bool master_a_faulted       = false;
        bool master_b_faulted       = false;
        bool estop_latched          = false;   // motion refused until RESET
        bool stopping               = false;   // a stop is still ramping down
    };
    SafetyStatus safety_status() const noexcept;
    void dump_safety(kernel::hal::UARTDriverOps* uart) const;

#if MINIOS_FAKE_SLAVE
public:
    // One servo cycle of a kernel of its own, wired to test masters.
    void test_cycle(ethercat::Master& a, ethercat::Master& b) noexcept;
#endif
#if defined(__wasm__)
public:
    void sim_cycle() noexcept;
#endif
private:
    ethercat::Master*                    masters_[2];
    [[nodiscard]] bool any_bus_faulted() const noexcept;
    std::array<Axis, MAX_AXES>           axes_{};
    std::array<Channel, MAX_CHANNELS>    channels_{};
    size_t                               channel_count_ = 0;
    std::array<Barrier, MAX_BARRIERS>    barriers_{};
    // Monotonic counter for sync_move's auto-allocated barrier tokens. The
    // pre-fix scheme derived a token from (cycles & 0xFF) plus a base offset,
    // which wrapped every 256 cycles — so a second sync_move within that
    // window could collide on an already-active barrier slot. This counter
    // walks forwards forever (2^16 sync moves before aliasing, well past any
    // realistic run) and skips 0 since the API treats that as "caller did
    // not supply a token, please allocate one for me".
    std::atomic<uint16_t>                barrier_token_seq_{0xA000};
    // Monotonic block-id allocator. Each sync_move gets a fresh id (skip 0)
    // that the chain ring entries carry, so M62/M63 sync-drain can match
    // an output op to "the block that just finished" instead of guessing.
    std::atomic<uint16_t>                block_id_seq_{1};
    uint16_t next_block_id() noexcept {
        uint16_t id;
        do {
            id = block_id_seq_.fetch_add(1, std::memory_order_relaxed);
        } while (id == 0);
        return id;
    }
    std::array<GearLink, MAX_GEARS>      gears_{};
    std::array<GantryLink, MAX_GANTRYS>  gantrys_{};
    void cycle_gantry(GantryLink& g) noexcept;
    SyncLink sync_{};
    void cycle_sync() noexcept;
    void end_sync_locked(const char* why) noexcept;
    std::array<LinearCalibration, MAX_AXES> linear_cal_{};
    std::array<RotaryCalibration, MAX_ROTARY_CAL> rotary_cal_{};
    MachineGeometry                       geometry_{};
    int32_t                               straight_from_[3]{}, straight_to_[3]{};
    int32_t                               straight_[STRAIGHT_TABLES][STRAIGHT_POINTS]{};
    std::atomic<bool>                     straight_set_{false};
    int32_t                               lean_[LEANS]{};
    std::atomic<bool>                     lean_set_{false};
    int32_t                               sag_[3][STRAIGHT_POINTS]{}, sag_from_ = 0, sag_to_ = 0;
    size_t                                sag_axis_ = 0, sag_moves_[2]{};
    std::atomic<bool>                     sag_set_{false};
    std::atomic<int32_t>                  reach_{0};
    SphereCalibration                     sphere_cal_{};
    MotionStats                          stats_;
    DriveStateMachine                    fsa_;
    std::atomic<bool>                    sim_mode_{true};
    std::atomic<uint8_t>                 sim_lag_shift_{0};

    // MPG runtime state — atomics so the CLI / operator API can mutate
    // configuration without locking the motion thread out of its read
    // path. Counter snapshot + baseline live single-threadedly inside
    // `cycle_mpg`, so they need no synchronisation.
    struct MpgState {
        std::atomic<bool>     bound{false};
        std::atomic<bool>     active{false};
        std::atomic<uint32_t> target_axis{0};
        std::atomic<uint8_t>  master_id{0};
        std::atomic<uint16_t> slave_index{0};
        std::atomic<uint8_t>  byte_offset{0};
        std::atomic<uint8_t>  counts_per_detent{4};
        std::atomic<int32_t>  velocity_scale_cps_per_detent{um(10'000)};
        std::atomic<int32_t>  pending_simulated_delta{0};
        std::atomic<int32_t>  last_counter_pub{0};
        std::atomic<int32_t>  last_delta_pub{0};
        bool                  have_baseline = false;
        int32_t               baseline_counter = 0;
        int32_t               driving_axis = -1;   // axis the wheel is moving
    } mpg_;
    void release_mpg_axis() noexcept;

    // Stop state. Bits 0-31 are axes. A bit is raised in stop_request_ by any
    // thread; the motion thread moves it to stopping_ (set there before it is
    // cleared here, so a reader that loads the request first never sees
    // neither) and clears it once the axis is at rest.
    static constexpr uint64_t kStopAxes  = 0xFFFFFFFFull;
    static constexpr uint64_t kStopAll   = 1ull << 32;   // + barriers, gears, holds
    static constexpr uint64_t kStopReset = 1ull << 33;   // + channel Fault -> Running
    static_assert(MAX_AXES == 32, "stop masks assume one bit per axis");
    // Geared followers trail the leader's feedback; keep their link this long
    // after the last axis is at rest (20 ms).
    static constexpr uint32_t kGearSettleCycles = 80;
    std::atomic<uint64_t> stop_request_{0};
    std::atomic<uint64_t> stopping_{0};
    std::atomic<bool>     estop_latched_{false};
    std::atomic<uint32_t> stop_epoch_{1};
    std::atomic<uint32_t> jog_axes_{0};    // axes ever jogged: deadman scan set
    uint32_t              gear_settle_ = 0;
    // Barrier / gear tables + the channel states they own: written by command
    // threads (arrive_at_barrier, engage_gear) and cleared by a stop.
    kernel::core::Spinlock sync_lock_;

    [[nodiscard]] uint64_t stop_bits() const noexcept {
        const uint64_t requested = stop_request_.load(std::memory_order_acquire);
        return requested | stopping_.load(std::memory_order_acquire);
    }
    // True when a command for `axis_idx` must be refused. Call it with the
    // axis's chain_lock held: begin_stop() takes the same lock, so a command
    // is either flushed by the stop or refused because of it.
    [[nodiscard]] bool command_refused(size_t axis_idx, uint32_t epoch) const noexcept;
    void bump_stop_epoch() noexcept;
    void cycle_stop(uint64_t now_us) noexcept;
    void finish_stop_all(bool reset) noexcept;
    void take_rescale(Axis& a) noexcept;
    void cycle_touch() noexcept;
    struct Touch {
        struct { uint8_t master = 0xFF, slave = 0, bit = 0; std::atomic<bool> level{false}; } in[TRIGGERS];
        std::atomic<uint8_t> which{0};
        std::atomic<bool> armed{false}, hit{false};
        int32_t at[MAX_AXES]{};
    } touch_;
    void axis_at_rest(size_t axis_idx) noexcept;
    bool command_velocity(size_t axis_idx, int32_t velocity_cps, uint32_t epoch,
                          bool ramp) noexcept;
    const Channel* owner_of(size_t axis_idx) const noexcept;
    // How fast the axis moves now, which is not target_velocity while its
    // channel is slowed, held or waiting.
    int32_t moving_velocity(size_t axis_idx) const noexcept;
    uint32_t next_path_scale(const Channel& ch) const noexcept;

    std::array<PathQueue, MAX_CHANNELS>  paths_{};
    // Taken before any chain_lock, never after one.
    mutable kernel::core::Spinlock       path_lock_;
    std::atomic<uint64_t>                path_axes_{0};   // owned axes of all paths
    [[nodiscard]] bool on_any_path(size_t axis_idx) const noexcept {
        return (path_axes() & (1ull << axis_idx)) != 0;
    }
    uint8_t channel_bit_of(size_t axis_idx) const noexcept;
    bool shape_block(PathBlock& b) const noexcept;
    double corner_speed(const PathBlock& before, const PathBlock& after) const noexcept;
    void plan_from(PathQueue& p, size_t last, size_t limit) noexcept;
    void follow_override(PathQueue& p) noexcept;
    bool start_block(PathQueue& p) noexcept;
    void take_axes(const PathBlock& b) noexcept;
    void emit_block(const PathBlock& b, double s, double v, TrajState st) noexcept;
    void step_path(PathQueue& p) noexcept;
    void release_path(PathQueue& p) noexcept;
    void cycle_paths() noexcept;
    void cycle_compensation() noexcept;
    void stop_paths_of(size_t channel_idx) noexcept;

    void cycle_mpg(uint64_t now_us) noexcept;
    void cycle_resume() noexcept;
    std::atomic<bool> spindle_hold_{false};
    // The spindle was turning when the hold began: without it, no resume.
    std::atomic<bool>                    spindle_needed_{false};
    std::atomic<bool> resume_request_{false};

    // Edge-tracking for the safety poller. `door_was_asserted` lets
    // cycle_safety push `feedhold(true)` only on the rising edge instead
    // of every cycle. We deliberately do NOT auto-clear the feedhold on
    // the falling edge — operator must restart the cycle.
    struct SafetyState {
        bool door_was_asserted = false;
    } safety_;

    void run_loop();
    void cycle_channel(Channel& ch, uint64_t now_us) noexcept;
    // How far the owning channel lets its axes advance this cycle. The
    // CiA-402 FSA and drive I/O are pumped whatever it says.
    struct ChannelStep {
        uint32_t path_scale = Channel::kPathScaleOne;  // unrounded time for smooth moves
        uint32_t path_us = DEFAULT_PERIOD_US;  // time step for position moves
        bool     hold    = false;              // a jog ramps to zero
        bool     spindle_hold = false;         // so does the spindle
        bool     frozen  = false;              // barrier / gearing: nothing moves
    };
    void cycle_axis(Axis& a, uint64_t now_us, const ChannelStep& gate) noexcept;
    static void advance_axis(Axis& a, const ChannelStep& gate) noexcept;
    static void note_step(Axis& a, int32_t from) noexcept;

    // Phase 9.2: after every channel has advanced for this cycle, the sync
    // arbiter runs once to apply cross-channel rules (barrier release,
    // gearing follower update, cross-channel fault propagation) before
    // the drive-I/O commit happens inside cycle_axis. Kept empty until
    // 9.4 lands so single-channel behaviour is unchanged.
    void run_sync_arbiter(uint64_t now_us) noexcept;
};

extern Kernel g_motion;

} // namespace motion

#endif // MOTION_MOTION_HPP
