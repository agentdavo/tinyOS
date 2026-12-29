// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once

#include "gear.hpp"
#include "../motion/motion.hpp"
#include "../render/kinematic_model.hpp"
#include "programs.hpp"
#include <cstddef>
#include <cstdint>

namespace cnc::interp {

enum class MotionMode : uint8_t {
    Rapid = 0,
    Linear,
    ArcCW,
    ArcCCW,
};

enum class Plane : uint8_t {
    XY = 0,
    XZ,
    YZ,
};

enum class State : uint8_t {
    Idle = 0,
    Ready,
    Running,
    WaitingBarrier,
    WaitingMacro,
    Dwell,
    Complete,
    Fault,
    Paused,         // at M0 or M1, until CYCLE START
};

struct ChannelSnapshot {
    State state = State::Idle;
    size_t channel = 0;
    size_t program_index = 0;
    size_t line = 0;
    size_t block = 0;
    uint16_t barrier_token = 0;
    uint8_t barrier_mask = 0;
    uint32_t feed = 0;
    int32_t spindle = 0;
    bool absolute = true;
    MotionMode motion_mode = MotionMode::Rapid;
    Plane plane = Plane::XY;
    bool inch_mode = false;
    size_t active_work = 0;
    size_t active_tool = 0;
    bool table_on = false;
    int32_t table_rpm = 0;              // what it is told now
    bool css = false;
    float css_speed = 0.0f;
    int32_t rpm_limit = 0;
    bool per_rev = false;
    float feed_rate = 0.0f;
    int32_t lock_mdeg = -1;
    bool tool_length_active = false;
    bool tcp_active = false;
    bool exact_stop = false;
    uint8_t canned_cycle = 0;       // 0=off, 81=G81, 82=G82, 83=G83
    uint8_t cutter_comp = 0;        // 0=G40, 1=G41, 2=G42
    bool coolant_mist = false;
    bool coolant_flood = false;
    size_t fault_line = 0;
    const char* fault_reason = "";
    const char* program_name = "";
    bool halted = false;                 // stopped by an operator or the E-stop
};

class Runtime {
public:
    struct ChannelState {
        // A line that is cut as many short moves: an arc, or a straight line of
        // the tool tip while rotary axes turn (G43.4).
        struct SweepState {
            bool     active = false;
            bool     arc = false;
            bool     tcp = false;            // from / to are the tool tip
            uint8_t  axis[3] = {};           // of X, Y, Z
            bool     has[3] = {};
            int32_t  from[3] = {};
            int32_t  to[3] = {};
            uint8_t  rot_axis[3] = {};       // of A, B, C
            bool     has_rot[3] = {};
            int32_t  rot_from[3] = {};
            int32_t  rot_to[3] = {};
            uint64_t axis_mask = 0;
            uint8_t  u = 0;                  // the arc's plane: which of X, Y, Z
            uint8_t  v = 1;
            double   center_u = 0.0;
            double   center_v = 0.0;
            double   radius = 0.0;
            double   end_radius = 0.0;
            double   start_angle = 0.0;
            double   delta_angle = 0.0;
            double   seconds = 0.0;          // for the whole line at 100 % feed
            uint16_t total_segments = 0;
            uint16_t current_segment = 0;
        };

        struct CycleState {
            bool active = false;
            uint8_t code = 0;        // 81, 82, 83
            uint8_t step = 0;        // 0=rapid XY, 1=rapid R, 2=plunge/peck, 3=dwell, 4=retract
            uint8_t x_axis = 0;
            uint8_t y_axis = 1;
            uint8_t z_axis = 2;
            bool has_x = false;
            bool has_y = false;
            int32_t target_x = 0;
            int32_t target_y = 0;
            int32_t initial_z = 0;
            int32_t r_plane_z = 0;
            int32_t bottom_z = 0;
            int32_t current_peck_z = 0;
            int32_t peck_q = 0;
            uint64_t dwell_ms = 0;
            bool retract_to_r = false;
        };

        // Gear skiving, from M86 to M88: the table follows the spindle.
        struct GearState {
            bool    on = false;              // M86 has begun
            bool    cutting = false;         // M87 is at work
            uint8_t step = 0;
            uint8_t pass = 0, passes = 0;
            uint8_t chord = 0, chords = 1;
            gear::Gear  gear{};
            gear::Setup setup{};
            bool hob = false;                // simulation-only external hob cycle
            double finish_feed = 0.0;
            uint8_t axis[4]{};               // X, Y, Z, A
            int32_t tilt = 0;                // of A, counts
            double  base[3]{};               // axes with the cutter on the work's axis at Z0
            double  along[3]{};              // and per mm along the work
            double  phase = 0.0;             // table at the start, turns
            int     clockwise = 1;           // of the table: +1 if C+ is
            double  limit_um = 0.0;          // sync error at the pitch circle
            int32_t limit = 0;               // the same for motion
            double  top = 0.0, bottom = 0.0; // of the teeth, mm above Z0
            double  allowance = 0.0, crown = 0.0, finish = 0.0;
            int32_t rpm = 0, z_safe = 0;
            double  feed = 0.0;              // mm per turn of the table
            uint64_t since_us = 0;
        };

        // What has to be there before the program may go on: after M0 what the pause
        // switched off; at a line in its middle everything the lines before it did.
        // bring_back() works through `step` when the operator presses CYCLE START.
        struct Restore {
            enum class Step : uint8_t { Up = 0, Tool, Outputs, Over, Lock, Turn, Table, Speed, Coolant, Down, Last, Done };
            struct Output {
                char     name[32]{};
                bool     on = false;
                bool     by_hand = false;    // a clamp, or part of a macro: never switched here
                uint16_t code = 0;           // the M-code that switched it last
            };
            static constexpr size_t MAX_OUTPUTS = 24;
            static constexpr size_t MAX_MACROS = 8;
            bool     ready = false;
            bool     whole = false;          // a restart at a line, not a pause
            Step     step = Step::Up;
            bool     asked = false;          // the step has given its order
            uint8_t  next = 0;               // output
            uint64_t until_us = 0;
            int32_t  spindle = 0;
            int32_t  s_word = 0;             // the last S, for an M3 without one
            bool     table = false;
            int32_t  table_rpm = 0;
            bool     css = false;
            bool     mist = false, flood = false;
            // The rest is for a restart at a line.
            bool     tool_known = false;     // there was an M6
            uint16_t tool = 0;               // 0 = none
            bool     ring = false;           // M19 holds the spindle at lock_mdeg
            uint64_t known = 0;              // axes the lines before have placed
            uint64_t lost = 0;               // moved by G91 from a place nobody knows
            size_t   lost_line = 0;
            size_t   gear_line = 0;          // of M86
            size_t   probe_line = 0;         // of G65 P9832, while the probe is on
            int32_t  to[motion::MAX_AXES]{};
            int32_t  highest = INT32_MIN;    // Z of those lines, for a machine without limits
            Output   outputs[MAX_OUTPUTS]{};
            uint8_t  output_count = 0;
            uint16_t macros[MAX_MACROS]{};   // macros of those lines; none is run again
            uint8_t  macro_count = 0;
        };

        State state = State::Idle;
        size_t program_index = 0;
        size_t line = 0;
        size_t block = 0;
        size_t text_offset = 0;
        size_t fault_line = 0;
        char fault_reason[48]{};
        bool halted = false;             // an operator's stop, not an alarm
        uint16_t barrier_token = 0;
        uint8_t barrier_mask = 0;
        uint64_t dwell_until_us = 0;
        uint32_t feed = 0;               // F word, rounded for the display
        double feed_rate = 0.0;          // F word
        bool feed_default = true;        // no F yet: 1000 mm/min, in G20 too
        int32_t spindle = 0;                // S, minus = backwards; it turns only if `spindle_on`
        bool    spindle_on = false;
        bool absolute = true;
        MotionMode motion_mode = MotionMode::Rapid;
        Plane plane = Plane::XY;
        bool inch_mode = false;
        bool exact_stop = false;         // G61=true, G64=false
        uint8_t cutter_comp = 0;         // 0=G40, 1=G41, 2=G42
        size_t cutter_comp_tool = 0;     // D-word index
        uint8_t canned_cycle = 0;        // modal: 0=G80, 81/82/83
        bool retract_r_plane = false;    // G98=false (initial Z), G99=true (R plane)
        int32_t cycle_r_counts = 0;
        int32_t cycle_z_counts = 0;
        int32_t cycle_q_counts = 0;
        uint64_t cycle_p_ms = 0;
        int32_t g92_offset[6]{};         // G92 shift in counts for X,Y,Z,A,B,C
        size_t active_work = 0;
        size_t active_tool = 0;
        size_t pending_tool = 0;
        bool override_active = true;
        bool tool_length_active = false;
        bool tcp_active = false;
        bool tcp_by_program = false;     // G43.4 ends with the program
        // G05.1 Q1 / G05 P10000: look as far ahead as the queue goes. `contour`
        // is its R word, 1 = fast corners .. 10 = accurate ones.
        bool contour_on = true;
        uint8_t contour = 5;
        // The line being cut; `line` is the one being read, far ahead of it.
        size_t cut_line = 0;
        // Restart at a line: the one to read up to, while a large program is
        // still coming from the card. 0 if nothing is being read.
        size_t scan_target = 0;
        // A fault found while reading ahead. The good moves are finished first.
        bool fault_pending = false;
        int32_t tool_tip_pos[3]{0, 0, 0};
        int32_t tool_length_counts = 0;
        int32_t tool_length_x_counts = 0;
        int32_t tool_length_y_counts = 0;
        bool coolant_mist = false;
        bool coolant_flood = false;
        int32_t targets[motion::MAX_AXES]{};
        SweepState sweep{};
        CycleState cycle{};
        GearState gear{};
        bool loaded = false;

        // Things a line asks for that belong after its motion: they wait until
        // the machine has reached the end of everything queued.
        bool coolant_off_after = false;     // M9
        bool ending            = false;     // M2/M30 or end of the text
        bool pausing           = false;     // M0/M1
        Restore restore{};
        // The line the last run was stopped in, 0 if it got to its end.
        size_t stopped_line = 0;
        uint16_t after_codes[4]{};          // the machine's own M-codes
        uint8_t  after_count = 0;

        // Spindles. P1, or no P, is the milling spindle; P2 the table, on a machine
        // that can turn it (`turn_rpm` in the topology).
        bool    table_on = false;           // C is a spindle, from M3 P2 to M5
        int32_t table_rpm = 0;              // S, with the sign of M3 / M4
        int32_t table_told = 0;
        bool    css = false;                // G96: S is m/min at the tool
        double  css_speed = 0.0;
        int32_t rpm_limit = 0;              // G50 S, 0 = what the table can do
        bool    per_rev = false;            // G95: F is mm per turn
        int32_t lock_mdeg = -1;             // M19: where the milling spindle is held
        size_t  length_tool = 0;            // H of G43
        bool    pending_none = false;       // T0
        uint8_t off_after = 0;              // M5: bit 0 milling spindle, bit 1 table

        // WaitingMacro: for one of these, for a macro, or for an input if
        // `wait_signal` is set.
        enum class For : uint8_t { Macro = 0, Changer, Setter, Probe, Lock, Unlock, SpindleOn, TableOn, TableSpeed, TableOff, GearLock, Restore };
        For      wait_for = For::Macro;
        // The rest of the line, from its M-code `next_m` on, comes afterwards.
        uint8_t  next_m = 0;                // 0 = nothing is left of a line
        uint16_t wait_code = 0;
        char     wait_signal[32]{};
        bool     wait_value = true;
        uint64_t wait_until_us = 0;

        // M62/M63 sync-to-motion-queue-end: each line records into this
        // queue; tick_channel drains it on the next channel-settled edge
        // (which today = "the most recently committed motion completed",
        // and once block look-ahead lands = "the predecessor block in the
        // pipeline finished"). When it is full, reading waits for the machine.
        struct PendingOutput {
            char name[16] = {};
            bool on = false;
            bool used = false;
            // Block id of the motion block this op is gated on. Drain
            // fires when channel_completed_block_id has reached it.
            // 0 = no motion ahead (drain immediately at next motion-
            // complete edge — same as the pre-tier-1d behaviour).
            uint16_t gate_block_id = 0;
        };
        static constexpr size_t MAX_PENDING_OUTPUTS = 32;
        PendingOutput pending_outputs[MAX_PENDING_OUTPUTS]{};
        uint8_t pending_outputs_count = 0;
        // Block id of the most recent motion-bearing line dispatched on
        // this channel. Captured from sync_move's out_block_id so M62/M63
        // can tag their pending output with "predecessor block done".
        uint16_t last_dispatched_block_id = 0;
        // motion stop_epoch() when the program was started. Every motion
        // command carries it, so none issued late can outlive a stop.
        uint32_t run_epoch = 0;
    };

    Runtime() noexcept;

    bool load_selected(size_t channel) noexcept;
    bool start(size_t channel) noexcept;
    bool start_all_loaded() noexcept;
    bool stop(size_t channel) noexcept;
    void tick() noexcept;
    // A program is being executed on the channel. Its text and selection must
    // not change under it.
    bool executing(size_t channel) const noexcept;
    // A program is being executed on any channel, or X, Y, Z or another axis is on its way:
    // not the moment to change what is corrected, or a whole setup.
    bool any_executing() const noexcept;
    bool machine_at_work() const noexcept;
    // Program `idx` has a new text: the next start reads it from the top.
    void program_changed(size_t idx) noexcept;

    // Tool-Centre-Point mode toggle. Returns false on out-of-range
    // channel. Independent of tool_length_active — TCP without a tool
    // length is effectively a no-op since the rotation is applied to a
    // zero vector. CLI / setup persistence drive this until a G-code
    // G43.4 / G49.1 path lands.
    bool set_tcp_active(size_t channel, bool active) noexcept;
    bool tcp_active(size_t channel) const noexcept;

    // Rotation order for the TCP composition. Two-letter token names the
    // axis pair and the order; in all cases, the SECOND letter's rotation
    // is applied FIRST (matches the kinematic-chain convention where the
    // outermost joint name comes first when reading the chain from base).
    //
    //   CB (default) — R = R_C · R_B  (B applied first, then C; matches
    //                  the mill-turn TSV's C-then-B parent chain).
    //   BC           — R = R_B · R_C  (C first, then B).
    //   CA           — R = R_C · R_A  (A around X applied first, then C).
    //   AC           — R = R_A · R_C
    //   BA           — R = R_B · R_A
    //   AB           — R = R_A · R_B
    //
    // R_A is roll about +X (A axis word), R_B pitch about +Y (B), R_C
    // yaw about +Z (C). Set globally; read per-tick by apply_tcp_correction.
    // Tail-kinematics gets its own mode; rotation order still applies
    // inside it.
    enum class TcpOrder : uint8_t {
        CB = 0,
        BC = 1,
        CA = 2,
        AC = 3,
        BA = 4,
        AB = 5,
    };
    enum class TcpMode  : uint8_t { Head = 0, Tail = 1 };
    void      set_tcp_order(TcpOrder order) noexcept { tcp_order_ = order; }
    TcpOrder  tcp_order() const noexcept             { return tcp_order_; }
    void      set_tcp_mode(TcpMode mode) noexcept    { tcp_mode_ = mode; }
    TcpMode   tcp_mode() const noexcept              { return tcp_mode_; }
    // Tail-kinematics rotary pivot in machine-frame axis counts. The
    // pivot is the (X,Y,Z) point about which the workpiece rotates when
    // both rotaries are at zero. apply_tcp_correction in tail mode
    // rotates the requested target around this pivot. Default (0,0,0)
    // means "rotaries pivot at the workpiece origin" — fine for a
    // calibrated G54 setup. Per-machine commissioning sets it via the
    // CLI or setup snapshot.
    void      set_tcp_pivot(int32_t x, int32_t y, int32_t z) noexcept {
        tcp_pivot_x_ = x; tcp_pivot_y_ = y; tcp_pivot_z_ = z;
    }
    void      tcp_pivot(int32_t& x, int32_t& y, int32_t& z) const noexcept {
        x = tcp_pivot_x_; y = tcp_pivot_y_; z = tcp_pivot_z_;
    }
    // Optional kinematic-chain-backed TCP solver. When non-null, apply_tcp_correction
    // delegates to render::kinematic::solve_tcp_linear() on a copy of this chain,
    // supporting arbitrary head-head, trunnion, and mill-turn layouts directly.
    // Pass nullptr to use the analytic Head/Tail model.
    void      set_tcp_chain(const render::kinematic::KinematicChain* chain) noexcept {
        tcp_chain_ = chain;
    }
    const render::kinematic::KinematicChain* tcp_chain() const noexcept {
        return tcp_chain_;
    }

    // Explicit per-channel letter<->motion_axis override (optional). Allows a
    // loaded kinematic chain or test harness to bind X/Y/Z/A/B/C to exact
    // motion axis indices, taking priority over topology and legacy defaults.
    bool      set_axis_map(size_t channel, char word, int8_t motion_axis) noexcept;
    void      clear_axis_map(size_t channel) noexcept;
    void      sync_axis_map_from_chain(const render::kinematic::KinematicChain& chain) noexcept;

    // Pure kinematic TCP computation helper (exposed for deterministic testing
    // without touching live motion axes). Computes spindle-ref XYZ counts for a
    // desired tool-tip position (in machine-frame counts), tool vector (counts),
    // and rotary angles (counts at 100 cnt/deg).
    // The tool tip that belongs to the axis targets of a channel, with G43 or
    // G43.4 as they are now. Call it when either changed without a move.
    void      refresh_tip(size_t channel) noexcept;
    // G43: the offset of the tool `length_tool`, a turning tool's reach turned to
    // where the spindle holds it.
    void      apply_tool_length(size_t channel) noexcept;
    // Something else has moved the axes: go on from where they are.
    void      take_positions(size_t channel) noexcept;

    void      compute_tcp_target(const int32_t tip_counts[3],
                                 const int32_t tool_vec_counts[3],
                                 int32_t a_counts, int32_t b_counts, int32_t c_counts,
                                 int32_t out_spindle_counts[3]) const noexcept;

    // Restart in the middle. Reads the selected program from its top up to the line
    // before `target_line` (the first line is 1) and works out what each G and M code
    // would have done, without moving or switching anything. Then the channel is Ready,
    // and start() first brings the machine there, see ChannelState::Restore: Z up, the
    // tool, outputs, the other axes, spindle or table, coolant, Z down, and then the
    // program goes on with `target_line` itself. False, with the reason as the fault,
    // if that is not possible. In a program too large for memory this returns before it
    // is finished: scanning() is true until it has ended, in Ready or in Fault.
    bool restart_at_line(size_t channel, size_t target_line) noexcept;
    const ChannelState::Restore& restore(size_t channel) const noexcept { return channels_[channel < programs::MAX_CHANNELS ? channel : 0].restore; }
    const ChannelState& channel_state(size_t channel) const noexcept { return channels_[channel < programs::MAX_CHANNELS ? channel : 0]; }
    // What the operator has to do by hand before a restart may begin. False if nothing.
    bool restart_blocked(size_t channel, char* why, size_t size) const noexcept;
    // The line the last run was stopped in, 0 if it was not.
    size_t stopped_line(size_t channel) const noexcept;
    // M1 pauses like M0 while this is on.
    void set_optional_stop(bool on) noexcept { optional_stop_.store(on, std::memory_order_relaxed); }
    bool optional_stop() const noexcept { return optional_stop_.load(std::memory_order_relaxed); }

    bool scanning(size_t channel) const noexcept;
    ChannelSnapshot snapshot(size_t channel) const noexcept;
    // Moves of the channel may be queued: it is not stopping or full.
    bool channel_settled(size_t channel) const noexcept;
    // What M86 and M87 are doing, for the panel.
    const ChannelState::GearState& gear(size_t channel) const noexcept { return channels_[channel < programs::MAX_CHANNELS ? channel : 0].gear; }
    bool resolve_axis_word(size_t channel, char word, uint8_t& axis_out) const noexcept;
    // False for a letter that resolve_axis_word can only give an axis without a drive.
    bool has_axis(size_t channel, char word) const noexcept;

    // Strict "all motion has stopped" predicate — Holding/Idle on every
    // axis and no chained target queued. Used by the M62/M63 sync-end
    // drain so deferred-output ops fire when the preceding motion truly
    // finishes, not when the chain slot opens up.
    bool channel_motion_complete(size_t channel) const noexcept;

    static void thread_entry(void* arg);

private:
    bool tick_channel(size_t channel) noexcept;
    // Look-ahead-aware "ready to dispatch the next block" predicate. Returns
    // true when every channel-axis has an empty chain slot — motion may
    // still be physically in flight on the active target. Used to gate the
    // line-read loop so the interpreter can run one block ahead.
    uint64_t program_axes(size_t channel) const noexcept;
    int spindle_axis_for_channel(size_t channel) const noexcept;
    uint64_t now_us() const noexcept;
    // End an executing program if motion was stopped since it started.
    bool halt_if_stopped(size_t channel) noexcept;
    void rewind(size_t channel) noexcept;
    // Read up to `target`, at most `max_lines` now. False if there is more to do.
    bool scan_to(size_t channel, size_t target, size_t max_lines) noexcept;
    bool finish_scan(size_t channel) noexcept;
    kernel::core::Spinlock scan_lock_;     // a scan against loading and stopping
    std::atomic<bool> optional_stop_{false};

    ChannelState channels_[programs::MAX_CHANNELS]{};
    TcpOrder     tcp_order_ = TcpOrder::CB;
    TcpMode      tcp_mode_  = TcpMode::Head;
    int32_t      tcp_pivot_x_ = 0;
    int32_t      tcp_pivot_y_ = 0;
    int32_t      tcp_pivot_z_ = 0;
    const render::kinematic::KinematicChain* tcp_chain_ = nullptr;
    int8_t       axis_map_[programs::MAX_CHANNELS][6]{
        {-1, -1, -1, -1, -1, -1},
        {-1, -1, -1, -1, -1, -1},
    };
};

extern Runtime g_runtime;

// Comprehensive self-test covering RS-274 parser, counts-per-unit consistency,
// 5-axis TCP (analytic Head/Tail + KinematicChain), closed-loop sim_mode,
// arcs/planes/canned cycles/restart, program preview, and 3D wireframe renderer.
// Returns 0 on pass, 1 on failure. Restores global state before returning.
int run_cnc_sim_selftest(kernel::hal::UARTDriverOps* uart) noexcept;

} // namespace cnc::interp
