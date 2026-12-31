// SPDX-License-Identifier: MIT OR Apache-2.0
// EtherCAT master. One `Master` per NIC. Hosts the cyclic thread, the ESM,
// discovery, Distributed Clocks FRMW/PI servo, and the process-data image for LRW.

#ifndef ETHERCAT_MASTER_HPP
#define ETHERCAT_MASTER_HPP

#include "core.hpp"
#include "esm.hpp"
#include "hal.hpp"
#include "diag/histogram.hpp"

#include <array>
#include <atomic>
#include <cstdint>

namespace ethercat {

constexpr uint16_t ETHERTYPE_ECAT = 0x88A4;
constexpr size_t   MAX_SLAVES     = 64;
constexpr size_t   PDO_BUF_BYTES  = MAX_SLAVES * PDO_SLOT_BYTES;

// ClearPath-EC Network Timing rule: cycle >= 250 us and an integer multiple of
// 250 us (e.g. 250 us, 500 us / 0.5 ms, 750 us, 1000 us). Override at build
// time with -DMINIOS_EC_CYCLE_US=500 or at runtime via Master::set_period_us().
#ifndef MINIOS_EC_CYCLE_US
#define MINIOS_EC_CYCLE_US 250u
#endif
constexpr uint32_t MIN_CYCLE_US     = 250u;
constexpr uint32_t CYCLE_QUANT_US   = 250u;
constexpr uint32_t DEFAULT_CYCLE_US = static_cast<uint32_t>(MINIOS_EC_CYCLE_US);
static_assert(DEFAULT_CYCLE_US >= MIN_CYCLE_US && (DEFAULT_CYCLE_US % CYCLE_QUANT_US) == 0,
              "MINIOS_EC_CYCLE_US must be >= 250 and a multiple of 250");

constexpr bool is_valid_cycle_us(uint32_t us) noexcept {
    return us >= MIN_CYCLE_US && (us % CYCLE_QUANT_US) == 0;
}

enum class State : uint8_t {
    Init = 1,
    PreOp = 2,
    Bootstrap = 3,
    SafeOp = 4,
    Op = 8,
    Fault = 0x10,
};

// Closed-loop fixed-point PI servo for ETG.1000 DC master-to-reference-clock
// phase synchronization. Pure 64-bit integer arithmetic (no FP / libgcc calls).
struct DcPiServo {
    // Fixed-point Q10 gains (denominator = 1024):
    //   kp = 320/1024 (0.3125), ki = 32/1024 (0.03125).
    // Near-critically damped discrete loop; locks +15 us -> <500 ns within
    // ~20 cycles at both 250 us and 500 us while tracking crystal clock drift.
    int32_t  kp_q10        = 320;
    int32_t  ki_q10        = 32;
    int64_t  integral_ns   = 0;
    int64_t  last_error_ns = 0;
    int32_t  last_adj_ns   = 0;
    uint32_t outlier_count = 0;

    void reset() noexcept {
        integral_ns   = 0;
        last_error_ns = 0;
        last_adj_ns   = 0;
        outlier_count = 0;
    }

    // Feed a signed phase error `err_ns = (ref_phase - target_phase)` in ns.
    // Clamps outlier spikes (e.g. QEMU TCG scheduling jitter) so the integrator
    // never winds up, and bounds output trim to ±5% of `period_ns`.
    int32_t step_error(int64_t err_ns, uint64_t period_ns) noexcept {
        if (period_ns == 0) return 0;
        const int64_t max_adj       = static_cast<int64_t>(period_ns / 20u); // ±5%
        const int64_t outlier_limit = static_cast<int64_t>(period_ns / 4u);  // ±25%
        const int64_t max_integral  = (ki_q10 > 0)
            ? (max_adj * 512LL) / static_cast<int64_t>(ki_q10)
            : 0;

        bool is_outlier = false;
        int64_t e = err_ns;
        if (e > outlier_limit) {
            e = outlier_limit;
            is_outlier = true;
        } else if (e < -outlier_limit) {
            e = -outlier_limit;
            is_outlier = true;
        }
        last_error_ns = e;
        if (is_outlier) ++outlier_count;

        const int64_t p_term = -(e * static_cast<int64_t>(kp_q10)) / 1024LL;
        int64_t next_integral = integral_ns;
        if (!is_outlier) {
            next_integral += e;
            if (next_integral >  max_integral) next_integral =  max_integral;
            if (next_integral < -max_integral) next_integral = -max_integral;
        }
        const int64_t i_term = -(next_integral * static_cast<int64_t>(ki_q10)) / 1024LL;
        int64_t out = p_term + i_term;

        // Conditional integration anti-windup when slew-clamped.
        if (out > max_adj) {
            out = max_adj;
            if (e > 0) integral_ns = next_integral;
        } else if (out < -max_adj) {
            out = -max_adj;
            if (e < 0) integral_ns = next_integral;
        } else {
            integral_ns = next_integral;
        }

        last_adj_ns = static_cast<int32_t>(out);
        return last_adj_ns;
    }

    // Compute wrapped modular phase error from a 64-bit FRMW reference clock
    // timestamp (ESC 0x0910) relative to `target_phase_ns` (mod period_ns)
    // and advance the PI servo.
    int32_t step_ref_clock(uint64_t ref_time_ns, uint64_t period_ns,
                           uint64_t target_phase_ns = 0) noexcept {
        if (period_ns == 0) return 0;
        const int64_t mod  = static_cast<int64_t>(ref_time_ns % period_ns);
        const int64_t tgt  = static_cast<int64_t>(target_phase_ns % period_ns);
        int64_t err = mod - tgt;
        const int64_t half = static_cast<int64_t>(period_ns / 2u);
        if (err > half)   err -= static_cast<int64_t>(period_ns);
        if (err <= -half) err += static_cast<int64_t>(period_ns);
        return step_error(err, period_ns);
    }
};

struct Stats {
    std::atomic<uint64_t> cycles{0};
    std::atomic<uint64_t> tx_frames{0};
    std::atomic<uint64_t> rx_frames{0};
    std::atomic<uint64_t> cycle_deadline_miss{0};
    std::atomic<uint64_t> late_release{0};  // started beyond the entire cycle
    std::atomic<uint64_t> long_cycle{0};    // elapsed work exceeded a full period
    std::atomic<uint32_t> overrun_trips{0};
    std::atomic<uint32_t> discovered{0};   // last discovery WKC
    std::atomic<uint32_t> esm_timeouts{0};
    std::atomic<uint32_t> sdo_tx{0};
    std::atomic<uint32_t> deadline_trips{0}; // all fault latch transitions, including E-stop

    // Distributed Clocks drift & FRMW/PI servo telemetry — populated by the
    // cyclic FRMW (0x0910) reference-clock distribution + periodic ESC 0x092C
    // (System Time Difference) sampler in run_loop.
    std::atomic<uint32_t> dc_sync_samples{0};
    std::atomic<uint64_t> dc_drift_max_ns{0};
    std::atomic<uint32_t> dc_sync_trips{0};
    std::atomic<int32_t>  dc_pi_adj_ns{0};    // last PI wakeup trim (ns)
    std::atomic<int32_t>  dc_sys_diff_ns{0};  // last ESC 0x092C signed diff (ns)
    std::atomic<uint16_t> dc_frmw_wkc{0};     // last FRMW (0x0910) WKC

    // LRW Working Counter (WKC) & AL error telemetry.
    std::atomic<uint64_t> lrw_wkc_mismatch{0};
    std::atomic<uint16_t> lrw_last_wkc{0};
    std::atomic<uint16_t> lrw_expected_wkc{0};
    std::atomic<uint32_t> al_error_events{0};
};

class Master {
public:
    Master(int id, uint32_t period_us) noexcept
        : id_(id), nic_idx_(id),
          period_us_(is_valid_cycle_us(period_us) ? period_us : DEFAULT_CYCLE_US) {}

    int id() const noexcept { return id_; }
    int nic_idx() const noexcept { return nic_idx_; }
    void set_nic_index(int nic_idx) noexcept { nic_idx_ = nic_idx; }
    uint32_t period_us() const noexcept { return period_us_.load(std::memory_order_relaxed); }
    // Reconfigure master cyclic period (e.g. 250 us or 500 us / 0.5 ms).
    // Rejects any value < 250 us or not divisible by 250 us. Also updates
    // the matching diag::rt JitterTracker nominal period.
    [[nodiscard]] bool set_period_us(uint32_t us) noexcept;
    State state() const noexcept { return state_.load(std::memory_order_acquire); }
    const Stats& stats() const noexcept { return stats_; }

    // Scheduler entry-point — `arg` is `Master*`. Never returns.
    static void thread_entry(void* arg);

    void dump_status(kernel::hal::UARTDriverOps* uart) const;
    void dump_slaves(kernel::hal::UARTDriverOps* uart) const;

    // Public so pdo.cpp can drive SDO writes without circular coupling.
    [[nodiscard]] bool send_sdo_download(uint16_t station_addr, uint16_t index, uint8_t sub,
                                         const uint8_t* data, uint8_t len_bytes) noexcept;

    // Tier 3b. Tracked SDO download — fires the same expedited download
    // frame send_sdo_download does, but additionally records the {station,
    // index, sub} so the cycle's mailbox-RX path can recognise the
    // slave's CoE confirm (cmd 0x60) or abort (cmd 0x80) response and
    // update the caller's completion_state atomic. {0=pending, 1=done,
    // 2=error/abort/timeout}. Single-slot — concurrent calls return
    // false until the in-flight download completes. timeout_us bounds
    // the wait; on expiry, completion_state goes to 2 and abort_code
    // (if non-null) gets 0. Most call sites that care about the SDO
    // landing (set_torque_limit, arm_post_homing_limits) should use
    // this rather than the fire-and-forget send_sdo_download.
    [[nodiscard]] bool send_sdo_download_tracked(
        uint16_t station_addr, uint16_t index, uint8_t sub,
        const uint8_t* data, uint8_t len_bytes,
        std::atomic<uint8_t>* completion_state,
        uint32_t* abort_code,
        uint32_t timeout_us) noexcept;

    // An SDO write that waits until the drive has confirmed it, and asks again if
    // there is no answer. The drive's mailbox holds one request, so writes sent
    // back to back get lost without a trace: whatever has to arrive goes through
    // this. False = refused (`abort_code` says why) or never answered (0). Blocks;
    // not for the cyclic thread or a panel handler.
    [[nodiscard]] bool download_sdo(uint16_t station_addr, uint16_t index, uint8_t sub,
                                    const uint8_t* data, uint8_t len_bytes,
                                    uint32_t* abort_code = nullptr) noexcept;

    // Task 1.2 — blocking SDO upload (expedited only, ≤ 4 bytes). Sends an
    // "initiate upload request" into SM0 and polls SM1 via FPRD every cycle
    // until either the response arrives (returns true, fills `out`/`out_bytes`)
    // or `timeout_us` elapses (returns false; `abort_code` contains the slave's
    // SDO abort code when non-zero, 0 on plain timeout).
    //
    // Thread-safety: one upload in flight per Master. A caller on another
    // thread waits its turn, for `timeout_us` at most; then its own read has
    // `timeout_us` again.
    [[nodiscard]] bool upload_sdo(uint16_t station_addr, uint16_t index, uint8_t sub,
                                  uint8_t out[4], uint8_t* out_bytes,
                                  uint32_t timeout_us,
                                  uint32_t* abort_code = nullptr) noexcept;

    // Non-blocking upload pair. `upload_sdo_start` returns immediately:
    // true if the request was accepted (one upload in flight per master,
    // same single-slot constraint as `upload_sdo`), false if another
    // transfer is already pending. The caller then polls
    // `upload_sdo_poll` from any thread:
    //   1  = transfer complete (out / out_bytes filled)
    //  -1  = transfer failed (timeout, SDO abort, malformed reply)
    //   0  = still pending — caller is free to do other work
    // Used by callers that want to fire a probe and not block the calling
    // core's scheduler — e.g. boot-time bus_config can issue an SDO read
    // and continue advancing the ESM walker on subsequent cycles instead
    // of stalling the whole bring-up on a single cycle's worth of
    // mailbox round-trip.
    [[nodiscard]] bool upload_sdo_start(uint16_t station_addr, uint16_t index, uint8_t sub,
                                        uint32_t timeout_us) noexcept;
    [[nodiscard]] int  upload_sdo_poll(uint8_t out[4], uint8_t* out_bytes,
                                        uint32_t* abort_code = nullptr) noexcept;

    // Tier 3a: per-slave-parallel-ish queue. Callers submit a complete
    // request (station / index / sub / caller-owned 4-byte result + bytes
    // out + completion_state out) and walk away. The master cycle drains
    // requests one at a time (single mailbox, but no caller-side
    // serialisation), and updates the caller's state atomic when each
    // completes. Boot-time bus_config can fire 8 servos × 5 SDOs upfront
    // and finish in ~5 cycles instead of 40 round-trip-blocking calls.
    // Pending: 0 (queued/in-flight), Done: 1, Error: 2.
    struct SdoRequest {
        uint16_t station        = 0;
        uint16_t index          = 0;
        uint8_t  sub            = 0;
        uint32_t timeout_us     = 0;
        uint8_t* out_data       = nullptr;       // 4 bytes
        uint8_t* out_bytes      = nullptr;
        uint32_t* abort_code    = nullptr;       // nullable
        std::atomic<uint8_t>* completion_state = nullptr; // 0/1/2
    };
    [[nodiscard]] bool enqueue_sdo_upload(const SdoRequest& req) noexcept;
    [[nodiscard]] size_t sdo_queue_depth() const noexcept;

    // Task 1.2 follow-up — segmented SDO upload. Covers responses
    // larger than the 4-byte expedited window: 0x1008 device name,
    // 0x100A firmware version, 0x10F3:6..55 diag-history entries, etc.
    // Returns the number of bytes actually received (clamped to `cap`).
    // `cap` must be >= 16. On SDO abort, returns 0 and fills abort_code.
    // Thread-safety: same single-slot constraint as `upload_sdo`.
    [[nodiscard]] size_t upload_sdo_segmented(uint16_t station_addr,
                                              uint16_t index, uint8_t sub,
                                              uint8_t* out, size_t cap,
                                              uint32_t timeout_us,
                                              uint32_t* abort_code = nullptr) noexcept;

    // Task 1.3 — read the drive's CiA-301 identity object (0x1018:1/2/3).
    // Returns true iff every read succeeded and the values match the caller's
    // expectations (pass 0 to skip a field). On success the 0x1018:4 serial is
    // also uploaded and stored in `out_serial` for logging. Primary purpose:
    // refuse to bring a drive to SafeOp if its {VID, PID, Rev} don't match
    // the TSV fingerprint, catching wiring errors and revision drift.
    [[nodiscard]] bool probe_slave_identity(uint16_t station_addr,
                                            uint32_t expect_vendor,   // 0 = accept any
                                            uint32_t expect_product,  // 0 = accept any
                                            uint32_t expect_revision, // 0 = accept any
                                            uint32_t* out_vendor   = nullptr,
                                            uint32_t* out_product  = nullptr,
                                            uint32_t* out_revision = nullptr,
                                            uint32_t* out_serial   = nullptr) noexcept;

    // Task 1.4 — read the position-encoder resolution object (0x608F:1/2).
    // `out_counts_per_rev = increments / motor_revs`. Returns false iff
    // either sub-index read fails or motor_revs is zero (bogus device).
    [[nodiscard]] bool probe_encoder_resolution(uint16_t station_addr,
                                                uint32_t* out_increments,
                                                uint32_t* out_motor_revs,
                                                uint32_t* out_counts_per_rev) noexcept;

    // Task 2.1 — enumerate the drive's supported homing methods (OD 0x60E3).
    // Sub 0 is the count; subs 1..count each publish one method number.
    // Fills `out_methods[0..min(count, max)-1]` and `*out_count`. Returns
    // true iff subindex 0 and every listed entry read back successfully.
    // Methods can be negative (Teknic's -1/-2 hardstop variants) in
    // addition to the CiA-402 standard 1..35 range.
    [[nodiscard]] bool probe_homing_methods(uint16_t station_addr,
                                            int8_t* out_methods, uint8_t max,
                                            uint8_t* out_count) noexcept;

    // Force every slave on the bus back to AL=Init via one broadcast
    // FPWR on AL_CTRL. Intended for emergency / hot-swap bring-down —
    // the cyclic loop will notice the state mismatch and eventually
    // walk the ESM back up through PreOp/SafeOp. Returns the number of
    // bytes on the wire (1 datagram).
    [[nodiscard]] size_t broadcast_init_state() noexcept;

    // Task: SM watchdog. Write the ESC SM watchdog registers so the
    // slave aborts its state if the master stops sending PDOs for
    // `timeout_ms`. Conservative default (100 ms) per PLAN.md "still
    // open". Four registers:
    //   0x0400 (u16) watchdog divider (base: 40 ns ticks)
    //   0x0410 (u16) watchdog time process data  (in divider units)
    //   0x0420 (u16) watchdog time SM            (in divider units)
    // For a 100 ms timeout at a 100 µs divider (2500 ticks), both
    // counters = 1000. Returns how many of the three registers the slave has
    // acknowledged; blocks.
    [[nodiscard]] size_t configure_sm_watchdog(uint16_t station_addr,
                                               uint16_t timeout_ms) noexcept;

    // Task 3.3 — arm Distributed Clocks SYNC0 on `station_addr`. Writes:
    //   0x09A0 (u32, ns): SYNC0 cycle time (usually = master period)
    //   0x09A4 (u32, ns): SYNC0 start time offset relative to current DC
    //                      system time, includes the shift margin
    //   0x09A8 (u32, ns): SYNC1 cycle time (0 = disabled)
    //   0x0980 (u16):     DC Sync Activate — AssignActivate from ESI
    //                      (0x0300 for ClearPath-EC DC-Sync OpMode)
    // Returns how many of the four the slave has acknowledged; blocks.
    [[nodiscard]] size_t configure_dc_sync0(uint16_t station_addr,
                                            uint16_t assign_activate,
                                            uint32_t sync0_cycle_time_ns,
                                            uint32_t shift_time_ns) noexcept;

    // Drive-side homing (CiA-402 mode 6), one drive at a time per master.
    //
    // homing_start() only takes the request; service_homing() on the cyclic
    // thread does the work: claim the drive (cia402::Drive::homing), write the
    // plan and wait for the drive to confirm every value, switch to Homing
    // mode, hold the start bit in the cyclic controlword until the drive
    // reports the result, wait for standstill, switch back to CSP, and give the
    // drive back once it confirms CSP with the target at its actual position.
    // Every way out goes through the last three steps. The drive must already
    // be enabled.
    //
    // homing_poll() returns the result, which is Attained only when the drive is
    // back in CSP. homing_cancel() may be called from any thread; the start bit
    // is gone from the next frame. homing_busy() stays true until the drive has
    // been given back. A bus trip, a drive fault, the door interlock and
    // `timeout_ms` end the sequence without the caller's help.
    // `hardstop_torque_permille` 0 keeps the drive's own setting.
    enum class HomingState : uint8_t { Idle, Running, Attained, Failed, Cancelled };
    [[nodiscard]] bool homing_start(uint16_t station_addr, int8_t method,
                                    uint32_t fast_speed_cps, uint32_t slow_speed_cps,
                                    uint32_t accel_cps2, int32_t offset_counts,
                                    uint16_t hardstop_torque_permille,
                                    uint32_t timeout_ms) noexcept;
    HomingState homing_poll() const noexcept {
        return homing_state_.load(std::memory_order_acquire);
    }
    void homing_cancel() noexcept;
    bool homing_busy() const noexcept { return homing_busy_.load(std::memory_order_acquire); }
    // Why the last homing_start() was refused or how the last run ended.
    const char* homing_message() const noexcept {
        return homing_message_.load(std::memory_order_acquire);
    }

    // The same, blocking the calling thread (CLI use).
    [[nodiscard]] bool run_homing_sequence(uint16_t station_addr,
                                           int8_t   method,
                                           uint32_t fast_speed_cps,
                                           uint32_t slow_speed_cps,
                                           uint32_t accel_cps2,
                                           int32_t  offset_counts,
                                           uint16_t hardstop_torque_permille,
                                           uint32_t timeout_ms) noexcept;

#if MINIOS_FAKE_SLAVE
    // One bus cycle over `net` without the run_loop() thread, for tests that
    // must not depend on the emulator's timing.
    void test_cycle(kernel::hal::net::NetworkDriverOps& net) noexcept;
    void test_timing(uint64_t start, uint64_t finish, uint64_t cycles) noexcept {
        record_cycle_timing(0, start, finish, 250'000, cycles);
    }
#endif
#if defined(__wasm__)
    void sim_cycle() noexcept;
#endif

    // Task 2.4 — apply the software position limits 0x607D:1/2 *after*
    // homing completes. `neg_limit` and `pos_limit` are in axis counts.
    // Intended use: `run_homing_sequence` completes (Homing Attained),
    // operator then calls this to gate the travel envelope. Calling
    // before homing is permitted but the drive will typically apply the
    // limits relative to an un-anchored reference, which can trap the
    // axis at power-on — don't.
    // Motion units to encoder counts of the drive at `station_addr`.
    uint32_t to_drive_counts(uint16_t station_addr, int32_t units) const noexcept;
    [[nodiscard]] size_t push_software_limits(uint16_t station_addr,
                                              int32_t neg_limit,
                                              int32_t pos_limit) noexcept;

    // Task 2.2 — push the plan's SDO-backed parameters to the drive. Writes
    // 0x6098 method / 0x6099:1 fast / 0x6099:2 slow / 0x609A accel /
    // 0x607C offset / 0x216B hardstop torque max. Fire-and-forget (same
    // contract as `send_sdo_download`); returns the count of frames that
    // were successfully queued.
    [[nodiscard]] size_t push_homing_params(uint16_t station_addr,
                                            int8_t   method,
                                            uint32_t fast_speed_cps,
                                            uint32_t slow_speed_cps,
                                            uint32_t accel_cps2,
                                            int32_t  offset_counts,
                                            uint16_t hardstop_torque_permille) noexcept;

    size_t slave_count() const noexcept { return slave_count_; }

    // Per-slave accessors so upper layers (motion kernel) can pin a
    // `cia402::Drive*` into their per-axis state at wiring time. Index
    // range is [0, MAX_SLAVES); callers should compare against
    // slave_count() when iterating live slaves, but may hook ahead of
    // discovery (the slot exists from construction).
    SlaveInfo&       slave(size_t i) noexcept       { return slaves_[i]; }
    const SlaveInfo& slave(size_t i) const noexcept { return slaves_[i]; }

    // PLAN 1.1 + 1.3 gate: the ESM holds the bus at PreOp until this flag
    // is set. External code (the bus_config helper) probes each slave's
    // identity + pushes the per-mode PDO map, and only then allows the
    // transition to SafeOp. Default is `false` so wiring errors are
    // caught before the drive touches torque.
    void allow_safeop(bool ok) noexcept { allow_safeop_.store(ok, std::memory_order_release); }
    bool allow_safeop_set() const noexcept { return allow_safeop_.load(std::memory_order_acquire); }

    // Deadline-miss safety latch. After CONSECUTIVE_MISS_THRESHOLD cycles
    // overrun back-to-back, the master commands every CiA-402 servo on the
    // bus to QuickStopActive (controlword = CW_CMD_QUICK_STOP). The fault is
    // latched — motion observes it via is_deadline_faulted() and walks the
    // axes through their fault-reaction stop. Operator must explicitly
    // acknowledge via clear_deadline_fault() (e.g. CLI `ec_clear_fault`).
    static constexpr uint32_t CONSECUTIVE_MISS_THRESHOLD = 2;
    // Number of cycles after master start during which deadline misses
    // do NOT count toward the trip threshold. ~50 ms at 250 µs per
    // cycle covers the cold-start surge (virtio-gpu init, hmi DHCP,
    // framebuffer clear, etc) without leaving operators with a
    // pre-faulted machine on every boot.
    static constexpr uint32_t BOOT_GRACE_CYCLES = 200;
#if MINIOS_FAKE_SLAVE
    // Emulation only: an emulated core cannot keep 250 us and its slave answers
    // late, so `test cycle` lets neither trip the bus while it runs programs.
    void waive_timing([[maybe_unused]] bool on) noexcept {
#if !MINIOS_TEST_WIRE
        // The functional CI build has a guest-clocked link. Keep both
        // watchdogs enabled even for the mailbox and program tests.
        timing_waived_.store(on, std::memory_order_relaxed);
#endif
    }
#endif
    bool is_deadline_faulted() const noexcept {
        return deadline_fault_.load(std::memory_order_acquire);
    }
    void clear_deadline_fault() noexcept {
        consecutive_misses_.store(0, std::memory_order_relaxed);
        deadline_fault_.store(false, std::memory_order_release);
    }
    // Undo the QuickStop that trip_fault() commanded. Clearing the latches
    // does not do this, so only an operator RESET lets the drives back on,
    // and then only those motion asks for (cia402::Drive::enable).
    void rearm_drives() noexcept { drives_parked_.store(false, std::memory_order_release); }
    bool drives_parked() const noexcept {
        return drives_parked_.load(std::memory_order_acquire) || is_deadline_faulted();
    }
    // Operator-initiated trip — broadcast QuickStop to every CiA-402 servo
    // and latch the same fault as a deadline miss. Reason string is logged
    // via early_uart_puts. Idempotent: a second call while latched re-logs
    // but does not double-broadcast.
    void trip_fault(const char* reason) noexcept;

    // DC-sync drift fault latch. Mirrors the deadline-fault contract: the
    // cyclic loop polls one DC-enabled slave's ESC reg 0x0920 (SYNC0
    // actual time) every dc_drift_check_period_us_; if the drift between
    // consecutive samples for the SAME slave exceeds dc_drift_threshold_ns_
    // for CONSECUTIVE_DRIFT_THRESHOLD samples in a row, trip_fault fires.
    // 100 ms cadence amortises the blocking ESC read (one per cycle, not
    // per slave) while still detecting drift within ~300 ms. 5 µs threshold
    // is tight enough to catch real DC slope error but wide enough to
    // absorb single-cycle scheduler jitter on the master side.
    static constexpr uint32_t CONSECUTIVE_DRIFT_THRESHOLD = 3;
    static constexpr uint32_t CONSECUTIVE_WKC_MISS_THRESHOLD = 5;
    // Process-data frames in a row without any reply (cable pulled, bus dead)
    // that trip the same latch. 2 ms at 250 us.
    static constexpr uint32_t LRW_SILENCE_THRESHOLD = 8;
    bool is_dc_sync_faulted() const noexcept {
        return dc_sync_fault_.load(std::memory_order_acquire);
    }
    void clear_dc_sync_fault() noexcept {
        consecutive_drift_misses_.store(0, std::memory_order_relaxed);
        dc_sync_fault_.store(false, std::memory_order_release);
    }
    int64_t last_dc_drift_ns() const noexcept {
        return last_dc_drift_ns_.load(std::memory_order_acquire);
    }
    uint16_t ref_clock_station() const noexcept {
        return ref_clock_station_.load(std::memory_order_acquire);
    }
    // Compute the expected ETG.1000 LRW WKC across all enrolled slaves:
    // +3 for RW slave (rx>0 && tx>0), +2 for write-only, +1 for read-only.
    uint16_t compute_expected_lrw_wkc() const noexcept;

    // Cycle-latency telemetry. `cycle` measures whole-iteration duration;
    // the sub-histograms split it into the send-probe / ESM / LRW / wait
    // phases so you can see where budget goes.
    const diag::LatencyHistogram& hist_cycle()  const noexcept { return hist_cycle_; }
    const diag::LatencyHistogram& hist_probe()  const noexcept { return hist_probe_; }
    const diag::LatencyHistogram& hist_esm()    const noexcept { return hist_esm_; }
    const diag::LatencyHistogram& hist_lrw()    const noexcept { return hist_lrw_; }
    const diag::LatencyHistogram& hist_wait()   const noexcept { return hist_wait_; }

    // Snapshot epoch — bumped once at the top of every run_loop iteration
    // (master.cpp:1178) before any per-cycle write. Operator-side readers
    // (operator_api::ethercat_snapshot) wrap their multi-field copy in a
    // bounded retry: read epoch, copy fields, re-read epoch. If the epoch
    // moved, the master ticked a cycle mid-copy and the snapshot is torn —
    // retry. With a 250 µs cycle and ~20 atomic loads per snapshot the
    // typical case is a single-shot success; the retry budget is the
    // safety net for the unlucky overlap.
    uint32_t snapshot_epoch() const noexcept {
        return snapshot_epoch_.load(std::memory_order_acquire);
    }

private:
    int id_;
    int nic_idx_;
    std::atomic<uint32_t> period_us_;
    std::atomic<State> state_{State::Init};
    std::atomic<uint32_t> snapshot_epoch_{0};
    Stats stats_;
    kernel::hal::net::NetworkDriverOps* net_ = nullptr;
    // Serialises concurrent send_packet() calls between the RT cyclic loop
    // (core 2) and non-cyclic helpers (bus_config/cli/motion on core 0/1).
    // Never acquired from IRQ context.
    mutable kernel::core::Spinlock tx_lock_;

    // Homing. A caller fills the plan and sets homing_busy_; from then on the
    // cyclic thread owns everything that is not atomic, until it clears it.
    enum class HomingStep : uint8_t {
        Claim, Params, EnterMode, ConfirmMode, Search, Standstill, LeaveMode, ConfirmCsp
    };
    struct HomingRequest {
        size_t   slot = 0;
        int8_t   method = 0;
        uint32_t fast_cps = 0, slow_cps = 0, accel_cps2 = 0;
        int32_t  offset_counts = 0;
        uint16_t torque_permille = 0;
    };
    kernel::core::Spinlock   homing_lock_;            // between callers of homing_start()
    std::atomic<HomingState> homing_state_{HomingState::Idle};
    std::atomic<bool>        homing_busy_{false};
    std::atomic<bool>        homing_cancel_{false};
    std::atomic<bool>        homing_reported_{false}; // the run has its result
    std::atomic<const char*> homing_message_{""};
    HomingRequest homing_req_{};
    HomingStep    homing_step_          = HomingStep::Claim;
    bool          homing_ok_            = false;      // the drive reported success
    uint8_t       homing_param_         = 0;
    uint64_t      homing_deadline_us_   = 0;          // whole sequence
    uint64_t      homing_step_us_       = 0;          // when this step began
    uint32_t      homing_step_cycles_   = 0;
    int32_t       homing_rest_pos_      = 0;
    uint64_t      homing_rest_us_       = 0;
    int32_t       homing_hold_          = 0;          // target after the search
    bool          homing_done_low_      = false;      // status bits 12 / 13 seen
    bool          homing_error_low_     = false;      //   clear since the start bit
    bool          homing_write_sent_    = false;
    uint8_t       homing_write_tries_   = 0;
    bool          homing_read_sent_     = false;
    std::atomic<uint8_t> homing_write_state_{0};
    uint32_t      homing_write_abort_   = 0;

    void service_homing() noexcept;
    void homing_enter(HomingStep step) noexcept;
    void homing_leave(HomingState result, const char* message) noexcept;
    void homing_publish(HomingState result, const char* message) noexcept;
    int  homing_write(uint16_t index, uint8_t sub, uint32_t value, uint8_t bytes) noexcept;
    int  homing_mode_is(cia402::Mode mode) noexcept;
    bool homing_still(int32_t pos, int32_t tolerance) noexcept;

    std::array<SlaveInfo, MAX_SLAVES> slaves_{};
    size_t slave_count_ = 0;

    // Process-data image exchanged via LRW when we're in OP. Cache-line
    // aligned so the per-cycle pack/unpack in cycle_lrw doesn't read
    // across a cache line on the first slave's slot, which would cost a
    // miss at the top of every cycle.
    alignas(64) std::array<uint8_t, PDO_BUF_BYTES> pdo_buf_{};

    // Pre-allocated TX scratch — one Ethernet MTU. Previously each run_loop
    // phase (ESM write, ESM poll, cycle_lrw) did `uint8_t frame[1514]` on the
    // stack. At 200 µs cycles that was 4.5 KB stack churn + three memsets per
    // iteration. Reused in place here, one per Master.
    alignas(64) std::array<uint8_t, 1514> tx_scratch_{};

    // ESM transition tracking.
    EsmPhase esm_phase_ = EsmPhase::Idle;
    uint8_t  esm_target_ = AL_INIT;
    uint8_t  esm_retries_ = 0;
    std::atomic<bool> allow_safeop_{false};
    uint64_t esm_deadline_us_ = 0;
    std::atomic<uint8_t> sdo_counter_{1};
    std::atomic<uint8_t> dgram_idx_{0};

    // Deadline-trip & WKC-mismatch latch state.
    std::atomic<uint32_t> consecutive_misses_{0};
    uint32_t consecutive_wkc_misses_ = 0;
    uint32_t pdo_frame_ = 0;       // numbers the process data frames, never 0
    uint32_t lrw_unanswered_ = 0;             // cyclic thread
    // Quick stop for every drive, including ones discovered later.
    std::atomic<bool> drives_parked_{false};
    void check_bus_silence() noexcept;
    std::atomic<bool> timing_waived_{false};   // set only by waive_timing()
    std::atomic<bool> deadline_fault_{false};

    // DC-sync drift sampler state. last_sample_us_ gates how often we pay
    // the cost of a blocking ESC read; dc_round_robin_idx_ ensures only one
    // slave per sampling tick gets read, so a 64-slave bus still finishes
    // each read inside the 250 µs cycle budget. Threshold + cadence are
    // tunable here without touching the run_loop hook.
    static constexpr uint32_t DC_DRIFT_CHECK_PERIOD_US = 100000; // 100 ms
    static constexpr uint64_t DC_DRIFT_THRESHOLD_NS    = 5000;   // 5 µs
    uint32_t dc_drift_check_period_us_ = DC_DRIFT_CHECK_PERIOD_US;
    uint64_t dc_drift_threshold_ns_    = DC_DRIFT_THRESHOLD_NS;
    std::atomic<uint32_t> consecutive_drift_misses_{0};
    std::atomic<bool>    dc_sync_fault_{false};
    uint64_t             last_dc_sample_us_    = 0;
    std::atomic<int64_t> last_dc_drift_ns_{0};
    size_t               dc_round_robin_idx_   = 0;
    // ETG.1000 DC reference clock station (first DC-capable slave) & PI servo.
    std::atomic<uint16_t> ref_clock_station_{0};
    DcPiServo             dc_pi_servo_{};
    std::atomic<int32_t>  dc_pi_pending_adj_ns_{0};
    std::atomic<bool>     dc_pi_reset_req_{false};

    // --- SDO upload state (task 1.2 + segmented follow-up) ----------------
    // Linear state machine driving a single mailbox exchange at a time.
    // `Pending` waits for the initiate-upload response; the handler can
    // either flip straight to `Done` (expedited) or advance to
    // `FetchSegment` (segmented) which loops sending segment requests
    // + polling until a `c=1` segment response lands. All collected
    // bytes land in `upload_result_` (capped at `UPLOAD_RESULT_CAP`).
    //
    // `alignas(64)` isolates the upload-transfer state from the ESM
    // control flags above — the caller (CLI thread, core 0) polls
    // `upload_state_` while the producer (ec_a, core 2) writes to it
    // from handle_rx_frame. Without this, `allow_safeop_` + the
    // upload atomics share a cache line and each SDO round-trip
    // ping-pongs the line between cores. Measurable on 2+ slaves.
    enum class UploadState : uint8_t {
        Idle = 0, Pending, FetchSegment, Done, Error
    };
    static constexpr size_t UPLOAD_RESULT_CAP = 256;
    alignas(64) std::atomic<UploadState> upload_state_{UploadState::Idle};
    std::atomic<bool>        upload_busy_{false};
    [[nodiscard]] bool claim_upload(uint32_t timeout_us) noexcept;
    uint16_t upload_station_ = 0;
    uint16_t upload_index_   = 0;
    uint8_t  upload_sub_     = 0;
    uint8_t  upload_result_[UPLOAD_RESULT_CAP]{};
    uint16_t upload_result_bytes_     = 0;
    uint16_t upload_total_expected_   = 0; // from initiate-upload response
    uint32_t upload_abort_code_       = 0;
    uint64_t upload_deadline_us_      = 0;
    bool     upload_segment_toggle_   = false; // toggled 0/1 per segment request
    bool     upload_segment_request_inflight_ = false;

    // Tier 3a — request queue. Single producer (caller), single
    // consumer (master cycle). When upload_state_ idle, the cycle pulls
    // the head request, kicks the existing single-slot machine, and
    // copies the result into the caller's `out_*` slots when done.
    static constexpr size_t SDO_QUEUE_DEPTH = 8;
    std::array<SdoRequest, SDO_QUEUE_DEPTH> sdo_queue_{};
    std::atomic<size_t>     sdo_queue_head_{0};   // next read
    std::atomic<size_t>     sdo_queue_tail_{0};   // next write
    SdoRequest              sdo_active_request_{};
    bool                    sdo_request_in_flight_ = false;
    void service_sdo_queue() noexcept;

    // Tier 3b — download tracker. Single-slot, two-phase publication:
    //   1. Caller CAS-claims `dl_busy_` (false -> true).
    //   2. Caller fills station/index/sub/completion/abort/deadline and sends
    //      the SDO download frame.
    //   3. Caller release-stores `dl_armed_ = true`.
    // `service_sdo_download` and `on_sdo_download_response` acquire-load
    // `dl_armed_` so they never observe a half-populated slot or stale
    // deadline. On completion/timeout, `dl_armed_` is cleared before `dl_busy_`.
    std::atomic<bool>       dl_busy_{false};
    std::atomic<bool>       dl_armed_{false};
    uint16_t                dl_station_     = 0;
    uint16_t                dl_index_       = 0;
    uint8_t                 dl_sub_         = 0;
    uint64_t                dl_deadline_us_ = 0;
    std::atomic<uint8_t>*   dl_completion_  = nullptr;
    uint32_t*               dl_abort_code_  = nullptr;
    void service_sdo_download() noexcept;
    void finish_sdo_download(uint8_t result, uint32_t abort_code) noexcept;
    [[nodiscard]] bool on_sdo_download_response(uint16_t station, uint8_t cmd,
                                                uint16_t index, uint8_t sub,
                                                uint32_t abort_code) noexcept;
    uint8_t  next_dgram_idx() noexcept;
    uint8_t  next_sdo_counter() noexcept;
    uint16_t sm1_mbox_in_for(uint16_t station) const noexcept;

    // --- Blocking ESC register access ---------------------------------------
    // One read or write at a time; `esc_write_` says which.
    enum class EscReadState : uint8_t {
        Idle = 0, Pending, Done, Error
    };
    std::atomic<EscReadState> esc_read_state_{EscReadState::Idle};
    std::atomic<bool>         esc_read_busy_{false};
    uint16_t esc_read_station_ = 0;
    uint16_t esc_read_reg_     = 0;
    uint8_t  esc_read_len_     = 0;
    uint8_t  esc_read_buf_[8]{};
    bool     esc_write_        = false;
    uint64_t esc_read_deadline_us_ = 0;

    // Non-blocking ESC-read primitives. begin_esc_read claims the single
    // in-flight slot (CAS) and arms a Pending request without spinning;
    // poll_esc_read returns 1=done (copies out), -1=error/timeout, 0=pending.
    // read_esc_register is the blocking wrapper (begin + spin-poll) for
    // callers NOT on the 250us cyclic thread (e.g. bus-config). The cyclic
    // DC-drift sampler uses begin/poll across cycles instead so it never
    // blocks the cycle waiting on its own RX drain.
    [[nodiscard]] bool begin_esc_read(uint16_t station, uint16_t reg,
                                      uint8_t len, uint32_t timeout_us,
                                      const uint8_t* write = nullptr) noexcept;
    int poll_esc_read(uint8_t* out, uint8_t len) noexcept;
    static constexpr uint32_t ESC_ANSWER_US = 2'000'000;
    [[nodiscard]] bool write_esc_register(uint16_t station, uint16_t reg,
                                          const uint8_t* data, uint8_t len) noexcept;
    [[nodiscard]] bool esc_access(uint16_t station, uint16_t reg, uint8_t* out,
                                  const uint8_t* write, uint8_t len, uint32_t timeout_us) noexcept;

    // service_dc_drift's cross-cycle state for its non-blocking ESC read.
    bool   dc_sample_in_flight_ = false;
    size_t dc_sample_idx_       = 0;

    [[nodiscard]] bool read_esc_register(uint16_t station_addr,
                                         uint16_t reg,
                                         uint8_t* out, uint8_t len,
                                         uint32_t timeout_us) noexcept;

    // Latency histograms (mutable because run_loop records through const APIs).
    mutable diag::LatencyHistogram hist_cycle_;
    mutable diag::LatencyHistogram hist_probe_;
    mutable diag::LatencyHistogram hist_esm_;
    mutable diag::LatencyHistogram hist_lrw_;
    mutable diag::LatencyHistogram hist_wait_;

    void run_loop();
    // Start of every cycle: bumps the epoch and notes drives that went quiet.
    void begin_cycle() noexcept;
    void cycle_bus() noexcept;   // everything one cycle puts on the wire
    void advance_state();
    void step_esm();
    void discover_slaves();
    void cycle_lrw();
    void record_cycle_timing(uint64_t release, uint64_t start, uint64_t finish,
                             uint64_t deadline, uint64_t cycles) noexcept;
    void service_dc_drift() noexcept;
    void service_sdo_upload() noexcept;  // task 1.2 cycle-loop hook
    void service_esc_read() noexcept;
    bool send_frame(const uint8_t* buf, size_t len) noexcept;
    uint64_t now_us() const noexcept;

    // Per-frame RX handler invoked by the NIC poll-RX path.
    void handle_rx_frame(const uint8_t* data, size_t len) noexcept;

    // C-style adapter so NetworkDriverOps::PacketReceivedCallback (`int, const
    // uint8_t*, size_t, void*`) can dispatch into a Master instance.
    static void rx_trampoline(int if_idx, const uint8_t* data, size_t len,
                              void* ctx) noexcept;
};

// Two masters, one per NIC. Declared here, defined in master.cpp.
extern Master g_master_a;
extern Master g_master_b;

} // namespace ethercat

#endif
