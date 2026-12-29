// SPDX-License-Identifier: MIT OR Apache-2.0
// In-kernel fake EtherCAT slave ("FakeIO") for loopback testing without an
// external simulator. Owns the configured EtherCAT-B NIC, runs on core 3 in place of ec_b when
// MINIOS_FAKE_SLAVE=1. Parses transit frames, rewrites WKC + read data in
// place, and re-transmits the frame back out the same NIC — exactly what a
// real EtherCAT slave does electrically as the frame passes through it.
//
// Capabilities (per spec doc):
//   - Station address 0x1001, vendor 0xDEADBEEF, product 0x00000001.
//   - 16 DI / 16 DO bits.
//   - 16 unipolar (0..10 V) and 16 bipolar (-10..+10 V) analogue channels.
//   - TxPDO 66 B (DI bitmap + 16×u16 uni + 16×u16 bip).
//   - RxPDO  2 B (DO bitmap).
//
// Process-data image (slave-side register addresses):
//   0x0F00..0x0F01   RxPDO (DO bitmap, master writes)
//   0x1000..0x1041   TxPDO (66 B, master reads)
//
// Logical-address LRW handling: the master allocates one PDO_SLOT_BYTES (=16)
// slot per slave starting at logical address 0. We treat that slot as our
// LRW exchange — the master pulls back our DI bitmap (first 2 B) and pushes
// the DO bitmap (also first 2 B). The remaining 14 B are reserved/zero; the
// full 66 B TxPDO is reachable via FPRD on 0x1000.

#ifndef ETHERCAT_FAKE_SLAVE_HPP
#define ETHERCAT_FAKE_SLAVE_HPP

#include "cia402.hpp"
#include "esm.hpp"
#include "hal.hpp"

#include <array>
#include <atomic>
#include <cstdint>

namespace ethercat {

class FakeSlave {
public:
    static constexpr uint16_t STATION_ADDR     = 0x1001;
    // Identity matches devices/clearpath_ec.tsv so the 1.3 bus_config
    // identity check passes end-to-end in QEMU. vid=0x0C96 = decimal 3222
    // (Teknic), pid=0x01 (ClearPath-EC Product Code per OD 0x1018:2).
    static constexpr uint32_t VENDOR_ID        = 0x00000C96u;
    static constexpr uint32_t PRODUCT_CODE     = 0x00000001u;

    static constexpr uint16_t REG_PDI_RX_BASE  = 0x0F00; // RxPDO image
    static constexpr uint16_t REG_PDI_TX_BASE  = 0x1000; // TxPDO image
    static constexpr uint16_t TXPDO_BYTES      = 66;     // 2 + 16*2 + 16*2
    static constexpr uint16_t RXPDO_BYTES      = 2;      // DO bitmap
    static constexpr uint32_t PERIOD_US        = 100;    // poll cadence

    FakeSlave(int nic_idx) noexcept : nic_idx_(nic_idx) {}

    int nic_idx() const noexcept { return nic_idx_; }
    void set_nic_idx(int nic_idx) noexcept { nic_idx_ = nic_idx; }

    // For a bus with several drives: `position` is this one's place on it, so
    // it answers to the station address the master gives that place and uses
    // `slot_bytes` of the cyclic frame from position * slot_bytes on. A drive
    // that is never placed is alone on the bus and has the whole frame.
    // `counts_per_rev` is what it reports as its encoder resolution (0x608F).
    void place_on_bus(uint16_t position, uint16_t slot_bytes,
                      uint32_t counts_per_rev) noexcept {
        station_    = static_cast<uint16_t>(STATION_ADDR + position);
        slot_bytes_ = slot_bytes;
        slot_off_   = static_cast<uint32_t>(position) * slot_bytes;
        encoder_counts_per_rev_ = counts_per_rev;
    }
    // Mixed buses have variable-length PDO regions preceding the drives.
    void set_process_offset(uint32_t offset) noexcept { slot_off_ = offset; }
    void place_io(uint16_t position, uint32_t product, uint32_t offset,
                  uint16_t bytes, uint8_t wkc) noexcept {
        station_ = static_cast<uint16_t>(STATION_ADDR + position);
        io_product_ = product;
        slot_bytes_ = bytes;
        slot_off_ = offset;
        io_wkc_ = wkc;
    }
    uint16_t station() const noexcept { return station_; }
    // Instead of a drive: a Beckhoff EL5042 whose two BiSS-C inputs `read` gives, false
    // for an encoder that does not answer. `offset`: where its 20 bytes are.
    using ReadEncoder = bool (*)(size_t input, uint8_t bits, uint64_t& position);
    void place_terminal(uint16_t position, uint32_t offset, ReadEncoder read) noexcept {
        station_    = static_cast<uint16_t>(STATION_ADDR + position);
        slot_bytes_ = 20;
        slot_off_   = offset;
        read_       = read;
    }
    // Turn the shaft from outside, in encoder counts: where an absolute encoder
    // stands at power-on, or a load that moves a motor without torque.
    void set_shaft_position(int32_t counts) noexcept {
        actual_pos_.store(static_cast<uint32_t>(counts), std::memory_order_relaxed);
        csp_pending_.store(static_cast<uint32_t>(counts), std::memory_order_relaxed);
    }
    // 0x2170 Delay Disable Time: torque stays on this long after a controlled
    // switch-off, for a brake to close.
    void set_brake_delay_ms(uint16_t ms) noexcept { brake_delay_ms_.store(ms, std::memory_order_relaxed); }
    uint16_t brake_delay_ms() const noexcept { return brake_delay_ms_.load(std::memory_order_relaxed); }

    // Scheduler entry — `arg` is `FakeSlave*`. Never returns.
    static void thread_entry(void* arg);

    // CLI helpers (read-only snapshot accessors).
    uint8_t  al_state()       const noexcept { return al_state_.load(std::memory_order_relaxed); }
    uint64_t wkc_serviced()   const noexcept { return wkc_serviced_.load(std::memory_order_relaxed); }
    uint64_t frames_in()      const noexcept { return frames_in_.load(std::memory_order_relaxed); }
    uint64_t frames_out()     const noexcept { return frames_out_.load(std::memory_order_relaxed); }
    uint16_t dio_in()         const noexcept { return dio_inputs_.load(std::memory_order_relaxed); }
    uint16_t dio_out()        const noexcept { return dio_outputs_.load(std::memory_order_relaxed); }
    void set_do(uint16_t bitmap) noexcept { dio_outputs_.store(bitmap, std::memory_order_relaxed); }
    int16_t  uni(size_t ch)   const noexcept {
        return ch < adc_unipolar_.size() ? adc_unipolar_[ch].load(std::memory_order_relaxed) : 0;
    }
    int16_t  bip(size_t ch)   const noexcept {
        return ch < adc_bipolar_.size() ? adc_bipolar_[ch].load(std::memory_order_relaxed) : 0;
    }

    // Test/CLI hooks for forcing input values (units = raw register values).
    void set_di(uint16_t bitmap)             noexcept { dio_inputs_.store(bitmap, std::memory_order_relaxed); }
    void set_uni(size_t ch, int16_t raw)     noexcept {
        if (ch < adc_unipolar_.size()) adc_unipolar_[ch].store(raw, std::memory_order_relaxed);
    }
    void set_bip(size_t ch, int16_t raw)     noexcept {
        if (ch < adc_bipolar_.size()) adc_bipolar_[ch].store(raw, std::memory_order_relaxed);
    }

    // CiA-402 read-only snapshot accessors. Safe to call from any core; the
    // cyclic loop mutates the underlying atomics.
    uint16_t cia_controlword()     const noexcept { return controlword_.load(std::memory_order_relaxed); }
    uint16_t cia_statusword()      const noexcept { return statusword_.load(std::memory_order_relaxed); }
    int8_t   cia_mode_op()         const noexcept { return static_cast<int8_t>(mode_op_.load(std::memory_order_relaxed)); }
    int8_t   cia_mode_op_display() const noexcept { return static_cast<int8_t>(mode_op_display_.load(std::memory_order_relaxed)); }
    int32_t  cia_target_pos()      const noexcept { return static_cast<int32_t>(target_pos_.load(std::memory_order_relaxed)); }
    int32_t  cia_actual_pos()      const noexcept { return static_cast<int32_t>(actual_pos_.load(std::memory_order_relaxed)); }
    int32_t  cia_actual_vel()      const noexcept { return static_cast<int32_t>(actual_vel_.load(std::memory_order_relaxed)); }
    int32_t  cia_following_error() const noexcept { return static_cast<int32_t>(following_error_.load(std::memory_order_relaxed)); }
    uint16_t cia_error_code()      const noexcept { return error_code_.load(std::memory_order_relaxed); }
    cia402::State cia_state()      const noexcept { return static_cast<cia402::State>(cia_state_.load(std::memory_order_relaxed)); }
    uint16_t assigned_rx_pdo()     const noexcept { return assigned_rx_pdo_.load(std::memory_order_acquire); }
    uint16_t assigned_tx_pdo()     const noexcept { return assigned_tx_pdo_.load(std::memory_order_acquire); }
    uint32_t cia_itp_period_us()   const noexcept;
    uint32_t dc_sync0_cycle_ns()   const noexcept { return dc_sync0_cycle_ns_.load(std::memory_order_relaxed); }
    uint16_t dc_assign_activate()  const noexcept { return dc_assign_activate_.load(std::memory_order_relaxed); }
    int32_t  dc_sys_time_diff_ns() const noexcept { return dc_sys_time_diff_ns_.load(std::memory_order_relaxed); }
    uint64_t dc_last_ref_time_ns() const noexcept { return dc_last_ref_time_ns_.load(std::memory_order_relaxed); }
    uint16_t sm_wd_pd()            const noexcept { return sm_wd_pd_.load(std::memory_order_relaxed); }

    // Fault / WKC / frame-loss / DC-drift injection hooks for synthetic tests.
    void set_drop_next_frames(uint16_t count) noexcept {
        drop_next_frames_.store(count, std::memory_order_release);
    }
    void set_wkc_override(int16_t wkc) noexcept {
        wkc_override_.store(wkc, std::memory_order_release);
    }
    void set_dc_drift_inject_ns(int64_t drift_ns) noexcept {
        dc_drift_inject_ns_.store(drift_ns, std::memory_order_release);
    }
    // In-memory frame transit helper (mutates frame in place without NIC TX).
    // Returns true if the frame was serviced (not dropped).
    bool process_frame_in_place(uint8_t* buf, size_t len) noexcept;
    void service_pending() noexcept;

    // Test hook: drive the controlword directly (simulates master writing the
    // TX PDO). Advances the FSA on the next cycle.
    void cia_inject_controlword(uint16_t cw)  noexcept { controlword_.store(cw, std::memory_order_relaxed); pending_cw_.store(1, std::memory_order_release); }
    void cia_inject_mode_op(int8_t m)         noexcept { mode_op_.store(static_cast<uint8_t>(m), std::memory_order_relaxed); pending_cw_.store(1, std::memory_order_release); }
    void cia_inject_target_pos(int32_t p)     noexcept { target_pos_.store(static_cast<uint32_t>(p), std::memory_order_relaxed); pending_cw_.store(1, std::memory_order_release); }

    bool     homing_running() const noexcept { return homing_running_.load(std::memory_order_relaxed) != 0; }
    uint32_t homing_starts()  const noexcept { return homing_starts_.load(std::memory_order_relaxed); }
    uint32_t peak_csp_step()  const noexcept { return peak_csp_step_.load(std::memory_order_relaxed); }
    void     clear_peak_csp_step()  noexcept { peak_csp_step_.store(0, std::memory_order_relaxed); }

    // The drive goes off without being told to and without a fault (STO, mains).
    void     cia_drop_power() noexcept { drop_power_.store(1, std::memory_order_release); }
    // A load pulls the axis this far below its target in CSP.
    // 0x6077, 0.1 % of peak: what the load asks of the motor.
    void     cia_set_torque(int16_t permille) noexcept { actual_torque_.store(permille, std::memory_order_relaxed); }
#ifdef __wasm__
    // Keep the simulated cutting disturbance independent of injected test faults.
    int32_t cut_lag = 0;
#endif
    void     cia_set_sag(int32_t counts) noexcept { sag_.store(counts, std::memory_order_relaxed); }

    // Force the FSA into Fault for `cycles` consecutive ticks (each tick is
    // the fake_slave period, ~100 µs). Clears on the usual CW_FAULT_RESET
    // edge via tick_cia402() once the counter reaches zero. Default of 20
    // ticks ≈ 2 ms, which is several master LRW round-trips — enough for
    // motion's 250 µs cycle to observe the fault state reliably.
    void cia_inject_fault(uint16_t cycles = 20) noexcept {
        force_fault_ticks_.store(cycles, std::memory_order_release);
    }

    // ---- Test inspection hooks ------------------------------------------
    // SDO download history: the cyclic mailbox path captures every
    // expedited SDO download (cmd & 0xE0 == 0x20) so subtests can verify
    // that a kernel-side action (e.g. motion::Kernel::set_torque_limit)
    // actually emitted the expected SDO write to the wire. Capacity 16,
    // newest-overwrites-oldest so a noisy stream doesn't lose the
    // immediately-relevant write. `clear_sdo_history` resets between
    // tests.
    struct SdoWriteRecord {
        uint16_t index   = 0;
        uint8_t  sub     = 0;
        uint8_t  bytes   = 0;
        uint8_t  data[4] = {};
    };
    size_t sdo_write_count() const noexcept {
        return sdo_write_count_.load(std::memory_order_acquire);
    }
    SdoWriteRecord sdo_write_at(size_t newest_first_idx) const noexcept;
    void clear_sdo_history() noexcept {
        sdo_write_count_.store(0, std::memory_order_release);
        sdo_write_head_.store(0, std::memory_order_release);
        max_torque_permille_.store(0xFFFFu, std::memory_order_release);
    }
    // Reset all CiA-402 / OD / ESC / injection state to power-on defaults
    // (used by repeatable in-place synthetic tests).
    void reset_for_test() noexcept;
    // Snapshot of the last 0x6072 (Max Torque) write in permille of motor
    // rated torque. 0xFFFF means "no write observed yet". Updated by the
    // mailbox path each time a download to 0x6072:0 lands.
    uint16_t cia_max_torque_permille() const noexcept {
        return max_torque_permille_.load(std::memory_order_acquire);
    }

private:
    int nic_idx_;
    uint16_t station_    = STATION_ADDR;
    uint16_t slot_bytes_ = 0;      // 0 = the whole frame
    uint32_t slot_off_   = 0;
    uint32_t io_product_ = 0;
    uint8_t io_wkc_ = 0;
    ReadEncoder read_    = nullptr;
    uint8_t  settings_[2][0x20]{};       // 0x8008 and 0x8018
    uint8_t  tx_count_   = 0;
    uint32_t encoder_counts_per_rev_ = 51200;
    kernel::hal::net::NetworkDriverOps* net_ = nullptr;

    // EtherCAT-side state.
    std::atomic<uint8_t> al_state_{AL_INIT};
    std::atomic<uint8_t> al_target_{AL_INIT};
    std::atomic<uint64_t> frames_in_{0};
    std::atomic<uint64_t> frames_out_{0};
    std::atomic<uint64_t> wkc_serviced_{0};

    // I/O state. Atomics so the CLI (core 0) can mutate concurrently with the
    // slave thread (core 3) reading them into the TxPDO snapshot.
    std::atomic<uint16_t> dio_inputs_{0};   // master will see these as inputs
    std::atomic<uint16_t> dio_outputs_{0};  // master writes these
    std::array<std::atomic<int16_t>, 16> adc_unipolar_{};
    std::array<std::atomic<int16_t>, 16> adc_bipolar_{};

    // Stimulus generator — drives a slow triangle on bipolar[0], a counter on
    // unipolar[0], and a 16-bit walking-1 on the DI bitmap so the master sees
    // moving values without external test fixtures.
    uint64_t stim_tick_ = 0;
    void run_stimulus() noexcept;

    // ---------- CiA-402 CSP drive simulator ----------
    // All CiA-402 PDO fields are atomics so the CLI (core 0) can peek while
    // the cyclic loop (core 3) updates them. The FSA / actual_pos update runs
    // once per process_frame() call on the LRW datagram path.
    std::atomic<uint16_t> controlword_{0};
    std::atomic<uint16_t> statusword_{0};
    std::atomic<uint8_t>  mode_op_{0};          // 0x6060 target mode
    std::atomic<uint8_t>  mode_op_display_{0};  // 0x6061 reported mode
    std::atomic<uint32_t> target_pos_{0};       // stored unsigned, read as i32
    std::atomic<uint32_t> actual_pos_{0};
    std::atomic<uint32_t> target_vel_{0};       // 0x60FF (CSV mode)
    std::atomic<uint32_t> actual_vel_{0};       // 0x606C
    std::atomic<int16_t>  target_torque_{0};    // 0x6071 (CST mode)
    std::atomic<int16_t>  actual_torque_{0};    // 0x6077
    std::atomic<uint32_t> following_error_{0};  // 0x60F4 (i32)
    std::atomic<uint16_t> error_code_{0};       // 0x603F
    std::atomic<uint8_t>  cia_state_{static_cast<uint8_t>(cia402::State::NotReadyToSwitchOn)};
    // One-cycle lag pipeline for CSP. When OP-enabled and mode_op==8 we copy
    // target → pending at end of cycle N, pending → actual at end of cycle N+1.
    std::atomic<uint32_t> csp_pending_{0};
    std::atomic<uint8_t>  pending_cw_{1}; // wake FSA on first cycle
    std::atomic<uint16_t> force_fault_ticks_{0}; // test-hook: hold Fault for N ticks
    // Drive-side homing: from the rising edge of controlword bit 4 in Homing
    // mode the drive moves by itself to a switch kHomeTravel counts away; the
    // position there becomes 0x607C. Clearing the bit breaks it off.
    static constexpr int32_t kHomeTravel = 2000;
    std::atomic<uint8_t>  homing_attained_{0};
    std::atomic<uint8_t>  homing_running_{0};
    std::atomic<uint32_t> homing_starts_{0};
    std::atomic<uint32_t> peak_csp_step_{0};   // largest target step seen in CSP
    std::atomic<uint8_t>  drop_power_{0};
    std::atomic<int32_t>  sag_{0};
    int32_t  homing_switch_   = 0;
    int64_t  homing_frac_     = 0;             // sub-count travel, 1e-6 counts
    uint16_t homing_last_cw_  = 0;
    std::atomic<uint32_t> homing_fast_cps_{50'000}; // 0x6099:01
    std::atomic<int32_t>  home_offset_{0};          // 0x607C

    // Writable CiA-402 / ClearPath-EC OD parameters updated via CoE SDO downloads
    // and read back via CoE SDO uploads.
    std::atomic<uint8_t>  itp_value_{25};          // 0x60C2:01 (25 * 10^-5 = 250 us)
    std::atomic<int8_t>   itp_index_{-5};          // 0x60C2:02
    std::atomic<uint16_t> assigned_rx_pdo_{0};     // 0x1C12:01 (0=legacy, 0x1601=CSP, 0x1600=comb, 0x1602=CSV)
    std::atomic<uint16_t> assigned_tx_pdo_{0};     // 0x1C13:01
    std::atomic<uint32_t> ferr_window_{0xFFFFFFFFu}; // 0x6065 (0xFFFFFFFF = disabled)
    std::atomic<uint16_t> ferr_timeout_ms_{0};     // 0x6066
    std::atomic<uint16_t> fault_reaction_{0xFFFFu};// 0x605E (-1 dyn-brake)
    std::atomic<uint16_t> brake_delay_ms_{0};      // 0x2170
    std::atomic<uint16_t> overspeed_ms_{10};       // 0x231A
    std::atomic<uint16_t> touch_probe_fn_{0x1713u};// 0x60B8
    std::atomic<int32_t>  sw_limit_neg_{0};        // 0x607D:01
    std::atomic<int32_t>  sw_limit_pos_{0};        // 0x607D:02
    std::atomic<int8_t>   homing_method_{37};      // 0x6098

    // ESC Distributed Clocks + SM watchdog registers captured via FPWR.
    std::atomic<uint32_t> dc_sync0_cycle_ns_{0};   // 0x09A0
    std::atomic<uint64_t> dc_sync0_start_ns_{0};   // 0x0990
    std::atomic<uint32_t> dc_sync1_cycle_ns_{0};   // 0x09A4
    std::atomic<uint16_t> dc_assign_activate_{0};  // 0x0980
    std::atomic<uint64_t> dc_last_ref_time_ns_{0}; // last FRMW 0x0910 ref time
    std::atomic<int32_t>  dc_sys_time_diff_ns_{0}; // 0x092C signed diff (ns)
    std::atomic<uint16_t> sm_wd_divider_{0};       // 0x0400
    std::atomic<uint16_t> sm_wd_pd_{0};            // 0x0410
    std::atomic<uint16_t> sm_wd_sm_{0};            // 0x0420

    // Test fault/loss injection controls.
    std::atomic<uint16_t> drop_next_frames_{0};
    std::atomic<int16_t>  wkc_override_{-1};
    std::atomic<int64_t>  dc_drift_inject_ns_{0};

    // SDO-download history (test inspection). Atomic head + count form a
    // ring; readers walk newest-first via sdo_write_at(). max_torque is
    // captured separately so a test can assert the value directly without
    // walking the ring.
    static constexpr size_t SDO_WRITE_HISTORY = 16;
    std::array<SdoWriteRecord, SDO_WRITE_HISTORY> sdo_writes_{};
    std::atomic<size_t>   sdo_write_head_{0};
    std::atomic<size_t>   sdo_write_count_{0};
    std::atomic<uint16_t> max_torque_permille_{0xFFFFu};

    void record_sdo_download(uint16_t index, uint8_t sub,
                             const uint8_t* data, uint8_t bytes) noexcept;
    void tick_cia402() noexcept;
    void tick_homing(bool enabled, uint16_t cw) noexcept;

    // --- CoE SDO mailbox emulation (task 1.2) ------------------------------
    // When the master writes an SDO upload request into SM0 (FPWR to 0x1000,
    // 16-byte body), we parse it, look up a canned value for the requested
    // OD entry, and stage the 16-byte upload response in `sdo_response_buf_`.
    // The next FPRD to SM1 (0x1400) drains the buffer back to the master.
    // Single-slot — one outstanding request at a time, matching the master's
    // constraint. Not atomics because all mailbox state is owned by the
    // process_frame() path which runs single-threaded on core 3.
    static constexpr uint16_t SDO_MAILBOX_LEN = 16;
    uint8_t  sdo_response_buf_[SDO_MAILBOX_LEN]{};
    bool     sdo_response_ready_ = false;

    // Segmented-SDO transfer state. When the master issues an initiate
    // upload request for an object we serve as segmented, we stash the
    // payload in `sdo_seg_payload_` and feed it out 7 bytes at a time
    // in response to subsequent segment requests. Single outstanding
    // transfer — matches the master-side constraint.
    static constexpr size_t SDO_SEG_CAP = 128;
    uint8_t  sdo_seg_payload_[SDO_SEG_CAP]{};
    uint16_t sdo_seg_total_     = 0;
    uint16_t sdo_seg_sent_      = 0;
    bool     sdo_seg_toggle_    = false;
    bool     sdo_seg_active_    = false;

    bool build_sdo_upload_response(uint16_t index, uint8_t sub, uint8_t counter,
                                   uint8_t out[SDO_MAILBOX_LEN]) noexcept;
    void build_sdo_download_confirm(uint16_t index, uint8_t sub, uint8_t counter,
                                    uint8_t out[SDO_MAILBOX_LEN]) noexcept;
    void build_sdo_abort_response(uint16_t index, uint8_t sub, uint8_t counter,
                                  uint32_t abort_code,
                                  uint8_t out[SDO_MAILBOX_LEN]) noexcept;
    void apply_sdo_download(uint16_t index, uint8_t sub,
                            const uint8_t* data, uint8_t bytes) noexcept;
    // If `{index, sub}` matches a segmented entry, populate
    // `sdo_seg_payload_` with the canned data and return true. The
    // caller then emits an initiate-segmented response in the mailbox.
    bool stage_sdo_segmented_payload(uint16_t index, uint8_t sub) noexcept;
    // Build the next segment response consuming from `sdo_seg_payload_`.
    bool build_sdo_segment_response(uint8_t counter,
                                    uint8_t out[SDO_MAILBOX_LEN]) noexcept;

    // Frame-handling pipeline.
    void run_loop();
    void process_frame(uint8_t* buf, size_t len) noexcept;
    bool snapshot_txpdo(uint8_t out[TXPDO_BYTES]) noexcept;
    void apply_rxpdo(const uint8_t* in, size_t len) noexcept;

    // Translate AL-control writes from master into our state.
    void handle_al_ctrl_write(const uint8_t* d, uint16_t len) noexcept;

    // RX trampoline: sized to fit a max EtherCAT frame; we copy each NIC frame
    // into this scratch so the parser/rewriter has a writable, contiguous
    // working buffer (the NIC ring buffer is read-only for our purposes).
    static constexpr size_t SCRATCH_BYTES = 1536;
    static void rx_trampoline(int if_idx, const uint8_t* data, size_t len, void* ctx) noexcept;

    // Single-frame scratch — used inside process_frame() context only (the
    // poll loop is single-threaded so a member buffer is safe).
    alignas(8) uint8_t scratch_[SCRATCH_BYTES]{};
    size_t scratch_len_ = 0;
};

extern FakeSlave g_fake_slave;

// Comprehensive in-kernel synthetic EtherCAT + multi-device fake-bus test
// suite. Exercises 250 us and 500 us (0.5 ms) cycle timing, 0x60C2 coupling,
// 8-slave heterogeneous CNC topology (EK1100 + EL1809 + EL2809 + EL3162 +
// EL5042 BiSS-C + 3x ClearPath-EC), ESM + AL_ERR_IND, CoE expedited/segmented/
// abort/tracked SDOs, dynamic PDO layouts, LRW WKC validation + mismatch
// detection, DC SYNC0 shift from 0x1C32:6 + <1ms gate, E-bus >2000 mA refusal,
// EL5042 mutual-exclusion + cycle-counter fault, and CiA-402 FSA + fault/estop
// recovery. Returns 0 on pass, non-zero on failure.
int run_synthetic_selftest(kernel::hal::UARTDriverOps* uart) noexcept;

} // namespace ethercat

#endif
