// SPDX-License-Identifier: MIT OR Apache-2.0
// EtherCAT master — cyclic loop, ESM drive, discovery, DC FRMW/PI, LRW process data.

#include "master.hpp"
#include "frame.hpp"
#include "miniOS.hpp"
#include "util.hpp"
#include "diag/jitter.hpp"
#include "machine/machine_registry.hpp"

#include <cstring>

extern "C" void early_uart_puts(const char*);

namespace ethercat {

// EtherCAT master ids are logical controller ids; NIC ownership is configured at
// boot. By default the controller reserves eth0 for HMI and places ec_a/ec_b on
// eth1/eth2 respectively.
//
// Cycle period defaults to DEFAULT_CYCLE_US (250 us — the ClearPath-EC
// minimum, or 500 us / 0.5 ms when built with -DMINIOS_EC_CYCLE_US=500 or
// reconfigured via Master::set_period_us()). Must stay >= 250 us and an
// integer multiple of 250 us; bus_config dynamically pushes 0x60C2 to match.
Master g_master_a(0, DEFAULT_CYCLE_US);
Master g_master_b(1, DEFAULT_CYCLE_US);

namespace {

constexpr uint8_t BROADCAST_MAC[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
constexpr uint8_t SRC_MAC[6]       = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};

constexpr uint64_t ESM_TIMEOUT_US = 200000; // 200 ms per transition

// poll_rx drain budget. POLL_RX_BATCH small enough that the worst-case
// overshoot is only one batch's worth of handler work past the deadline;
// POLL_RX_SAFETY_MARGIN_US stops the loop while there's still slack to
// finish the iteration without tripping the deadline-fault latch.
constexpr size_t   POLL_RX_BATCH              = 2;
constexpr size_t   POLL_RX_MAX_PER_CYCLE      = 8;
constexpr uint64_t POLL_RX_SAFETY_MARGIN_US   = 30;

template<typename T>
bool upload_scalar(Master& m, uint16_t station, uint16_t index, uint8_t sub,
                   T* out, uint8_t expect_bytes) noexcept {
    if (!out || expect_bytes == 0 || expect_bytes > 4) return false;
    uint8_t buf[4] = {};
    uint8_t bytes  = 0;
    uint32_t abort = 0;
    // No answer may be a lost frame; a refusal (abort code) stays one. Three tries,
    // short because a plain terminal never answers. Those in which not one frame came
    // back do not count: they say something about the line, not about the slave.
    bool ok = false;
    const auto& received = m.stats().rx_frames;
    for (int tries = 0, silent = 0; !ok && tries < 3 && silent < 20 && abort == 0;) {
        const uint64_t before = received.load(std::memory_order_relaxed);
        ok = m.upload_sdo(station, index, sub, buf, &bytes, /*timeout=*/100000, &abort);
        if (received.load(std::memory_order_relaxed) == before) ++silent; else ++tries;
    }
    if (!ok) return false;
    if (bytes != expect_bytes) return false;
    uint32_t v = 0;
    for (uint8_t i = 0; i < bytes; ++i) {
        v |= static_cast<uint32_t>(buf[i]) << (8u * i);
    }
    *out = static_cast<T>(v);
    return true;
}

uint8_t next_al_target(uint8_t cur) noexcept {
    switch (cur) {
        case AL_INIT:   return AL_PREOP;
        case AL_PREOP:  return AL_SAFEOP;
        case AL_SAFEOP: return AL_OP;
        default:        return cur;
    }
}

State al_to_master_state(uint8_t s) noexcept {
    switch (s) {
        case AL_INIT:   return State::Init;
        case AL_PREOP:  return State::PreOp;
        case AL_SAFEOP: return State::SafeOp;
        case AL_OP:     return State::Op;
        default:        return State::Fault;
    }
}

} // namespace

uint64_t Master::now_us() const noexcept {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return t ? t->get_system_time_us() : 0;
}

bool Master::set_period_us(uint32_t us) noexcept {
    if (!is_valid_cycle_us(us)) return false;
    period_us_.store(us, std::memory_order_release);
    dc_pi_reset_req_.store(true, std::memory_order_release);
    auto& jt = (id_ == 0) ? diag::rt::ecat_a : diag::rt::ecat_b;
    jt.set_period_ns(static_cast<uint64_t>(us) * 1000ULL);
    return true;
}

uint8_t Master::next_dgram_idx() noexcept {
    return dgram_idx_.fetch_add(1, std::memory_order_relaxed);
}

uint8_t Master::next_sdo_counter() noexcept {
    uint8_t prev = sdo_counter_.fetch_add(1, std::memory_order_relaxed);
    uint8_t c = static_cast<uint8_t>(prev & 0x7u);
    return c == 0 ? 1u : c;
}

uint16_t Master::sm1_mbox_in_for(uint16_t station) const noexcept {
    const size_t n = (slave_count_ <= MAX_SLAVES) ? slave_count_ : MAX_SLAVES;
    for (size_t i = 0; i < n; ++i) {
        if (slaves_[i].station_addr == station) {
            return slaves_[i].sm1_mbox_in_addr ? slaves_[i].sm1_mbox_in_addr : 0x1400u;
        }
    }
    return 0x1400u;
}

static uint16_t slot_wkc(const PdoLayout& lay) noexcept {
    return static_cast<uint16_t>((lay.rx_size_bytes ? 2 : 0) + (lay.tx_size_bytes ? 1 : 0));
}

uint16_t Master::compute_expected_lrw_wkc() const noexcept {
    const size_t n = (slave_count_ <= MAX_SLAVES) ? slave_count_ : MAX_SLAVES;
    uint16_t wkc = 0;
    for (size_t i = 0; i < n; ++i) {
        wkc += slot_wkc(slaves_[i].pdo_layout);
    }
    return wkc;
}

bool Master::send_frame(const uint8_t* buf, size_t len) noexcept {
    if (!net_ || !buf || len == 0) return false;
    kernel::core::ScopedLock lock(tx_lock_);
    if (net_->send_packet(nic_idx_, buf, len)) {
        stats_.tx_frames.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    return false;
}

void Master::rx_trampoline(int if_idx, const uint8_t* data, size_t len,
                           void* ctx) noexcept {
    (void)if_idx;
    auto* self = static_cast<Master*>(ctx);
    if (self) self->handle_rx_frame(data, len);
}

void Master::handle_rx_frame(const uint8_t* data, size_t len) noexcept {
    if (!data || len == 0) return;
    stats_.rx_frames.fetch_add(1, std::memory_order_relaxed);

    // Walk every datagram, pulling out three kinds of reply the master cares
    // about today: BRD discovery (WKC → slave_count_), FPRD AL_STATUS
    // (updates slaves_[i].current_state so step_esm can gate on observation),
    // and LRW process-data (parsed back into each slave's cia402::Drive).
    FrameParser fp(data, len);
    if (!fp.valid()) return;
    FrameParser::Datagram dg;
    while (fp.next(dg)) {
        // --- BRD discovery ---
        if (dg.cmd == Cmd::BRD && dg.address == REG_DL_STATUS && dg.wkc > 0) {
            stats_.discovered.store(dg.wkc, std::memory_order_relaxed);
            if (dg.wkc > slave_count_ && dg.wkc <= MAX_SLAVES) {
                const uint64_t epoch_now =
                    snapshot_epoch_.load(std::memory_order_relaxed);
                for (size_t i = slave_count_; i < dg.wkc; ++i) {
                    slaves_[i].station_addr   = static_cast<uint16_t>(0x1001 + i);
                    slaves_[i].current_state  = AL_INIT;
                    slaves_[i].target_state   = AL_INIT;
                    slaves_[i].vendor_id      = 0;
                    slaves_[i].product_code   = 0;
                    // CSP mode, and off until motion asks for power.
                    slaves_[i].drive = cia402::Drive{};
                    slaves_[i].drive.mode_op      = cia402::Mode::CyclicSyncPosition;
                    slaves_[i].pdo_layout         = default_csp_layout();
                    slaves_[i].rx_process_data.fill(0);
                    slaves_[i].tx_process_data.fill(0);
                    slaves_[i].present            = true;
                    slaves_[i].last_seen_cycle    = epoch_now;
                }
                // An empty bus only mirrors the state walk; start the real one.
                if (slave_count_ == 0) state_.store(State::Init, std::memory_order_release);
                slave_count_ = dg.wkc;
            }
        }

        // --- FPRD AL_STATUS (ESM poll response) ---
        // Address is (station << 16) | REG_AL_STATUS; data[0] low nibble = AL state,
        // bit 4 (AL_ERRACK / 0x10) = AL Error Indication.
        if (dg.cmd == Cmd::FPRD
            && (dg.address & 0xFFFFu) == REG_AL_STATUS
            && dg.wkc > 0
            && dg.data_len >= 1
            && dg.data != nullptr) {
            const uint16_t station = static_cast<uint16_t>(dg.address >> 16);
            for (size_t i = 0; i < slave_count_; ++i) {
                if (slaves_[i].station_addr == station) {
                    slaves_[i].current_state = static_cast<uint8_t>(dg.data[0] & 0x0F);
                    const bool err_ind = (dg.data[0] & AL_ERRACK) != 0;
                    if (err_ind && !slaves_[i].al_error_ind) {
                        stats_.al_error_events.fetch_add(1, std::memory_order_relaxed);
                    }
                    slaves_[i].al_error_ind = err_ind;
                    slaves_[i].last_seen_cycle =
                        snapshot_epoch_.load(std::memory_order_relaxed);
                    break;
                }
            }
        }

        // --- SDO upload / tracked-download response (task 1.2 + segmented) ---
        // FPRD to (station<<16) | sm1_mbox_in_for(station) (0x1400 ClearPath,
        // 0x1080 Beckhoff EL5042/EL3162). Dispatch tracked download confirm/abort
        // first ONLY when it matches the active download tuple; otherwise fall
        // through to the active upload state machine so upload aborts are never
        // swallowed.
        if (dg.cmd == Cmd::FPRD
            && dg.wkc > 0
            && dg.data != nullptr
            && (dg.address & 0xFFFFu) == sm1_mbox_in_for(static_cast<uint16_t>(dg.address >> 16))) {
            const uint16_t station = static_cast<uint16_t>(dg.address >> 16);
            const uint64_t epoch_now =
                snapshot_epoch_.load(std::memory_order_relaxed);
            for (size_t i = 0; i < slave_count_; ++i) {
                if (slaves_[i].station_addr == station) {
                    slaves_[i].last_seen_cycle = epoch_now;
                    break;
                }
            }
            if (dl_armed_.load(std::memory_order_acquire) && station == dl_station_ && dg.data_len >= 12) {
                const uint8_t  cmd      = dg.data[8];
                const uint16_t resp_idx =
                    static_cast<uint16_t>(dg.data[9]) |
                    (static_cast<uint16_t>(dg.data[10]) << 8);
                const uint8_t  resp_sub = dg.data[11];
                const uint32_t abort_code = (dg.data_len >= 16)
                    ? (static_cast<uint32_t>(dg.data[12]) |
                       (static_cast<uint32_t>(dg.data[13]) << 8) |
                       (static_cast<uint32_t>(dg.data[14]) << 16) |
                       (static_cast<uint32_t>(dg.data[15]) << 24))
                    : 0u;
                if (((cmd & 0xE0) == 0x60 || (cmd & 0xE0) == 0x80) &&
                    on_sdo_download_response(station, cmd, resp_idx, resp_sub, abort_code)) {
                    if (!dg.more) break;
                    continue;
                }
            }
            if (station != upload_station_) {
                if (!dg.more) break;
                continue;
            }
            const auto st = upload_state_.load(std::memory_order_acquire);
            if (st == UploadState::Pending) {
                extern bool classify_sdo_upload_response(const uint8_t*, size_t,
                                                         uint16_t, uint8_t,
                                                         uint8_t*, uint8_t[4],
                                                         uint8_t*, uint32_t*,
                                                         uint32_t*) noexcept;
                uint8_t kind = 3;
                uint8_t tmp[4] = {};
                uint8_t bytes = 0;
                uint32_t total = 0;
                uint32_t abort = 0;
                if (classify_sdo_upload_response(dg.data, dg.data_len,
                    upload_index_, upload_sub_, &kind, tmp, &bytes, &total, &abort)) {
                    if (kind == 0) { // expedited
                        std::memcpy(upload_result_, tmp, bytes);
                        upload_result_bytes_   = bytes;
                        upload_total_expected_ = bytes;
                        upload_abort_code_     = 0;
                        upload_state_.store(UploadState::Done, std::memory_order_release);
                    } else if (kind == 1) { // segmented initiate
                        upload_result_bytes_    = 0;
                        upload_total_expected_  = static_cast<uint16_t>(
                            (total > UPLOAD_RESULT_CAP) ? UPLOAD_RESULT_CAP : total);
                        upload_segment_toggle_  = false;
                        upload_state_.store(UploadState::FetchSegment,
                                            std::memory_order_release);
                    } else if (kind == 2) { // abort
                        upload_abort_code_ = abort;
                        upload_state_.store(UploadState::Error,
                                            std::memory_order_release);
                    }
                }
                // kind==3: keep polling.
            } else if (st == UploadState::FetchSegment) {
                extern bool parse_sdo_upload_segment_response(const uint8_t*, size_t,
                                                              uint8_t[7], uint8_t*,
                                                              bool*, uint32_t*) noexcept;
                uint8_t segbuf[7] = {};
                uint8_t seglen = 0;
                bool complete = false;
                uint32_t abort = 0;
                if (parse_sdo_upload_segment_response(dg.data, dg.data_len,
                                                     segbuf, &seglen, &complete,
                                                     &abort)) {
                    upload_segment_request_inflight_ = false;
                    const size_t room = (upload_result_bytes_ < UPLOAD_RESULT_CAP)
                        ? (UPLOAD_RESULT_CAP - upload_result_bytes_) : 0;
                    const size_t take = (seglen < room) ? seglen : room;
                    std::memcpy(&upload_result_[upload_result_bytes_], segbuf, take);
                    upload_result_bytes_ = static_cast<uint16_t>(
                        upload_result_bytes_ + take);
                    if (complete ||
                        upload_result_bytes_ >= upload_total_expected_ ||
                        upload_result_bytes_ >= UPLOAD_RESULT_CAP) {
                        upload_state_.store(UploadState::Done,
                                            std::memory_order_release);
                    } else {
                        // Request next segment (service_sdo_upload will send it).
                        upload_segment_toggle_ = !upload_segment_toggle_;
                    }
                } else if (abort != 0) {
                    upload_abort_code_ = abort;
                    upload_state_.store(UploadState::Error,
                                        std::memory_order_release);
                }
            }
        }

        if (dg.cmd == Cmd::FPRD
            && dg.wkc > 0
            && dg.data != nullptr
            && esc_read_state_.load(std::memory_order_acquire) == EscReadState::Pending
            && !esc_write_
            && (dg.address & 0xFFFFu) == esc_read_reg_
            && static_cast<uint16_t>(dg.address >> 16) == esc_read_station_) {
            const uint8_t take = (dg.data_len < esc_read_len_) ? static_cast<uint8_t>(dg.data_len)
                                                               : esc_read_len_;
            std::memcpy(esc_read_buf_, dg.data, take);
            esc_read_state_.store(EscReadState::Done, std::memory_order_release);
        }

        // A register write that somebody waits for: the slave has counted itself in.
        if (dg.cmd == Cmd::FPWR && dg.wkc > 0
            && esc_read_state_.load(std::memory_order_acquire) == EscReadState::Pending
            && esc_write_
            && (dg.address & 0xFFFFu) == esc_read_reg_
            && static_cast<uint16_t>(dg.address >> 16) == esc_read_station_) {
            esc_read_state_.store(EscReadState::Done, std::memory_order_release);
        }

        // --- FRMW Distributed Clocks reference-clock reply (ESC 0x0910) ---
        // Standard ETG.1000 cyclic DC distribution: reference slave reads its
        // 0x0910 System Time into the datagram and downstream DC slaves latch
        // it. Feed the returned reference timestamp into the closed-loop PI
        // servo to trim the master's next_wakeup_ns phase.
        if (dg.cmd == Cmd::FRMW
            && (dg.address & 0xFFFFu) == REG_DC_SYS_TIME
            && dg.data != nullptr) {
            stats_.dc_frmw_wkc.store(dg.wkc, std::memory_order_relaxed);
            if (dg.wkc > 0 && dg.data_len >= 4) {
                const uint64_t ref_time_ns = (dg.data_len >= 8)
                    ? get_u64_le(dg.data)
                    : static_cast<uint64_t>(get_u32_le(dg.data));
                if (dc_pi_reset_req_.exchange(false, std::memory_order_acq_rel)) {
                    dc_pi_servo_.reset();
                }
                const uint64_t period_ns =
                    static_cast<uint64_t>(period_us_.load(std::memory_order_relaxed)) * 1000ULL;
                const int32_t adj_ns = dc_pi_servo_.step_ref_clock(ref_time_ns, period_ns);
                stats_.dc_pi_adj_ns.store(adj_ns, std::memory_order_relaxed);
                dc_pi_pending_adj_ns_.store(adj_ns, std::memory_order_release);
            }
        }

        // --- LRW process-data reply ---
        // Validate Working Counter (WKC) against the exact ETG.1000 expected
        // total across all enrolled slaves before unpacking into drives. A
        // short WKC indicates a dropped/faulted slave or corrupt transit frame;
        // unpacking it would feed stale or zeroed positions to motion.
        if (dg.cmd == Cmd::LRW && dg.address == 0 && dg.data != nullptr) {
            lrw_unanswered_ = 0;
            const uint16_t expected_wkc = compute_expected_lrw_wkc();
            stats_.lrw_last_wkc.store(dg.wkc, std::memory_order_relaxed);
            stats_.lrw_expected_wkc.store(expected_wkc, std::memory_order_relaxed);
            if (dg.wkc == 0 || (expected_wkc > 0 && dg.wkc < expected_wkc)) {
                stats_.lrw_wkc_mismatch.fetch_add(1, std::memory_order_relaxed);
                if (state_.load(std::memory_order_acquire) == State::Op &&
                    ++consecutive_wkc_misses_ >= CONSECUTIVE_WKC_MISS_THRESHOLD &&
                    !deadline_fault_.load(std::memory_order_relaxed)) {
                    char rbuf[80];
                    kernel::util::k_snprintf(rbuf, sizeof(rbuf),
                        "LRW WKC mismatch (%u < %u) x%u",
                        (unsigned)dg.wkc, (unsigned)expected_wkc,
                        (unsigned)consecutive_wkc_misses_);
                    trip_fault(rbuf);
                }
                if (!dg.more) break;
                continue;
            }
            consecutive_wkc_misses_ = 0;

            const uint64_t epoch_now =
                snapshot_epoch_.load(std::memory_order_relaxed);
            if (++pdo_frame_ == 0) pdo_frame_ = 1;
            size_t byte_offset = 0;
            for (size_t i = 0; i < slave_count_; ++i) {
                auto& d = slaves_[i].drive;
                const auto& lay = slaves_[i].pdo_layout;
                const uint8_t per_slave = (lay.rx_size_bytes > lay.tx_size_bytes)
                    ? lay.rx_size_bytes : lay.tx_size_bytes;
                if (per_slave == 0) continue;
                if (byte_offset + per_slave > dg.data_len) break;
                const uint8_t* p = dg.data + byte_offset;
                byte_offset += per_slave;
                slaves_[i].last_seen_cycle = epoch_now;
                const size_t tx_take = (lay.tx_size_bytes <= PDO_SLOT_BYTES)
                    ? lay.tx_size_bytes : PDO_SLOT_BYTES;
                if (tx_take > 0) {
                    std::memcpy(slaves_[i].tx_process_data.data(), p, tx_take);
                }

                if (slaves_[i].is_encoder && tx_take >= 20) {
                    for (size_t c = 0; c < 2; ++c) {
                        const uint8_t* at = &p[c * 10];
                        slaves_[i].encoder[c].take(get_u16_le(at), static_cast<uint64_t>(get_u32_le(at + 2)) |
                                                                   static_cast<uint64_t>(get_u32_le(at + 6)) << 32, pdo_frame_);
                    }
                    continue;
                }

                // Task 1.8 — unpack each Tx entry at its layout-derived
                // offset. Fields not mapped in this PDO pair are left
                // untouched on the drive (holding their previous value).
                if (lay.tx_statusword_off      != 0xFF)
                    d.statusword      = get_u16_le(&p[lay.tx_statusword_off]);
                if (lay.tx_mode_op_display_off != 0xFF)
                    d.mode_op_display = static_cast<cia402::Mode>(
                        static_cast<int8_t>(p[lay.tx_mode_op_display_off]));
                if (lay.tx_position_actual_off != 0xFF)
                    d.actual_position = d.position_from_wire(
                        get_u32_le(&p[lay.tx_position_actual_off]), pdo_frame_);
                d.do_rescale();
                if (lay.tx_velocity_actual_off != 0xFF)
                    d.actual_velocity = d.from_wire(static_cast<int32_t>(
                        get_u32_le(&p[lay.tx_velocity_actual_off])));
                d.torque_mapped = lay.tx_torque_actual_off != 0xFF;
                if (lay.tx_torque_actual_off   != 0xFF)
                    d.actual_torque   = static_cast<int16_t>(
                        get_u16_le(&p[lay.tx_torque_actual_off]));
                if (lay.tx_following_error_off != 0xFF)
                    d.following_error = d.from_wire(static_cast<int32_t>(
                        get_u32_le(&p[lay.tx_following_error_off])));
                if (lay.tx_error_code_off      != 0xFF)
                    d.error_code      = get_u16_le(&p[lay.tx_error_code_off]);
                if (lay.tx_digital_inputs_off  != 0xFF)
                    d.digital_inputs  = get_u32_le(&p[lay.tx_digital_inputs_off]);
                // Refresh decoded FSA state + next controlword from the just-
                // observed statusword. This is what pumps the handshake.
                d.step();
            }
        }
        if (!dg.more) break;
    }
}

void Master::discover_slaves() {
    // Broadcast-read DL_STATUS (0x0110, 2 B). WKC increments once per slave;
    // actual WKC walking lives in the RX callback.
    uint8_t frame[64];
    FrameBuilder fb(frame, sizeof(frame), BROADCAST_MAC, SRC_MAC);
    uint8_t pad[2] = {0, 0};
    (void)fb.add_datagram(Cmd::BRD, next_dgram_idx(), REG_DL_STATUS, pad, 2);
    size_t n = fb.finalize();
    send_frame(frame, n);
}

void Master::step_esm() {
    // If no slaves, just mirror cycle count into state for UX.
    if (slave_count_ == 0) {
        // Shadow the legacy walk so `ec` still shows progression on QEMU.
        State s = state_.load(std::memory_order_relaxed);
        uint64_t c = stats_.cycles.load(std::memory_order_relaxed);
        State next = s;
        if (s == State::Init   && c >= 10)  next = State::PreOp;
        else if (s == State::PreOp && c >= 50)  next = State::SafeOp;
        else if (s == State::SafeOp && c >= 100) next = State::Op;
        if (next != s) state_.store(next, std::memory_order_release);
        return;
    }

    switch (esm_phase_) {
    case EsmPhase::Idle: {
        // Pick the first slave that isn't at its target state and request the
        // next transition for the entire bus (we drive them in lock-step).
        uint8_t cur = slaves_[0].current_state;
        uint8_t tgt = next_al_target(cur);
        if (tgt == cur) return; // already Op
        // PLAN 1.1 + 1.3 gate: never leave PreOp until the bus_config helper
        // has verified identity and pushed the per-mode PDO map. This is the
        // single point where a wiring-error or wrong-revision slave gets
        // caught before anyone can command torque.
        if (cur == AL_PREOP && !allow_safeop_.load(std::memory_order_acquire)) {
            return;
        }
        esm_target_ = tgt;
        esm_retries_ = 0;
        esm_phase_  = EsmPhase::RequestWrite;
        break;
    }
    case EsmPhase::RequestWrite: {
        // FPWR to AL_CTRL on every known slave. One datagram per slave, one
        // frame. Reuses the Master's pre-allocated tx_scratch_ buffer.
        FrameBuilder fb(tx_scratch_.data(), tx_scratch_.size(), BROADCAST_MAC, SRC_MAC);
        uint8_t state_bytes[2] = { esm_target_, 0 };
        for (size_t i = 0; i < slave_count_; ++i) {
            uint32_t addr = (static_cast<uint32_t>(slaves_[i].station_addr) << 16)
                          | REG_AL_CTRL;
            if (!fb.add_datagram(Cmd::FPWR, next_dgram_idx(), addr, state_bytes, 2)) break;
        }
        send_frame(tx_scratch_.data(), fb.finalize());
        esm_deadline_us_ = now_us() + ESM_TIMEOUT_US;
        esm_phase_ = EsmPhase::PollStatus;
        break;
    }
    case EsmPhase::PollStatus: {
        // FPRD AL_STATUS on every slave. handle_rx_frame will fold returned
        // AL_STATUS bytes into slaves_[i].current_state; we then check
        // convergence below.
        FrameBuilder fb(tx_scratch_.data(), tx_scratch_.size(), BROADCAST_MAC, SRC_MAC);
        uint8_t pad[2] = {0, 0};
        for (size_t i = 0; i < slave_count_; ++i) {
            uint32_t addr = (static_cast<uint32_t>(slaves_[i].station_addr) << 16)
                          | REG_AL_STATUS;
            if (!fb.add_datagram(Cmd::FPRD, next_dgram_idx(), addr, pad, 2)) break;
        }
        send_frame(tx_scratch_.data(), fb.finalize());

        // Real transition: check AL_ERR_IND first, then convergence.
        bool any_err_ind = false;
        bool all_reached = true;
        for (size_t i = 0; i < slave_count_; ++i) {
            if (slaves_[i].al_error_ind) any_err_ind = true;
            if (slaves_[i].current_state != esm_target_) all_reached = false;
        }
        if (any_err_ind) {
            esm_phase_ = EsmPhase::Error;
            state_.store(State::Fault, std::memory_order_release);
        } else if (all_reached) {
            esm_retries_ = 0;
            esm_phase_ = EsmPhase::Settled;
        } else if (now_us() >= esm_deadline_us_) {
            stats_.esm_timeouts.fetch_add(1, std::memory_order_relaxed);
            // Retry the transition up to 3 times before latching Fault. Never
            // fabricate OP on live slaves that failed to ack AL_STATUS.
            constexpr uint8_t ESM_MAX_RETRIES = 3;
            if (++esm_retries_ < ESM_MAX_RETRIES) {
                esm_phase_ = EsmPhase::RequestWrite;
            } else {
                esm_phase_ = EsmPhase::Error;
                state_.store(State::Fault, std::memory_order_release);
            }
        }
        break;
    }
    case EsmPhase::Settled: {
        state_.store(al_to_master_state(esm_target_), std::memory_order_release);
        esm_phase_ = EsmPhase::Idle;
        break;
    }
    case EsmPhase::Error:
        // Stay put — a future pass will read 0x0134 and surface the code.
        break;
    }
}

void Master::cycle_lrw() {
    // Exchange the process-data image with a single LRW datagram at logical
    // address 0. Phase C: per-slave slot width comes from the slave's
    // pdo_layout (rx_size_bytes / tx_size_bytes) populated by bus_config
    // from the ESI catalog. The on-wire slot is sized to max(rx, tx) so
    // both directions fit. Check the frame budget again at runtime.
    //
    // RX entries are packed at the layout-derived offsets relative to the
    // slot start; NOT_MAPPED = 0xFF skips the field for this PDO pair.
    // Skipping a slave with zero size keeps cycle_lrw idempotent for
    // couplers and digital-IO terminals before their layouts are set up
    // (those don't appear in LRW at all).
    if (slave_count_ == 0) return;

    check_bus_silence();
    const bool parked = drives_parked();
    FrameBuilder fb(tx_scratch_.data(), tx_scratch_.size(), BROADCAST_MAC, SRC_MAC);
    uint8_t* const payload = tx_scratch_.data() + FIRST_DATA_OFFSET;
    uint16_t expected = 0;
    size_t byte_offset = 0;
    for (size_t i = 0; i < slave_count_; ++i) {
        auto& d = slaves_[i].drive;
        // Before the slave has ever spoken to us the statusword is 0, which
        // decodes to NotReadyToSwitchOn, and the drive is kept off.
        __atomic_store_n(&d.parked, parked, __ATOMIC_RELAXED);
        d.step();

        const auto& lay = slaves_[i].pdo_layout;
        const uint8_t per_slave = (lay.rx_size_bytes > lay.tx_size_bytes)
            ? lay.rx_size_bytes : lay.tx_size_bytes;
        if (per_slave == 0) continue;
        if (byte_offset + per_slave > CYCLIC_PDO_LIMIT) {
            trip_fault("cyclic PDO image exceeds frame");
            return;
        }
        expected += slot_wkc(lay);
        uint8_t* p = payload + byte_offset;
        // Seed the slot from the per-slave RX mirror (whatever upper layers
        // staged via rx_process_data — e.g. AnalogInput passthroughs).
        const size_t mirror_seed = (per_slave <= PDO_SLOT_BYTES)
            ? per_slave : PDO_SLOT_BYTES;
        std::memcpy(p, slaves_[i].rx_process_data.data(), mirror_seed);
        if (per_slave > mirror_seed) std::memset(p + mirror_seed, 0, per_slave - mirror_seed);
        if (lay.rx_controlword_off     != 0xFF) put_u16_le(&p[lay.rx_controlword_off], d.controlword);
        if (lay.rx_mode_op_off         != 0xFF) p[lay.rx_mode_op_off] =
            static_cast<uint8_t>(static_cast<int8_t>(d.mode_op));
        if (lay.rx_target_position_off != 0xFF) put_u32_le(&p[lay.rx_target_position_off],
                                                           d.wire_target());
        if (lay.rx_target_velocity_off != 0xFF) put_u32_le(&p[lay.rx_target_velocity_off],
                                                           d.to_wire(d.target_velocity));
        if (lay.rx_target_torque_off   != 0xFF) put_u16_le(&p[lay.rx_target_torque_off],
                                                           static_cast<uint16_t>(d.target_torque));
        if (lay.rx_digital_outputs_off != 0xFF) put_u32_le(&p[lay.rx_digital_outputs_off],
                                                           d.digital_outputs);
        const size_t rx_take = (lay.rx_size_bytes <= PDO_SLOT_BYTES)
            ? lay.rx_size_bytes : PDO_SLOT_BYTES;
        if (rx_take > 0) {
            std::memcpy(slaves_[i].rx_process_data.data(), p, rx_take);
        }
        byte_offset += per_slave;
    }

    if (byte_offset == 0) return; // nothing to ship — every slave is unsized
    ++lrw_unanswered_;
    stats_.lrw_expected_wkc.store(expected, std::memory_order_relaxed);
    const uint16_t len = static_cast<uint16_t>(byte_offset);
    if (!fb.add_datagram(Cmd::LRW, next_dgram_idx(), 0, payload, len)) {
        trip_fault("cannot pack LRW");
        return;
    }
    // Pair cyclic ETG.1000 DC reference-clock distribution (FRMW 0x0910) in
    // the same Ethernet frame when a DC reference clock slave is active.
    const uint16_t ref_st = ref_clock_station_.load(std::memory_order_acquire);
    if (ref_st != 0 && !fb.add_frmw(next_dgram_idx(), ref_st, REG_DC_SYS_TIME, 8)) {
        trip_fault("cannot pack DC FRMW");
        return;
    }
    send_frame(tx_scratch_.data(), fb.finalize());
}

// The working counter is only checked when a frame comes back, so a bus that
// has gone silent needs its own check: without it motion would keep moving the
// targets and the axes would jump to them on reconnection.
void Master::check_bus_silence() noexcept {
    if (lrw_unanswered_ < LRW_SILENCE_THRESHOLD || timing_waived_.load(std::memory_order_relaxed)) return;
    if (!is_deadline_faulted()) {
        char reason[48];
        kernel::util::k_snprintf(reason, sizeof(reason), "no reply from the bus x%u",
                                 (unsigned)lrw_unanswered_);
        trip_fault(reason);
    }
    // Nothing is known about the drives until they answer again.
    for (size_t i = 0; i < slave_count_; ++i) slaves_[i].drive.statusword = 0;
}

// Task 1.2 — SDO upload support.
//
// SM0 "mailbox-out" (master -> slave) lives at physical offset 0x1000 on the
// slave; SM1 "mailbox-in" (slave -> master) lives at 0x1400. The master's
// FPRD to (station<<16)|0x1400 pulls the response mailbox. See
// devices/clearpath_ec.tsv SyncManager comment (line 24–26) for the
// per-direction offsets; sizes are the ClearPath defaults.
namespace {
constexpr uint16_t SM0_MAILBOX_OUT_OFFS = 0x1000; // master -> slave
constexpr uint16_t SM1_MAILBOX_IN_OFFS  = 0x1400; // slave -> master
constexpr uint16_t SDO_MAILBOX_LEN      = 16;     // [hdr 6][coe 2][sdo 8]
} // namespace

// A drive has one mailbox, so reads take turns. Failing at once instead made the
// bus setup take a drive for a coupler when somebody else was just reading.
bool Master::claim_upload(uint32_t timeout_us) noexcept {
    const uint64_t give_up_us = now_us() + timeout_us;
    for (;;) {
        bool expected = false;
        if (upload_busy_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) return true;
        if (!kernel::g_scheduler_ptr || !kernel::g_platform || now_us() > give_up_us) return false;
        kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
    }
}

bool Master::upload_sdo(uint16_t station_addr, uint16_t index, uint8_t sub,
                        uint8_t out[4], uint8_t* out_bytes,
                        uint32_t timeout_us,
                        uint32_t* abort_code) noexcept {
    if (!out || !out_bytes) return false;

    if (!claim_upload(timeout_us)) {
        if (abort_code) *abort_code = 0;
        return false;
    }

    // Fire the request via the existing SDO-download-style frame builder —
    // we reuse build_sdo_upload_request which takes the same station/index/sub
    // shape. Fire-and-forget: the slave will write the response into SM1 and
    // the cycle loop's service_sdo_upload() will pull it.
    extern size_t build_sdo_upload_request(uint8_t*, size_t,
                                           const uint8_t[6], const uint8_t[6],
                                           uint16_t, uint16_t, uint8_t,
                                           uint8_t&) noexcept;
    uint8_t frame[128];
    uint8_t cnt = next_sdo_counter();
    size_t n = build_sdo_upload_request(frame, sizeof(frame),
                                        BROADCAST_MAC, SRC_MAC,
                                        station_addr, index, sub,
                                        cnt);
    if (!n || !send_frame(frame, n)) {
        upload_busy_.store(false, std::memory_order_release);
        if (abort_code) *abort_code = 0;
        return false;
    }
    stats_.sdo_tx.fetch_add(1, std::memory_order_relaxed);

    // Publish the slot so the cycle loop starts polling SM1.
    upload_station_ = station_addr;
    upload_index_   = index;
    upload_sub_     = sub;
    upload_result_bytes_ = 0;
    upload_abort_code_   = 0;
    upload_segment_request_inflight_ = false;
    upload_deadline_us_  = now_us() + timeout_us;
    upload_state_.store(UploadState::Pending, std::memory_order_release);

    // Spin-wait for the cycle loop to flip the state. Yield between polls
    // so the scheduler can actually run the ec_a thread; yield to the
    // CALLING core, not core 0 — `yield(0)` always woke core 0's
    // scheduler regardless of who called us, starving same-core callers
    // when this code ran from a non-zero CLI thread or the bus_config
    // helper migrated cores. Also bail when the deadline elapses so a
    // wedged response can't leave the caller looping forever.
    const uint32_t caller_core = kernel::g_platform
        ? kernel::g_platform->get_core_id() : 0;
    for (;;) {
        const auto s = upload_state_.load(std::memory_order_acquire);
        if (s == UploadState::Done) {
            *out_bytes = upload_result_bytes_;
            std::memcpy(out, upload_result_, 4);
            if (abort_code) *abort_code = 0;
            upload_segment_request_inflight_ = false;
            upload_state_.store(UploadState::Idle, std::memory_order_release);
            upload_busy_.store(false, std::memory_order_release);
            return true;
        }
        if (s == UploadState::Error) {
            *out_bytes = 0;
            if (abort_code) *abort_code = upload_abort_code_;
            upload_segment_request_inflight_ = false;
            upload_state_.store(UploadState::Idle, std::memory_order_release);
            upload_busy_.store(false, std::memory_order_release);
            return false;
        }
        if (now_us() > upload_deadline_us_) {
            *out_bytes = 0;
            if (abort_code) *abort_code = 0;
            upload_segment_request_inflight_ = false;
            upload_state_.store(UploadState::Idle, std::memory_order_release);
            upload_busy_.store(false, std::memory_order_release);
            return false;
        }
        if (kernel::g_scheduler_ptr) kernel::g_scheduler_ptr->yield(caller_core);
    }
}

bool Master::upload_sdo_start(uint16_t station_addr, uint16_t index, uint8_t sub,
                              uint32_t timeout_us) noexcept {
    bool expected = false;
    if (!upload_busy_.compare_exchange_strong(expected, true,
                                              std::memory_order_acq_rel)) {
        return false; // another upload in flight
    }
    extern size_t build_sdo_upload_request(uint8_t*, size_t,
                                           const uint8_t[6], const uint8_t[6],
                                           uint16_t, uint16_t, uint8_t,
                                           uint8_t&) noexcept;
    uint8_t frame[128];
    uint8_t cnt = next_sdo_counter();
    const size_t n = build_sdo_upload_request(frame, sizeof(frame),
                                              BROADCAST_MAC, SRC_MAC,
                                              station_addr, index, sub,
                                              cnt);
    if (!n || !send_frame(frame, n)) {
        upload_busy_.store(false, std::memory_order_release);
        return false;
    }
    stats_.sdo_tx.fetch_add(1, std::memory_order_relaxed);
    upload_station_ = station_addr;
    upload_index_   = index;
    upload_sub_     = sub;
    upload_result_bytes_ = 0;
    upload_abort_code_   = 0;
    upload_segment_request_inflight_ = false;
    upload_deadline_us_  = now_us() + timeout_us;
    upload_state_.store(UploadState::Pending, std::memory_order_release);
    return true;
}

bool Master::send_sdo_download_tracked(uint16_t station_addr,
                                       uint16_t index, uint8_t sub,
                                       const uint8_t* data, uint8_t len_bytes,
                                       std::atomic<uint8_t>* completion_state,
                                       uint32_t* abort_code,
                                       uint32_t timeout_us) noexcept {
    // Two-phase publication: CAS-claim dl_busy_, populate all slot fields and
    // transmit BEFORE release-storing dl_armed_=true. Prevents service_sdo_download
    // on the RT core from observing a half-initialised slot or stale deadline.
    bool expected = false;
    if (!dl_busy_.compare_exchange_strong(expected, true,
                                          std::memory_order_acq_rel,
                                          std::memory_order_relaxed)) {
        return false;
    }
    if (completion_state) completion_state->store(0, std::memory_order_release);
    if (abort_code) *abort_code = 0;
    dl_station_     = station_addr;
    dl_index_       = index;
    dl_sub_         = sub;
    dl_completion_  = completion_state;
    dl_abort_code_  = abort_code;
    dl_deadline_us_ = now_us() + timeout_us;
    if (!send_sdo_download(station_addr, index, sub, data, len_bytes)) {
        if (completion_state) completion_state->store(2, std::memory_order_release);
        dl_completion_ = nullptr;
        dl_abort_code_ = nullptr;
        dl_busy_.store(false, std::memory_order_release);
        return false;
    }
    dl_armed_.store(true, std::memory_order_release);
    return true;
}

bool Master::download_sdo(uint16_t station_addr, uint16_t index, uint8_t sub,
                          const uint8_t* data, uint8_t len_bytes, uint32_t* abort_code) noexcept {
    constexpr uint32_t ANSWER_US = 500'000;
    if (abort_code) *abort_code = 0;
    if (!kernel::g_scheduler_ptr || !kernel::g_platform) return false;
    for (int tries = 0; tries < 3; ++tries) {
        std::atomic<uint8_t> state{0};
        uint32_t refused = 0;
        const uint64_t give_up_us = now_us() + ANSWER_US;   // for somebody else's write to end
        while (!send_sdo_download_tracked(station_addr, index, sub, data, len_bytes,
                                          &state, &refused, ANSWER_US)) {
            if (now_us() > give_up_us) return false;
            kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
        }
        // The cyclic thread always ends this, by its own time limit if need be.
        while (state.load(std::memory_order_acquire) == 0) {
            kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
        }
        if (state.load(std::memory_order_acquire) == 1) return true;
        if (refused != 0) {
            if (abort_code) *abort_code = refused;
            return false;
        }
    }
    return false;
}

// The caller may be gone as soon as it sees the result, so that comes last.
void Master::finish_sdo_download(uint8_t result, uint32_t abort_code) noexcept {
    auto* done = dl_completion_;
    if (dl_abort_code_) *dl_abort_code_ = abort_code;
    dl_completion_ = nullptr;
    dl_abort_code_ = nullptr;
    dl_armed_.store(false, std::memory_order_release);
    dl_busy_.store(false, std::memory_order_release);
    if (done) done->store(result, std::memory_order_release);
}

void Master::service_sdo_download() noexcept {
    if (!dl_armed_.load(std::memory_order_acquire)) return;
    // Poll SM1 mailbox for the slave's CoE response. Most slaves answer
    // an expedited download in <2 cycles; we issue one FPRD per cycle
    // until something lands or the deadline expires.
    {
        FrameBuilder fb(tx_scratch_.data(), tx_scratch_.size(),
                        BROADCAST_MAC, SRC_MAC);
        uint8_t pad[SDO_MAILBOX_LEN] = {};
        const uint32_t addr = (static_cast<uint32_t>(dl_station_) << 16)
                            | sm1_mbox_in_for(dl_station_);
        if (fb.add_datagram(Cmd::FPRD, next_dgram_idx(), addr, pad, SDO_MAILBOX_LEN)) {
            send_frame(tx_scratch_.data(), fb.finalize());
        }
    }
    if (now_us() <= dl_deadline_us_) return;
    finish_sdo_download(2, 0);   // 0 = no answer
}

bool Master::on_sdo_download_response(uint16_t station, uint8_t cmd,
                                      uint16_t index, uint8_t sub,
                                      uint32_t abort_code) noexcept {
    if (!dl_armed_.load(std::memory_order_acquire)) return false;
    if (station != dl_station_ || index != dl_index_ || sub != dl_sub_) return false;
    // CoE: cmd 0x60 = download confirm; cmd 0x80 = abort.
    const bool confirmed = (cmd & 0xE0) == 0x60;
    finish_sdo_download(confirmed ? 1 : 2, confirmed ? 0 : abort_code);
    return true;
}

bool Master::enqueue_sdo_upload(const SdoRequest& req) noexcept {
    if (!req.out_data || !req.out_bytes || !req.completion_state) return false;
    const size_t head = sdo_queue_head_.load(std::memory_order_acquire);
    const size_t tail = sdo_queue_tail_.load(std::memory_order_relaxed);
    if (((tail + 1) % SDO_QUEUE_DEPTH) == head) {
        // Queue full — caller is firing faster than the master can drain.
        return false;
    }
    sdo_queue_[tail] = req;
    req.completion_state->store(0, std::memory_order_release);
    sdo_queue_tail_.store((tail + 1) % SDO_QUEUE_DEPTH,
                          std::memory_order_release);
    return true;
}

size_t Master::sdo_queue_depth() const noexcept {
    const size_t head = sdo_queue_head_.load(std::memory_order_acquire);
    const size_t tail = sdo_queue_tail_.load(std::memory_order_acquire);
    return (tail + SDO_QUEUE_DEPTH - head) % SDO_QUEUE_DEPTH;
}

void Master::service_sdo_queue() noexcept {
    // If a request is in flight, poll it.
    if (sdo_request_in_flight_) {
        uint8_t buf[4]{};
        uint8_t bytes = 0;
        uint32_t abort = 0;
        const int r = upload_sdo_poll(buf, &bytes, &abort);
        if (r == 0) return;  // still pending
        // Copy result into caller's slot and signal completion.
        if (r > 0 && sdo_active_request_.out_data) {
            for (uint8_t i = 0; i < 4; ++i) sdo_active_request_.out_data[i] = buf[i];
        }
        if (sdo_active_request_.out_bytes) *sdo_active_request_.out_bytes = (r > 0 ? bytes : 0);
        if (sdo_active_request_.abort_code) *sdo_active_request_.abort_code = (r > 0 ? 0 : abort);
        if (sdo_active_request_.completion_state) {
            sdo_active_request_.completion_state->store(
                r > 0 ? 1u : 2u, std::memory_order_release);
        }
        sdo_request_in_flight_ = false;
        sdo_active_request_ = SdoRequest{};
    }
    // No in-flight: peek the head of the queue. Only pop once upload_sdo_start
    // actually claims the slot, so transient contention with a blocking CLI
    // upload defers the queued item to the next cycle instead of dropping it.
    const size_t head = sdo_queue_head_.load(std::memory_order_acquire);
    const size_t tail = sdo_queue_tail_.load(std::memory_order_acquire);
    if (head == tail) return;  // empty
    if (upload_busy_.load(std::memory_order_acquire)) return; // try next cycle
    SdoRequest req = sdo_queue_[head];
    if (!upload_sdo_start(req.station, req.index, req.sub, req.timeout_us)) {
        return; // raced with another caller; keep queued for next cycle
    }
    sdo_queue_head_.store((head + 1) % SDO_QUEUE_DEPTH,
                          std::memory_order_release);
    sdo_active_request_ = req;
    sdo_request_in_flight_ = true;
}

int Master::upload_sdo_poll(uint8_t out[4], uint8_t* out_bytes,
                            uint32_t* abort_code) noexcept {
    if (!out || !out_bytes) return -1;
    const auto s = upload_state_.load(std::memory_order_acquire);
    if (s == UploadState::Done) {
        *out_bytes = upload_result_bytes_;
        std::memcpy(out, upload_result_, 4);
        if (abort_code) *abort_code = 0;
        upload_segment_request_inflight_ = false;
        upload_state_.store(UploadState::Idle, std::memory_order_release);
        upload_busy_.store(false, std::memory_order_release);
        return 1;
    }
    if (s == UploadState::Error) {
        *out_bytes = 0;
        if (abort_code) *abort_code = upload_abort_code_;
        upload_segment_request_inflight_ = false;
        upload_state_.store(UploadState::Idle, std::memory_order_release);
        upload_busy_.store(false, std::memory_order_release);
        return -1;
    }
    if (now_us() > upload_deadline_us_) {
        *out_bytes = 0;
        if (abort_code) *abort_code = 0;
        upload_segment_request_inflight_ = false;
        upload_state_.store(UploadState::Idle, std::memory_order_release);
        upload_busy_.store(false, std::memory_order_release);
        return -1;
    }
    return 0; // still pending
}

size_t Master::upload_sdo_segmented(uint16_t station_addr,
                                    uint16_t index, uint8_t sub,
                                    uint8_t* out, size_t cap,
                                    uint32_t timeout_us,
                                    uint32_t* abort_code) noexcept {
    if (!out || cap == 0) return 0;
    if (cap > UPLOAD_RESULT_CAP) cap = UPLOAD_RESULT_CAP;

    if (!claim_upload(timeout_us)) {
        if (abort_code) *abort_code = 0;
        return 0;
    }

    extern size_t build_sdo_upload_request(uint8_t*, size_t,
                                           const uint8_t[6], const uint8_t[6],
                                           uint16_t, uint16_t, uint8_t,
                                           uint8_t&) noexcept;
    uint8_t frame[128];
    uint8_t cnt = next_sdo_counter();
    const size_t n = build_sdo_upload_request(frame, sizeof(frame),
        BROADCAST_MAC, SRC_MAC, station_addr, index, sub, cnt);
    if (!n || !send_frame(frame, n)) {
        upload_busy_.store(false, std::memory_order_release);
        if (abort_code) *abort_code = 0;
        return 0;
    }
    stats_.sdo_tx.fetch_add(1, std::memory_order_relaxed);

    upload_station_          = station_addr;
    upload_index_            = index;
    upload_sub_              = sub;
    upload_result_bytes_     = 0;
    upload_total_expected_   = 0;
    upload_abort_code_       = 0;
    upload_segment_toggle_   = false;
    upload_segment_request_inflight_ = false;
    upload_deadline_us_      = now_us() + timeout_us;
    upload_state_.store(UploadState::Pending, std::memory_order_release);

    for (;;) {
        if (now_us() > upload_deadline_us_) {
            upload_abort_code_ = 0;
            upload_segment_request_inflight_ = false;
            upload_state_.store(UploadState::Idle, std::memory_order_release);
            upload_busy_.store(false, std::memory_order_release);
            if (abort_code) *abort_code = 0;
            return 0;
        }
        const auto s = upload_state_.load(std::memory_order_acquire);
        if (s == UploadState::Done) {
            const size_t take = (upload_result_bytes_ < cap)
                ? upload_result_bytes_ : cap;
            std::memcpy(out, upload_result_, take);
            if (abort_code) *abort_code = 0;
            upload_segment_request_inflight_ = false;
            upload_state_.store(UploadState::Idle, std::memory_order_release);
            upload_busy_.store(false, std::memory_order_release);
            return take;
        }
        if (s == UploadState::Error) {
            if (abort_code) *abort_code = upload_abort_code_;
            upload_segment_request_inflight_ = false;
            upload_state_.store(UploadState::Idle, std::memory_order_release);
            upload_busy_.store(false, std::memory_order_release);
            return 0;
        }
        if (kernel::g_scheduler_ptr && kernel::g_platform)
            kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
    }
}

// Task 1.3 — expedited-upload helper: read one 32-bit field from OD `index`
// sub `sub`. Returns true iff the read completes within the per-call timeout
// and the response carries 4 bytes. Packs little-endian.
static inline bool upload_u8(Master& m, uint16_t station,
                             uint16_t index, uint8_t sub,
                             uint8_t* out) noexcept {
    return upload_scalar<uint8_t>(m, station, index, sub, out, 1);
}
static inline bool upload_u16(Master& m, uint16_t station,
                              uint16_t index, uint8_t sub,
                              uint16_t* out) noexcept {
    return upload_scalar<uint16_t>(m, station, index, sub, out, 2);
}
static inline bool upload_u32(Master& m, uint16_t station,
                              uint16_t index, uint8_t sub,
                              uint32_t* out) noexcept {
    return upload_scalar<uint32_t>(m, station, index, sub, out, 4);
}

bool Master::probe_slave_identity(uint16_t station_addr,
                                  uint32_t expect_vendor,
                                  uint32_t expect_product,
                                  uint32_t expect_revision,
                                  uint32_t* out_vendor,
                                  uint32_t* out_product,
                                  uint32_t* out_revision,
                                  uint32_t* out_serial) noexcept {
    uint32_t vid = 0, pid = 0, rev = 0, ser = 0;
    if (!upload_u32(*this, station_addr, 0x1018, 0x01, &vid)) return false;
    if (!upload_u32(*this, station_addr, 0x1018, 0x02, &pid)) return false;
    if (!upload_u32(*this, station_addr, 0x1018, 0x03, &rev)) return false;
    // Serial is optional — don't fail the probe if the slave doesn't publish it.
    (void)upload_u32(*this, station_addr, 0x1018, 0x04, &ser);

    if (out_vendor)   *out_vendor   = vid;
    if (out_product)  *out_product  = pid;
    if (out_revision) *out_revision = rev;
    if (out_serial)   *out_serial   = ser;

    if (expect_vendor   && vid != expect_vendor)   return false;
    if (expect_product  && pid != expect_product)  return false;
    if (expect_revision && rev != expect_revision) return false;
    return true;
}

bool Master::probe_encoder_resolution(uint16_t station_addr,
                                      uint32_t* out_increments,
                                      uint32_t* out_motor_revs,
                                      uint32_t* out_counts_per_rev) noexcept {
    uint32_t inc = 0, revs = 0;
    if (!upload_u32(*this, station_addr, 0x608F, 0x01, &inc))  return false;
    if (!upload_u32(*this, station_addr, 0x608F, 0x02, &revs)) return false;
    if (revs == 0) return false;
    if (out_increments)     *out_increments     = inc;
    if (out_motor_revs)     *out_motor_revs     = revs;
    if (out_counts_per_rev) *out_counts_per_rev = inc / revs;
    return true;
}

uint32_t Master::to_drive_counts(uint16_t station_addr, int32_t units) const noexcept {
    for (size_t i = 0; i < slave_count_; ++i) {
        if (slaves_[i].station_addr == station_addr) return slaves_[i].drive.to_wire(units);
    }
    return static_cast<uint32_t>(units);
}

size_t Master::push_software_limits(uint16_t station_addr,
                                    int32_t neg_limit,
                                    int32_t pos_limit) noexcept {
    // 0x607D:1 min, 0x607D:2 max. Both i32. CiA-402 §7.4.4 — these are
    // interpreted relative to the 0x607C home offset, so homing should
    // anchor the axis before these land.
    uint8_t data[4] = {};
    size_t sent = 0;
    put_u32_le(data, to_drive_counts(station_addr, neg_limit));
    if (send_sdo_download(station_addr, 0x607D, 0x01, data, 4)) ++sent;
    put_u32_le(data, to_drive_counts(station_addr, pos_limit));
    if (send_sdo_download(station_addr, 0x607D, 0x02, data, 4)) ++sent;
    return sent;
}

// -----------------------------------------------------------------------------
// Drive-side homing — see master.hpp for the contract.
// -----------------------------------------------------------------------------

namespace {
constexpr uint16_t SW_HOMING_ATTAINED = cia402::SW_OP_MODE_SPECIFIC12;
constexpr uint16_t SW_HOMING_ERROR    = cia402::SW_OP_MODE_SPECIFIC13;
constexpr uint64_t HOMING_STEP_TIMEOUT_US  = 2'000'000;
constexpr uint64_t HOMING_STILL_US         = 20'000;
constexpr uint64_t HOMING_START_TIMEOUT_US = 1'000'000;

// The drive takes its present position as home, without a search.
constexpr bool homing_is_instant(int8_t method) noexcept {
    return method == 35 || method == 37;
}
} // namespace

bool Master::homing_start(uint16_t station_addr,
                          int8_t   method,
                          uint32_t fast_speed_cps,
                          uint32_t slow_speed_cps,
                          uint32_t accel_cps2,
                          int32_t  offset_counts,
                          uint16_t hardstop_torque_permille,
                          uint32_t timeout_ms) noexcept {
    kernel::core::ScopedLock lock(homing_lock_);
    auto refuse = [this](const char* why) noexcept {
        homing_message_.store(why, std::memory_order_release);
        return false;
    };
    if (homing_busy()) return refuse("Drive still busy, try again");
    if (is_deadline_faulted()) return refuse("Clear the alarm first");
    size_t slot = 0;
    while (slot < slave_count_ && slaves_[slot].station_addr != station_addr) ++slot;
    if (slot >= slave_count_ || slaves_[slot].pdo_layout.rx_controlword_off == 0xFF) {
        return refuse("No servo drive at that address");
    }
    // A drive parked by a trip needs a RESET first, not a homing command.
    const auto& drive = slaves_[slot].drive;
    if (state() != State::Op || drives_parked() || !drive.power_requested() ||
        drive.is_tripped()) {
        return refuse("Drives are not enabled, press RESET");
    }

    homing_req_ = HomingRequest{slot, method, fast_speed_cps, slow_speed_cps, accel_cps2,
                                offset_counts, hardstop_torque_permille};
    homing_ok_          = false;
    homing_param_       = 0;
    homing_deadline_us_ = now_us() + static_cast<uint64_t>(timeout_ms) * 1000ULL;
    homing_enter(HomingStep::Claim);
    homing_cancel_.store(false, std::memory_order_relaxed);
    homing_message_.store("Homing", std::memory_order_relaxed);
    homing_state_.store(HomingState::Running, std::memory_order_release);
    homing_reported_.store(false, std::memory_order_release);
    homing_busy_.store(true, std::memory_order_release);
    return true;
}

void Master::homing_cancel() noexcept {
    homing_cancel_.store(true, std::memory_order_release);
    homing_publish(HomingState::Cancelled, "Homing stopped");
}

// Only the first result of a run counts.
void Master::homing_publish(HomingState result, const char* message) noexcept {
    if (homing_reported_.exchange(true, std::memory_order_acq_rel)) return;
    homing_message_.store(message, std::memory_order_release);
    homing_state_.store(result, std::memory_order_release);
}

void Master::homing_enter(HomingStep step) noexcept {
    homing_step_        = step;
    homing_step_us_     = now_us();
    homing_step_cycles_ = 0;
    homing_rest_us_     = 0;
}

// Ends the search. The drive still has to stop and go back to CSP, so success
// is not reported yet; anything else is.
void Master::homing_leave(HomingState result, const char* message) noexcept {
    slaves_[homing_req_.slot].drive.homing_start = false;
    homing_ok_ = result == HomingState::Attained;
    if (!homing_ok_) homing_publish(result, message);
    homing_enter(HomingStep::Standstill);
}

// One acknowledged SDO write: 0 = in progress, 1 = accepted, -1 = refused or no
// answer. The mailbox holds one request, so plain back-to-back writes can be
// lost without a trace, and the drive would home with its old settings.
int Master::homing_write(uint16_t index, uint8_t sub, uint32_t value, uint8_t bytes) noexcept {
    if (!homing_write_sent_) {
        uint8_t data[4] = {};
        put_u32_le(data, value);
        homing_write_sent_ = send_sdo_download_tracked(
            slaves_[homing_req_.slot].station_addr, index, sub, data, bytes,
            &homing_write_state_, &homing_write_abort_, 100'000);
        return 0;                       // not sent = slot in use, try again
    }
    const uint8_t st = homing_write_state_.load(std::memory_order_acquire);
    if (st == 0) return 0;
    homing_write_sent_ = false;
    if (st == 1) { homing_write_tries_ = 0; return 1; }
    if (homing_write_abort_ == 0 && ++homing_write_tries_ < 3) return 0;   // no answer
    homing_write_tries_ = 0;
    return -1;
}

// Is the drive in `mode`? 0 = not known yet, 1 = yes, -1 = no or no answer.
int Master::homing_mode_is(cia402::Mode mode) noexcept {
    const auto& s = slaves_[homing_req_.slot];
    if (s.pdo_layout.tx_mode_op_display_off != 0xFF) {
        return s.drive.mode_op_display == mode ? 1 : -1;
    }
    if (!homing_read_sent_) {
        homing_read_sent_ = upload_sdo_start(s.station_addr, 0x6061, 0x00, 100'000);
        return 0;
    }
    uint8_t buf[4] = {};
    uint8_t bytes  = 0;
    const int r = upload_sdo_poll(buf, &bytes);
    if (r == 0) return 0;
    homing_read_sent_ = false;
    return r > 0 && bytes >= 1 &&
           static_cast<int8_t>(buf[0]) == static_cast<int8_t>(mode) ? 1 : -1;
}

bool Master::homing_still(int32_t pos, int32_t tolerance) noexcept {
    const uint64_t now = now_us();
    const int64_t  off = static_cast<int64_t>(pos) - homing_rest_pos_;
    if (homing_rest_us_ == 0 || off > tolerance || off < -tolerance) {
        homing_rest_pos_ = pos;
        homing_rest_us_  = now;
        return false;
    }
    return now - homing_rest_us_ >= HOMING_STILL_US;
}

void Master::service_homing() noexcept {
    if (!homing_busy()) return;
    auto&       s    = slaves_[homing_req_.slot];
    auto&       d    = s.drive;
    const auto& req  = homing_req_;
    const bool  live = d.state == cia402::State::OperationEnabled;
    const uint64_t now = now_us();
    const uint64_t in_step = now - homing_step_us_;
    ++homing_step_cycles_;

    if (homing_step_ < HomingStep::Standstill) {
        const char* why = nullptr;
        if (homing_cancel_.load(std::memory_order_acquire)) why = "Homing stopped";
        else if (is_deadline_faulted()) why = "Bus fault during homing";
        else if (!s.present || state() != State::Op) why = "Drive lost during homing";
        else if ((machine::g_registry.safety_mask() &
                  (machine::Registry::SAFETY_ESTOP |
                   machine::Registry::SAFETY_DOOR_INTERLOCK)) != 0)
            why = "Door or E-stop opened";
        else if (homing_step_ != HomingStep::Claim && !live) why = "Drive stopped during homing";
        else if (now > homing_deadline_us_) why = "Homing timed out";
        if (why) {
            if (homing_step_ == HomingStep::Claim) {   // nothing sent or claimed yet
                homing_publish(HomingState::Failed, why);
                homing_busy_.store(false, std::memory_order_release);
                return;
            }
            homing_leave(HomingState::Failed, why);
        }
    }

    switch (homing_step_) {
    case HomingStep::Claim:
        // Freezing the target of a moving axis would stop it dead.
        if (live && homing_still(d.target_position, 0)) {
            d.set_homing(true);
            homing_enter(HomingStep::Params);
        } else if (in_step > HOMING_STEP_TIMEOUT_US) {
            homing_publish(HomingState::Failed,
                           live ? "Axis is moving" : "Drive is not enabled");
            homing_busy_.store(false, std::memory_order_release);
        }
        return;
    case HomingStep::Params: {
        const struct { uint16_t index; uint8_t sub; uint32_t value; uint8_t bytes; } plan[] = {
            {0x6098, 0, static_cast<uint8_t>(req.method), 1},
            {0x6099, 1, d.to_wire(static_cast<int32_t>(req.fast_cps)), 4},
            {0x6099, 2, d.to_wire(static_cast<int32_t>(req.slow_cps)), 4},
            {0x609A, 0, d.to_wire(static_cast<int32_t>(req.accel_cps2)), 4},
            {0x607C, 0, d.to_wire(req.offset_counts), 4},
            {0x216B, 0, req.torque_permille, 2},       // ClearPath hard-stop torque
        };
        const bool hardstop = req.method == -1 || req.method == -2;
        const uint8_t count = hardstop && req.torque_permille != 0 ? 6 : 5;
        const auto& p = plan[homing_param_];
        const int r = homing_write(p.index, p.sub, p.value, p.bytes);
        if (r < 0) {
            homing_leave(HomingState::Failed,
                         p.index == 0x6098 && homing_write_abort_ != 0
                             ? "Drive does not support this method"
                             : "Drive refused the homing settings");
        } else if (r > 0 && ++homing_param_ >= count) {
            homing_enter(HomingStep::EnterMode);
        }
        break;
    }
    case HomingStep::EnterMode: {
        // 0x6060 is in the cyclic data of some PDO sets (ClearPath 0x1600) but
        // not of others (0x1601, the CSP set), which need the SDO.
        d.mode_op = cia402::Mode::Homing;
        const int r = s.pdo_layout.rx_mode_op_off != 0xFF ? 1 :
            homing_write(0x6060, 0, static_cast<uint8_t>(cia402::Mode::Homing), 1);
        if (r < 0) homing_leave(HomingState::Failed, "Drive refused homing mode");
        else if (r > 0) homing_enter(HomingStep::ConfirmMode);
        break;
    }
    case HomingStep::ConfirmMode:
        if (homing_mode_is(cia402::Mode::Homing) > 0) {
            homing_done_low_  = false;
            homing_error_low_ = false;
            d.homing_start    = true;
            homing_enter(HomingStep::Search);
        } else if (in_step > HOMING_STEP_TIMEOUT_US) {
            homing_leave(HomingState::Failed, "Drive did not enter homing mode");
        }
        break;
    case HomingStep::Search: {
        d.target_position = d.actual_position;
        // The result bits can still be set from an earlier homing, so one counts
        // only after it has been seen clear. An instant method may clear and set
        // it between two frames; there a short wait has to do.
        const uint16_t sw = d.statusword;
        const bool settled = in_step > 50'000 && homing_step_cycles_ > 10;
        if ((sw & SW_HOMING_ATTAINED) == 0) homing_done_low_  = true;
        if ((sw & SW_HOMING_ERROR) == 0)    homing_error_low_ = true;
        if ((sw & SW_HOMING_ERROR) != 0) {
            if (homing_error_low_ || settled)
                homing_leave(HomingState::Failed, "Drive reported a homing error");
        } else if ((sw & SW_HOMING_ATTAINED) != 0 && (sw & cia402::SW_TARGET_REACHED) != 0 &&
                   (homing_done_low_ || (settled && homing_is_instant(req.method)))) {
            homing_leave(HomingState::Attained, nullptr);
        } else if (!homing_done_low_ && in_step > HOMING_START_TIMEOUT_US) {
            homing_leave(HomingState::Failed, "Drive did not start homing");
        }
        break;
    }
    case HomingStep::Standstill: {
        d.homing_start    = false;
        // Until the drive has left CSP its target must stay where it is.
        if (homing_write_sent_) {
            homing_write_sent_ = homing_write_state_.load(std::memory_order_acquire) == 0;
            break;
        }
        homing_write_tries_ = 0;
        if (homing_still(d.actual_position, 5) || in_step > HOMING_STEP_TIMEOUT_US) {
            homing_hold_ = d.mode_op == cia402::Mode::Homing ? d.actual_position
                                                             : d.target_position;
            homing_enter(HomingStep::LeaveMode);
        }
        break;
    }
    case HomingStep::LeaveMode: {
        d.mode_op = cia402::Mode::CyclicSyncPosition;
        const int r = s.pdo_layout.rx_mode_op_off != 0xFF ? 1 :
            homing_write(0x6060, 0, static_cast<uint8_t>(cia402::Mode::CyclicSyncPosition), 1);
        if (r != 0) homing_enter(HomingStep::ConfirmCsp);   // refused: the check below repeats it
        break;
    }
    case HomingStep::ConfirmCsp:
        if (homing_mode_is(cia402::Mode::CyclicSyncPosition) > 0) {
            if (homing_ok_ && live) homing_publish(HomingState::Attained, "Homing attained");
            else homing_publish(HomingState::Failed, "Drive stopped during homing");
            if (!live) homing_hold_ = d.actual_position;
            __atomic_store_n(&d.target_position, homing_hold_, __ATOMIC_RELAXED);
            d.set_homing(false);
            homing_busy_.store(false, std::memory_order_release);
            return;
        }
        if (in_step > HOMING_STEP_TIMEOUT_US) {
            // Motion never gets a drive back that is not in CSP; keep trying.
            homing_publish(HomingState::Failed, "Drive did not return to position mode");
            homing_enter(HomingStep::LeaveMode);
        }
        break;
    }

    // Follow the drive while it moves by itself or is off; hold it otherwise.
    if (!live) homing_hold_ = d.actual_position;
    if (homing_step_ >= HomingStep::LeaveMode || !live) {
        __atomic_store_n(&d.target_position, homing_hold_, __ATOMIC_RELAXED);
    } else if (homing_step_ == HomingStep::Standstill && d.mode_op == cia402::Mode::Homing) {
        __atomic_store_n(&d.target_position, d.actual_position, __ATOMIC_RELAXED);
    }
}

bool Master::run_homing_sequence(uint16_t station_addr,
                                 int8_t   method,
                                 uint32_t fast_speed_cps,
                                 uint32_t slow_speed_cps,
                                 uint32_t accel_cps2,
                                 int32_t  offset_counts,
                                 uint16_t hardstop_torque_permille,
                                 uint32_t timeout_ms) noexcept {
    if (!homing_start(station_addr, method, fast_speed_cps, slow_speed_cps, accel_cps2,
                      offset_counts, hardstop_torque_permille, timeout_ms)) return false;
    while (homing_poll() == HomingState::Running) {
        if (kernel::g_scheduler_ptr && kernel::g_platform)
            kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
    }
    return homing_poll() == HomingState::Attained;
}

bool Master::probe_homing_methods(uint16_t station_addr,
                                  int8_t* out_methods, uint8_t max,
                                  uint8_t* out_count) noexcept {
    if (!out_methods || !out_count) return false;
    *out_count = 0;

    // Subindex 0 is the count (u8 per spec; uploaded via u32 for simplicity).
    uint8_t count = 0;
    if (!upload_u8(*this, station_addr, 0x60E3, 0x00, &count)) return false;
    const uint8_t n   = count;
    const uint8_t lim = (n < max) ? n : max;

    for (uint8_t i = 0; i < lim; ++i) {
        uint8_t v = 0;
        if (!upload_u8(*this, station_addr, 0x60E3,
                        static_cast<uint8_t>(i + 1), &v)) {
            return false;
        }
        // Methods are i8 per CiA-402. Sign-extend the low byte so the
        // Teknic -1 / -2 hardstop variants decode correctly.
        out_methods[i] = static_cast<int8_t>(v);
    }
    *out_count = lim;
    return true;
}

size_t Master::push_homing_params(uint16_t station_addr,
                                  int8_t   method,
                                  uint32_t fast_speed_cps,
                                  uint32_t slow_speed_cps,
                                  uint32_t accel_cps2,
                                  int32_t  offset_counts,
                                  uint16_t hardstop_torque_permille) noexcept {
    size_t sent = 0;
    uint8_t data[4] = {};

    data[0] = static_cast<uint8_t>(method);                              // 0x6098 (i8)
    if (send_sdo_download(station_addr, 0x6098, 0x00, data, 1)) ++sent;

    put_u32_le(data, to_drive_counts(station_addr, static_cast<int32_t>(fast_speed_cps)));  // 0x6099:1 (u32)
    if (send_sdo_download(station_addr, 0x6099, 0x01, data, 4)) ++sent;

    put_u32_le(data, to_drive_counts(station_addr, static_cast<int32_t>(slow_speed_cps)));  // 0x6099:2 (u32)
    if (send_sdo_download(station_addr, 0x6099, 0x02, data, 4)) ++sent;

    put_u32_le(data, to_drive_counts(station_addr, static_cast<int32_t>(accel_cps2)));      // 0x609A (u32)
    if (send_sdo_download(station_addr, 0x609A, 0x00, data, 4)) ++sent;

    put_u32_le(data, to_drive_counts(station_addr, offset_counts));                         // 0x607C (i32)
    if (send_sdo_download(station_addr, 0x607C, 0x00, data, 4)) ++sent;

    put_u16_le(data, hardstop_torque_permille);                          // 0x216B (u16)
    if (send_sdo_download(station_addr, 0x216B, 0x00, data, 2)) ++sent;

    return sent;
}

size_t Master::broadcast_init_state() noexcept {
    // One BWR (broadcast write) to AL_CTRL with state byte = AL_INIT.
    // Uses a stack buffer rather than tx_scratch_ because CLI/external
    // threads invoke this concurrently with run_loop().
    uint8_t frame[128];
    FrameBuilder fb(frame, sizeof(frame), BROADCAST_MAC, SRC_MAC);
    uint8_t state[2] = { AL_INIT, 0 };
    if (!fb.add_datagram(Cmd::BWR, next_dgram_idx(), REG_AL_CTRL, state, 2)) return 0;
    const size_t n = fb.finalize();
    return send_frame(frame, n) ? n : 0;
}

size_t Master::configure_sm_watchdog(uint16_t station_addr,
                                     uint16_t timeout_ms) noexcept {
    // ESC registers (ETG.1000 §6.5). Divider counts at 40 ns — loading
    // `divider = 2500` gives a 100 µs timebase. `timeout_ms * 10` then
    // lands the timeout directly in those ticks. Hard-cap to fit u16.
    constexpr uint16_t REG_SM_WATCHDOG_DIVIDER = 0x0400;
    constexpr uint16_t REG_SM_WD_TIME_PD       = 0x0410;
    constexpr uint16_t REG_SM_WD_TIME_SM       = 0x0420;

    const uint16_t divider = 2500;                           // 100 µs tick
    uint32_t ticks = static_cast<uint32_t>(timeout_ms) * 10; // at 100 µs
    if (ticks > 0xFFFF) ticks = 0xFFFF;
    const uint16_t t = static_cast<uint16_t>(ticks);

    auto write_u16 = [&](uint16_t reg, uint16_t val) -> bool {
        uint8_t data[2] = {};
        put_u16_le(data, val);
        return write_esc_register(station_addr, reg, data, 2);
    };

    size_t sent = 0;
    if (write_u16(REG_SM_WATCHDOG_DIVIDER, divider)) ++sent;
    if (write_u16(REG_SM_WD_TIME_PD,       t))       ++sent;
    if (write_u16(REG_SM_WD_TIME_SM,       t))       ++sent;
    return sent;
}

// Task 3.3 — Distributed Clocks SYNC0 configuration via ESC registers, each
// write acknowledged by the slave.
size_t Master::configure_dc_sync0(uint16_t station_addr,
                                  uint16_t assign_activate,
                                  uint32_t sync0_cycle_time_ns,
                                  uint32_t shift_time_ns) noexcept {
    // ESC register offsets (ETG.1000, 6.7). All little-endian.
    constexpr uint16_t REG_DC_SYNC_ACT      = 0x0980; // u16 AssignActivate
    constexpr uint16_t REG_DC_SYNC0_START   = 0x0990; // u64 ns (absolute start)
    constexpr uint16_t REG_DC_SYNC0_CYCLE   = 0x09A0; // u32 ns
    constexpr uint16_t REG_DC_SYNC1_CYCLE   = 0x09A4; // u32 ns (0 = disable)

    auto write_fpwr = [&](uint16_t reg, const uint8_t* data, uint8_t len) -> bool {
        return write_esc_register(station_addr, reg, data, len);
    };

    size_t sent = 0;
    uint8_t buf4[4] = {};

    // SYNC0 cycle time (ns).
    put_u32_le(buf4, sync0_cycle_time_ns);
    if (write_fpwr(REG_DC_SYNC0_CYCLE, buf4, 4)) ++sent;

    // SYNC1 disabled — cycle time 0.
    put_u32_le(buf4, 0);
    if (write_fpwr(REG_DC_SYNC1_CYCLE, buf4, 4)) ++sent;

    // SYNC0 start time must be an absolute DC system time, and still ahead when the
    // pulses are switched on, or they never come. Read the slave's local DC clock,
    // go forward by the lead, round up to a cycle boundary and add the shift margin.
    // Switching on (AssignActivate from ESI, 0x0300 for the ClearPath-EC DC-Sync
    // OpMode) comes last, when the other registers are programmed. If the answers
    // took longer than the lead, again with a longer one.
    uint64_t lead_us = 100'000;
    bool started = false;
    for (int tries = 0; !started && tries < 3; ++tries, lead_us *= 4) {
        uint8_t buf2[2] = {};
        if (tries > 0 && !write_fpwr(REG_DC_SYNC_ACT, buf2, 2)) break;
        const uint64_t asked_us = now_us();
        uint8_t dc_raw[8] = {};
        if (!read_esc_register(station_addr, 0x0910, dc_raw, sizeof(dc_raw), ESC_ANSWER_US)) break;
        uint64_t dc_now = 0;
        for (uint8_t i = 0; i < sizeof(dc_raw); ++i) {
            dc_now |= static_cast<uint64_t>(dc_raw[i]) << (8u * i);
        }
        const uint64_t cycle = sync0_cycle_time_ns ? sync0_cycle_time_ns : 1u;
        const uint64_t start = ((dc_now + lead_us * 1000u) / cycle + 1u) * cycle + shift_time_ns;
        uint8_t buf8[8] = {};
        put_u64_le(buf8, start);   // full 64-bit absolute start time
        if (!write_fpwr(REG_DC_SYNC0_START, buf8, 8)) break;
        put_u16_le(buf2, assign_activate);
        if (!write_fpwr(REG_DC_SYNC_ACT, buf2, 2)) break;
        started = now_us() - asked_us < lead_us;
    }
    if (started) sent += 2;

    // Latch dc_enabled on the matching slave so the cyclic drift sampler
    // knows to round-robin this slave. Designate the first DC-capable slave
    // as the bus DC reference clock (ref_clock_station_) for cyclic FRMW
    // (0x0910) distribution.
    for (size_t i = 0; i < slave_count_; ++i) {
        if (slaves_[i].station_addr == station_addr) {
            slaves_[i].dc_enabled       = true;
            slaves_[i].dc_have_baseline = false;
            slaves_[i].dc_last_offset_ns = 0;
            uint16_t expected_ref = 0;
            (void)ref_clock_station_.compare_exchange_strong(
                expected_ref, station_addr, std::memory_order_acq_rel);
            break;
        }
    }

    return sent;
}

void Master::service_sdo_upload() noexcept {
    const auto st = upload_state_.load(std::memory_order_acquire);
    if (st != UploadState::Pending && st != UploadState::FetchSegment) return;

    if (now_us() > upload_deadline_us_) {
        upload_abort_code_ = 0;
        upload_segment_request_inflight_ = false;
        upload_state_.store(UploadState::Error, std::memory_order_release);
        return;
    }

    // When in FetchSegment, alternate each cycle between sending a segment
    // request (FPWR SM0) and polling SM1. Cheap: use toggle_ state — bit 0
    // of the cycle counter is fine since we're single-threaded here.
    if (st == UploadState::FetchSegment && !upload_segment_request_inflight_) {
        // First segment request after initiate response.
        extern size_t build_sdo_upload_segment_request(uint8_t*, size_t,
                                                       const uint8_t[6], const uint8_t[6],
                                                       uint16_t, bool, uint8_t&) noexcept;
        uint8_t frame[128];
        uint8_t cnt = next_sdo_counter();
        const size_t n = build_sdo_upload_segment_request(frame, sizeof(frame),
            BROADCAST_MAC, SRC_MAC, upload_station_,
            upload_segment_toggle_, cnt);
        if (n && send_frame(frame, n)) upload_segment_request_inflight_ = true;
        // Fall through to also emit an FPRD so we can catch the response
        // in the same cycle if the slave is fast.
    }

    // Always emit an FPRD SM1 — it's how responses come back.
    FrameBuilder fb(tx_scratch_.data(), tx_scratch_.size(), BROADCAST_MAC, SRC_MAC);
    uint8_t pad[SDO_MAILBOX_LEN] = {};
    const uint32_t addr = (static_cast<uint32_t>(upload_station_) << 16)
                        | sm1_mbox_in_for(upload_station_);
    if (!fb.add_datagram(Cmd::FPRD, next_dgram_idx(), addr, pad, SDO_MAILBOX_LEN)) return;
    send_frame(tx_scratch_.data(), fb.finalize());
}

void Master::service_esc_read() noexcept {
    const auto st = esc_read_state_.load(std::memory_order_acquire);
    if (st != EscReadState::Pending) return;
    if (now_us() > esc_read_deadline_us_) {
        esc_read_state_.store(EscReadState::Error,
                              std::memory_order_release);
        return;
    }

    FrameBuilder fb(tx_scratch_.data(), tx_scratch_.size(),
                    BROADCAST_MAC, SRC_MAC);
    uint8_t pad[8] = {};
    const uint32_t addr = (static_cast<uint32_t>(esc_read_station_) << 16)
                        | esc_read_reg_;
    // Sent again every cycle until it is answered, so a lost frame costs nothing.
    if (!fb.add_datagram(esc_write_ ? Cmd::FPWR : Cmd::FPRD, next_dgram_idx(), addr,
                         esc_write_ ? esc_read_buf_ : pad, esc_read_len_)) {
        return;
    }
    send_frame(tx_scratch_.data(), fb.finalize());
}

bool Master::begin_esc_read(uint16_t station_addr, uint16_t reg,
                            uint8_t len, uint32_t timeout_us, const uint8_t* write) noexcept {
    if (len == 0 || len > sizeof(esc_read_buf_)) return false;
    bool expected = false;
    if (!esc_read_busy_.compare_exchange_strong(expected, true,
                                                std::memory_order_acq_rel)) {
        return false;  // a read is already in flight
    }
    esc_read_station_ = station_addr;
    esc_read_reg_ = reg;
    esc_read_len_ = len;
    std::memset(esc_read_buf_, 0, sizeof(esc_read_buf_));
    esc_write_ = write != nullptr;
    if (write) std::memcpy(esc_read_buf_, write, len);
    esc_read_deadline_us_ = now_us() + timeout_us;
    esc_read_state_.store(EscReadState::Pending, std::memory_order_release);
    return true;
}

int Master::poll_esc_read(uint8_t* out, uint8_t len) noexcept {
    const auto s = esc_read_state_.load(std::memory_order_acquire);
    if (s == EscReadState::Done) {
        if (out && len <= sizeof(esc_read_buf_)) std::memcpy(out, esc_read_buf_, len);
        esc_read_state_.store(EscReadState::Idle, std::memory_order_release);
        esc_read_busy_.store(false, std::memory_order_release);
        return 1;
    }
    if (s == EscReadState::Error) {
        esc_read_state_.store(EscReadState::Idle, std::memory_order_release);
        esc_read_busy_.store(false, std::memory_order_release);
        return -1;
    }
    return 0;  // still pending
}

bool Master::read_esc_register(uint16_t station_addr, uint16_t reg,
                               uint8_t* out, uint8_t len,
                               uint32_t timeout_us) noexcept {
    // Blocking wrapper for callers NOT on the cyclic thread (bus-config /
    // homing). MUST NOT be used from run_loop: the RX that flips the read to
    // Done is drained by run_loop itself, so spinning here would deadlock the
    // cycle. The cyclic DC-drift sampler uses begin/poll across cycles instead.
    return out && esc_access(station_addr, reg, out, nullptr, len, timeout_us);
}

bool Master::write_esc_register(uint16_t station_addr, uint16_t reg,
                                const uint8_t* data, uint8_t len) noexcept {
    return data && esc_access(station_addr, reg, nullptr, data, len, ESC_ANSWER_US);
}

bool Master::esc_access(uint16_t station_addr, uint16_t reg, uint8_t* out,
                        const uint8_t* write, uint8_t len, uint32_t timeout_us) noexcept {
    if (len == 0 || len > sizeof(esc_read_buf_)) return false;
    if (!kernel::g_scheduler_ptr || !kernel::g_platform) return false;
    const uint64_t give_up_us = now_us() + timeout_us;   // for somebody else's access to end
    while (!begin_esc_read(station_addr, reg, len, timeout_us, write)) {
        if (now_us() > give_up_us) return false;
        kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
    }
    for (;;) {
        const int r = poll_esc_read(out, len);
        if (r != 0) return r == 1;
        kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
    }
}

bool Master::send_sdo_download(uint16_t station_addr, uint16_t index,
                               uint8_t sub, const uint8_t* data,
                               uint8_t len_bytes) noexcept {
    // We need the signature from pdo.hpp, but don't want a cyclic include; so
    // we declare the builder here locally.
    extern size_t build_sdo_download(uint8_t*, size_t,
                                     const uint8_t[6], const uint8_t[6],
                                     uint16_t, uint16_t, uint8_t,
                                     const uint8_t*, uint8_t, uint8_t&) noexcept;
    uint8_t frame[128];
    uint8_t cnt = next_sdo_counter();
    size_t n = build_sdo_download(frame, sizeof(frame),
                                  BROADCAST_MAC, SRC_MAC,
                                  station_addr, index, sub,
                                  data, len_bytes, cnt);
    if (!n) return false;
    if (!send_frame(frame, n)) return false;
    stats_.sdo_tx.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void Master::advance_state() {
    // Kept for compatibility — step_esm() now owns all state logic.
    step_esm();
}

void Master::service_dc_drift() noexcept {
    // ESC reg 0x092C: System Time Difference (ETG.1000.4 §9.1.5) — 32-bit
    // sign-magnitude nanosecond difference between the slave's local DC clock
    // and the reference clock distributed via cyclic FRMW (0x0910).
    if (slave_count_ == 0 || dc_sync_fault_.load(std::memory_order_relaxed)) return;

    // Phase 2 — a sample is already in flight: poll the async ESC read. This
    // MUST be non-blocking; service_dc_drift runs on the cyclic thread and
    // the RX that completes the read is drained later in the same iteration.
    uint8_t raw[4] = {};
    if (dc_sample_in_flight_) {
        const int r = poll_esc_read(raw, sizeof(raw));
        if (r == 0) return;             // still pending — try again next cycle
        dc_sample_in_flight_ = false;
        if (r < 0) return;              // error/timeout — drop this sample
        if (dc_sample_idx_ >= slave_count_) return;
        // fall through to process `raw` for slaves_[dc_sample_idx_]
    } else {
        // Phase 1 — no sample in flight. Rate-limit, pick a slave, and arm a
        // non-blocking ESC read; the result is consumed on a later cycle.
        const uint64_t now = now_us();
        if (now - last_dc_sample_us_ < dc_drift_check_period_us_) return;

        const size_t start = dc_round_robin_idx_;
        size_t picked = MAX_SLAVES;
        for (size_t step = 0; step < slave_count_; ++step) {
            const size_t idx = (start + step) % slave_count_;
            if (slaves_[idx].dc_enabled && slaves_[idx].present) {
                picked = idx;
                dc_round_robin_idx_ = (idx + 1) % slave_count_;
                break;
            }
        }
        if (picked == MAX_SLAVES) return;

        // 10 ms timeout: well under the 100 ms cadence so a stuck slave can't
        // stall the next sample. begin_esc_read fails if another reader (e.g.
        // bus-config) holds the single ESC-read slot — just retry next cycle.
        if (!begin_esc_read(slaves_[picked].station_addr, REG_DC_SYS_TIME_DIFF,
                            sizeof(raw), 10000)) {
            return;
        }
        last_dc_sample_us_   = now;
        dc_sample_idx_       = picked;
        dc_sample_in_flight_ = true;
        return;
    }

    auto& s = slaves_[dc_sample_idx_];

    const int32_t sys_diff_ns = decode_dc_sys_time_diff(get_u32_le(raw));
    const int64_t drift_ns    = static_cast<int64_t>(sys_diff_ns);

    stats_.dc_sync_samples.fetch_add(1, std::memory_order_relaxed);
    stats_.dc_sys_diff_ns.store(sys_diff_ns, std::memory_order_relaxed);
    last_dc_drift_ns_.store(drift_ns, std::memory_order_release);

    const uint64_t mag = drift_ns < 0 ? static_cast<uint64_t>(-drift_ns)
                                      : static_cast<uint64_t>(drift_ns);

    // Track peak observed drift magnitude for diagnostics.
    uint64_t prev_max = stats_.dc_drift_max_ns.load(std::memory_order_relaxed);
    while (mag > prev_max
           && !stats_.dc_drift_max_ns.compare_exchange_weak(prev_max, mag,
                                                            std::memory_order_relaxed)) {
    }

    // Keep periodic telemetry in stats for "ec". Synchronous UART output
    // on every sample consumed part of the 250 us cyclic budget.
    if (mag > dc_drift_threshold_ns_) {
        const auto streak = consecutive_drift_misses_.fetch_add(1, std::memory_order_relaxed) + 1;
        if (streak >= CONSECUTIVE_DRIFT_THRESHOLD &&
            !dc_sync_fault_.exchange(true, std::memory_order_acq_rel)) {
            stats_.dc_sync_trips.fetch_add(1, std::memory_order_relaxed);
            char rbuf[96];
            kernel::util::k_snprintf(rbuf, sizeof(rbuf),
                "DC sync drift x%u (last=%lld ns slave=0x%04x)",
                (unsigned)streak, (long long)drift_ns, (unsigned)s.station_addr);
            trip_fault(rbuf);
        }
    } else {
        consecutive_drift_misses_ = 0;
    }
}

void Master::cycle_bus() noexcept {
    auto* t = kernel::g_platform->get_timer_ops();
    if (slave_count_ == 0) {
        const uint64_t t0 = t->get_system_time_us();
        discover_slaves();   // until something answers, however late
        hist_probe_.record(t->get_system_time_us() - t0);
    }

    {
        const uint64_t t0 = t->get_system_time_us();
        step_esm();
        hist_esm_.record(t->get_system_time_us() - t0);
    }

    service_homing();   // before the frame that carries its start bit
    if (state_.load(std::memory_order_acquire) == State::Op) {
        const uint64_t t0 = t->get_system_time_us();
        cycle_lrw();
        hist_lrw_.record(t->get_system_time_us() - t0);
    }

    // Task 1.2 — if the master has a pending SDO upload, emit one FPRD
    // to SM1 (mailbox-in) this cycle. handle_rx_frame picks up the
    // response and flips upload_state_ to Done / Error. Kept outside
    // the OP gate because SDO mailbox traffic is valid in PREOP and
    // SafeOp too — that's where 1.3/1.4 need it.
    service_sdo_upload();
    service_sdo_download();
    service_esc_read();
    service_sdo_queue();

    // Periodic DC-sync drift sampler. Self-rate-limits to
    // dc_drift_check_period_us_ and only reads one slave per tick, so
    // the cycle budget here is dominated by a single FPRD round-trip
    // when a sample is due (well under POLL_RX_SAFETY_MARGIN_US slack).
    if (state_.load(std::memory_order_acquire) == State::Op) {
        service_dc_drift();
    }
}

void Master::begin_cycle() noexcept {
    const uint64_t epoch_now = snapshot_epoch_.fetch_add(
        1, std::memory_order_release) + 1;

    // Per-slave presence sweep. Only run once the bus is in OP (where
    // cyclic LRW frames solicit a reply from every slave every cycle).
    // Running it while parked in PreOp (waiting for bus_config / SafeOp
    // gate) caused false "lost contact" alarms because PreOp Idle sends
    // no periodic polls.
    constexpr uint64_t kAbsentCycles = 100;
    constexpr uint64_t kBootGrace    = 50;
    if (state_.load(std::memory_order_acquire) == State::Op && epoch_now > kBootGrace) {
        for (size_t i = 0; i < slave_count_; ++i) {
            auto& sl = slaves_[i];
            const bool seen_recently =
                (epoch_now - sl.last_seen_cycle) < kAbsentCycles;
            if (sl.present && !seen_recently) {
                sl.present = false;
                sl.presence_lost_cycle = epoch_now;
                sl.presence_loss_events++;
                char msg[96];
                kernel::util::k_snprintf(msg, sizeof(msg),
                    "[ec%d] slave 0x%04x lost contact (cycle %llu)\n",
                    id_,
                    static_cast<unsigned>(sl.station_addr),
                    static_cast<unsigned long long>(epoch_now));
                early_uart_puts(msg);
            } else if (!sl.present && seen_recently) {
                sl.present = true;
                char msg[96];
                kernel::util::k_snprintf(msg, sizeof(msg),
                    "[ec%d] slave 0x%04x reconnected (cycle %llu)\n",
                    id_,
                    static_cast<unsigned>(sl.station_addr),
                    static_cast<unsigned long long>(epoch_now));
                early_uart_puts(msg);
            }
        }
    }
}

#if MINIOS_FAKE_SLAVE
void Master::test_cycle(kernel::hal::net::NetworkDriverOps& net) noexcept {
    net_ = &net;
    snapshot_epoch_.fetch_add(1, std::memory_order_release);
    if (slave_count_ == 0) discover_slaves();
    cycle_bus();
    while (net.poll_rx(&Master::rx_trampoline, this, POLL_RX_BATCH) != 0) {}
}
#endif

#if defined(__wasm__)
// One pass of run_loop() without its timing: the browser build calls it from a
// simulated clock, which no cycle can overrun.
void Master::sim_cycle() noexcept {
    if (!net_) net_ = kernel::g_platform->get_net_ops(nic_idx_);
    if (stats_.cycles.load(std::memory_order_relaxed) == 0) discover_slaves();
    begin_cycle();
    cycle_bus();
    while (net_ && net_->poll_rx(&Master::rx_trampoline, this, POLL_RX_BATCH) != 0) {}
    stats_.cycles.fetch_add(1, std::memory_order_relaxed);
}
#endif

void Master::run_loop() {
    auto* t = kernel::g_platform->get_timer_ops();

    // Sync nominal period into the RT jitter tracker so `rt` reports true
    // jitter relative to the configured cycle (250 us, 500 us / 0.5 ms, etc.).
    {
        auto& jt = (id_ == 0) ? diag::rt::ecat_a : diag::rt::ecat_b;
        jt.set_period_ns(static_cast<uint64_t>(period_us()) * 1000ULL);
    }

    // Boot-time banner — CI greps for "ec%d cycle=...us" to enforce the
    // ClearPath-EC 250 µs minimum. Keep the token "cycle=" and the "us"
    // suffix stable; the workflow regex depends on them.
    {
        char banner[64];
        kernel::util::k_snprintf(banner, sizeof(banner),
            "[ec%d] cycle=%uus (min 250, must be multiple of 250)\n",
            id_, period_us());
        early_uart_puts(banner);
    }

    // Initial discovery pass: one BRD. On a real bus we'd parse WKC here.
    discover_slaves();

    uint64_t next_wakeup_ns = t->get_system_time_ns();
    for (;;) {
        const uint64_t release_ns = next_wakeup_ns;
        const uint64_t start_ns = t->get_system_time_ns();
        // Snapshot epoch fence — bumped before any per-cycle write so
        // operator-side readers can detect a racing cycle. See header.
        begin_cycle();

        // Jitter sample at cycle top — tracks inter-cycle interval vs period.
        auto& jt = (id_ == 0) ? diag::rt::ecat_a : diag::rt::ecat_b;
        jt.sample(start_ns);

        const uint64_t cycle_start_us = start_ns / 1000ULL;
        const uint64_t period_ns = static_cast<uint64_t>(period_us()) * 1000ULL;
        next_wakeup_ns += period_ns;
        // Closed-loop DC PI servo trim (nanoseconds): apply pending adjustment
        // from FRMW 0x0910 reply once per cycle, bounded to ±5% of period_ns.
        const int32_t pi_adj_ns =
            dc_pi_pending_adj_ns_.exchange(0, std::memory_order_acquire);
        if (pi_adj_ns != 0) {
            int64_t adj_signed = static_cast<int64_t>(pi_adj_ns);
            const int64_t max_adj = static_cast<int64_t>(period_ns / 20u);
            if (adj_signed >  max_adj) adj_signed =  max_adj;
            if (adj_signed < -max_adj) adj_signed = -max_adj;
            if (adj_signed < 0 &&
                static_cast<uint64_t>(-adj_signed) > next_wakeup_ns) {
                next_wakeup_ns = 0;
            } else {
                next_wakeup_ns = static_cast<uint64_t>(
                    static_cast<int64_t>(next_wakeup_ns) + adj_signed);
            }
        }

        // An LRW reply commonly arrives during the wait. Consume one
        // bounded batch before deciding the bus is silent and computing
        // this cycle's outputs. Charge both polls to the same RX budget.
        const uint64_t next_us = next_wakeup_ns / 1000ULL;
        const uint64_t drain_deadline_us =
            next_us > POLL_RX_SAFETY_MARGIN_US ? next_us - POLL_RX_SAFETY_MARGIN_US : 0;
        size_t total = 0;
        if (net_ && lrw_unanswered_ && state_.load(std::memory_order_acquire) == State::Op &&
            t->get_system_time_us() < drain_deadline_us) {
            total = net_->poll_rx(&Master::rx_trampoline, this, POLL_RX_BATCH);
        }

        cycle_bus();

        // Leave excess traffic in the NIC. Even a partial first batch
        // must not let a flooded link exceed POLL_RX_MAX_PER_CYCLE.
        while (net_ && total < POLL_RX_MAX_PER_CYCLE &&
               t->get_system_time_us() < drain_deadline_us) {
            const size_t left = POLL_RX_MAX_PER_CYCLE - total;
            const size_t got = net_->poll_rx(&Master::rx_trampoline, this,
                                             left < POLL_RX_BATCH ? left : POLL_RX_BATCH);
            if (!got) break;
            total += got;
        }

        const auto cycles = stats_.cycles.fetch_add(1, std::memory_order_relaxed) + 1;

        // Full-cycle latency: from the top of the iteration to just before
        // wait_until_ns. This is the actual work each cycle performs.
        hist_cycle_.record(t->get_system_time_us() - cycle_start_us);

        const uint64_t wait_t0_ns = t->get_system_time_ns();
        record_cycle_timing(release_ns, start_ns, wait_t0_ns, next_wakeup_ns, cycles);
        if (wait_t0_ns > next_wakeup_ns) {
            next_wakeup_ns = wait_t0_ns;
        } else {
            // A 250 us bus on its own tickless hart can wait directly on
            // the clock. Avoid the two CLINT writes and WFI wake latency.
            // Keep interrupts enabled and never spin on a shared hart.
            if (period_ns == 250'000 && net_ && net_->cyclic_polling() &&
                kernel::hal::is_dedicated_rt_core(kernel::g_platform->get_core_id())) {
                while (t->get_system_time_ns() < next_wakeup_ns) kernel::util::cpu_relax();
            } else {
                t->wait_until_ns(next_wakeup_ns);
            }
            hist_wait_.record((t->get_system_time_ns() - wait_t0_ns) / 1000ULL);
        }
    }
}

void Master::record_cycle_timing(uint64_t release, uint64_t start, uint64_t finish,
                                 uint64_t deadline, uint64_t cycles) noexcept {
    if (finish <= deadline) {
        consecutive_misses_.store(0, std::memory_order_relaxed);
        return;
    }
    // Mutually exclusive causes. The remainder started late and consumed
    // the available slack. Elapsed work includes any preemption mid-cycle.
    stats_.cycle_deadline_miss.fetch_add(1, std::memory_order_relaxed);
    if (start >= deadline)
        stats_.late_release.fetch_add(1, std::memory_order_relaxed);
    else if (finish - start > deadline - release)
        stats_.long_cycle.fetch_add(1, std::memory_order_relaxed);

    // Account for boot misses, but only latch after the existing boot grace.
    if (cycles < BOOT_GRACE_CYCLES || timing_waived_.load(std::memory_order_relaxed)) {
        consecutive_misses_.store(0, std::memory_order_relaxed);
        return;
    }
    const auto streak = consecutive_misses_.fetch_add(1, std::memory_order_relaxed) + 1;
    if (streak == CONSECUTIVE_MISS_THRESHOLD)
        stats_.overrun_streaks.fetch_add(1, std::memory_order_relaxed);
    if (streak < CONSECUTIVE_MISS_THRESHOLD || is_deadline_faulted()) return;
    stats_.overrun_trips.fetch_add(1, std::memory_order_relaxed);
    char reason[64];
    kernel::util::k_snprintf(reason, sizeof(reason), "deadline miss x%u", (unsigned)streak);
    trip_fault(reason);
}

void Master::trip_fault(const char* reason) noexcept {
    // Read by every cycle_lrw(), which then sends CW_CMD_QUICK_STOP to every
    // CiA-402 drive on the bus until rearm_drives().
    drives_parked_.store(true, std::memory_order_release);
    const bool was_already = deadline_fault_.exchange(true, std::memory_order_acq_rel);
    if (!was_already) {
        stats_.deadline_trips.fetch_add(1, std::memory_order_relaxed);
        char buf[128];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "[ec%d] FAULT TRIPPED — %s, QuickStop broadcast\n",
            id_, reason ? reason : "(no reason)");
        early_uart_puts(buf);
    }
}

void Master::thread_entry(void* arg) {
    auto* self = static_cast<Master*>(arg);
    if (!self || !kernel::g_platform) kernel::util::cpu_halt();
    self->net_ = kernel::g_platform->get_net_ops(self->nic_idx_);
    self->run_loop();
}

void Master::dump_status(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    // Snapshot the slave count once, clamped to the array bound. The cyclic
    // thread can grow slave_count_ during discovery; iterating the live value
    // could otherwise walk into a half-initialised or out-of-range slot.
    size_t n_slaves = slave_count_;
    if (n_slaves > MAX_SLAVES) n_slaves = MAX_SLAVES;
    const char* sname =
        state_ == State::Init   ? "INIT"   :
        state_ == State::PreOp  ? "PRE-OP" :
        state_ == State::SafeOp ? "SAFE-OP":
        state_ == State::Op     ? "OP"     :
        state_ == State::Fault  ? "FAULT"  : "?";
    char buf[224];
    const char* pname =
        esm_phase_ == EsmPhase::Idle         ? "idle"    :
        esm_phase_ == EsmPhase::RequestWrite ? "req-wr"  :
        esm_phase_ == EsmPhase::PollStatus   ? "poll"    :
        esm_phase_ == EsmPhase::Settled      ? "settled" :
        esm_phase_ == EsmPhase::Error        ? "err"     : "?";
    kernel::util::k_snprintf(buf, sizeof(buf),
        "  ec%d nic=%d state=%s period=%uus cycles=%llu tx=%llu rx=%llu slaves=%u wkc=%u/%u wkc_err=%llu miss=%llu trips=%u dl_fault=%s esm=%s tgt=0x%02x to=%u safeop_gate=%s\n",
        id_, nic_idx_, sname, period_us(),
        (unsigned long long)stats_.cycles.load(std::memory_order_relaxed),
        (unsigned long long)stats_.tx_frames.load(std::memory_order_relaxed),
        (unsigned long long)stats_.rx_frames.load(std::memory_order_relaxed),
        (unsigned)slave_count_,
        (unsigned)stats_.lrw_last_wkc.load(std::memory_order_relaxed),
        (unsigned)stats_.lrw_expected_wkc.load(std::memory_order_relaxed),
        (unsigned long long)stats_.lrw_wkc_mismatch.load(std::memory_order_relaxed),
        (unsigned long long)stats_.cycle_deadline_miss.load(std::memory_order_relaxed),
        (unsigned)stats_.deadline_trips.load(std::memory_order_relaxed),
        deadline_fault_.load(std::memory_order_acquire) ? "LATCHED" : "ok",
        pname,
        (unsigned)esm_target_,
        (unsigned)stats_.esm_timeouts.load(std::memory_order_relaxed),
        allow_safeop_.load(std::memory_order_acquire) ? "open" : "closed");
    uart->puts(buf);
    kernel::util::k_snprintf(buf, sizeof(buf),
        "    misses: late_release=%llu long_cycle=%llu overrun_trips=%u\n",
        (unsigned long long)stats_.late_release.load(std::memory_order_relaxed),
        (unsigned long long)stats_.long_cycle.load(std::memory_order_relaxed),
        (unsigned)stats_.overrun_trips.load(std::memory_order_relaxed));
    uart->puts(buf);
    kernel::util::k_snprintf(buf, sizeof(buf),
        "    dc: ref=0x%04x dc_frmw_wkc=%u dc_pi_adj_ns=%ld dc_sys_diff_ns=%ld drift_max=%lluns samples=%u trips=%u\n",
        (unsigned)ref_clock_station_.load(std::memory_order_relaxed),
        (unsigned)stats_.dc_frmw_wkc.load(std::memory_order_relaxed),
        (long)stats_.dc_pi_adj_ns.load(std::memory_order_relaxed),
        (long)stats_.dc_sys_diff_ns.load(std::memory_order_relaxed),
        (unsigned long long)stats_.dc_drift_max_ns.load(std::memory_order_relaxed),
        (unsigned)stats_.dc_sync_samples.load(std::memory_order_relaxed),
        (unsigned)stats_.dc_sync_trips.load(std::memory_order_relaxed));
    uart->puts(buf);
    for (size_t i = 0; i < n_slaves; ++i) {
        const auto& s = slaves_[i];
        if (s.identity_mismatch) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "      al_state[%zu]=0x%02x IDENTITY_MISMATCH vid=0x%08x pid=0x%08x rev=0x%08x\n",
                i, (unsigned)s.current_state,
                (unsigned)s.observed_vid, (unsigned)s.observed_pid, (unsigned)s.observed_rev);
        } else {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "      al_state[%zu]=0x%02x\n", i, (unsigned)s.current_state);
        }
        uart->puts(buf);
    }

    // CiA-402 per-slave status — one line per slave so the operator can see
    // that the drive FSA has tracked the master's requested target_state.
    for (size_t i = 0; i < n_slaves; ++i) {
        const auto& s = slaves_[i];
        const auto& d = s.drive;
        kernel::util::k_snprintf(buf, sizeof(buf),
            "    slave 0x%04x: %s state=%s sw=0x%04x cw=0x%04x tgt=%ld act=%ld\n",
            (unsigned)s.station_addr,
            cia402::mode_name(d.mode_op_display),
            cia402::state_name(d.state),
            (unsigned)d.statusword,
            (unsigned)d.controlword,
            (long)d.target_position,
            (long)d.actual_position);
        uart->puts(buf);
    }
}

void Master::dump_slaves(kernel::hal::UARTDriverOps* uart) const {
    if (!uart) return;
    if (slave_count_ == 0) {
        char buf[48];
        kernel::util::k_snprintf(buf, sizeof(buf), "  ec%d nic=%d: no slaves\n", id_, nic_idx_);
        uart->puts(buf);
        return;
    }
    char buf[128];
    size_t n_slaves = slave_count_;            // snapshot, clamp to array bound
    if (n_slaves > MAX_SLAVES) n_slaves = MAX_SLAVES;
    for (size_t i = 0; i < n_slaves; ++i) {
        const auto& s = slaves_[i];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "  ec%d[%u] addr=0x%04x vid=0x%08x pid=0x%08x state=%s\n",
            id_, (unsigned)i,
            (unsigned)s.station_addr, (unsigned)s.vendor_id,
            (unsigned)s.product_code, al_state_name(s.current_state));
        uart->puts(buf);
    }
}

} // namespace ethercat
