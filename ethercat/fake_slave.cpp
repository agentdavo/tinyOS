// SPDX-License-Identifier: MIT OR Apache-2.0
// FakeIO slave — CiA-402 CSP servo-drive simulator.
//
// This slave behaves like a real CiA-402 drive in Cyclic Synchronous Position
// (mode 8): it maintains the Finite-State Automaton per CiA-402 §6.3 (driven
// by the controlword) and, when OperationEnabled + mode_op==CSP, echoes the
// master's target_position into actual_position with a one-cycle lag.
//
// Process-data mapping (16-byte LRW slot, master's PDO_SLOT_BYTES):
//
//   TX (master → slave, in the LRW payload we *consume*):
//     [0..1]  controlword     (u16 LE, object 0x6040)
//     [2]     mode_op         (i8,    object 0x6060)
//     [3..6]  target_position (i32 LE, object 0x607A)
//     [7..8]  DO bitmap       (u16 LE, legacy FakeIO outputs)
//     [9..15] reserved (zero)
//
//   RX (slave → master, we *write back* into the LRW payload):
//     [0..1]  statusword      (u16 LE, object 0x6041)
//     [2]     mode_op_display (i8,    object 0x6061)
//     [3..6]  actual_position (i32 LE, object 0x6064)
//     [7..8]  DI bitmap       (u16 LE, legacy FakeIO inputs)
//     [9..15] reserved (zero)
//
// The 66-byte FPRD snapshot at REG_PDI_TX_BASE (0x1000) still serves the
// original DI/uni/bip image; only the LRW exchange carries CiA-402 data.
//
// Other modes (1,2,3,4,6,7,9,10) acknowledge in mode_op_display but are
// behaviourally no-ops — CSP is the only mode with working setpoint echo.

#include "fake_slave.hpp"
#include "cia402.hpp"
#include "frame.hpp"
#include "master.hpp"
#include "pdo.hpp"
#include "devices/device_db.hpp"
#include "machine/machine_registry.hpp"
#include "machine/machine_topology.hpp"
#include "motion/motion.hpp"
#include "miniOS.hpp"
#include "util.hpp"
#include "diag/jitter.hpp"

#include <cstring>

extern "C" void early_uart_puts(const char*);

namespace ethercat {

// Default fake slave NIC matches the default EtherCAT-B NIC assignment.
FakeSlave g_fake_slave(2);

namespace {

// Address layout helpers. FPRD/FPWR carry a 32-bit address whose upper 16 bits
// are the configured (station) address and lower 16 bits are the register
// offset. BRD/BWR ignore the station portion.
inline uint16_t station_of(uint32_t a) noexcept { return static_cast<uint16_t>(a >> 16); }
inline uint16_t offset_of (uint32_t a) noexcept { return static_cast<uint16_t>(a & 0xFFFF); }

constexpr uint32_t LOG_BASE        = 0x00000000u; // first slave's logical slot
constexpr uint32_t LOG_SLOT_BYTES  = 16;          // mirrors master's PDO_SLOT_BYTES

// 0x60E3, as on a ClearPath-EC. Any other method is refused.
constexpr int8_t kHomingMethods[] = { -2, -1, 17, 18, 19, 20, 21, 22, 33, 34, 37 };

constexpr bool homing_method_supported(int8_t method) noexcept {
    for (int8_t m : kHomingMethods) if (m == method) return true;
    return false;
}

} // namespace

void FakeSlave::rx_trampoline(int if_idx, const uint8_t* data, size_t len,
                              void* ctx) noexcept {
    (void)if_idx;
    auto* self = static_cast<FakeSlave*>(ctx);
    if (!self || !data || len == 0 || len > SCRATCH_BYTES) return;
    // Copy into the slave's writable scratch — NIC RX buffers will be re-posted
    // back to the device once poll_rx returns, so we must take a private copy
    // before the rewrite-and-retransmit step.
    std::memcpy(self->scratch_, data, len);
    self->scratch_len_ = len;
    self->frames_in_.fetch_add(1, std::memory_order_relaxed);
    self->process_frame(self->scratch_, self->scratch_len_);
}

bool FakeSlave::snapshot_txpdo(uint8_t out[TXPDO_BYTES]) noexcept {
    // Layout: DI(2) | UNI[0..15](2 each) | BIP[0..15](2 each) — all little-endian.
    put_u16_le(&out[0], dio_inputs_.load(std::memory_order_relaxed));
    for (size_t i = 0; i < 16; ++i) {
        const int16_t v = adc_unipolar_[i].load(std::memory_order_relaxed);
        put_u16_le(&out[2 + i * 2], static_cast<uint16_t>(v));
    }
    for (size_t i = 0; i < 16; ++i) {
        const int16_t v = adc_bipolar_[i].load(std::memory_order_relaxed);
        put_u16_le(&out[34 + i * 2], static_cast<uint16_t>(v));
    }
    return true;
}

// CoE SDO canned upload table (task 1.2). Only the objects the master
// currently reads via upload_sdo() need entries; everything else returns
// an empty response so callers timeout or (future) receive an SDO abort.
bool FakeSlave::build_sdo_upload_response(uint16_t index, uint8_t sub,
                                          uint8_t counter,
                                          uint8_t out[SDO_MAILBOX_LEN]) noexcept {
    uint32_t value = 0;
    uint8_t  bytes = 0;

    if (io_product_ && index == 0x1018 && (sub == 1 || sub == 2)) {
        value = sub == 1 ? 2u : io_product_;
        bytes = 4;
    } else if (read_ && index == 0x1C13 && sub <= 2) {
        value = sub == 0 ? 2 : 0x1A00u + sub - 1;
        bytes = sub == 0 ? 1 : 2;
    } else if (read_ && index == 0x1018 && (sub == 1 || sub == 2)) {
        value = sub == 1 ? 0x00000002u : 0x13B23052u;
        bytes = 4;
    } else if (read_ && index == 0x1018 && sub == 3) {
        value = 0x00120000u;
        bytes = 4;
    } else if (read_ && (index == 0x8008 || index == 0x8018) && sub < 0x20) {
        value = settings_[index == 0x8018][sub];
        bytes = 1;
    } else if (read_ && index != 0x1018 && index != 0x1C33 && index != 0x1C13) {
        return false;
    }
    // 0x1018 Identity object: 1=VID, 2=PID, 3=revision, 4=serial.
    else if (index == 0x1018) {
        switch (sub) {
            case 0x01: value = VENDOR_ID;    bytes = 4; break;
            case 0x02: value = PRODUCT_CODE; bytes = 4; break;
            case 0x03: value = 2;            bytes = 4; break; // Rev 2 per ESI
            case 0x04: value = 0x12345678;   bytes = 4; break; // fake serial
            default: return false;
        }
    }
    // 0x608F Position encoder resolution: 1=increments, 2=motor revs.
    // 51200 cnts/rev reflects the -Exxx ClearPath variant, which is the
    // miniOS default target (DIN 5/6 gear-quality requires the higher-
    // resolution encoder at the motor shaft even when a Renishaw BiSS-C
    // is closing the outer loop). -Rxxx at 12800 is still supported but
    // tests and fake_slave now assume -Exxx.
    else if (index == 0x608F) {
        switch (sub) {
            case 0x01: value = encoder_counts_per_rev_; bytes = 4; break;
            case 0x02: value = 1;     bytes = 4; break;
            default: return false;
        }
    }
    else if (index == 0x6041 && sub == 0) {
        value = statusword_.load(std::memory_order_relaxed);
        bytes = 2;
    }
    // 0x60C2 Interpolation Time Period (1=value u8, 2=index i8).
    // Dynamically tracks what bus_config / master writes so both 250 us
    // (25, -5) and 500 us / 0.5 ms (50, -5) verify cleanly.
    else if (index == 0x60C2) {
        if (sub == 0x01) {
            value = itp_value_.load(std::memory_order_relaxed);
            bytes = 1;
        } else if (sub == 0x02) {
            value = static_cast<uint8_t>(itp_index_.load(std::memory_order_relaxed));
            bytes = 1;
        } else {
            return false;
        }
    }
    else if (index == 0x6060 && sub == 0) {
        value = mode_op_.load(std::memory_order_relaxed);
        bytes = 1;
    }
    else if (index == 0x6061 && sub == 0) {
        value = mode_op_display_.load(std::memory_order_relaxed);
        bytes = 1;
    }
    else if (index == 0x60F4 && sub == 0) {
        value = following_error_.load(std::memory_order_relaxed);
        bytes = 4;
    }
    else if (index == 0x6072 && sub == 0) {
        const uint16_t tq = max_torque_permille_.load(std::memory_order_relaxed);
        value = (tq == 0xFFFFu) ? 1000u : tq;
        bytes = 2;
    }
    else if (index == 0x607D && sub == 0x01) {
        value = static_cast<uint32_t>(sw_limit_neg_.load(std::memory_order_relaxed));
        bytes = 4;
    }
    else if (index == 0x607D && sub == 0x02) {
        value = static_cast<uint32_t>(sw_limit_pos_.load(std::memory_order_relaxed));
        bytes = 4;
    }
    else if (index == 0x1C12 && sub == 0x01) {
        value = assigned_rx_pdo_.load(std::memory_order_relaxed);
        bytes = 2;
    }
    else if (index == 0x1C13 && sub == 0x01) {
        value = assigned_tx_pdo_.load(std::memory_order_relaxed);
        bytes = 2;
    }
    // Phase 5 touch-probe (0x60B8/B9/BA-BD, 0x60D5-D8). Pure stub values so
    // the CLI surface round-trips; no edge emulation today.
    else if (index == 0x60B8 && sub == 0) { value = touch_probe_fn_.load(std::memory_order_relaxed); bytes = 2; }
    else if (index == 0x60B9 && sub == 0) { value = 0;      bytes = 2; } // status
    else if ((index == 0x60BA || index == 0x60BB ||
              index == 0x60BC || index == 0x60BD) && sub == 0) {
        value = 0; bytes = 4;                                             // captured position
    }
    else if ((index == 0x60D5 || index == 0x60D6 ||
              index == 0x60D7 || index == 0x60D8) && sub == 0) {
        value = 0; bytes = 2;                                             // edge counters
    }
    // Phase 5 tuning block — representative default magnitudes so the
    // read surface shows sensible numbers. Real drives keep per-axis
    // calibrated values in NVM.
    else if (index == 0x2143 && sub == 0) { value =  500; bytes = 2; }
    else if (index == 0x2146 && sub == 0) { value = 2000; bytes = 2; }
    else if (index == 0x2147 && sub == 0) { value = 1500; bytes = 2; }
    else if (index == 0x2148 && sub == 0) { value =  200; bytes = 2; }
    else if (index == 0x2149 && sub == 0) { value =    0; bytes = 2; }
    else if (index == 0x214A && sub == 0) { value =    0; bytes = 2; }
    else if (index == 0x214B && sub == 0) { value =    0; bytes = 2; }
    else if (index == 0x214D && sub == 0) { value =    0; bytes = 2; }
    else if (index == 0x214F && sub == 0) { value =    0; bytes = 2; }
    else if (index == 0x215D && sub == 0) { value =   50; bytes = 2; }
    else if (index == 0x2039 && sub == 0) { value =    0; bytes = 2; }
    // Phase 4 fault/stop/safety objects — values mirror the TSV defaults
    // and track runtime SDO downloads.
    else if (index == 0x605E && sub == 0) { value = fault_reaction_.load(std::memory_order_relaxed); bytes = 2; }
    else if (index == 0x6065 && sub == 0) { value = ferr_window_.load(std::memory_order_relaxed); bytes = 4; }
    else if (index == 0x6066 && sub == 0) { value = ferr_timeout_ms_.load(std::memory_order_relaxed); bytes = 2; }
    else if (index == 0x231A && sub == 0) { value = overspeed_ms_.load(std::memory_order_relaxed); bytes = 2; }
    else if (index == 0x2170 && sub == 0) { value = brake_delay_ms_.load(std::memory_order_relaxed); bytes = 2; }
    // 0x60E3 Supported Homing Methods (task 2.1). Sub 0 is the count,
    // subs 1..N each publish one CiA-402 method number.
    else if (index == 0x60E3) {
        const auto& methods = kHomingMethods;
        constexpr uint8_t count = sizeof(kHomingMethods) / sizeof(kHomingMethods[0]);
        if (sub == 0) { value = count; bytes = 1; }
        else if (sub >= 1 && sub <= count) {
            value = static_cast<uint32_t>(static_cast<uint8_t>(methods[sub - 1]));
            bytes = 1;
        } else {
            return false;
        }
    }
    // 0x1C32 / 0x1C33 SM Output / Input parameters (task 3.1). Values mirror
    // the ClearPath-EC ESI defaults so CLI / CI can confirm the slave is
    // reachable and the numbers line up (440 / 62500 / 15000 / 5200 ns).
    else if (index == 0x1C32 || index == 0x1C33) {
        switch (sub) {
            case 0x03: value = dc_sync0_cycle_ns_.load(std::memory_order_relaxed); bytes = 4; break; // Sync0 cycle time (ns)
            case 0x05: value = 250000; bytes = 4; break; // Min cycle (250 µs)
            case 0x06: value = 15000;  bytes = 4; break; // Calc+copy time
            case 0x09: value = 5200;   bytes = 4; break; // Delay time
            default: return false;
        }
    }
    // Try segmented payload for the objects we stage that way.
    else if (stage_sdo_segmented_payload(index, sub)) {
        // Initiate upload response (segmented): cmd=0x41 (scs=2, e=0, s=1),
        // data payload = total size u32.
        std::memset(out, 0, SDO_MAILBOX_LEN);
        constexpr uint8_t COE_TYPE            = 0x03;
        constexpr uint8_t COE_SERVICE_SDO_RSP = 0x03;
        put_u16_le(&out[0], 10);
        out[4] = 0;
        out[5] = static_cast<uint8_t>((counter << 4) | COE_TYPE);
        put_u16_le(&out[6],
            static_cast<uint16_t>((COE_SERVICE_SDO_RSP & 0xF) << 12));
        out[8]  = 0x41;
        put_u16_le(&out[9], index);
        out[11] = sub;
        put_u32_le(&out[12], sdo_seg_total_);
        return true;
    }
    else {
        return false;
    }

    std::memset(out, 0, SDO_MAILBOX_LEN);

    // Mailbox header [0..5]: body_len=10, station=0, ch/prio=0, cnt|type.
    constexpr uint8_t COE_TYPE            = 0x03;
    constexpr uint8_t COE_SERVICE_SDO_RSP = 0x03;
    put_u16_le(&out[0], 10);
    put_u16_le(&out[2], 0x0000);
    out[4] = 0x00;
    out[5] = static_cast<uint8_t>((counter << 4) | COE_TYPE);

    // CoE header [6..7]: service=3 (SDO Response).
    uint16_t coe = static_cast<uint16_t>((COE_SERVICE_SDO_RSP & 0xF) << 12);
    put_u16_le(&out[6], coe);

    // SDO [8..15]: expedited upload response.
    //   cmd = 0x43 | (n<<2) where n = 4 - bytes (0x4F = 1B, 0x4B = 2B, 0x43 = 4B).
    const uint8_t n = static_cast<uint8_t>(4 - bytes);
    out[8]  = static_cast<uint8_t>(0x43 | (n << 2));
    put_u16_le(&out[9], index);
    out[11] = sub;
    put_u32_le(&out[12], value);
    return true;
}

// Segmented-SDO support for fake_slave (task 1.2 follow-up). Covers the two
// objects that exist on a real ClearPath but don't fit expedited:
//   0x1008 device name — string "miniOS-fake-servo"
//   0x10F3:2 diag-history newest-pointer (u32) — expedited so not here
//   0x10F3:6 diag-history entry 0 — 20-byte record (id/flags/port/text)
bool FakeSlave::stage_sdo_segmented_payload(uint16_t index, uint8_t sub) noexcept {
    if (sdo_seg_active_) return false; // one in flight

    if (index == 0x1008 && sub == 0) {
        static const char name[] = "miniOS-fake-servo";
        constexpr uint16_t len = sizeof(name) - 1;
        std::memcpy(sdo_seg_payload_, name, len);
        sdo_seg_total_ = len;
    } else if (index == 0x10F3 && sub == 6) {
        // Canned diag entry — ETG.1020 DiagHistory format: id(2) + flags(2)
        // + port(2) + TextId(2) + params(0) + text ascii NUL-padded.
        static const uint8_t entry[] = {
            0x01, 0x00,                     // id
            0x01, 0x00,                     // flags: Error, newest
            0x00, 0x00,                     // port
            0x58, 0xAB,                     // TextId=0xAB58 (Bus under Operating Voltage)
            // text (matches diag_text() lookup)
            'B','u','s',' ','u','n','d','e','r',' ','V',0, 0,
        };
        std::memcpy(sdo_seg_payload_, entry, sizeof(entry));
        sdo_seg_total_ = static_cast<uint16_t>(sizeof(entry));
    } else {
        return false;
    }

    sdo_seg_sent_   = 0;
    sdo_seg_toggle_ = false;
    sdo_seg_active_ = true;
    return true;
}

bool FakeSlave::build_sdo_segment_response(uint8_t counter,
                                           uint8_t out[SDO_MAILBOX_LEN]) noexcept {
    if (!sdo_seg_active_) return false;

    const uint16_t remaining = static_cast<uint16_t>(sdo_seg_total_ - sdo_seg_sent_);
    const uint8_t  take      = static_cast<uint8_t>(remaining > 7 ? 7 : remaining);
    const bool     complete  = take == remaining;

    std::memset(out, 0, SDO_MAILBOX_LEN);
    constexpr uint8_t COE_TYPE            = 0x03;
    constexpr uint8_t COE_SERVICE_SDO_RSP = 0x03;
    put_u16_le(&out[0], 10);
    out[4] = 0;
    out[5] = static_cast<uint8_t>((counter << 4) | COE_TYPE);
    put_u16_le(&out[6],
        static_cast<uint16_t>((COE_SERVICE_SDO_RSP & 0xF) << 12));

    // Segment response: scs=0 (0x00..0x1F), n = 7-take, c = 1 if last,
    // t = toggle bit.
    const uint8_t n = static_cast<uint8_t>(7 - take);
    uint8_t cmd = static_cast<uint8_t>((n & 0x07) << 1);
    if (complete) cmd |= 0x10;
    if (sdo_seg_toggle_) cmd |= 0x01;
    out[8] = cmd;
    std::memcpy(&out[9], &sdo_seg_payload_[sdo_seg_sent_], take);

    sdo_seg_sent_   = static_cast<uint16_t>(sdo_seg_sent_ + take);
    sdo_seg_toggle_ = !sdo_seg_toggle_;
    if (complete) sdo_seg_active_ = false;
    return true;
}

void FakeSlave::build_sdo_download_confirm(uint16_t index, uint8_t sub,
                                           uint8_t counter,
                                           uint8_t out[SDO_MAILBOX_LEN]) noexcept {
    std::memset(out, 0, SDO_MAILBOX_LEN);
    constexpr uint8_t COE_TYPE            = 0x03;
    constexpr uint8_t COE_SERVICE_SDO_RSP = 0x03;
    put_u16_le(&out[0], 10);
    out[5] = static_cast<uint8_t>((counter << 4) | COE_TYPE);
    put_u16_le(&out[6], static_cast<uint16_t>((COE_SERVICE_SDO_RSP & 0xF) << 12));
    out[8] = 0x60; // Initiate Download Response (confirm)
    put_u16_le(&out[9], index);
    out[11] = sub;
}

void FakeSlave::build_sdo_abort_response(uint16_t index, uint8_t sub,
                                         uint8_t counter, uint32_t abort_code,
                                         uint8_t out[SDO_MAILBOX_LEN]) noexcept {
    std::memset(out, 0, SDO_MAILBOX_LEN);
    constexpr uint8_t COE_TYPE            = 0x03;
    constexpr uint8_t COE_SERVICE_SDO_RSP = 0x03;
    put_u16_le(&out[0], 10);
    out[5] = static_cast<uint8_t>((counter << 4) | COE_TYPE);
    put_u16_le(&out[6], static_cast<uint16_t>((COE_SERVICE_SDO_RSP & 0xF) << 12));
    out[8] = 0x80; // SDO Abort Transfer
    put_u16_le(&out[9], index);
    out[11] = sub;
    put_u32_le(&out[12], abort_code);
}

uint32_t FakeSlave::cia_itp_period_us() const noexcept {
    const uint64_t us = decode_interpolation_period_us(
        itp_value_.load(std::memory_order_relaxed),
        itp_index_.load(std::memory_order_relaxed));
    return static_cast<uint32_t>(us > 0 ? us : 250u);
}

void FakeSlave::apply_sdo_download(uint16_t index, uint8_t sub,
                                   const uint8_t* data, uint8_t bytes) noexcept {
    if (!data || bytes == 0) return;
    if (read_ && (index == 0x8008 || index == 0x8018) && sub < 0x20) settings_[index == 0x8018][sub] = data[0];
    const uint8_t  u8  = data[0];
    const uint16_t u16 = (bytes >= 2) ? get_u16_le(data) : static_cast<uint16_t>(u8);
    const uint32_t u32 = (bytes >= 4) ? get_u32_le(data) : static_cast<uint32_t>(u16);

    if (index == 0x60C2 && sub == 0x01) {
        itp_value_.store(u8, std::memory_order_relaxed);
    } else if (index == 0x60C2 && sub == 0x02) {
        itp_index_.store(static_cast<int8_t>(u8), std::memory_order_relaxed);
    } else if (index == 0x1C12 && sub == 0x01 && bytes >= 2) {
        assigned_rx_pdo_.store(u16, std::memory_order_release);
    } else if (index == 0x1C13 && sub == 0x01 && bytes >= 2) {
        assigned_tx_pdo_.store(u16, std::memory_order_release);
    } else if (index == 0x6060 && sub == 0x00) {
        mode_op_.store(u8, std::memory_order_relaxed);
        pending_cw_.store(1, std::memory_order_release);
    } else if (index == 0x6040 && sub == 0x00 && bytes >= 2) {
        controlword_.store(u16, std::memory_order_relaxed);
        pending_cw_.store(1, std::memory_order_release);
    } else if (index == 0x6065 && sub == 0x00 && bytes >= 4) {
        ferr_window_.store(u32, std::memory_order_relaxed);
    } else if (index == 0x6066 && sub == 0x00 && bytes >= 2) {
        ferr_timeout_ms_.store(u16, std::memory_order_relaxed);
    } else if (index == 0x605E && sub == 0x00 && bytes >= 2) {
        fault_reaction_.store(u16, std::memory_order_relaxed);
    } else if (index == 0x2170 && sub == 0x00 && bytes >= 2) {
        brake_delay_ms_.store(u16, std::memory_order_relaxed);
    } else if (index == 0x231A && sub == 0x00 && bytes >= 2) {
        overspeed_ms_.store(u16, std::memory_order_relaxed);
    } else if (index == 0x60B8 && sub == 0x00 && bytes >= 2) {
        touch_probe_fn_.store(u16, std::memory_order_relaxed);
    } else if (index == 0x607D && sub == 0x01 && bytes >= 4) {
        sw_limit_neg_.store(static_cast<int32_t>(u32), std::memory_order_relaxed);
    } else if (index == 0x607D && sub == 0x02 && bytes >= 4) {
        sw_limit_pos_.store(static_cast<int32_t>(u32), std::memory_order_relaxed);
    } else if (index == 0x6098 && sub == 0x00) {
        homing_method_.store(static_cast<int8_t>(u8), std::memory_order_relaxed);
    } else if (index == 0x6099 && sub == 0x01 && bytes >= 4) {
        homing_fast_cps_.store(u32, std::memory_order_relaxed);
    } else if (index == 0x607C && sub == 0x00 && bytes >= 4) {
        home_offset_.store(static_cast<int32_t>(u32), std::memory_order_relaxed);
    }
}

void FakeSlave::apply_rxpdo(const uint8_t* in, size_t len) noexcept {
    // Legacy FPWR RX-PDO slot at 0x0F00 — the RXPDO_BYTES (=2) image is just
    // the DO bitmap. The CiA-402 LRW slot has its own 16-byte layout decoded
    // inside process_frame()/Cmd::LRW — do not touch CiA-402 state here.
    if (!in || len < RXPDO_BYTES) return;
    dio_outputs_.store(get_u16_le(in), std::memory_order_relaxed);
}

// Decode a full 16-byte CiA-402 TX PDO slot (master → slave direction) and
// update the pending FSA inputs. Called once per LRW datagram.
static inline int32_t i32_le(const uint8_t* p) noexcept {
    return static_cast<int32_t>(get_u32_le(p));
}
static inline void put_i32_le(uint8_t* p, int32_t v) noexcept {
    put_u32_le(p, static_cast<uint32_t>(v));
}

// Advance the CiA-402 FSA one cycle. Called after a new controlword has been
void FakeSlave::record_sdo_download(uint16_t index, uint8_t sub,
                                    const uint8_t* data, uint8_t bytes) noexcept {
    SdoWriteRecord rec{};
    rec.index = index;
    rec.sub   = sub;
    rec.bytes = bytes;
    if (data) {
        const uint8_t take = bytes > 4 ? 4 : bytes;
        for (uint8_t i = 0; i < take; ++i) rec.data[i] = data[i];
    }
    const size_t head = sdo_write_head_.load(std::memory_order_relaxed);
    sdo_writes_[head % SDO_WRITE_HISTORY] = rec;
    sdo_write_head_.store((head + 1) % SDO_WRITE_HISTORY,
                          std::memory_order_release);
    const size_t cnt = sdo_write_count_.load(std::memory_order_relaxed);
    if (cnt < SDO_WRITE_HISTORY) {
        sdo_write_count_.store(cnt + 1, std::memory_order_release);
    }
    // Capture commonly-verified writes into dedicated atomics so a test
    // doesn't have to walk the ring just to inspect the value.
    if (index == 0x6072 && sub == 0 && bytes >= 2) {
        const uint16_t v = static_cast<uint16_t>(rec.data[0]) |
                           (static_cast<uint16_t>(rec.data[1]) << 8);
        max_torque_permille_.store(v, std::memory_order_release);
    }
}

FakeSlave::SdoWriteRecord FakeSlave::sdo_write_at(size_t newest_first_idx) const noexcept {
    const size_t cnt = sdo_write_count_.load(std::memory_order_acquire);
    if (newest_first_idx >= cnt) return SdoWriteRecord{};
    const size_t head = sdo_write_head_.load(std::memory_order_acquire);
    // head points to the slot the next write will occupy. The newest
    // existing entry sits at (head - 1) mod SDO_WRITE_HISTORY.
    const size_t back = (head + SDO_WRITE_HISTORY - 1 - newest_first_idx)
                        % SDO_WRITE_HISTORY;
    return sdo_writes_[back];
}

// latched (either from LRW or from cia_inject_controlword). Pure function of
// the latched inputs — no frame/IO side effects.
void FakeSlave::tick_homing(bool enabled, uint16_t cw) noexcept {
    const uint16_t bit   = cw & cia402::CW_OP_MODE_SPECIFIC4;
    const bool     edge  = bit != 0 && (homing_last_cw_ & cia402::CW_OP_MODE_SPECIFIC4) == 0;
    const bool     homing = enabled && static_cast<int8_t>(mode_op_.load(std::memory_order_relaxed))
                                       == static_cast<int8_t>(cia402::Mode::Homing);
    homing_last_cw_ = homing ? cw : 0;
    if (!homing || bit == 0) {
        homing_running_.store(0, std::memory_order_relaxed);
        return;
    }
    int32_t pos = static_cast<int32_t>(actual_pos_.load(std::memory_order_relaxed));
    if (edge) {
        homing_attained_.store(0, std::memory_order_relaxed);
        homing_running_.store(1, std::memory_order_relaxed);
        homing_starts_.fetch_add(1, std::memory_order_relaxed);
        homing_switch_ = homing_method_.load(std::memory_order_relaxed) == 37
            ? pos : pos + kHomeTravel;
        homing_frac_ = 0;
    } else if (homing_running_.load(std::memory_order_relaxed) == 0) {
        return;
    }
    homing_frac_ += static_cast<int64_t>(homing_fast_cps_.load(std::memory_order_relaxed)) *
                    cia_itp_period_us();
    const int64_t whole = homing_frac_ / 1'000'000LL;
    homing_frac_ -= whole * 1'000'000LL;
    if (pos + whole >= homing_switch_) {
        pos = home_offset_.load(std::memory_order_relaxed);
        homing_running_.store(0, std::memory_order_relaxed);
        homing_attained_.store(1, std::memory_order_relaxed);
    } else {
        pos += static_cast<int32_t>(whole);
    }
    actual_pos_.store(static_cast<uint32_t>(pos), std::memory_order_relaxed);
    csp_pending_.store(static_cast<uint32_t>(pos), std::memory_order_relaxed);
}

void FakeSlave::tick_cia402() noexcept {
    using cia402::State;

    const uint16_t cw = controlword_.load(std::memory_order_relaxed);
    State st = static_cast<State>(cia_state_.load(std::memory_order_relaxed));

    // Test hook: `fault_inject` from the CLI latches a force-fault counter.
    // While the counter is >0 we drop the FSA into Fault each tick and
    // decrement, suppressing CW_FAULT_RESET pulses from the master. Once
    // the counter hits zero the drive resumes normal behaviour (and will
    // respond to CW_FAULT_RESET on the next master cycle).
    uint16_t ff = force_fault_ticks_.load(std::memory_order_acquire);
    const bool forcing_fault = ff > 0;
    if (forcing_fault) {
        st = State::Fault;
        force_fault_ticks_.store(static_cast<uint16_t>(ff - 1),
                                 std::memory_order_release);
    }

    // Auto NotReadyToSwitchOn → SwitchOnDisabled on first cycle.
    if (st == State::NotReadyToSwitchOn) {
        st = State::SwitchOnDisabled;
    }

    if (drop_power_.exchange(0, std::memory_order_acq_rel) != 0 && st != State::Fault) {
        st = State::SwitchOnDisabled;
    }

    // Fault reset — bit 7 returns Fault to SwitchOnDisabled. Suppressed
    // while force_fault_ticks_ is still active, so motion can observe the
    // latched fault state across its cycle.
    if (!forcing_fault && st == State::Fault
        && (cw & cia402::CW_FAULT_RESET)) {
        st = State::SwitchOnDisabled;
        homing_attained_.store(0, std::memory_order_relaxed);
        error_code_.store(0, std::memory_order_relaxed);
    }

    // Canonical state-machine transitions driven by CW bits 0..3 + bit 7.
    // Table per CiA-402 §6.3 / Synapticon academy diagram. Bit 7 (fault_reset)
    // handled above; the remaining transitions gate on bits 0..3 only.
    const uint16_t cmd = cw & 0x000Fu;
    switch (st) {
        case State::SwitchOnDisabled:
            // 0x06 (EnableVoltage + QuickStop) → ReadyToSwitchOn.
            if ((cmd & 0x0007) == 0x0006) st = State::ReadyToSwitchOn;
            break;
        case State::ReadyToSwitchOn:
            // 0x07 → SwitchedOn.
            if ((cmd & 0x000F) == 0x0007) st = State::SwitchedOn;
            // 0x00 (disable_voltage) → SwitchOnDisabled.
            else if ((cmd & 0x0002) == 0) st = State::SwitchOnDisabled;
            break;
        case State::SwitchedOn:
            // 0x0F → OperationEnabled.
            if ((cmd & 0x000F) == 0x000F) st = State::OperationEnabled;
            else if ((cmd & 0x000F) == 0x0006) st = State::ReadyToSwitchOn;
            else if ((cmd & 0x0002) == 0)     st = State::SwitchOnDisabled;
            break;
        case State::OperationEnabled:
            if ((cmd & 0x000F) == 0x0007)      st = State::SwitchedOn;
            else if ((cmd & 0x000F) == 0x0006) st = State::ReadyToSwitchOn;
            else if ((cmd & 0x0004) == 0)      st = State::QuickStopActive;
            else if ((cmd & 0x0002) == 0)      st = State::SwitchOnDisabled;
            break;
        case State::QuickStopActive:
            // Only way out is disable_voltage → SwitchOnDisabled (per §6.3).
            if ((cmd & 0x0002) == 0) st = State::SwitchOnDisabled;
            break;
        default: break;
    }
    cia_state_.store(static_cast<uint8_t>(st), std::memory_order_relaxed);

    tick_homing(st == State::OperationEnabled, cw);

    // Build the statusword that reflects this state.
    // VOLTAGE_ENABLED is always 1 in the simulator — there's no physical DC
    // bus we could "lose" in QEMU, and CiA-402 §6.3.2 allows a drive to hold
    // it high unconditionally when powered.
    uint16_t sw = cia402::SW_VOLTAGE_ENABLED;
    switch (st) {
        case State::NotReadyToSwitchOn:
            sw |= 0; break;
        case State::SwitchOnDisabled:
            sw |= cia402::SW_SWITCH_ON_DISABLED;
            break;
        case State::ReadyToSwitchOn:
            sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_QUICK_STOP;
            break;
        case State::SwitchedOn:
            sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_SWITCHED_ON
                | cia402::SW_QUICK_STOP;
            break;
        case State::OperationEnabled:
            sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_SWITCHED_ON
                | cia402::SW_OP_ENABLED | cia402::SW_QUICK_STOP;
            break;
        case State::QuickStopActive:
            sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_SWITCHED_ON
                | cia402::SW_OP_ENABLED; // QS bit cleared => quick-stop active
            break;
        case State::FaultReactionActive:
            sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_SWITCHED_ON
                | cia402::SW_OP_ENABLED | cia402::SW_FAULT;
            break;
        case State::Fault:
            sw |= cia402::SW_FAULT;
            break;
    }
    // Bits 10 and 12 mean "standing" and "homed" in Homing mode; in CSP bit 12
    // is "follows the target", so it is set without any homing.
    const int8_t sw_mode = static_cast<int8_t>(mode_op_.load(std::memory_order_relaxed));
    if (sw_mode == static_cast<int8_t>(cia402::Mode::Homing)) {
        if (!homing_running()) sw |= cia402::SW_TARGET_REACHED;
        if (homing_attained_.load(std::memory_order_relaxed)) sw |= cia402::SW_OP_MODE_SPECIFIC12;
    } else if (st == State::OperationEnabled) {
        sw |= cia402::SW_OP_MODE_SPECIFIC12;
    }
    statusword_.store(sw, std::memory_order_relaxed);

    // Mode-of-operation display echoes the requested mode unconditionally.
    const int8_t mode = static_cast<int8_t>(mode_op_.load(std::memory_order_relaxed));
    mode_op_display_.store(static_cast<uint8_t>(mode), std::memory_order_relaxed);

    // Servo dynamics: CSP (mode 8, 1-cycle lag + following-error window),
    // CSV (mode 9, velocity integration), CST (mode 10, torque echo).
    uint32_t dt_us = cia_itp_period_us();
    if (dt_us < 250u) dt_us = 250u;
    if (dt_us > 10000u) dt_us = 10000u;

    // Nothing is in the pipeline of a drive that is off.
    if (st != State::OperationEnabled) {
        csp_pending_.store(actual_pos_.load(std::memory_order_relaxed), std::memory_order_relaxed);
    }
    if (st == State::OperationEnabled && mode == 8 /* MODE_CSP */) {
        const int32_t old_apos = static_cast<int32_t>(actual_pos_.load(std::memory_order_relaxed));
        const int32_t pending  = static_cast<int32_t>(csp_pending_.load(std::memory_order_relaxed));
        const int32_t tpos     = static_cast<int32_t>(target_pos_.load(std::memory_order_relaxed));
        const int64_t jump = static_cast<int64_t>(tpos) - pending;
        const uint32_t ajump = static_cast<uint32_t>(jump < 0 ? -jump : jump);
        if (ajump > peak_csp_step_.load(std::memory_order_relaxed)) {
            peak_csp_step_.store(ajump, std::memory_order_relaxed);
        }
        actual_pos_.store(static_cast<uint32_t>(
            static_cast<uint32_t>(pending)
#ifdef __wasm__
            - static_cast<uint32_t>(cut_lag)
#endif
            - static_cast<uint32_t>(sag_.load(std::memory_order_relaxed))), std::memory_order_relaxed);
        csp_pending_.store(static_cast<uint32_t>(tpos), std::memory_order_relaxed);

        const int64_t delta = static_cast<int64_t>(pending) - static_cast<int64_t>(old_apos);
        const int64_t vel = (delta * 1'000'000LL) / static_cast<int64_t>(dt_us);
        actual_vel_.store(static_cast<uint32_t>(static_cast<int32_t>(vel)), std::memory_order_relaxed);

        const int32_t ferr = tpos - pending;
        following_error_.store(static_cast<uint32_t>(ferr), std::memory_order_relaxed);

        const uint32_t ferr_win = ferr_window_.load(std::memory_order_relaxed);
        const uint32_t aferr = static_cast<uint32_t>(ferr < 0 ? -static_cast<int64_t>(ferr) : static_cast<int64_t>(ferr));
        if (ferr_win != 0xFFFFFFFFu && aferr > ferr_win) {
            st = State::Fault;
            cia_state_.store(static_cast<uint8_t>(st), std::memory_order_relaxed);
            error_code_.store(0x8321u, std::memory_order_relaxed);
            statusword_.store(cia402::SW_VOLTAGE_ENABLED | cia402::SW_FAULT,
                              std::memory_order_relaxed);
        }
    } else if (st == State::OperationEnabled && mode == 9 /* MODE_CSV */) {
        const int32_t tvel = static_cast<int32_t>(target_vel_.load(std::memory_order_relaxed));
        const int32_t old_apos = static_cast<int32_t>(actual_pos_.load(std::memory_order_relaxed));
        const int64_t step = (static_cast<int64_t>(tvel) * static_cast<int64_t>(dt_us)) / 1'000'000LL;
        const int32_t new_apos = static_cast<int32_t>(static_cast<int64_t>(old_apos) + step);
        actual_pos_.store(static_cast<uint32_t>(new_apos), std::memory_order_relaxed);
        csp_pending_.store(static_cast<uint32_t>(new_apos), std::memory_order_relaxed);
        actual_vel_.store(static_cast<uint32_t>(tvel), std::memory_order_relaxed);
        following_error_.store(0, std::memory_order_relaxed);
    } else if (st == State::OperationEnabled && mode == 10 /* MODE_CST */) {
        actual_torque_.store(target_torque_.load(std::memory_order_relaxed),
                             std::memory_order_relaxed);
    } else if (st == State::Fault || st == State::FaultReactionActive) {
        if (error_code_.load(std::memory_order_relaxed) == 0) {
            error_code_.store(0x8321u, std::memory_order_relaxed);
        }
    } else {
        actual_vel_.store(0, std::memory_order_relaxed);
        following_error_.store(0, std::memory_order_relaxed);
        error_code_.store(0, std::memory_order_relaxed);
    }
}

void FakeSlave::handle_al_ctrl_write(const uint8_t* d, uint16_t len) noexcept {
    if (!d || len < 1) return;
    const uint8_t tgt = d[0] & 0x0F;
    al_target_.store(tgt, std::memory_order_relaxed);
    // Real slaves would gate transitions on init/PDO mapping; for FakeIO we
    // accept every requested transition immediately.
    al_state_.store(tgt, std::memory_order_relaxed);
}

bool FakeSlave::process_frame_in_place(uint8_t* buf, size_t len) noexcept {
    // Optional frame-loss injection for synthetic tests.
    uint16_t drops = drop_next_frames_.load(std::memory_order_acquire);
    if (drops > 0) {
        drop_next_frames_.store(static_cast<uint16_t>(drops - 1), std::memory_order_release);
        return false;
    }

    MutableFrameParser fp(buf, len);
    if (!fp.valid()) return false;

    bool any_serviced = false;
    MutableFrameParser::Datagram dg;
    while (fp.next(dg)) {
        switch (dg.cmd) {
        case Cmd::BRD: {
            // Broadcast read — fill in our value if it's a known register.
            if (offset_of(dg.address) == REG_DL_STATUS && dg.data_len >= 2) {
                dg.data[0] = 0x01;
                dg.data[1] = 0x00;
            } else if (offset_of(dg.address) == REG_AL_STATUS && dg.data_len >= 2) {
                dg.data[0] = al_state_.load(std::memory_order_relaxed);
                dg.data[1] = 0x00;
            }
            MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
            any_serviced = true;
            break;
        }
        case Cmd::BWR: {
            if (offset_of(dg.address) == REG_AL_CTRL) {
                handle_al_ctrl_write(dg.data, dg.data_len);
            }
            MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
            any_serviced = true;
            break;
        }
        case Cmd::FPRD: {
            if (station_of(dg.address) != station_) break;
            const uint16_t off = offset_of(dg.address);
            if (off == REG_AL_STATUS && dg.data_len >= 2) {
                dg.data[0] = al_state_.load(std::memory_order_relaxed);
                dg.data[1] = 0x00;
            } else if (off == REG_AL_CTRL && dg.data_len >= 2) {
                dg.data[0] = al_target_.load(std::memory_order_relaxed);
                dg.data[1] = 0x00;
            } else if (off == REG_AL_STATUSCODE && dg.data_len >= 2) {
                dg.data[0] = 0x00;
                dg.data[1] = 0x00;
            } else if ((off == REG_DC_SYS_TIME || off == REG_DC_SYS_OFFSET) && dg.data_len >= 8) {
                // 0x0910 = ESC DC System Time; 0x0920 = legacy DC drift sample
                // register. Add optional dc_drift_inject_ns_ on 0x0920 so tests
                // can verify both clean DC lock and DC-drift fault trip.
                uint64_t now_ns = 0;
                auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
                if (t) now_ns = t->get_system_time_ns();
                if (off == REG_DC_SYS_OFFSET) {
                    const int64_t inj = dc_drift_inject_ns_.load(std::memory_order_relaxed);
                    now_ns = static_cast<uint64_t>(static_cast<int64_t>(now_ns) + inj);
                }
                put_u64_le(dg.data, now_ns);
            } else if (off == REG_DC_SYS_TIME_DIFF && dg.data_len >= 4) {
                // ETG.1000.4 §9.1.5: ESC 0x092C System Time Difference (31-bit
                // sign-magnitude). Reflects the last FRMW-computed diff plus
                // any injected test drift.
                const int64_t diff = static_cast<int64_t>(dc_sys_time_diff_ns_.load(std::memory_order_relaxed))
                                   + dc_drift_inject_ns_.load(std::memory_order_relaxed);
                put_u32_le(dg.data, encode_dc_sys_time_diff(diff));
            } else if (off == ((read_ || io_product_) ? 0x1080 : 0x1400) && dg.data_len >= SDO_MAILBOX_LEN) {
                if (sdo_response_ready_) {
                    std::memcpy(dg.data, sdo_response_buf_, SDO_MAILBOX_LEN);
                    sdo_response_ready_ = false;
                } else {
                    std::memset(dg.data, 0, SDO_MAILBOX_LEN);
                }
            } else if (off >= REG_PDI_TX_BASE && off < REG_PDI_TX_BASE + TXPDO_BYTES) {
                const uint16_t skip = static_cast<uint16_t>(off - REG_PDI_TX_BASE);
                uint8_t tx[TXPDO_BYTES];
                snapshot_txpdo(tx);
                const uint16_t avail = static_cast<uint16_t>(TXPDO_BYTES - skip);
                const uint16_t cpy   = dg.data_len < avail ? dg.data_len : avail;
                std::memcpy(dg.data, &tx[skip], cpy);
            }
            MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
            any_serviced = true;
            break;
        }
        case Cmd::FPWR: {
            if (station_of(dg.address) != station_) break;
            const uint16_t off = offset_of(dg.address);
            if (off == REG_AL_CTRL) {
                handle_al_ctrl_write(dg.data, dg.data_len);
            } else if (off == 0x0400 && dg.data_len >= 2) {
                sm_wd_divider_.store(get_u16_le(dg.data), std::memory_order_relaxed);
            } else if (off == 0x0410 && dg.data_len >= 2) {
                sm_wd_pd_.store(get_u16_le(dg.data), std::memory_order_relaxed);
            } else if (off == 0x0420 && dg.data_len >= 2) {
                sm_wd_sm_.store(get_u16_le(dg.data), std::memory_order_relaxed);
            } else if (off == 0x0980 && dg.data_len >= 2) {
                dc_assign_activate_.store(get_u16_le(dg.data), std::memory_order_relaxed);
            } else if (off == 0x0990 && dg.data_len >= 8) {
                uint64_t v = 0;
                for (uint8_t i = 0; i < 8; ++i) v |= static_cast<uint64_t>(dg.data[i]) << (8u * i);
                dc_sync0_start_ns_.store(v, std::memory_order_relaxed);
            } else if (off == 0x09A0 && dg.data_len >= 4) {
                dc_sync0_cycle_ns_.store(get_u32_le(dg.data), std::memory_order_relaxed);
            } else if (off == 0x09A4 && dg.data_len >= 4) {
                dc_sync1_cycle_ns_.store(get_u32_le(dg.data), std::memory_order_relaxed);
            } else if (off == 0x1000 && dg.data_len >= SDO_MAILBOX_LEN) {
                const uint8_t* mb  = dg.data;
                const uint16_t coe = get_u16_le(&mb[6]);
                const uint8_t  svc = static_cast<uint8_t>((coe >> 12) & 0xF);
                const uint8_t  cmd = mb[8];
                const uint8_t  cnt = static_cast<uint8_t>((mb[5] >> 4) & 0x7);
                if (svc == /*SDO Request*/ 0x02 && (cmd & 0xE0) == 0x40) {
                    const uint16_t idx = get_u16_le(&mb[9]);
                    const uint8_t  sub = mb[11];
                    if (build_sdo_upload_response(idx, sub, cnt, sdo_response_buf_)) {
                        sdo_response_ready_ = true;
                    } else {
                        // CoE SDO Abort 0x06020000: Object does not exist in OD.
                        build_sdo_abort_response(idx, sub, cnt, 0x06020000u, sdo_response_buf_);
                        sdo_response_ready_ = true;
                    }
                } else if (svc == 0x02 && (cmd & 0xE0) == 0x20) {
                    const uint16_t idx = get_u16_le(&mb[9]);
                    const uint8_t  sub = mb[11];
                    const uint8_t  size_code = (cmd >> 2) & 0x03;
                    const uint8_t  bytes = static_cast<uint8_t>(4 - size_code);
                    if (idx == 0x6098 && !homing_method_supported(static_cast<int8_t>(mb[12]))) {
                        // 0x06090030: value outside the parameter's range.
                        build_sdo_abort_response(idx, sub, cnt, 0x06090030u, sdo_response_buf_);
                        sdo_response_ready_ = true;
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                        any_serviced = true;
                        break;
                    }
                    record_sdo_download(idx, sub, &mb[12], bytes);
                    apply_sdo_download(idx, sub, &mb[12], bytes);
                    // Stage CoE download confirm (0x60) so tracked SDO
                    // downloads complete cleanly in 1-2 cycles.
                    build_sdo_download_confirm(idx, sub, cnt, sdo_response_buf_);
                    sdo_response_ready_ = true;
                } else if (svc == 0x02 && (cmd & 0xE0) == 0x60 && sdo_seg_active_) {
                    if (build_sdo_segment_response(cnt, sdo_response_buf_)) {
                        sdo_response_ready_ = true;
                    }
                }
            } else if (off >= REG_PDI_RX_BASE && off < REG_PDI_RX_BASE + RXPDO_BYTES) {
                apply_rxpdo(dg.data, dg.data_len);
            }
            MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
            any_serviced = true;
            break;
        }
        case Cmd::LRD: {
            if (dg.data_len >= 2 && dg.address == LOG_BASE) {
                const uint16_t di = dio_inputs_.load(std::memory_order_relaxed);
                put_u16_le(dg.data, di);
            }
            MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
            any_serviced = true;
            break;
        }
        case Cmd::LWR: {
            if (dg.data_len >= 2 && dg.address == LOG_BASE) {
                apply_rxpdo(dg.data, dg.data_len);
            }
            MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
            any_serviced = true;
            break;
        }
        case Cmd::LRW: {
            // This drive's part of the frame; the rest belongs to the others.
            if (dg.address == LOG_BASE && slot_bytes_ != 0) {
                if (slot_off_ + slot_bytes_ > dg.data_len) break;
                dg.data    += slot_off_;
                dg.data_len = slot_bytes_;
            }
            if (io_product_) {
                // Passive I/O slots preserve discovery and LRW byte offsets.
                // The machine model supplies the panel signals separately.
                if (io_wkc_ == 1) {
                    for (size_t i = 0; i < slot_bytes_; ++i) dg.data[i] = 0;
                }
                MutableFrameParser::inc_wkc(dg.wkc_ptr, io_wkc_);
                any_serviced = true;
                break;
            }
            if (read_) {                                 // only sends
                ++tx_count_;
                for (size_t i = 0; i < 2; ++i) {
                    uint64_t at = 0;
                    const uint8_t bits = settings_[i][0x16];
                    const bool ok = bits != 0 && settings_[i][0x15] == 0 && read_(i, bits, at);
                    put_u16_le(&dg.data[i * 10], static_cast<uint16_t>((tx_count_ & 3u) << 14 | (ok ? 0x0004u : 0x0002u)));
                    put_u64_le(&dg.data[i * 10 + 2], ok ? at : 0);
                }
                MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                any_serviced = true;
                break;
            }
            // Dynamic CiA-402 process-data exchange matching the PDO pair the
            // master assigned via 0x1C12/0x1C13 (ClearPath CSP 0x1601/0x1A01,
            // Combined 0x1600/0x1A00, CSV 0x1602/0x1A02, or legacy fallback).
            const uint16_t rx_pdo = assigned_rx_pdo_.load(std::memory_order_acquire);
            const uint16_t tx_pdo = assigned_tx_pdo_.load(std::memory_order_acquire);
            if (dg.address == LOG_BASE && rx_pdo == 0x1601u && tx_pdo == 0x1A01u && dg.data_len >= 16) {
                // ClearPath-EC CSP (0x1601 / 0x1A01):
                //   Rx (10B): [0..1] cw, [2..5] tpos, [6..9] DO
                //   Tx (18B): [0..1] sw, [2..5] apos, [6..9] ferr, [10..13] DI, [14..15] err, [16..17] atrq
                controlword_.store(get_u16_le(&dg.data[0]), std::memory_order_relaxed);
                target_pos_.store(get_u32_le(&dg.data[2]), std::memory_order_relaxed);
                dio_outputs_.store(static_cast<uint16_t>(get_u32_le(&dg.data[6]) & 0xFFFFu),
                                   std::memory_order_relaxed);
                tick_cia402();

                put_u16_le(&dg.data[0], statusword_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[2], actual_pos_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[6], following_error_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[10], static_cast<uint32_t>(dio_inputs_.load(std::memory_order_relaxed)));
                put_u16_le(&dg.data[14], error_code_.load(std::memory_order_relaxed));
                if (dg.data_len >= 18) put_u16_le(&dg.data[16], static_cast<uint16_t>(actual_torque_.load(std::memory_order_relaxed)));
                if (dg.data_len > 18) std::memset(&dg.data[18], 0, dg.data_len - 18);
            } else if (dg.address == LOG_BASE && rx_pdo == 0x1600u && tx_pdo == 0x1A00u && dg.data_len >= 23) {
                // ClearPath-EC Combined (0x1600 / 0x1A00):
                //   Rx (17B): [0..1] cw, [2] mode, [3..6] tpos, [7..10] tvel, [11..12] ttrq, [13..16] DO
                //   Tx (23B): [0..1] err, [2..3] sw, [4] mdisp, [5..8] apos, [9..12] avel, [13..14] atrq, [15..18] ferr, [19..22] DI
                controlword_.store(get_u16_le(&dg.data[0]), std::memory_order_relaxed);
                mode_op_.store(dg.data[2], std::memory_order_relaxed);
                target_pos_.store(get_u32_le(&dg.data[3]), std::memory_order_relaxed);
                target_vel_.store(get_u32_le(&dg.data[7]), std::memory_order_relaxed);
                target_torque_.store(static_cast<int16_t>(get_u16_le(&dg.data[11])), std::memory_order_relaxed);
                dio_outputs_.store(static_cast<uint16_t>(get_u32_le(&dg.data[13]) & 0xFFFFu),
                                   std::memory_order_relaxed);
                tick_cia402();

                put_u16_le(&dg.data[0], error_code_.load(std::memory_order_relaxed));
                put_u16_le(&dg.data[2], statusword_.load(std::memory_order_relaxed));
                dg.data[4] = mode_op_display_.load(std::memory_order_relaxed);
                put_u32_le(&dg.data[5], actual_pos_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[9], actual_vel_.load(std::memory_order_relaxed));
                put_u16_le(&dg.data[13], static_cast<uint16_t>(actual_torque_.load(std::memory_order_relaxed)));
                put_u32_le(&dg.data[15], following_error_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[19], static_cast<uint32_t>(dio_inputs_.load(std::memory_order_relaxed)));
                if (dg.data_len > 23) std::memset(&dg.data[23], 0, dg.data_len - 23);
            } else if (dg.address == LOG_BASE && rx_pdo == 0x1602u && tx_pdo == 0x1A02u && dg.data_len >= 16) {
                // ClearPath-EC CSV (0x1602 / 0x1A02):
                //   Rx (10B): [0..1] cw, [2..5] tvel, [6..9] DO
                //   Tx (18B): [0..1] sw, [2..5] apos, [6..9] avel, [10..13] DI, [14..15] err, [16..17] atrq
                controlword_.store(get_u16_le(&dg.data[0]), std::memory_order_relaxed);
                target_vel_.store(get_u32_le(&dg.data[2]), std::memory_order_relaxed);
                dio_outputs_.store(static_cast<uint16_t>(get_u32_le(&dg.data[6]) & 0xFFFFu),
                                   std::memory_order_relaxed);
                tick_cia402();

                put_u16_le(&dg.data[0], statusword_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[2], actual_pos_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[6], actual_vel_.load(std::memory_order_relaxed));
                put_u32_le(&dg.data[10], static_cast<uint32_t>(dio_inputs_.load(std::memory_order_relaxed)));
                put_u16_le(&dg.data[14], error_code_.load(std::memory_order_relaxed));
                if (dg.data_len >= 18) put_u16_le(&dg.data[16], static_cast<uint16_t>(actual_torque_.load(std::memory_order_relaxed)));
                if (dg.data_len > 18) std::memset(&dg.data[18], 0, dg.data_len - 18);
            } else if (dg.address == LOG_BASE && dg.data_len >= 11) {
                // Legacy default_csp_layout (11B Rx / 13B Tx).
                const uint16_t cw     = get_u16_le(&dg.data[0]);
                const int8_t   mode   = static_cast<int8_t>(dg.data[2]);
                const int32_t  tpos   = i32_le(&dg.data[3]);
                const uint32_t do_bm  = get_u32_le(&dg.data[7]);
                controlword_.store(cw,   std::memory_order_relaxed);
                mode_op_.store(static_cast<uint8_t>(mode), std::memory_order_relaxed);
                target_pos_.store(static_cast<uint32_t>(tpos), std::memory_order_relaxed);
                dio_outputs_.store(static_cast<uint16_t>(do_bm & 0xFFFFu),
                                   std::memory_order_relaxed);
                tick_cia402();

                put_u16_le(&dg.data[0], statusword_.load(std::memory_order_relaxed));
                dg.data[2] = static_cast<uint8_t>(mode_op_display_.load(std::memory_order_relaxed));
                put_i32_le(&dg.data[3],
                           static_cast<int32_t>(actual_pos_.load(std::memory_order_relaxed)));
                put_u32_le(&dg.data[7],
                           static_cast<uint32_t>(dio_inputs_.load(std::memory_order_relaxed)));
                put_u16_le(&dg.data[11], error_code_.load(std::memory_order_relaxed));
                if (dg.data_len > 13) std::memset(&dg.data[13], 0, dg.data_len - 13);
            } else if (dg.data_len >= 2 && dg.address == LOG_BASE) {
                apply_rxpdo(dg.data, dg.data_len);
                const uint16_t di = dio_inputs_.load(std::memory_order_relaxed);
                put_u16_le(dg.data, di);
            }
            const int16_t ovr = wkc_override_.load(std::memory_order_acquire);
            if (ovr >= 0) {
                MutableFrameParser::set_wkc(dg.wkc_ptr, static_cast<uint16_t>(ovr));
            } else {
                MutableFrameParser::inc_wkc(dg.wkc_ptr, 3);
            }
            any_serviced = true;
            break;
        }
        case Cmd::FRMW: {
            // ETG.1000 DC reference-clock distribution (ESC reg 0x0910, 4 or 8 B).
            // Reference slave reads its local System Time into the datagram and
            // increments WKC; downstream DC slaves latch the value and update
            // their ESC 0x092C System Time Difference.
            const uint16_t off = offset_of(dg.address);
            if (off != REG_DC_SYS_TIME || dg.data_len < 4) break;
            uint64_t local_ns = 0;
            auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
            if (t) local_ns = t->get_system_time_ns();
            if (station_of(dg.address) == station_) {
                if (dg.data_len >= 8) put_u64_le(dg.data, local_ns);
                else                  put_u32_le(dg.data, static_cast<uint32_t>(local_ns));
                dc_last_ref_time_ns_.store(local_ns, std::memory_order_relaxed);
                dc_sys_time_diff_ns_.store(0, std::memory_order_relaxed);
            } else {
                const uint64_t ref_ns = (dg.data_len >= 8)
                    ? get_u64_le(dg.data)
                    : static_cast<uint64_t>(get_u32_le(dg.data));
                const int64_t diff = (dg.data_len >= 8)
                    ? (static_cast<int64_t>(local_ns) - static_cast<int64_t>(ref_ns))
                    : static_cast<int64_t>(static_cast<int32_t>(
                          static_cast<uint32_t>(local_ns) - static_cast<uint32_t>(ref_ns)));
                dc_last_ref_time_ns_.store(ref_ns, std::memory_order_relaxed);
                dc_sys_time_diff_ns_.store(static_cast<int32_t>(diff), std::memory_order_relaxed);
            }
            MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
            any_serviced = true;
            break;
        }
        default:
            break;
        }
        if (!dg.more) break;
    }

    if (any_serviced) {
        wkc_serviced_.fetch_add(1, std::memory_order_relaxed);
    }
    return true;
}

void FakeSlave::process_frame(uint8_t* buf, size_t len) noexcept {
    if (!process_frame_in_place(buf, len)) return;
    if (net_ && net_->send_packet(nic_idx_, buf, len)) {
        frames_out_.fetch_add(1, std::memory_order_relaxed);
    }
}

void FakeSlave::run_stimulus() noexcept {
    // Generates moving values so a passive `fake` snapshot shows life. Called
    // every loop iteration (100 µs); we throttle on tick count so the visible
    // changes happen at sub-Hz.
    ++stim_tick_;
    // Every 1000 iterations (~100 ms): bump the unipolar counter, walk the
    // DI bit pattern, and step the bipolar triangle wave one notch.
    if ((stim_tick_ % 1000) != 0) return;

    const uint16_t prev_uni = static_cast<uint16_t>(adc_unipolar_[0].load(std::memory_order_relaxed));
    adc_unipolar_[0].store(static_cast<int16_t>(prev_uni + 100), std::memory_order_relaxed);

    static int16_t bip0 = 0;
    static int16_t bip_dir = 256;
    bip0 = static_cast<int16_t>(bip0 + bip_dir);
    if (bip0 >  20000) bip_dir = -256;
    if (bip0 < -20000) bip_dir =  256;
    adc_bipolar_[0].store(bip0, std::memory_order_relaxed);

    static uint16_t di_walk = 1;
    di_walk = static_cast<uint16_t>((di_walk << 1) | (di_walk >> 15));
    if (di_walk == 0) di_walk = 1;
    dio_inputs_.store(di_walk, std::memory_order_relaxed);
}

// Guarantee the CiA-402 FSA advances at least once per period. This covers the
// auto NotReady→SwitchOnDisabled on boot and any CLI injection paths that don't
// feed through an LRW datagram.
void FakeSlave::service_pending() noexcept {
    if (pending_cw_.exchange(0, std::memory_order_acq_rel)) tick_cia402();
}

void FakeSlave::run_loop() {
    auto* t = kernel::g_platform->get_timer_ops();
    uint64_t next_us = t->get_system_time_us();

    for (;;) {
        // Reuse ecat_b jitter tracker — same 200 µs nominal period; our 100 µs
        // cadence will show slack rather than overruns and that's the intent.
        diag::rt::ecat_b.sample(t->get_system_time_ns());

        next_us += PERIOD_US;

        // Drain whatever the NIC has queued. process_frame handles each.
        if (net_) {
            net_->poll_rx(&FakeSlave::rx_trampoline, this, 8);
        }

        service_pending();

        run_stimulus();

        const uint64_t now = t->get_system_time_us();
        if (now > next_us) {
            next_us = now;
        } else {
            // Block to the absolute deadline on a dedicated hart. The HAL
            // yields to other workers when the placement shares this hart.
            t->wait_until_ns(next_us * 1000ULL);
        }
    }
}

void FakeSlave::thread_entry(void* arg) {
    auto* self = static_cast<FakeSlave*>(arg);
    if (!self || !kernel::g_platform) kernel::util::cpu_halt();
    self->net_ = kernel::g_platform->get_net_ops(self->nic_idx_);
    if (!self->net_) {
        early_uart_puts("[FakeSlave] no NIC available — halting thread\n");
        kernel::util::cpu_halt();
    }
    self->run_loop();
}

void FakeSlave::reset_for_test() noexcept {
    al_state_.store(AL_INIT, std::memory_order_relaxed);
    al_target_.store(AL_INIT, std::memory_order_relaxed);
    frames_in_.store(0, std::memory_order_relaxed);
    frames_out_.store(0, std::memory_order_relaxed);
    wkc_serviced_.store(0, std::memory_order_relaxed);
    dio_inputs_.store(0, std::memory_order_relaxed);
    dio_outputs_.store(0, std::memory_order_relaxed);
    controlword_.store(0, std::memory_order_relaxed);
    statusword_.store(0, std::memory_order_relaxed);
    mode_op_.store(0, std::memory_order_relaxed);
    mode_op_display_.store(0, std::memory_order_relaxed);
    target_pos_.store(0, std::memory_order_relaxed);
    actual_pos_.store(0, std::memory_order_relaxed);
    target_vel_.store(0, std::memory_order_relaxed);
    actual_vel_.store(0, std::memory_order_relaxed);
    target_torque_.store(0, std::memory_order_relaxed);
    actual_torque_.store(0, std::memory_order_relaxed);
    following_error_.store(0, std::memory_order_relaxed);
    error_code_.store(0, std::memory_order_relaxed);
    cia_state_.store(static_cast<uint8_t>(cia402::State::NotReadyToSwitchOn), std::memory_order_relaxed);
    csp_pending_.store(0, std::memory_order_relaxed);
    pending_cw_.store(1, std::memory_order_relaxed);
    force_fault_ticks_.store(0, std::memory_order_relaxed);
    homing_attained_.store(0, std::memory_order_relaxed);
    homing_running_.store(0, std::memory_order_relaxed);
    itp_value_.store(25, std::memory_order_relaxed);
    itp_index_.store(-5, std::memory_order_relaxed);
    assigned_rx_pdo_.store(0, std::memory_order_relaxed);
    assigned_tx_pdo_.store(0, std::memory_order_relaxed);
    ferr_window_.store(0xFFFFFFFFu, std::memory_order_relaxed);
    ferr_timeout_ms_.store(0, std::memory_order_relaxed);
    fault_reaction_.store(0xFFFFu, std::memory_order_relaxed);
    brake_delay_ms_.store(0, std::memory_order_relaxed);
    overspeed_ms_.store(10, std::memory_order_relaxed);
    touch_probe_fn_.store(0x1713u, std::memory_order_relaxed);
    sw_limit_neg_.store(0, std::memory_order_relaxed);
    sw_limit_pos_.store(0, std::memory_order_relaxed);
    homing_method_.store(37, std::memory_order_relaxed);
    dc_sync0_cycle_ns_.store(0, std::memory_order_relaxed);
    dc_sync0_start_ns_.store(0, std::memory_order_relaxed);
    dc_sync1_cycle_ns_.store(0, std::memory_order_relaxed);
    dc_assign_activate_.store(0, std::memory_order_relaxed);
    dc_last_ref_time_ns_.store(0, std::memory_order_relaxed);
    dc_sys_time_diff_ns_.store(0, std::memory_order_relaxed);
    sm_wd_divider_.store(0, std::memory_order_relaxed);
    sm_wd_pd_.store(0, std::memory_order_relaxed);
    sm_wd_sm_.store(0, std::memory_order_relaxed);
    drop_next_frames_.store(0, std::memory_order_relaxed);
    wkc_override_.store(-1, std::memory_order_relaxed);
    dc_drift_inject_ns_.store(0, std::memory_order_relaxed);
    sdo_response_ready_ = false;
    sdo_seg_active_ = false;
    sdo_seg_total_ = 0;
    sdo_seg_sent_ = 0;
    clear_sdo_history();
}

// ===========================================================================
// Synthetic Multi-Device EtherCAT Bus Emulator & Self-Test Suite
// ===========================================================================
// Models a realistic 8-slave heterogeneous CNC topology in-memory without
// touching live NICs or global master state:
//   [0] 0x1001  EK1100         (coupler, no mailbox, 0B PDO, 0 mA)
//   [1] 0x1002  EL1809         (16-ch DI, no mailbox, 2B TxPDO, 100 mA)
//   [2] 0x1003  EL2809         (16-ch DO, no mailbox, 2B RxPDO, 140 mA)
//   [3] 0x1004  EL3162         (2-ch AI, CoE SM1=0x1080, 8B TxPDO, 190 mA)
//   [4] 0x1005  EL5042         (2-ch BiSS-C encoder, CoE SM1=0x1080, DC 0x0300, 20B TxPDO, 120 mA)
//   [5] 0x1006  ClearPath-EC X (CiA-402 servo, CoE SM1=0x1400, DC 0x0300, 16B LRW)
//   [6] 0x1007  ClearPath-EC Y (CiA-402 servo, CoE SM1=0x1400, DC 0x0300, 16B LRW)
//   [7] 0x1008  ClearPath-EC Z (CiA-402 servo, CoE SM1=0x1400, DC 0x0300, 16B LRW)
namespace {

enum class SynthKind : uint8_t {
    Coupler = 0,
    EL1809,
    EL2809,
    EL3162,
    EL5042,
    ClearPathServo,
};

struct SynthSlave {
    SynthKind kind       = SynthKind::Coupler;
    uint16_t  station    = 0;
    uint32_t  vid        = 0;
    uint32_t  pid        = 0;
    uint32_t  rev        = 0;
    uint16_t  sm1_addr   = 0;     // 0 = no mailbox
    uint16_t  ebus_ma    = 0;
    uint16_t  dc_assign  = 0;
    uint8_t   rx_bytes   = 0;
    uint8_t   tx_bytes   = 0;
    uint8_t   lrw_offset = 0;

    uint8_t   al_state   = AL_INIT;
    bool      al_err_ind = false;
    bool      dropped    = false; // fault-injection: drop transit processing

    // CoE mailbox state (single-slot, matching physical ESC SM0/SM1).
    uint8_t   mb_resp[16]{};
    bool      mb_ready   = false;
    uint8_t   seg_buf[64]{};
    uint16_t  seg_total  = 0;
    uint16_t  seg_sent   = 0;
    bool      seg_toggle = false;
    bool      seg_active = false;

    // ESC DC & SM watchdog registers.
    uint32_t  dc_sync0_cycle_ns = 0;
    uint64_t  dc_sync0_start_ns = 0;
    uint32_t  dc_sync1_cycle_ns = 0;
    uint16_t  dc_act_reg        = 0;
    uint64_t  dc_local_time_ns  = 1'000'000'000ULL;
    uint64_t  dc_latched_ref_ns = 0;
    int32_t   dc_sys_diff_ns    = 0;
    uint16_t  wd_div            = 0;
    uint16_t  wd_pd             = 0;

    // Device-specific process data & OD state.
    uint16_t  di_bits           = 0;
    uint16_t  do_bits           = 0;
    int16_t   ai_ch[2]{};
    // EL5042 BiSS-C state.
    uint64_t  enc_pos[2]{};
    uint8_t   enc_cycle_cnt[2]{};
    bool      enc_ready[2]{true, true};
    bool      enc_err[2]{false, false};
    bool      enc_txpdo_stale[2]{false, false};
    bool      enc_freeze_cnt    = false;
    // ClearPath-EC CiA-402 servo state.
    uint8_t   itp_val           = 25;
    int8_t    itp_idx           = -5;
    uint16_t  rx_pdo_assigned   = 0x1601;
    uint16_t  tx_pdo_assigned   = 0x1A01;
    uint32_t  calc_copy_ns      = 15000;
    uint32_t  ferr_window       = 0xFFFFFFFFu;
    cia402::State fsa_state     = cia402::State::SwitchOnDisabled;
    int8_t    mode_op           = 8;
    uint16_t  cw                = 0;
    uint16_t  sw                = cia402::SW_VOLTAGE_ENABLED | cia402::SW_SWITCH_ON_DISABLED;
    int32_t   target_pos        = 0;
    int32_t   pending_pos       = 0;
    int32_t   actual_pos        = 0;
    int32_t   following_error   = 0;
    uint32_t  servo_di          = 0;
    uint32_t  servo_do          = 0;
    uint16_t  error_code        = 0;
};

struct SyntheticBus {
    static constexpr size_t NUM_SLAVES = 8;
    SynthSlave slaves[NUM_SLAVES]{};

    void init_default_cnc() noexcept {
        for (auto& s : slaves) s = SynthSlave{};
        // [0] EK1100
        slaves[0].kind = SynthKind::Coupler;
        slaves[0].station = 0x1001; slaves[0].vid = 0x00000002u; slaves[0].pid = 0x044C2C52u;
        slaves[0].rev = 0x00110000u; slaves[0].sm1_addr = 0; slaves[0].ebus_ma = 0;
        // [1] EL1809 (16-ch DI, 2B Tx)
        slaves[1].kind = SynthKind::EL1809;
        slaves[1].station = 0x1002; slaves[1].vid = 0x00000002u; slaves[1].pid = 0x07113052u;
        slaves[1].sm1_addr = 0; slaves[1].ebus_ma = 100; slaves[1].tx_bytes = 2;
        slaves[1].di_bits = 0xA55Au;
        // [2] EL2809 (16-ch DO, 2B Rx)
        slaves[2].kind = SynthKind::EL2809;
        slaves[2].station = 0x1003; slaves[2].vid = 0x00000002u; slaves[2].pid = 0x0AF93052u;
        slaves[2].sm1_addr = 0; slaves[2].ebus_ma = 140; slaves[2].rx_bytes = 2;
        // [3] EL3162 (2-ch AI, 8B Tx, CoE SM1=0x1080)
        slaves[3].kind = SynthKind::EL3162;
        slaves[3].station = 0x1004; slaves[3].vid = 0x00000002u; slaves[3].pid = 0x0C5A3052u;
        slaves[3].rev = 0x00100000u; slaves[3].sm1_addr = 0x1080u; slaves[3].ebus_ma = 190;
        slaves[3].tx_bytes = 8; slaves[3].ai_ch[0] = 12345; slaves[3].ai_ch[1] = -4321;
        // [4] EL5042 (2-ch BiSS-C, 20B Tx, CoE SM1=0x1080, DC 0x0300)
        slaves[4].kind = SynthKind::EL5042;
        slaves[4].station = 0x1005; slaves[4].vid = 0x00000002u; slaves[4].pid = 0x13B23052u;
        slaves[4].rev = 0x00100000u; slaves[4].sm1_addr = 0x1080u; slaves[4].ebus_ma = 120;
        slaves[4].dc_assign = 0x0300u; slaves[4].tx_bytes = 20; slaves[4].calc_copy_ns = 10000u;
        slaves[4].enc_pos[0] = 0x000000123456789AULL;
        slaves[4].enc_pos[1] = 0x0000000000ABCDEFULL;
        // [5..7] 3x ClearPath-EC (X, Y, Z)
        for (size_t k = 0; k < 3; ++k) {
            auto& sv = slaves[5 + k];
            sv.kind = SynthKind::ClearPathServo;
            sv.station = static_cast<uint16_t>(0x1006u + k);
            sv.vid = 0x00000C96u; sv.pid = 0x00000001u; sv.rev = 2u;
            sv.sm1_addr = 0x1400u; sv.dc_assign = 0x0300u;
            sv.rx_bytes = 10; sv.tx_bytes = 16;
            sv.calc_copy_ns = 15000u;
            sv.servo_di = 0x00080004u; // home + ethercat-up
        }
        // Assign contiguous LRW logical offsets.
        uint8_t off = 0;
        for (auto& s : slaves) {
            const uint8_t slot = (s.rx_bytes > s.tx_bytes) ? s.rx_bytes : s.tx_bytes;
            s.lrw_offset = off;
            off = static_cast<uint8_t>(off + slot);
        }
    }

    uint16_t total_lrw_bytes() const noexcept {
        uint16_t total = 0;
        for (const auto& s : slaves) {
            total = static_cast<uint16_t>(total + ((s.rx_bytes > s.tx_bytes) ? s.rx_bytes : s.tx_bytes));
        }
        return total;
    }

    uint16_t expected_lrw_wkc() const noexcept {
        uint16_t wkc = 0;
        for (const auto& s : slaves) {
            if (s.rx_bytes > 0 && s.tx_bytes > 0) wkc = static_cast<uint16_t>(wkc + 3u);
            else if (s.rx_bytes > 0)              wkc = static_cast<uint16_t>(wkc + 2u);
            else if (s.tx_bytes > 0)              wkc = static_cast<uint16_t>(wkc + 1u);
        }
        return wkc;
    }

    uint32_t downstream_ebus_ma() const noexcept {
        bool coupler_seen = false;
        uint32_t sum = 0;
        for (const auto& s : slaves) {
            if (s.kind == SynthKind::Coupler) { coupler_seen = true; continue; }
            if (coupler_seen) sum += s.ebus_ma;
        }
        return sum;
    }

    static void stage_sdo_reply_u32(SynthSlave& s, uint8_t cnt, uint16_t idx, uint8_t sub,
                                    uint32_t val, uint8_t bytes) noexcept {
        std::memset(s.mb_resp, 0, sizeof(s.mb_resp));
        put_u16_le(&s.mb_resp[0], 10);
        s.mb_resp[5] = static_cast<uint8_t>((cnt << 4) | 0x03u);
        put_u16_le(&s.mb_resp[6], static_cast<uint16_t>(0x03u << 12));
        const uint8_t n = static_cast<uint8_t>(4 - bytes);
        s.mb_resp[8] = static_cast<uint8_t>(0x43u | (n << 2));
        put_u16_le(&s.mb_resp[9], idx);
        s.mb_resp[11] = sub;
        put_u32_le(&s.mb_resp[12], val);
        s.mb_ready = true;
    }

    static void stage_sdo_confirm(SynthSlave& s, uint8_t cnt, uint16_t idx, uint8_t sub) noexcept {
        std::memset(s.mb_resp, 0, sizeof(s.mb_resp));
        put_u16_le(&s.mb_resp[0], 10);
        s.mb_resp[5] = static_cast<uint8_t>((cnt << 4) | 0x03u);
        put_u16_le(&s.mb_resp[6], static_cast<uint16_t>(0x03u << 12));
        s.mb_resp[8] = 0x60u;
        put_u16_le(&s.mb_resp[9], idx);
        s.mb_resp[11] = sub;
        s.mb_ready = true;
    }

    static void stage_sdo_abort(SynthSlave& s, uint8_t cnt, uint16_t idx, uint8_t sub,
                                uint32_t code) noexcept {
        std::memset(s.mb_resp, 0, sizeof(s.mb_resp));
        put_u16_le(&s.mb_resp[0], 10);
        s.mb_resp[5] = static_cast<uint8_t>((cnt << 4) | 0x03u);
        put_u16_le(&s.mb_resp[6], static_cast<uint16_t>(0x03u << 12));
        s.mb_resp[8] = 0x80u;
        put_u16_le(&s.mb_resp[9], idx);
        s.mb_resp[11] = sub;
        put_u32_le(&s.mb_resp[12], code);
        s.mb_ready = true;
    }

    static void stage_segmented_init(SynthSlave& s, uint8_t cnt, uint16_t idx, uint8_t sub,
                                     const uint8_t* data, uint16_t len) noexcept {
        if (len > sizeof(s.seg_buf)) len = sizeof(s.seg_buf);
        std::memcpy(s.seg_buf, data, len);
        s.seg_total  = len;
        s.seg_sent   = 0;
        s.seg_toggle = false;
        s.seg_active = true;
        std::memset(s.mb_resp, 0, sizeof(s.mb_resp));
        put_u16_le(&s.mb_resp[0], 10);
        s.mb_resp[5] = static_cast<uint8_t>((cnt << 4) | 0x03u);
        put_u16_le(&s.mb_resp[6], static_cast<uint16_t>(0x03u << 12));
        s.mb_resp[8] = 0x41u;
        put_u16_le(&s.mb_resp[9], idx);
        s.mb_resp[11] = sub;
        put_u32_le(&s.mb_resp[12], len);
        s.mb_ready = true;
    }

    static void stage_segment_next(SynthSlave& s, uint8_t cnt) noexcept {
        if (!s.seg_active) return;
        const uint16_t rem = static_cast<uint16_t>(s.seg_total - s.seg_sent);
        const uint8_t take = static_cast<uint8_t>(rem > 7 ? 7 : rem);
        const bool last = (take == rem);
        std::memset(s.mb_resp, 0, sizeof(s.mb_resp));
        put_u16_le(&s.mb_resp[0], 10);
        s.mb_resp[5] = static_cast<uint8_t>((cnt << 4) | 0x03u);
        put_u16_le(&s.mb_resp[6], static_cast<uint16_t>(0x03u << 12));
        uint8_t cmd = static_cast<uint8_t>(((7 - take) & 0x07u) << 1);
        if (last) cmd |= 0x10u;
        if (s.seg_toggle) cmd |= 0x01u;
        s.mb_resp[8] = cmd;
        std::memcpy(&s.mb_resp[9], &s.seg_buf[s.seg_sent], take);
        s.seg_sent = static_cast<uint16_t>(s.seg_sent + take);
        s.seg_toggle = !s.seg_toggle;
        if (last) s.seg_active = false;
        s.mb_ready = true;
    }

    static void handle_coe_write(SynthSlave& s, const uint8_t* mb) noexcept {
        const uint16_t coe = get_u16_le(&mb[6]);
        const uint8_t  svc = static_cast<uint8_t>((coe >> 12) & 0xF);
        const uint8_t  cmd = mb[8];
        const uint8_t  cnt = static_cast<uint8_t>((mb[5] >> 4) & 0x7);
        if (svc != 0x02u) return;

        if ((cmd & 0xE0u) == 0x40u) {
            const uint16_t idx = get_u16_le(&mb[9]);
            const uint8_t  sub = mb[11];
            if (idx == 0x1018u) {
                if      (sub == 1) stage_sdo_reply_u32(s, cnt, idx, sub, s.vid, 4);
                else if (sub == 2) stage_sdo_reply_u32(s, cnt, idx, sub, s.pid, 4);
                else if (sub == 3) stage_sdo_reply_u32(s, cnt, idx, sub, s.rev, 4);
                else if (sub == 4) stage_sdo_reply_u32(s, cnt, idx, sub, 0xCAFE0000u | s.station, 4);
                else stage_sdo_abort(s, cnt, idx, sub, 0x06090011u);
            } else if ((idx == 0x1C32u || idx == 0x1C33u) && sub == 0x06u) {
                stage_sdo_reply_u32(s, cnt, idx, sub, s.calc_copy_ns, 4);
            } else if (s.kind == SynthKind::ClearPathServo && idx == 0x60C2u && sub == 1) {
                stage_sdo_reply_u32(s, cnt, idx, sub, s.itp_val, 1);
            } else if (s.kind == SynthKind::ClearPathServo && idx == 0x60C2u && sub == 2) {
                stage_sdo_reply_u32(s, cnt, idx, sub, static_cast<uint8_t>(s.itp_idx), 1);
            } else if (s.kind == SynthKind::ClearPathServo && idx == 0x608Fu && sub == 1) {
                stage_sdo_reply_u32(s, cnt, idx, sub, 51200u, 4);
            } else if (s.kind == SynthKind::ClearPathServo && idx == 0x608Fu && sub == 2) {
                stage_sdo_reply_u32(s, cnt, idx, sub, 1u, 4);
            } else if (s.kind == SynthKind::ClearPathServo && idx == 0x1008u && sub == 0) {
                static const char kName[] = "miniOS-fake-servo";
                stage_segmented_init(s, cnt, idx, sub,
                                     reinterpret_cast<const uint8_t*>(kName),
                                     static_cast<uint16_t>(sizeof(kName) - 1));
            } else if (s.kind == SynthKind::ClearPathServo && idx == 0x10F3u && sub == 6) {
                static const uint8_t kDiag[] = {
                    0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x58, 0xAB,
                    'B','u','s',' ','u','n','d','e','r',' ','V', 0, 0
                };
                stage_segmented_init(s, cnt, idx, sub, kDiag, static_cast<uint16_t>(sizeof(kDiag)));
            } else {
                stage_sdo_abort(s, cnt, idx, sub, 0x06020000u);
            }
        } else if ((cmd & 0xE0u) == 0x20u) {
            const uint16_t idx = get_u16_le(&mb[9]);
            const uint8_t  sub = mb[11];
            const uint8_t  bytes = static_cast<uint8_t>(4 - ((cmd >> 2) & 0x03u));
            if (s.kind == SynthKind::ClearPathServo) {
                if (idx == 0x60C2u && sub == 1 && bytes >= 1) s.itp_val = mb[12];
                else if (idx == 0x60C2u && sub == 2 && bytes >= 1) s.itp_idx = static_cast<int8_t>(mb[12]);
                else if (idx == 0x6065u && sub == 0 && bytes >= 4) s.ferr_window = get_u32_le(&mb[12]);
                else if (idx == 0x1C12u && sub == 1 && bytes >= 2) s.rx_pdo_assigned = get_u16_le(&mb[12]);
                else if (idx == 0x1C13u && sub == 1 && bytes >= 2) s.tx_pdo_assigned = get_u16_le(&mb[12]);
            }
            stage_sdo_confirm(s, cnt, idx, sub);
        } else if ((cmd & 0xE0u) == 0x60u && s.seg_active) {
            stage_segment_next(s, cnt);
        }
    }

    static void tick_servo(SynthSlave& s) noexcept {
        using cia402::State;
        if (s.fsa_state == State::Fault && (s.cw & cia402::CW_FAULT_RESET)) {
            s.fsa_state = State::SwitchOnDisabled;
            s.error_code = 0;
        }
        const uint16_t cmd = s.cw & 0x000Fu;
        switch (s.fsa_state) {
            case State::SwitchOnDisabled:
                if ((cmd & 0x0007u) == 0x0006u) s.fsa_state = State::ReadyToSwitchOn;
                break;
            case State::ReadyToSwitchOn:
                if (cmd == 0x0007u) s.fsa_state = State::SwitchedOn;
                else if ((cmd & 0x0002u) == 0) s.fsa_state = State::SwitchOnDisabled;
                break;
            case State::SwitchedOn:
                if (cmd == 0x000Fu) s.fsa_state = State::OperationEnabled;
                else if (cmd == 0x0006u) s.fsa_state = State::ReadyToSwitchOn;
                else if ((cmd & 0x0002u) == 0) s.fsa_state = State::SwitchOnDisabled;
                break;
            case State::OperationEnabled:
                if (cmd == 0x0007u) s.fsa_state = State::SwitchedOn;
                else if (cmd == 0x0006u) s.fsa_state = State::ReadyToSwitchOn;
                else if ((cmd & 0x0004u) == 0) s.fsa_state = State::QuickStopActive;
                else if ((cmd & 0x0002u) == 0) s.fsa_state = State::SwitchOnDisabled;
                break;
            case State::QuickStopActive:
                if ((cmd & 0x0002u) == 0) s.fsa_state = State::SwitchOnDisabled;
                break;
            default: break;
        }
        if (s.fsa_state == State::OperationEnabled && s.mode_op == 8) {
            s.actual_pos = s.pending_pos;
            s.pending_pos = s.target_pos;
            s.following_error = s.target_pos - s.actual_pos;
            const uint32_t aferr = static_cast<uint32_t>(
                s.following_error < 0 ? -static_cast<int64_t>(s.following_error)
                                      : static_cast<int64_t>(s.following_error));
            if (s.ferr_window != 0xFFFFFFFFu && aferr > s.ferr_window) {
                s.fsa_state = State::Fault;
                s.error_code = 0x8321u;
            }
        }
        uint16_t sw = cia402::SW_VOLTAGE_ENABLED;
        switch (s.fsa_state) {
            case State::SwitchOnDisabled: sw |= cia402::SW_SWITCH_ON_DISABLED; break;
            case State::ReadyToSwitchOn:  sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_QUICK_STOP; break;
            case State::SwitchedOn:       sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_SWITCHED_ON | cia402::SW_QUICK_STOP; break;
            case State::OperationEnabled: sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_SWITCHED_ON | cia402::SW_OP_ENABLED | cia402::SW_QUICK_STOP; break;
            case State::QuickStopActive:  sw |= cia402::SW_READY_TO_SWITCH_ON | cia402::SW_SWITCHED_ON | cia402::SW_OP_ENABLED; break;
            case State::Fault:            sw |= cia402::SW_FAULT; break;
            default: break;
        }
        s.sw = sw;
    }

    void transact(uint8_t* frame, size_t len) noexcept {
        MutableFrameParser fp(frame, len);
        if (!fp.valid()) return;
        MutableFrameParser::Datagram dg;
        while (fp.next(dg)) {
            for (size_t i = 0; i < NUM_SLAVES; ++i) {
                auto& s = slaves[i];
                if (s.dropped) continue;
                switch (dg.cmd) {
                case Cmd::BRD:
                    if (offset_of(dg.address) == REG_DL_STATUS && dg.data_len >= 2) {
                        dg.data[0] = 0x01; dg.data[1] = 0x00;
                    }
                    MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    break;
                case Cmd::BWR:
                    if (offset_of(dg.address) == REG_AL_CTRL && dg.data_len >= 1) {
                        s.al_state = static_cast<uint8_t>(dg.data[0] & 0x0Fu);
                        s.al_err_ind = false;
                    }
                    MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    break;
                case Cmd::FPRD: {
                    if (station_of(dg.address) != s.station) break;
                    const uint16_t off = offset_of(dg.address);
                    if (off == REG_AL_STATUS && dg.data_len >= 2) {
                        dg.data[0] = static_cast<uint8_t>(s.al_state | (s.al_err_ind ? AL_ERRACK : 0u));
                        dg.data[1] = 0x00;
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == REG_DC_SYS_TIME && dg.data_len >= 4) {
                        if (dg.data_len >= 8) put_u64_le(dg.data, s.dc_local_time_ns);
                        else                  put_u32_le(dg.data, static_cast<uint32_t>(s.dc_local_time_ns));
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == REG_DC_SYS_TIME_DIFF && dg.data_len >= 4) {
                        put_u32_le(dg.data, encode_dc_sys_time_diff(s.dc_sys_diff_ns));
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (s.sm1_addr != 0 && off == s.sm1_addr && dg.data_len >= 16) {
                        if (s.mb_ready) {
                            std::memcpy(dg.data, s.mb_resp, 16);
                            s.mb_ready = false;
                        } else {
                            std::memset(dg.data, 0, 16);
                        }
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    }
                    break;
                }
                case Cmd::FPWR: {
                    if (station_of(dg.address) != s.station) break;
                    const uint16_t off = offset_of(dg.address);
                    if (off == REG_AL_CTRL && dg.data_len >= 1) {
                        s.al_state = static_cast<uint8_t>(dg.data[0] & 0x0Fu);
                        s.al_err_ind = false;
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == 0x0400u && dg.data_len >= 2) {
                        s.wd_div = get_u16_le(dg.data);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == 0x0410u && dg.data_len >= 2) {
                        s.wd_pd = get_u16_le(dg.data);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == 0x0980u && dg.data_len >= 2) {
                        s.dc_act_reg = get_u16_le(dg.data);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == 0x0990u && dg.data_len >= 8) {
                        uint64_t v = 0;
                        for (uint8_t b = 0; b < 8; ++b) v |= static_cast<uint64_t>(dg.data[b]) << (8u * b);
                        s.dc_sync0_start_ns = v;
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == 0x09A0u && dg.data_len >= 4) {
                        s.dc_sync0_cycle_ns = get_u32_le(dg.data);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (off == 0x09A4u && dg.data_len >= 4) {
                        s.dc_sync1_cycle_ns = get_u32_le(dg.data);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (s.sm1_addr != 0 && off == 0x1000u && dg.data_len >= 16) {
                        handle_coe_write(s, dg.data);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    }
                    break;
                }
                case Cmd::LRW: {
                    if (dg.address != 0) break;
                    const uint8_t slot = (s.rx_bytes > s.tx_bytes) ? s.rx_bytes : s.tx_bytes;
                    if (slot == 0 || static_cast<size_t>(s.lrw_offset) + slot > dg.data_len) break;
                    uint8_t* p = dg.data + s.lrw_offset;
                    if (s.kind == SynthKind::EL1809) {
                        put_u16_le(p, s.di_bits);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (s.kind == SynthKind::EL2809) {
                        s.do_bits = get_u16_le(p);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 2);
                    } else if (s.kind == SynthKind::EL3162) {
                        put_u16_le(&p[0], 0x0000u);
                        put_u16_le(&p[2], static_cast<uint16_t>(s.ai_ch[0]));
                        put_u16_le(&p[4], 0x0000u);
                        put_u16_le(&p[6], static_cast<uint16_t>(s.ai_ch[1]));
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (s.kind == SynthKind::EL5042) {
                        for (int ch = 0; ch < 2; ++ch) {
                            if (!s.enc_freeze_cnt) s.enc_cycle_cnt[ch] = static_cast<uint8_t>((s.enc_cycle_cnt[ch] + 1u) & 0x3u);
                            uint16_t st = 0;
                            if (s.enc_err[ch])         st |= (1u << 1); // bit 1 Error
                            if (s.enc_ready[ch])       st |= (1u << 2); // bit 2 Ready
                            if (s.enc_txpdo_stale[ch]) st |= (1u << 13); // bit 13 TxPDO State
                            st |= static_cast<uint16_t>(static_cast<uint16_t>(s.enc_cycle_cnt[ch]) << 14);
                            put_u16_le(&p[ch * 10], st);
                            put_u64_le(&p[ch * 10 + 2], s.enc_pos[ch]);
                        }
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (s.kind == SynthKind::ClearPathServo) {
                        // ClearPath CSP 0x1601/0x1A01 layout.
                        s.cw = get_u16_le(&p[0]);
                        s.target_pos = static_cast<int32_t>(get_u32_le(&p[2]));
                        s.servo_do = get_u32_le(&p[6]);
                        tick_servo(s);
                        put_u16_le(&p[0], s.sw);
                        put_u32_le(&p[2], static_cast<uint32_t>(s.actual_pos));
                        put_u32_le(&p[6], static_cast<uint32_t>(s.following_error));
                        put_u32_le(&p[10], s.servo_di);
                        put_u16_le(&p[14], s.error_code);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 3);
                    }
                    break;
                }
                case Cmd::FRMW: {
                    if (offset_of(dg.address) != REG_DC_SYS_TIME || dg.data_len < 4) break;
                    if (station_of(dg.address) == s.station) {
                        // Reference clock slave: write local DC System Time and bump WKC.
                        if (dg.data_len >= 8) put_u64_le(dg.data, s.dc_local_time_ns);
                        else                  put_u32_le(dg.data, static_cast<uint32_t>(s.dc_local_time_ns));
                        s.dc_latched_ref_ns = s.dc_local_time_ns;
                        s.dc_sys_diff_ns    = 0;
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    } else if (s.dc_assign != 0) {
                        // Downstream DC-capable slave: latch reference time & compute 0x092C diff.
                        const uint64_t ref_ns = (dg.data_len >= 8)
                            ? get_u64_le(dg.data)
                            : static_cast<uint64_t>(get_u32_le(dg.data));
                        const int64_t diff = (dg.data_len >= 8)
                            ? (static_cast<int64_t>(s.dc_local_time_ns) - static_cast<int64_t>(ref_ns))
                            : static_cast<int64_t>(static_cast<int32_t>(
                                  static_cast<uint32_t>(s.dc_local_time_ns) - static_cast<uint32_t>(ref_ns)));
                        s.dc_latched_ref_ns = ref_ns;
                        s.dc_sys_diff_ns    = static_cast<int32_t>(diff);
                        MutableFrameParser::inc_wkc(dg.wkc_ptr, 1);
                    }
                    break;
                }
                default: break;
                }
            }
            if (!dg.more) break;
        }
    }
};

SyntheticBus g_synth_bus;

bool synth_sdo_upload(SyntheticBus& bus, uint16_t station, uint16_t sm1,
                      uint16_t idx, uint8_t sub,
                      uint8_t out[4], uint8_t& out_bytes, uint32_t& abort_out) noexcept {
    static const uint8_t kDst[6] = {0xff,0xff,0xff,0xff,0xff,0xff};
    static const uint8_t kSrc[6] = {0x02,0,0,0,0,1};
    uint8_t frame[128]{};
    uint8_t cnt = 1;
    const size_t n1 = build_sdo_upload_request(frame, sizeof(frame), kDst, kSrc, station, idx, sub, cnt);
    if (!n1) return false;
    bus.transact(frame, n1);

    FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
    uint8_t pad[16]{};
    const uint32_t addr = (static_cast<uint32_t>(station) << 16) | sm1;
    if (!fb.add_datagram(Cmd::FPRD, 1, addr, pad, 16)) return false;
    const size_t n2 = fb.finalize();
    bus.transact(frame, n2);

    FrameParser fp(frame, n2);
    FrameParser::Datagram dg{};
    if (!fp.next(dg) || dg.wkc == 0 || dg.data_len < 16) return false;
    abort_out = 0;
    return parse_sdo_upload_response(dg.data, dg.data_len, idx, sub, out, &out_bytes, &abort_out);
}

bool synth_sdo_download_confirm(SyntheticBus& bus, uint16_t station, uint16_t sm1,
                                uint16_t idx, uint8_t sub,
                                const uint8_t* data, uint8_t bytes) noexcept {
    static const uint8_t kDst[6] = {0xff,0xff,0xff,0xff,0xff,0xff};
    static const uint8_t kSrc[6] = {0x02,0,0,0,0,1};
    uint8_t frame[128]{};
    uint8_t cnt = 2;
    const size_t n1 = build_sdo_download(frame, sizeof(frame), kDst, kSrc, station, idx, sub, data, bytes, cnt);
    if (!n1) return false;
    bus.transact(frame, n1);

    FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
    uint8_t pad[16]{};
    const uint32_t addr = (static_cast<uint32_t>(station) << 16) | sm1;
    if (!fb.add_datagram(Cmd::FPRD, 2, addr, pad, 16)) return false;
    const size_t n2 = fb.finalize();
    bus.transact(frame, n2);

    FrameParser fp(frame, n2);
    FrameParser::Datagram dg{};
    if (!fp.next(dg) || dg.wkc == 0 || dg.data_len < 12) return false;
    return (dg.data[8] & 0xE0u) == 0x60u &&
           get_u16_le(&dg.data[9]) == idx &&
           dg.data[11] == sub;
}

size_t synth_sdo_segmented(SyntheticBus& bus, uint16_t station, uint16_t sm1,
                           uint16_t idx, uint8_t sub, uint8_t* out, size_t cap) noexcept {
    static const uint8_t kDst[6] = {0xff,0xff,0xff,0xff,0xff,0xff};
    static const uint8_t kSrc[6] = {0x02,0,0,0,0,1};
    uint8_t frame[128]{};
    uint8_t cnt = 3;
    const size_t n1 = build_sdo_upload_request(frame, sizeof(frame), kDst, kSrc, station, idx, sub, cnt);
    bus.transact(frame, n1);

    auto poll_mb = [&](uint8_t resp[16]) -> bool {
        FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
        uint8_t pad[16]{};
        const uint32_t addr = (static_cast<uint32_t>(station) << 16) | sm1;
        if (!fb.add_datagram(Cmd::FPRD, 3, addr, pad, 16)) return false;
        const size_t n = fb.finalize();
        bus.transact(frame, n);
        FrameParser fp(frame, n);
        FrameParser::Datagram dg{};
        if (!fp.next(dg) || dg.wkc == 0 || dg.data_len < 16) return false;
        std::memcpy(resp, dg.data, 16);
        return true;
    };

    uint8_t resp[16]{};
    if (!poll_mb(resp)) return 0;
    uint8_t kind = 3, bytes = 0, tmp[4]{};
    uint32_t total = 0, abort = 0;
    if (!classify_sdo_upload_response(resp, 16, idx, sub, &kind, tmp, &bytes, &total, &abort) || kind != 1) {
        return 0;
    }
    size_t got = 0;
    bool toggle = false;
    for (int iter = 0; iter < 16 && got < total && got < cap; ++iter) {
        const size_t ns = build_sdo_upload_segment_request(frame, sizeof(frame), kDst, kSrc, station, toggle, cnt);
        bus.transact(frame, ns);
        if (!poll_mb(resp)) return 0;
        uint8_t seg[7]{};
        uint8_t seglen = 0;
        bool complete = false;
        if (!parse_sdo_upload_segment_response(resp, 16, seg, &seglen, &complete, &abort)) return 0;
        const size_t take = (got + seglen <= cap) ? seglen : (cap - got);
        std::memcpy(out + got, seg, take);
        got += take;
        toggle = !toggle;
        if (complete) break;
    }
    return got;
}

} // namespace

// A Master wired straight to one FakeSlave: no NIC, no threads and no deadline,
// so a whole homing run is the same however slow the emulator is.
struct LoopNet final : kernel::hal::net::NetworkDriverOps {
    static constexpr size_t FRAMES = 16;
    static constexpr size_t BYTES  = 1514;
    FakeSlave& drive;
    uint8_t    data[FRAMES][BYTES]{};
    size_t     len[FRAMES]{};
    size_t     count = 0;
    bool       unplugged = false;

    explicit LoopNet(FakeSlave& d) noexcept : drive(d) {}
    bool init_interface(int) override { return true; }
    void register_packet_receiver(kernel::hal::net::PacketReceivedCallback, void*) override {}
    bool send_packet(int, const uint8_t* buf, size_t n) override {
        if (count >= FRAMES || n > BYTES) return false;
        if (unplugged) return true;
        std::memcpy(data[count], buf, n);
        if (drive.process_frame_in_place(data[count], n)) len[count++] = n;
        return true;
    }
    size_t poll_rx(kernel::hal::net::PacketReceivedCallback cb, void* ctx, size_t) override {
        const size_t n = count;
        for (size_t i = 0; i < n; ++i) cb(0, data[i], len[i], ctx);
        count = 0;
        return n;
    }
};

struct HomingRig {
    static constexpr uint16_t STATION = FakeSlave::STATION_ADDR;
    static constexpr int32_t  OFFSET  = 123;
    FakeSlave drive{2};
    LoopNet   net{drive};
    Master    master{9, DEFAULT_CYCLE_US};

    cia402::Drive& state() noexcept { return master.slave(0).drive; }

    template <typename Done> bool run(Done done, uint32_t limit_ms = 3000) noexcept {
        auto* t = kernel::g_platform->get_timer_ops();
        const uint64_t end = t->get_system_time_us() + limit_ms * 1000ULL;
        do {
            master.test_cycle(net);
            if (done()) return true;
        } while (t->get_system_time_us() < end);
        return false;
    }
    void cycles(int n) noexcept { while (n-- > 0) master.test_cycle(net); }

    // Bus up with the ClearPath CSP mapping (0x1601), which carries neither the
    // mode nor its display, and the axis standing at `pos`.
    bool bring_up(int32_t pos) noexcept {
        // The rigs outlive one run of the tests, which may have left a trip.
        master.clear_deadline_fault();
        master.rearm_drives();
        if (!bus_up()) return false;
        state().request_reset();
        state().request_power(true);
        if (!on()) return false;
        state().target_position = pos;
        const bool there = run([&] { return state().actual_position == pos; });
        cycles(2);
        drive.clear_peak_csp_step();
        return there;
    }
    bool on() noexcept { return run([&] { return state().live(); }); }
    bool is_on() const noexcept { return drive.cia_state() == cia402::State::OperationEnabled; }
    bool bus_up() noexcept {
        master.allow_safeop(true);
        const bool up = run([&] { return master.state() == State::Op; });
        if (!up) return false;
        PdoLayout lay{};
        if (!compute_pdo_layout({0x0C96, 1}, cia402::Mode::CyclicSyncPosition, lay)) return false;
        master.slave(0).pdo_layout = lay;
        const uint8_t rx[2] = {0x01, 0x16}, tx[2] = {0x01, 0x1A}, csp = 8;
        if (!master.send_sdo_download(STATION, 0x1C12, 1, rx, 2) ||
            !master.send_sdo_download(STATION, 0x1C13, 1, tx, 2) ||
            !master.send_sdo_download(STATION, 0x6060, 0, &csp, 1)) return false;
        cycles(5);
        return true;
    }
    bool start(int8_t method) noexcept {
        drive.clear_peak_csp_step();
        return master.homing_start(STATION, method, 50'000, 5'000, 100'000, OFFSET, 0, 3000);
    }
    bool released() noexcept { return run([&] { return !master.homing_busy(); }); }
    // Back in position mode, standing still, and never told to jump.
    bool handed_back() noexcept {
        cycles(20);
        return !state().in_homing() && drive.cia_mode_op() == 8 && !drive.homing_running() &&
               (drive.cia_controlword() & cia402::CW_OP_MODE_SPECIFIC4) == 0 &&
               state().target_position == drive.cia_actual_pos() &&
               drive.peak_csp_step() <= 5;
    }
};

const char* homing_selftest() noexcept {
    using Result = Master::HomingState;
    static HomingRig rig;
    auto& m = rig.master;
    auto& d = rig.drive;
    if (!rig.bring_up(5000)) return "bus did not come up";

    // Twice: the second run starts with the first one's result bits still set.
    for (int i = 0; i < 2; ++i) {
        const uint32_t before = d.homing_starts();
        if (!rig.start(33)) return m.homing_message();
        if (!rig.run([&] { return d.homing_running(); })) return "drive never started";
        rig.cycles(40);
        if (!d.homing_running()) return "search did not last";
        if (!rig.released()) return "drive not given back";
        if (m.homing_poll() != Result::Attained) return m.homing_message();
        if (d.homing_starts() != before + 1) return "started more than once";
        if (!rig.handed_back() || d.cia_actual_pos() != HomingRig::OFFSET) return "bad hand-over";
    }
    if (!rig.start(37) || !rig.released() || m.homing_poll() != Result::Attained)
        return "set-here failed";
    if (!rig.handed_back()) return "bad hand-over after set-here";

    // A method the drive does not have must not run the previous one.
    const uint32_t starts = d.homing_starts();
    if (!rig.start(1) || !rig.released()) return "refused method hung";
    if (m.homing_poll() != Result::Failed || d.homing_starts() != starts)
        return "homed with a refused method";
    if (!rig.handed_back()) return "bad hand-over after a refusal";
    return nullptr;
}

const char* homing_stop_selftest() noexcept {
    using Result = Master::HomingState;
    static HomingRig rig;
    auto& m = rig.master;
    auto& d = rig.drive;
    if (!rig.bring_up(-700)) return "bus did not come up";
    auto searching = [&] {
        return rig.start(33) && rig.run([&] { return d.homing_running(); });
    };

    if (!searching()) return "did not start";
    if (m.homing_start(HomingRig::STATION, 33, 1, 1, 1, 0, 0, 1000)) return "started twice";
    m.homing_cancel();
    rig.cycles(1);
    if (d.homing_running()) return "cancel left the drive searching";
    if (!rig.released() || m.homing_poll() != Result::Cancelled) return "cancel not reported";
    if (!rig.handed_back()) return "bad hand-over after cancel";

    if (!searching()) return "did not start again";
    m.trip_fault("homing self-test");
    rig.cycles(1);
    if (d.homing_running() || d.cia_state() == cia402::State::OperationEnabled)
        return "trip left the drive searching";
    if (!rig.released() || m.homing_poll() != Result::Failed) return "trip not reported";
    if (rig.start(33)) return "started on a tripped bus";
    m.clear_deadline_fault();
    if (rig.start(33)) return "started before the drive was re-armed";
    rig.cycles(20);
    if (d.cia_state() == cia402::State::OperationEnabled) return "drive enabled without RESET";
    m.rearm_drives();                    // as RESET does
    if (!rig.on()) return "drive did not come back";
    if (!rig.handed_back()) return "bad hand-over after a trip";

    if (!searching()) return "did not start after a trip";
    d.cia_inject_fault(3);
    if (!rig.released() || m.homing_poll() != Result::Failed) return "drive fault not reported";
    if (d.homing_running()) return "drive searching after its fault";
    return nullptr;
}

// When a drive may be on, seen from the bus.
const char* drive_power_selftest() noexcept {
    using cia402::State;
    {   // No axis asks for this drive: it stays off, wherever it stands.
        static HomingRig rig;
        if (!rig.bring_up(5000)) return "bus did not come up";
        rig.state() = cia402::Drive{};   // as after a restart of the controller
        rig.state().mode_op = cia402::Mode::CyclicSyncPosition;
        rig.cycles(60);
        if (rig.is_on()) return "drive on without an axis";
        if (rig.drive.peak_csp_step() > 5) return "drive without an axis was moved";
    }
    {   // A fault stays until somebody resets it, and so does a drop-out.
        static HomingRig rig;
        if (!rig.bring_up(100)) return "bus did not come up";
        rig.drive.cia_inject_fault(3);
        rig.cycles(200);
        if (rig.drive.cia_state() != State::Fault) return "fault reset itself";
        rig.state().request_reset();
        if (!rig.on()) return "reset did not clear the fault";
        rig.cycles(20);
        rig.drive.cia_drop_power();
        rig.cycles(200);
        if (rig.is_on() || !rig.state().is_tripped()) return "drive came back by itself";
        rig.state().request_reset();
        if (!rig.on()) return "reset did not clear the drop-out";
        if (rig.drive.peak_csp_step() > 5) return "jump after a reset";
    }
    {   // Tripped before the drives are found.
        static HomingRig rig;
        rig.master.trip_fault("drive power self-test");
        if (!rig.bus_up()) return "tripped bus did not come up";
        rig.state().request_reset();
        rig.state().request_power(true);
        rig.cycles(60);
        if (rig.is_on()) return "drive found after a trip was switched on";
        rig.master.clear_deadline_fault();
        rig.cycles(60);
        if (rig.is_on()) return "drive on without RESET";
        rig.master.rearm_drives();
        if (!rig.on()) return "RESET did not switch the drive on";
    }
    {   // RESET out of a quick stop the drive stays in.
        static HomingRig rig;
        if (!rig.bring_up(700)) return "bus did not come up";
        // Drive the production watchdog with synthetic timestamps, without
        // relying on host scheduling to make two real deadlines expire.
        auto& m = rig.master;
        const auto trips = m.stats().overrun_trips.load();
        const auto streaks = m.stats().overrun_streaks.load();
        const auto late = m.stats().late_release.load();
        const auto long_work = m.stats().long_cycle.load();
        constexpr auto active = Master::BOOT_GRACE_CYCLES;
        m.test_timing(0, 250001, active - 1);
        m.test_timing(0, 250001, active);
        if (m.is_deadline_faulted()) return "boot miss counted toward trip";
        m.test_timing(0, 250000, active + 1);
        m.test_timing(260000, 270000, active + 2);
        if (m.is_deadline_faulted()) return "isolated deadline miss tripped";
        m.test_timing(50000, 260000, active + 3);
        if (!m.is_deadline_faulted() || !m.drives_parked() ||
            m.stats().overrun_trips.load() - trips != 1 ||
            m.stats().late_release.load() - late != 1 ||
            m.stats().long_cycle.load() - long_work != 2) return "missed deadline pair did not park";
        m.test_timing(0, 250001, active + 4);
        m.test_timing(0, 250000, active + 5);
        m.test_timing(0, 250001, active + 6);
        m.test_timing(0, 250001, active + 7);
        if (m.stats().overrun_streaks.load() - streaks != 2 ||
            m.stats().overrun_trips.load() - trips != 1 || !m.drives_parked())
            return "latched overrun diagnostics";
        rig.cycles(5);
        if (rig.drive.cia_state() != State::QuickStopActive) return "trip did not quick-stop";
        rig.master.clear_deadline_fault();
        rig.master.rearm_drives();
        if (!rig.on()) return "stuck in quick stop after RESET";
        rig.cycles(20);
        if (rig.drive.peak_csp_step() > 5) return "jump after a quick stop";
    }
    {   // Cable pulled and put back.
        static HomingRig rig;
        if (!rig.bring_up(100)) return "bus did not come up";
        rig.net.unplugged = true;
        rig.cycles(static_cast<int>(Master::LRW_SILENCE_THRESHOLD) + 2);
        if (!rig.master.is_deadline_faulted()) return "pulled cable not noticed";
        if (rig.state().live()) return "silent drive still counts as on";
        rig.state().target_position = 9000;
        rig.net.unplugged = false;
        rig.cycles(60);
        if (rig.is_on()) return "drive on after reconnection";
        rig.master.clear_deadline_fault();
        rig.master.rearm_drives();
        if (!rig.on()) return "RESET after reconnection failed";
        rig.cycles(20);
        if (rig.drive.peak_csp_step() > 5) return "jump after reconnection";
    }
    return nullptr;
}

// The same with a motion kernel on top: X on one bus, Y on the other.
const char* axis_power_selftest() noexcept {
    using cia402::State;
    static HomingRig x, y;
    static motion::Kernel k;
    constexpr int32_t FAR = 10'000'000;
    auto cycle = [&] {
        k.test_cycle(x.master, y.master);
        x.master.test_cycle(x.net);
        y.master.test_cycle(y.net);
    };
    auto cycles = [&](int n) { while (n-- > 0) cycle(); };
    auto until = [&](auto done) {
        auto* t = kernel::g_platform->get_timer_ops();
        const uint64_t end = t->get_system_time_us() + 3'000'000;
        do { cycle(); if (done()) return true; } while (t->get_system_time_us() < end);
        return false;
    };
    auto both_on  = [&] { return x.state().live() && y.state().live(); };
    auto moving_x = [&] {
        const int32_t from = x.drive.cia_actual_pos();
        return k.move_to(0, FAR) &&
               until([&] { return x.drive.cia_actual_pos() > from + 500; });
    };
    // X has come to rest under power and holds its place against a load.
    auto x_holds = [&] {
        if (!until([&] { return !k.stop_active(); })) return false;
        cycles(5);
        const int32_t at = x.state().target_position;
        x.drive.cia_set_sag(3);
        cycles(100);
        const bool held = x.is_on() && x.state().target_position == at;
        x.drive.cia_set_sag(0);
        cycles(5);
        return held && x.drive.peak_csp_step() < 2000;
    };

    // The rigs outlive one run of the tests: start with the drives off.
    k.axis(0).hook_drive(nullptr, 0);
    k.axis(1).hook_drive(nullptr, 0);
    x.master.clear_deadline_fault();
    y.master.clear_deadline_fault();
    cycles(2);
    if (!k.reset_motion() || !until([&] { return !k.stop_active(); })) return "no clean start";
    if (!x.bus_up() || !y.bus_up()) return "bus did not come up";
    x.state().request_reset();
    y.state().request_reset();
    x.drive.clear_peak_csp_step();
    const int32_t home = x.drive.cia_actual_pos();
    k.axis(0).hook_drive(&x.state(), HomingRig::STATION, 500'000, 5'000'000);
    k.axis(1).hook_drive(&y.state(), HomingRig::STATION, 500'000, 5'000'000);
    cycles(100);
    if (x.is_on() || y.is_on()) return "drives on without RESET";
    if (k.move_to(0, 1000)) return "accepted a move with the drive off";

    if (!k.reset_motion() || !until(both_on)) return "RESET did not switch the drives on";
    if (!until([&] { return !k.stop_active(); })) return "RESET did not finish";
    if (x.drive.cia_actual_pos() != home) return "axis moved when it was switched on";

    // Limit switch, driving into it. The I/O sync rewrites the signal, so it
    // is set until it is seen.
    if (!moving_x()) return "axis did not move";
    if (!until([&] {
            (void)machine::g_registry.set_bool("limit_x_pos", true);
            return k.axis(0).fault_latched;
        })) return "limit switch not seen";
    (void)machine::g_registry.set_bool("limit_x_pos", false);
    if (!x_holds()) return "axis not held at the limit switch";
    if (k.move_to(0, 0)) return "accepted a move while faulted";
    cycles(20);
    if (!k.reset_motion() || !until([&] { return !k.stop_active(); })) return "no reset after the limit";

    // The other bus trips: Y quick-stops, X ramps down and holds.
    if (!moving_x()) return "axis did not move again";
    y.master.trip_fault("axis power self-test");
    if (!until([&] { return k.axis(0).fault_latched; })) return "X missed the other bus's trip";
    if (!x_holds()) return "axis not held after the other bus tripped";
    if (y.is_on()) return "tripped bus left its drive on";
    if (!k.reset_motion() || !until(both_on)) return "drives not back after RESET";
    if (!until([&] { return !k.stop_active(); })) return "second RESET did not finish";

    // Switching an axis off: at rest first, and RESET leaves it off.
    if (!moving_x()) return "axis did not move a third time";
    const int32_t start = x.drive.cia_actual_pos();
    (void)k.disable_axis(0);
    cycles(3);
    if (!x.is_on()) return "power cut while moving";
    if (!until([&] { return !x.is_on(); })) return "motion_disable left the drive on";
    if (x.drive.cia_actual_pos() <= start + 10) return "stopped dead on disable";
    if (!until([&] { return k.axis(0).brake_phase == motion::BrakePhase::Engaged; }))
        return "brake not closed";
    if (!k.reset_motion()) return "RESET refused";
    cycles(200);
    if (x.is_on()) return "RESET switched on an axis that was disabled";
    (void)k.enable_axis(0);
    if (!until(both_on)) return "motion_enable left the drive off";
    if (!until([&] { return !k.stop_active(); })) return "third RESET did not finish";

    // The drive goes off by itself in a move: nothing resumes.
    if (!moving_x()) return "axis did not move a fourth time";
    x.drive.cia_drop_power();
    cycles(200);
    if (x.is_on() || !k.axis(0).fault_latched) return "drop-out not latched";
    if (!k.reset_motion() || !until(both_on)) return "no recovery from the drop-out";
    const int32_t rest = x.drive.cia_actual_pos();
    cycles(200);
    if (x.drive.cia_actual_pos() != rest) return "old move resumed after RESET";
    return x.drive.peak_csp_step() < 2000 ? nullptr : "target jumped";
}

// One axis with a motor at each side, on two buses.
const char* gantry_selftest() noexcept {
    static HomingRig a, b;
    static motion::Kernel k;
    constexpr int32_t FAR = 10'000'000;
    auto cycle = [&] {
        k.test_cycle(a.master, b.master);
        a.master.test_cycle(a.net);
        b.master.test_cycle(b.net);
    };
    auto cycles = [&](int n) { while (n-- > 0) cycle(); };
    auto until = [&](auto done) {
        auto* t = kernel::g_platform->get_timer_ops();
        const uint64_t end = t->get_system_time_us() + 3'000'000;
        do { cycle(); if (done()) return true; } while (t->get_system_time_us() < end);
        return false;
    };
    auto apart = [&] {
        const int32_t d = b.drive.cia_actual_pos() - a.drive.cia_actual_pos();
        return d < 0 ? -d : d;
    };
    auto reset = [&] {
        return k.reset_motion() && until([&] { return a.is_on() && b.is_on() && !k.stop_active(); });
    };
    auto moving = [&] {
        const int32_t from = b.drive.cia_actual_pos();
        return k.move_to(0, FAR) && until([&] { return b.drive.cia_actual_pos() > from + 1000; });
    };

    (void)k.disengage_gantry(1);
    k.axis(0).hook_drive(nullptr, 0);
    k.axis(1).hook_drive(nullptr, 0);
    b.drive.cia_set_sag(0);
    if (!a.bring_up(100) || !b.bring_up(100)) return "bus did not come up";
    k.axis(0).hook_drive(&a.state(), HomingRig::STATION, 500'000, 5'000'000);
    k.axis(1).hook_drive(&b.state(), HomingRig::STATION, 500'000, 5'000'000);
    if (k.engage_gantry_absolute(0, 1, 50) < 0) return "pair refused";
    cycles(20);
    if (!reset()) return "RESET did not switch both sides on";
    if (k.move_to(1, FAR)) return "second side took a move of its own";

    if (!moving()) return "the pair did not move";
    if (apart() > 2) return "sides out of step in a move";

    // One drive goes off: the other must not go on alone.
    b.drive.cia_drop_power();
    if (!until([&] { return !a.is_on() && !b.is_on(); })) return "one side kept its power";
    cycles(20);
    if (!k.estop_latched()) return "drop-out did not trip";
    int32_t at_a = a.drive.cia_actual_pos(), at_b = b.drive.cia_actual_pos();
    if (!reset()) return "no reset after the drop-out";
    if (a.drive.cia_actual_pos() != at_a || b.drive.cia_actual_pos() != at_b)
        return "RESET moved a side";

    // One side slips by more than the limit.
    if (!moving()) return "the pair did not move again";
    b.drive.cia_set_sag(80);
    if (!until([&] { return k.estop_latched(); })) return "slip not seen";
    if (!until([&] { return !a.is_on() && !b.is_on(); })) return "slip left a side on";
    b.drive.cia_set_sag(0);
    cycles(20);
    at_a = a.drive.cia_actual_pos();
    at_b = b.drive.cia_actual_pos();
    if (!reset()) return "no reset after the slip";
    cycles(100);
    if (a.drive.cia_actual_pos() != at_a || b.drive.cia_actual_pos() != at_b)
        return "RESET moved a side that is out of square";
    if (k.move_to(0, FAR)) return "took a move out of square";
    if (!k.square_gantry(1)) return "squaring refused";
    if (!until([&] { return apart() == 0; })) return "squaring did not finish";
    if (a.drive.cia_actual_pos() != at_a) return "squaring moved the first side";
    cycles(5);
    if (!reset() || !moving()) return "no move after squaring";
    k.stop_axis(0);
    if (!until([&] { return !k.stop_active(); })) return "did not stop";
    return apart() <= 2 ? nullptr : "out of step at the end";
}

int run_synthetic_selftest(kernel::hal::UARTDriverOps* uart) noexcept {
    static const uint8_t kDst[6] = {0xff,0xff,0xff,0xff,0xff,0xff};
    static const uint8_t kSrc[6] = {0x02,0,0,0,0,1};
    uint32_t fails = 0;
    uint32_t checks = 0;

    auto report = [&](const char* name, bool ok) noexcept {
        ++checks;
        if (!ok) ++fails;
        if (uart) {
            char b[96];
            kernel::util::k_snprintf(b, sizeof(b), "  ec_synth/%-20s: %s\n",
                                     name, ok ? "PASSED" : "FAILED");
            uart->puts(b);
        }
    };

    // Reuse dirty scratch so stale WKC, reserved read data and padding
    // cannot hide behind a zero-initialised test buffer.
    {
        static uint8_t frame[MAX_FRAME_LEN];
        std::memset(frame, 0xa5, sizeof(frame));
        FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
        uint8_t* const p = frame + FIRST_DATA_OFFSET;
        p[0] = 42;
        bool ok = fb.add_datagram(Cmd::LRW, 1, 0, p, 1) == FIRST_DATA_OFFSET;
        const size_t dc = fb.add_frmw(2, 0x1001, REG_DC_SYS_TIME, 8);
        ok = ok && dc == FIRST_DATA_OFFSET + 1 + DGRAM_TRAIL_LEN + DGRAM_HDR_LEN &&
             fb.finalize() == MIN_ETH_FRAME_LEN && p[0] == 42 &&
             get_u16_le(p + 1) == 0 && frame[MIN_ETH_FRAME_LEN] == 0xa5;
        for (size_t i = dc; i < MIN_ETH_FRAME_LEN; ++i) ok &= frame[i] == 0;

        FrameBuilder full(frame, sizeof(frame), kDst, kSrc);
        ok = ok && full.add_datagram(Cmd::LRW, 3, 0, nullptr, CYCLIC_PDO_LIMIT) &&
             full.add_frmw(4, 0x1001, REG_DC_SYS_TIME, 8) &&
             full.finalize() == MAX_FRAME_LEN;
        for (size_t i = 0; i < CYCLIC_PDO_LIMIT; ++i) ok &= p[i] == 0;
        FrameBuilder small(frame, MIN_ETH_FRAME_LEN - 1, kDst, kSrc);
        ok = ok && small.add_datagram(Cmd::BRD, 5, 0, nullptr, 2) && !small.finalize();
        report("cyclic_frame_reuse", ok);
    }

    // 1. Cycle timing & 0x60C2 coupling (250 us, 500 us / 0.5 ms, 1000 us, 2000 us + invalid).
    {
        ItpEncoding e250{}, e500{}, e1000{}, e2000{};
        const bool ok_enc =
            encode_interpolation_period(250, e250)   && e250.value == 25 && e250.index == -5 &&
            decode_interpolation_period_us(e250.value, e250.index) == 250 &&
            encode_interpolation_period(500, e500)   && e500.value == 50 && e500.index == -5 &&
            decode_interpolation_period_us(e500.value, e500.index) == 500 &&
            encode_interpolation_period(1000, e1000) && e1000.value == 1 && e1000.index == -3 &&
            decode_interpolation_period_us(e1000.value, e1000.index) == 1000 &&
            encode_interpolation_period(2000, e2000) && e2000.value == 2 && e2000.index == -3 &&
            decode_interpolation_period_us(e2000.value, e2000.index) == 2000;
        const bool ok_gate =
            is_valid_cycle_us(250) && is_valid_cycle_us(500) && is_valid_cycle_us(1000) &&
            !is_valid_cycle_us(0) && !is_valid_cycle_us(200) && !is_valid_cycle_us(333);
        report("cycle_0x60C2_250_500", ok_enc && ok_gate);
    }

    // Motion units to encoder counts: a 5 mm pitch screw on a 51200-count drive
    // (10240 counts per mm), its position rolling over at 32 bits, and 1:1.
    {
        cia402::Drive d{};
        bool ok = d.to_wire(-12345) == static_cast<uint32_t>(-12345) &&
                  d.position_from_wire(static_cast<uint32_t>(-12345)) == -12345;
        d.set_scale(51200, 500);
        ok = ok && d.to_wire(100) == 10240u && d.to_wire(-500) == static_cast<uint32_t>(-51200) &&
             d.from_wire(2'560'000) == 25'000;
        for (int32_t u = -40000; ok && u <= 40000; u += 7) {
            ok = d.position_from_wire(d.to_wire(u)) == u;
        }
        // One way for several times 2^32 counts, as a spindle does.
        d.set_scale(51200, 60);
        int32_t u = 0;
        for (; ok && u <= 20'000'000; u += 9'999) ok = d.position_from_wire(d.to_wire(u)) == u;
        report("drive_count_scale", ok);
    }

    // A turn that is no whole number of units: 28 pockets of three turns on a round of
    // 3,600,000 units, so 300000 units per 7 turns. A round is 84 turns of the motor to the
    // count, both ways, however often. With 42857 per turn it is not.
    {
        constexpr int32_t ROUND = 3'600'000;
        constexpr int64_t COUNTS = 84 * 51'200;
        cia402::Drive d{}, rounded{};
        bool ok = d.set_scale(51200, 300'000, 7) && rounded.set_scale(51200, 42'857);
        for (int32_t n = -100; ok && n <= 100; n += 5) {
            ok = d.to_wire(n * ROUND) == static_cast<uint32_t>(n * COUNTS) && d.from_wire(n * COUNTS) == n * ROUND;
        }
        ok = ok && rounded.to_wire(100 * ROUND) != static_cast<uint32_t>(100 * COUNTS);
        // Every pocket, as the table rounds it, lies within a count of its place, and is read back.
        for (int32_t p = 0; ok && p < 28; ++p) {
            const int32_t u = (p * ROUND + 14) / 28;
            const int32_t off = static_cast<int32_t>(d.to_wire(u)) - p * 3 * 51'200;
            const int32_t back = d.position_from_wire(d.to_wire(u)) - u;
            ok = off >= -1 && off <= 1 && back >= -1 && back <= 1;
        }
        // Counts that do not fit are refused, and the scale stays as it was.
        ok = ok && !d.set_scale(1u << 26, 300'000, 64) && !d.set_scale(51200, 300'000, 0) && d.to_wire(ROUND) == static_cast<uint32_t>(COUNTS);
        report("drive_scale_turns", ok);

        // And its line in the topology.
        static machine::topology::Service lines;
        const auto load = [](const char* text) {
            size_t n = 0;
            while (text[n]) ++n;
            return lines.load_tsv(text, n);
        };
#define SERVO_LINE "binding\trole=servo\tmaster=0\tslave=7\taxis=6\t"
        ok = load(SERVO_LINE "units_per_rev=300000\tper_turns=7\n") && lines.binding(0)->units_per_rev == 300'000 && lines.binding(0)->per_turns == 7 &&
             load(SERVO_LINE "units_per_rev=40000\n") && lines.binding(0)->per_turns == 1 &&
             !load(SERVO_LINE "units_per_rev=300000\tper_turns=0\n") && !load(SERVO_LINE "units_per_rev=300000\tper_turns=x\n") &&
             !load(SERVO_LINE "per_turns=7\n") &&
             !load(SERVO_LINE "units_per_rev=3600000\tper_turns=7\tturn_rpm=100\tturn_accel=100\n");
#undef SERVO_LINE
        report("topology_per_turns", ok);
    }

    g_synth_bus.init_default_cnc();

    // 2. 8-slave heterogeneous discovery + ESM walk + AL_ERR_IND detection.
    {
        uint8_t frame[128]{};
        FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
        uint8_t pad[2]{0, 0};
        (void)fb.add_datagram(Cmd::BRD, 1, REG_DL_STATUS, pad, 2);
        size_t n = fb.finalize();
        g_synth_bus.transact(frame, n);
        FrameParser fp(frame, n);
        FrameParser::Datagram dg{};
        const bool disc_ok = fp.next(dg) && dg.wkc == SyntheticBus::NUM_SLAVES;

        auto bwr_al = [&](uint8_t st) -> bool {
            FrameBuilder f(frame, sizeof(frame), kDst, kSrc);
            uint8_t s[2]{st, 0};
            (void)f.add_datagram(Cmd::BWR, 2, REG_AL_CTRL, s, 2);
            const size_t fn = f.finalize();
            g_synth_bus.transact(frame, fn);
            FrameParser p(frame, fn);
            FrameParser::Datagram d{};
            return p.next(d) && d.wkc == SyntheticBus::NUM_SLAVES;
        };
        const bool walk_ok = bwr_al(AL_PREOP) && bwr_al(AL_SAFEOP) && bwr_al(AL_OP);

        // Inject AL_ERR_IND on slave 5 and verify bit 4 surfaces in FPRD AL_STATUS.
        g_synth_bus.slaves[5].al_err_ind = true;
        FrameBuilder fe(frame, sizeof(frame), kDst, kSrc);
        (void)fe.add_datagram(Cmd::FPRD, 3, (static_cast<uint32_t>(0x1006u) << 16) | REG_AL_STATUS, pad, 2);
        const size_t ne = fe.finalize();
        g_synth_bus.transact(frame, ne);
        FrameParser fpe(frame, ne);
        FrameParser::Datagram dge{};
        const bool err_ok = fpe.next(dge) && dge.wkc == 1 && (dge.data[0] & AL_ERRACK) != 0;
        g_synth_bus.slaves[5].al_err_ind = false;
        report("topology_esm_errind", disc_ok && walk_ok && err_ok);
    }

    // 3. CoE SDO expedited + segmented + abort + tracked download + 250/500 us 0x60C2 round-trip.
    {
        uint8_t buf[4]{}, bytes = 0;
        uint32_t abort = 0;
        // Beckhoff EL5042 on SM1=0x1080
        const bool el5042_id =
            synth_sdo_upload(g_synth_bus, 0x1005u, 0x1080u, 0x1018u, 2, buf, bytes, abort) &&
            bytes == 4 && get_u32_le(buf) == 0x13B23052u;
        // ClearPath-EC on SM1=0x1400
        const bool cp_id =
            synth_sdo_upload(g_synth_bus, 0x1006u, 0x1400u, 0x1018u, 1, buf, bytes, abort) &&
            bytes == 4 && get_u32_le(buf) == 0x00000C96u;
        // Unknown OD object -> SDO abort 0x06020000
        const bool abort_ok =
            !synth_sdo_upload(g_synth_bus, 0x1006u, 0x1400u, 0x9999u, 0, buf, bytes, abort) &&
            abort == 0x06020000u;
        // Write 0x60C2 for 500 us (0.5 ms) -> confirm (0x60) -> read back 500 us; then restore 250 us.
        ItpEncoding e500{}; (void)encode_interpolation_period(500, e500);
        const uint8_t v500 = e500.value;
        const uint8_t i500 = static_cast<uint8_t>(e500.index);
        const bool wr500 =
            synth_sdo_download_confirm(g_synth_bus, 0x1006u, 0x1400u, 0x60C2u, 1, &v500, 1) &&
            synth_sdo_download_confirm(g_synth_bus, 0x1006u, 0x1400u, 0x60C2u, 2, &i500, 1);
        uint8_t rv[4]{}, re[4]{}, rvb = 0, reb = 0;
        const bool rd500 =
            synth_sdo_upload(g_synth_bus, 0x1006u, 0x1400u, 0x60C2u, 1, rv, rvb, abort) &&
            synth_sdo_upload(g_synth_bus, 0x1006u, 0x1400u, 0x60C2u, 2, re, reb, abort) &&
            decode_interpolation_period_us(rv[0], static_cast<int8_t>(re[0])) == 500u;
        // Restore 250 us
        const uint8_t v250 = 25, i250 = static_cast<uint8_t>(static_cast<int8_t>(-5));
        (void)synth_sdo_download_confirm(g_synth_bus, 0x1006u, 0x1400u, 0x60C2u, 1, &v250, 1);
        (void)synth_sdo_download_confirm(g_synth_bus, 0x1006u, 0x1400u, 0x60C2u, 2, &i250, 1);

        // Segmented upload: 0x1008 device name + 0x10F3:06 diag entry.
        uint8_t str_buf[32]{};
        const size_t name_len = synth_sdo_segmented(g_synth_bus, 0x1006u, 0x1400u, 0x1008u, 0, str_buf, sizeof(str_buf));
        const bool seg_name_ok = (name_len == 17) && (std::memcmp(str_buf, "miniOS-fake-servo", 17) == 0);
        uint8_t diag_buf[32]{};
        const size_t diag_len = synth_sdo_segmented(g_synth_bus, 0x1006u, 0x1400u, 0x10F3u, 6, diag_buf, sizeof(diag_buf));
        const bool seg_diag_ok = (diag_len == 21) && (get_u16_le(&diag_buf[6]) == 0xAB58u);
        report("sdo_exp_seg_abort", el5042_id && cp_id && abort_ok && wr500 && rd500 && seg_name_ok && seg_diag_ok);
    }

    // 4. PDO layout computation (ClearPath CSP/CSV/Combined + EL7211 CSP fallback).
    {
        PdoLayout cp_csp{}, cp_csv{}, cp_comb{}, el7211_csp{};
        const bool ok_cp_csp = compute_pdo_layout({0x00000C96u, 0x00000001u}, cia402::Mode::CyclicSyncPosition, cp_csp) &&
                               cp_csp.rx_size_bytes == 10 && cp_csp.tx_size_bytes == 18 &&
                               cp_csp.tx_torque_actual_off == 16 &&
                               cp_csp.rx_target_position_off == 2 && cp_csp.tx_position_actual_off == 2 &&
                               cp_csp.tx_following_error_off == 6 && cp_csp.tx_error_code_off == 14;
        const bool ok_cp_csv = compute_pdo_layout({0x00000C96u, 0x00000001u}, cia402::Mode::CyclicSyncVelocity, cp_csv) &&
                               cp_csv.rx_target_velocity_off == 2 && cp_csv.tx_velocity_actual_off == 6;
        const bool ok_cp_comb = compute_pdo_layout({0x00000C96u, 0x00000001u}, cia402::Mode::NoMode, cp_comb) &&
                                cp_comb.rx_size_bytes == 17 && cp_comb.tx_size_bytes == 23;
        const bool ok_el7211 = compute_pdo_layout({0x00000002u, 0x1C2B3052u}, cia402::Mode::CyclicSyncPosition, el7211_csp) &&
                               el7211_csp.rx_target_position_off == 3 && el7211_csp.tx_position_actual_off == 3;
        report("pdo_layouts_multi", ok_cp_csp && ok_cp_csv && ok_cp_comb && ok_el7211);
    }

    // 5. Full 8-slave LRW process-data exchange + I/O + EL5042 + exact WKC + WKC mismatch detection.
    {
        const uint16_t lrw_len = g_synth_bus.total_lrw_bytes(); // 2+2+8+20+3*16 = 80B
        const uint16_t exp_wkc = g_synth_bus.expected_lrw_wkc(); // 1+2+1+1+9 = 14
        uint8_t frame[256]{};
        uint8_t payload[128]{};
        // Write DO pattern into EL2809 slot (offset 2).
        put_u16_le(&payload[g_synth_bus.slaves[2].lrw_offset], 0xBEEFu);
        FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
        (void)fb.add_datagram(Cmd::LRW, 10, 0, payload, lrw_len);
        const size_t n = fb.finalize();
        g_synth_bus.transact(frame, n);

        FrameParser fp(frame, n);
        FrameParser::Datagram dg{};
        bool ok_io = false;
        uint8_t cnt1 = 0;
        if (fp.next(dg) && dg.wkc == exp_wkc && dg.data_len == lrw_len) {
            const uint16_t di = get_u16_le(&dg.data[g_synth_bus.slaves[1].lrw_offset]);
            const int16_t ai0 = static_cast<int16_t>(get_u16_le(&dg.data[g_synth_bus.slaves[3].lrw_offset + 2]));
            const int16_t ai1 = static_cast<int16_t>(get_u16_le(&dg.data[g_synth_bus.slaves[3].lrw_offset + 6]));
            const uint16_t enc_st = get_u16_le(&dg.data[g_synth_bus.slaves[4].lrw_offset]);
            uint64_t enc_p0 = 0;
            for (int b = 0; b < 8; ++b) enc_p0 |= static_cast<uint64_t>(dg.data[g_synth_bus.slaves[4].lrw_offset + 2 + b]) << (8 * b);
            cnt1 = static_cast<uint8_t>((enc_st >> 14) & 0x3u);
            ok_io = (di == 0xA55Au) && (g_synth_bus.slaves[2].do_bits == 0xBEEFu) &&
                    (ai0 == 12345) && (ai1 == -4321) &&
                    ((enc_st & (1u << 2)) != 0) && (enc_p0 == 0x000000123456789AULL);
        }

        // Second cycle verifies EL5042 2-bit cycle counter advances; third cycle drops servo Z -> WKC drops 14 -> 11.
        FrameBuilder fb2(frame, sizeof(frame), kDst, kSrc);
        (void)fb2.add_datagram(Cmd::LRW, 11, 0, payload, lrw_len);
        const size_t n2 = fb2.finalize();
        g_synth_bus.transact(frame, n2);
        FrameParser fp2(frame, n2);
        FrameParser::Datagram dg2{};
        bool cnt_adv = false;
        if (fp2.next(dg2) && dg2.wkc == exp_wkc) {
            const uint16_t enc_st2 = get_u16_le(&dg2.data[g_synth_bus.slaves[4].lrw_offset]);
            const uint8_t cnt2 = static_cast<uint8_t>((enc_st2 >> 14) & 0x3u);
            cnt_adv = (cnt2 == static_cast<uint8_t>((cnt1 + 1u) & 0x3u));
        }

        g_synth_bus.slaves[7].dropped = true;
        FrameBuilder fb3(frame, sizeof(frame), kDst, kSrc);
        (void)fb3.add_datagram(Cmd::LRW, 12, 0, payload, lrw_len);
        const size_t n3 = fb3.finalize();
        g_synth_bus.transact(frame, n3);
        FrameParser fp3(frame, n3);
        FrameParser::Datagram dg3{};
        const bool wkc_drop_ok = fp3.next(dg3) && dg3.wkc == static_cast<uint16_t>(exp_wkc - 3u) && dg3.wkc < exp_wkc;
        g_synth_bus.slaves[7].dropped = false;

        report("lrw_wkc_io_el5042", ok_io && cnt_adv && wkc_drop_ok);
    }

    // 6. EL5042 mutual-exclusion (PLAN 7.2) + fault/stale-bit injection.
    {
        const uint16_t good_pair[2] = {0x1A00u, 0x1A01u};
        const uint16_t bad_ch1[2]   = {0x1A00u, 0x1A02u};
        const uint16_t bad_ch2[2]   = {0x1A01u, 0x1A03u};
        const bool excl_ok =
            check_el5042_txpdo_exclusions(good_pair, 2) &&
            !check_el5042_txpdo_exclusions(bad_ch1, 2) &&
            !check_el5042_txpdo_exclusions(bad_ch2, 2) &&
            validate_device_txpdo_exclusions({0x00000002u, 0x13B23052u});

        // Inject EL5042 error + frozen cycle counter and confirm bits surface in LRW.
        g_synth_bus.slaves[4].enc_err[0] = true;
        g_synth_bus.slaves[4].enc_freeze_cnt = true;
        uint8_t frame[256]{}, payload[128]{};
        const uint16_t lrw_len = g_synth_bus.total_lrw_bytes();
        FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
        (void)fb.add_datagram(Cmd::LRW, 13, 0, payload, lrw_len);
        const size_t n = fb.finalize();
        g_synth_bus.transact(frame, n);
        FrameParser fp(frame, n);
        FrameParser::Datagram dg{};
        bool fault_bits_ok = false;
        if (fp.next(dg) && dg.wkc == g_synth_bus.expected_lrw_wkc()) {
            const uint16_t st = get_u16_le(&dg.data[g_synth_bus.slaves[4].lrw_offset]);
            fault_bits_ok = (st & (1u << 1)) != 0;
        }
        g_synth_bus.slaves[4].enc_err[0] = false;
        g_synth_bus.slaves[4].enc_freeze_cnt = false;
        report("el5042_excl_fault", excl_ok && fault_bits_ok);
    }

    // 7. DC SYNC0 dynamic shift from 0x1C32:6 at 250 us & 500 us + <1 ms DC gate.
    {
        uint8_t cc_buf[4]{}, cc_bytes = 0;
        uint32_t abort = 0;
        const bool read_cc =
            synth_sdo_upload(g_synth_bus, 0x1006u, 0x1400u, 0x1C32u, 0x06u, cc_buf, cc_bytes, abort) &&
            cc_bytes == 4 && get_u32_le(cc_buf) == 15000u;
        const uint32_t shift_ns = get_u32_le(cc_buf) + 10000u; // 25000 ns
        auto arm_dc = [&](uint16_t station, uint32_t cycle_ns) -> bool {
            uint8_t frame[128]{};
            uint8_t b4[4]{}, b8[8]{}, b2[2]{};
            auto fpwr = [&](uint16_t reg, const uint8_t* d, uint16_t l) -> bool {
                FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
                (void)fb.add_datagram(Cmd::FPWR, 20, (static_cast<uint32_t>(station) << 16) | reg, d, l);
                const size_t fn = fb.finalize();
                g_synth_bus.transact(frame, fn);
                FrameParser fp(frame, fn);
                FrameParser::Datagram dg{};
                return fp.next(dg) && dg.wkc == 1;
            };
            put_u32_le(b4, cycle_ns);
            if (!fpwr(0x09A0u, b4, 4)) return false;
            const uint64_t start = ((1'000'000'000ULL / cycle_ns) + 1ULL) * cycle_ns + shift_ns;
            put_u64_le(b8, start);
            if (!fpwr(0x0990u, b8, 8)) return false;
            put_u32_le(b4, 0);
            if (!fpwr(0x09A4u, b4, 4)) return false;
            put_u16_le(b2, 0x0300u);
            return fpwr(0x0980u, b2, 2);
        };
        const bool dc250 = arm_dc(0x1006u, 250000u) &&
                           g_synth_bus.slaves[5].dc_sync0_cycle_ns == 250000u &&
                           g_synth_bus.slaves[5].dc_act_reg == 0x0300u &&
                           (g_synth_bus.slaves[5].dc_sync0_start_ns % 250000u) == shift_ns;
        const bool dc500 = arm_dc(0x1006u, 500000u) &&
                           g_synth_bus.slaves[5].dc_sync0_cycle_ns == 500000u &&
                           (g_synth_bus.slaves[5].dc_sync0_start_ns % 500000u) == shift_ns;
        report("dc_sync0_250_500", read_cc && shift_ns == 25000u && dc250 && dc500);
    }

    // 8. E-bus current budget check (PLAN 8.1: 550 mA <= 2000 mA pass, >2000 mA refuse).
    {
        const uint32_t nominal_ma = g_synth_bus.downstream_ebus_ma(); // 100+140+190+120 = 550 mA
        const bool nom_ok = (nominal_ma == 550u) && (nominal_ma <= 2000u);
        const uint16_t orig = g_synth_bus.slaves[3].ebus_ma;
        g_synth_bus.slaves[3].ebus_ma = 1900u; // pushes total to 2260 mA > 2000 mA
        const bool over_rejected = g_synth_bus.downstream_ebus_ma() > 2000u;
        g_synth_bus.slaves[3].ebus_ma = orig;
        report("ebus_budget_2000mA", nom_ok && over_rejected);
    }

    // 9. CiA-402 two-step servo-on + CSP closed-loop tracking + following-error fault + recovery.
    {
        uint8_t frame[256]{}, payload[128]{};
        const uint16_t lrw_len = g_synth_bus.total_lrw_bytes();
        const uint8_t off_x = g_synth_bus.slaves[5].lrw_offset;
        auto lrw_step = [&](uint16_t cw, int32_t tpos, uint16_t& sw_out, int32_t& apos_out,
                            int32_t& ferr_out, uint16_t& err_out) -> bool {
            std::memset(payload, 0, sizeof(payload));
            put_u16_le(&payload[off_x + 0], cw);
            put_u32_le(&payload[off_x + 2], static_cast<uint32_t>(tpos));
            FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
            (void)fb.add_datagram(Cmd::LRW, 30, 0, payload, lrw_len);
            const size_t fn = fb.finalize();
            g_synth_bus.transact(frame, fn);
            FrameParser fp(frame, fn);
            FrameParser::Datagram dg{};
            if (!fp.next(dg) || dg.wkc != g_synth_bus.expected_lrw_wkc()) return false;
            sw_out   = get_u16_le(&dg.data[off_x + 0]);
            apos_out = static_cast<int32_t>(get_u32_le(&dg.data[off_x + 2]));
            ferr_out = static_cast<int32_t>(get_u32_le(&dg.data[off_x + 6]));
            err_out  = get_u16_le(&dg.data[off_x + 14]);
            return true;
        };

        uint16_t sw = 0, err = 0;
        int32_t apos = 0, ferr = 0;
        // Walk SwitchOnDisabled -> ReadyToSwitchOn -> SwitchedOn -> OperationEnabled
        bool ok_fsa =
            lrw_step(cia402::CW_CMD_SHUTDOWN, 0, sw, apos, ferr, err) &&
            cia402::decode_state(sw) == cia402::State::ReadyToSwitchOn &&
            lrw_step(cia402::CW_CMD_SWITCH_ON, 0, sw, apos, ferr, err) &&
            cia402::decode_state(sw) == cia402::State::SwitchedOn &&
            lrw_step(cia402::CW_CMD_ENABLE_OPERATION, 0, sw, apos, ferr, err) &&
            cia402::decode_state(sw) == cia402::State::OperationEnabled;

        // CSP closed-loop step: cycle 1 commands 1000 (apos=0, ferr=1000), cycle 2 apos=1000, ferr=0.
        bool ok_csp =
            lrw_step(cia402::CW_CMD_ENABLE_OPERATION, 1000, sw, apos, ferr, err) &&
            (apos == 0 && ferr == 1000) &&
            lrw_step(cia402::CW_CMD_ENABLE_OPERATION, 1000, sw, apos, ferr, err) &&
            (apos == 1000 && ferr == 0);

        // Arm tight following-error window (0x6065 = 100) and command a 5000 jump -> Fault 0x8321!
        uint8_t win[4]{}; put_u32_le(win, 100u);
        (void)synth_sdo_download_confirm(g_synth_bus, 0x1006u, 0x1400u, 0x6065u, 0, win, 4);
        bool ok_fault =
            lrw_step(cia402::CW_CMD_ENABLE_OPERATION, 6000, sw, apos, ferr, err) &&
            cia402::decode_state(sw) == cia402::State::Fault && err == 0x8321u;

        // Disable window, issue CW_FAULT_RESET, and walk back to OperationEnabled (recovery!).
        put_u32_le(win, 0xFFFFFFFFu);
        (void)synth_sdo_download_confirm(g_synth_bus, 0x1006u, 0x1400u, 0x6065u, 0, win, 4);
        bool ok_recov =
            lrw_step(cia402::CW_CMD_FAULT_RESET, 1000, sw, apos, ferr, err) &&
            cia402::decode_state(sw) == cia402::State::SwitchOnDisabled && err == 0 &&
            lrw_step(cia402::CW_CMD_SHUTDOWN, 1000, sw, apos, ferr, err) &&
            lrw_step(cia402::CW_CMD_SWITCH_ON, 1000, sw, apos, ferr, err) &&
            lrw_step(cia402::CW_CMD_ENABLE_OPERATION, 1000, sw, apos, ferr, err) &&
            cia402::decode_state(sw) == cia402::State::OperationEnabled;
        report("cia402_csp_fault_rec", ok_fsa && ok_csp && ok_fault && ok_recov);
    }

    // 10. Direct FakeSlave in-place frame test (SDO 0x60C2/0x6072 confirm + 0x1601/0x1A01 CSP LRW).
    {
        static FakeSlave local_slave(2);
        local_slave.reset_for_test();
        uint8_t frame[128]{};
        uint8_t cnt = 1;
        // Write 0x6072 = 750 permille, check confirm + recorded history.
        uint8_t tq[2]{}; put_u16_le(tq, 750u);
        size_t n = build_sdo_download(frame, sizeof(frame), kDst, kSrc, FakeSlave::STATION_ADDR, 0x6072u, 0, tq, 2, cnt);
        local_slave.process_frame_in_place(frame, n);
        const bool hist_ok = (local_slave.sdo_write_count() >= 1) &&
                             (local_slave.cia_max_torque_permille() == 750u);
        // Write 0x60C2 = 500 us (50, -5) and verify cia_itp_period_us().
        uint8_t v50 = 50, e5 = static_cast<uint8_t>(static_cast<int8_t>(-5));
        n = build_sdo_download(frame, sizeof(frame), kDst, kSrc, FakeSlave::STATION_ADDR, 0x60C2u, 1, &v50, 1, cnt);
        local_slave.process_frame_in_place(frame, n);
        n = build_sdo_download(frame, sizeof(frame), kDst, kSrc, FakeSlave::STATION_ADDR, 0x60C2u, 2, &e5, 1, cnt);
        local_slave.process_frame_in_place(frame, n);
        const bool itp_ok = (local_slave.cia_itp_period_us() == 500u);

        // Assign ClearPath CSP 0x1601/0x1A01 and verify LRW packs/unpacks at byte 2 (not byte 3).
        uint8_t p_rx[2]{}, p_tx[2]{};
        put_u16_le(p_rx, 0x1601u); put_u16_le(p_tx, 0x1A01u);
        n = build_sdo_download(frame, sizeof(frame), kDst, kSrc, FakeSlave::STATION_ADDR, 0x1C12u, 1, p_rx, 2, cnt);
        local_slave.process_frame_in_place(frame, n);
        n = build_sdo_download(frame, sizeof(frame), kDst, kSrc, FakeSlave::STATION_ADDR, 0x1C13u, 1, p_tx, 2, cnt);
        local_slave.process_frame_in_place(frame, n);
        uint8_t mode_csp = 8;
        n = build_sdo_download(frame, sizeof(frame), kDst, kSrc, FakeSlave::STATION_ADDR, 0x6060u, 0, &mode_csp, 1, cnt);
        local_slave.process_frame_in_place(frame, n);

        auto lrw = [&](uint16_t cw, int32_t tpos, int32_t& apos_out) -> bool {
            uint8_t p[18]{};
            put_u16_le(&p[0], cw);
            put_u32_le(&p[2], static_cast<uint32_t>(tpos));
            FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
            (void)fb.add_datagram(Cmd::LRW, 40, 0, p, 18);
            const size_t fn = fb.finalize();
            if (!local_slave.process_frame_in_place(frame, fn)) return false;
            FrameParser fp(frame, fn);
            FrameParser::Datagram dg{};
            if (!fp.next(dg) || dg.wkc != 3) return false;
            apos_out = static_cast<int32_t>(get_u32_le(&dg.data[2]));
            return static_cast<int16_t>(get_u16_le(&dg.data[16])) == -123;
        };
        int32_t apos = 0;
        local_slave.cia_set_torque(-123);
        const bool csp_ok =
            lrw(0x0006u, 0, apos) && lrw(0x0007u, 0, apos) &&
            lrw(0x000Fu, 4321, apos) && (apos == 0) &&
            lrw(0x000Fu, 4321, apos) && (apos == 4321);
        // Frame drop injection test.
        local_slave.set_drop_next_frames(1);
        const bool drop_ok = !lrw(0x000Fu, 4321, apos) && lrw(0x000Fu, 4321, apos);
        report("fake_slave_inplace", hist_ok && itp_ok && csp_ok && drop_ok);
    }

    // 11. Live loopback end-to-end bring-up (bus_config -> SafeOp -> Op -> LRW WKC=3/3).
    // Passes without testing anything where there is no loopback (--no-ec-loopback).
    {
        bool live_ok = true;
        // ": FAILED" as in the line of the test itself: CI prints those.
        auto need = [&](bool ok, const char* what, unsigned long is, unsigned long wanted) {
            if (ok) return;
            live_ok = false;
            if (!uart) return;
            char b[128];
            kernel::util::k_snprintf(b, sizeof(b), "    live_loopback_op: FAILED on %s: %lu, not %lu\n", what, is, wanted);
            uart->puts(b);
        };
        auto* tm = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
        if (tm && kernel::g_scheduler_ptr && kernel::g_platform->get_num_nets() > g_fake_slave.nic_idx()) {
            // This is about the way to Op, not about timing: a busy host makes cycles late.
            g_master_a.waive_timing(true);
            // miniOS's own setup of the bus may still be at work. Only watch it: a
            // second setup would take the drive's answers away from the first.
            constexpr uint64_t WAIT_US = 25'000'000ULL;
            const uint64_t start = tm->get_system_time_us();
            const auto& st = g_master_a.stats();
            State state = State::Init;
            uint16_t answered = 0, expected = 0;
            bool all_answered = false;
            for (;;) {
                // Read once: the next frame may be late again.
                state    = g_master_a.state();
                answered = st.lrw_last_wkc.load(std::memory_order_relaxed);
                expected = st.lrw_expected_wkc.load(std::memory_order_relaxed);
                all_answered = state == State::Op && expected > 0 && answered >= expected;
                if (all_answered || tm->get_system_time_us() - start >= WAIT_US) break;
                kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
            }
            const uint32_t period = g_master_a.period_us();
            need(g_master_a.slave_count() > 0, "slaves found", g_master_a.slave_count(), 1);
            need(g_master_a.allow_safeop_set(), "gate to SafeOp open", 0, 1);
            need(state == State::Op, "master state", static_cast<unsigned long>(state), static_cast<unsigned long>(State::Op));
            need(expected > 0, "working counter wanted", expected, 3);
            need(expected == 0 || answered >= expected, "working counter", answered, expected);
            need(g_fake_slave.assigned_rx_pdo() == 0x1601u, "RxPDO (0x1601 = 5633)", g_fake_slave.assigned_rx_pdo(), 0x1601u);
            need(g_fake_slave.dc_sync0_cycle_ns() == period * 1000u, "SYNC0 ns", g_fake_slave.dc_sync0_cycle_ns(), period * 1000u);
            need(g_fake_slave.cia_itp_period_us() == period, "0x60C2 us", g_fake_slave.cia_itp_period_us(), period);
            if (!live_ok && uart) {
                char b[96];
                kernel::util::k_snprintf(b, sizeof(b), "    live_loopback_op: FAILED after %lu ms\n",
                                         static_cast<unsigned long>((tm->get_system_time_us() - start) / 1000u));
                uart->puts(b);
            }
            // The drive's mailbox. A busy host delivers frames seconds late, so a try that
            // ran out of time is made again; one that was turned away at once is a fault.
            if (live_ok) {
                const uint16_t station = g_master_a.slave(0).station_addr;
                constexpr uint32_t READ_US = 500'000;
                auto yield = []() { kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id()); };
                auto in_the_end = [&](auto&& attempt) {
                    const uint64_t t0 = tm->get_system_time_us();
                    while (!attempt()) if (tm->get_system_time_us() - t0 >= WAIT_US) return false;
                    return true;
                };
                // Three lost frames: the write itself, or its answer.
                const uint8_t method = 37;                 // as the TSV has it
                g_fake_slave.set_drop_next_frames(3);
                need(in_the_end([&] { return g_master_a.download_sdo(station, 0x6098, 0, &method, 1); }),
                     "write confirmed after lost frames", 0, 1);
                // Two readers: the second one waits for the first.
                bool turned_away = false;
                need(in_the_end([&] {
                         uint8_t first[4]{}, second[4]{}, n1 = 0, n2 = 0;
                         std::atomic<uint8_t> done{0};
                         Master::SdoRequest req{};
                         req.station = station; req.index = 0x1018; req.sub = 1; req.timeout_us = READ_US;
                         req.out_data = first; req.out_bytes = &n1; req.completion_state = &done;
                         if (!g_master_a.enqueue_sdo_upload(req)) return false;
                         while (g_master_a.sdo_queue_depth() != 0) yield();   // now it is on its way
                         const uint64_t t0 = tm->get_system_time_us();
                         const bool ok = g_master_a.upload_sdo(station, 0x1018, 2, second, &n2, READ_US);
                         if (!ok && tm->get_system_time_us() - t0 < READ_US) turned_away = true;
                         while (done.load(std::memory_order_acquire) == 0) yield();
                         return ok && done.load() == 1 && get_u32_le(first) == 0x0C96u && get_u32_le(second) == 1u;
                     }), "two reads at once", 0, 1);
                need(!turned_away, "second read turned away at once", 1, 0);
            }
            g_master_a.waive_timing(false);
        } else if (uart) {
            uart->puts("    live_loopback_op: no loopback here, nothing tested\n");
        }
        report("live_loopback_op", live_ok);
    }

    // 12. ETG.1000 DC FRMW (0x0910) distribution, ESC 0x092C sign-magnitude
    //     decoding, and DcPiServo closed-loop phase-lock convergence at 250 us
    //     and 500 us (0.5 ms), including QEMU jitter-outlier anti-windup.
    {
        // (a) Multi-slave SyntheticBus FRMW + LRW paired frame & 0x092C readback.
        const uint64_t ref_ts = 2'000'000'000ULL;
        g_synth_bus.slaves[4].dc_local_time_ns = ref_ts;            // EL5042 = ref clock (0x1005)
        g_synth_bus.slaves[5].dc_local_time_ns = ref_ts + 420ULL;   // X: +420 ns ahead
        g_synth_bus.slaves[6].dc_local_time_ns = ref_ts - 780ULL;   // Y: -780 ns behind
        g_synth_bus.slaves[7].dc_local_time_ns = ref_ts + 125ULL;   // Z: +125 ns ahead

        uint8_t frame[256]{};
        uint8_t payload[128]{};
        const uint16_t lrw_len = g_synth_bus.total_lrw_bytes();
        FrameBuilder fb(frame, sizeof(frame), kDst, kSrc);
        (void)fb.add_datagram(Cmd::LRW, 50, 0, payload, lrw_len);
        (void)fb.add_frmw(51, 0x1005u, REG_DC_SYS_TIME, 8);
        const size_t fn = fb.finalize();
        g_synth_bus.transact(frame, fn);

        FrameParser fp(frame, fn);
        FrameParser::Datagram dg_lrw{}, dg_frmw{};
        const bool frmw_ok =
            fp.next(dg_lrw) && dg_lrw.cmd == Cmd::LRW && dg_lrw.wkc == g_synth_bus.expected_lrw_wkc() &&
            fp.next(dg_frmw) && dg_frmw.cmd == Cmd::FRMW && dg_frmw.wkc == 4u &&
            dg_frmw.data_len == 8u && get_u64_le(dg_frmw.data) == ref_ts &&
            g_synth_bus.slaves[5].dc_latched_ref_ns == ref_ts &&
            g_synth_bus.slaves[6].dc_latched_ref_ns == ref_ts &&
            g_synth_bus.slaves[7].dc_latched_ref_ns == ref_ts;

        auto read_092c = [&](uint16_t station, uint32_t& raw_out, int32_t& diff_out) -> bool {
            uint8_t rf[128]{};
            uint8_t pad[4]{};
            FrameBuilder rfb(rf, sizeof(rf), kDst, kSrc);
            (void)rfb.add_datagram(Cmd::FPRD, 52, (static_cast<uint32_t>(station) << 16) | REG_DC_SYS_TIME_DIFF, pad, 4);
            const size_t rfn = rfb.finalize();
            g_synth_bus.transact(rf, rfn);
            FrameParser rfp(rf, rfn);
            FrameParser::Datagram rdg{};
            if (!rfp.next(rdg) || rdg.wkc != 1u || rdg.data_len < 4u) return false;
            raw_out  = get_u32_le(rdg.data);
            diff_out = decode_dc_sys_time_diff(raw_out);
            return true;
        };

        uint32_t raw_x = 0, raw_y = 0, raw_z = 0;
        int32_t  dif_x = 0, dif_y = 0, dif_z = 0;
        const bool diff_ok =
            read_092c(0x1006u, raw_x, dif_x) && (dif_x == 420)  && ((raw_x & 0x80000000u) == 0u) &&
            read_092c(0x1007u, raw_y, dif_y) && (dif_y == -780) && ((raw_y & 0x80000000u) != 0u) &&
            read_092c(0x1008u, raw_z, dif_z) && (dif_z == 125)  && ((raw_z & 0x80000000u) == 0u) &&
            decode_dc_sys_time_diff(encode_dc_sys_time_diff(0)) == 0 &&
            decode_dc_sys_time_diff(encode_dc_sys_time_diff(-123456)) == -123456;

        // (b) FakeSlave in-place FRMW + 0x092C verification.
        static FakeSlave dc_slave(2);
        dc_slave.reset_for_test();
        dc_slave.set_dc_drift_inject_ns(-350);
        uint8_t fsf[128]{};
        FrameBuilder fsb(fsf, sizeof(fsf), kDst, kSrc);
        (void)fsb.add_frmw(53, FakeSlave::STATION_ADDR, REG_DC_SYS_TIME, 8);
        const size_t fsn = fsb.finalize();
        bool fs_ok = dc_slave.process_frame_in_place(fsf, fsn);
        if (fs_ok) {
            FrameParser fsfp(fsf, fsn);
            FrameParser::Datagram fsdg{};
            fs_ok = fsfp.next(fsdg) && fsdg.cmd == Cmd::FRMW && fsdg.wkc == 1u;
        }
        if (fs_ok) {
            uint8_t pad4[4]{};
            FrameBuilder fsr(fsf, sizeof(fsf), kDst, kSrc);
            (void)fsr.add_datagram(Cmd::FPRD, 54, (static_cast<uint32_t>(FakeSlave::STATION_ADDR) << 16) | REG_DC_SYS_TIME_DIFF, pad4, 4);
            const size_t fsrn = fsr.finalize();
            fs_ok = dc_slave.process_frame_in_place(fsf, fsrn);
            FrameParser fsfp2(fsf, fsrn);
            FrameParser::Datagram fsdg2{};
            fs_ok = fs_ok && fsfp2.next(fsdg2) && fsdg2.wkc == 1u &&
                    decode_dc_sys_time_diff(get_u32_le(fsdg2.data)) == -350;
        }

        // (c) DcPiServo closed-loop phase-lock convergence at 250 us and 500 us
        //     from +15 us and -15 us initial offsets (+20 ppm crystal drift)
        //     plus 5 ms QEMU jitter outlier resilience.
        auto test_pi_lock = [](uint64_t period_ns, int64_t init_offset_ns, int64_t drift_per_cycle_ns) -> bool {
            DcPiServo servo{};
            const int64_t max_adj = static_cast<int64_t>(period_ns / 20u);
            uint64_t master_ns = 1'000'000'000ULL;
            int64_t  rel_offset_ns = init_offset_ns; // ref_clock(master_ns) = master_ns + rel_offset_ns
            int32_t  adj_ns = 0;

            for (int c = 0; c < 40; ++c) {
                const uint64_t ref_now = static_cast<uint64_t>(
                    static_cast<int64_t>(master_ns) + rel_offset_ns);
                adj_ns = servo.step_ref_clock(ref_now, period_ns, 0);
                if (adj_ns > max_adj || adj_ns < -max_adj) return false;
                master_ns = static_cast<uint64_t>(
                    static_cast<int64_t>(master_ns) + static_cast<int64_t>(period_ns) + adj_ns);
                rel_offset_ns += drift_per_cycle_ns;
            }
            const uint64_t ref_final = static_cast<uint64_t>(
                static_cast<int64_t>(master_ns) + rel_offset_ns);
            int64_t err = static_cast<int64_t>(ref_final % period_ns);
            const int64_t half = static_cast<int64_t>(period_ns / 2u);
            if (err > half) err -= static_cast<int64_t>(period_ns);
            const int64_t abs_err = err < 0 ? -err : err;
            if (abs_err >= 500) return false;

            // Inject a 5 ms QEMU scheduling jitter outlier directly and verify
            // slew bound + anti-windup (integrator unchanged on outlier).
            const int64_t integ_before = servo.integral_ns;
            const int32_t spike_adj = servo.step_error(5'000'000LL, period_ns);
            if (spike_adj > max_adj || spike_adj < -max_adj) return false;
            if (servo.integral_ns != integ_before) return false;
            if (servo.outlier_count == 0) return false;
            return true;
        };

        const bool pi_250_pos = test_pi_lock(250'000ULL, +15'000LL, +5LL);
        const bool pi_250_neg = test_pi_lock(250'000ULL, -15'000LL, -5LL);
        const bool pi_500_pos = test_pi_lock(500'000ULL, +15'000LL, +10LL);
        const bool pi_500_neg = test_pi_lock(500'000ULL, -15'000LL, -10LL);

        report("dc_frmw_pi_servo", frmw_ok && diff_ok && fs_ok &&
                                   pi_250_pos && pi_250_neg && pi_500_pos && pi_500_neg);
    }

    // 13./14. Drive-side homing through the cyclic data, and every way to stop it.
    // 15./16. When a drive may be switched on, and how a faulted axis is held.
    auto run_test = [&](const char* name, const char* why) noexcept {
        if (why && uart) {
            char b[96];
            kernel::util::k_snprintf(b, sizeof(b), "  ec_synth/%s: %s\n", name, why);
            uart->puts(b);
        }
        report(name, why == nullptr);
    };
    run_test("homing_cyclic", homing_selftest());
    run_test("homing_stop", homing_stop_selftest());
    run_test("drive_power", drive_power_selftest());
    run_test("axis_power", axis_power_selftest());
    run_test("gantry", gantry_selftest());

    if (uart) {
        char buf[96];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "ec_synth test: %u/%u passed => %s\n",
            static_cast<unsigned>(checks - fails), static_cast<unsigned>(checks),
            fails == 0 ? "PASSED" : "FAILED");
        uart->puts(buf);
    }
    return fails == 0 ? 0 : 1;
}

} // namespace ethercat
