// SPDX-License-Identifier: MIT OR Apache-2.0
// PDO mapping configuration via CoE-SDO writes through the mailbox.
//
// Mailbox flow (EtherCAT spec, single-segment SDO):
//
//   Mailbox header (6 B):
//     len (2, LE)     — length of body that follows (CoE hdr + SDO body)
//     addr (2, LE)    — station addr for mailbox request (usually 0)
//     ch_prio (1)     — channel(low 6 bits) | priority(bits 6..7)
//     type_cnt (1)    — type (low 4 bits; 0x3 = CoE) | counter (upper 4 bits)
//
//   CoE header (2 B):
//     number:9 | reserved:3 | service:4  — service 2 = SDO Request
//
//   SDO download expedited (≤4 B) body (8 B):
//     cmd (1)  = 0x23 | 0x27 | 0x2B | 0x2F (expedited download with size)
//     index (2, LE)
//     subindex (1)
//     data (4, LE padded)
//
// CiA-402 PDO mapping we install for a drive at `station_addr`:
//   RxPDO 0x1600 entries = { 0x6040:00 (ctrl_word, 16b), 0x607A:00 (target_pos, 32b) }
//   TxPDO 0x1A00 entries = { 0x6041:00 (status_word,16b), 0x6064:00 (actual_pos,32b) }
//   SM2 assignment 0x1C12 = 0x1600
//   SM3 assignment 0x1C13 = 0x1A00

#ifndef ETHERCAT_PDO_HPP
#define ETHERCAT_PDO_HPP

#include <cstddef>
#include <cstdint>

#include "cia402.hpp"

namespace devices { struct DeviceId; }

namespace ethercat {

// Per-slave hard ceiling on the process-image slot. Phase C ESI ingest sizes
// each slave's slot from its actual PDO bit-widths (see SlaveInfo::pdo_layout
// rx_size_bytes / tx_size_bytes), so most slaves consume far less than this.
// The ceiling exists for two reasons:
//   1. SlaveInfo::rx_process_data / tx_process_data are fixed-size mirrors
//      sized at compile time, so a per-slave ceiling has to be statically
//      knowable.
//   2. Defends against a malformed ESI entry sizing a single slave's slot
//      to something nonsensical (>256 B is almost certainly garbage).
// 32 B is enough for every CiA-402 PDO pair we ship today (largest is the
// CSP combined pair at ~24 B). Bump if a future device legitimately needs
// more.
constexpr size_t PDO_SLOT_BYTES = 32;

class Master;

// Rx/Tx PDO pair the master programs into 0x1C12 / 0x1C13. The ClearPath-EC
// ESI exposes six alternate mappings (0x1600..0x1605 / 0x1A00..0x1A05), one
// per CiA-402 mode. The master picks the right pair for whatever mode the
// drive is about to operate in — CSP alone doesn't need the PP-specific
// profile acceleration entries in 0x1604, for example, and shipping a
// pair that carries both wastes LRW bytes every cycle.
struct PdoSet {
    uint16_t rx_index;   // 0x1600..0x1605
    uint16_t tx_index;   // 0x1A00..0x1A05
};

// Map a CiA-402 operating mode to the Rx/Tx PDO pair to assign. Values are
// the ClearPath-EC defaults from the ESI TwinCAT AlternativeSmMapping table
// (see devices/clearpath_ec.tsv header). Unknown / unmappable modes fall
// back to the "combined" 0x1600/0x1A00 pair, which carries every cyclic
// entry and works for any cyclic mode at the cost of extra bytes per LRW.
constexpr PdoSet select_pdo_for_mode(cia402::Mode m) noexcept {
    switch (m) {
        case cia402::Mode::CyclicSyncPosition: return {0x1601, 0x1A01};
        case cia402::Mode::CyclicSyncVelocity: return {0x1602, 0x1A02};
        case cia402::Mode::CyclicSyncTorque:
        case cia402::Mode::ProfileTorque:      return {0x1603, 0x1A03};
        case cia402::Mode::ProfilePosition:    return {0x1604, 0x1A04};
        case cia402::Mode::ProfileVelocity:
        case cia402::Mode::Velocity:           return {0x1605, 0x1A05};
        default:                               return {0x1600, 0x1A00};
    }
}

// CiA-402 object indices we use.
constexpr uint16_t OD_CONTROL_WORD     = 0x6040; // RxPDO, 16-bit
constexpr uint16_t OD_TARGET_POSITION  = 0x607A; // RxPDO, 32-bit
constexpr uint16_t OD_STATUS_WORD      = 0x6041; // TxPDO, 16-bit
constexpr uint16_t OD_ACTUAL_POSITION  = 0x6064; // TxPDO, 32-bit
constexpr uint16_t OD_RXPDO_MAP_1      = 0x1600;
constexpr uint16_t OD_TXPDO_MAP_1      = 0x1A00;
constexpr uint16_t OD_RXPDO_ASSIGN     = 0x1C12;
constexpr uint16_t OD_TXPDO_ASSIGN     = 0x1C13;

// A mapping entry as stored inside 0x1600/0x1A00:
//   bits 31..16 = object index, bits 15..8 = subindex, bits 7..0 = bit length.
constexpr uint32_t pdo_map_entry(uint16_t index, uint8_t sub, uint8_t bits) noexcept {
    return (static_cast<uint32_t>(index) << 16)
         | (static_cast<uint32_t>(sub) << 8)
         | static_cast<uint32_t>(bits);
}

// Build an SDO-expedited download frame from scratch into `buf` (which must be
// at least 60 B). Returns the finalised frame length, or 0 on failure.
//
// `data_len_bytes` must be 1, 2, or 4.
[[nodiscard]] size_t build_sdo_download(uint8_t* buf, size_t cap,
                          const uint8_t dst_mac[6], const uint8_t src_mac[6],
                          uint16_t station_addr,
                          uint16_t od_index, uint8_t od_subindex,
                          const uint8_t* data, uint8_t data_len_bytes,
                          uint8_t& counter) noexcept;

// Build an SDO "initiate upload request" (master -> slave, SM0 mailbox).
// The slave replies with the "initiate upload response" in SM1; the master
// fetches it via FPRD to the mailbox-in address (see SM1_MAILBOX_IN_ADDR
// in pdo.cpp).
[[nodiscard]] size_t build_sdo_upload_request(uint8_t* buf, size_t cap,
                                const uint8_t dst_mac[6], const uint8_t src_mac[6],
                                uint16_t station_addr,
                                uint16_t od_index, uint8_t od_subindex,
                                uint8_t& counter) noexcept;

// Parse an SDO "initiate upload response" sitting at the start of a mailbox-in
// payload (buf). Returns true on a well-formed expedited upload; fills
// `out[0..4]` with up to 4 payload bytes and sets `*out_bytes` to the actual
// payload width. Non-expedited / segmented responses return false (not
// supported yet). An SDO abort response also returns false and writes the
// 32-bit abort code to `*abort_code` when non-null.
[[nodiscard]] bool parse_sdo_upload_response(const uint8_t* buf, size_t len,
                                             uint16_t expected_index, uint8_t expected_sub,
                                             uint8_t out[4], uint8_t* out_bytes,
                                             uint32_t* abort_code) noexcept;

// Extended upload-response classifier. `kind` is filled with one of:
//   0 = Expedited (fills out[0..3], *out_bytes = 1..4)
//   1 = SegmentedInitiate (fills *total_bytes from the 32-bit size field;
//       caller must follow up with segment requests)
//   2 = Abort (fills *abort_code)
//   3 = Invalid / not-our-transfer (mailbox still empty / stale)
[[nodiscard]] bool classify_sdo_upload_response(const uint8_t* buf, size_t len,
                                  uint16_t expected_index,
                                  uint8_t  expected_sub,
                                  uint8_t* kind,
                                  uint8_t  out[4],
                                  uint8_t* out_bytes,
                                  uint32_t* total_bytes,
                                  uint32_t* abort_code) noexcept;

// Build an SDO "upload segment request". `toggle` alternates 0/1 on each
// segment per CANopen §7.2.2.2; the first segment request after the
// initiate response must use toggle=0.
[[nodiscard]] size_t build_sdo_upload_segment_request(uint8_t* buf, size_t cap,
                                        const uint8_t dst_mac[6],
                                        const uint8_t src_mac[6],
                                        uint16_t station_addr,
                                        bool toggle,
                                        uint8_t& counter) noexcept;

// Parse an SDO "upload segment response". Writes up to 7 bytes of payload
// into `out_data`, sets `*out_len` to the count, `*complete` = true if
// the c-bit is set (last segment). Returns false on SDO abort (abort
// code written to `*abort_code`) or on a malformed / empty reply.
[[nodiscard]] bool parse_sdo_upload_segment_response(const uint8_t* buf, size_t len,
                                       uint8_t  out_data[7],
                                       uint8_t* out_len,
                                       bool*    complete,
                                       uint32_t* abort_code) noexcept;

// Write the standard CiA-402 RxPDO/TxPDO mapping and SM2/SM3 assignments to the
// drive at `station_addr`. Issues ~8 SDO downloads on the master's NIC. Returns
// the number of frames transmitted (purely for logging — we don't block on ACKs
// here; the master's cyclic loop handles retry/timeout elsewhere).
//
// Legacy helper — installs the hard-coded minimal CSP pair (0x1600/0x1A00,
// controlword+target_pos / statusword+actual_pos). Retained for fallback
// when no TSV entry exists; prefer configure_cia402_axis_for_mode.
size_t configure_cia402_axis(Master& master, uint16_t station_addr) noexcept;

// How a group of settings went. It ends at the first one that the drive refuses
// (`abort` says why) or never confirms (`abort` 0): `ok` is false then, and
// `index`:`sub` is that object.
struct SdoResult {
    size_t   written = 0;
    bool     ok      = true;
    uint16_t index   = 0;
    uint8_t  sub     = 0;
    uint32_t abort   = 0;
};

// Look up a device by VID/PID in g_device_db and write its sdo_init sequence,
// each confirmed by the device. Nothing written if there is no such entry. This
// supersedes the hardcoded configure_cia402_axis when a TSV entry is present.
[[nodiscard]] SdoResult configure_from_db(Master& master, uint16_t station_addr,
                         devices::DeviceId id) noexcept;

// Install the TSV-defined PDO pair for the given CiA-402 `mode` on the drive
// at `station_addr`. Walks the device's `pdo[]` table, filters entries by the
// selected pair (select_pdo_for_mode), and writes the clear / map / assign
// sequence for both directions, each step confirmed by the drive. Nothing is
// written if the device is not in g_device_db.
[[nodiscard]] SdoResult configure_cia402_axis_for_mode(Master& master, uint16_t station_addr,
                                      devices::DeviceId id,
                                      cia402::Mode mode) noexcept;

// Task 1.8 — derive byte offsets for each known CiA-402 PDO entry within the
// Rx and Tx process-data slots, based on the TSV mapping table for the
// device and the active mode. All offsets are relative to the start of the
// per-slave slot (not the whole LRW payload). `0xFF` means "not mapped in
// this PDO pair". Sizes roll up the total Rx/Tx byte counts so the master
// knows how much of the slot is live.
struct PdoLayout {
    // Rx (master -> slave) — drive inputs.
    uint8_t rx_controlword_off     = 0xFF;
    uint8_t rx_mode_op_off         = 0xFF;
    uint8_t rx_target_position_off = 0xFF;
    uint8_t rx_target_velocity_off = 0xFF;
    uint8_t rx_target_torque_off   = 0xFF;
    uint8_t rx_digital_outputs_off = 0xFF;
    uint8_t rx_size_bytes          = 0;

    // Tx (slave -> master) — drive outputs.
    uint8_t tx_statusword_off       = 0xFF;
    uint8_t tx_mode_op_display_off  = 0xFF;
    uint8_t tx_position_actual_off  = 0xFF;
    uint8_t tx_velocity_actual_off  = 0xFF;
    uint8_t tx_torque_actual_off    = 0xFF;
    uint8_t tx_following_error_off  = 0xFF;
    uint8_t tx_error_code_off       = 0xFF;
    uint8_t tx_digital_inputs_off   = 0xFF;
    uint8_t tx_size_bytes           = 0;

    bool is_empty() const noexcept {
        return rx_size_bytes == 0 && tx_size_bytes == 0;
    }
};

// Populate `out` from the TSV device's pdo[] entries filtered by the Rx/Tx
// pair that `select_pdo_for_mode(mode)` picks. Returns false and clears `out`
// if the device is absent from g_device_db or the selected pair has no
// entries. Callers that need a safe fallback for ad-hoc slaves (e.g.
// fake_slave) use `default_csp_layout()` below.
[[nodiscard]] bool compute_pdo_layout(devices::DeviceId id, cia402::Mode mode,
                                      PdoLayout& out) noexcept;

// The 16-byte layout this master emitted before 1.8 landed — matches what
// fake_slave packs/unpacks when no 0x1C12/0x1C13 assignment has been written.
// Callers should prefer compute_pdo_layout when the slave has a TSV entry.
PdoLayout default_csp_layout() noexcept;

// --- CiA-402 0x60C2 Interpolation Time Period encoding/decoding -------------
// Period = value * 10^(index) seconds (value is u8 in 0x60C2:01, index is i8
// in 0x60C2:02). Coupled directly to Master::period_us() so switching between
// 250 µs, 500 µs (0.5 ms), 1000 µs (1 ms), etc. keeps 0x60C2 in lockstep.
struct ItpEncoding {
    uint8_t value = 25;
    int8_t  index = -5;
};

constexpr uint64_t decode_interpolation_period_us(uint8_t value, int8_t index) noexcept {
    const int32_t scale = static_cast<int32_t>(index) + 6; // +6 converts s -> us
    uint64_t us = value;
    if (scale >= 0) {
        for (int32_t k = 0; k < scale; ++k) us *= 10ULL;
    } else {
        for (int32_t k = 0; k < -scale && us > 0; ++k) us /= 10ULL;
    }
    return us;
}

constexpr bool encode_interpolation_period(uint32_t period_us, ItpEncoding& out) noexcept {
    if (period_us == 0) return false;
    // Canonical ClearPath-EC encodings:
    //   250 us -> (25, -5), 500 us -> (50, -5), 1000 us -> (1, -3), 2000 us -> (2, -3).
    if ((period_us % 1000u) == 0 && (period_us / 1000u) <= 255u) {
        out.value = static_cast<uint8_t>(period_us / 1000u);
        out.index = -3;
        return true;
    }
    if ((period_us % 10u) == 0 && (period_us / 10u) <= 255u) {
        out.value = static_cast<uint8_t>(period_us / 10u);
        out.index = -5;
        return true;
    }
    uint32_t v = period_us;
    int8_t expn = -6;
    while (v > 255u && (v % 10u) == 0 && expn < 0) {
        v /= 10u;
        ++expn;
    }
    if (v == 0 || v > 255u) return false;
    out.value = static_cast<uint8_t>(v);
    out.index = expn;
    return decode_interpolation_period_us(out.value, out.index) == period_us;
}

// Push 0x60C2:01 (value) and 0x60C2:02 (index) derived from `period_us` to the
// slave at `station_addr`. Not ok either if no code says `period_us` exactly.
[[nodiscard]] SdoResult push_interpolation_time_period(Master& master, uint16_t station_addr,
                                      uint32_t period_us) noexcept;

// PLAN 7.2 — Beckhoff EL5042 TxPDO mutual-exclusion check. Returns false if an
// assignment list contains mutually exclusive PDO pairs (0x1A00 & 0x1A02, or
// 0x1A01 & 0x1A03).
[[nodiscard]] bool check_el5042_txpdo_exclusions(const uint16_t* pdo_indices,
                                                 size_t count) noexcept;

// Validate the 0x1C13 TxPDO assignment entries in a DeviceEntry's sdo_init
// block against EL5042 mutual-exclusion rules.
[[nodiscard]] bool validate_device_txpdo_exclusions(devices::DeviceId id) noexcept;

} // namespace ethercat

#endif
