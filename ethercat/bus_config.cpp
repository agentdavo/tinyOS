// SPDX-License-Identifier: MIT OR Apache-2.0
// See bus_config.hpp for rationale.

#include "bus_config.hpp"
#include "master.hpp"
#include "rotary_sync.hpp"
#include "pdo.hpp"
#include "../devices/device_db.hpp"
#include "../machine/machine_topology.hpp"
#include "../machine/motion_wiring.hpp"
#include "../motion/motion.hpp"
#include "../miniOS.hpp"
#include "../util.hpp"

namespace ethercat {

namespace {

inline uint64_t now_us() {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return t ? t->get_system_time_us() : 0;
}

// Cooperative sleep by yielding. The master's ESM poll runs at 250 µs; a
// 10 ms poll cadence here is plenty (config only has to happen once).
void sleep_ms(uint32_t ms) noexcept {
    const uint64_t target = now_us() + static_cast<uint64_t>(ms) * 1000ULL;
    while (now_us() < target) {
        if (kernel::g_scheduler_ptr)
            kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
        else
            kernel::util::cpu_relax();
    }
}

void log(const char* s) noexcept {
    if (auto* u = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr)
        u->puts(s);
}

void make_master_prefix(char* out, size_t out_len, const Master& m) noexcept {
    if (!out || out_len == 0) return;
    kernel::util::k_snprintf(out, out_len, "[bus_config m%u/eth%u] ",
                             static_cast<unsigned>(m.id()),
                             static_cast<unsigned>(m.nic_idx()));
}

void log_line(const Master& m, const char* msg) noexcept {
    char prefix[32];
    char b[224];
    make_master_prefix(prefix, sizeof(prefix), m);
    kernel::util::k_snprintf(b, sizeof(b), "%s%s\n", prefix, msg);
    log(b);
}

void install_generic_pdo_sizes(const devices::DeviceEntry& dev,
                               SlaveInfo& slave) noexcept {
    // Phase C — per-slave PDO sizing from the ESI catalog. For EncoderInput
    // devices (e.g. EL5042) that list both Standard (0x1A00/0x1A01) and
    // mutually-exclusive Compact (0x1A02/0x1A03) variants in pdo[], size only
    // the active TxPDO set (Standard by default, or whatever 0x1C13 assigns).
    uint16_t rx_bits = 0;
    uint16_t tx_bits = 0;
    const bool is_el5042 = (dev.type == devices::DeviceType::EncoderInput &&
                            dev.id.vid == 0x00000002u && dev.id.pid == 0x13B23052u);
    bool use_compact_el5042 = false;
    if (is_el5042) {
        for (size_t i = 0; i < dev.num_sdo_init; ++i) {
            const auto& s = dev.sdo_init[i];
            if (s.index == OD_TXPDO_ASSIGN && s.sub >= 1 &&
                (s.value == 0x1A02u || s.value == 0x1A03u)) {
                use_compact_el5042 = true;
            }
        }
    }
    for (size_t i = 0; i < dev.num_pdo; ++i) {
        const auto& p = dev.pdo[i];
        if (is_el5042) {
            const bool is_compact = (p.pdo_idx == 0x1A02u || p.pdo_idx == 0x1A03u);
            if (is_compact != use_compact_el5042) continue;
        }
        if (p.dir == 0) rx_bits = static_cast<uint16_t>(rx_bits + p.bits);
        else            tx_bits = static_cast<uint16_t>(tx_bits + p.bits);
    }
    const uint16_t rx_bytes = static_cast<uint16_t>((rx_bits + 7u) / 8u);
    const uint16_t tx_bytes = static_cast<uint16_t>((tx_bits + 7u) / 8u);
    const uint16_t rx_clipped = (rx_bytes <= ethercat::PDO_SLOT_BYTES)
        ? rx_bytes : static_cast<uint16_t>(ethercat::PDO_SLOT_BYTES);
    const uint16_t tx_clipped = (tx_bytes <= ethercat::PDO_SLOT_BYTES)
        ? tx_bytes : static_cast<uint16_t>(ethercat::PDO_SLOT_BYTES);
    slave.pdo_layout.rx_size_bytes = static_cast<uint8_t>(rx_clipped);
    slave.pdo_layout.tx_size_bytes = static_cast<uint8_t>(tx_clipped);
}

bool is_fixed_pdo_nomailbox_type(devices::DeviceType t) noexcept {
    return t == devices::DeviceType::Coupler
        || t == devices::DeviceType::DigitalInput
        || t == devices::DeviceType::DigitalOutput;
}

size_t find_device_index(const devices::DeviceEntry* dev) noexcept {
    if (!dev) return devices::MAX_DEVICES;
    for (size_t i = 0; i < devices::g_device_db.device_count(); ++i) {
        if (devices::g_device_db.at(i) == dev) return i;
    }
    return devices::MAX_DEVICES;
}

const devices::DeviceEntry* claim_nomailbox_device(std::array<bool, devices::MAX_DEVICES>& claimed) noexcept {
    for (size_t i = 0; i < devices::g_device_db.device_count(); ++i) {
        if (claimed[i]) continue;
        const auto* dev = devices::g_device_db.at(i);
        if (!dev || !is_fixed_pdo_nomailbox_type(dev->type)) continue;
        claimed[i] = true;
        return dev;
    }
    return nullptr;
}

// Says which setting a slave did not take. Without all of them it stays in PreOp.
void log_unset(const char* prefix, uint16_t station, const SdoResult& r) noexcept {
    char b[192];
    if (r.abort != 0) {
        kernel::util::k_snprintf(b, sizeof(b), "%sslave 0x%04x refuses setting 0x%04x:%02x (abort 0x%08lx)\n",
            prefix, (unsigned)station, (unsigned)r.index, (unsigned)r.sub, (unsigned long)r.abort);
    } else {
        kernel::util::k_snprintf(b, sizeof(b), "%sslave 0x%04x does not confirm setting 0x%04x:%02x\n",
            prefix, (unsigned)station, (unsigned)r.index, (unsigned)r.sub);
    }
    log(b);
}

// Whether the topology has something here that can tell its identity. Then no
// answer is a fault, not a sign of a plain terminal.
bool must_identify(const Master& m, size_t slave) noexcept {
    using machine::topology::Role;
    for (size_t b = 0; b < machine::topology::g_service.binding_count(); ++b) {
        const auto* e = machine::topology::g_service.binding(b);
        if (!e || !e->used || e->master_id != m.id() || e->slave_index != slave) continue;
        if (e->role == Role::Servo || e->role == Role::Encoder ||
            e->role == Role::AnalogInput || e->role == Role::AnalogOutput) return true;
    }
    return false;
}

// Returns true iff every check passed and the gate to SafeOp was opened.
bool configure_bus_at_preop(Master& m) noexcept {
    std::array<bool, devices::MAX_DEVICES> claimed_db{};
    char prefix[32];
    make_master_prefix(prefix, sizeof(prefix), m);

    if (m.state() != State::PreOp) {
        log_line(m, "master not at PreOp; gate stays closed");
        return false;
    }

    // An empty bus also walks to PreOp. Opening the gate for it would let a
    // slave that is powered up later run without identity check or settings.
    const size_t n = m.slave_count();
    if (n == 0) {
        log_line(m, "no slaves found; gate stays closed");
        return false;
    }
    char buf[192];
    kernel::util::k_snprintf(buf, sizeof(buf),
        "%smaster at PreOp, configuring %zu slave(s) (heterogeneous, cycle=%uus)\n",
        prefix, n, (unsigned)m.period_us());
    log(buf);

    // A physical rotary group must be complete before we write any drive settings.
    // The single-drive kernel loopback skips this. The browser exercises the full group.
    std::array<bool, MAX_SLAVES> rings{};
    std::array<uint16_t, MAX_SLAVES> dc_group{};
    rotary::Timing timing{m.period_us() * 1000u};
    const auto& topology = machine::topology::g_service;
    bool grouped = false;
#if !MINIOS_FAKE_SLAVE || defined(__wasm__)
    for (size_t b = 0; b < topology.binding_count(); ++b) {
        const auto* e = topology.binding(b);
        if (!e || e->master_id != m.id() || e->role != machine::topology::Role::Encoder || !e->encoder_bits) continue;
        const auto* drive = topology.servo_binding_for_axis(e->axis_index);
        if (!drive || drive->master_id != m.id() || e->slave_index >= n || !m.slave(e->slave_index).station_addr) {
            log_line(m, "angle feedback missing or on a different master from the drive");
            return false;
        }
        rings[e->slave_index] = true;
        grouped = true;
    }
    if (grouped) {
        if (m.period_us() != motion::Kernel::DEFAULT_PERIOD_US) {
            log_line(m, "rotary bus and motion periods differ");
            return false;
        }
        for (size_t b = 0; b < topology.binding_count(); ++b) {
            const auto* e = topology.binding(b);
            if (!e || e->master_id != m.id()) continue;
            if (e->role == machine::topology::Role::Servo && e->gantry_axis != 0xFF) {
                const auto* primary = topology.servo_binding_for_axis(e->gantry_axis);
                const auto* link = motion::g_motion.gantry_of(e->axis_index);
                if (!primary || primary->master_id != m.id() || primary->channel != e->channel ||
                    primary->axis_index == e->axis_index || primary->units_per_rev != e->units_per_rev ||
                    primary->per_turns != e->per_turns || !link || link->primary_axis != e->gantry_axis ||
                    link->secondary_axis != e->axis_index || link->ratio_num != link->ratio_den ||
                    (e->max_skew && link->max_skew != static_cast<int32_t>(e->max_skew))) {
                    log_line(m, "gantry pairing, scale or skew limit invalid - refusing SafeOp");
                    return false;
                }
            }
            if (e->slave_index >= n || !m.slave(e->slave_index).station_addr) {
                log_line(m, "incomplete physical motion bus");
                return false;
            }
        }
    }
#endif
    bool all_ok = true;
    for (size_t i = 0; i < n; ++i) {
        auto& slave = m.slave(i);
        const uint16_t station = slave.station_addr;
        if (station == 0) continue;
        // --- 1.3 identity probe (unconstrained — discover vid/pid) ----------
        // Read 0x1018:1..4 without expectations; match the result against
        // the TSV device DB. This replaces the old hard-coded "everyone is
        // the first DB entry" assumption and is what lets mixed topologies
        // (ClearPath + EK1100 + EL5042) come up cleanly.
        uint32_t vid = 0, pid = 0, rev = 0, ser = 0;
        bool id_ok = m.probe_slave_identity(
            station, 0, 0, 0, &vid, &pid, &rev, &ser);
        if (!id_ok) {
            // Beckhoff terminals answer at another address, and which one it is cannot
            // be known before it has said who it is.
            const uint16_t usual = slave.sm1_mbox_in_addr;
            slave.sm1_mbox_in_addr = 0x1080u;
            id_ok = m.probe_slave_identity(station, 0, 0, 0, &vid, &pid, &rev, &ser);
            if (!id_ok) slave.sm1_mbox_in_addr = usual;
        }
        slave.observed_vid = vid;
        slave.observed_pid = pid;
        slave.observed_rev = rev;
        slave.vendor_id    = vid;
        slave.product_code = pid;

        if (!id_ok) {
            if (must_identify(m, i)) {
                slave.identity_mismatch = true;
                all_ok = false;
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x does not say what it is, and the topology has a drive, "
                    "encoder or analog terminal here\n",
                    prefix, (unsigned)station);
                log(buf);
                continue;
            }
            const devices::DeviceEntry* guessed = claim_nomailbox_device(claimed_db);
            if (!guessed) {
                slave.identity_mismatch = true;
                all_ok = false;
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x identity upload FAILED and no "
                    "fixed-PDO no-mailbox DB candidate remained\n",
                    prefix, (unsigned)station);
                log(buf);
                continue;
            }

            slave.identity_mismatch = false;
            slave.observed_vid = guessed->id.vid;
            slave.observed_pid = guessed->id.pid;
            slave.observed_rev = 0;
            slave.vendor_id    = guessed->id.vid;
            slave.product_code = guessed->id.pid;
            install_generic_pdo_sizes(*guessed, slave);

            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: no mailbox identity; assuming %s "
                "(fixed PDO, discovery-order fallback)\n",
                prefix, (unsigned)station, guessed->name);
            log(buf);

            if (guessed->type == devices::DeviceType::Coupler) {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x: coupler — no SDO/PDO/DC config needed\n",
                    prefix, (unsigned)station);
                log(buf);
                continue;
            }
            if (guessed->type == devices::DeviceType::DigitalInput ||
                guessed->type == devices::DeviceType::DigitalOutput) {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x: %s (no-mailbox I/O) — fixed PDO layout\n",
                    prefix, (unsigned)station, guessed->name);
                log(buf);
                continue;
            }
        }

        // Device-DB lookup by {vid, pid}. An EK1100 entry is legitimate —
        // couplers show up on the segment, walk the ESM, and carry frames
        // for downstream slaves; they just have no SDOs for us to push.
        const devices::DeviceEntry* dev =
            devices::g_device_db.find({ vid, pid });
        if (!dev) {
            slave.identity_mismatch = true;
            all_ok = false;
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x UNKNOWN (vid=0x%08lx pid=0x%08lx) — "
                "not in device DB\n",
                prefix,
                (unsigned)station,
                (unsigned long)vid, (unsigned long)pid);
            log(buf);
            continue;
        }
        slave.identity_mismatch = false;
        const bool servo_slot = grouped && topology.servo_binding_for_slave(static_cast<uint8_t>(m.id()), i);
        if (grouped && ((dev->type == devices::DeviceType::Servo) != servo_slot ||
            (rings[i] && (dev->type != devices::DeviceType::EncoderInput ||
                          vid != 2 || pid != 0x13B23052u || rev < 0x00100000u)))) {
            slave.identity_mismatch = true;
            log_line(m, "wrong device at a motion or EL5042 slot");
            all_ok = false;
            continue;
        }
        // Per-vendor SM1 Mailbox-In offset: Beckhoff CoE terminals (EL5042,
        // EL3162, EL72xx) place SM1 at 0x1080; ClearPath-EC uses 0x1400.
        slave.sm1_mbox_in_addr = (vid == 0x00000002u) ? 0x1080u : 0x1400u;
        install_generic_pdo_sizes(*dev, slave);
        {
            const size_t dbi = find_device_index(dev);
            if (dbi < claimed_db.size()) claimed_db[dbi] = true;
        }

        kernel::util::k_snprintf(buf, sizeof(buf),
            "%sslave 0x%04x = %s (vid=0x%08lx pid=0x%08lx rev=0x%08lx)\n",
            prefix, (unsigned)station, dev->name,
            (unsigned long)vid, (unsigned long)pid, (unsigned long)rev);
        log(buf);

        // ClearPath-EC ESI ships a deprecated CoE Rev 1 entry; refuse rev < 2
        // so Rev 2 PDO maps are never silently misapplied.
        if (vid == 0x00000C96u && pid == 0x00000001u && rev < 2u) {
            slave.identity_mismatch = true;
            all_ok = false;
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: ClearPath-EC CoE Rev %lu unsupported (need >= 2)\n",
                prefix, (unsigned)station, (unsigned long)rev);
            log(buf);
            continue;
        }

        // Enforce device cycle_min_us and cycle_quant_us from TSV.
        if ((dev->cycle_min_us > 0 && m.period_us() < dev->cycle_min_us) ||
            (dev->cycle_quant_us > 0 && (m.period_us() % dev->cycle_quant_us) != 0)) {
            all_ok = false;
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x (%s): master cycle %uus violates device spec (min=%uu quant=%uu)\n",
                prefix, (unsigned)station, dev->name,
                (unsigned)m.period_us(), (unsigned)dev->cycle_min_us, (unsigned)dev->cycle_quant_us);
            log(buf);
            continue;
        }

        // Couplers (EK1100/EK1110/...) carry no mailbox so SDO / PDO /
        // DC-sync configuration is all skipped. They just need to walk the
        // ESM; the FSM already handles that via the broadcast AL_CTRL
        // path, no per-slave action required here. (Task 7.1.)
        if (dev->type == devices::DeviceType::Coupler) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: coupler — no SDO/PDO/DC config needed\n",
                prefix, (unsigned)station);
            log(buf);
            continue;
        }

        // Digital I/O terminals (EL1809 / EL2809 and similar) typically
        // have a Fixed PDO layout and NO mailbox — their ESI SyncManager
        // declares only the process-data SM, so CoE SDO is unavailable.
        // bus_config treats them the same as couplers from the SDO
        // standpoint; pack/unpack of the process image goes via
        // PdoLayout / cycle_lrw. DC is irrelevant — these terminals
        // are DC-less in their standard variants.
        if (dev->type == devices::DeviceType::DigitalInput ||
            dev->type == devices::DeviceType::DigitalOutput) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: %s (no-mailbox I/O) — fixed PDO layout\n",
                prefix, (unsigned)station, dev->name);
            log(buf);
            continue;
        }

        // Pin the matching device entry into a local for the tail of the
        // loop; keep `expected` naming for backward diff-readability.
        const devices::DeviceEntry* expected = dev;

        // Servo-only: push encoder resolution into the matching motion axis.
        // EncoderInput terminals (EL5042) don't carry 0x608F — the
        // per-channel bit width is in 0x8008/0x8018 instead, handled by
        // the sdo_init block below.
        if (expected->type == devices::DeviceType::Servo) {
            const int axis_idx = machine::topology::g_service.axis_for_slave(
                static_cast<uint8_t>(m.id()), i);
            const auto* binding = machine::topology::g_service.servo_binding_for_slave(
                static_cast<uint8_t>(m.id()), i);
            uint32_t inc = 0, revs = 0, cpr = 0;
            const bool have_cpr =
                m.probe_encoder_resolution(station, &inc, &revs, &cpr) && cpr > 0;
            if (binding && binding->units_per_rev != 0) {
                if (!have_cpr) {
                    // Without it every move would have the wrong length.
                    all_ok = false;
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "%sslave 0x%04x: encoder resolution unreadable, cannot scale — refusing SafeOp\n",
                        prefix, (unsigned)station);
                    log(buf);
                    continue;
                }
                if (!slave.drive.set_scale(cpr, binding->units_per_rev, binding->per_turns)) {
                    all_ok = false;
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "%sslave 0x%04x: %lu counts in %lu turns are too many to scale — refusing SafeOp\n",
                        prefix, (unsigned)station, (unsigned long)cpr, (unsigned long)binding->per_turns);
                    log(buf);
                    continue;
                }
                char turns[24] = "rev";
                if (binding->per_turns != 1) {
                    kernel::util::k_snprintf(turns, sizeof(turns), "%lu revs", (unsigned long)binding->per_turns);
                }
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x: %lu drive counts = %lu motion units per %s\n",
                    prefix, (unsigned)station, (unsigned long)slave.drive.encoder_per_rev,
                    (unsigned long)binding->units_per_rev, turns);
                log(buf);
            }
            if (axis_idx >= 0) {
                (void)machine::wiring::hook_servo_axis(
                    m, i, static_cast<size_t>(axis_idx), expected);
            }
            if (have_cpr) {
                if (axis_idx >= 0 && static_cast<size_t>(axis_idx) < motion::MAX_AXES) {
                    motion::g_motion.set_encoder_resolution(static_cast<size_t>(axis_idx), cpr);
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "%sslave 0x%04x: encoder cpr=%lu → axis %d\n",
                        prefix, (unsigned)station, (unsigned long)cpr, axis_idx);
                } else {
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "%sslave 0x%04x: encoder cpr=%lu (servo unbound in topology)\n",
                        prefix, (unsigned)station, (unsigned long)cpr);
                }
                log(buf);
            } else if (axis_idx < 0) {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x: servo discovered but no topology axis binding\n",
                    prefix, (unsigned)station);
                log(buf);
            }
        }

        // PLAN 7.2: refuse EL5042 / EncoderInput if mutually exclusive TxPDO
        // variants (0x1A00 & 0x1A02 or 0x1A01 & 0x1A03) are both assigned.
        if (expected->type == devices::DeviceType::EncoderInput &&
            !validate_device_txpdo_exclusions(expected->id)) {
            all_ok = false;
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x (%s): mutually exclusive TxPDO assignment detected — refusing SafeOp\n",
                prefix, (unsigned)station, expected->name);
            log(buf);
            continue;
        }

        if (rings[i] && (slave.pdo_layout.tx_size_bytes != 20 || !rotary::standard_pair(m, station))) {
            log_line(m, "EL5042 requires CH1 + CH2 Standard TxPDOs in order");
            all_ok = false;
            continue;
        }

        // Phase 4 + 7.2: push TSV sdo_init block. For servos this carries
        // 0x605E / 0x6065 / 0x231A / 0x2170 / 0x60C2. For EL5042 it carries
        // 0x8008 / 0x8018 (BiSS-C clock + bit counts) + PDO assignment.
        const SdoResult init = configure_from_db(m, station, expected->id);
        size_t inits = init.written;
        if (!init.ok) {
            log_unset(prefix, station, init);
            all_ok = false;
            continue;
        }
        // An encoder that gives an axis its angle: the topology says how many bits it
        // sends (the ESI cannot know), 0x80n8:15 (of turns) and :16 (within a turn).
        // Mind the neighbours: 0x8008:12 is the voltage of the encoders.
        if (vid == 0x00000002u && pid == 0x13B23052u && slave.pdo_layout.tx_size_bytes == 20) {
            slave.is_encoder = true;
            for (size_t b = 0; b < machine::topology::g_service.binding_count(); ++b) {
                const auto* e = machine::topology::g_service.binding(b);
                if (!e || !e->used || e->role != machine::topology::Role::Encoder || e->encoder_bits == 0 ||
                    e->master_id != m.id() || e->slave_index != i) continue;
                const uint16_t block = static_cast<uint16_t>(0x8008u + 0x10u * (e->encoder_input - 1u));
                const uint8_t none = 0, bits = e->encoder_bits;
                bool told = true;
                for (const auto [sub, value] : {std::pair<uint8_t, const uint8_t*>{0x15, &none}, {0x16, &bits}}) {
                    uint8_t back[4] = {}, got = 0;
                    told = m.download_sdo(station, block, sub, value, 1) &&
                           m.upload_sdo(station, block, sub, back, &got, 250000) && got >= 1 && back[0] == *value && told;
                    ++inits;
                }
                if (!told) {
                    all_ok = false;
                    log_line(m, "the encoder terminal did not take the number of bits");
                }
            }
        }
        kernel::util::k_snprintf(buf, sizeof(buf),
            "%sslave 0x%04x: %zu settings from the DB confirmed\n",
            prefix, (unsigned)station, inits);
        log(buf);

        // Couple 0x60C2 (Interpolation Time Period) dynamically to Master::period_us()
        // so 250 us, 500 us (0.5 ms), 1000 us, etc. stay in lockstep with the slave
        // regardless of the static TSV default.
        if (expected->type == devices::DeviceType::Servo) {
            const SdoResult itp = push_interpolation_time_period(m, station, m.period_us());
            if (!itp.ok) {
                log_unset(prefix, station, itp);
                all_ok = false;
                continue;
            }
        }

        // --- 1.1 PDO map dispatch (servo-only) ------------------------------
        const SdoResult pdo_map = (expected->type == devices::DeviceType::Servo)
            ? configure_cia402_axis_for_mode(m, station, expected->id,
                                             cia402::Mode::CyclicSyncPosition)
            : SdoResult{};
        const size_t downloads = pdo_map.written;
        if (!pdo_map.ok) {
            log_unset(prefix, station, pdo_map);
            all_ok = false;
            continue;
        }
        if (expected->type == devices::DeviceType::Servo) {
            PdoLayout layout;
            if (compute_pdo_layout(expected->id, cia402::Mode::CyclicSyncPosition, layout)) {
                slave.pdo_layout = layout;
            }

            // Verify CiA-402 0x60C2 (Interpolation Time Period) against the
            // master cycle.
            uint8_t v_buf[4]   = {};
            uint8_t e_buf[4]   = {};
            uint8_t v_bytes    = 0;
            uint8_t e_bytes    = 0;
            uint32_t v_abort   = 0;
            uint32_t e_abort   = 0;
            bool got_v = false, got_e = false;   // an answer can get lost
            for (int t = 0; !got_v && t < 3; ++t) got_v = m.upload_sdo(station, 0x60C2, 1, v_buf, &v_bytes, 250000, &v_abort);
            for (int t = 0; !got_e && t < 3; ++t) got_e = m.upload_sdo(station, 0x60C2, 2, e_buf, &e_bytes, 250000, &e_abort);
            if (!got_v || !got_e || v_bytes < 1 || e_bytes < 1) {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x: 0x60C2 readback FAILED (cannot verify cycle time)\n",
                    prefix, (unsigned)station);
                log(buf);
                all_ok = false;
            } else {
                const uint8_t value = v_buf[0];
                const int8_t  expn  = static_cast<int8_t>(e_buf[0]);
                const uint64_t slave_period_us = decode_interpolation_period_us(value, expn);
                if (slave_period_us != m.period_us()) {
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "%sslave 0x%04x: 0x60C2 MISMATCH — slave=%lluus master=%uus "
                        "(value=%u expn=%d)\n",
                        prefix, (unsigned)station,
                        (unsigned long long)slave_period_us, (unsigned)m.period_us(),
                        (unsigned)value, (int)expn);
                    log(buf);
                    all_ok = false;
                } else {
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "%sslave 0x%04x: 0x60C2 verified = %uus (%u*10^%d)\n",
                        prefix, (unsigned)station, (unsigned)slave_period_us,
                        (unsigned)value, (int)expn);
                    log(buf);
                }
            }

            // PLAN 4.3 — read 0x2170 (Delay Disable Time, ms) and wire into
            // the bound motion axis's brake engage_delay_us when non-zero.
            {
                uint8_t b_buf[4] = {};
                uint8_t b_bytes  = 0;
                if (m.upload_sdo(station, 0x2170, 0, b_buf, &b_bytes, 250000) && b_bytes >= 2) {
                    const uint16_t delay_ms = static_cast<uint16_t>(b_buf[0]) |
                                              (static_cast<uint16_t>(b_buf[1]) << 8);
                    const int axis_idx = machine::topology::g_service.axis_for_slave(
                        static_cast<uint8_t>(m.id()), i);
                    if (delay_ms > 0 && axis_idx >= 0 &&
                        static_cast<size_t>(axis_idx) < motion::MAX_AXES) {
                        motion::g_motion.axis(static_cast<size_t>(axis_idx)).brake.engage_delay_us =
                            static_cast<uint32_t>(delay_ms) * 1000u;
                    }
                }
            }
        }
        if (downloads == 0) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: no CSP PDO map entries in DB — "
                "skipping PDO configure\n",
                prefix, (unsigned)station);
            log(buf);
        }

        // Arm ESC SyncManager watchdog (100 ms default) for CoE slaves so a
        // cut EtherCAT cable forces the slave into SafeOp/fault safely.
        {
            const size_t wd_sent = m.configure_sm_watchdog(station, 100);
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: SM watchdog 100ms (%zu/3 FPWRs)\n",
                prefix, (unsigned)station, wd_sent);
            log(buf);
            if (wd_sent < 3) {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x would not stop by itself if the cable is cut — refusing SafeOp\n",
                    prefix, (unsigned)station);
                log(buf);
                all_ok = false;
            }
        }

        // --- Phase 3.2/3.3/3.4: Distributed Clocks ---------------------------
        // Cycle time = master period. Dynamically upload 0x1C32:06 (RxPDO
        // calc+copy time, or 0x1C33:06 for input-only EncoderInput) and compute
        // shift_ns = calc_copy_ns + 10 us margin (fallback 15 us if unreadable).
        // PLAN 3.2 strict gate: for sub-1ms cycles, refuse SafeOp if a Servo
        // lacks DC-Sync support or DC SYNC0 programming fails.
        if (servo_slot || rings[i]) {
            uint32_t minimum = 0, calc_copy = 0;
            const bool ok = expected->dc_assign_activate == 0x0300 &&
                rotary::measure(m, station, rings[i], minimum, calc_copy) &&
                timing.include(minimum, calc_copy);
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: %s min=%u ns calc+copy=%u ns cycle=%u ns %s\n",
                prefix, (unsigned)station, rings[i] ? "EL5042 1C33" : "drive 1C32",
                (unsigned)minimum, (unsigned)calc_copy, (unsigned)timing.cycle_ns,
                ok ? "timing OK" : "DC or timing unverified - refusing SafeOp");
            log(buf);
            if (!ok) all_ok = false;
            else dc_group[i] = expected->dc_assign_activate;
        } else if (expected->dc_assign_activate != 0) {
            const uint32_t cycle_ns = m.period_us() * 1000u;
            uint32_t calc_copy_ns = 15000u;
            bool calc_measured = false;
            {
                const uint16_t sm_param_idx =
                    (expected->type == devices::DeviceType::EncoderInput) ? 0x1C33u : 0x1C32u;
                uint8_t cc_buf[4] = {};
                uint8_t cc_bytes  = 0;
                if (m.upload_sdo(station, sm_param_idx, 0x06, cc_buf, &cc_bytes, 250000) &&
                    cc_bytes >= 4) {
                    const uint32_t raw_cc =
                        static_cast<uint32_t>(cc_buf[0]) |
                        (static_cast<uint32_t>(cc_buf[1]) << 8) |
                        (static_cast<uint32_t>(cc_buf[2]) << 16) |
                        (static_cast<uint32_t>(cc_buf[3]) << 24);
                    if (raw_cc > 0 && raw_cc <= cycle_ns / 2u) {
                        calc_copy_ns = raw_cc;
                        calc_measured = true;
                    }
                }
            }
            const uint32_t shift_ns = calc_copy_ns + 10000u; // calc+copy + 10 us margin
            const size_t dc_sent = m.configure_dc_sync0(
                station, expected->dc_assign_activate, cycle_ns, shift_ns);
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: DC SYNC0 cycle=%u ns shift=%u ns (%s=%u ns) "
                "act=0x%04x (%zu/4 FPWRs)\n",
                prefix,
                (unsigned)station,
                (unsigned)cycle_ns, (unsigned)shift_ns,
                calc_measured ? "0x1C32:6" : "fallback",
                (unsigned)calc_copy_ns,
                (unsigned)expected->dc_assign_activate,
                dc_sent);
            log(buf);
            if (dc_sent < 4 && m.period_us() < 1000u) {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "%sslave 0x%04x: DC SYNC0 arming incomplete (%zu/4) at <1ms cycle — refusing SafeOp\n",
                    prefix, (unsigned)station, dc_sent);
                log(buf);
                all_ok = false;
            }
        } else if (expected->type == devices::DeviceType::Servo && m.period_us() < 1000u) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: servo has no dc_assign at %uus (<1ms) — refusing SafeOp (PLAN 3.2)\n",
                prefix, (unsigned)station, (unsigned)m.period_us());
            log(buf);
            all_ok = false;
        } else {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: no dc_assign in DB — skipping DC-Sync\n",
                prefix, (unsigned)station);
            log(buf);
        }
    }

    // Task 8.1 — E-bus current budget. Sum the TSV-declared current draw
    // for every slave downstream of the first coupler (i.e. every
    // non-coupler slave in discovery order after one has appeared), and
    // refuse to bring the bus up if the draw exceeds 2000 mA. This
    // matches the Beckhoff EK1100 hard limit and is the single most
    // common reason a real multi-terminal bus fails at SafeOp. A bus
    // with no coupler (all servos, like today's fake_slave test) skips
    // the check entirely.
    {
        bool     coupler_seen = false;
        uint32_t downstream_ma = 0;
        for (size_t i = 0; i < n; ++i) {
            const auto& slave = m.slave(i);
            if (slave.station_addr == 0) continue;
            const auto* dev = devices::g_device_db.find({ slave.observed_vid,
                                                          slave.observed_pid });
            if (!dev) continue;
            if (dev->type == devices::DeviceType::Coupler) {
                coupler_seen = true;
                continue;
            }
            if (coupler_seen) downstream_ma += dev->ebus_current_ma;
        }
        if (downstream_ma > 2000) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sE-bus current budget EXCEEDED: %u mA > 2000 mA "
                "(gate stays closed)\n",
                prefix, (unsigned)downstream_ma);
            log(buf);
            all_ok = false;
        } else if (downstream_ma > 0) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sE-bus current budget OK: %u / 2000 mA downstream\n",
                prefix, (unsigned)downstream_ma);
            log(buf);
        }
    }

    // Phase C — total LRW process-image budget. With per-slave sizing, the
    // sum of every enrolled slave's max(rx_size, tx_size) must fit inside the
    // master's static pdo_buf_ (PDO_BUF_BYTES). Refuse to open the SafeOp
    // gate if the bus would overrun the buffer; bumping it requires changing
    // PDO_BUF_BYTES in master.hpp, which is a deliberate decision.
    {
        size_t total_bytes = 0;
        for (size_t i = 0; i < n; ++i) {
            const auto& slave = m.slave(i);
            if (slave.station_addr == 0) continue;
            const auto& lay = slave.pdo_layout;
            const uint8_t per = (lay.rx_size_bytes > lay.tx_size_bytes)
                ? lay.rx_size_bytes : lay.tx_size_bytes;
            total_bytes += per;
        }
        if (total_bytes > ethercat::PDO_BUF_BYTES) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sPDO buffer overflow: total=%zu B > PDO_BUF_BYTES=%zu — "
                "reduce slave count or extend PDO_BUF_BYTES (gate stays closed)\n",
                prefix, total_bytes, ethercat::PDO_BUF_BYTES);
            log(buf);
            all_ok = false;
        } else if (total_bytes > 0) {
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sPDO buffer usage: %zu / %zu B across %zu slave(s)\n",
                prefix, total_bytes, ethercat::PDO_BUF_BYTES, n);
            log(buf);
        }
    }

    // Arm as a group only after the slowest participant and bus budgets are known.
    if (grouped && all_ok) {
        for (size_t i = 0; i < n; ++i) {
            if (!dc_group[i]) continue;
            const auto station = m.slave(i).station_addr;
            const auto sent = m.configure_dc_sync0(station, dc_group[i], timing.cycle_ns, timing.shift_ns);
            kernel::util::k_snprintf(buf, sizeof(buf),
                "%sslave 0x%04x: grouped SYNC0 cycle=%u ns phase=%u ns (%zu/4 writes)\n",
                prefix, (unsigned)station, (unsigned)timing.cycle_ns, (unsigned)timing.shift_ns, sent);
            log(buf);
            if (sent != 4) { all_ok = false; break; }
        }
    }
    if (all_ok) {
        m.allow_safeop(true);
        log_line(m, "all slaves OK — gate opened, ESM may proceed to SafeOp");
        return true;
    }
    log_line(m, "one or more slaves failed bring-up check — gate stays closed");
    return false;
}

} // namespace

void bus_config_entry(void* arg) {
    auto& m = arg ? *static_cast<Master*>(arg) : g_master_a;

    // Wait for slaves, however late they are powered up; the gate stays closed
    // until then. Low priority, so an empty bus costs nothing but the wait.
    const uint64_t report_us = now_us() + 5'000'000ULL;   // 5 s
    bool reported = false;
    while (m.slave_count() == 0 || m.state() != State::PreOp) {
        if (!reported && now_us() >= report_us) {
            reported = true;
            log_line(m, "no slaves at PreOp yet; gate stays closed");
        }
        sleep_ms(10);
    }
    (void)configure_bus_at_preop(m);
}

} // namespace ethercat
