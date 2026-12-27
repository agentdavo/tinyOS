// SPDX-License-Identifier: MIT OR Apache-2.0

#include "motion_wiring.hpp"

#include "devices/device_db.hpp"
#include "ethercat/master.hpp"
#include "machine_registry.hpp"
#include "machine_topology.hpp"
#include "motion/motion.hpp"
#include "util.hpp"

#include <cstring>

namespace machine::wiring {

const devices::DeviceEntry* default_servo_device() noexcept {
    for (size_t i = 0; i < devices::g_device_db.device_count(); ++i) {
        const auto* dev = devices::g_device_db.at(i);
        if (dev && dev->type == devices::DeviceType::Servo) return dev;
    }
    return nullptr;
}

void resolve_servo_limits(const devices::DeviceEntry* dev,
                          int32_t& vmax,
                          int32_t& accel) noexcept {
    vmax = 0;
    accel = 0;
    if (!dev) dev = default_servo_device();
    if (!dev) return;

    uint64_t value = 0;
    if (devices::g_device_db.get_od_default(dev->id, 0x6081, 0, value)) {
        vmax = static_cast<int32_t>(value);
    }
    if (devices::g_device_db.get_od_default(dev->id, 0x6083, 0, value)) {
        accel = static_cast<int32_t>(value);
    }
}

bool hook_servo_axis(ethercat::Master& master,
                     size_t slave_index,
                     size_t axis_index,
                     const devices::DeviceEntry* dev) noexcept {
    if (axis_index >= motion::MAX_AXES || slave_index >= ethercat::MAX_SLAVES) return false;
    int32_t vmax = 0;
    int32_t accel = 0;
    resolve_servo_limits(dev, vmax, accel);
    auto& slave = master.slave(slave_index);
    auto& ax = motion::g_motion.axis(axis_index);
    // The device DB gives them in the drive's counts.
    vmax  = slave.drive.from_wire(vmax);
    accel = slave.drive.from_wire(accel);
    ax.hook_drive(&slave.drive, slave.station_addr, vmax, accel);
    // PLAN 4.3: propagate device-DB 0x2170 (Delay Disable Time, ms) into the
    // axis's BrakeConfig when the TSV carries a numeric default.
    const auto* eff_dev = dev ? dev : default_servo_device();
    if (eff_dev) {
        uint64_t delay_ms = 0;
        if (devices::g_device_db.get_od_default(eff_dev->id, 0x2170, 0, delay_ms) &&
            delay_ms > 0 && delay_ms <= 16383u) {
            ax.brake.engage_delay_us = static_cast<uint32_t>(delay_ms) * 1000u;
        }
    }
    if (const auto* b = machine::topology::g_service.servo_binding_for_axis(axis_index)) {
        ax.turn.max_rpm   = static_cast<int32_t>(b->turn_rpm);
        ax.turn.accel_rpm = static_cast<int32_t>(b->turn_accel);
        ax.turn.steps     = static_cast<uint16_t>(b->orient_steps);
        ax.turn.unit      = b->units_per_rev;
        ax.has_reference    = b->has_home;
        ax.reference_counts = static_cast<int32_t>(b->home * static_cast<float>(motion::COUNTS_PER_UNIT) + (b->home < 0.0f ? -0.5f : 0.5f));
    }
    return true;
}

bool hook_fake_loopback_axis(size_t axis_index,
                             kernel::hal::UARTDriverOps* uart) noexcept {
    if (axis_index >= motion::MAX_AXES) return false;
    if (ethercat::g_master_a.slave_count() == 0) {
        if (uart) uart->puts("[motion] fake loopback bind skipped: ec0 has 0 slaves\n");
        return false;
    }
    const auto* dev = default_servo_device();
    const bool ok = hook_servo_axis(ethercat::g_master_a, 0, axis_index, dev);
    if (uart && ok) {
        char buf[112];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "[motion] fake loopback bound: ec0[0] (0x%04x) -> axis %zu\n",
            static_cast<unsigned>(ethercat::g_master_a.slave(0).station_addr),
            axis_index);
        uart->puts(buf);
    }
    return ok;
}

size_t wire_motion_axes_from_topology(kernel::hal::UARTDriverOps* uart) noexcept {
    for (size_t axis = 0; axis < motion::MAX_AXES; ++axis) {
        motion::g_motion.axis(axis).hook_drive(nullptr, 0, 0, 0);
    }

    const auto* default_dev = default_servo_device();
    int32_t vmax = 0;
    int32_t accel = 0;
    resolve_servo_limits(default_dev, vmax, accel);

    if (uart) {
        char buf[112];
        kernel::util::k_snprintf(
            buf, sizeof(buf),
            "[motion] default servo limits: vmax=%ld accel=%ld (0=compiled-default)\n",
            static_cast<long>(vmax), static_cast<long>(accel));
        uart->puts(buf);
    }

    size_t wired = 0;
    size_t skipped_missing_slave = 0;
    for (size_t i = 0; i < machine::topology::g_service.binding_count(); ++i) {
        const auto* binding = machine::topology::g_service.binding(i);
        if (!binding || !binding->used || binding->role != machine::topology::Role::Servo) continue;
        ethercat::Master& master = (binding->master_id == 0) ? ethercat::g_master_a : ethercat::g_master_b;
        // A Servo binding pointing at a slave that hasn't shown up on the
        // bus (slave_count() not advanced past it) used to silently hook
        // against an empty SlaveInfo, leaving the axis motionless with no
        // hint why. Surface it as a UART warning at boot — caller can
        // either fix the topology TSV or wait for the slave to enumerate.
        if (binding->slave_index >= master.slave_count()) {
            ++skipped_missing_slave;
            if (uart) {
                char buf[160];
                kernel::util::k_snprintf(
                    buf, sizeof(buf),
                    "[motion] WARN: axis %u bound to master=%u slave=%u not on bus (slave_count=%zu) — axis will be inert\n",
                    static_cast<unsigned>(binding->axis_index),
                    static_cast<unsigned>(binding->master_id),
                    static_cast<unsigned>(binding->slave_index),
                    master.slave_count());
                uart->puts(buf);
            }
            continue;
        }
        if (hook_servo_axis(master, binding->slave_index, binding->axis_index, default_dev)) {
            ++wired;
        }
    }

    for (size_t i = 0; i < machine::topology::g_service.binding_count(); ++i) {
        const auto* b = machine::topology::g_service.binding(i);
        if (!b || !b->used || b->role != machine::topology::Role::Encoder || b->encoder_bits == 0 ||
            b->axis_index >= motion::MAX_AXES || b->slave_index >= ethercat::MAX_SLAVES) continue;
        auto& master = b->master_id == 0 ? ethercat::g_master_a : ethercat::g_master_b;
        motion::g_motion.axis(b->axis_index).ring.attach(&master.slave(b->slave_index).encoder[b->encoder_input - 1],
                                                         b->encoder_bits, b->encoder_reversed);
    }

    // Both motors of a gantry, before either can be switched on.
    for (size_t i = 0; i < machine::topology::g_service.binding_count(); ++i) {
        const auto* b = machine::topology::g_service.binding(i);
        if (!b || !b->used || b->role != machine::topology::Role::Servo || b->gantry_axis == 0xFF) continue;
        if (motion::g_motion.gantry_of(b->axis_index)) continue;
        const int slot = motion::g_motion.engage_gantry_absolute(
            b->gantry_axis, b->axis_index, static_cast<int32_t>(b->max_skew));
        if (uart) {
            char buf[96];
            kernel::util::k_snprintf(buf, sizeof(buf), "[motion] gantry: axis %u follows axis %u%s\n",
                                     static_cast<unsigned>(b->axis_index),
                                     static_cast<unsigned>(b->gantry_axis), slot < 0 ? " FAILED" : "");
            uart->puts(buf);
        }
    }

    if (uart) {
        char buf[160];
        kernel::util::k_snprintf(
            buf, sizeof(buf),
            "[motion] topology servo bindings applied: %zu wired, %zu skipped (slave not on bus)\n",
            wired, skipped_missing_slave);
        uart->puts(buf);
    }
    return wired;
}

bool wire_mpg(uint8_t master_id,
              uint16_t slave_index,
              uint8_t byte_offset,
              uint8_t counts_per_detent,
              kernel::hal::UARTDriverOps* uart) noexcept {
    if (master_id > 1 || slave_index >= ethercat::MAX_SLAVES) return false;
    if (counts_per_detent == 0) counts_per_detent = 4;
    motion::g_motion.wire_mpg_source(master_id, slave_index, byte_offset,
                                     counts_per_detent);
    if (uart) {
        char buf[112];
        kernel::util::k_snprintf(
            buf, sizeof(buf),
            "[motion] mpg bound: master=%u slave=%u off=%u cpd=%u\n",
            (unsigned)master_id, (unsigned)slave_index,
            (unsigned)byte_offset, (unsigned)counts_per_detent);
        uart->puts(buf);
    }
    return true;
}

bool wire_mpg_from_signal(const char* signal_name,
                          kernel::hal::UARTDriverOps* uart) noexcept {
    const char* want = (signal_name && *signal_name) ? signal_name : "mpg_handwheel";
    for (size_t i = 0; i < machine::g_registry.signal_binding_count(); ++i) {
        const auto* b = machine::g_registry.signal_binding(i);
        if (!b || !b->used) continue;
        if (b->source != machine::Registry::SignalSource::EcTxS32) continue;
        if (std::strncmp(b->name, want, machine::Registry::MAX_NAME_LEN) != 0) continue;
        // The TSV `offset` field carries a *bit* offset for tx_s32 (see
        // machine_registry::read_process_bits); MPG only supports byte-
        // aligned encoder slots, so reject misalignment loudly here
        // rather than silently producing rotated counters at runtime.
        if ((b->offset & 7u) != 0) {
            if (uart) uart->puts("[motion] mpg signal offset is not byte-aligned\n");
            return false;
        }
        const uint8_t byte_off = static_cast<uint8_t>(b->offset / 8u);
        return wire_mpg(b->master, b->slave, byte_off, /*counts_per_detent=*/4, uart);
    }
    if (uart) {
        char buf[112];
        kernel::util::k_snprintf(buf, sizeof(buf),
            "[motion] no ec.tx_s32 signal named '%s' found\n", want);
        uart->puts(buf);
    }
    return false;
}

} // namespace machine::wiring
