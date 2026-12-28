// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once

#include "core.hpp"

#include <cstddef>
#include <cstdint>

namespace config { struct Record; }

namespace machine::topology {

namespace detail {
void record_cb(const config::Record& rec, void* raw_ctx) noexcept;
}

enum class Role : uint8_t {
    Unknown = 0,
    Servo,
    Coupler,
    DigitalInput,
    DigitalOutput,
    AnalogInput,
    AnalogOutput,
    Encoder,
    Probe,
    Sensor,
};

struct Binding {
    bool used = false;
    Role role = Role::Unknown;
    uint8_t master_id = 0;
    uint8_t slave_index = 0;
    uint8_t axis_index = 0xFF;
    uint8_t channel = 0;
    // Motion units one turn of the servo makes, e.g. 50000 for a 5 mm pitch screw
    // at 10,000 units per mm. 0 = the drive counts in motion units (no scaling).
    uint32_t units_per_rev = 0;
    // The turns that units_per_rev is for, where one alone makes no whole number of
    // units: 28 pockets of three turns on a round of 360 degrees are 300000 per 7.
    // Rounded instead, the axis would creep with every round.
    uint32_t per_turns = 1;
    // Where G28 sends the axis, mm or degrees.
    bool has_home = false;
    float home = 0.0f;
    // Second motor of a gantry: the axis it follows, and how far apart the two
    // may get in motion units (0 = the motion kernel's default).
    uint8_t gantry_axis = 0xFF;
    uint32_t max_skew = 0;
    // A rotary axis that can also turn like a spindle: its top speed and how fast
    // it gets there, rpm and rpm per second. 0 = it is only positioned.
    uint32_t turn_rpm = 0;
    uint32_t turn_accel = 0;
    // A spindle that can be locked at this many positions per turn (M19).
    uint32_t orient_steps = 0;
    // role=encoder: an angle encoder on the axis itself, at input 1 or 2 of an EL5042.
    // It sends `encoder_bits` per turn, single turn, and may count the other way.
    uint8_t encoder_input = 0;
    uint8_t encoder_bits = 0;
    bool encoder_reversed = false;
    char name[24]{};
    char axis_name[8]{};
};

class Service {
public:
    static constexpr size_t MAX_BINDINGS = 64;

    bool load_tsv(const char* buf, size_t len) noexcept;
    size_t binding_count() const noexcept;
    const Binding* binding(size_t idx) const noexcept;
    bool has_servo_bindings() const noexcept;
    const Binding* servo_binding_for_axis(size_t axis_idx) const noexcept;
    const Binding* servo_binding_for_slave(uint8_t master_id, size_t slave_index) const noexcept;
    int axis_for_slave(uint8_t master_id, size_t slave_index) const noexcept;

private:
    friend void detail::record_cb(const config::Record& rec, void* raw_ctx) noexcept;
    void reset() noexcept;

    Binding bindings_[MAX_BINDINGS]{};
    size_t count_ = 0;
    mutable kernel::core::Spinlock lock_;
};

extern Service g_service;

} // namespace machine::topology
