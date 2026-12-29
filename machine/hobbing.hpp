// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once
#include "motion/motion.hpp"

namespace machine::hobbing {
// No operator, G-code or simulator switch can qualify a physical setup.
// Scope of the first article is one centred 4 mm blank, spur, single-start RH.
// Units are mm from the spindle gauge and mm in machine coordinates.
struct Qualification {
    bool spindle_released{}, arbor_retention_proven{}, fixture_sweep_proven{};
    bool feedback_timing_proven{}, stopping_proven{}, process_proven{};
    double tip_from_gauge{}, centre_from_tip{}, work_z{}, safe_z{};
    int rpm{}, spindle_trip_permille{}, table_trip_permille{};
    double rough{}, finish{}, phase_um{};
    constexpr bool valid() const noexcept {
        return spindle_released && arbor_retention_proven && fixture_sweep_proven &&
            feedback_timing_proven && stopping_proven && process_proven &&
            tip_from_gauge > centre_from_tip && centre_from_tip > 0 &&
            safe_z > work_z && rpm >= 60 && rpm <= 300 &&
            rough >= .05 && rough <= 1 && finish >= .05 && finish <= rough &&
            phase_um >= .5 && phase_um <= 10 &&
            spindle_trip_permille > 0 && spindle_trip_permille <= 1000 &&
            table_trip_permille > 0 && table_trip_permille <= 1000;
    }
};
inline constexpr Qualification setup{}; // No signed-off physical setup in this build.

inline const char* mapping(const motion::Axis* s, const motion::Axis* c) noexcept {
    if (!c || !c->drive) return "HOB HOLD - no rotating C table";
    if (!s || !s->drive || s == c || s->drive == c->drive) return "HOB HOLD - separate spindle required";
    if (!s->ring.fitted() || !c->ring.fitted() || s->ring.input == c->ring.input ||
        s->ring.bits != 26 || c->ring.bits != 26) return "HOB HOLD - two 26 bit rings required";
    if (!s->torque_known.load() || !c->torque_known.load()) return "HOB HOLD - S/C torque unavailable";
    if (!setup.valid()) return "HOB HOLD - hardware not qualified";
    return nullptr;
}
} // namespace machine::hobbing
