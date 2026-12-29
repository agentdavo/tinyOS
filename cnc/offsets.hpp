// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once

#include "../core.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

namespace cnc::offsets {

constexpr size_t WORK_OFFSET_COUNT = 6;
constexpr size_t TOOL_OFFSET_COUNT = 32;
constexpr size_t AXIS_COUNT = 6;              // X Y Z A B C

struct OffsetVector {
    float axis[AXIS_COUNT]{};
};

struct WorkOffset {
    const char* name = "G54";
    OffsetVector value{};
};

// Master: a pin of known length and diameter, to calibrate the tool setter with.
enum class ToolKind : uint8_t { Mill = 0, Drill, Turn, Probe, Skive, Master, Hob };

struct ToolOffset {
    uint32_t tool = 0;
    ToolKind kind = ToolKind::Mill;
    bool measured = false;      // by the tool setter, not typed in
    // Turning tool: `length_x` is the reach, from the spindle axis to the cutting
    // edge, and this is the spindle angle at which it cuts. G43 turns the reach
    // with the spindle. At 0 the edge points to +X, at 90 degrees to -Y.
    int32_t angle_mdeg = 0;
    char insert = 0;            // its insert's letter in ISO 1832
    // What was put in the pocket: machine::toollibrary, -1 = entered by hand, and
    // the extension under it, mm.
    int16_t library = -1;
    uint8_t ext = 0;
    // Skiving cutter: teeth, helix in degrees (right-handed is positive), normal module.
    uint16_t teeth = 0;
    float helix = 0.0f;
    float module = 0.0f;
    char name[24]{};
    // Tool-length vector in user units. `length` (= length_z) remains the
    // common case — a straight tool sticking out in +Z. length_x / length_y
    // exist so 5-axis head/tail kinematics or angled spindles can express
    // the tool tip's offset from the spindle reference frame as a full
    // vector, applied per-axis by the interpreter under G43.
    float length = 0.0f;        // legacy alias for length_z
    float length_x = 0.0f;
    float length_y = 0.0f;
    float radius = 0.0f;
    // How much shorter it has become since it was set, as M37 P5 found out. `length`
    // is always what the tool measures now, so nothing else has to add this.
    float wear = 0.0f;
    float corner = 0.0f;        // end radius of a cutter: 0 = sharp, `radius` = a ball
    // Grooving insert (G): its width. Threading insert (E): how high its point is
    // above its lowest one.
    float width = 0.0f;
    // Its life: seconds it has cut, and the hours after which it is to be changed, 0 = never.
    // With `side_um` and `length_um` it is taken to wear evenly: that much in `limit_h` hours,
    // counted from when the size was last set. `aged_...` is the part that is already in
    // `length` and in `radius` (the reach of a turning tool), so nobody has to add it.
    uint32_t used_s = 0;
    uint16_t limit_h = 0;
    int16_t  side_um = 0, length_um = 0;
    float    aged_side = 0.0f, aged_length = 0.0f;
    uint32_t side_at_s = 0, length_at_s = 0;

    bool due() const noexcept { return limit_h != 0 && used_s >= limit_h * 3600u; }
    uint32_t percent() const noexcept { return limit_h == 0 ? 0 : static_cast<uint32_t>(static_cast<uint64_t>(used_s) * 100u / (limit_h * 3600u)); }
};

class Service {
public:
    Service();

    const std::array<WorkOffset, WORK_OFFSET_COUNT>& work_offsets() const noexcept { return work_offsets_; }
    const std::array<ToolOffset, TOOL_OFFSET_COUNT>& tool_offsets() const noexcept { return tool_offsets_; }
    size_t active_work() const noexcept { return active_work_; }
    size_t active_tool() const noexcept { return active_tool_; }

    bool select_work(size_t idx) noexcept;
    bool select_tool(size_t idx) noexcept;
    bool set_work_axis(size_t idx, size_t axis, float value) noexcept;
    // Moves all work offsets together.
    const OffsetVector& external() const noexcept { return external_; }
    bool set_external_axis(size_t axis, float value) noexcept;
    // Where the zero of a work offset is, with the external one.
    float zero(size_t idx, size_t axis) const noexcept { return work_offsets_[idx].value.axis[axis] + external_.axis[axis]; }
    // A new size, typed or measured, is what the tool has now: its wear counts from here.
    bool set_tool_value(size_t idx, float length, float radius, float wear) noexcept;
    // Set the tool-length vector (X/Y/Z) directly. Used by 5-axis TCP setups
    // where length_x and length_y aren't zero. The legacy set_tool_value
    // path leaves length_x / length_y unchanged so existing 3-axis flows
    // are unaffected.
    bool set_tool_length_vec(size_t idx, float length_x, float length_y,
                             float length_z) noexcept;
    bool set_tool_kind(size_t idx, ToolKind kind, int32_t angle_mdeg, const char* name = nullptr) noexcept;
    bool set_tool_teeth(size_t idx, uint16_t teeth, float helix, float module) noexcept;
    bool set_tool_library(size_t idx, int16_t item, uint8_t ext, char insert) noexcept;
    bool set_tool_shape(size_t idx, float corner, float width) noexcept;
    bool set_tool_measured(size_t idx, bool measured) noexcept;
    bool set_tool_life(size_t idx, uint16_t limit_h, int16_t side_um, int16_t length_um) noexcept;
    bool set_tool_used(size_t idx, uint32_t used_s) noexcept;
    // What the wear so far has already taken off, and when each size was set: for a saved setup.
    bool set_tool_aged(size_t idx, float side, float length, uint32_t side_at_s, uint32_t length_at_s) noexcept;
    // Takes the wear since the last time off the sizes, in whole micrometres. True if one
    // changed. Never while the tool cuts: it would leave a step.
    bool age_tool(size_t idx) noexcept;
    // A new edge: the hours start again, at the size without the wear.
    bool renew_tool(size_t idx) noexcept;

private:
    std::array<WorkOffset, WORK_OFFSET_COUNT> work_offsets_{};
    std::array<ToolOffset, TOOL_OFFSET_COUNT> tool_offsets_{};
    OffsetVector external_{};
    size_t active_work_ = 0;
    size_t active_tool_ = 0;
    mutable kernel::core::Spinlock lock_;
};

extern Service g_service;

} // namespace cnc::offsets
