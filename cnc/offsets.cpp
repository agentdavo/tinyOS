// SPDX-License-Identifier: MIT OR Apache-2.0

#include "offsets.hpp"

#include "../util.hpp"

namespace cnc::offsets {

Service g_service;

Service::Service() {
    static constexpr const char* kNames[WORK_OFFSET_COUNT] = {"G54", "G55", "G56", "G57", "G58", "G59"};
    for (size_t i = 0; i < WORK_OFFSET_COUNT; ++i) {
        work_offsets_[i].name = kNames[i];
        work_offsets_[i].value.axis[0] = static_cast<float>(i) * 12.5f;
        work_offsets_[i].value.axis[1] = static_cast<float>(i) * 3.0f;
    }
    for (size_t i = 0; i < TOOL_OFFSET_COUNT; ++i) {
        tool_offsets_[i].tool = static_cast<uint32_t>(i + 1);
        tool_offsets_[i].length = 25.0f + static_cast<float>(i) * 2.5f;
        tool_offsets_[i].radius = (i % 4 == 0) ? 6.0f : 3.0f;
        tool_offsets_[i].wear = 0.0f;
    }
}

bool Service::select_work(size_t idx) noexcept {
    if (idx >= WORK_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    active_work_ = idx;
    return true;
}

bool Service::select_tool(size_t idx) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    active_tool_ = idx;
    return true;
}

bool Service::set_work_axis(size_t idx, size_t axis, float value) noexcept {
    if (idx >= WORK_OFFSET_COUNT || axis >= AXIS_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    work_offsets_[idx].value.axis[axis] = value;
    return true;
}

bool Service::set_external_axis(size_t axis, float value) noexcept {
    if (axis >= AXIS_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    external_.axis[axis] = value;
    return true;
}

bool Service::set_tool_value(size_t idx, float length, float radius, float wear) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    tool_offsets_[idx].length = length;
    tool_offsets_[idx].radius = radius;
    tool_offsets_[idx].wear = wear;
    return true;
}

bool Service::set_tool_length_vec(size_t idx, float length_x, float length_y,
                                  float length_z) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    tool_offsets_[idx].length_x = length_x;
    tool_offsets_[idx].length_y = length_y;
    tool_offsets_[idx].length   = length_z;
    return true;
}

bool Service::set_tool_kind(size_t idx, ToolKind kind, int32_t angle_mdeg, const char* name) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    t.kind = kind;
    t.angle_mdeg = angle_mdeg;
    if (name) kernel::util::safe_strcpy(t.name, name, sizeof(t.name));
    return true;
}

bool Service::set_tool_teeth(size_t idx, uint16_t teeth, float helix, float module) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    t.teeth = teeth;
    t.helix = helix;
    t.module = module;
    return true;
}

bool Service::set_tool_library(size_t idx, int16_t item, uint8_t ext, char insert) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    t.library = item;
    t.ext = ext;
    t.insert = insert;
    return true;
}

bool Service::set_tool_shape(size_t idx, float corner, float width) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    tool_offsets_[idx].corner = corner;
    tool_offsets_[idx].width = width;
    return true;
}

bool Service::set_tool_measured(size_t idx, bool measured) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    tool_offsets_[idx].measured = measured;
    return true;
}

} // namespace cnc::offsets
