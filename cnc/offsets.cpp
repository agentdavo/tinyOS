// SPDX-License-Identifier: MIT OR Apache-2.0

#include "offsets.hpp"

#include "../util.hpp"

namespace cnc::offsets {

Service g_service;

namespace {

// A size that somebody set has no wear in it yet.
void set_length(ToolOffset& t, float to) noexcept {
    if (t.length != to) { t.aged_length = 0.0f; t.length_at_s = t.used_s; }
    t.length = to;
}
void set_side(ToolOffset& t, float& size, float to) noexcept {
    if (size != to) { t.aged_side = 0.0f; t.side_at_s = t.used_s; }
    size = to;
}
float& side_of(ToolOffset& t) noexcept { return t.kind == ToolKind::Turn ? t.length_x : t.radius; }
// Whole micrometres, as mm.
float worn(const ToolOffset& t, int32_t um, uint32_t since) noexcept {
    if (um == 0 || t.limit_h == 0 || t.used_s <= since) return 0.0f;
    const int64_t whole = static_cast<int64_t>(t.limit_h) * 3600, now = static_cast<int64_t>(um) * (t.used_s - since);
    return static_cast<float>((now + (now < 0 ? -whole : whole) / 2) / whole) * 1e-3f;
}

} // namespace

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
    auto& t = tool_offsets_[idx];
    set_length(t, length);
    if (t.kind != ToolKind::Turn) set_side(t, t.radius, radius);
    t.radius = radius;
    t.wear = wear;
    return true;
}

bool Service::set_tool_length_vec(size_t idx, float length_x, float length_y,
                                  float length_z) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    if (t.kind == ToolKind::Turn) set_side(t, t.length_x, length_x);
    t.length_x = length_x;
    t.length_y = length_y;
    set_length(t, length_z);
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

bool Service::set_tool_life(size_t idx, uint16_t limit_h, int16_t side_um, int16_t length_um) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    t.limit_h = limit_h;
    t.side_um = side_um;
    t.length_um = length_um;
    return true;
}

bool Service::set_tool_used(size_t idx, uint32_t used_s) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    tool_offsets_[idx].used_s = used_s;
    return true;
}

bool Service::set_tool_aged(size_t idx, float side, float length, uint32_t side_at_s, uint32_t length_at_s) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    t.aged_side = side;
    t.aged_length = length;
    t.side_at_s = side_at_s;
    t.length_at_s = length_at_s;
    return true;
}

bool Service::age_tool(size_t idx) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    const float side = worn(t, t.side_um, t.side_at_s), length = worn(t, t.length_um, t.length_at_s);
    float& size = side_of(t);
    if ((side == t.aged_side && length == t.aged_length) || size + side - t.aged_side < 0.0f) return false;
    size += side - t.aged_side;
    t.length += length - t.aged_length;
    t.aged_side = side;
    t.aged_length = length;
    return true;
}

bool Service::renew_tool(size_t idx) noexcept {
    if (idx >= TOOL_OFFSET_COUNT) return false;
    kernel::core::ScopedLock lock(lock_);
    auto& t = tool_offsets_[idx];
    side_of(t) -= t.aged_side;
    t.length += t.wear - t.aged_length;
    t.wear = t.aged_side = t.aged_length = 0.0f;
    t.used_s = t.side_at_s = t.length_at_s = 0;
    t.measured = false;
    return true;
}

} // namespace cnc::offsets
