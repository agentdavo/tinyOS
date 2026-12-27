// SPDX-License-Identifier: MIT OR Apache-2.0

#include "toollife.hpp"

#include "cnc/interpreter.hpp"
#include "cnc/offsets.hpp"
#include "fs/vfs.hpp"
#include "miniOS.hpp"
#include "motion/motion.hpp"
#include "toolchanger.hpp"
#include "toolsetter.hpp"
#include "ui/operator_api.hpp"
#include "util.hpp"
#include "workprobe.hpp"

namespace machine::toollife {

Service g_service;

namespace {

constexpr const char* kPath = "system/machine/toollife.cfg";
constexpr size_t   kTools = cnc::offsets::TOOL_OFFSET_COUNT;
constexpr size_t   kFile = 1536;                       // always as long: write_blob keeps a new copy whenever a file grows
constexpr uint32_t kSaveEveryS = 300;                  // of cutting; what a power cut can lose
constexpr uint64_t kSecond = 1'000'000;

uint64_t now_us() noexcept {
    auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_us() : 0;
}

bool running() noexcept {
    for (size_t c = 0; c < cnc::programs::MAX_CHANNELS; ++c) if (cnc::interp::g_runtime.executing(c)) return true;
    return false;
}

// A program feeds, and the spindle or the table turns.
bool cutting() noexcept {
    const auto& m = motion::g_motion;
    if (!running() || m.hold_active()) return false;
    bool feeds = false;
    for (size_t c = 0; c < cnc::programs::MAX_CHANNELS; ++c) feeds = feeds || m.path_feeding(c);
    if (!feeds) return false;
    const int32_t s = kernel::ui::operator_api::spindle_axis_index();
    if (s >= 0 && m.axis(static_cast<size_t>(s)).target_velocity != 0) return true;
    for (size_t i = 0; i < motion::MAX_AXES; ++i) if (m.axis(i).turn.max_rpm > 0 && m.turning(i) && m.axis(i).target_velocity != 0) return true;
    return false;
}

} // namespace

void Service::taken(size_t row) noexcept {
    (void)cnc::offsets::g_service.age_tool(row);
    keep();
}

void Service::renew(size_t row) noexcept {
    if (cnc::offsets::g_service.renew_tool(row)) keep();
}

bool Service::set(size_t row, uint16_t limit_h, int16_t side_um, int16_t length_um) noexcept {
    const auto far = [](int16_t um) { return um > MAX_WEAR_UM || um < -MAX_WEAR_UM; };
    if (limit_h > MAX_HOURS || far(side_um) || far(length_um) || !cnc::offsets::g_service.set_tool_life(row, limit_h, side_um, length_um)) return false;
    keep();
    return true;
}

void Service::tick() noexcept {
    const uint64_t now = now_us();
    uint64_t dt = now - last_us_;
    last_us_ = now;
    if (dt > kSecond / 10) dt = 0;                     // the first time, or the clock was put right
    auto& table = cnc::offsets::g_service;
    const auto& changer = toolchanger::g_service;
    if (cutting() && (!changer.present() || (changer.known() && changer.tool() != 0))) {
        const size_t row = changer.row();
        const auto& t = table.tool_offsets()[row];
        if (t.kind != cnc::offsets::ToolKind::Probe && t.kind != cnc::offsets::ToolKind::Master) part_us_ += dt;
        if (part_us_ >= kSecond) {
            part_us_ -= kSecond;
            (void)table.set_tool_used(row, t.used_s + 1);
            if (++unsaved_s_ >= kSaveEveryS) { unsaved_s_ = 0; keep(); }
        }
    }
    if (++ms_ < 1000) return;
    ms_ = 0;
    if (running()) return;
    if (unsaved_s_ != 0) { unsaved_s_ = 0; keep(); }   // a program has ended
    if (changer.busy() || toolsetter::g_service.busy() || workprobe::g_service.busy() || motion::g_motion.path_axes() != 0) return;
    for (size_t row = 0; row < kTools; ++row) (void)table.age_tool(row);
}

// One line for each tool that has something to keep: number=seconds,limit,side,length.
void Service::save_if_changed() noexcept {
    if (!changed_.exchange(false, std::memory_order_acq_rel)) return;
    static char text[kFile];
    size_t used = 0;
    for (size_t i = 0; i < kTools && used + 48 < sizeof(text); ++i) {
        const auto& t = cnc::offsets::g_service.tool_offsets()[i];
        if (t.used_s == 0 && t.limit_h == 0 && t.side_um == 0 && t.length_um == 0) continue;
        const int n = kernel::util::k_snprintf(text + used, sizeof(text) - used, "%u=%lu,%u,%d,%d\n", static_cast<unsigned>(i + 1),
                                               static_cast<unsigned long>(t.used_s), static_cast<unsigned>(t.limit_h), static_cast<int>(t.side_um), static_cast<int>(t.length_um));
        if (n > 0) used += static_cast<size_t>(n);
    }
    while (used < sizeof(text)) text[used++] = '\n';
    (void)kernel::vfs::write_blob(kPath, text, sizeof(text), nullptr);
}

void Service::load() noexcept {
    const char* data = nullptr;
    size_t size = 0;
    static char text[kFile];
    if (!kernel::vfs::lookup(kPath, data, size) || !data || size == 0) {
        auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr;
        if (!fs || !fs->read(kPath, text, sizeof(text), &size) || size == 0) return;
        data = text;
    }
    for (size_t i = 0; i < size;) {
        long v[5]{};
        size_t n = 0;
        while (i < size && data[i] != '\n') {
            const bool minus = data[i] == '-';
            if (minus) ++i;
            while (i < size && data[i] >= '0' && data[i] <= '9') { if (n < 5 && v[n] < 100'000'000) v[n] = v[n] * 10 + (data[i] - '0'); ++i; }
            if (n < 5 && minus) v[n] = -v[n];
            ++n;
            if (i < size && data[i] != '\n') ++i;      // = or ,
        }
        ++i;
        if (n != 5 || v[0] < 1 || v[0] > static_cast<long>(kTools) || v[1] < 0 || v[2] < 0 || v[2] > MAX_HOURS ||
            v[3] > MAX_WEAR_UM || v[3] < -MAX_WEAR_UM || v[4] > MAX_WEAR_UM || v[4] < -MAX_WEAR_UM) continue;
        const size_t row = static_cast<size_t>(v[0] - 1);
        (void)cnc::offsets::g_service.set_tool_used(row, static_cast<uint32_t>(v[1]));
        (void)cnc::offsets::g_service.set_tool_life(row, static_cast<uint16_t>(v[2]), static_cast<int16_t>(v[3]), static_cast<int16_t>(v[4]));
    }
}

} // namespace machine::toollife
