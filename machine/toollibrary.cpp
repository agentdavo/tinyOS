// SPDX-License-Identifier: MIT OR Apache-2.0

#include "toollibrary.hpp"

#include "config/tsv.hpp"
#include "toolchanger.hpp"
#include "toollife.hpp"
#include "toolpods.hpp"
#include "toolsetter.hpp"
#include "util.hpp"

namespace machine::toollibrary {

Service g_service;

namespace {

template <size_t N>
void copy(char (&dst)[N], std::string_view src) noexcept {
    const size_t n = src.size() < N - 1 ? src.size() : N - 1;
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
    dst[n] = '\0';
}

float number(std::string_view s) noexcept {
    float v = 0.0f, place = 0.0f;
    bool neg = false;
    for (const char c : s) {
        if (c == '-') neg = true;
        else if (c == '.') place = 1.0f;
        else if (c >= '0' && c <= '9') { v = v * 10.0f + static_cast<float>(c - '0'); place *= 10.0f; }
        else break;
    }
    if (place > 1.0f) v /= place;
    return neg ? -v : v;
}

} // namespace

size_t Service::load_tsv(const char* buf, size_t len) noexcept {
    using cnc::offsets::ToolKind;
    count_ = 0;
    size_t at = 0;
    while (buf && at < len && buf[at] != '\0') {
        size_t end = at;
        while (end < len && buf[end] != '\n' && buf[end] != '\0') ++end;
        std::string_view line(buf + at, end - at);
        at = end + 1;
        if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
        if (line.substr(0, 5) != "item\t" || count_ >= MAX_ITEMS) continue;
        Item it{};
        line.remove_prefix(5);
        while (!line.empty()) {
            const size_t tab = line.find('\t');
            const std::string_view field = line.substr(0, tab);
            line = tab == std::string_view::npos ? std::string_view{} : line.substr(tab + 1);
            const size_t eq = field.find('=');
            if (eq == std::string_view::npos) continue;
            const std::string_view key = field.substr(0, eq), value = field.substr(eq + 1);
            if (key == "code") copy(it.code, value);
            else if (key == "maker") copy(it.maker, value);
            else if (key == "name") copy(it.name, value);
            else if (key == "kind") it.kind = value == "turn" ? ToolKind::Turn : value == "drill" ? ToolKind::Drill : value == "probe" ? ToolKind::Probe : value == "hob" ? ToolKind::Hob : value == "skive" ? ToolKind::Skive : value == "master" ? ToolKind::Master : ToolKind::Mill;
            else if (key == "insert") it.insert = value.empty() ? 0 : value[0];
            else if (key == "length") it.length = number(value);
            else if (key == "radius") it.radius = number(value);
            else if (key == "reach") it.reach = number(value);
            else if (key == "corner") it.corner = number(value);
            else if (key == "width") it.width = number(value);
            else if (key == "teeth") it.teeth = static_cast<uint16_t>(number(value));
            else if (key == "helix") it.helix = number(value);
            else if (key == "module") it.module = number(value);
            else if (key == "ext") it.ext = static_cast<uint8_t>(number(value));
            else if (key == "est") it.estimated = value == "1";
        }
        if (it.code[0] != '\0' && it.length > 0.0f) items_[count_++] = it;
    }
    return count_;
}

bool Service::find(const char* code, const char* name, size_t& idx) const noexcept {
    for (size_t i = 0; i < count_; ++i) {
        if (kernel::util::kstrcmp(items_[i].code, code) != 0) continue;
        if (name && kernel::util::kstrcmp(items_[i].name, name) != 0) continue;
        idx = i;
        return true;
    }
    return false;
}

bool Service::fill(size_t row, size_t idx, uint8_t ext) noexcept {
    const Item* it = item(idx);
    if (!it || row >= cnc::offsets::TOOL_OFFSET_COUNT) return false;
    auto& table = cnc::offsets::g_service;
    const auto was = table.tool_offsets()[row];
    const float length = it->length + static_cast<float>(ext) - toolpods::g_service.changer().gauge_zero;
    const bool turn = it->kind == cnc::offsets::ToolKind::Turn;
    (void)table.set_tool_value(row, length, it->radius, 0.0f);
    (void)table.set_tool_length_vec(row, it->reach, 0.0f, length);
    (void)table.set_tool_kind(row, it->kind, !turn ? 0 : was.kind == cnc::offsets::ToolKind::Turn ? was.angle_mdeg : 180'000, it->name);
    (void)table.set_tool_teeth(row, it->teeth, it->helix, it->module);
    (void)table.set_tool_shape(row, it->corner, it->width);
    (void)table.set_tool_library(row, static_cast<int16_t>(idx), ext, it->insert);
    (void)table.set_tool_measured(row, it->kind == cnc::offsets::ToolKind::Master);      // it has a certificate
    (void)table.set_tool_aged(row, 0.0f, 0.0f, 0, 0);
    return true;
}

const char* Service::load(size_t row, size_t idx, uint8_t ext) noexcept {
    const auto& changer = toolchanger::g_service;
    if (!item(idx)) return "not in the library";
    if (changer.busy() || toolsetter::g_service.busy()) return "wait until the machine is done with the tools";
    if (changer.present() && !changer.known()) return "say which tool is in the spindle first";
    if (changer.present() && changer.tool() == row + 1) return "this tool is in the spindle: put it back first";
    if (changer.present() && item(idx)->length + static_cast<float>(ext) > toolpods::g_service.changer().longest) return "too long for the magazine";
    size_t pod = 0, station = 0;
    if (changer.present() && !toolpods::g_service.lookup_virtual_tool(static_cast<uint16_t>(row + 1), pod, station)) return "no pocket for this tool";
    if (const char* wrong = changer.room_for(static_cast<uint16_t>(row + 1), 2.0f * (item(idx)->kind == cnc::offsets::ToolKind::Turn ? item(idx)->reach : item(idx)->radius))) return wrong;
    if (!fill(row, idx, ext)) return "not in the tool table";
    toollife::g_service.renew(row);
    return nullptr;
}

} // namespace machine::toollibrary
