// SPDX-License-Identifier: MIT OR Apache-2.0

#include "setup.hpp"

#include "../core.hpp"
#include "../fs/vfs.hpp"
#include "../hal.hpp"
#include "../machine/toollibrary.hpp"
#include "../machine/toolpods.hpp"
#include "../miniOS.hpp"
#include "../motion/motion.hpp"
#include "../util.hpp"
#include "interpreter.hpp"
#include "offsets.hpp"

#include <cstddef>
#include <cstdint>

namespace cnc::setup {

namespace {

// Bytes are budgeted for ~32 PEC points/axis × 4 axes + tool table +
// work offsets + active selections + comp metadata. Comfortable headroom
// for forward-compatible additions before the format needs revisiting.
constexpr size_t kMaxBufBytes = 16 * 1024;

alignas(8) char g_save_buf[kMaxBufBytes];
alignas(8) char g_load_buf[kMaxBufBytes];

void log(const char* msg) noexcept {
    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;
    if (uart) uart->puts(msg);
}

// k_snprintf has no %f; serialize floats as signed micro-units (×1e6) so
// the file stays integer + base-10 and the round-trip preserves all the
// precision a single-precision float carries.
int32_t to_micro(float v) noexcept {
    // Clamp to avoid signed int32 overflow beyond +-2147.483 mm.
    constexpr float kMaxMm = 2147.0f;
    if (v >  kMaxMm) v =  kMaxMm;
    if (v < -kMaxMm) v = -kMaxMm;
    if (v >= 0.0f) return static_cast<int32_t>(v * 1000000.0f + 0.5f);
    return static_cast<int32_t>(v * 1000000.0f - 0.5f);
}
float from_micro(int32_t u) noexcept { return static_cast<float>(u) / 1000000.0f; }

// Append-formatted-line helper. Truncates on overflow rather than failing
// the whole save — the file is still parseable, just missing the tail.
struct Writer {
    char* buf;
    size_t cap;
    size_t used = 0;

    // No-args overload — bypasses k_snprintf so gcc doesn't flag the
    // template instantiation with -Wformat-security (the printf path
    // takes a non-literal `fmt` parameter, which the compiler can't
    // prove is a constant when the variadic pack is empty).
    bool puts(const char* s) noexcept {
        if (used >= cap || !s) return false;
        size_t n = 0;
        while (s[n]) ++n;
        if (used + n > cap) n = cap - used;
        for (size_t i = 0; i < n; ++i) buf[used + i] = s[i];
        used += n;
        return n > 0;
    }

    template <typename A0, typename... Args>
    bool printf(const char* fmt, A0 a0, Args... args) noexcept {
        if (used >= cap) return false;
        const int n = kernel::util::k_snprintf(buf + used, cap - used, fmt, a0, args...);
        if (n <= 0) return false;
        used += static_cast<size_t>(n);
        if (used > cap) used = cap;
        return true;
    }
};

void write_active(Writer& w) noexcept {
    const auto interp = cnc::interp::g_runtime.snapshot(0);
    uint16_t feed_pm = 1000;
    uint16_t rapid_pm = 1000;
    if (motion::g_motion.channel_count() > 0) {
        const auto& ch = motion::g_motion.channel(0);
        feed_pm = ch.overrides.feed_permille;
        rapid_pm = ch.overrides.rapid_permille;
    }
    w.puts("[active]\n");
    w.printf("wcs=%u\n", static_cast<unsigned>(cnc::offsets::g_service.active_work()));
    w.printf("tool=%u\n", static_cast<unsigned>(cnc::offsets::g_service.active_tool()));
    w.printf("units=%s\n", interp.inch_mode ? "inch" : "mm");
    w.printf("feed_permille=%u\n", static_cast<unsigned>(feed_pm));
    w.printf("rapid_permille=%u\n", static_cast<unsigned>(rapid_pm));
    w.puts("\n");
}

void write_wcs(Writer& w) noexcept {
    static const char kAxis[cnc::offsets::AXIS_COUNT] = {'X', 'Y', 'Z', 'A'};
    const auto& work = cnc::offsets::g_service.work_offsets();
    w.puts("[wcs]\n");
    for (size_t i = 0; i < work.size(); ++i) {
        for (size_t a = 0; a < cnc::offsets::AXIS_COUNT; ++a) {
            w.printf("%s.%c=%ld\n", work[i].name, kAxis[a],
                     static_cast<long>(to_micro(work[i].value.axis[a])));
        }
    }
    w.puts("\n");
}

void write_tools(Writer& w) noexcept {
    const auto& tool = cnc::offsets::g_service.tool_offsets();
    w.puts("[tool]\n");
    for (size_t i = 0; i < tool.size(); ++i) {
        const unsigned id = static_cast<unsigned>(tool[i].tool);
        // First, as it fills in the rest.
        const auto* item = tool[i].library < 0 ? nullptr : machine::toollibrary::g_service.item(static_cast<size_t>(tool[i].library));
        if (item) w.printf("T%u.library=%u,%s,%s\n", id, static_cast<unsigned>(tool[i].ext), item->code, item->name);
        w.printf("T%u.length=%ld\n",   id, static_cast<long>(to_micro(tool[i].length)));
        w.printf("T%u.length_x=%ld\n", id, static_cast<long>(to_micro(tool[i].length_x)));
        w.printf("T%u.length_y=%ld\n", id, static_cast<long>(to_micro(tool[i].length_y)));
        w.printf("T%u.radius=%ld\n",   id, static_cast<long>(to_micro(tool[i].radius)));
        w.printf("T%u.wear=%ld\n",     id, static_cast<long>(to_micro(tool[i].wear)));
        if (tool[i].corner != 0.0f) w.printf("T%u.corner=%ld\n", id, static_cast<long>(to_micro(tool[i].corner)));
        if (tool[i].width != 0.0f) w.printf("T%u.width=%ld\n", id, static_cast<long>(to_micro(tool[i].width)));
        w.printf("T%u.kind=%ld\n",     id, static_cast<long>(tool[i].kind));
        if (tool[i].teeth != 0) {
            w.printf("T%u.teeth=%ld\nT%u.helix=%ld\nT%u.module=%ld\n", id, static_cast<long>(tool[i].teeth),
                     id, static_cast<long>(to_micro(tool[i].helix)), id, static_cast<long>(to_micro(tool[i].module)));
        }
        w.printf("T%u.angle=%ld\n",    id, static_cast<long>(tool[i].angle_mdeg));
        w.printf("T%u.measured=%ld\n", id, static_cast<long>(tool[i].measured));
    }
    if (const auto& s = machine::toolpods::g_service.setter(); s.used) {
        w.printf("\n[setter]\nx=%ld\ny=%ld\nz=%ld\nradius=%ld\n", static_cast<long>(to_micro(s.x)), static_cast<long>(to_micro(s.y)), static_cast<long>(to_micro(s.z)),
                 static_cast<long>(to_micro(s.radius)));
    }
    w.puts("\n");
}

void write_pec(Writer& w) noexcept {
    static const char kAxisName[4] = {'X', 'Y', 'Z', 'A'};
    for (uint8_t axis = 0; axis < 4; ++axis) {
        const uint16_t n = motion::g_motion.linear_cal_point_count(axis);
        if (n == 0 && !motion::g_motion.linear_cal_enabled(axis)) continue;
        w.printf("[pec.%c]\n", kAxisName[axis]);
        w.printf("enabled=%u\n", motion::g_motion.linear_cal_enabled(axis) ? 1u : 0u);
        for (uint16_t i = 0; i < n; ++i) {
            const auto p = motion::g_motion.linear_cal_point(axis, i);
            w.printf("point.%u=%ld:%ld\n", static_cast<unsigned>(i),
                     static_cast<long>(p.position_counts),
                     static_cast<long>(p.error_counts));
        }
        w.puts("\n");
    }
}

void write_geometry(Writer& w) noexcept {
    w.puts("[geometry]\n");
    w.printf("xy_urad=%ld\n", static_cast<long>(motion::g_motion.get_geometry_error("XY")));
    w.printf("xz_urad=%ld\n", static_cast<long>(motion::g_motion.get_geometry_error("XZ")));
    w.printf("yz_urad=%ld\n", static_cast<long>(motion::g_motion.get_geometry_error("YZ")));
    w.printf("enabled=%u\n", motion::g_motion.geometry_enabled() ? 1u : 0u);
    w.puts("\n");
}

void write_sphere(Writer& w) noexcept {
    w.puts("[sphere]\n");
    w.printf("enabled=%u\n", motion::g_motion.sphere_enabled() ? 1u : 0u);
    w.printf("diameter_um=%ld\n",
             static_cast<long>(to_micro(motion::g_motion.sphere_diameter())));
    w.printf("probe_radius_um=%ld\n", static_cast<long>(motion::g_motion.sphere_probe_radius()));
    w.printf("probe_hits=%ld\n", static_cast<long>(motion::g_motion.sphere_probe_hits()));
    w.printf("rapid_speed_mm_min=%ld\n", static_cast<long>(motion::g_motion.sphere_rapid_speed()));
    w.printf("probe_speed_mm_min=%ld\n", static_cast<long>(motion::g_motion.sphere_probe_speed()));
    w.puts("\n");
}

// ===== Parsing =====

bool eq(const char* a, const char* b) noexcept { return kernel::util::kstrcmp(a, b) == 0; }
bool starts_with(const char* s, const char* prefix) noexcept {
    while (*prefix) { if (*s++ != *prefix++) return false; }
    return true;
}

// Trim trailing CR/spaces in place.
void rtrim(char* s) noexcept {
    size_t n = kernel::util::kstrlen(s);
    while (n > 0 && (s[n-1] == ' ' || s[n-1] == '\t' || s[n-1] == '\r')) {
        s[--n] = '\0';
    }
}

// Best-effort signed long parse. Stops at first non-digit (post sign).
// Returns true if at least one digit was consumed.
bool parse_long(const char* s, long& out) noexcept {
    if (!s) return false;
    while (*s == ' ' || *s == '\t') ++s;
    bool neg = false;
    if (*s == '-') { neg = true; ++s; }
    else if (*s == '+') { ++s; }
    if (!kernel::util::isdigit(*s)) return false;
    long v = 0;
    while (kernel::util::isdigit(*s)) {
        v = v * 10 + (*s - '0');
        ++s;
    }
    out = neg ? -v : v;
    return true;
}

bool parse_long_pair(const char* s, long& a, long& b) noexcept {
    long va = 0;
    if (!s) return false;
    while (*s == ' ' || *s == '\t') ++s;
    bool neg = false;
    if (*s == '-') { neg = true; ++s; } else if (*s == '+') { ++s; }
    if (!kernel::util::isdigit(*s)) return false;
    long v = 0;
    while (kernel::util::isdigit(*s)) { v = v * 10 + (*s - '0'); ++s; }
    va = neg ? -v : v;
    if (*s != ':') return false;
    ++s;
    if (!parse_long(s, b)) return false;
    a = va;
    return true;
}

// Walk text line-by-line, callback gets (section, key, value). The line
// buffer is reused per line so callbacks must copy data they want to
// keep.
using LineCb = void (*)(const char* section, const char* key, const char* value, void* user);

void walk_ini(const char* text, size_t len, LineCb cb, void* user) noexcept {
    char line[256];
    char section[64] = "";
    size_t i = 0;
    while (i < len) {
        size_t lp = 0;
        while (i < len && text[i] != '\n' && lp + 1 < sizeof(line)) {
            line[lp++] = text[i++];
        }
        line[lp] = '\0';
        // Skip the rest of an over-long line.
        while (i < len && text[i] != '\n') ++i;
        if (i < len) ++i;  // consume '\n'
        rtrim(line);
        if (line[0] == '\0' || line[0] == '#' || line[0] == ';') continue;
        if (line[0] == '[') {
            // [section]
            size_t j = 1;
            size_t sp = 0;
            while (line[j] && line[j] != ']' && sp + 1 < sizeof(section)) {
                section[sp++] = line[j++];
            }
            section[sp] = '\0';
            continue;
        }
        // key=value
        char* eq_pos = nullptr;
        for (size_t k = 0; line[k]; ++k) {
            if (line[k] == '=') { eq_pos = &line[k]; break; }
        }
        if (!eq_pos) continue;
        *eq_pos = '\0';
        const char* key = line;
        const char* val = eq_pos + 1;
        cb(section, key, val, user);
    }
}

struct LoadCtx {
    size_t applied = 0;
    size_t unknown_keys = 0;
    size_t unknown_sections = 0;
    bool pec_cleared[4] = {};
};

void apply_active(const char* key, const char* val, LoadCtx& ctx) noexcept {
    long n = 0;
    if (eq(key, "wcs")) {
        if (parse_long(val, n)) { (void)cnc::offsets::g_service.select_work(static_cast<size_t>(n)); ++ctx.applied; }
    } else if (eq(key, "tool")) {
        if (parse_long(val, n)) { (void)cnc::offsets::g_service.select_tool(static_cast<size_t>(n)); ++ctx.applied; }
    } else if (eq(key, "feed_permille")) {
        if (parse_long(val, n) && motion::g_motion.channel_count() > 0) {
            (void)motion::g_motion.set_override(0, motion::Kernel::OverrideKind::Feed,
                                                static_cast<uint16_t>(n));
            ++ctx.applied;
        }
    } else if (eq(key, "rapid_permille")) {
        if (parse_long(val, n) && motion::g_motion.channel_count() > 0) {
            (void)motion::g_motion.set_override(0, motion::Kernel::OverrideKind::Rapid,
                                                static_cast<uint16_t>(n));
            ++ctx.applied;
        }
    } else if (eq(key, "units")) {
        // Units are interpreter-mode driven (G20/G21); there's no public
        // setter on cnc::interp::Runtime, so we don't apply it here. Saved
        // for diagnostic round-trip only.
        ++ctx.applied;
    } else {
        ++ctx.unknown_keys;
    }
}

// Decode "G54.X" / "G55.A" -> (work_idx, axis_idx). Returns true on
// recognized labels, false otherwise.
bool decode_wcs_key(const char* key, size_t& work_out, size_t& axis_out) noexcept {
    if (!key || key[0] != 'G' || !kernel::util::isdigit(key[1]) || !kernel::util::isdigit(key[2])) return false;
    if (key[3] != '.' || key[4] == '\0' || key[5] != '\0') return false;
    const int wcs = (key[1] - '0') * 10 + (key[2] - '0');
    if (wcs < 54 || wcs > 59) return false;
    work_out = static_cast<size_t>(wcs - 54);
    switch (key[4]) {
        case 'X': axis_out = 0; return true;
        case 'Y': axis_out = 1; return true;
        case 'Z': axis_out = 2; return true;
        case 'A': axis_out = 3; return true;
        default:  return false;
    }
}

void apply_wcs(const char* key, const char* val, LoadCtx& ctx) noexcept {
    size_t w = 0, a = 0;
    long u = 0;
    if (!decode_wcs_key(key, w, a) || !parse_long(val, u)) {
        ++ctx.unknown_keys;
        return;
    }
    (void)cnc::offsets::g_service.set_work_axis(w, a, from_micro(static_cast<int32_t>(u)));
    ++ctx.applied;
}

// Decode "T1.length" / "T8.wear" / "T2.length_x" -> (tool_idx, field).
// Field encoding: 0 = length (Z component), 1 = radius, 2 = wear,
// 3 = length_x, 4 = length_y. Older save files without length_x/length_y
// keys still load — fields default to whatever was in the slot.
bool decode_tool_key(const char* key, size_t& idx_out, int& field_out) noexcept {
    if (!key || key[0] != 'T') return false;
    size_t i = 1;
    long v = 0;
    if (!kernel::util::isdigit(key[i])) return false;
    while (kernel::util::isdigit(key[i])) { v = v * 10 + (key[i] - '0'); ++i; }
    if (key[i] != '.') return false;
    const char* tail = &key[i + 1];
    if (eq(tail, "length"))        { field_out = 0; }
    else if (eq(tail, "radius"))   { field_out = 1; }
    else if (eq(tail, "wear"))     { field_out = 2; }
    else if (eq(tail, "length_x")) { field_out = 3; }
    else if (eq(tail, "length_y")) { field_out = 4; }
    else if (eq(tail, "kind"))     { field_out = 5; }
    else if (eq(tail, "angle"))    { field_out = 6; }
    else if (eq(tail, "measured")) { field_out = 7; }
    else if (eq(tail, "library"))  { field_out = 8; }
    else if (eq(tail, "teeth"))    { field_out = 9; }
    else if (eq(tail, "helix"))    { field_out = 10; }
    else if (eq(tail, "module"))   { field_out = 11; }
    else if (eq(tail, "corner"))   { field_out = 12; }
    else if (eq(tail, "width"))    { field_out = 13; }
    else return false;
    if (v <= 0) return false;
    idx_out = static_cast<size_t>(v - 1);
    return idx_out < cnc::offsets::TOOL_OFFSET_COUNT;
}

// T5.library=60,C3-PCLNR-22040-12,TURN C80
bool apply_tool_library(size_t row, const char* val) noexcept {
    char text[80];
    kernel::util::safe_strcpy(text, val, sizeof(text));
    char* code = text;
    unsigned ext = 0;
    while (kernel::util::isdigit(*code)) ext = ext * 10 + static_cast<unsigned>(*code++ - '0');
    if (*code++ != ',') return false;
    char* name = code;
    while (*name && *name != ',') ++name;
    if (*name != ',') return false;
    *name++ = '\0';
    size_t item = 0;
    return machine::toollibrary::g_service.find(code, name, item) &&
           machine::toollibrary::g_service.fill(row, item, static_cast<uint8_t>(ext));
}

void apply_setter(const char* key, const char* val, LoadCtx& ctx) noexcept {
    long u = 0;
    auto& pods = machine::toolpods::g_service;
    if (!pods.setter().used || !parse_long(val, u)) { ++ctx.unknown_keys; return; }
    if (eq(key, "radius")) { pods.set_setter_radius(from_micro(static_cast<int32_t>(u))); ++ctx.applied; return; }
    float at[3] = {pods.setter().x, pods.setter().y, pods.setter().z};
    const size_t i = eq(key, "x") ? 0 : eq(key, "y") ? 1 : eq(key, "z") ? 2 : 3;
    if (i > 2) { ++ctx.unknown_keys; return; }
    at[i] = from_micro(static_cast<int32_t>(u));
    pods.set_setter_place(at[0], at[1], at[2]);
    ++ctx.applied;
}

void apply_tool(const char* key, const char* val, LoadCtx& ctx) noexcept {
    size_t idx = 0; int field = 0;
    long u = 0;
    if (decode_tool_key(key, idx, field) && field == 8) {
        if (apply_tool_library(idx, val)) ++ctx.applied; else ++ctx.unknown_keys;
        return;
    }
    if (!decode_tool_key(key, idx, field) || !parse_long(val, u)) {
        ++ctx.unknown_keys;
        return;
    }
    const auto& tools = cnc::offsets::g_service.tool_offsets();
    float length   = tools[idx].length;
    float length_x = tools[idx].length_x;
    float length_y = tools[idx].length_y;
    float radius   = tools[idx].radius;
    float wear     = tools[idx].wear;
    if (field >= 5) {
        auto& svc = cnc::offsets::g_service;
        const auto& t = tools[idx];
        const float v = from_micro(static_cast<int32_t>(u));
        if (field >= 12) (void)svc.set_tool_shape(idx, field == 12 ? v : t.corner, field == 13 ? v : t.width);
        else if (field >= 9) (void)svc.set_tool_teeth(idx, field == 9 ? static_cast<uint16_t>(u) : t.teeth, field == 10 ? v : t.helix, field == 11 ? v : t.module);
        else if (field == 7) (void)svc.set_tool_measured(idx, u != 0);
        else (void)svc.set_tool_kind(idx, field == 5 && u >= 0 && u <= 4 ? static_cast<cnc::offsets::ToolKind>(u) : tools[idx].kind,
                                     field == 6 ? static_cast<int32_t>(u) : tools[idx].angle_mdeg);
        ++ctx.applied;
        return;
    }
    const float v = from_micro(static_cast<int32_t>(u));
    switch (field) {
        case 0: length   = v; break;
        case 1: radius   = v; break;
        case 2: wear     = v; break;
        case 3: length_x = v; break;
        case 4: length_y = v; break;
    }
    (void)cnc::offsets::g_service.set_tool_value(idx, length, radius, wear);
    (void)cnc::offsets::g_service.set_tool_length_vec(idx, length_x, length_y, length);
    ++ctx.applied;
}

uint8_t section_pec_axis(const char* section) noexcept {
    if (!starts_with(section, "pec.")) return 0xFF;
    switch (section[4]) {
        case 'X': return 0;
        case 'Y': return 1;
        case 'Z': return 2;
        case 'A': return 3;
        default:  return 0xFF;
    }
}

void apply_pec(uint8_t axis, const char* key, const char* val, LoadCtx& ctx) noexcept {
    if (axis < 4 && !ctx.pec_cleared[axis]) {
        // Clear existing points once per reload so repeated load_from doesn't
        // duplicate the calibration table.
        motion::g_motion.clear_linear_cal(axis);
        ctx.pec_cleared[axis] = true;
    }
    if (eq(key, "enabled")) {
        long n = 0;
        if (parse_long(val, n)) { (void)motion::g_motion.enable_linear_cal(axis, n != 0); ++ctx.applied; }
        return;
    }
    if (starts_with(key, "point.")) {
        long pos = 0, err = 0;
        if (parse_long_pair(val, pos, err)) {
            (void)motion::g_motion.add_cal_point(axis,
                                                 static_cast<int32_t>(pos),
                                                 static_cast<int32_t>(err));
            ++ctx.applied;
        }
        return;
    }
    ++ctx.unknown_keys;
}

void apply_geometry(const char* key, const char* val, LoadCtx& ctx) noexcept {
    long n = 0;
    if (!parse_long(val, n)) { ++ctx.unknown_keys; return; }
    if (eq(key, "xy_urad")) { (void)motion::g_motion.set_geometry_error("XY", static_cast<int32_t>(n)); ++ctx.applied; }
    else if (eq(key, "xz_urad")) { (void)motion::g_motion.set_geometry_error("XZ", static_cast<int32_t>(n)); ++ctx.applied; }
    else if (eq(key, "yz_urad")) { (void)motion::g_motion.set_geometry_error("YZ", static_cast<int32_t>(n)); ++ctx.applied; }
    else if (eq(key, "enabled")) { (void)motion::g_motion.enable_geometry(n != 0); ++ctx.applied; }
    else { ++ctx.unknown_keys; }
}

void apply_sphere(const char* key, const char* val, LoadCtx& ctx) noexcept {
    long n = 0;
    if (!parse_long(val, n)) { ++ctx.unknown_keys; return; }
    if (eq(key, "enabled")) { motion::g_motion.sphere_enable(n != 0); ++ctx.applied; }
    else if (eq(key, "diameter_um")) { motion::g_motion.sphere_set_diameter(from_micro(static_cast<int32_t>(n))); ++ctx.applied; }
    else if (eq(key, "probe_radius_um")) { motion::g_motion.sphere_set_probe_radius(static_cast<int32_t>(n)); ++ctx.applied; }
    else if (eq(key, "probe_hits")) { motion::g_motion.sphere_set_probe_hits(static_cast<int32_t>(n)); ++ctx.applied; }
    else if (eq(key, "rapid_speed_mm_min")) { motion::g_motion.sphere_set_rapid_speed(static_cast<int32_t>(n)); ++ctx.applied; }
    else if (eq(key, "probe_speed_mm_min")) { motion::g_motion.sphere_set_probe_speed(static_cast<int32_t>(n)); ++ctx.applied; }
    else { ++ctx.unknown_keys; }
}

void load_dispatch(const char* section, const char* key, const char* value, void* user) noexcept {
    auto* ctx = static_cast<LoadCtx*>(user);
    if (eq(section, "version")) {
        // Version metadata is informational; format=1 is the only thing
        // emitted today. Accept anything to ease forward migration.
        ++ctx->applied;
        return;
    }
    if (eq(section, "active"))   { apply_active(key, value, *ctx); return; }
    if (eq(section, "wcs"))      { apply_wcs(key, value, *ctx); return; }
    if (eq(section, "tool"))     { apply_tool(key, value, *ctx); return; }
    if (eq(section, "setter"))   { apply_setter(key, value, *ctx); return; }
    if (eq(section, "geometry")) { apply_geometry(key, value, *ctx); return; }
    if (eq(section, "sphere"))   { apply_sphere(key, value, *ctx); return; }
    const uint8_t pec_axis = section_pec_axis(section);
    if (pec_axis != 0xFF)        { apply_pec(pec_axis, key, value, *ctx); return; }
    ++ctx->unknown_sections;
}

}  // namespace

bool save_to(const char* path) noexcept {
    if (!path || !*path) return false;
    Writer w{g_save_buf, sizeof(g_save_buf)};
    w.puts("[version]\n");
    w.puts("format=1\n\n");
    write_active(w);
    write_wcs(w);
    write_tools(w);
    write_pec(w);
    write_geometry(w);
    write_sphere(w);

    bool persistent = false;
    const bool ok = kernel::vfs::write_blob(path, g_save_buf, w.used, &persistent);
    char msg[128];
    kernel::util::k_snprintf(msg, sizeof(msg),
                             "[setup] save '%s' %s (%u bytes, %s)\n",
                             path,
                             ok ? "ok" : "FAILED",
                             static_cast<unsigned>(w.used),
                             persistent ? "persistent" : "in-ram (FAT32 read-only)");
    log(msg);
    return ok;
}

bool load_from(const char* path) noexcept {
    if (!path || !*path) return false;
    const char* data = nullptr;
    size_t size = 0;
    bool from_vfs = kernel::vfs::lookup(path, data, size) && data && size > 0;
    if (from_vfs) {
        if (size > sizeof(g_load_buf)) size = sizeof(g_load_buf);
        for (size_t i = 0; i < size; ++i) g_load_buf[i] = data[i];
    } else {
        // VFS shadow miss — try the persistent FS directly. A previous boot
        // may have written setup.cfg to the SD card (the read on this boot
        // hasn't pulled it into VFS because mount_sd only scans `system/`).
        auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr;
        size_t got = 0;
        if (fs && fs->read(path, g_load_buf, sizeof(g_load_buf), &got) && got > 0) {
            size = got;
        } else {
            char msg[96];
            kernel::util::k_snprintf(msg, sizeof(msg),
                                     "[setup] load '%s' not found (skipping)\n", path);
            log(msg);
            return false;
        }
    }
    LoadCtx ctx{};
    walk_ini(g_load_buf, size, &load_dispatch, &ctx);
    char msg[160];
    kernel::util::k_snprintf(msg, sizeof(msg),
                             "[setup] load '%s' applied=%u unknown_keys=%u unknown_sections=%u\n",
                             path,
                             static_cast<unsigned>(ctx.applied),
                             static_cast<unsigned>(ctx.unknown_keys),
                             static_cast<unsigned>(ctx.unknown_sections));
    log(msg);
    return ctx.applied > 0;
}

}  // namespace cnc::setup
