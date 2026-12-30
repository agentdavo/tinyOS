// SPDX-License-Identifier: MIT OR Apache-2.0

#include "toolpods.hpp"
#include "toollibrary.hpp"

#include "cnc/offsets.hpp"
#include "motion/motion.hpp"
#include "util.hpp"

namespace machine::toolpods {

namespace {

const char* next_line(const char* p, const char* end, char* out, size_t out_size) {
    size_t i = 0;
    while (p < end && (*p == '\r' || *p == '\n')) ++p;
    while (p < end && *p != '\r' && *p != '\n' && i + 1 < out_size) out[i++] = *p++;
    out[i] = '\0';
    while (p < end && *p != '\r' && *p != '\n') ++p;
    while (p < end && (*p == '\r' || *p == '\n')) ++p;
    return p;
}

// Accepts either a full record line OR a pre-split rest pointer.
// See macro_runtime.cpp for the diagnosis; the prior form silently dropped
// the first key=value when callers passed `rest`.
const char* field_value(const char* line, const char* key, char* scratch, size_t scratch_size) {
    if (!line || !key || !scratch || scratch_size == 0) return nullptr;
    const char* p = line;
    for (;;) {
        const char* field = p;
        while (*p && *p != '\t') ++p;
        const char* eq = field;
        while (eq < p && *eq != '=') ++eq;
        if (eq < p) {
            const size_t key_len = static_cast<size_t>(eq - field);
            if (kernel::util::kstrlen(key) == key_len &&
                kernel::util::kmemcmp(field, key, key_len) == 0) {
                const char* value = eq + 1;
                const size_t value_len = static_cast<size_t>(p - value);
                const size_t copy = value_len + 1 < scratch_size ? value_len : scratch_size - 1;
                for (size_t i = 0; i < copy; ++i) scratch[i] = value[i];
                scratch[copy] = '\0';
                return scratch;
            }
        }
        if (*p == '\0') return nullptr;
        ++p;
    }
}

long parse_long(const char* s, long fallback = 0) {
    if (!s || !*s) return fallback;
    bool neg = false;
    if (*s == '-') {
        neg = true;
        ++s;
    }
    long value = 0;
    while (*s >= '0' && *s <= '9') {
        value = value * 10 + (*s - '0');
        ++s;
    }
    return neg ? -value : value;
}

float parse_float(const char* s, float fallback = 0.0f) {
    return kernel::util::parse_float(s, fallback);
}

} // namespace

Service g_service;

void Service::reset() noexcept {
    count_ = 0;
    for (auto& pod : pods_) pod = Pod{};
    changer_ = Changer{};
    setter_ = Setter{};
    ring_ = Lock{};
    health_ = Health{};
    sag_ = Sag{};
    probe_ = Probe{};
}

size_t Service::pod_count() const noexcept {
    kernel::core::ScopedLock lock(lock_);
    return count_;
}

const Pod* Service::pod(size_t idx) const noexcept {
    kernel::core::ScopedLock lock(lock_);
    return idx < count_ ? &pods_[idx] : nullptr;
}

bool Service::find_pod(const char* id, size_t& idx_out) const noexcept {
    if (!id || !*id) return false;
    kernel::core::ScopedLock lock(lock_);
    for (size_t i = 0; i < count_; ++i) {
        if (pods_[i].used && kernel::util::kstrcmp(pods_[i].id, id) == 0) {
            idx_out = i;
            return true;
        }
    }
    return false;
}

const Pod* Service::pod_by_id(const char* id) const noexcept {
    size_t idx = 0;
    return find_pod(id, idx) ? pod(idx) : nullptr;
}

int Service::resolve_motion_axis(const char* axis_name) const noexcept {
    if (!axis_name || !*axis_name) return -1;
    if (axis_name[0] >= '0' && axis_name[0] <= '9') {
        const long n = parse_long(axis_name);
        return n < static_cast<long>(motion::MAX_AXES) ? static_cast<int>(n) : -1;
    }
    switch (axis_name[0]) {
        case 'X': case 'x': return 0;
        case 'Y': case 'y': return 1;
        case 'Z': case 'z': return 2;
        case 'A': case 'a': return 3;
        case 'B': case 'b': return 17;
        case 'C': case 'c': return 16;
        default: return -1;
    }
}

bool Service::load_tsv(const char* buf, size_t len) noexcept {
    if (!buf || len == 0) return false;
    kernel::core::ScopedLock lock(lock_);
    reset();
    const char* p = buf;
    const char* end = buf + len;
    char line[512];
    while (p < end) {
        p = next_line(p, end, line, sizeof(line));
        if (line[0] == '\0' || line[0] == '#') continue;
        char* rest = line;
        while (*rest && *rest != '\t') ++rest;
        if (*rest == '\t') *rest++ = '\0';
        char a[64], b[64], c[64], d[64], e[64], f[64], g[64], h[64];
        if (kernel::util::kstrcmp(line, "pod") == 0) {
            if (count_ >= MAX_PODS) continue;
            auto& pod = pods_[count_++];
            pod.used = true;
            kernel::util::k_snprintf(pod.id, sizeof(pod.id), "%s", field_value(rest, "id", a, sizeof(a)));
            const char* title = field_value(rest, "title", b, sizeof(b));
            kernel::util::k_snprintf(pod.title, sizeof(pod.title), "%s", title ? title : pod.id);
            kernel::util::k_snprintf(pod.axis_name, sizeof(pod.axis_name), "%s", field_value(rest, "axis", c, sizeof(c)));
            const char* motion = field_value(rest, "motion", d, sizeof(d));
            pod.motion = (motion && kernel::util::kstrcmp(motion, "rotary") == 0) ? PodMotion::Rotary : PodMotion::Linear;
            pod.motion_axis = static_cast<int8_t>(resolve_motion_axis(pod.axis_name));
            pod.clamp_required = parse_long(field_value(rest, "clamp_required", e, sizeof(e)), 0) != 0;
            pod.machine_x = parse_float(field_value(rest, "x", f, sizeof(f)), 0.0f);
            pod.machine_y = parse_float(field_value(rest, "y", g, sizeof(g)), 0.0f);
            pod.machine_z = parse_float(field_value(rest, "z", h, sizeof(h)), 0.0f);
            pod.locked = true;
            // Gauge length of the tool that machine zero was set with.
            changer_.gauge_zero = parse_float(field_value(rest, "gauge_zero", a, sizeof(a)), changer_.gauge_zero);
            continue;
        }
        if (kernel::util::kstrcmp(line, "station") == 0 && count_ > 0) {
            const char* pod_id = field_value(rest, "pod", a, sizeof(a));
            size_t pod_idx = count_ - 1;
            for (size_t i = 0; i < count_; ++i) {
                if (pod_id && kernel::util::kstrcmp(pods_[i].id, pod_id) == 0) {
                    pod_idx = i;
                    break;
                }
            }
            auto& pod = pods_[pod_idx];
            if (pod.station_count >= Pod::MAX_STATIONS) continue;
            auto& station = pod.stations[pod.station_count++];
            station.used = true;
            station.index = static_cast<uint16_t>(parse_long(field_value(rest, "index", b, sizeof(b)), 0));
            station.position_counts = static_cast<int32_t>(parse_long(field_value(rest, "position", c, sizeof(c)), 0));
            station.machine_x = parse_float(field_value(rest, "x", d, sizeof(d)), 0.0f);
            station.machine_y = parse_float(field_value(rest, "y", e, sizeof(e)), 0.0f);
            station.machine_z = parse_float(field_value(rest, "z", f, sizeof(f)), 0.0f);
            station.machine_a = parse_float(field_value(rest, "a", g, sizeof(g)), 0.0f);
            station.physical_tool = static_cast<uint16_t>(parse_long(field_value(rest, "physical_tool", h, sizeof(h)), station.index + 1));
            station.virtual_tool = static_cast<uint16_t>(parse_long(field_value(rest, "virtual_tool", a, sizeof(a)), station.physical_tool));
            const char* name = field_value(rest, "name", b, sizeof(b));
            kernel::util::k_snprintf(station.name, sizeof(station.name), "%s", name ? name : "station");
            // What the tool measures, for the tool table: `length` against the tool
            // that machine zero was set with, `reach` and `angle` of a turning tool.
            // Or a tool of the library, by its number there.
            const char* item = field_value(rest, "library", d, sizeof(d));
            if (item && station.virtual_tool >= 1) {
                const size_t row = static_cast<size_t>(station.virtual_tool - 1);
                if (toollibrary::g_service.fill(row, static_cast<size_t>(parse_long(item)),
                                                static_cast<uint8_t>(parse_long(field_value(rest, "ext", c, sizeof(c))))) &&
                    cnc::offsets::g_service.tool_offsets()[row].kind == cnc::offsets::ToolKind::Turn) {
                    (void)cnc::offsets::g_service.set_tool_kind(row, cnc::offsets::ToolKind::Turn,
                        static_cast<int32_t>(parse_float(field_value(rest, "angle", e, sizeof(e))) * 1000.0f));
                }
                continue;
            }
            const char* length = field_value(rest, "length", d, sizeof(d));
            if (length && station.virtual_tool >= 1 && station.virtual_tool <= cnc::offsets::TOOL_OFFSET_COUNT) {
                using cnc::offsets::ToolKind;
                auto& table = cnc::offsets::g_service;
                const size_t row = static_cast<size_t>(station.virtual_tool - 1);
                const float len = parse_float(length);
                (void)table.set_tool_value(row, len, parse_float(field_value(rest, "radius", e, sizeof(e))), 0.0f);
                (void)table.set_tool_length_vec(row, parse_float(field_value(rest, "reach", f, sizeof(f))), 0.0f, len);
                const char* kind = field_value(rest, "kind", c, sizeof(c));
                const auto is = [&](const char* k) { return kind && kernel::util::kstrcmp(kind, k) == 0; };
                (void)table.set_tool_kind(row, is("turn") ? ToolKind::Turn : is("drill") ? ToolKind::Drill
                                               : is("probe") ? ToolKind::Probe : is("hob") ? ToolKind::Hob : is("skive") ? ToolKind::Skive : is("master") ? ToolKind::Master : ToolKind::Mill,
                                          static_cast<int32_t>(parse_float(field_value(rest, "angle", e, sizeof(e))) * 1000.0f), station.name);
            }
        }
        if (kernel::util::kstrcmp(line, "setter") == 0) {
            Setter st{};
            st.used = true;
            struct { const char* key; float* to; } numbers[] = {
                {"x", &st.x}, {"y", &st.y}, {"z", &st.z}, {"radius", &st.radius}, {"z_safe", &st.z_safe}};
            for (auto& n : numbers) {
                const char* v = field_value(rest, n.key, c, sizeof(c));
                if (v) *n.to = parse_float(v); else st.used = false;
            }
            const char* signal = field_value(rest, "signal", d, sizeof(d));
            kernel::util::k_snprintf(st.signal, sizeof(st.signal), "%s", signal ? signal : "");
            const char* kind = field_value(rest, "kind", c, sizeof(c));
            st.laser = kind && kernel::util::kstrcmp(kind, "laser") == 0;
            if (st.used && (st.laser || st.radius > 0.0f) && st.signal[0]) setter_ = st;
        }
        if (kernel::util::kstrcmp(line, "probe") == 0) {
            Probe p{};
            p.used = true;
            struct { const char* key; char* to; } names[] = {{"output", p.output}, {"signal", p.signal}, {"error", p.error}, {"battery", p.battery}};
            for (auto& n : names) {
                const char* v = field_value(rest, n.key, d, sizeof(d));
                kernel::util::k_snprintf(n.to, sizeof(p.output), "%s", v ? v : "");
                if (!n.to[0] && n.to != p.battery) p.used = false;
            }
            if (!p.used) early_uart_puts("[toolpods] the probe line needs output, signal and error\n");
            else probe_ = p;
        }
        if (kernel::util::kstrcmp(line, "lock") == 0) {
            Lock l{};
            l.teeth = static_cast<int32_t>(parse_long(field_value(rest, "teeth", b, sizeof(b)), 0));
            struct { const char* key; char* to; } names[] = {{"output", l.output}, {"locked", l.locked}, {"unlocked", l.unlocked}};
            l.used = l.teeth > 0;
            for (auto& n : names) {
                const char* v = field_value(rest, n.key, d, sizeof(d));
                kernel::util::k_snprintf(n.to, sizeof(l.output), "%s", v ? v : "");
                if (!n.to[0]) l.used = false;
            }
            // A lock that is there but cannot be watched must not go unnoticed.
            if (!l.used) early_uart_puts("[toolpods] the lock line needs output, locked, unlocked and teeth\n");
            else ring_ = l;
        }
        if (kernel::util::kstrcmp(line, "health") == 0) {
            Health w{};
            struct { const char* key; char* to; } names[] = {{"front", w.front}, {"rear", w.rear}, {"winding", w.winding},
                                                             {"vibration", w.vibration}, {"drawbar", w.drawbar}, {"oil", w.oil}};
            for (auto& n : names) {
                const char* v = field_value(rest, n.key, d, sizeof(d));
                kernel::util::k_snprintf(n.to, sizeof(w.front), "%s", v ? v : "");
            }
            struct { const char* key; int32_t* to; float by; } numbers[] = {
                {"bearing_warn", &w.bearing_warn, 10.0f}, {"bearing_stop", &w.bearing_stop, 10.0f}, {"winding_warn", &w.winding_warn, 10.0f},
                {"winding_stop", &w.winding_stop, 10.0f}, {"vibration_warn", &w.vibration_warn, 100.0f}, {"vibration_stop", &w.vibration_stop, 100.0f},
                {"on_tool", &w.on_tool, 100.0f}, {"tolerance", &w.tolerance, 100.0f}, {"release_bar", &w.release_bar10, 10.0f}, {"weak", &w.weak, 10.0f}};
            for (auto& n : numbers) *n.to = static_cast<int32_t>(parse_float(field_value(rest, n.key, c, sizeof(c)), 0.0f) * n.by + 0.5f);
            // A sensor without its limits would watch nothing, or stop everything.
            const auto pair = [](const char* name, int32_t warn, int32_t stop) { return name[0] == '\0' || (warn > 0 && stop > warn); };
            w.used = pair(w.front, w.bearing_warn, w.bearing_stop) && pair(w.rear, w.bearing_warn, w.bearing_stop) &&
                     pair(w.winding, w.winding_warn, w.winding_stop) && pair(w.vibration, w.vibration_warn, w.vibration_stop) &&
                     (w.drawbar[0] == '\0' || (w.on_tool > 0 && w.tolerance > 0)) && (w.oil[0] == '\0' || (w.drawbar[0] != '\0' && w.release_bar10 > 0 && w.weak > 0 && w.weak < 1000));
            if (!w.used) early_uart_puts("[toolpods] the health line lacks a limit: the spindle is not watched\n");
            else health_ = w;
        }
        if (kernel::util::kstrcmp(line, "sag") == 0) {
            const auto number = [&](const char* key) { return static_cast<int32_t>(parse_long(field_value(rest, key, b, sizeof(b)), 0)); };
            Sag g{};
            g.twist = number("twist"); g.twist_level = number("twist_level"); g.droop = number("droop");
            g.twist_sure = number("twist_sure"); g.droop_sure = number("droop_sure");
            g.used = g.twist_sure > 0 && g.droop_sure > 0;
            if (!g.used) early_uart_puts("[toolpods] the sag line needs twist_sure and droop_sure\n");
            else sag_ = g;
        }
        if (kernel::util::kstrcmp(line, "changer") == 0) {
            Changer ch{};
            ch.gauge_zero = changer_.gauge_zero;
            const char* pod_id = field_value(rest, "pod", a, sizeof(a));
            for (size_t i = 0; pod_id && i < count_; ++i) {
                if (kernel::util::kstrcmp(pods_[i].id, pod_id) == 0) { ch.pod = i; ch.used = true; }
            }
            const long arm = parse_long(field_value(rest, "arm_axis", b, sizeof(b)), -1);
            struct { const char* key; float* to; } numbers[] = {
                {"park", &ch.park}, {"grip", &ch.grip}, {"swap", &ch.swap}, {"x", &ch.x}, {"y", &ch.y},
                {"z", &ch.z}, {"z_safe", &ch.z_safe}, {"longest", &ch.longest}};
            for (auto& n : numbers) {
                const char* v = field_value(rest, n.key, c, sizeof(c));
                if (v) *n.to = parse_float(v); else ch.used = false;   // a guess would crash the machine
            }
            ch.wide = parse_float(field_value(rest, "wide", c, sizeof(c)), 0.0f);
            ch.widest = parse_float(field_value(rest, "widest", c, sizeof(c)), 0.0f);
            struct { const char* key; char* to; } names[] = {
                {"unclamp", ch.unclamp}, {"clamped", ch.clamped}, {"unclamped", ch.unclamped}, {"empty", ch.empty},
                {"lower", ch.lower}, {"arm_up", ch.arm_up}, {"arm_down", ch.arm_down}, {"arm_locked", ch.arm_locked},
                {"rear", ch.rear}, {"rear_open", ch.rear_open}, {"rear_shut", ch.rear_shut}, {"in_line", ch.in_line},
                {"door", ch.door}, {"door_opened", ch.door_opened}, {"door_shut", ch.door_shut}};
            for (auto& n : names) {
                const char* v = field_value(rest, n.key, d, sizeof(d));
                kernel::util::k_snprintf(n.to, sizeof(ch.unclamp), "%s", v ? v : "");
            }
            ch.angle_mdeg = static_cast<int32_t>(parse_float(field_value(rest, "angle", e, sizeof(e))) * 1000.0f);
            // The horizontal changer requires an independent proof for each input.
            // In particular the two screen banks cannot share one feedback name.
            for (const auto& n : names) {
                if (!n.to[0]) ch.used = false;
                for (const auto& previous : names) {
                    if (&previous == &n) break;
                    if (kernel::util::kstrcmp(previous.to, n.to) == 0) ch.used = false;
                }
            }
            if (arm < 0 || arm >= static_cast<long>(motion::MAX_AXES) || ch.grip <= ch.park || ch.swap <= ch.grip ||
                pods_[ch.pod].motion_axis < 0) ch.used = false;
            if (!ch.used) { early_uart_puts("[toolpods] the changer line is not complete: tools are changed by hand\n"); continue; }
            ch.arm_axis = static_cast<uint8_t>(arm);
            changer_ = ch;
        }
    }
    return count_ != 0;
}

bool Service::select_station(size_t pod_idx, size_t station_idx) noexcept {
    kernel::core::ScopedLock lock(lock_);
    if (pod_idx >= count_) return false;   // range-check under the lock (count_ is mutated by load_tsv)
    auto& pod = pods_[pod_idx];
    if (station_idx >= pod.station_count) return false;
    const auto& station = pod.stations[station_idx];
    // Don't record a station the pod was refused permission to move to
    // (E-stop latched, axis still stopping).
    if (pod.motion_axis >= 0 && static_cast<size_t>(pod.motion_axis) < motion::MAX_AXES &&
        !motion::g_motion.move_to(static_cast<size_t>(pod.motion_axis), station.position_counts)) {
        return false;
    }
    pod.active_station = station_idx;
    if (station.virtual_tool > 0 && station.virtual_tool <= cnc::offsets::TOOL_OFFSET_COUNT) {
        (void)cnc::offsets::g_service.select_tool(static_cast<size_t>(station.virtual_tool - 1));
    }
    return true;
}

bool Service::select_station(const char* pod_id, size_t station_idx) noexcept {
    size_t idx = 0;
    return find_pod(pod_id, idx) && select_station(idx, station_idx);
}

bool Service::assign_virtual_tool(size_t pod_idx, size_t station_idx, uint16_t virtual_tool) noexcept {
    kernel::core::ScopedLock lock(lock_);
    if (pod_idx >= count_) return false;   // range-check under the lock
    auto& pod = pods_[pod_idx];
    if (station_idx >= pod.station_count) return false;
    pod.stations[station_idx].virtual_tool = virtual_tool;
    return true;
}

bool Service::trade_pockets(uint16_t a, uint16_t b) noexcept {
    size_t pod_a = 0, at_a = 0, pod_b = 0, at_b = 0;
    if (!lookup_virtual_tool(a, pod_a, at_a) || !lookup_virtual_tool(b, pod_b, at_b)) return false;
    kernel::core::ScopedLock lock(lock_);
    pods_[pod_a].stations[at_a].virtual_tool = b;
    pods_[pod_b].stations[at_b].virtual_tool = a;
    return true;
}

bool Service::assign_virtual_tool(const char* pod_id, size_t station_idx, uint16_t virtual_tool) noexcept {
    size_t idx = 0;
    return find_pod(pod_id, idx) && assign_virtual_tool(idx, station_idx, virtual_tool);
}

bool Service::set_locked(size_t pod_idx, bool locked) noexcept {
    kernel::core::ScopedLock lock_guard(lock_);
    if (pod_idx >= count_) return false;   // range-check under the lock
    pods_[pod_idx].locked = locked;
    return true;
}

bool Service::set_locked(const char* pod_id, bool locked) noexcept {
    size_t idx = 0;
    return find_pod(pod_id, idx) && set_locked(idx, locked);
}

bool Service::lookup_virtual_tool(uint16_t virtual_tool, size_t& pod_idx, size_t& station_idx) const noexcept {
    if (virtual_tool == 0) return false;   // an empty pocket is no tool
    kernel::core::ScopedLock lock(lock_);
    for (size_t i = 0; i < count_; ++i) {
        for (size_t j = 0; j < pods_[i].station_count; ++j) {
            if (pods_[i].stations[j].virtual_tool == virtual_tool) {
                pod_idx = i;
                station_idx = j;
                return true;
            }
        }
    }
    return false;
}

const Station* Service::active_station(size_t pod_idx) const noexcept {
    kernel::core::ScopedLock lock(lock_);
    if (pod_idx >= count_) return nullptr;
    const auto& pod = pods_[pod_idx];
    return pod.active_station < pod.station_count ? &pod.stations[pod.active_station] : nullptr;
}

const Station* Service::active_station(const char* pod_id) const noexcept {
    size_t idx = 0;
    return find_pod(pod_id, idx) ? active_station(idx) : nullptr;
}

// ---- Tool change wizard (first-cut: operator-confirmation flow) -----------
// The state machine is intentionally simple: request_tool_change() resolves
// the target pod+station via lookup_virtual_tool() and sits in Moving until
// the operator confirms with accept_tool_change(). accept then performs the
// real station change via select_station(). abort returns to Idle without
// touching the active station. The total_steps counter exists so the UI can
// render progress; for first-cut both Releasing and Picking are skipped.

namespace {
void copy_msg(char* dst, size_t dst_size, const char* src) noexcept {
    if (!dst || dst_size == 0) return;
    size_t i = 0;
    if (src) {
        for (; src[i] && i + 1 < dst_size; ++i) dst[i] = src[i];
    }
    dst[i] = '\0';
}
}  // namespace

Service::ChangeStatus Service::tool_change_state() const noexcept {
    kernel::core::ScopedLock lock(lock_);
    // Refresh current_tool against whatever the toolpod registry currently
    // reports as active so the UI always sees a live value, not a stale
    // capture from the last request_tool_change call.
    ChangeStatus snap = change_status_;
    for (size_t i = 0; i < count_; ++i) {
        if (const Station* st = (pods_[i].active_station < pods_[i].station_count)
                                 ? &pods_[i].stations[pods_[i].active_station]
                                 : nullptr;
            st && st->virtual_tool != 0) {
            snap.current_tool = st->virtual_tool;
            break;
        }
    }
    return snap;
}

bool Service::request_tool_change(uint32_t target_tool) noexcept {
    if (target_tool == 0 || target_tool > 0xFFFFu) return false;
    kernel::core::ScopedLock lock(lock_);
    change_status_.target_tool = static_cast<uint16_t>(target_tool);
    change_status_.target_resolved = false;
    change_status_.step = 0;
    change_status_.total_steps = 3;  // Moving → Verifying → Done
    // Resolve target → (pod, station) via the registry. Done inline rather
    // than calling lookup_virtual_tool because we already hold the lock.
    for (size_t i = 0; i < count_; ++i) {
        for (size_t j = 0; j < pods_[i].station_count; ++j) {
            if (pods_[i].stations[j].virtual_tool == target_tool) {
                change_status_.target_pod_idx = i;
                change_status_.target_station_idx = j;
                change_status_.target_resolved = true;
                break;
            }
        }
        if (change_status_.target_resolved) break;
    }
    if (!change_status_.target_resolved) {
        change_status_.state = ChangeState::Faulted;
        copy_msg(change_status_.message, sizeof(change_status_.message),
                 "target tool not assigned to any pod");
        return false;
    }
    change_status_.state = ChangeState::Moving;
    change_status_.step = 1;
    copy_msg(change_status_.message, sizeof(change_status_.message),
             "Manual tool change — verify pod, then ACCEPT");
    return true;
}

bool Service::abort_tool_change() noexcept {
    kernel::core::ScopedLock lock(lock_);
    change_status_.state = ChangeState::Idle;
    change_status_.step = 0;
    change_status_.target_tool = 0;
    change_status_.target_resolved = false;
    copy_msg(change_status_.message, sizeof(change_status_.message), "Aborted");
    return true;
}

bool Service::accept_tool_change() noexcept {
    // Resolve target inside the lock, then drop it before calling
    // select_station (which re-acquires) — same pattern probe_wizard_accept
    // uses on operator_api's lock.
    size_t pod_idx = 0, station_idx = 0;
    bool resolved = false;
    {
        kernel::core::ScopedLock lock(lock_);
        if (change_status_.state != ChangeState::Moving &&
            change_status_.state != ChangeState::Verifying) {
            return false;
        }
        if (!change_status_.target_resolved) return false;
        pod_idx = change_status_.target_pod_idx;
        station_idx = change_status_.target_station_idx;
        change_status_.state = ChangeState::Verifying;
        change_status_.step = 2;
        resolved = true;
    }
    bool ok = false;
    if (resolved) ok = select_station(pod_idx, station_idx);
    kernel::core::ScopedLock lock(lock_);
    if (ok) {
        change_status_.state = ChangeState::Done;
        change_status_.step = change_status_.total_steps;
        copy_msg(change_status_.message, sizeof(change_status_.message),
                 "Tool change confirmed");
    } else {
        change_status_.state = ChangeState::Faulted;
        copy_msg(change_status_.message, sizeof(change_status_.message),
                 "select_station failed");
    }
    return ok;
}

} // namespace machine::toolpods
