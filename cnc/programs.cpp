// SPDX-License-Identifier: MIT OR Apache-2.0

#include "programs.hpp"
#include "offsets.hpp"
#include "interpreter.hpp"
#include "../util.hpp"
#include "../util_math.hpp"
#include "program_stream.hpp"
#include "../miniOS.hpp"

namespace cnc::programs {

namespace {

using kernel::util::math::absf;
using kernel::util::math::sqrt_approx;
using kernel::util::math::sin_approx;
using kernel::util::math::cos_approx;
using kernel::util::math::atan2_approx;
using kernel::util::math::acos_approx;
using kernel::util::math::clampf;
using kernel::util::math::kPi;
using kernel::util::math::kTwoPi;

bool nearly_equal(float a, float b) {
    float delta = a - b;
    if (delta < 0.0f) delta = -delta;
    return delta < 0.0001f;
}

float arc_delta_for_mode(float start_angle, float end_angle, int motion_mode) {
    float delta = end_angle - start_angle;
    if (motion_mode == 2) {
        if (delta >= 0.0f) delta -= kTwoPi;
    } else {
        if (delta <= 0.0f) delta += kTwoPi;
    }
    return delta;
}

bool solve_arc_center_from_radius(float start_u, float start_v,
                                  float end_u, float end_v,
                                  float radius_word,
                                  int motion_mode,
                                  float& center_u, float& center_v) {
    const float chord_u = end_u - start_u;
    const float chord_v = end_v - start_v;
    const float chord = sqrt_approx(chord_u * chord_u + chord_v * chord_v);
    const float radius = absf(radius_word);
    if (chord <= 0.0f || radius < (chord * 0.5f)) return false;

    const float mid_u = (start_u + end_u) * 0.5f;
    const float mid_v = (start_v + end_v) * 0.5f;
    const float half = chord * 0.5f;
    const float height = sqrt_approx(radius * radius - half * half);
    const float perp_u = -chord_v / chord;
    const float perp_v = chord_u / chord;
    const float cand_u[2] = {mid_u + perp_u * height, mid_u - perp_u * height};
    const float cand_v[2] = {mid_v + perp_v * height, mid_v - perp_v * height};
    int best = 0;
    float best_score = -1.0f;
    const bool want_long = radius_word < 0.0f;
    for (int idx = 0; idx < 2; ++idx) {
        const float start_angle = atan2_approx(start_v - cand_v[idx], start_u - cand_u[idx]);
        const float end_angle = atan2_approx(end_v - cand_v[idx], end_u - cand_u[idx]);
        const float delta = arc_delta_for_mode(start_angle, end_angle, motion_mode);
        const bool long_arc = absf(delta) > kPi;
        const float score = long_arc == want_long ? absf(delta) : -absf(delta);
        if (score > best_score) {
            best_score = score;
            best = idx;
        }
    }
    center_u = cand_u[best];
    center_v = cand_v[best];
    return true;
}

char to_upper_ascii(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 32) : c;
}

float parse_float_token(const char* s, size_t& idx) {
    return kernel::util::parse_float_at(s, idx);
}

} // namespace

Store g_store;

Store::Store() {
    // Each one brings its own tool and starts from the reference point, so that it cuts
    // the same whatever ran before it. The simulator tests them on its block.
    add_seed("FACING.NGC",
             "(face 1 mm off a block, 80 x 80 mm)\n"
             "(program zero: centre of its top)\n"
             "G90 G21 G17 G54 G94 G40 G49 G80\n"
             "G28\n"
             "T9 M6 (40 mm shell mill)\n"
             "G43 H9\n"
             "S2500 M3 M8\n"
             "G0 X-66 Y-26\n"
             "G0 Z5\n"
             "G1 Z-1 F2000\n"
             "G1 X66 F1000\n"
             "G0 Y0\n"
             "G1 X-66\n"
             "G0 Y26\n"
             "G1 X66\n"
             "G0 Z100\n"
             "M5 M9\n"
             "M30\n");
    add_seed("POCKET.NGC",
             "(pocket 44 x 24 mm, 3 mm deep)\n"
             "(program zero: centre of the top of the work)\n"
             "G90 G21 G17 G54 G94 G40 G49 G80\n"
             "G28\n"
             "T1 M6 (10 mm end mill)\n"
             "G43 H1\n"
             "S4000 M3 M8\n"
             "G0 X-17 Y0\n"
             "G0 Z5\n"
             "G1 Z-3 F250\n"
             "G1 X17 F900\n"
             "G1 Y7\n"
             "G1 X-17\n"
             "G1 Y-7\n"
             "G1 X17\n"
             "G1 Y0\n"
             "G0 Z100\n"
             "M5 M9\n"
             "M30\n");
    add_seed("DRILL.NGC",
             "(four holes, 5 mm, 15 mm deep, 40 mm apart)\n"
             "(program zero: centre of the top of the work)\n"
             "G90 G21 G17 G54 G94 G40 G49 G80\n"
             "G28\n"
             "T13 M6 (5 mm drill)\n"
             "G43 H13\n"
             "S3000 M3 M8\n"
             "G0 X-20 Y-20\n"
             "G0 Z5\n"
             "G99 G81 X-20 Y-20 Z-15 R3 F300\n"
             "X20\n"
             "Y20\n"
             "X-20\n"
             "G80\n"
             "G0 Z100\n"
             "M5 M9\n"
             "M30\n");
    for (size_t channel = 0; channel < MAX_CHANNELS; ++channel) {
        channels_[channel].selected = 0;
        channels_[channel].loaded = 0;
    }
}

size_t Store::selected(size_t channel) const noexcept {
    return channel < MAX_CHANNELS ? channels_[channel].selected : 0;
}

size_t Store::loaded(size_t channel) const noexcept {
    return channel < MAX_CHANNELS ? channels_[channel].loaded : 0;
}

const ProgramEntry* Store::selected_program(size_t channel) const noexcept {
    if (channel >= MAX_CHANNELS) return nullptr;
    const size_t idx = channels_[channel].selected;
    return idx < count_ ? &programs_[idx] : nullptr;
}

ProgramEntry* Store::selected_program(size_t channel) noexcept {
    if (channel >= MAX_CHANNELS) return nullptr;
    const size_t idx = channels_[channel].selected;
    return idx < count_ ? &programs_[idx] : nullptr;
}

const ProgramEntry* Store::loaded_program(size_t channel) const noexcept {
    if (channel >= MAX_CHANNELS) return nullptr;
    const size_t idx = channels_[channel].loaded;
    return idx < count_ ? &programs_[idx] : nullptr;
}

ProgramEntry* Store::loaded_program(size_t channel) noexcept {
    if (channel >= MAX_CHANNELS) return nullptr;
    const size_t idx = channels_[channel].loaded;
    return idx < count_ ? &programs_[idx] : nullptr;
}

bool Store::select(size_t channel, size_t idx) noexcept {
    if (channel >= MAX_CHANNELS || idx >= count_) return false;
    // A running program stays the one on the screen until it has ended.
    if (interp::g_runtime.executing(channel)) return false;
    kernel::core::ScopedLock lock(lock_);
    channels_[channel].selected = idx;
    return true;
}

bool Store::clear_selection(size_t channel) noexcept {
    if (channel >= MAX_CHANNELS || interp::g_runtime.executing(channel)) return false;
    kernel::core::ScopedLock lock(lock_);
    channels_[channel].selected = MAX_PROGRAMS;
    channels_[channel].loaded = MAX_PROGRAMS;
    return true;
}

bool Store::find_by_name_locked(const char* name, size_t& out_idx) const noexcept {
    if (!name) return false;
    for (size_t i = 0; i < count_; ++i) {
        if (kernel::util::kstrcmp(programs_[i].name, name) == 0) {
            out_idx = i;
            return true;
        }
    }
    return false;
}

bool Store::find_by_name(const char* name, size_t& out_idx) const noexcept {
    // Public entry: lock so a concurrent write_program/scan_filesystem can't
    // change count_ or rewrite a name[] mid-scan (callers run on the jobs/MDI/
    // CLI threads). write_program already holds the lock and uses the _locked
    // variant directly to avoid re-entering the non-recursive spinlock.
    kernel::core::ScopedLock lock(lock_);
    return find_by_name_locked(name, out_idx);
}

bool Store::write_program(const char* name, const char* text) noexcept {
    return text && write_program(name, text, kernel::util::kstrlen(text));
}

bool Store::write_program(const char* name, const char* text, size_t size) noexcept {
    return put(name, name, text, size, size);
}

bool Store::add_file(const char* name, const char* path, size_t size, const char* head, size_t head_size) noexcept {
    if (!head || size > MAX_FILE_SIZE || head_size > size) return false;
    // The part in memory ends with a whole line.
    if (head_size < size) while (head_size > 0 && head[head_size - 1] != '\n' && head[head_size - 1] != '\r') --head_size;
    return put(name, path, head, head_size, size);
}

bool Store::put(const char* name, const char* path, const char* text, size_t head_size, size_t size) noexcept {
    if (!name || !path || !text || head_size >= MAX_PROGRAM_SIZE) return false;
    kernel::core::ScopedLock lock(lock_);
    size_t idx = 0;
    if (!find_by_name_locked(name, idx)) {   // already holding lock_
        if (count_ >= MAX_PROGRAMS) return false;
        idx = count_++;
    }
    // Never change the text a channel is executing.
    for (size_t c = 0; c < MAX_CHANNELS; ++c) {
        if (channels_[c].loaded == idx && interp::g_runtime.executing(c)) return false;
    }
    interp::g_runtime.program_changed(idx);
    kernel::util::safe_strcpy(programs_[idx].name, name, sizeof(programs_[idx].name));
    kernel::util::safe_strcpy(programs_[idx].path, path, sizeof(programs_[idx].path));
    programs_[idx].text_size = size;
    programs_[idx].head_size = head_size;
    for (size_t i = 0; i < head_size; ++i) programs_[idx].text[i] = text[i];
    programs_[idx].text[head_size] = '\0';
    programs_[idx].loaded = true;
    (void)parse_preview(programs_[idx]);
    return true;
}

bool Store::open_selected() noexcept {
    return open_selected(0);
}

bool Store::open_selected(size_t channel) noexcept {
    if (channel >= MAX_CHANNELS || interp::g_runtime.executing(channel)) return false;
    kernel::core::ScopedLock lock(lock_);
    const size_t selected_idx = channels_[channel].selected;
    if (selected_idx >= count_) return false;
    programs_[selected_idx].loaded = true;
    channels_[channel].loaded = selected_idx;
    (void)parse_preview(programs_[selected_idx]);
    return true;
}

bool Store::selected_preview(size_t channel, Preview& out) const noexcept {
    kernel::core::ScopedLock lock(lock_);
    const auto* entry = selected_program(channel);
    if (!entry) return false;
    out = entry->preview;
    return true;
}

bool Store::rebuild_preview(size_t idx) noexcept {
    if (idx >= count_) return false;
    kernel::core::ScopedLock lock(lock_);
    return parse_preview(programs_[idx]);
}

namespace {

bool path_basename_is_ngc(const char* path) noexcept {
    if (!path) return false;
    size_t n = 0;
    while (path[n] != '\0') ++n;
    if (n < 4) return false;
    const char* ext = path + (n - 4);
    auto lower = [](char c) -> char {
        return (c >= 'A' && c <= 'Z') ? char(c + 32) : c;
    };
    return ext[0] == '.' && lower(ext[1]) == 'n' && lower(ext[2]) == 'g' && lower(ext[3]) == 'c';
}

const char* path_basename(const char* path) noexcept {
    const char* base = path;
    for (const char* p = path; *p; ++p) {
        if (*p == '/' || *p == '\\') base = p + 1;
    }
    return base;
}

struct ScanCtx {
    Store* store;
    kernel::hal::FileSystemOps* fs;
    size_t loaded;
};

bool adopt_file(const kernel::hal::FileSystemOps::Entry& e, void* user) noexcept {
    auto* ctx = static_cast<ScanCtx*>(user);
    if (e.is_dir || e.size == 0 || !path_basename_is_ngc(e.name)) return true;
    static char head[MAX_PROGRAM_SIZE];
    const size_t want = e.size < MAX_PROGRAM_SIZE ? e.size : MAX_PROGRAM_SIZE - 1;
    size_t got = 0;
    if (ctx->fs->read_at(e.name, 0, head, want, &got) && got == want &&
        ctx->store->add_file(path_basename(e.name), e.name, e.size, head, want)) {
        ++ctx->loaded;
    } else if (auto* uart = kernel::g_platform->get_uart_ops()) {
        char msg[160];
        kernel::util::k_snprintf(msg, sizeof(msg), "[programs] %s (%zu bytes) not taken: unreadable, over 1024 MB, or no slot left\n",
                                 e.name, e.size);
        uart->puts(msg);
    }
    return true;
}

}  // namespace

size_t Store::scan_filesystem() noexcept {
    ScanCtx ctx{this, kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr, 0};
    if (ctx.fs) (void)ctx.fs->list("", &adopt_file, &ctx);
    return ctx.loaded;
}

bool Store::add_seed(const char* name, const char* text) noexcept {
    if (count_ >= MAX_PROGRAMS) return false;
    ProgramEntry& e = programs_[count_++];
    kernel::util::safe_strcpy(e.name, name, sizeof(e.name));
    kernel::util::safe_strcpy(e.path, name, sizeof(e.path));
    e.text_size = kernel::util::kstrlen(text);
    if (e.text_size >= MAX_PROGRAM_SIZE) e.text_size = MAX_PROGRAM_SIZE - 1;
    for (size_t i = 0; i < e.text_size; ++i) e.text[i] = text[i];
    e.text[e.text_size] = '\0';
    e.head_size = e.text_size;
    e.loaded = true;
    return parse_preview(e);
}

bool Store::parse_preview(ProgramEntry& entry) noexcept {
    entry.preview.point_count = 0;
    entry.preview.motion_blocks = 0;
    entry.preview.parsed_lines = 0;
    entry.preview.valid = false;
    entry.preview.truncated = entry.large();
    entry.preview.rapid_length_mm = 0.0f;
    entry.preview.cut_length_mm = 0.0f;
    entry.preview.estimated_time_s = 0.0f;

    size_t active_work = offsets::g_service.active_work();
    auto work_off = [&](size_t w) -> render::gles1::Vec3f {
        if (w >= offsets::WORK_OFFSET_COUNT) return {0.0f, 0.0f, 0.0f};
        const auto& all = offsets::g_service;
        return {all.zero(w, 0), all.zero(w, 1), all.zero(w, 2)};
    };
    render::gles1::Vec3f wcs = work_off(active_work);
    entry.preview.active_work_offset = active_work;
    entry.preview.work_offset_mm = wcs;

    // Machine coordinates (mm) and G92 shift (mm).
    float x = wcs.x;
    float y = wcs.y;
    float z = wcs.z;
    float g92_x = 0.0f;
    float g92_y = 0.0f;
    float g92_z = 0.0f;
    bool absolute = true;
    bool inch_mode = false;
    int motion_mode = 1;
    int plane = 17;
    int canned_cycle = 0;   // 0=off, 81=drill, 82=dwell drill, 83=peck drill
    bool retract_r_plane = false; // false=G98 (initial Z), true=G99 (R plane)
    float cycle_r = 0.0f;
    float cycle_z = 0.0f;
    float cycle_q = 0.0f;
    float feed_mm_min = 500.0f;
    constexpr float kRapidMmMin = 6000.0f;
    bool first = true;
    render::gles1::Vec3f last_pt{wcs.x, wcs.y, wcs.z};

    const char* s = entry.text.data();
    size_t i = 0;

    auto push_point = [&](float px, float py, float pz, uint8_t mode) {
        if (entry.preview.point_count >= MAX_PREVIEW_POINTS) {
            entry.preview.truncated = true;
            return;
        }
        if (!first) {
            const float dx = px - last_pt.x;
            const float dy = py - last_pt.y;
            const float dz = pz - last_pt.z;
            const float seg_len = sqrt_approx(dx * dx + dy * dy + dz * dz);
            if (mode == PREVIEW_MODE_RAPID) {
                entry.preview.rapid_length_mm += seg_len;
                entry.preview.estimated_time_s += (seg_len / kRapidMmMin) * 60.0f;
            } else if (mode == PREVIEW_MODE_LINEAR || mode == PREVIEW_MODE_ARC) {
                entry.preview.cut_length_mm += seg_len;
                const float f = feed_mm_min > 1.0f ? feed_mm_min : 500.0f;
                entry.preview.estimated_time_s += (seg_len / f) * 60.0f;
            }
        }
        const size_t idx = entry.preview.point_count++;
        auto& p = entry.preview.points[idx];
        p = {px, py, pz};
        entry.preview.point_modes[idx] = mode;
        last_pt = p;
        if (first) {
            entry.preview.min = p;
            entry.preview.max = p;
            first = false;
        } else {
            if (px < entry.preview.min.x) entry.preview.min.x = px;
            if (py < entry.preview.min.y) entry.preview.min.y = py;
            if (pz < entry.preview.min.z) entry.preview.min.z = pz;
            if (px > entry.preview.max.x) entry.preview.max.x = px;
            if (py > entry.preview.max.y) entry.preview.max.y = py;
            if (pz > entry.preview.max.z) entry.preview.max.z = pz;
        }
    };

    push_point(wcs.x, wcs.y, wcs.z, PREVIEW_MODE_ORIGIN);
    while (s[i] != '\0') {
        while (s[i] == ' ' || s[i] == '\t' || s[i] == '\r' || s[i] == '\n') ++i;
        if (s[i] == '\0') break;

        // Optional block delete '/' skips the line.
        if (s[i] == '/' || s[i] == '%') {
            while (s[i] != '\0' && s[i] != '\n') ++i;
            continue;
        }

        ++entry.preview.parsed_lines;
        float nx = x;
        float ny = y;
        float nz = z;
        float i_off = 0.0f;
        float j_off = 0.0f;
        float k_off = 0.0f;
        float r_word = 0.0f;
        float q_word = 0.0f;
        bool saw_x = false;
        bool saw_y = false;
        bool saw_z = false;
        bool saw_rotary = false;
        bool has_i = false;
        bool has_j = false;
        bool has_k = false;
        bool has_r = false;
        bool has_q = false;
        bool machine_coords = false;
        bool g92_set = false;
        bool g92_cancel = false;
        float raw_x = 0.0f, raw_y = 0.0f, raw_z = 0.0f;

        while (s[i] != '\0' && s[i] != '\n') {
            if (s[i] == ' ' || s[i] == '\t' || s[i] == '\r') { ++i; continue; }
            if (s[i] == ';') {
                while (s[i] != '\0' && s[i] != '\n') ++i;
                break;
            }
            if (s[i] == '(') {
                ++i;
                while (s[i] != '\0' && s[i] != '\n' && s[i] != ')') ++i;
                if (s[i] == ')') ++i;
                continue;
            }
            const char word = to_upper_ascii(s[i++]);
            const float unit_scale = inch_mode ? 25.4f : 1.0f;
            if (word == 'G') {
                size_t tmp = i;
                const float gv = parse_float_token(s, tmp);
                const int g = static_cast<int>(gv);
                const int frac = static_cast<int>((gv - static_cast<float>(g)) * 10.0f + 0.5f);
                if (g == 90) absolute = true;
                else if (g == 91) absolute = false;
                else if (g == 20) inch_mode = true;
                else if (g == 21) inch_mode = false;
                else if (g == 0 || g == 1 || g == 2 || g == 3) {
                    motion_mode = g;
                    canned_cycle = 0;
                } else if (g == 17 || g == 18 || g == 19) plane = g;
                else if (g == 53) machine_coords = true;
                else if (g >= 54 && g <= 59) {
                    active_work = static_cast<size_t>(g - 54);
                    wcs = work_off(active_work);
                    entry.preview.active_work_offset = active_work;
                    entry.preview.work_offset_mm = wcs;
                } else if (g == 80) canned_cycle = 0;
                else if (g == 81 || g == 82 || g == 83) canned_cycle = g;
                else if (g == 98) retract_r_plane = false;
                else if (g == 99) retract_r_plane = true;
                else if (g == 92) {
                    if (frac == 1) g92_cancel = true;
                    else           g92_set = true;
                }
                i = tmp;
            } else if (word == 'F') {
                const float f = parse_float_token(s, i) * unit_scale;
                if (f > 0.0f) feed_mm_min = f;
            } else if (word == 'X') {
                raw_x = parse_float_token(s, i) * unit_scale;
                saw_x = true;
            } else if (word == 'Y') {
                raw_y = parse_float_token(s, i) * unit_scale;
                saw_y = true;
            } else if (word == 'Z') {
                raw_z = parse_float_token(s, i) * unit_scale;
                saw_z = true;
            } else if (word == 'A' || word == 'B' || word == 'C') {
                (void)parse_float_token(s, i);
                saw_rotary = true;
            } else if (word == 'I') {
                i_off = parse_float_token(s, i) * unit_scale;
                has_i = true;
            } else if (word == 'J') {
                j_off = parse_float_token(s, i) * unit_scale;
                has_j = true;
            } else if (word == 'K') {
                k_off = parse_float_token(s, i) * unit_scale;
                has_k = true;
            } else if (word == 'R') {
                r_word = parse_float_token(s, i) * unit_scale;
                has_r = true;
            } else if (word == 'Q') {
                q_word = parse_float_token(s, i) * unit_scale;
                has_q = true;
            } else if (word == 'N' || word == 'M' || word == 'S' || word == 'T' ||
                       word == 'H' || word == 'P' || word == 'D' || word == 'L') {
                (void)parse_float_token(s, i);
            }
        }

        if (g92_cancel) {
            g92_x = g92_y = g92_z = 0.0f;
            continue;
        }
        if (g92_set) {
            if (saw_x) g92_x = x - wcs.x - raw_x;
            if (saw_y) g92_y = y - wcs.y - raw_y;
            if (saw_z) g92_z = z - wcs.z - raw_z;
            continue;
        }

        const float ox = machine_coords ? 0.0f : (wcs.x + g92_x);
        const float oy = machine_coords ? 0.0f : (wcs.y + g92_y);
        const float oz = machine_coords ? 0.0f : (wcs.z + g92_z);

        if (saw_x) nx = absolute ? (raw_x + ox) : (x + raw_x);
        if (saw_y) ny = absolute ? (raw_y + oy) : (y + raw_y);
        if (saw_z) nz = absolute ? (raw_z + oz) : (z + raw_z);

        const bool saw_linear = saw_x || saw_y || saw_z;

        // Canned drilling cycles (G81/G82/G83): rapid XY, rapid R, feed Z, retract.
        if (canned_cycle != 0 && (saw_x || saw_y || saw_z || has_r)) {
            const float init_z = z;
            if (has_r) cycle_r = absolute ? (r_word + oz) : (z + r_word);
            if (saw_z) cycle_z = nz;
            if (has_q && q_word > 0.0f) cycle_q = q_word;

            push_point(nx, ny, init_z, PREVIEW_MODE_RAPID);
            push_point(nx, ny, cycle_r, PREVIEW_MODE_RAPID);
            if (canned_cycle == 83 && cycle_q > 0.0f && cycle_z < cycle_r) {
                float cur_z = cycle_r;
                for (int peck = 0; peck < 32 && cur_z > cycle_z + 0.001f; ++peck) {
                    cur_z -= cycle_q;
                    if (cur_z < cycle_z) cur_z = cycle_z;
                    push_point(nx, ny, cur_z, PREVIEW_MODE_LINEAR);
                    push_point(nx, ny, cycle_r, PREVIEW_MODE_RAPID);
                }
            } else {
                push_point(nx, ny, cycle_z, PREVIEW_MODE_LINEAR);
            }
            const float retract_z = retract_r_plane ? cycle_r : init_z;
            push_point(nx, ny, retract_z, PREVIEW_MODE_RAPID);
            x = nx;
            y = ny;
            z = retract_z;
            ++entry.preview.motion_blocks;
            while (s[i] == '\n' || s[i] == '\r') ++i;
            continue;
        }

        const bool is_arc_mode = (motion_mode == 2 || motion_mode == 3);
        const bool has_arc_center_hint =
            (plane == 17 && (has_i || has_j)) ||
            (plane == 18 && (has_i || has_k)) ||
            (plane == 19 && (has_j || has_k)) ||
            has_r;
        const bool full_circle_cmd = is_arc_mode && has_arc_center_hint && !has_r &&
            nearly_equal(nx, x) && nearly_equal(ny, y) && nearly_equal(nz, z);

        if ((saw_linear && (!nearly_equal(nx, x) || !nearly_equal(ny, y) || !nearly_equal(nz, z))) ||
            full_circle_cmd) {
            if (is_arc_mode) {
                // Right-handed plane axes (u, v) so u x v = +normal:
                //   G17 (XY): u=X, v=Y, lin=Z (I, J)
                //   G18 (XZ): u=Z, v=X, lin=Y (K, I) — Z x X = +Y!
                //   G19 (YZ): u=Y, v=Z, lin=X (J, K)
                float start_u = x, start_v = y;
                float end_u = nx, end_v = ny;
                float center_u = 0.0f, center_v = 0.0f;
                bool have_center = false;
                if (plane == 17) {
                    start_u = x; start_v = y; end_u = nx; end_v = ny;
                    if (has_i || has_j) {
                        center_u = x + i_off;
                        center_v = y + j_off;
                        have_center = true;
                    }
                } else if (plane == 18) {
                    start_u = z; start_v = x; end_u = nz; end_v = nx;
                    if (has_k || has_i) {
                        center_u = z + k_off;
                        center_v = x + i_off;
                        have_center = true;
                    }
                } else {
                    start_u = y; start_v = z; end_u = ny; end_v = nz;
                    if (has_j || has_k) {
                        center_u = y + j_off;
                        center_v = z + k_off;
                        have_center = true;
                    }
                }
                if (!have_center && has_r) {
                    have_center = solve_arc_center_from_radius(start_u, start_v, end_u, end_v,
                                                               r_word, motion_mode, center_u, center_v);
                }
                if (have_center) {
                    const float start_angle = atan2_approx(start_v - center_v, start_u - center_u);
                    const float end_angle = atan2_approx(end_v - center_v, end_u - center_u);
                    const float delta = arc_delta_for_mode(start_angle, end_angle, motion_mode);
                    const float radius = sqrt_approx((start_u - center_u) * (start_u - center_u) +
                                                     (start_v - center_v) * (start_v - center_v));
                    constexpr float kChordTolModelUnits = 0.05f;
                    int segments = 4;
                    if (radius > kChordTolModelUnits) {
                        const float ratio = 1.0f - kChordTolModelUnits / radius;
                        const float theta_max = 2.0f * acos_approx(ratio);
                        if (theta_max > 1e-4f) {
                            const float n = absf(delta) / theta_max;
                            int want = static_cast<int>(n) + 1;
                            if (want < 4) want = 4;
                            if (want > 128) want = 128;
                            segments = want;
                        }
                    }
                    for (int seg = 1; seg <= segments; ++seg) {
                        const float t = static_cast<float>(seg) / static_cast<float>(segments);
                        const float angle = start_angle + delta * t;
                        float px = nx;
                        float py = ny;
                        float pz = nz;
                        if (plane == 17) {
                            px = center_u + radius * cos_approx(angle);
                            py = center_v + radius * sin_approx(angle);
                            pz = z + (nz - z) * t;
                        } else if (plane == 18) {
                            pz = center_u + radius * cos_approx(angle);
                            px = center_v + radius * sin_approx(angle);
                            py = y + (ny - y) * t;
                        } else {
                            py = center_u + radius * cos_approx(angle);
                            pz = center_v + radius * sin_approx(angle);
                            px = x + (nx - x) * t;
                        }
                        push_point(px, py, pz, PREVIEW_MODE_ARC);
                    }
                } else {
                    push_point(nx, ny, nz, PREVIEW_MODE_LINEAR);
                }
            } else {
                const uint8_t mode = (motion_mode == 0) ? PREVIEW_MODE_RAPID : PREVIEW_MODE_LINEAR;
                push_point(nx, ny, nz, mode);
            }
            x = nx;
            y = ny;
            z = nz;
            ++entry.preview.motion_blocks;
        } else if (saw_rotary) {
            ++entry.preview.motion_blocks;
        }

        while (s[i] == '\n' || s[i] == '\r') ++i;
    }

    entry.preview.valid = entry.preview.point_count >= 2;
    if (entry.preview.valid) {
        render::gles1::register_polyline_modes(
            entry.preview.points.data(),
            entry.preview.point_modes.data(),
            entry.preview.point_count);
    }
    return entry.preview.valid;
}

} // namespace cnc::programs
