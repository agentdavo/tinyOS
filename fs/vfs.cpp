// SPDX-License-Identifier: MIT OR Apache-2.0

#include "vfs.hpp"

#include "../core.hpp"
#include "../miniOS.hpp"
#include "../util.hpp"

#include <cstring>

// External .incbin symbols. Declared in the same shape as kernel/main.cpp.
// Keeping them inside this TU makes the VFS the single place that knows
// the `_binary_*` naming convention — no other file has to import those.
// Must stay at global scope: GCC 15 gives extern "C" declarations inside
// an unnamed namespace internal linkage, so they'd mangle and fail to link.
extern "C" {
extern const char _binary_embedded_ui_tsv_start[];
extern const char _binary_embedded_ui_tsv_end[];
extern const char _binary_kinematic_mill3_tsv_start[];
extern const char _binary_kinematic_mill3_tsv_end[];
extern const char _binary_kinematic_millturn_tsv_start[];
extern const char _binary_kinematic_millturn_tsv_end[];
extern const char _binary_kinematic_mill5_tsv_start[];
extern const char _binary_kinematic_mill5_tsv_end[];
extern const char _binary_kinematic_default_5axis_tsv_start[];
extern const char _binary_kinematic_default_5axis_tsv_end[];
// Machine template meshes (devices/embedded_machine_meshes.S, generated).
#define X(stem, path) extern const char _binary_##stem##_start[]; \
                      extern const char _binary_##stem##_end[];
#include "fs/embedded_machine_meshes.inc"
#undef X
extern const char _binary_embedded_tool_library_tsv_start[];
extern const char _binary_embedded_tool_library_tsv_end[];
extern const char _binary_embedded_toolpods_tsv_start[];
extern const char _binary_embedded_toolpods_tsv_end[];
extern const char _binary_embedded_pallets_tsv_start[];
extern const char _binary_embedded_pallets_tsv_end[];
extern const char _binary_embedded_jobs_tsv_start[];
extern const char _binary_embedded_jobs_tsv_end[];
extern const char _binary_demo_box_obj_start[];
extern const char _binary_demo_box_obj_end[];
extern const char _binary_demo_part_stl_start[];
extern const char _binary_demo_part_stl_end[];
}

namespace kernel::vfs {

namespace {

struct Entry {
    char path[kMaxPathLen] = {};
    const char* data = nullptr;
    size_t size = 0;
};

Entry g_entries[kMaxEntries] = {};
size_t g_count = 0;
kernel::core::Spinlock g_vfs_lock;

int find_index_locked(const char* path) noexcept {
    if (!path) return -1;
    for (size_t i = 0; i < g_count; ++i) {
        if (std::strcmp(g_entries[i].path, path) == 0) return static_cast<int>(i);
    }
    return -1;
}

bool register_blob_locked(const char* path, const char* data, size_t size) noexcept {
    if (!path || !*path || !data || size == 0) return false;
    if (std::strlen(path) >= kMaxPathLen) return false;
    int idx = find_index_locked(path);
    if (idx < 0) {
        if (g_count >= kMaxEntries) return false;
        idx = static_cast<int>(g_count);
        Entry& e = g_entries[idx];
        size_t n = 0;
        while (path[n] && n + 1 < kMaxPathLen) { e.path[n] = path[n]; ++n; }
        e.path[n] = '\0';
        e.data = data;
        e.size = size;
        ++g_count;
        return true;
    }
    // Path is immutable once published so external snapshots holding `path`
    // pointers into g_entries[idx].path never observe torn bytes.
    Entry& e = g_entries[idx];
    e.data = data;
    e.size = size;
    return true;
}

// Helper: register a .incbin blob given start/end pointers. Empty blobs
// (start == end, which happens when the .S file ships an empty section)
// are skipped rather than registered as zero-length — zero-length entries
// would just confuse later lookups that assume non-empty means present.
void register_embedded(const char* path, const char* start, const char* end) noexcept {
    if (!start || !end || end <= start) return;
    (void)register_blob(path, start, static_cast<size_t>(end - start));
}

}  // namespace

bool register_blob(const char* path, const char* data, size_t size) noexcept {
    if (!path || !*path || !data || size == 0) return false;
    if (std::strlen(path) >= kMaxPathLen) return false;
    kernel::core::ScopedLock lock(g_vfs_lock);
    return register_blob_locked(path, data, size);
}

bool lookup(const char* path, const char*& data_out, size_t& size_out) noexcept {
    kernel::core::ScopedLock lock(g_vfs_lock);
    const int idx = find_index_locked(path);
    if (idx < 0) { data_out = nullptr; size_out = 0; return false; }
    data_out = g_entries[idx].data;
    size_out = g_entries[idx].size;
    return true;
}

void walk(const char* prefix, WalkFn fn, void* user) noexcept {
    if (!fn) return;
    struct WalkSnap {
        const char* path;
        const char* data;
        size_t size;
    };
    WalkSnap snap[kMaxEntries];
    size_t snap_count = 0;
    const size_t plen = prefix ? std::strlen(prefix) : 0;
    {
        kernel::core::ScopedLock lock(g_vfs_lock);
        for (size_t i = 0; i < g_count; ++i) {
            if (plen == 0 || std::strncmp(g_entries[i].path, prefix, plen) == 0) {
                snap[snap_count++] = {g_entries[i].path, g_entries[i].data, g_entries[i].size};
            }
        }
    }
    // Invoke callbacks outside g_vfs_lock so callers that re-enter VFS
    // (or acquire other locks) cannot deadlock. `snap[i].path` points into
    // static immutable g_entries[idx].path so callers retaining it stay valid.
    for (size_t i = 0; i < snap_count; ++i) {
        if (!fn(snap[i].path, snap[i].data, snap[i].size, user)) return;
    }
}

size_t entry_count() noexcept {
    kernel::core::ScopedLock lock(g_vfs_lock);
    return g_count;
}

void register_embedded_defaults() noexcept {
    register_embedded("system/ui/embedded_ui.tsv",
                      _binary_embedded_ui_tsv_start, _binary_embedded_ui_tsv_end);
    register_embedded("system/machine/kinematic_mill3.tsv",
                      _binary_kinematic_mill3_tsv_start, _binary_kinematic_mill3_tsv_end);
    register_embedded("system/machine/kinematic_millturn.tsv",
                      _binary_kinematic_millturn_tsv_start, _binary_kinematic_millturn_tsv_end);
    register_embedded("system/machine/kinematic_mill5.tsv",
                      _binary_kinematic_mill5_tsv_start, _binary_kinematic_mill5_tsv_end);
    register_embedded("system/machine/kinematic_default_5axis.tsv",
                      _binary_kinematic_default_5axis_tsv_start, _binary_kinematic_default_5axis_tsv_end);
    // Template meshes, so the built-in machines render without an SD card.
#define X(stem, path) register_embedded(path, _binary_##stem##_start, _binary_##stem##_end);
#include "fs/embedded_machine_meshes.inc"
#undef X
    register_embedded("system/machine/embedded_tool_library.tsv",
                      _binary_embedded_tool_library_tsv_start, _binary_embedded_tool_library_tsv_end);
    register_embedded("system/machine/embedded_toolpods.tsv",
                      _binary_embedded_toolpods_tsv_start, _binary_embedded_toolpods_tsv_end);
    register_embedded("system/machine/embedded_pallets.tsv",
                      _binary_embedded_pallets_tsv_start, _binary_embedded_pallets_tsv_end);
    register_embedded("system/machine/embedded_jobs.tsv",
                      _binary_embedded_jobs_tsv_start, _binary_embedded_jobs_tsv_end);
    register_embedded("system/machine/demo_box.obj",
                      _binary_demo_box_obj_start, _binary_demo_box_obj_end);
    register_embedded("system/machine/demo_part.stl",
                      _binary_demo_part_stl_start, _binary_demo_part_stl_end);
}

namespace {

// Per-file buffer pool for FS-backed entries. Kept simple — a contiguous
// arena allocated lazily on first mount. The VFS only registers pointers;
// the arena owns the bytes. Sized generously for a whole machine bundle
// (kinematic TSVs + a few MB of STL parts).
constexpr size_t kArenaBytes = 8 * 1024 * 1024;  // 8 MiB
alignas(8) char g_fs_arena[kArenaBytes];
size_t g_fs_arena_used = 0;

char* arena_alloc(size_t n) noexcept {
    if (g_fs_arena_used + n > kArenaBytes) return nullptr;
    char* p = &g_fs_arena[g_fs_arena_used];
    g_fs_arena_used += n;
    return p;
}

struct ScanCtx {
    kernel::hal::FileSystemOps* fs;
    size_t loaded;
};

// Called by the HAL backend's list() for every file in the tree. Each
// regular file's bytes are pulled into the arena and registered in the
// VFS under its full path. Directories are ignored (the flat VFS doesn't
// care about them — only leaf files).
bool scan_cb(const kernel::hal::FileSystemOps::Entry& entry, void* user) noexcept {
    auto* ctx = static_cast<ScanCtx*>(user);
    if (entry.is_dir) return true;
    if (entry.size == 0 || entry.size > kArenaBytes) return true;
    // Programs belong to the program store, which reads them itself.
    const size_t len = std::strlen(entry.name);
    if (len > 4 && entry.name[len - 4] == '.' && (entry.name[len - 3] | 32) == 'n' &&
        (entry.name[len - 2] | 32) == 'g' && (entry.name[len - 1] | 32) == 'c') return true;
    char* buf = nullptr;
    size_t alloc_end = 0;
    {
        kernel::core::ScopedLock lock(g_vfs_lock);
        buf = arena_alloc(entry.size);
        alloc_end = g_fs_arena_used;
    }
    if (!buf) return false;  // arena full — stop walking
    size_t got = 0;
    if (!ctx->fs->read(entry.name, buf, entry.size, &got) || got == 0) {
        // Roll back the allocation if nobody else bumped the arena.
        kernel::core::ScopedLock lock(g_vfs_lock);
        if (g_fs_arena_used == alloc_end) g_fs_arena_used -= entry.size;
        return true;
    }
    (void)register_blob(entry.name, buf, got);
    ++ctx->loaded;
    return true;
}

}  // namespace

// Writable shadow arena. Distinct from `g_fs_arena` so an in-memory write
// can update an existing blob (in place if it fits, else by appending) without
// disturbing the read-only FS-mount cache that lives in `g_fs_arena`.
namespace {
constexpr size_t kWriteArenaBytes = 256 * 1024;  // 256 KiB suffices for setup.cfg + a few small blobs
alignas(8) char g_write_arena[kWriteArenaBytes];
size_t g_write_arena_used = 0;

// Track each VFS path that points into g_write_arena along with the slot
// size, so a re-write of the same path can reuse the existing slot when
// the new payload is no larger.
struct WriteSlot {
    char path[kMaxPathLen]{};
    char* data = nullptr;
    size_t capacity = 0;
};
constexpr size_t kMaxWriteSlots = 16;
WriteSlot g_write_slots[kMaxWriteSlots]{};
size_t g_write_slot_count = 0;

WriteSlot* find_write_slot(const char* path) noexcept {
    for (size_t i = 0; i < g_write_slot_count; ++i) {
        if (std::strcmp(g_write_slots[i].path, path) == 0) return &g_write_slots[i];
    }
    return nullptr;
}
}  // namespace

bool write_blob(const char* path, const void* buf, size_t bytes, bool* persistent_out) noexcept {
    if (persistent_out) *persistent_out = false;
    if (!path || !*path || !buf || bytes == 0) return false;

    // Prefer real persistence when the HAL backend supports it. Use a
    // write-then-rename so a power-loss mid-write leaves the previous
    // setup.cfg intact; if rename() is unsupported, the write() landed
    // in place and we accept the small corruption window.
    if (auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr) {
        // Build a sibling temp path by swapping the file extension to `.tmp`.
        // Keeping the basename intact and the extension at <= 3 chars keeps
        // FAT32's 8.3-only write surface happy (long-name writes aren't
        // supported on the persistent backend yet); a power-loss mid-write
        // leaves the old setup.cfg intact and the .tmp gets cleaned up by
        // chkdsk on the host.
        char tmp_path[kMaxPathLen];
        size_t plen = std::strlen(path);
        if (plen > 0 && plen + 5 < kMaxPathLen) {
            size_t dot = plen;
            for (size_t i = 0; i < plen; ++i) {
                if (path[i] == '.') dot = i;
            }
            // dot==plen means no extension; in that case we just append .tmp.
            for (size_t i = 0; i < dot; ++i) tmp_path[i] = path[i];
            tmp_path[dot + 0] = '.';
            tmp_path[dot + 1] = 't';
            tmp_path[dot + 2] = 'm';
            tmp_path[dot + 3] = 'p';
            tmp_path[dot + 4] = '\0';
            if (fs->write(tmp_path, buf, bytes)) {
                if (fs->rename(tmp_path, path) || fs->write(path, buf, bytes)) {
                    if (persistent_out) *persistent_out = true;
                    // Fall through to mirror in VFS so lookup() sees it
                    // immediately without re-scanning the FS.
                }
            } else if (fs->write(path, buf, bytes)) {
                // Direct in-place write succeeded — accept the small
                // corruption window when the .tmp pre-write doesn't fit.
                if (persistent_out) *persistent_out = true;
            }
        }
    }

    // Mirror (or, when no persistent backend, hold) the bytes in the
    // writable shadow arena and register a VFS entry that points at it.
    kernel::core::ScopedLock lock(g_vfs_lock);
    auto* slot = find_write_slot(path);
    if (slot && slot->capacity >= bytes) {
        for (size_t i = 0; i < bytes; ++i) slot->data[i] = static_cast<const char*>(buf)[i];
        return register_blob_locked(path, slot->data, bytes);
    }
    if (!slot && g_write_slot_count >= kMaxWriteSlots) return false;
    if (g_write_arena_used + bytes > kWriteArenaBytes) return false;
    char* dst = &g_write_arena[g_write_arena_used];
    g_write_arena_used += bytes;
    for (size_t i = 0; i < bytes; ++i) dst[i] = static_cast<const char*>(buf)[i];
    if (!slot) {
        slot = &g_write_slots[g_write_slot_count++];
        size_t n = 0;
        while (path[n] && n + 1 < kMaxPathLen) { slot->path[n] = path[n]; ++n; }
        slot->path[n] = '\0';
    }
    slot->data = dst;
    slot->capacity = bytes;
    return register_blob_locked(path, dst, bytes);
}

bool mount_sd() noexcept {
    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;
    auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr;
    if (!fs) {
        if (uart) uart->puts("[vfs] no fs ops on this HAL — embedded-only\n");
        return false;
    }
    if (!fs->mount()) {
        if (uart) uart->puts("[vfs] fs mount failed — embedded-only\n");
        return false;
    }
    ScanCtx ctx{fs, 0};
    // Scan the whole FS rooted at `system/` — editor-authored bundles live
    // under `system/machine/` and `system/ui/`. Anything else the backend
    // exposes is also pulled in; the VFS doesn't enforce layout.
    (void)fs->list("system/", &scan_cb, &ctx);
    if (uart) {
        char msg[96];
        kernel::util::k_snprintf(msg, sizeof(msg),
                                 "[vfs] fs mount ok — %u files loaded, arena %u/%u bytes\n",
                                 static_cast<unsigned>(ctx.loaded),
                                 static_cast<unsigned>(g_fs_arena_used),
                                 static_cast<unsigned>(kArenaBytes));
        uart->puts(msg);
    }
    return ctx.loaded > 0;
}

}  // namespace kernel::vfs
