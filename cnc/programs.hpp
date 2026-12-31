// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once

#include "../core.hpp"
#include "../render/gles1.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

namespace cnc::programs {

constexpr size_t MAX_PROGRAMS = 8;
// Text kept in memory: all of a program up to this size, or its beginning. The
// rest of a larger one stays in its file (cnc/program_stream.hpp).
constexpr size_t MAX_PROGRAM_SIZE = 256 * 1024;
constexpr size_t MAX_FILE_SIZE = 1024u * 1024u * 1024u;
constexpr size_t MAX_PREVIEW_POINTS = 512;
constexpr size_t MAX_CHANNELS = 2;

// Segment move classification stored in Preview::point_modes[i] for the
// segment arriving at Preview::points[i].
constexpr uint8_t PREVIEW_MODE_ORIGIN = 0;
constexpr uint8_t PREVIEW_MODE_RAPID  = 1;
constexpr uint8_t PREVIEW_MODE_LINEAR = 2;
constexpr uint8_t PREVIEW_MODE_ARC    = 3;

struct Preview {
    std::array<render::gles1::Vec3f, MAX_PREVIEW_POINTS> points{};
    std::array<uint8_t, MAX_PREVIEW_POINTS> point_modes{};
    size_t point_count = 0;
    size_t motion_blocks = 0;
    size_t parsed_lines = 0;
    bool valid = false;
    bool truncated = false;
    render::gles1::Vec3f min{0.0f, 0.0f, 0.0f};
    render::gles1::Vec3f max{0.0f, 0.0f, 0.0f};
    float rapid_length_mm = 0.0f;
    float cut_length_mm = 0.0f;
    float estimated_time_s = 0.0f;
    size_t active_work_offset = 0;
    render::gles1::Vec3f work_offset_mm{0.0f, 0.0f, 0.0f};
};

struct ProgramEntry {
    char name[64]{};
    char path[96]{};
    std::array<char, MAX_PROGRAM_SIZE> text{};
    size_t text_size = 0;        // of the whole program
    size_t head_size = 0;        // of what is in `text`
    bool large() const noexcept { return head_size < text_size; }
    bool loaded = false;
    Preview preview{};
};

struct ChannelProgramState {
    size_t selected = 0;
    size_t loaded = 0;
};

class Store {
public:
    Store();

    size_t count() const noexcept { return count_; }
    // Precondition: idx < count(). Defensively clamp to the array bound so a
    // stale/out-of-range index can't read past programs_[] (returns slot 0).
    const ProgramEntry& program(size_t idx) const noexcept {
        return programs_[idx < programs_.size() ? idx : 0];
    }
    size_t selected(size_t channel = 0) const noexcept;
    size_t loaded(size_t channel = 0) const noexcept;
    const ProgramEntry* selected_program(size_t channel = 0) const noexcept;
    ProgramEntry* selected_program(size_t channel = 0) noexcept;
    const ProgramEntry* loaded_program(size_t channel = 0) const noexcept;
    ProgramEntry* loaded_program(size_t channel = 0) noexcept;

    bool select(size_t idx) noexcept { return select(0, idx); }
    bool select(size_t channel, size_t idx) noexcept;
    // Nothing selected: CYCLE START then leaves this channel alone.
    bool clear_selection(size_t channel) noexcept;
    bool find_by_name(const char* name, size_t& out_idx) const noexcept;
    // False if it does not fit: half a program must never run.
    bool write_program(const char* name, const char* text) noexcept;
    bool write_program(const char* name, const char* text, size_t size) noexcept;
    bool open_selected() noexcept;
    bool open_selected(size_t channel) noexcept;
    bool rebuild_preview(size_t idx) noexcept;
    bool selected_preview(size_t channel, Preview& out) const noexcept;
    size_t channel_count() const noexcept { return MAX_CHANNELS; }
    const ChannelProgramState& channel_state(size_t channel) const noexcept { return channels_[channel]; }

    // A program whose text is in a file. `head` is its beginning, as much as
    // fits in ProgramEntry::text or all of it.
    bool add_file(const char* name, const char* path, size_t size, const char* head, size_t head_size) noexcept;

    // Walk the card for *.ngc / *.NGC files and adopt them as program
    // slots, layered behind the boot-time seeds. Files that do not fit in
    // MAX_PROGRAMS slots are named in the boot log.
    size_t scan_filesystem() noexcept;

private:
    bool put(const char* name, const char* path, const char* text, size_t head_size, size_t size) noexcept;
    bool add_seed(const char* name, const char* text) noexcept;
    bool parse_preview(ProgramEntry& entry) noexcept;
    // Unlocked search for callers that already hold lock_ (e.g. write_program).
    bool find_by_name_locked(const char* name, size_t& out_idx) const noexcept;

    std::array<ProgramEntry, MAX_PROGRAMS> programs_{};
    size_t count_ = 0;
    std::array<ChannelProgramState, MAX_CHANNELS> channels_{};
    mutable kernel::core::Spinlock lock_;
};

extern Store g_store;

} // namespace cnc::programs
