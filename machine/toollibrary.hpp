// SPDX-License-Identifier: MIT OR Apache-2.0
// Tools that can be put into the pockets of the magazine, from
// system/machine/embedded_tool_library.tsv: maker and order code, length, radius and
// reach. Loading one into a pocket fills its line in the tool table with what the
// maker publishes; M37 then measures the real one.
#pragma once

#include "cnc/offsets.hpp"

#include <cstddef>
#include <cstdint>

namespace machine::toollibrary {

struct Item {
    char  code[28]{};
    char  maker[12]{};
    char  name[24]{};
    cnc::offsets::ToolKind kind = cnc::offsets::ToolKind::Mill;
    char  insert = 0;               // turning: its letter in ISO 1832
    bool  estimated = false;        // a dimension the maker does not publish
    uint8_t ext = 0;                // the extension it usually has, mm
    float length = 0.0f;            // face of the spindle to the tip, without one
    float radius = 0.0f;
    float reach = 0.0f;
    float corner = 0.0f;            // these two as in cnc::offsets::ToolOffset
    float width = 0.0f;
    uint16_t teeth = 0;             // skiving cutter, as in cnc::offsets::ToolOffset
    float helix = 0.0f;
    float module = 0.0f;
};

class Service {
public:
    static constexpr size_t MAX_ITEMS = 160;
    // The extensions there are, mm (C3-391.01-32).
    static constexpr uint8_t EXTENSIONS[] = {0, 35, 60, 80};

    size_t load_tsv(const char* buf, size_t len) noexcept;
    size_t count() const noexcept { return count_; }
    const Item* item(size_t idx) const noexcept { return idx < count_ ? &items_[idx] : nullptr; }
    bool find(const char* code, const char* name, size_t& idx) const noexcept;

    // Item `idx` with an extension of `ext` mm becomes tool `row` + 1 of the table.
    // Null, or why not: not while the machine holds that tool.
    const char* load(size_t row, size_t idx, uint8_t ext) noexcept;
    // The same without asking the machine: the files read at boot.
    bool fill(size_t row, size_t idx, uint8_t ext) noexcept;

private:
    Item   items_[MAX_ITEMS]{};
    size_t count_ = 0;
};

extern Service g_service;

} // namespace machine::toollibrary
