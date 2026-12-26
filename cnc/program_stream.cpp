// SPDX-License-Identifier: MIT OR Apache-2.0
#include "program_stream.hpp"

#include "programs.hpp"
#include "../miniOS.hpp"

namespace cnc::stream {

std::array<Reader, CHANNELS> g_readers;

void Reader::open(size_t program, size_t size, const char* head, size_t head_size) noexcept {
    // The old pieces are void from here on. A fetch that is under way ends with
    // the old number on its piece, so nobody takes it for one of this program.
    size_.store(0, std::memory_order_relaxed);
    generation_.fetch_add(1, std::memory_order_acq_rel);
    head_ = head;
    head_size_.store(head_size, std::memory_order_relaxed);
    program_.store(program, std::memory_order_relaxed);
    need_.store(static_cast<uint32_t>(head_size / CHUNK_SIZE), std::memory_order_relaxed);
    size_.store(size, std::memory_order_release);
}

Got Reader::at(size_t offset, char& c) const noexcept {
    if (offset < head_size_.load(std::memory_order_relaxed)) { c = head_[offset]; return Got::Line; }
    const size_t   chunk = offset / CHUNK_SIZE;
    const uint64_t want  = tag_of(generation_.load(std::memory_order_relaxed), chunk);
    const uint64_t have  = tag_[chunk % CHUNKS].load(std::memory_order_acquire);
    if (have == (want | FAILED)) return Got::Failed;
    if (have != want) return Got::Wait;
    c = data_[chunk % CHUNKS][offset % CHUNK_SIZE];
    return Got::Line;
}

Got Reader::line(size_t offset, char* out, size_t out_size, size_t& next_offset) noexcept {
    const size_t size = size_.load(std::memory_order_relaxed);
    const size_t head = head_size_.load(std::memory_order_relaxed);
    if (size > head) {
        need_.store(static_cast<uint32_t>((offset > head ? offset : head) / CHUNK_SIZE), std::memory_order_release);
    }
    size_t i = offset, n = 0;
    enum { Before, Text, After } where = Before;       // line ends in front, and behind
    for (; i < size; ++i) {
        char c = '\0';
        if (const Got got = at(i, c); got != Got::Line) return got;
        const bool end = c == '\n' || c == '\r';
        if (where == Before && !end) where = Text;
        if (where == Text && end) where = After;
        if (where == After && !end) break;
        if (where == Text && n + 1 < out_size) out[n++] = c;
    }
    out[n] = '\0';
    next_offset = i;
    return Got::Line;
}

bool Reader::wanted(Request& r) const noexcept {
    const uint32_t generation = generation_.load(std::memory_order_acquire);
    const size_t size = size_.load(std::memory_order_acquire);
    if (size <= head_size_.load(std::memory_order_relaxed)) return false;
    const uint64_t first = need_.load(std::memory_order_acquire);
    for (uint64_t chunk = first; chunk < first + CHUNKS && chunk * CHUNK_SIZE < size; ++chunk) {
        const uint64_t tag  = tag_of(generation, chunk);
        const uint64_t have = tag_[chunk % CHUNKS].load(std::memory_order_relaxed);
        if ((have & ~FAILED) == tag) continue;
        r.program = program_.load(std::memory_order_relaxed);
        r.offset  = chunk * CHUNK_SIZE;
        r.size    = size - r.offset < CHUNK_SIZE ? static_cast<size_t>(size - r.offset) : CHUNK_SIZE;
        r.slot    = static_cast<size_t>(chunk % CHUNKS);
        r.to      = const_cast<char*>(data_[r.slot]);
        r.tag     = tag;
        // Another program may have been opened while this was put together.
        return generation == generation_.load(std::memory_order_acquire);
    }
    return false;
}

void Reader::done(const Request& r, bool ok) noexcept {
    tag_[r.slot].store(ok ? r.tag : (r.tag | FAILED), std::memory_order_release);
}

bool next_request(Request& r) noexcept {
    for (size_t c = 0; c < CHANNELS; ++c) {
        if (g_readers[c].wanted(r)) { r.channel = c; return true; }
    }
    return false;
}

void finish(const Request& r, bool ok) noexcept {
    if (r.channel < CHANNELS) g_readers[r.channel].done(r, ok);
}

void thread_entry(void*) {
    for (;;) {
        Request r{};
        while (next_request(r)) {
            auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr;
            size_t got = 0;
            const bool ok = fs && fs->read_at(programs::g_store.program(r.program).path, r.offset, r.to, r.size, &got) &&
                            got == r.size;
            finish(r, ok);
        }
        if (auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr) {
            t->wait_until_ns((t->get_system_time_us() + 1000ULL) * 1000ULL);
        }
    }
}

} // namespace cnc::stream
