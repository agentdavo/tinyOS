// SPDX-License-Identifier: MIT OR Apache-2.0
// Programs that are too large for memory (up to 1024 MB) are read from their
// file while they run. The start of every program is in the program store; what
// follows comes through here, in pieces that are fetched ahead of the reader.
//
// Two sides, no locks: the interpreter reads lines and never waits, it is told
// "not yet" instead. One other party fills the buffer: a low-priority thread
// that reads the card, or in the browser the page that has the file.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace cnc::stream {

constexpr size_t CHUNK_SIZE = 64 * 1024;
constexpr size_t CHUNKS     = 4;                 // about 10,000 lines per channel
constexpr size_t CHANNELS   = 2;

enum class Got : uint8_t { Line, Wait, Failed };

struct Request {
    size_t   program = 0;
    uint64_t offset = 0;
    size_t   size = 0;
    char*    to = nullptr;
    // For done():
    size_t   channel = 0;
    size_t   slot = 0;
    uint64_t tag = 0;
};

class Reader {
public:
    // Start again at the top of a program. Interpreter side.
    void open(size_t program, size_t size, const char* head, size_t head_size) noexcept;

    // The line at `offset`, and where the next one begins.
    Got line(size_t offset, char* out, size_t out_size, size_t& next_offset) noexcept;

    // The next piece to fetch, if any; then done() with the same request.
    bool wanted(Request& r) const noexcept;
    void done(const Request& r, bool ok) noexcept;

private:
    static constexpr uint64_t FAILED = 1ull << 63;
    static uint64_t tag_of(uint32_t generation, uint64_t chunk) noexcept {
        return (static_cast<uint64_t>(generation) << 32) | (chunk + 1u);   // never 0
    }
    Got at(size_t offset, char& c) const noexcept;

    alignas(64) char data_[CHUNKS][CHUNK_SIZE];
    std::atomic<uint64_t> tag_[CHUNKS]{};        // what each piece holds
    std::atomic<uint32_t> generation_{0};
    std::atomic<uint32_t> need_{0};              // the piece being read
    std::atomic<size_t>   program_{0};
    std::atomic<size_t>   size_{0};
    std::atomic<size_t>   head_size_{0};
    const char*           head_ = nullptr;
};

extern std::array<Reader, CHANNELS> g_readers;

// The next piece any channel wants.
bool next_request(Request& r) noexcept;
void finish(const Request& r, bool ok) noexcept;

// Reads the pieces from the card.
void thread_entry(void*);

} // namespace cnc::stream
