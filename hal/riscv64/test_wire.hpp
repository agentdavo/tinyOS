// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once

#if !MINIOS_FAKE_SLAVE || !MINIOS_TEST_WIRE
#error The in-guest wire requires a dedicated fake-slave test build
#endif

#include "hal.hpp"
#include <atomic>
#include <cstring>

namespace hal::qemu_virt_rv64::test_wire {

// icount clocks the harts but not QEMU's asynchronous network backends.
// Keep both independent poll loops and transfer complete Ethernet frames.
// One producer and one consumer per direction, with no implicit replies.
struct Queue {
    struct Frame {
        size_t len;
        uint8_t bytes[2048];
    };
    static constexpr unsigned capacity = 16;
    Frame frames[capacity]{};
    std::atomic<unsigned> head{0}, tail{0};
};

class Port final : public kernel::hal::net::NetworkDriverOps {
    int index_;
    Queue &tx_, &rx_;
public:
    Port(int index, Queue& tx, Queue& rx) : index_(index), tx_(tx), rx_(rx) {}
    bool init_interface(int index) override { return index == index_; }
    void register_packet_receiver(kernel::hal::net::PacketReceivedCallback, void*) override {}

    bool send_packet(int index, const uint8_t* data, size_t len) override {
        const auto head = tx_.head.load(std::memory_order_relaxed);
        if (head - tx_.tail.load(std::memory_order_acquire) >= Queue::capacity) return false;
        auto& frame = tx_.frames[head % Queue::capacity];
        if (index != index_ || !data || !len || len > sizeof(frame.bytes)) return false;
        std::memcpy(frame.bytes, data, len);
        frame.len = len;
        tx_.head.store(head + 1, std::memory_order_release);
        return true;
    }

    size_t poll_rx(kernel::hal::net::PacketReceivedCallback cb, void* context,
                   size_t budget) override {
        auto tail = rx_.tail.load(std::memory_order_relaxed);
        const auto head = rx_.head.load(std::memory_order_acquire);
        size_t count = 0;
        while (tail != head && count < budget) {
            auto& frame = rx_.frames[tail % Queue::capacity];
            if (cb) cb(index_, frame.bytes, frame.len, context);
            rx_.tail.store(++tail, std::memory_order_release);
            ++count;
        }
        return count;
    }
};

inline Queue requests, replies;
inline Port master(1, requests, replies), slave(2, replies, requests);

} // namespace hal::qemu_virt_rv64::test_wire
