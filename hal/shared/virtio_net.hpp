// SPDX-License-Identifier: MIT OR Apache-2.0
// Virtio-mmio / virtio-net driver for QEMU virt (RV64).
//
// The caller supplies the MMIO base address, slot stride/count, and a
// per-slot PLIC IRQ routing hook.
//
// QEMU virt-rv64 MMIO bus layout:
//   RV64: base = 0x10001000, 8 slots of 0x1000 bytes (slot 0 .. 7)
// Transport version 2 (`-global virtio-mmio.force-legacy=false`).

#ifndef HAL_SHARED_VIRTIO_NET_HPP
#define HAL_SHARED_VIRTIO_NET_HPP

#include "core.hpp"
#include "hal.hpp"
#include "virtio_mmio.hpp"
#include <array>
#include <atomic>
#include <cstdint>

namespace hal::shared::virtio {

// Virtio device IDs we care about.
constexpr uint32_t VIRTIO_DEV_ID_NET = 1;

// Transport registers, status bits and descriptor flags (virtio_mmio.hpp).
using namespace ::hal::shared::virtio_mmio;


constexpr size_t VIRTQ_SIZE = 16;     // Descriptors per queue (power of two).
constexpr size_t NET_BUF_SIZE = 2048; // Max bytes per packet + virtio_net_hdr.

struct VirtqDesc {
    uint64_t addr;
    uint32_t len;
    uint16_t flags;
    uint16_t next;
} __attribute__((packed));

struct VirtqAvail {
    uint16_t flags;
    uint16_t idx;
    uint16_t ring[VIRTQ_SIZE];
    uint16_t used_event;
} __attribute__((packed));

struct VirtqUsedElem {
    uint32_t id;
    uint32_t len;
} __attribute__((packed));

struct VirtqUsed {
    uint16_t flags;
    uint16_t idx;
    VirtqUsedElem ring[VIRTQ_SIZE];
    uint16_t avail_event;
} __attribute__((packed));

// Modern virtio-net header (12 bytes). VIRTIO_F_VERSION_1 mandates the
// num_buffers trailer even when VIRTIO_NET_F_MRG_RXBUF isn't negotiated —
// the field is just always-zero on TX and ignored on RX in that case.
// Using the legacy 10-byte layout against a v1 device shifts every TX
// frame by 2 bytes (dst MAC truncates by 2; see virtio 1.1 §5.1.6).
struct VirtioNetHdr {
    uint8_t  flags;
    uint8_t  gso_type;
    uint16_t hdr_len;
    uint16_t gso_size;
    uint16_t csum_start;
    uint16_t csum_offset;
    uint16_t num_buffers;
} __attribute__((packed));

class VirtioNetDriver : public kernel::hal::net::NetworkDriverOps {
public:
    // Bind to the virtio-net at `slot_base`. Returns false if this slot has no
    // virtio-net or init fails.
    bool init(uint64_t slot_base);

    bool init_interface(int if_idx) override;
    bool send_packet(int if_idx, const uint8_t* data, size_t len) override;
    void register_packet_receiver(kernel::hal::net::PacketReceivedCallback cb, void* context) override;
    void acknowledge_irq() noexcept override;
    kernel::hal::net::NicStats get_stats() const override { return stats_; }
    bool get_mac(uint8_t out[6]) const override;

    // Select once at boot, before the cyclic worker starts. The platform
    // IRQ handler remains responsible for any spurious interrupts.
    void use_cyclic_polling() noexcept;
    bool cyclic_polling() const noexcept override { return cyclic_polling_; }

    // Poll-mode RX. Walks the used ring up to `budget` entries, invoking `cb`
    // with the L2 frame (virtio-net header stripped) and re-posting the
    // descriptor to the avail ring. Returns the number of frames delivered.
    size_t poll_rx(kernel::hal::net::PacketReceivedCallback cb, void* context,
                   size_t budget = 8) override;

    // Diagnostics for the `net` CLI command.
    void dump_status(kernel::hal::UARTDriverOps* uart) const;
    const uint8_t* mac() const { return mac_; }

    bool initialized() const { return initialized_; }
    uint64_t base() const { return base_; }

private:
    struct Queue {
        alignas(16) VirtqDesc  desc[VIRTQ_SIZE];
        alignas(2)  VirtqAvail avail;
        alignas(4)  VirtqUsed  used;
        uint16_t    last_used = 0;
    };
    alignas(4096) Queue rx_queue_{};
    alignas(4096) Queue tx_queue_{};
    alignas(64) std::array<uint8_t, VIRTQ_SIZE * NET_BUF_SIZE> rx_bufs_{};
    alignas(64) std::array<uint8_t, VIRTQ_SIZE * NET_BUF_SIZE> tx_bufs_{};

    uint64_t base_ = 0;
    bool     initialized_ = false;
    bool     cyclic_polling_ = false;
    void notify_if_needed(Queue& queue, uint32_t index);
    uint8_t  mac_[6] = {};
    kernel::hal::net::PacketReceivedCallback rx_cb_ = nullptr;
    void* rx_ctx_ = nullptr;
    kernel::hal::net::NicStats stats_{};
    // Per-NIC TX lock protecting concurrent send_packet() callers sharing a NIC.
    kernel::core::Spinlock tx_lock_;

    uint32_t mmio_read(uint32_t off) const;
    void     mmio_write(uint32_t off, uint32_t val);
    bool     setup_queue(uint32_t queue_idx, Queue& q);
    void     post_rx_buffers();
};

// Per-slot hook invoked after a virtio-net is bound. `slot_idx` is the index
// within the bus (0..slot_count-1); `nic_idx` is the index within `out[]`
// (counted only across successfully bound NICs). Caller uses this to program
// arch-specific IRQ routing. May be null.
using SlotBoundHook = void (*)(size_t slot_idx, size_t nic_idx, VirtioNetDriver& drv,
                               void* ctx);

// Scan [base, base + slot_count * slot_size) for virtio-nets and bind up to
// `max` of them into `out`. Returns the number bound (`slot_size` is 0x1000
// on QEMU rv64 virt).
size_t discover_virtio_net(uint64_t base, size_t slot_size, size_t slot_count,
                           VirtioNetDriver* out, size_t max,
                           SlotBoundHook hook = nullptr, void* hook_ctx = nullptr);

} // namespace hal::shared::virtio

#endif // HAL_SHARED_VIRTIO_NET_HPP
