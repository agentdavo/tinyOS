// SPDX-License-Identifier: MIT OR Apache-2.0
// Intel e1000/e1000e NIC driver implementation - low latency optimized.

#include "hal/shared/e1000.hpp"
#include "util.hpp"
#include <cstring>

namespace hal::shared::e1000 {

alignas(64) static uint8_t rx_buffer_mem[NUM_RX_DESC * RX_BUF_SIZE];
alignas(64) static uint8_t tx_buffer_mem[NUM_TX_DESC * TX_BUF_SIZE];
alignas(64) static RxDesc rx_ring_mem[NUM_RX_DESC];
alignas(64) static TxDesc tx_ring_mem[NUM_TX_DESC];

E1000Driver::E1000Driver() = default;

E1000Driver::~E1000Driver() = default;

inline void e1000_prefetch(const void* ptr) {
    (void)ptr;
}

inline void e1000_dmb() {
    kernel::hal::sync::barrier_dsb();
}

bool E1000Driver::init_pci(uint16_t, uint16_t,
                           uintptr_t mmio_base, uint8_t irq) {
    mmio_base_ = mmio_base;
    irq_ = irq;

    uint32_t devid = read_reg(0x02);
    if (devid != DEV_E1000 && devid != DEV_E1000E && devid != DEV_IGB) {
        return false;
    }

    rx_ring_ = rx_ring_mem;
    tx_ring_ = tx_ring_mem;

    std::memset(rx_ring_, 0, NUM_RX_DESC * sizeof(RxDesc));
    std::memset(tx_ring_, 0, NUM_TX_DESC * sizeof(TxDesc));

    for (uint32_t i = 0; i < NUM_RX_DESC; ++i) {
        rx_buffers_[i] = &rx_buffer_mem[i * RX_BUF_SIZE];
    }

    for (uint32_t i = 0; i < NUM_TX_DESC; ++i) {
        tx_buffers_[i] = &tx_buffer_mem[i * TX_BUF_SIZE];
    }

    init_rx_ring();
    init_tx_ring();
    init_mac();

    uint32_t ctrl = read_reg(E1000_CTRL);
    ctrl |= (1 << 5);
    write_reg(E1000_CTRL, ctrl);

    write_reg(E1000_IMC, 0xFFFFFFFF);

    initialized_ = true;
    return true;
}

void E1000Driver::enable_loopback() noexcept {
    if (!initialized_) return;
    uint32_t ctrl = read_reg(E1000_CTRL);
    ctrl |= CTRL_LR | CTRL_SLU;
    write_reg(E1000_CTRL, ctrl);
}

bool E1000Driver::init_interface(int) {
    return initialized_;
}

bool E1000Driver::send_packet(int, const uint8_t* data, size_t len) {
    if (!initialized_ || len > TX_BUF_SIZE) {
        tx_drops_++;
        return false;
    }

    uint32_t idx = tx_head_;
    if ((tx_ring_[idx].status & TX_STA_DD) == 0) {
        return false;
    }

    e1000_prefetch(data);
    std::memcpy(tx_buffers_[idx], data, len);

    tx_ring_[idx].buffer_addr = reinterpret_cast<uint64_t>(tx_buffers_[idx]);
    tx_ring_[idx].length = static_cast<uint16_t>(len);
    tx_ring_[idx].cmd = CMD_EOP | CMD_IFCS | CMD_RS;
    tx_ring_[idx].status = 0;

    e1000_dmb();

    tx_head_ = (tx_head_ + 1) % NUM_TX_DESC;
    write_reg(E1000_TDT, tx_head_);

    tx_packets_++;
    return true;
}

void E1000Driver::register_packet_receiver(kernel::hal::net::PacketReceivedCallback cb,
                                            void* context) {
    callback_ = cb;
    callback_context_ = context;
}

kernel::hal::net::NicStats E1000Driver::get_stats() const {
    kernel::hal::net::NicStats s{};
    s.tx_packets = tx_packets_.load();
    s.tx_drops   = tx_drops_.load();
    s.rx_packets = rx_packets_.load();
    s.rx_drops   = rx_drops_.load();
    return s;
}

bool E1000Driver::get_mac(uint8_t out[6]) const {
    if (!out || !initialized_) return false;
    for (size_t i = 0; i < 6; ++i) out[i] = mac_[i];
    return true;
}

size_t E1000Driver::poll_rx(kernel::hal::net::PacketReceivedCallback cb,
                             void* ctx, size_t budget) {
    if (!initialized_ || !cb || !budget) return 0;

    // DD transfers ownership. RDT is the software tail, not a producer
    // index. Charge even malformed descriptors against the cycle budget.
    size_t consumed = 0;
    while (consumed < budget) {
        RxDesc& desc = rx_ring_[rx_head_];
        const uint8_t status = desc.status;
        if (!(status & RX_STA_DD)) break;
        e1000_dmb();
        const bool end = (status & RX_STA_EOP) != 0;
        const size_t len = desc.length;
        if (end && !discard_fragments_ && !desc.errors && len && len <= RX_BUF_SIZE) {
            cb(0, rx_buffers_[rx_head_], len, ctx);
            rx_packets_++;
        } else if (end) {
            rx_drops_++;
        }
        // An EOP fragment in the next batch is not a standalone frame.
        discard_fragments_ = !end;
        desc.status = 0;
        rx_head_ = (rx_head_ + 1) % NUM_RX_DESC;
        ++consumed;
    }
    if (consumed) {
        e1000_dmb();
        write_reg(E1000_RDT, (rx_head_ + NUM_RX_DESC - 1) % NUM_RX_DESC);
    }
    return consumed;
}

void E1000Driver::write_reg(uint32_t offset, uint32_t val) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(
        mmio_base_ + offset);
    *reg = val;
    (void)read_reg(E1000_STATUS);
}

uint32_t E1000Driver::read_reg(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(
        mmio_base_ + offset);
    return *reg;
}

void E1000Driver::init_rx_ring() {
    uint64_t rx_phys = reinterpret_cast<uint64_t>(rx_ring_);
    write_reg(E1000_RDBAL, static_cast<uint32_t>(rx_phys & 0xFFFFFFFF));
    write_reg(E1000_RDBAH, static_cast<uint32_t>(rx_phys >> 32));
    write_reg(E1000_RDLEN, NUM_RX_DESC * sizeof(RxDesc));
    write_reg(E1000_RDH, 0);
    rx_head_ = 0;
    discard_fragments_ = false;

    for (uint32_t i = 0; i < NUM_RX_DESC; ++i) {
        rx_ring_[i].buffer_addr = reinterpret_cast<uint64_t>(rx_buffers_[i]);
        rx_ring_[i].status = 0;
    }

    e1000_dmb();
    write_reg(E1000_RDT, NUM_RX_DESC - 1);
    uint32_t rctl = RCTL_EN | RCTL_BAM;
    write_reg(E1000_RCTL, rctl);
}

void E1000Driver::init_tx_ring() {
    uint64_t tx_phys = reinterpret_cast<uint64_t>(tx_ring_);
    write_reg(E1000_TDBAL, static_cast<uint32_t>(tx_phys & 0xFFFFFFFF));
    write_reg(E1000_TDBAH, static_cast<uint32_t>(tx_phys >> 32));
    write_reg(E1000_TDLEN, NUM_TX_DESC * sizeof(TxDesc));
    write_reg(E1000_TDH, 0);
    write_reg(E1000_TDT, 0);

    // Seed every TX descriptor as "done" (DD set) so the driver-owns-when-DD
    // check in send_packet lets the first packet through. Without this, DD is
    // 0 after the memset, send_packet bails, and TX deadlocks forever (the
    // device only sets DD after a transmit that never gets submitted).
    for (uint32_t i = 0; i < NUM_TX_DESC; ++i) {
        tx_ring_[i].status = TX_STA_DD;
    }
    e1000_dmb();

    tx_head_ = 0;
    tx_tail_ = 0;

    uint32_t tctl = TCTL_EN | TCTL_PSP;
    tctl |= (0x0F << 8);
    tctl |= (0x3 << 20);
    write_reg(E1000_TCTL, tctl);
}

void E1000Driver::init_mac() {
    uint8_t default_mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
    for (size_t i = 0; i < 6; ++i) mac_[i] = default_mac[i];

    uint32_t ral = static_cast<uint32_t>(default_mac[0]) |
                   (static_cast<uint32_t>(default_mac[1]) << 8) |
                   (static_cast<uint32_t>(default_mac[2]) << 16) |
                   (static_cast<uint32_t>(default_mac[3]) << 24);
    uint32_t rah = static_cast<uint32_t>(default_mac[4]) |
                   (static_cast<uint32_t>(default_mac[5]) << 8) | (1 << 31);

    write_reg(E1000_RAL0, ral);
    write_reg(E1000_RAH0, rah);

    write_reg(0x5210, 0);
    write_reg(0x5214, 0);
    write_reg(0x5218, 0);
    write_reg(0x521C, 0);
    write_reg(0x5220, 0);
    write_reg(0x5224, 0);
    write_reg(0x5228, 0);
    write_reg(0x522C, 0);
}

} // namespace hal::shared::e1000
