// SPDX-License-Identifier: MIT OR Apache-2.0

#include "hal_wasm.hpp"

#include "miniOS.hpp"
#include "ui/fb.hpp"
#include "util.hpp"

#include <cstring>

extern "C" {
// Provided by the page (machines/sim.js).
__attribute__((import_module("env"), import_name("log")))
void js_log(const char* text, size_t len);

void wasm_log(const char* str) { js_log(str, kernel::util::kstrlen(str)); }

// No threads, so nothing ever switches.
void cpu_context_switch_impl(kernel::core::TCB*, kernel::core::TCB*) {
    hal::wasm::fail("a thread switch was attempted");
}
}

namespace hal::wasm {

namespace {

uint64_t g_now_ns = 0;
uint64_t g_tick = 0;
bool g_in_tick = false;

class Uart final : public kernel::hal::UARTDriverOps {
public:
    void putc(char c) override { js_log(&c, 1); }
    void puts(const char* str) override { if (str) wasm_log(str); }
    void uart_put_uint64_hex(uint64_t value) override {
        char b[24];
        kernel::util::k_snprintf(b, sizeof(b), "0x%016llx", static_cast<unsigned long long>(value));
        puts(b);
    }
    char getc_blocking() override { fail("read from a UART that has no input"); }
};

class Timer final : public kernel::hal::TimerDriverOps {
public:
    void init_system_timer_properties(uint64_t) override {}
    void init_core_timer_interrupt(uint32_t) override {}
    void ack_core_timer_interrupt(uint32_t) override {}
    uint64_t get_system_time_us() override { return g_now_ns / 1000ULL; }
    uint64_t get_system_time_ns() override { return g_now_ns; }
    void wait_until_ns(uint64_t target_ns) override {
        while (g_now_ns < target_ns) advance();
    }
};

class Irq final : public kernel::hal::IRQControllerOps {
public:
    void enable_core_irqs(uint32_t, uint32_t) override {}
    void disable_core_irqs(uint32_t) override {}
    void init_distributor() override {}
    void init_cpu_interface(uint32_t) override {}
    uint32_t ack_irq(uint32_t) override { return 0; }
    void end_irq(uint32_t, uint32_t) override {}
    void enable_irq_line(uint32_t) override {}
    void disable_irq_line(uint32_t) override {}
    void set_irq_priority(uint32_t, uint8_t) override {}
};

class Memory final : public kernel::hal::MemoryOps {
public:
    void flush_cache_range(const void*, size_t) override {}
    void invalidate_cache_range(const void*, size_t) override {}
};

class Power final : public kernel::hal::PowerOps {
public:
    void enter_idle_state(uint32_t) override {}
    bool set_cpu_frequency(uint32_t, uint32_t) override { return false; }
};

// The EtherCAT port: what the master sends has been through the drives by the
// time it polls.
class Segment final : public kernel::hal::net::NetworkDriverOps {
public:
    bool init_interface(int) override { return true; }
    bool send_packet(int, const uint8_t* data, size_t len) override {
        ++stats_.tx_packets;
        stats_.tx_bytes += len;
        if (len > FRAME_BYTES || count_ == FRAMES) { ++stats_.tx_drops; return false; }
        Frame& f = frames_[(head_ + count_) % FRAMES];
        std::memcpy(f.bytes, data, len);
        f.len = len;
        if (pass_through_drives(f.bytes, len)) ++count_;
        return true;
    }
    void register_packet_receiver(kernel::hal::net::PacketReceivedCallback, void*) override {}
    kernel::hal::net::NicStats get_stats() const override { return stats_; }
    bool get_mac(uint8_t out[6]) const override {
        static constexpr uint8_t kMac[6] = {0x02, 0, 0, 0, 0, 0x01};
        std::memcpy(out, kMac, 6);
        return true;
    }
    size_t poll_rx(kernel::hal::net::PacketReceivedCallback cb, void* ctx, size_t budget) override {
        size_t n = 0;
        for (; n < budget && count_ > 0; ++n) {
            Frame& f = frames_[head_];
            head_ = (head_ + 1) % FRAMES;
            --count_;
            ++stats_.rx_packets;
            stats_.rx_bytes += f.len;
            cb(1, f.bytes, f.len, ctx);
        }
        return n;
    }
private:
    static constexpr size_t FRAMES = 64;
    static constexpr size_t FRAME_BYTES = 1536;
    struct Frame { alignas(8) uint8_t bytes[FRAME_BYTES]; size_t len; };
    Frame frames_[FRAMES]{};
    size_t head_ = 0;
    size_t count_ = 0;
    kernel::hal::net::NicStats stats_{};
};

// The network port of the operator panel is not connected.
class Unplugged final : public kernel::hal::net::NetworkDriverOps {
public:
    bool init_interface(int) override { return false; }
    bool send_packet(int, const uint8_t*, size_t) override { return false; }
    void register_packet_receiver(kernel::hal::net::PacketReceivedCallback, void*) override {}
};

// The page copies the framebuffer itself; this only notes what changed.
class Display final : public kernel::hal::DisplayOps {
public:
    bool init(void*, uint32_t, uint32_t, uint32_t) override { return true; }
    bool present() override { return present_rect(0, 0, kernel::ui::FB_WIDTH, kernel::ui::FB_HEIGHT); }
    bool present_rect(uint32_t x, uint32_t y, uint32_t w, uint32_t h) override {
        if (x >= kernel::ui::FB_WIDTH || y >= kernel::ui::FB_HEIGHT || w == 0 || h == 0) return true;
        if (w > kernel::ui::FB_WIDTH - x) w = kernel::ui::FB_WIDTH - x;
        if (h > kernel::ui::FB_HEIGHT - y) h = kernel::ui::FB_HEIGHT - y;
        const uint32_t x1 = x + w, y1 = y + h;
        if (x0_ >= x1_) { x0_ = x; y0_ = y; x1_ = x1; y1_ = y1; return true; }
        if (x < x0_) x0_ = x;
        if (y < y0_) y0_ = y;
        if (x1 > x1_) x1_ = x1;
        if (y1 > y1_) y1_ = y1;
        return true;
    }
    bool is_connected() override { return true; }
    void get_resolution(uint32_t& w, uint32_t& h) override {
        w = kernel::ui::FB_WIDTH;
        h = kernel::ui::FB_HEIGHT;
    }
    bool take(Rect& out) {
        if (x0_ >= x1_) return false;
        out = {x0_, y0_, x1_ - x0_, y1_ - y0_};
        x0_ = x1_ = 0;
        return true;
    }
private:
    uint32_t x0_ = 0, y0_ = 0, x1_ = 0, y1_ = 0;
};

class Touch final : public kernel::hal::InputOps {
public:
    bool init() override { return true; }
    void poll() override {}
    bool is_keyboard_connected() override { return false; }
    bool is_mouse_connected() override { return false; }
    bool is_touch_connected() override { return true; }
    bool get_key_state(uint8_t) override { return false; }
    void get_mouse_position(int32_t& x, int32_t& y, uint8_t& buttons) override {
        x = x_; y = y_; buttons = 0;
    }
    void get_touch_position(int32_t& x, int32_t& y, bool& pressed) override {
        x = x_; y = y_; pressed = down_;
        moved_ = false;
    }
    bool next_event(kernel::hal::InputEvent& ev) override {
        if (count_ == 0) return false;
        ev = queue_[head_];
        head_ = (head_ + 1) % EDGES;
        --count_;
        return true;
    }
    void set(int32_t x, int32_t y, bool down) {
        if (down != down_) {
            // A full queue drops the oldest edge: a finger that has been lifted
            // must never look as if it were still on a jog button.
            if (count_ == EDGES) { head_ = (head_ + 1) % EDGES; --count_; }
            auto& ev = queue_[(head_ + count_++) % EDGES];
            ev.kind = kernel::hal::InputEvent::Kind::Pointer;
            ev.down = down;
            ev.x = x;
            ev.y = y;
        }
        x_ = x; y_ = y; down_ = down;
        moved_ = true;
    }
    bool waiting() const { return moved_ || count_ != 0; }
private:
    static constexpr size_t EDGES = 32;
    kernel::hal::InputEvent queue_[EDGES]{};
    size_t head_ = 0;
    size_t count_ = 0;
    int32_t x_ = 0, y_ = 0;
    bool down_ = false;
    bool moved_ = false;
};

class PlatformWasm final : public kernel::hal::Platform {
public:
    using kernel::hal::Platform::get_net_ops;
    uint32_t get_core_id() const override { return 0; }
    uint32_t get_num_cores() const override { return 1; }
    kernel::hal::UARTDriverOps*          get_uart_ops() override { return &uart; }
    kernel::hal::IRQControllerOps*       get_irq_ops() override { return &irq; }
    kernel::hal::TimerDriverOps*         get_timer_ops() override { return &timer; }
    kernel::hal::DMAControllerOps*       get_dma_ops() override { return &dma; }
    kernel::hal::I2SDriverOps*           get_i2s_ops() override { return nullptr; }
    kernel::hal::MemoryOps*              get_mem_ops() override { return &memory; }
    kernel::hal::net::NetworkDriverOps*  get_net_ops(int idx) override {
        if (idx == 0) return &unplugged;
        return idx == 1 ? &segment : nullptr;
    }
    int get_num_nets() const override { return 2; }
    kernel::hal::PowerOps*               get_power_ops() override { return &power; }
    kernel::hal::gpio::GPIODriverOps*    get_gpio_ops() override { return nullptr; }
    kernel::hal::WatchdogOps*            get_watchdog_ops() override { return nullptr; }
    kernel::hal::InputOps*               get_input_ops() override { return &touchscreen; }
    kernel::hal::StorageOps*             get_storage_ops() override { return nullptr; }
    kernel::hal::DisplayOps*             get_display_ops() override { return &display; }
    kernel::hal::USBHostControllerOps*   get_usb_ops() override { return nullptr; }
    void early_init_platform() override {}
    void early_init_core(uint32_t) override {}
    [[noreturn]] void panic(const char* msg, const char*, int) override { fail(msg); }
    void reboot_system() override {}

    Uart uart;
    Irq irq;
    Timer timer;
    ::hal::shared::SoftwareDMAController dma{"wasm-softdma"};
    Memory memory;
    Power power;
    Segment segment;
    Unplugged unplugged;
    Display display;
    Touch touchscreen;
};

PlatformWasm g_platform_instance;

} // namespace

void fail(const char* why) noexcept {
    wasm_log("PANIC: ");
    wasm_log(why ? why : "?");
    wasm_log("\n");
    kernel::util::cpu_halt();
}

uint64_t now_ns() noexcept { return g_now_ns; }

void advance() noexcept {
    // On the real machine the other threads would run on while this one waits.
    // Here that can only be told by stopping, not by hanging the page.
    if (g_in_tick) fail("a real-time service waited inside its own cycle");
    g_in_tick = true;
    g_now_ns += TICK_NS;
    run_services(++g_tick);
    g_in_tick = false;
}

void touch(int32_t x, int32_t y, bool down) noexcept { g_platform_instance.touchscreen.set(x, y, down); }
bool touch_waiting() noexcept { return g_platform_instance.touchscreen.waiting(); }
bool take_damage(Rect& out) noexcept { return g_platform_instance.display.take(out); }
kernel::hal::Platform& platform() noexcept { return g_platform_instance; }

} // namespace hal::wasm

namespace kernel::hal {

Platform* get_platform_instance() { return &::hal::wasm::platform(); }

void sim_yield() noexcept { ::hal::wasm::advance(); }

// The context-switch self-tests need interrupts; there are none to test.
void fp_scrub_registers() noexcept {}
void rvv_scrub_registers() noexcept {}
uint32_t fp_context_selftest(uint64_t) noexcept { return 0; }
uint32_t rvv_context_selftest(uint64_t) noexcept { return 0; }

} // namespace kernel::hal
