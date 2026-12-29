// SPDX-License-Identifier: MIT OR Apache-2.0
// Host test, run from the repository root. No network or machine access.
// g++ -std=c++20 -O2 -I. tests/rotary_bus.cpp machine/machine_topology.cpp config/tsv.cpp -o /tmp/rotary_bus
#include "config/tsv.hpp"
#include "machine/machine_topology.hpp"
#include "ethercat/master.hpp"
#include "ethercat/rotary_sync.hpp"
#include "motion/motion.hpp"
#include <cassert>
#include <cstdio>
#include <fstream>
#include <string>

// This single-threaded test links the production parser without the scheduler.
void kernel::core::Spinlock::acquire_general() noexcept {}
void kernel::core::Spinlock::release_general() noexcept {}

using namespace machine::topology;
static std::string file(const char* path) {
    std::ifstream input(path);
    assert(input);
    return std::string(std::istreambuf_iterator<char>(input), {});
}

static void signals(const config::Record& r, void*) noexcept {
    uint32_t master, slot;
    if (!r.get_u32("master",master)) return;
    assert(r.get_u32("slave",slot));
    const auto src = r.get("source"), name = r.get("name");
    const auto* b = g_service.servo_binding_for_slave(master,slot);
    if (src == "ec.di" || src == "ec.do" || src == "ec.tx_s32" || src == "ec.tx_pin" ||
        src == "ec.ai_uni" || src == "ec.ai_bip") {
        assert(!b && (master != 0 || slot != 5));
        return;
    }
    assert(b);
    if (name.starts_with("x_servo")) assert(b->axis_index == 0);
    else if (name.starts_with("y2_servo")) assert(b->axis_index == 5);
    else if (name.starts_with("chain_servo")) assert(b->axis_index == 6);
    else if (name.starts_with("arm_servo")) assert(b->axis_index == 7);
    else if (name.starts_with("a_servo")) assert(b->axis_index == 3);
    else if (name.starts_with("c_servo")) assert(b->axis_index == 4);
    else if (name.starts_with("main_spindle")) assert(b->axis_index == 16);
    else if (name.starts_with("tool_spindle")) assert(b->axis_index == 17);
}

static void topology() {
    const auto data = file("devices/embedded_topology.tsv");
    assert(g_service.load_tsv(data.data(), data.size()));
    const auto* a = g_service.servo_binding_for_axis(3);
    const auto* c = g_service.servo_binding_for_axis(4);
    const auto* s = g_service.servo_binding_for_axis(16);
    assert(a && c && s && a->units_per_rev == 3600000 && c->units_per_rev == 3600000);
    assert(c->turn_rpm == 3000 && c->turn_accel == 900 && s->units_per_rev == 60 && s->orient_steps == 16);
    assert(std::string_view(a->axis_name)=="A" && std::string_view(c->axis_name)=="C" && std::string_view(s->axis_name)=="S");
    const auto* y = g_service.servo_binding_for_axis(1);
    const auto* y2 = g_service.servo_binding_for_axis(5);
    const auto* chain = g_service.servo_binding_for_axis(6);
    const auto* arm = g_service.servo_binding_for_axis(7);
    assert(y && y2 && y->units_per_rev == 50000 && y2->units_per_rev == y->units_per_rev);
    assert(y2->gantry_axis == 1 && y2->max_skew == 3000 && !y2->has_home);
    assert(chain && chain->units_per_rev * 3 * 28 == 3600000 * chain->per_turns);
    assert(arm && arm->units_per_rev * 20 == 3600000 && arm->per_turns==1);
    assert(!arm->has_home && !chain->has_home);
    Service browser;
    const auto virt = file("hal/wasm/topology.tsv");
    assert(browser.load_tsv(virt.data(), virt.size()));
    for (size_t i=0; i<g_service.binding_count(); ++i) {
        const auto& b = *g_service.binding(i);
        if (b.master_id != 0 || b.role != Role::Servo) continue;
        const auto* v = browser.servo_binding_for_slave(0,b.slave_index);
        assert(v && v->axis_index==b.axis_index && v->channel==b.channel);
        assert(std::string_view(v->axis_name)==b.axis_name);
        if (b.units_per_rev) assert(v->units_per_rev==b.units_per_rev && v->per_turns==b.per_turns);
    }
    int slot = 6;
    for (int axis : {0,1,2,3,4,16,5,6,7}) assert(g_service.axis_for_slave(0,slot++) == axis);
    assert(g_service.axis_for_slave(1,0)==17);
    int rings = 0;
    for (size_t i=0; i<g_service.binding_count(); ++i) {
        const auto& b = *g_service.binding(i);
        if (!b.encoder_bits) continue;
        assert(b.role == Role::Encoder && b.master_id == 0 && b.slave_index == 5 && b.encoder_bits == 26);
        assert((b.axis_index == 4 && b.encoder_input == 1) || (b.axis_index == 16 && b.encoder_input == 2));
        ++rings;
    }
    assert(rings == 2);
    const auto text = file("devices/embedded_signals.tsv");
    assert(config::parse(text.data(), text.size(), signals, nullptr));
    auto bad = data;
    bad.replace(bad.find("input=2"),7,"input=1");
    assert(!g_service.load_tsv(bad.data(),bad.size()));
}

struct Bus {
    bool commanded = false, swapped = false, missing = false;
    bool download_sdo(uint16_t station, uint16_t index, uint8_t sub, const uint8_t* p, uint8_t size) {
        commanded = station==5 && index==0x1C33 && sub==8 && size==2 && p[0]==1 && p[1]==0;
        return commanded;
    }
    bool upload_sdo(uint16_t station, uint16_t index, uint8_t sub, uint8_t* p, uint8_t* got, unsigned) {
        if (missing) return false;
        uint32_t val;
        if (index == 0x1C13) {
            assert(station==5 && sub<=2);
            *got = sub ? 2 : 1;
            val = sub ? 0x1A00 + ((sub-1)^swapped) : 2;
        } else {
            assert(station==5 ? commanded && index==0x1C33 : index==0x1C32);
            assert(sub==5 || sub==6);
            *got = 4;
            val = sub==5 ? 125000 : station==5 ? 22000 : 15000;
        }
        for(int i=0;i<*got;++i) p[i]=static_cast<uint8_t>(val>>(8*i));
        return true;
    }
};

int main() {
    topology();
    constexpr uint32_t period = ethercat::DEFAULT_CYCLE_US * 1000;
    static_assert(period == 250000 && motion::Kernel::DEFAULT_PERIOD_US*1000 == period);
    using namespace ethercat::rotary;
    Bus bus;
    assert(standard_pair(bus,5));
    bus.swapped = true;
    assert(!standard_pair(bus,5));
    Timing timing{period};
    uint32_t minimum, calc;
    for (int slot=5;slot<=14;slot++) {
        assert(measure(bus,slot,slot==5,minimum,calc));
        assert(timing.include(minimum,calc));
    }
    assert(timing.shift_ns==32000);
    bus.missing=true;
    assert(!measure(bus,5,true,minimum,calc));
    assert(!timing.include(0,20000) && !timing.include(period+1,20000));
    assert(!timing.include(100000,0) && !timing.include(100000,period));
    ethercat::DcPiServo pi;
    int64_t error=15000, peak=0;
    for (int i=0;i<4000;++i) {
        error += pi.step_error(error,period)+10; // constant synthetic +40 ppm
        if (i>=100 && std::abs(error)>peak) peak=std::abs(error);
    }
    assert(peak<500);
    std::printf("Synthetic DC, +40 ppm, 15 us initial offset, peak after 100 ticks = %lld ns\n",(long long)peak);
    ethercat::EncoderInput ch[2]{};
    motion::Axis::Ring c{}, s{};
    c.attach(&ch[0],26,false); s.attach(&ch[1],26,false);
    // Synthetic 216 rpm, 20 tooth single-start gear. Exercise count wrap both ways.
    constexpr int64_t turn = 1LL<<26;
    int64_t worst=0;
    for (int i=0;i<=40000;++i) {
        const uint16_t status = 4 | ((i%4)<<14);
        ch[0].take(status,(i*turn*9/200000)&(turn-1),i+1);
        ch[1].take(status,(-i*turn*9/10000)&(turn-1),i+1);
        c.read(); s.read();
        assert(c.frame==s.frame && !c.stale && !s.stale);
        const auto delta=std::abs(20*c.counts+s.counts);
        if(delta>worst) worst=delta;
    }
    assert(worst<=20);
    ch[0].take(4,0,40002); // repeated terminal counter
    ch[1].take(0x4004,0,40002);
    c.read(); s.read();
    assert(c.stale && c.frame!=s.frame);
    ch[1].take(0x8006,0,40003); // error
    s.read(); assert(s.stale);
    ch[1].take(0xE004,0,40004); // stale TxPDO
    s.read(); assert(s.stale==2);
    std::printf("Paired BiSS-C, 40000 intervals, peak %.2f C counts. Fault checks passed.\n",worst/20.0);
}
