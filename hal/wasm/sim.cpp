// SPDX-License-Identifier: MIT OR Apache-2.0
// The browser machine: a 5-axis mill with a trunnion table and seven emulated
// ClearPath-EC servos on one EtherCAT segment, two of them on Y. Boots miniOS, runs its services from a simulated clock
// and is the interface to the page (machines/sim.js).

#include "hal_wasm.hpp"

#include "automation/ladder_runtime.hpp"
#include "automation/macro_runtime.hpp"
#include "automation/probe_runtime.hpp"
#include "cnc/interpreter.hpp"
#include "cnc/jobs.hpp"
#include "cnc/offsets.hpp"
#include "cnc/program_stream.hpp"
#include "cnc/programs.hpp"
#include "devices/embedded.hpp"
#include "ethercat/bus_config.hpp"
#include "ethercat/fake_slave.hpp"
#include "ethercat/master.hpp"
#include "fs/vfs.hpp"
#include "kernel/main.hpp"
#include "machine/motion_wiring.hpp"
#include "miniOS.hpp"
#include "motion/motion.hpp"
#include "render/kinematic_model.hpp"
#include "ui/fb.hpp"
#include "ui/operator_api.hpp"
#include "ui/splash.hpp"
#include "util.hpp"
#include "util_math.hpp"

#include <cstring>

#define SIM_EXPORT(name) extern "C" __attribute__((export_name(#name), used))

namespace {

namespace op = kernel::ui::operator_api;

// ----- the machine -----------------------------------------------------------

// In bus order, as in hal/wasm/topology.tsv.
enum Drive : size_t { X, Y1, Y2, Z, A, C, SPINDLE, NUM_DRIVES };
constexpr size_t   AXIS_OF[NUM_DRIVES] = {0, 1, 5, 2, 3, 4, 16};
constexpr uint32_t ENCODER_CPR = 51200;                     // ClearPath-EC -E
constexpr uint16_t PDO_BYTES = 18;                          // 0x1601 / 0x1A01
constexpr int32_t  UNITS_PER_MM = motion::COUNTS_PER_UNIT;  // per degree too

// Per axis: motion units one motor turn makes (5 mm pitch screws, 90:1 worms),
// travel, speed and acceleration in mm or degrees, and where it stands when the
// power comes on. Absolute encoders, so nothing has to be homed. Zero is the
// tool tip on the centre of the table face, with the table level.
struct AxisData { int32_t per_rev, lo, hi, vmax, accel, start; };
constexpr AxisData AXES[NUM_DRIVES] = {
    {5 * UNITS_PER_MM, -200, 200, 250, 2000, -120},
    {5 * UNITS_PER_MM, -200, 200, 250, 2000, 120},
    {5 * UNITS_PER_MM, -200, 200, 250, 2000, 120},
    {5 * UNITS_PER_MM, -20, 350, 250, 2000, 300},
    {4 * UNITS_PER_MM, -110, 30, 200, 1000, 0},
    {4 * UNITS_PER_MM, -3600, 3600, 200, 1000, 0},
    {60, 0, 0, 0, 0, 0},
};
constexpr int32_t SPINDLE_MAX_RPM   = 6'000;
constexpr int32_t SPINDLE_ACCEL_RPM = 6'000;                // per second
constexpr float   PART_TOP_MM = 50.0f;                      // G54 is the centre of its top

ethercat::FakeSlave g_drive_y1{1}, g_drive_y2{1}, g_drive_z{1}, g_drive_a{1}, g_drive_c{1}, g_drive_s{1};
ethercat::FakeSlave* const g_drives[NUM_DRIVES] = {
    &ethercat::g_fake_slave, &g_drive_y1, &g_drive_y2, &g_drive_z, &g_drive_a, &g_drive_c, &g_drive_s};
render::kinematic::KinematicChain g_chain;                  // for G43.4

bool g_booted = false;
bool g_bus_on = false;
bool g_mains_on = true;

// The head hangs on the Z screw, and a 5 mm pitch ballscrew turns under a load.
// A spring closes the brake; current opens it. The coil is wired to the drive's
// enabled output, not to miniOS, so it closes whatever stops working. The
// figures are typical for a small mill, not those of a particular part.
class HeadLoad {
public:
    static constexpr uint32_t CLOSE_US = 25'000;
    static constexpr uint32_t OPEN_US  = 40'000;
    static constexpr uint16_t DELAY_DISABLE_MS = 50;        // torque until it has closed

    void tick(ethercat::FakeSlave& drive) noexcept {
        constexpr double DT = 250e-6;
        constexpr uint32_t DT_US = 250;
        const auto st = drive.cia_state();
        const bool enabled = g_mains_on && st == cia402::State::OperationEnabled;
        if (enabled) {
            torque_left_us_ = drive.brake_delay_ms() * 1000u;
        } else if (!g_mains_on || st == cia402::State::Fault || st == cia402::State::FaultReactionActive) {
            torque_left_us_ = 0;                            // the power stage is off at once
        } else {
            torque_left_us_ -= torque_left_us_ < DT_US ? torque_left_us_ : DT_US;
        }
        torque_ = enabled || torque_left_us_ != 0;

        if (enabled != coil_) { coil_ = enabled; since_us_ = 0; }
        else if (since_us_ < OPEN_US) since_us_ += DT_US;
        if (since_us_ >= (coil_ ? OPEN_US : CLOSE_US)) closed_ = !coil_;

        if (torque_ || holds()) { speed_ = 0.0; part_ = 0.0; return; }
        // Falling against the shorted motor windings (0x605A = -1), which slow
        // it to about 100 mm/s but cannot hold it.
        speed_ += (3000.0 - speed_ * 30.0) * DT;            // mm/s
        part_ += speed_ * DT * (ENCODER_CPR / 5.0);
        const int32_t whole = static_cast<int32_t>(part_);
        part_ -= whole;
        constexpr int32_t kStop = (AXES[Z].lo - 2) * static_cast<int32_t>(ENCODER_CPR / 5);
        int32_t pos = drive.cia_actual_pos() - whole;
        if (pos < kStop) { pos = kStop; speed_ = 0.0; }     // on the rubber stop
        drive.set_shaft_position(pos);
    }
    bool holds() const noexcept { return fitted_ && closed_; }
    bool torque() const noexcept { return torque_; }
    bool fitted() const noexcept { return fitted_; }
    void fit(bool on) noexcept { fitted_ = on; }
private:
    bool fitted_ = true;
    bool closed_ = true;
    bool coil_ = false;
    bool torque_ = false;
    uint32_t since_us_ = OPEN_US;
    uint32_t torque_left_us_ = 0;
    double speed_ = 0.0;
    double part_ = 0.0;
};
HeadLoad g_head;

// What each motor has to give: its own and the load's inertia, friction, and the
// weight of the head and the table. Typical figures for a machine of this size,
// not a particular motor's, and cutting forces are not in them: an estimate.
struct MotorLoad { double inertia, friction, peak; };        // kg m2, Nm, Nm, at the shaft
constexpr MotorLoad LOADS[NUM_DRIVES] = {
    {1.4e-4, 0.12, 3.0}, {1.25e-4, 0.12, 3.0}, {1.25e-4, 0.12, 3.0}, {1.5e-4, 0.10, 3.0},
    {1.3e-4, 0.15, 3.0}, {0.9e-4, 0.12, 3.0}, {1.5e-3, 0.25, 4.0}};
constexpr double HEAD_NM  = 0.39;                           // 45 kg on a 5 mm pitch screw
constexpr double TABLE_NM = 0.08;                           // 12 kg, 30 mm off the axis, 90:1
void tick_torque() noexcept {
    constexpr double DT = 250e-6, TWO_PI = 6.283185307179586;
    static struct { int32_t pos; double speed, accel; bool known; } m[NUM_DRIVES]{};
    for (size_t i = 0; i < NUM_DRIVES; ++i) {
        auto& d = *g_drives[i];
        const int32_t pos = d.cia_actual_pos();
        const double raw = m[i].known ? static_cast<double>(pos - m[i].pos) / ENCODER_CPR * TWO_PI / DT : 0.0;
        m[i].pos = pos;
        m[i].known = true;
        // Smoothed over 2 ms and 5 ms: one encoder count per cycle is a lot of accel.
        const double before = m[i].speed;
        m[i].speed += (raw - before) * 0.125;
        m[i].accel += ((m[i].speed - before) / DT - m[i].accel) * 0.05;
        double nm = 0.0;
        if (g_mains_on && d.cia_state() == cia402::State::OperationEnabled && !(i == Z && g_head.holds())) {
            const double slow = m[i].speed / 2.0;            // rad/s
            const double part = slow > 1.0 ? 1.0 : slow < -1.0 ? -1.0 : slow;
            nm = LOADS[i].inertia * m[i].accel + LOADS[i].friction * part;
            if (i == Z) nm += HEAD_NM;
            if (i == A) nm += TABLE_NM * kernel::util::math::sin_approx(static_cast<float>(pos / static_cast<double>(ENCODER_CPR) * 4.0 / 360.0 * TWO_PI));
        }
        const double permille = nm / LOADS[i].peak * 1000.0;
        d.cia_set_torque(static_cast<int16_t>(permille > 1000.0 ? 1000.0 : permille < -1000.0 ? -1000.0 : permille));
    }
}

// Test: the second Y motor slips on its coupling and falls behind.
bool g_slip = false;
void tick_slip() noexcept {
    static int32_t behind = 0;
    auto& d = *g_drives[Y2];
    const bool on = d.cia_state() == cia402::State::OperationEnabled;
    if (!on && behind != 0) g_slip = false;                 // stopped where it is
    if (!on || !g_slip) {
        if (behind != 0) { behind = 0; d.cia_set_sag(0); }
        return;
    }
    static int32_t last = 0;
    const int32_t target = d.cia_target_pos();
    if (target != last) behind += target > last ? 40 : -40;
    last = target;
    d.cia_set_sag(behind);
}

// ----- state for the page ----------------------------------------------------

#define SIM_FIELDS(X) \
    X(time_ms) X(bus_state) X(slaves) X(lrw_wkc) X(lrw_expected) X(bus_fault) \
    X(estop) X(hold) X(stopping) X(queued) X(feed_override) X(program_state) X(program_line) X(program_fault_line) \
    X(feed) X(spindle_rpm) X(tool) X(mode) X(units_per_mm) \
    X(cmd_x) X(cmd_y) X(cmd_y2) X(cmd_z) X(cmd_a) X(cmd_c) X(cmd_s) X(pos_x) X(pos_y) X(pos_y2) X(pos_z) X(pos_a) X(pos_c) X(pos_s) X(fault_x) X(fault_y) X(fault_y2) X(fault_z) X(fault_a) X(fault_c) X(fault_s) X(enc_x) X(enc_y) X(enc_y2) X(enc_z) X(enc_a) X(enc_c) X(enc_s) X(cpr_x) X(cpr_y) X(cpr_y2) X(cpr_z) X(cpr_a) X(cpr_c) X(cpr_s) X(per_rev_x) X(per_rev_y) X(per_rev_y2) X(per_rev_z) X(per_rev_a) X(per_rev_c) X(per_rev_s) \
    X(cia_x) X(cia_y) X(cia_y2) X(cia_z) X(cia_a) X(cia_c) X(cia_s) X(sw_x) X(sw_y) X(sw_y2) X(sw_z) X(sw_a) X(sw_c) X(sw_s) X(cw_x) X(cw_y) X(cw_y2) X(cw_z) X(cw_a) X(cw_c) X(cw_s) X(err_x) X(err_y) X(err_y2) X(err_z) X(err_a) X(err_c) X(err_s) X(al_x) X(al_y) X(al_y2) X(al_z) X(al_a) X(al_c) X(al_s) \
    X(min_x) X(min_y) X(min_y2) X(min_z) X(min_a) X(min_c) X(min_s) X(max_x) X(max_y) X(max_y2) X(max_z) X(max_a) X(max_c) X(max_s) X(trq_x) X(trq_y) X(trq_y2) X(trq_z) X(trq_a) X(trq_c) X(trq_s) X(skew) X(max_skew) X(squaring) X(tcp) \
    X(brake_fitted) X(brake_closed) X(torque_z) X(mains)

struct SimState {
#define X(f) int32_t f;
    SIM_FIELDS(X)
#undef X
};
SimState g_state{};
constexpr char kFieldNames[] =
#define X(f) #f ","
    SIM_FIELDS(X)
#undef X
    ;

char g_text[cnc::programs::MAX_PROGRAM_SIZE + 1];           // program text in, messages out
uint8_t g_rgba[kernel::ui::FB_WIDTH * kernel::ui::FB_HEIGHT * 4];
hal::wasm::Rect g_damage{};

void refresh_state() {
    const auto& m = ethercat::g_master_a;
    auto& s = g_state;
    s.time_ms       = static_cast<int32_t>(hal::wasm::now_ns() / 1'000'000ULL);
    s.bus_state     = static_cast<int32_t>(m.state());
    s.slaves        = static_cast<int32_t>(m.slave_count());
    s.lrw_wkc       = static_cast<int32_t>(m.stats().lrw_last_wkc.load(std::memory_order_relaxed));
    s.lrw_expected  = static_cast<int32_t>(m.stats().lrw_expected_wkc.load(std::memory_order_relaxed));
    s.bus_fault     = m.is_deadline_faulted();
    s.estop         = motion::g_motion.estop_latched();
    s.hold          = motion::g_motion.hold_active();
    s.stopping      = motion::g_motion.stop_active();
    s.queued        = motion::g_motion.path_waiting(0);
    s.feed_override = motion::g_motion.channel(0).overrides.feed_permille / 10;
    const auto snap = cnc::interp::g_runtime.snapshot(0);
    s.program_state      = static_cast<int32_t>(snap.state);
    s.program_line       = static_cast<int32_t>(snap.line);
    s.program_fault_line = static_cast<int32_t>(snap.fault_line);
    s.feed          = static_cast<int32_t>(snap.feed);
    s.tool          = static_cast<int32_t>(snap.active_tool);
    s.spindle_rpm   = motion::g_motion.axis(AXIS_OF[SPINDLE]).target_velocity;
    s.mode          = static_cast<int32_t>(op::machine_snapshot().operator_mode);
    s.units_per_mm  = UNITS_PER_MM;

    int32_t* const cmd = &s.cmd_x;
    int32_t* const pos = &s.pos_x;
    int32_t* const fault = &s.fault_x;
    int32_t* const enc = &s.enc_x;
    int32_t* const cpr = &s.cpr_x;
    int32_t* const cia = &s.cia_x;
    int32_t* const sw = &s.sw_x;
    int32_t* const cw = &s.cw_x;
    int32_t* const err = &s.err_x;
    int32_t* const al = &s.al_x;
    int32_t* const per_rev = &s.per_rev_x;
    int32_t* const trq = &s.trq_x;
    int32_t* const lo = &s.min_x;
    int32_t* const hi = &s.max_x;
    for (size_t i = 0; i < NUM_DRIVES; ++i) {
        const auto& a = motion::g_motion.axis(AXIS_OF[i]);
        const auto& d = *g_drives[i];
        cmd[i]   = a.commanded_position;
        pos[i]   = a.actual_pos.load(std::memory_order_relaxed);
        fault[i] = a.fault_latched;
        enc[i]   = d.cia_actual_pos();
        cpr[i]   = ENCODER_CPR;
        cia[i]   = static_cast<int32_t>(d.cia_state());
        sw[i]    = d.cia_statusword();
        cw[i]    = d.cia_controlword();
        err[i]   = d.cia_error_code();
        al[i]    = d.al_state();
        per_rev[i] = AXES[i].per_rev;
        trq[i]   = a.actual_torque_permille.load(std::memory_order_relaxed);
        lo[i]    = AXES[i].lo * UNITS_PER_MM;
        hi[i]    = AXES[i].hi * UNITS_PER_MM;
    }
    if (const auto* g = motion::g_motion.gantry_of(AXIS_OF[Y2])) {
        s.skew     = g->skew;
        s.max_skew = g->max_skew;
        s.squaring = g->squaring;
    }
    s.tcp = snap.tcp_active;
    s.brake_fitted = g_head.fitted();
    s.brake_closed = g_head.holds();
    s.torque_z     = g_head.torque();
    s.mains        = g_mains_on;
}

void place_drives() {
    for (size_t i = 0; i < NUM_DRIVES; ++i) {
        g_drives[i]->place_on_bus(static_cast<uint16_t>(i), PDO_BYTES, ENCODER_CPR);
    }
    for (size_t i = 0; i < SPINDLE; ++i) {
        g_drives[i]->set_shaft_position(static_cast<int32_t>(
            static_cast<int64_t>(AXES[i].start) * UNITS_PER_MM * ENCODER_CPR / AXES[i].per_rev));
    }
    g_drives[Z]->set_brake_delay_ms(HeadLoad::DELAY_DISABLE_MS);
}

void set_axis_limits() {
    for (size_t i = 0; i < SPINDLE; ++i) {
        motion::g_motion.axis(AXIS_OF[i]).apply_drive_limits(AXES[i].vmax * UNITS_PER_MM,
                                                             AXES[i].accel * UNITS_PER_MM);
        (void)motion::g_motion.arm_post_homing_limits(
            AXIS_OF[i], AXES[i].lo * UNITS_PER_MM, AXES[i].hi * UNITS_PER_MM);
    }
    // No move before the brake is open.
    motion::g_motion.axis(AXIS_OF[Z]).brake.release_delay_us = HeadLoad::OPEN_US + 10'000;
    motion::g_motion.axis(AXIS_OF[SPINDLE]).apply_drive_limits(SPINDLE_MAX_RPM, SPINDLE_ACCEL_RPM);
}

} // namespace

namespace hal::wasm {

bool pass_through_drives(uint8_t* frame, size_t len) noexcept {
    if (!g_mains_on) return false;
    for (auto* d : g_drives) {
        if (!d->process_frame_in_place(frame, len)) return false;   // lost on the way
    }
    return true;
}

// The periods are those of the threads in kernel::boot::create_runtime_services.
void run_services(uint64_t tick) noexcept {
    motion::g_motion.sim_cycle();
    if (g_bus_on) ethercat::g_master_a.sim_cycle();
    for (auto* d : g_drives) d->service_pending();
    g_head.tick(*g_drives[Z]);
    tick_slip();
    tick_torque();
    if (tick % 4 == 0) {                                    // 1 ms
        cnc::interp::g_runtime.tick();
        macros::g_runtime.tick();
        ladder::g_runtime.tick();
        probe::g_runtime.tick();
    }
    if (tick % 1000 == 0) cnc::jobs::g_runtime.tick();      // 250 ms
}

} // namespace hal::wasm

extern "C" void __wasm_call_ctors();

// ----- called by the page ----------------------------------------------------

SIM_EXPORT(sim_boot) int sim_boot() {
    if (g_booted) return 1;
    __wasm_call_ctors();
    kernel::g_platform = &hal::wasm::platform();
    auto& uart = *kernel::g_platform->get_uart_ops();
    uart.puts("[miniOS wasm] booting\n");
    place_drives();

    kernel::boot::init_scheduler_and_trace();
    kernel::boot::init_vfs();
    devices::load_all_embedded();
    kernel::boot::load_runtime_tsvs();
    kernel::ui::init_ui_backends();
    kernel::ui::boot_ui_once();
    (void)machine::wiring::wire_motion_axes_from_topology(&uart);

    // Finds the drives, checks who they are, sets them up over CoE and opens the
    // gate to OP, as the bus_cfg_a thread does.
    ethercat::g_master_a.set_nic_index(1);
    g_bus_on = true;
    ethercat::bus_config_entry(&ethercat::g_master_a);
    set_axis_limits();
    // The machine's own geometry, for tool tip control (G43.4).
    const char* tsv = nullptr;
    size_t tsv_len = 0;
    if (kernel::vfs::lookup("system/machine/kinematic_default_5axis.tsv", tsv, tsv_len) &&
        render::kinematic::load_chain_from_tsv(g_chain, tsv, tsv_len)) {
        cnc::interp::g_runtime.set_tcp_chain(&g_chain);
    } else {
        uart.puts("[miniOS wasm] the machine's kinematics did not load\n");
    }
    // The axes are zero with the tip of this tool on the table, so its length is
    // in the machine zero already.
    (void)cnc::offsets::g_service.set_tool_value(0, 0.0f, 5.0f, 0.0f);
    (void)cnc::offsets::g_service.set_work_axis(0, 2, PART_TOP_MM);
    // Channel 1 only turns the spindle; it has no program of its own.
    (void)cnc::programs::g_store.clear_selection(1);
    // Until the bus runs, for two simulated seconds at most.
    for (int i = 0; i < 8000 && ethercat::g_master_a.state() != ethercat::State::Op; ++i) {
        hal::wasm::advance();
    }
    op::set_operator_mode(op::OperatorMode::Auto);
    refresh_state();
    g_booted = true;
    const bool ok = ethercat::g_master_a.state() == ethercat::State::Op;
    uart.puts(ok ? "[miniOS wasm] ready\n" : "[miniOS wasm] the EtherCAT bus did not reach OP\n");
    return ok ? 1 : 0;
}

// Run `us` microseconds of machine time.
SIM_EXPORT(sim_step) void sim_step(uint32_t us) {
    if (!g_booted) return;
    static uint64_t next_ui_ns = 0;
    static uint64_t next_touch_ns = 0;
    const uint64_t until = hal::wasm::now_ns() + static_cast<uint64_t>(us) * 1000ULL;
    while (hal::wasm::now_ns() + hal::wasm::TICK_NS <= until) {
        hal::wasm::advance();
        const uint64_t now = hal::wasm::now_ns();
        // The screen is outside the cycle, so a page may wait for the machine.
        if (now >= next_ui_ns) {
            next_ui_ns = now + 100'000'000ULL;
            next_touch_ns = now + 30'000'000ULL;
            kernel::ui::sim_ui_pass(true);
        } else if (hal::wasm::touch_waiting() && now >= next_touch_ns) {
            next_touch_ns = now + 30'000'000ULL;
            kernel::ui::sim_ui_pass(false);
        }
    }
    refresh_state();
}

SIM_EXPORT(sim_state) const int32_t* sim_state() { return reinterpret_cast<const int32_t*>(&g_state); }
SIM_EXPORT(sim_state_names) const char* sim_state_names() { return kFieldNames; }

SIM_EXPORT(sim_text) char* sim_text() { return g_text; }
SIM_EXPORT(sim_text_size) uint32_t sim_text_size() { return sizeof(g_text); }

// The program in sim_text() becomes the selected one. 0 while one is running.
SIM_EXPORT(sim_load_program) int sim_load_program() {
    g_text[sizeof(g_text) - 1] = '\0';
    constexpr char kName[] = "BROWSER.NGC";
    size_t idx = 0;
    return cnc::programs::g_store.write_program(kName, g_text) &&
           cnc::programs::g_store.find_by_name(kName, idx) &&
           cnc::programs::g_store.select(0, idx) &&
           cnc::interp::g_runtime.load_selected(0);
}

// A program too large for sim_text(). Its beginning is there, `head` bytes of
// it; the page hands over the rest in pieces, whenever sim_file_want() asks.
SIM_EXPORT(sim_open_file) int sim_open_file(uint32_t size, uint32_t head) {
    constexpr char kName[] = "BROWSER.NGC";
    size_t idx = 0;
    return head < sizeof(g_text) &&
           cnc::programs::g_store.add_file(kName, kName, size, g_text, head) &&
           cnc::programs::g_store.find_by_name(kName, idx) &&
           cnc::programs::g_store.select(0, idx) &&
           cnc::interp::g_runtime.load_selected(0);
}
cnc::stream::Request g_want{};
struct { uint32_t offset, size, to; } g_want_out{};
// Null if nothing is wanted, else where in the file, how much, and where to. One
// piece at a time: sim_file_done() before the next.
SIM_EXPORT(sim_file_want) const void* sim_file_want() {
    if (!cnc::stream::next_request(g_want)) return nullptr;
    g_want_out = {static_cast<uint32_t>(g_want.offset), static_cast<uint32_t>(g_want.size),
                  static_cast<uint32_t>(reinterpret_cast<uintptr_t>(g_want.to))};
    return &g_want_out;
}
SIM_EXPORT(sim_file_done) void sim_file_done(int ok) { cnc::stream::finish(g_want, ok != 0); }

// The text of the program that is selected now, whichever screen chose it.
SIM_EXPORT(sim_read_program) uint32_t sim_read_program() {
    const auto* p = cnc::programs::g_store.selected_program(0);
    const size_t n = p ? p->head_size : 0;
    if (p) std::memcpy(g_text, p->text.data(), n);
    g_text[n] = '\0';
    return static_cast<uint32_t>(n);
}

SIM_EXPORT(sim_fault_text) const char* sim_fault_text() {
    const auto snap = cnc::interp::g_runtime.snapshot(0);
    kernel::util::k_snprintf(g_text, sizeof(g_text), "%s", snap.fault_reason ? snap.fault_reason : "");
    return g_text;
}

// The hard keys beside the screen. They do what the screen's own buttons do.
SIM_EXPORT(sim_reset) int sim_reset() { return op::reset_alarm(); }
SIM_EXPORT(sim_estop) void sim_estop() { op::emergency_stop("panel"); }
SIM_EXPORT(sim_hold) void sim_hold() { (void)op::engage_hold(); }
// The feed knob, 0 to 150 %.
SIM_EXPORT(sim_feed_override) void sim_feed_override(int32_t percent) { op::set_feed_override(percent); }
SIM_EXPORT(sim_start) void sim_start() {
    op::set_operator_mode(op::OperatorMode::Auto);
    op::toggle_cycle();
}

// Brings the second side of Y back in line after a skew.
SIM_EXPORT(sim_square_y) int sim_square_y() {
    return motion::g_motion.square_gantry(static_cast<uint8_t>(AXIS_OF[Y2]));
}

SIM_EXPORT(sim_touch) void sim_touch(int32_t x, int32_t y, int32_t down) {
    hal::wasm::touch(x, y, down != 0);
}

// Copies what was drawn since the last call to an RGBA picture of the whole
// screen. Returns 0 if nothing was, else sim_damage() holds x, y, w, h.
SIM_EXPORT(sim_screen) const uint8_t* sim_screen() {
    if (!hal::wasm::take_damage(g_damage)) return nullptr;
    const uint32_t* px = kernel::ui::framebuffer().data();
    for (uint32_t y = g_damage.y; y < g_damage.y + g_damage.h; ++y) {
        const uint32_t* src = px + y * kernel::ui::FB_WIDTH + g_damage.x;
        uint8_t* dst = g_rgba + (y * kernel::ui::FB_WIDTH + g_damage.x) * 4;
        for (uint32_t x = 0; x < g_damage.w; ++x, dst += 4) {
            const uint32_t c = *src++;
            dst[0] = static_cast<uint8_t>(c >> 16);
            dst[1] = static_cast<uint8_t>(c >> 8);
            dst[2] = static_cast<uint8_t>(c);
            dst[3] = 255;
        }
    }
    return g_rgba;
}
SIM_EXPORT(sim_damage) const uint32_t* sim_damage() { return &g_damage.x; }

// The head without its brake, to see what the brake is for.
SIM_EXPORT(sim_fit_brake) void sim_fit_brake(int32_t on) { g_head.fit(on != 0); }
// The mains go, and with them the drives; miniOS stays up on its own supply. The
// drives do not come back: boot again for that.
SIM_EXPORT(sim_cut_mains) void sim_cut_mains() { g_mains_on = false; }

// Test hook: the panel's RESTART AT LINE with its question answered yes.
SIM_EXPORT(sim_test_restart) int sim_test_restart(uint32_t line) {
    static bool asked = false;
    if (!asked && !op::request_restart_review(line)) { op::cancel_restart(); return -1; }
    const auto r = op::restart_review_snapshot();
    asked = r.reading;
    if (r.reading) return 0;
    if (r.ok) op::confirm_restart(); else op::cancel_restart();
    return r.ok ? 1 : -1;
}

// Test hooks: a drive fault, and frames lost on the wire.
SIM_EXPORT(sim_test_drive_fault) void sim_test_drive_fault(uint32_t drive) {
    if (drive < NUM_DRIVES) g_drives[drive]->cia_inject_fault(200);
}
SIM_EXPORT(sim_test_slip) void sim_test_slip() { g_slip = true; }
SIM_EXPORT(sim_test_drop_frames) void sim_test_drop_frames(uint32_t n) {
    ethercat::g_fake_slave.set_drop_next_frames(static_cast<uint16_t>(n));
}
