// SPDX-License-Identifier: MIT OR Apache-2.0
// The browser machine: a 5-axis mill with a trunnion table that can turn like a
// lathe, a chain of 28 tools with a swing arm, a tool setter, nine emulated EtherCAT drives, two of them
// on Y, and a Beckhoff EL5042 with the angle encoder of the table. Boots miniOS, runs its services from a
// simulated clock and is the interface to the page (machines/sim.js).

#include "hal_wasm.hpp"

#include "automation/ladder_runtime.hpp"
#include "automation/macro_runtime.hpp"
#include "automation/probe_runtime.hpp"
#include "cnc/interpreter.hpp"
#include "cnc/jobs.hpp"
#include "cnc/offsets.hpp"
#include "cnc/program_stream.hpp"
#include "cnc/programs.hpp"
#include "cnc/setup.hpp"
#include "devices/embedded.hpp"
#include "ethercat/bus_config.hpp"
#include "ethercat/fake_slave.hpp"
#include "ethercat/master.hpp"
#include "fs/vfs.hpp"
#include "kernel/main.hpp"
#include "machine/machine_registry.hpp"
#include "machine/mcodes.hpp"
#include "machine/motion_wiring.hpp"
#include "machine/toolchanger.hpp"
#include "machine/toollife.hpp"
#include "machine/spindlehealth.hpp"
#include "machine/toollibrary.hpp"
#include "machine/toolpods.hpp"
#include "machine/toolsetter.hpp"
#include "machine/kincal.hpp"
#include "machine/workprobe.hpp"
#include "sim_work.hpp"
#include "gear_load.hpp"
#include "machine/spindlelock.hpp"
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
enum Drive : size_t { X, Y1, Y2, Z, A, C, SPINDLE, CHAIN, ARM, NUM_DRIVES };
constexpr size_t   AXIS_OF[NUM_DRIVES] = {0, 1, 5, 2, 3, 4, 16, 6, 7};
constexpr uint32_t ENCODER_CPR = 51200;                     // ClearPath-EC -E
// The spindle and the direct drives of A and C: 23 bits a turn, or the steps of the
// encoder would show on a gear. A power of two, so a turn is still a turn after the
// 32 bits of 0x6064 have rolled over.
constexpr uint32_t FINE_CPR = 1u << 23;
constexpr uint32_t CPR[NUM_DRIVES] = {ENCODER_CPR, ENCODER_CPR, ENCODER_CPR, ENCODER_CPR, FINE_CPR,
                                      FINE_CPR, FINE_CPR, ENCODER_CPR, ENCODER_CPR};
constexpr uint16_t PDO_BYTES = 18;                          // 0x1601 / 0x1A01
constexpr int32_t  UNITS_PER_MM = motion::COUNTS_PER_UNIT;  // per degree too

// Per axis: motion units that `turns` motor turns make (5 mm pitch screws, direct drives on
// A and C, three turns for one of the 28 pockets of the tool chain, 20:1 on the arm that swaps tools),
// travel, speed and acceleration in mm or degrees, and where it stands when the
// power comes on. Absolute encoders, so nothing has to be homed. Zero is the
// tool tip on the centre of the table face, with the table level.
struct AxisData { int32_t per_rev, lo, hi, vmax, accel, start, turns = 1; };
constexpr AxisData AXES[NUM_DRIVES] = {
    {5 * UNITS_PER_MM, -165, 165, 250, 2000, -120},
    {5 * UNITS_PER_MM, -200, 240, 250, 2000, 120},
    {5 * UNITS_PER_MM, -200, 240, 250, 2000, 120},
    {5 * UNITS_PER_MM, -44, 326, 250, 2000, 300},
    // A: 100 rpm. 1500 degrees/s2 and the weight of the table take 96 of the 119 Nm of its motors;
    // over the whole tilt it gets to 76 rpm before it has to brake.
    {360 * UNITS_PER_MM, -110, 30, 600, 1500, 0},
    {360 * UNITS_PER_MM, -3600, 3600, 200, 1000, 0},
    {60, 0, 0, 0, 0, 0},
    {30 * UNITS_PER_MM, -36000, 36000, 193, 360, 0, 7},
    {18 * UNITS_PER_MM, -5, 275, 600, 3000, 0},
};
constexpr int32_t SPINDLE_MAX_RPM   = 15'000;
constexpr int32_t SPINDLE_ACCEL_RPM = 6'000;                // per second
constexpr float   PART_TOP_MM = 50.0f;                      // G54 is the centre of its top

ethercat::FakeSlave g_drive_y1{1}, g_drive_y2{1}, g_drive_z{1}, g_drive_a{1}, g_drive_c{1}, g_drive_s{1}, g_drive_chain{1}, g_drive_arm{1};
ethercat::FakeSlave* const g_drives[NUM_DRIVES] = {
    &ethercat::g_fake_slave, &g_drive_y1, &g_drive_y2, &g_drive_z, &g_drive_a, &g_drive_c, &g_drive_s,
    &g_drive_chain, &g_drive_arm};
// Slots follow the ec0 discovery order. Keep the motion array in UI order.
constexpr uint16_t SLOT[NUM_DRIVES] = {6,7,12,8,9,10,11,13,14};
ethercat::FakeSlave g_coupler{1}, g_di{1}, g_do{1}, g_ai{1}, g_scale{1};
ethercat::FakeSlave* const g_io[] = {&g_coupler, &g_di, &g_do, &g_ai, &g_scale};
// The ring on the table, a Renishaw RESOLUTE RESA30 with BiSS-C, 26 bits: read by an
// EL5042 in slot 5. It was not mounted with its zero at that of the axis.
ethercat::FakeSlave g_terminal{1};
bool g_ring_dead[2]{};
bool read_ring(size_t input, uint8_t bits, uint64_t& at) noexcept {
    if (input > 1 || bits != 26 || g_ring_dead[input]) return false;
    const auto& on = input == 0 ? g_drive_c : g_drive_s;
    at = ((static_cast<uint64_t>(static_cast<uint32_t>(on.cia_actual_pos())) << 3) + (input == 0 ? 12'345'678u : 54'321'987u)) & ((1u << 26) - 1u);
    return true;
}

bool g_booted = false;
bool g_bus_on = false;
bool g_mains_on = true;

constexpr double TABLE_NM = 64.0;                           // 80 kg, 81 mm off the A axis (scripts/mill_structure.py)
constexpr double TABLE_INERTIA = 1.40;                      // kg m2 incl. both 6:1 drives reflected at A
constexpr double CUT_ARM = 0.045;                           // m, from the A axis to a cut on the work

// The head hangs on the Z screw, and a 5 mm pitch ballscrew turns under a load. The
// table hangs from the A axis like a pendulum, and a direct drive has no gear that
// would hold it. A spring closes the brake of each; current opens it. The coil is wired to the drive's
// enabled output, not to miniOS, so it closes whatever stops working. That of Z is a mayr
// ROBA-stop-M of size 2, switched on the DC side: 10 ms to close, 33 to open. A has none
// chosen yet; its figures are typical for a small mill.
class BrakedLoad {
public:
    constexpr BrakedLoad(size_t drive, uint32_t close_us, uint32_t open_us) noexcept : drive_(drive), close_us_(close_us), open_us_(open_us), since_us_(open_us) {}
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
        else if (since_us_ < open_us_) since_us_ += DT_US;
        if (since_us_ >= (coil_ ? open_us_ : close_us_)) closed_ = !coil_;

        if (torque_ || holds()) { speed_ = 0.0; part_ = 0.0; return; }
        if (drive_ == A) {                                  // rad/s, back to level
            const double at = drive.cia_actual_pos() / static_cast<double>(FINE_CPR) * 6.283185307179586;
            speed_ += (-TABLE_NM / TABLE_INERTIA * kernel::util::math::sin_approx(static_cast<float>(at)) - speed_ * 3.0) * DT;
            part_ += speed_ * DT * (FINE_CPR / 6.283185307179586);
            const int32_t whole = static_cast<int32_t>(part_);
            part_ -= whole;
            drive.set_shaft_position(drive.cia_actual_pos() + whole);
            return;
        }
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
    size_t drive() const noexcept { return drive_; }
    uint32_t open_us() const noexcept { return open_us_; }
    bool fitted() const noexcept { return fitted_; }
    void fit(bool on) noexcept { fitted_ = on; }
private:
    size_t drive_;
    uint32_t close_us_, open_us_;
    bool fitted_ = true;
    bool closed_ = true;
    bool coil_ = false;
    bool torque_ = false;
    uint32_t since_us_;
    uint32_t torque_left_us_ = 0;
    double speed_ = 0.0;
    double part_ = 0.0;
};
BrakedLoad g_head{Z, 10'000, 33'000}, g_tilt{A, 25'000, 40'000};

// What each motor has to give: its own and the load's inertia, friction, and the
// weight of the head and the table. Typical figures for a machine of this size,
// not a particular motor's, and cutting forces are not in them: an estimate. X and Y have
// Teknic's CPM-ECHP-3436J at 75 V: 4.27 Nm at its peak up to 3200 rpm, a rotor of 2.085e-4. Z has the
// CPM-ECHP-2346F: 4.38 Nm, still 2.86 at 3000 rpm, 0.99 for good, a rotor of 3.5e-5. The spindle has a
// Siemens 1FE1042-6WN: 11 Nm for good, 14 for 40 % of the time, 22 at the 48 A that it may get for a
// moment; what turns is from scripts/mill_spindle.py, with 0.3e-3 for a tool.
struct MotorLoad { double inertia, friction, peak; };        // kg m2, Nm, Nm, at the shaft
constexpr MotorLoad LOADS[NUM_DRIVES] = {
    // X and Y turn screws of 32 mm, 6.7e-4 kg m2 for each metre: half of what they have to speed up.
    {6.8e-4, 0.15, 4.27}, {6.6e-4, 0.15, 4.27}, {6.6e-4, 0.15, 4.27}, {1.8e-4, 0.10, 4.38},
    {TABLE_INERTIA, 3.00, 240.0},                           // virtual A output, twin belts, assumed short-duration cap
    {0.34, 1.50, 58.0}, {2.6e-3, 0.40, 22.0},
    // 41 kg of chain, carriers, pots and tools on a radius of 80.9 mm, 24 motor turns for one of
    // the wheel: 0.27 kg m2 there. Friction is a tenth of the weight.
    // The arm has a CPM-ECHP-2346F like Z; ARM_TOOL comes on top for each tool in its jaws.
    {5.2e-4, 0.16, 3.0}, {9.2e-5, 0.12, 4.38}};
constexpr double ARM_TOOL = 5.3e-4;                         // 5 kg on 205 mm, through 20:1: the heaviest (scripts/mill_arm.py)
int g_arm_tools = 0;
static_assert(LOADS[ARM].peak > 0.0);                       // one for each
constexpr double HEAD_NM  = 0.59;                           // 75 kg on a 5 mm pitch screw
// What the cut asks of the motors, from the page's model of the material: Nm at the
// spindle and at the table, N on the tool along X, Y and Z. Not renewed, it ends.
struct CutLoad { double spindle, table, x, y, z; uint32_t cycles; };
CutLoad g_cut{};

double g_spindle_nm = 0.0;                                      // what the spindle motor gives, for its heat
// The two shaft errors are applied to the next CSP sample, before the
// encoder rings and the existing phase monitor read it. No reference offset
// is added to the commands or to the phase error calculation.
void tick_gear_load() noexcept {
    namespace gl = hal::wasm::gear_load;
    auto& p = gl::model;
    const auto& g = cnc::interp::g_runtime.gear(0);
    if (!g.cutting && !p.active) return;
    const auto& link = motion::g_motion.sync_link();
    double axial = 0;
    if (g.cutting) {
        double norm = 0;
        for (size_t i=0;i<3;++i) {
            axial += (motion::g_motion.axis(g.axis[i]).actual_position_feedback-g.base[i])*g.along[i];
            norm += g.along[i]*g.along[i];
        }
        if (norm>0) axial /= norm;
    }
    const double angle = gl::tau*(g_drive_s.cia_actual_pos()%static_cast<int32_t>(FINE_CPR))/FINE_CPR;
    p.advance(g,axial,angle,link.error.load(std::memory_order_relaxed),link.lost.load(std::memory_order_acquire)!=nullptr);
    if (!p.feeding || !g_mains_on || !link.on.load(std::memory_order_acquire)) {
        g_drive_c.cut_lag = g_drive_s.cut_lag = 0;
        p.s.rate = p.c.rate = p.s.lag = p.c.lag = 0;
        return;
    }
    const auto response = [&](Drive i, gl::Servo& motor, double load, double sign, double hz, double rpm) {
        const auto& axis = LOADS[i];
        const double drag = sign*axis.friction*gl::clip(rpm*gl::tau/120,1);
        g_drives[i]->cut_lag = motor.step(load,sign,axis.inertia,hz,drag,axis.peak,FINE_CPR);
        if (gl::mag(motor.request)>axis.peak) p.saturated = true;
    };
    response(SPINDLE,p.s,p.spindle_cut,p.s_sign,p.s_hz,g.rpm);
    response(C,p.c,p.work_cut,p.c_sign,p.c_hz,p.c_rpm);
}

void tick_torque() noexcept {
    tick_gear_load();
    if (g_cut.cycles != 0 && --g_cut.cycles == 0) g_cut = {};
    constexpr double SCREW = 0.005 / 6.283185307179586 / 0.9;  // Nm per N, 5 mm pitch
    constexpr double DT = 250e-6, TWO_PI = 6.283185307179586;
    static struct { int32_t pos; double speed, accel; bool known; } m[NUM_DRIVES]{};
    for (size_t i = 0; i < NUM_DRIVES; ++i) {
        auto& d = *g_drives[i];
        const int32_t pos = d.cia_actual_pos();
        const double raw = m[i].known ? static_cast<double>(static_cast<int32_t>(static_cast<uint32_t>(pos) - static_cast<uint32_t>(m[i].pos))) / CPR[i] * TWO_PI / DT : 0.0;
        m[i].pos = pos;
        m[i].known = true;
        // Smoothed over 2 ms and 5 ms: one encoder count per cycle is a lot of accel.
        const double before = m[i].speed;
        m[i].speed += (raw - before) * 0.125;
        m[i].accel += ((m[i].speed - before) / DT - m[i].accel) * 0.05;
        double nm = 0.0;
        if (g_mains_on && d.cia_state() == cia402::State::OperationEnabled && !(i == Z && g_head.holds()) && !(i == A && g_tilt.holds())) {
            const double slow = m[i].speed / 2.0;            // rad/s
            const double part = slow > 1.0 ? 1.0 : slow < -1.0 ? -1.0 : slow;
            nm = (LOADS[i].inertia + (i == ARM ? ARM_TOOL * g_arm_tools : 0.0)) * m[i].accel + LOADS[i].friction * part;
            if (i == Z) nm += HEAD_NM - g_cut.z * SCREW;
            if (i == X) nm -= g_cut.x * SCREW;
            if (i == Y1 || i == Y2) nm -= g_cut.y * SCREW * 0.5;
            if (i == SPINDLE || i == C) nm += (i == C ? g_cut.table : g_cut.spindle) * (m[i].speed > 1.0 ? 1.0 : m[i].speed < -1.0 ? -1.0 : 0.0);
            if (i == A) nm += TABLE_NM * kernel::util::math::sin_approx(static_cast<float>(pos / static_cast<double>(FINE_CPR) * TWO_PI)) + g_cut.y * CUT_ARM;
        }
        const auto& load = hal::wasm::gear_load::model;
        if (load.feeding && g_mains_on && d.cia_state()==cia402::State::OperationEnabled) {
            if (i == SPINDLE) nm = load.s.motor;
            if (i == C) nm = load.c.motor;
        }
        if (i == SPINDLE) g_spindle_nm += (nm - g_spindle_nm) * 0.05;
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

hal::wasm::Work g_work;

// What is wrong with the axes of this machine, which only the page knows. Mm and radians:
// the line of A off in Y and Z, tilted about Y and Z; that of C off in X and Y, tilted
// about X and Y; X to Y, X to Z and Y to Z away from square.
double g_truth[11]{};
// And how X, Y and Z bend: for each of the six curves of machine/kincal.hpp a bow and an S,
// mm, over the part of the axis that the ball reaches; beyond that they go on. A wave of
// 0.3 um from one bolt of the rails to the next is there too, which no fit takes out.
// machines/sim_mill.js has the same in bend().
double g_bend[6][2]{};
double bend(size_t n, double at) noexcept {
    static constexpr double MID[3] = {0.0, 0.0, 62.0}, HALF[3] = {135.0, 155.0, 120.0};
    if (g_bend[n][0] == 0.0 && g_bend[n][1] == 0.0) return 0.0;
    double t = (at - MID[n / 2]) / HALF[n / 2], sn = 0.0, cs = 0.0;
    t = t < -1.4 ? -1.4 : t > 1.4 ? 1.4 : t;
    kernel::util::math::sincos_d(at * (6.283185307179586 / 30.0), sn, cs);
    return g_bend[n][0] * (t * t - 1.0 / 3.0) + g_bend[n][1] * t * (t * t - 0.6) + 0.0003 * sn;
}

// What X and Y turn by as they run, how much longer Y and Z are than X, and how the cradle
// gives way under its weight: machine::kincal::Errors::more, over the same part of the axes.
double g_more[machine::kincal::MORE]{};

// The tool magazine, the drawbar, the tool setter and the probe, from what the motors really
// did. It knows nothing of the control's plans, so a wrong step shows as a crash.
class ToolGear {
public:
    static constexpr int POCKETS = 28;
    static constexpr int EDGES = 3;
    // The pot: how far it may be from an end for the switch there still to see its lever.
    static constexpr float SEEN = 0.04f;
    static constexpr float DRAWBAR_MS = 150.0f, SHUTTER_MS = 400.0f, ARM_MS = 250.0f, POT_MS = 460.0f;   // typical, not published
    static constexpr float RELEASE_BAR = 61.5f;
    // What a tool really measures. A new one is never quite as the list says; the
    // tool setter finds out. Machine zero is the tip of a tool of 120 mm.
    struct Real { double length, side; cnc::offsets::ToolKind kind; bool known; int16_t library; uint8_t ext; double corner, width; char insert; };

    void fill() noexcept {
        const auto& ch = machine::toolpods::g_service.changer();
        const auto* pod = machine::toolpods::g_service.pod(ch.pod);
        if (!ch.used || !pod) return;
        for (size_t i = 0; i < pod->station_count && i < POCKETS; ++i) { pocket_[i] = static_cast<uint8_t>(pod->stations[i].physical_tool); listed_[i] = pod->stations[i].virtual_tool; }
        pocket_[0] = 0;
        held_ = 1;
        const auto& st = machine::toolpods::g_service.setter();
        beam_[0] = st.y; beam_[1] = st.z;
        put_in();
    }
    // Where the setter really is, mm from where the tool file has it. Only a calibration finds it.
    void move_setter(double y, double z) noexcept { off_[0] = y; off_[1] = z; }
    // Whoever says on the panel that a pocket is empty has taken the tool out, and whoever says that
    // a tool nobody had is in it has put it there. A list that is only put right moves nothing.
    void restock() noexcept {
        const auto* pod = machine::toolpods::g_service.pod(machine::toolpods::g_service.changer().pod);
        const size_t n = pod ? pod->station_count : 0;
        const auto listed = [&](int tool) { for (size_t i = 0; i < n; ++i) if (pod->stations[i].virtual_tool == tool) return true; return false; };
        const auto here = [&](int tool) { for (const uint8_t t : pocket_) if (t == tool) return true; return held_ == tool || jaw_[0] == tool || jaw_[1] == tool; };
        for (size_t i = 0; i < n && i < POCKETS; ++i) {
            const uint16_t now = pod->stations[i].virtual_tool, was = listed_[i];
            if (now == was) continue;
            listed_[i] = now;
            if (was != 0 && pocket_[i] == was && !listed(was)) pocket_[i] = 0;
            if (now != 0 && pocket_[i] == 0 && !here(now)) pocket_[i] = static_cast<uint8_t>(now);
        }
    }
    // Whoever loads a tool of the library on the panel also puts it in the pocket.
    void put_in() noexcept {
        restock();
        for (size_t i = 0; i < POCKETS; ++i) {
            const auto& t = cnc::offsets::g_service.tool_offsets()[i];
            auto& r = real_[i];
            if (r.known && r.library == t.library && r.ext == t.ext) continue;
            const auto* item = t.library < 0 ? nullptr : machine::toollibrary::g_service.item(static_cast<size_t>(t.library));
            if (!item) continue;
            const int off = i == 0 || item->kind == cnc::offsets::ToolKind::Master ? 0 : static_cast<int>((i * 7919u + static_cast<size_t>(t.library) * 31u) % 301u) - 150;  // up to 0.15 mm
            const double side = item->kind == cnc::offsets::ToolKind::Turn ? item->reach : item->radius;
            r = {item->length + t.ext - machine::toolpods::g_service.changer().gauge_zero + off * 1e-3,
                 side > 0.0 ? side + off * 2e-4 : 0.0, item->kind, true, t.library, t.ext,
                 item->kind == cnc::offsets::ToolKind::Turn ? item->radius + off * 1e-4 : item->corner > 0.0f ? item->corner + off * 1e-4 : 0.0,
                 item->width > 0.0f ? item->width + off * 2e-4 : 0.0, item->insert};
        }
    }
    const Real* real(int tool) const noexcept { return tool >= 1 && tool <= POCKETS && real_[tool - 1].known ? &real_[tool - 1] : nullptr; }

    void tick() noexcept {                                  // every ms
        const auto& ch = machine::toolpods::g_service.changer();
        if (!ch.used) return;
        put_in();
        const auto want = [](const char* name) { bool v = false; (void)machine::g_registry.get_bool(name, v); return v ? 1.0f : 0.0f; };
        const float clamp = clamp_, low = low_, pot = pot_;
        // The oil has to press as hard as the springs pull before the drawbar moves, and twice that at the end.
        const float begin = RELEASE_BAR * springs_;
        if (want("tool_unclamp") > 0.0f) {
            if (clamp_ <= 0.0f && oil_ < begin) oil_ += 1.0f;
            else { clamp_ = step(clamp_, 1.0f, 1.0f / DRAWBAR_MS); oil_ = clamp_ < 1.0f ? begin * (1.0f + 0.96f * clamp_) : step(oil_, 140.0f, 1.0f); }
        } else {
            clamp_ = step(clamp_, 0.0f, 1.0f / DRAWBAR_MS);
            oil_ = step(oil_, 0.0f, 3.0f);
        }
        door_  = step(door_, want("magazine_door"), 1.0f / SHUTTER_MS);
        low_   = cushioned(low_, want("arm_lower"), ARM_MS);
        // The slide in the hub follows its spring as the arm leaves its upper end: after 14.5 of the 35 mm
        // both bolts are out. One that is jammed holds the slide, and so its ring, back.
        bolts_ = arm_fault_ == ArmFault::Jammed ? 0.0f : low_ * 35.0f / 14.5f < 1.0f ? low_ * 35.0f / 14.5f : 1.0f;
        // Its valve has two coils and stays where it was put. The air in the cylinder is shut in, so
        // without pressure the pot stays too, unless the valve that shuts it in leaks.
        if (const bool lower = want("pot_lower") > 0.0f, lift = want("pot_lift") > 0.0f; lower != lift) valve_ = lower ? 1.0f : 0.0f;
        if (pot_fault_ == PotFault::Leak) pot_ = step(pot_, 1.0f, 1e-4f);
        else if (pot_fault_ != PotFault::NoAir) pot_ = cushioned(pot_, valve_, POT_MS);
        const double x = at(X), y = at(Y1), z = at(Z), arm = at(ARM), chain = at(CHAIN);
        const double at_ = chain * POCKETS / 360.0 + (pot_fault_ == PotFault::Belt ? 8.0 / 60.0 : 0.0);      // the belt jumped one of 60 teeth
        const double turn = at_ - static_cast<int>(at_ / POCKETS) * POCKETS;
        const int near = static_cast<int>(turn < 0 ? turn - 0.5 : turn + 0.5);
        const size_t front = static_cast<size_t>((near % POCKETS + POCKETS) % POCKETS);
        const bool lined = close(turn, near, 0.02), moves = !close(arm, arm_, 1e-4), turns = !close(chain, chain_, 1e-4);
        const bool place = close(x, ch.x, 0.1) && close(y, ch.y, 0.1) && close(z, ch.z, 0.1);
        // The jaws of an end close round a tool at these angles only. Which end is at the spindle?
        const bool one = close(arm, 90.0, 0.15), other = close(arm, 270.0, 0.15), grip = one || other;
        const bool parked = close(arm, 0.0, 3.0) || close(arm, 180.0, 3.0);
        const bool away = y < ch.y - 100.0 || (held_ == 0 && z > ch.z + 20.0);
        const size_t end = other ? 1 : 0;
        const auto hit = [this](int code) { if (crash_ == 0) crash_ = code; };
        // A tool nobody holds falls.
        if (clamp < 1.0f && clamp_ >= 1.0f && held_ != 0 && !(place && grip && low_ <= 0.0f)) { hit(1); held_ = 0; }
        if (moves && low_ <= 0.0f && clamp_ > 0.0f && held_ != 0) { hit(1); held_ = 0; }
        if (low <= 0.0f && low_ > 0.0f) {                       // it pulls both tools
            if (!grip) hit(4);
            if (place && held_ != 0) { if (clamp_ < 1.0f) hit(1); else { jaw_[end] = held_; held_ = 0; } }
            else if (!place && !away) hit(3);
            if (pot_ < 1.0f || !lined) hit(5); else { jaw_[1 - end] = pocket_[front]; pocket_[front] = 0; }
        }
        if (low > 0.0f && low_ <= 0.0f) {                       // and pushes them in
            if (!grip) hit(4);
            if (place && jaw_[end] != 0) { if (clamp_ < 1.0f || held_ != 0) hit(1); held_ = jaw_[end]; jaw_[end] = 0; }
            if (jaw_[1 - end] != 0) { if (pot_ < 1.0f || !lined || pocket_[front] != 0) hit(5); pocket_[front] = jaw_[1 - end]; jaw_[1 - end] = 0; }
        }
        // Anything that would hit something.
        if (!parked && door_ < 1.0f) hit(2);
        if (!parked && !place && !away) hit(3);
        if (moves && low_ > 0.0f && low_ < 1.0f) hit(4);
        if (moves && low_ <= 0.0f && ((arm > 90.3 && arm < 176.0) || arm > 270.3 || jaw_[0] != 0 || jaw_[1] != 0)) hit(4);
        if (moves && low_ <= 0.0f && !parked && pot_ > 0.0f && pot_ < 1.0f) hit(5);
        if (moves && low_ >= 1.0f && bolts_ < 1.0f && (jaw_[0] != 0 || jaw_[1] != 0)) hit(21);
        g_arm_tools = (jaw_[0] != 0) + (jaw_[1] != 0);
        if (pot != pot_ && !parked) hit(5);
        // Two tools side by side in the chain, 63.5 mm apart. No holder is thinner than its flange of 40.
        const auto half = [this](int tool) { const Real* t = real(tool); return tool == 0 ? 0.0 : t && t->side > 20.0 ? t->side : 20.0; };
        for (size_t i = 0; i < POCKETS; ++i) if (half(pocket_[i]) + half(pocket_[(i + 1) % POCKETS]) > 63.5) hit(5);
        if (turns && pot_ > 0.15f) hit(5);                      // so far it is still held in its carrier
        if (!parked && motion::g_motion.axis(AXIS_OF[SPINDLE]).target_velocity != 0) hit(6);
        if (clamp_ > 0.0f && motion::g_motion.axis(AXIS_OF[SPINDLE]).target_velocity != 0) hit(7);
        arm_ = arm; chain_ = chain;
        const auto put = [](const char* name, bool v) { (void)machine::g_registry.set_bool(name, v); };
        put("tool_clamped", clamp_ <= 0.0f && held_ != 0); put("tool_missing", clamp_ <= 0.0f && held_ == 0); put("tool_unclamped", clamp_ >= 1.0f);
        put("magazine_shut", door_ <= 0.0f); put("magazine_open", door_ >= 1.0f);
        put("arm_is_up", low_ <= 0.0f); put("arm_is_down", low_ >= 1.0f);
        put("arm_locked", arm_fault_ == ArmFault::StuckOn || (low_ >= 1.0f && bolts_ >= 1.0f && arm_fault_ != ArmFault::Dead));
        put("pot_is_up", pot_ <= SEEN && pot_fault_ != PotFault::NoUp);
        put("pot_is_down", pot_ >= 1.0f - SEEN * 0.1f && pot_fault_ != PotFault::NoDown);
        put("pocket_in_line", lined);
        put("tool_setter", touching_);
        // The radio of the probe. Until it has an answer it shows an error, and a probe
        // that is not at rest.
        awake_ = want("probe_on") > 0.0f && radio_ != 1 ? (awake_ < WAKE_MS ? awake_ + 1 : awake_) : 0;
        put("probe_error", awake_ < WAKE_MS);
        put("probe_touch", probe_level());
        put("probe_battery", awake_ >= WAKE_MS && radio_ == 2);
        bool a = false, b = false;
        (void)machine::g_registry.get_bool("coolant_flood", a);
        (void)machine::g_registry.get_bool("coolant_mist", b);
        wet_ = a || b;
        ++ms_;
    }
    // The stylus: a disc on an arm that gives way in any direction. Or a beam along X,
    // which a cutter breaks only while one of its edges points across. Every cycle.
    void touch() noexcept {
        auto st = machine::toolpods::g_service.setter();
        st.y = static_cast<float>(beam_[0] + off_[0]); st.z = static_cast<float>(beam_[1] + off_[1]);
        touching_ = false;
        if (const Real* t = real(held_); st.used && t) {
            double x = at(X), y = at(Y1), r = t->side;
            if (t->kind == cnc::offsets::ToolKind::Drill) r = 0.0;
            if (t->kind == cnc::offsets::ToolKind::Turn) {
                double sn = 0.0, cs = 1.0;
                const double part = g_drives[SPINDLE]->cia_actual_pos() % static_cast<int32_t>(CPR[SPINDLE]) / static_cast<double>(CPR[SPINDLE]);
                kernel::util::math::sincos_d(part * 6.283185307179586, sn, cs);
                x += t->side * cs; y -= t->side * sn; r = 0.0;
            }
            if (st.laser) {
                const double tip_z = at(Z) - t->length, centre = at(Y1);
                double from = centre, to = y;
                if (t->kind != cnc::offsets::ToolKind::Turn) {
                    const double part = g_drives[SPINDLE]->cia_actual_pos() % static_cast<int32_t>(CPR[SPINDLE]) / static_cast<double>(CPR[SPINDLE]);
                    double most = 0.0, least = 0.0;
                    for (int i = 0; i < EDGES; ++i) {
                        double sn = 0.0, cs = 1.0;
                        kernel::util::math::sincos_d((part + static_cast<double>(i) / EDGES) * 6.283185307179586, sn, cs);
                        if (sn > most) most = sn;
                        if (sn < least) least = sn;
                    }
                    r = wide(*t, st.z - tip_z);
                    from = centre + r * least; to = centre + r * most;
                }
                if (from > to) { const double q = from; from = to; to = q; }
                const bool there = t->kind == cnc::offsets::ToolKind::Turn ? inside(*t, y == centre ? 0.0 : (st.y - centre) * t->side / (y - centre), st.z - tip_z)
                                                                          : tip_z <= st.z && from <= st.y && st.y <= to;
                touching_ = there || (wet_ && ms_ % 40u < 12u);
                motion::g_motion.touch_level(touching_);
                return;
            }
            const double dx = x - st.x, dy = y - st.y, reach = r + st.radius, tip = at(Z) - t->length;
            touching_ = tip <= st.z && dx * dx + dy * dy <= reach * reach;
        }
        motion::g_motion.touch_level(touching_);
    }
    // The probe: its ball is never quite on the spindle axis, and the radio needs 10 ms
    // to tell that it touches. Every cycle.
    void feel() noexcept {
        const Real* t = real(held_);
        bool now = false;
        if (t && t->kind == cnc::offsets::ToolKind::Probe) {
            double sn = 0.0, cs = 1.0;
            const double part = g_drives[SPINDLE]->cia_actual_pos() % static_cast<int32_t>(CPR[SPINDLE]) / static_cast<double>(CPR[SPINDLE]);
            kernel::util::math::sincos_d(part * 6.283185307179586, sn, cs);
            const double r = BALL, wx = at(X) + OFF_X * cs + OFF_Y * sn, wy = at(Y1) - OFF_X * sn + OFF_Y * cs, wz = at(Z) - t->length + r;
            // From the machine to the table: back round A, 25 mm above it, and round C.
            double q[3] = {wx - bend(2, at(Y1)) - bend(4, at(Z)), wy - g_truth[8] * at(X) - bend(0, at(X)) - bend(5, at(Z)),
                           wz - g_truth[9] * at(X) - g_truth[10] * at(Y1) - bend(1, at(X)) - bend(3, at(Y1))};
            const double* m = g_more;
            const auto part_of = [](double v) { return v < -1.4 ? -1.4 : v > 1.4 ? 1.4 : v; };
            const double tip = at(Z) - t->length, u = part_of(at(X) / 135.0), v = part_of(at(Y1) / 155.0), tilt = at(A) * (3.141592653589793 / 180.0);
            double sa = 0.0, ca = 1.0, s2 = 0.0, c2 = 1.0;
            kernel::util::math::sincos_d(tilt, sa, ca);
            kernel::util::math::sincos_d(2.0 * tilt, s2, c2);
            using namespace machine::kincal;
            q[0] -= (m[PitchX] * u + m[RollY] * v) * tip;
            q[1] -= m[StretchY] * at(Y1) + m[YawY] * v * at(X) - (m[RollX] * u + m[PitchY] * v) * tip + m[Droop] * s2;
            q[2] -= m[StretchZ] * tip - m[RollY] * v * at(X) + m[Droop] * (c2 - 1.0);
            const double pa[3] = {0.0, g_truth[0], 25.0 + g_truth[1]}, ua[3] = {1.0, g_truth[3], -g_truth[2]};
            const double pc[3] = {g_truth[4], g_truth[5], 0.0}, uc[3] = {g_truth[7], -g_truth[6], 1.0};
            back(q, pa, ua, at(A) + (m[TwistSin] * sa + m[TwistCos] * (ca - 1.0)) * (180.0 / 3.141592653589793));
            back(q, pc, uc, at(C));
            now = g_work.touches(q[0], q[1], q[2], r);
            // The stylus gives way for a few millimetres.
            if (now && !felt_) { from_[0] = wx; from_[1] = wy; from_[2] = wz; }
            if (now) {
                const double dx = wx - from_[0], dy = wy - from_[1], dz = wz - from_[2];
                if (dx * dx + dy * dy + dz * dz > GIVES * GIVES && crash_ == 0) crash_ = 20;
                if (g_drives[SPINDLE]->cia_actual_pos() != spun_ && motion::g_motion.axis(AXIS_OF[SPINDLE]).target_velocity != 0 && crash_ == 0) crash_ = 20;
            }
            spun_ = g_drives[SPINDLE]->cia_actual_pos();
        }
        felt_ = now;
        late_ = late_ << 1 | (now ? 1u : 0u);
        motion::g_motion.touch_level(probe_level(), 1);
    }
    void radio(int how) noexcept { radio_ = how; }
    bool awake() const noexcept { return awake_ >= WAKE_MS; }
    bool feels() const noexcept { return felt_; }
    void wear(int tool, double by) noexcept { if (real(tool)) real_[tool - 1].length -= by; }
    int held() const noexcept { return held_; }
    int crash() const noexcept { return crash_; }
    bool touching() const noexcept { return touching_; }
    float clamp() const noexcept { return clamp_; }
    float door() const noexcept { return door_; }
    float low() const noexcept { return low_; }
    float pot() const noexcept { return pot_; }
    float bolts() const noexcept { return bolts_; }
    enum class ArmFault : uint8_t { None = 0, Jammed, Dead, StuckOn, Count };
    void spoil_arm(ArmFault f) noexcept { arm_fault_ = f; }
    enum class PotFault : uint8_t { None = 0, NoAir, Leak, NoUp, NoDown, Belt, Count };
    void spoil_pot(PotFault f) noexcept { pot_fault_ = f; }
    // From released, mm: 6.2 on a tool, a little more or less with each, 7.4 on nothing.
    float drawbar() const noexcept { return (1.0f - clamp_) * (held_ != 0 ? 6.2f + static_cast<float>((held_ * 7) % 11 - 5) * 0.01f + chip_ : 7.4f); }
    float oil() const noexcept { return oil_; }
    void springs(float part, float chip) noexcept { springs_ = part; chip_ = chip; }
    void lose_tool(size_t from) noexcept { if (from == 0) held_ = 0; else pocket_[from - 1] = 0; }
    int jaw(size_t end) const noexcept { return jaw_[end]; }
    const uint8_t* pockets() const noexcept { return pocket_; }
private:
    double beam_[2]{}, off_[2]{};
    static constexpr double BALL = 2.9994, OFF_X = 0.0140, OFF_Y = -0.0085, GIVES = 6.0;   // mm
    static constexpr int WAKE_MS = 400, LATE = 40;                                         // cycles of 250 us
    bool probe_level() const noexcept { return awake_ < WAKE_MS || (late_ >> LATE & 1u) != 0; }
    // An air cylinder from 0 to 1 in ms: it gathers speed over the first tenth, and a cushion
    // brakes it over the last quarter to 15 % of its speed before it meets the stop.
    static float cushioned(float v, float to, float ms) noexcept {
        const float gone = to > 0.5f ? v : 1.0f - v, left = 1.0f - gone;
        const float up = 0.25f + 7.5f * gone, down = 0.15f + 3.4f * left, least = up < down ? up : down;
        return step(v, to, (least < 1.0f ? least : 1.0f) * 1.393f / ms);
    }
    static float step(float v, float to, float by) noexcept { return v < to ? (v + by < to ? v + by : to) : (v - by > to ? v - by : to); }
    // How far a cutter reaches from its axis, `h` above its tip.
    static double wide(const Real& t, double h) noexcept {
        if (h < 0.0) return 0.0;
        if (t.kind == cnc::offsets::ToolKind::Drill) { const double r = h * 1.664; return r < t.side ? r : t.side; }  // 118 degrees
        const double c = t.corner - h;
        return c <= 0.0 ? t.side : t.side - t.corner + kernel::util::math::sqrt_d(t.corner * t.corner - c * c);
    }
    // Is there any of a turning insert `d` from the spindle axis and `h` above its lowest point?
    static bool inside(const Real& t, double d, double h) noexcept {
        const double back = t.side - d;
        if (h < 0.0) return false;
        if (t.side == 0.0) { const double c = t.corner - h; return d * d <= (c <= 0.0 ? t.corner * t.corner : t.corner * t.corner - c * c); }
        if (d < 0.0 || back < 0.0) return false;
        if (t.insert == 'G') return h <= t.width || back >= 12.0;
        if (t.insert == 'E') return h >= t.width - back / 1.7313 && (back >= 1.5 || h <= t.width + back / 1.7313);
        const double c = t.corner - h;                       // the nose, tangent to the reach
        return t.insert == 'S' || c <= 0.0 || back >= t.corner || back >= t.corner - kernel::util::math::sqrt_d(t.corner * t.corner - c * c);
    }
    // Turned by `deg` about the line through p along u.
    static void back(double q[3], const double p[3], const double u[3], double deg) noexcept {
        double sn = 0.0, cs = 1.0;
        kernel::util::math::sincos_d(deg * 0.017453292519943295, sn, cs);
        const double k = 1.0 / kernel::util::math::sqrt_d(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]), x = u[0] * k, y = u[1] * k, z = u[2] * k, o = 1.0 - cs;
        const double a = q[0] - p[0], b = q[1] - p[1], c = q[2] - p[2];
        q[0] = p[0] + a * (cs + x * x * o) + b * (x * y * o - z * sn) + c * (x * z * o + y * sn);
        q[1] = p[1] + a * (y * x * o + z * sn) + b * (cs + y * y * o) + c * (y * z * o - x * sn);
        q[2] = p[2] + a * (z * x * o - y * sn) + b * (z * y * o + x * sn) + c * (cs + z * z * o);
    }
    static bool close(double a, double b, double by) noexcept { return a - b <= by && b - a <= by; }
    static double at(size_t i) noexcept {
        return static_cast<double>(g_drives[i]->cia_actual_pos()) * AXES[i].per_rev / AXES[i].turns / CPR[i] / UNITS_PER_MM;
    }
    Real real_[POCKETS]{};
    uint8_t pocket_[POCKETS]{};
    uint16_t listed_[POCKETS]{};                            // miniOS's list when it was last looked at
    uint8_t held_ = 0;
    int crash_ = 0;
    uint8_t jaw_[2]{};                                      // tools in the arm
    float clamp_ = 0.0f, door_ = 0.0f, low_ = 0.0f, pot_ = 0.0f, valve_ = 0.0f;
    PotFault pot_fault_ = PotFault::None;
    ArmFault arm_fault_ = ArmFault::None;
    float bolts_ = 0.0f;                                    // across the jaws of the arm, 0 to 1
    float oil_ = 0.0f, springs_ = 1.0f, chip_ = 0.0f;
    double arm_ = 0.0, chain_ = 0.0;
    bool touching_ = false, wet_ = false, felt_ = false;
    int awake_ = 0, radio_ = 0, spun_ = 0;
    uint64_t late_ = 0;
    double from_[3]{};
    uint32_t ms_ = 0;
};
ToolGear g_gear;

// The spindle lock (scripts/mill_spindle.py): oil presses a toothed ring 3 mm down
// into the teeth of the shaft and the housing, springs lift it. No pressure without
// power. Like the tool gear it only sees what really happens.
class SpindleLock {
public:
    static constexpr int TEETH = 48;
    static constexpr float DOWN_MS = 120.0f, UP_MS = 160.0f;    // typical for this size, not measured
    enum Broken { None = 0, Stuck, NoOil };                     // test: does not move; loses its pressure
    void tick() noexcept {                                      // every cycle
        bool want = false;
        (void)machine::g_registry.get_bool("spindle_lock", want);
        want = want && g_mains_on && broken_ != NoOil;
        const float before = ring_;
        if (broken_ != Stuck) ring_ = want ? least(ring_ + 0.25f / DOWN_MS, 1.0f) : most(ring_ - 0.25f / UP_MS, 0.0f);
        auto& d = *g_drives[SPINDLE];
        const int32_t pos = d.cia_actual_pos();
        constexpr int32_t kTooth = static_cast<int32_t>(CPR[SPINDLE]) / TEETH, kDegree = static_cast<int32_t>(CPR[SPINDLE] / 360);
        // The ring reaches the teeth half way down.
        if (ring_ > 0.5f) {
            if (before <= 0.5f) {
                if (motion::g_motion.axis(AXIS_OF[SPINDLE]).target_velocity != 0 || pos - last_ > kDegree || last_ - pos > kDegree) crash_ = 8;
                // The teeth of the housing are 0.02 degrees off the encoder's zero.
                const int32_t zero = static_cast<int32_t>(CPR[SPINDLE] / 18000);
                const int32_t n = pos - zero, near = (n + (n < 0 ? -kTooth / 2 : kTooth / 2)) / kTooth;
                tooth_ = near * kTooth + zero;
                if (pos - tooth_ > kDegree || tooth_ - pos > kDegree) crash_ = 9;
            }
            // Whatever the motor wants, the shaft stays. More than half a degree is a fight.
            const int32_t pull = d.cia_target_pos() - tooth_;
            if (d.cia_state() == cia402::State::OperationEnabled && (pull > kDegree / 2 || pull < -kDegree / 2)) crash_ = 10;
            d.cia_set_sag(pull);
        } else if (before > 0.5f) {
            d.cia_set_sag(0);
        }
        last_ = pos;
        (void)machine::g_registry.set_bool("spindle_locked", ring_ >= 1.0f);
        (void)machine::g_registry.set_bool("spindle_unlocked", ring_ <= 0.0f);
    }
    void break_it(int how) noexcept { broken_ = how; }
    float ring() const noexcept { return ring_; }
    int crash() const noexcept { return crash_; }
private:
    static float least(float a, float b) noexcept { return a < b ? a : b; }
    static float most(float a, float b) noexcept { return a > b ? a : b; }
    float ring_ = 0.0f;
    int broken_ = None, crash_ = 0;
    int32_t tooth_ = 0, last_ = 0;
};
SpindleLock g_lock;

// What the sensors of the spindle see: heat from the bearings and the motor against the cooling
// water, and how it shakes. An estimate: four bearings lose 160 W at 15,000 rpm, the motor warms
// by 105 degrees at its 11 Nm, and the housing takes about ten minutes. miniOS gets only the readings.
class SpindleSense {
public:
    enum Fault { None = 0, NoWater, WornBearing, Imbalance, WeakSprings, Chip, DeadSensor, COUNT };
    void tick() noexcept {                                      // every ms
        constexpr double DT = 1e-3, WATER = 22.0;
        auto& d = *g_drives[SPINDLE];
        const int32_t pos = d.cia_actual_pos();
        const double raw = static_cast<double>(static_cast<int32_t>(static_cast<uint32_t>(pos) - static_cast<uint32_t>(last_))) / CPR[SPINDLE] * 60000.0;
        last_ = pos;
        rpm_ += ((raw < 0.0 ? -raw : raw) - rpm_) * 0.05;
        const double part = rpm_ / 15000.0, root = kernel::util::math::sqrt_approx(static_cast<float>(part)), fast = part * root;      // to the power of 1.5
        const double nm = g_spindle_nm;
        const double cool = fault_ == NoWater ? 0.08 : 1.0;
        const double motor = nm * nm / 121.0 * 105.0 + 15.0 * part;
        heat_[2] += (motor - (heat_[2]) * cool) / 240.0 * DT;
        heat_[0] += ((20.0 * fast * (fault_ == WornBearing ? 4.0 : 1.0) + 0.05 * heat_[2]) - heat_[0] * cool) / 600.0 * DT;
        heat_[1] += ((16.0 * fast + 0.09 * heat_[2]) - heat_[1] * cool) / 500.0 * DT;
        if (shake_ms_ != 0 && --shake_ms_ == 0) shake_ = 0.0;
        double v = 0.08 + 0.9 * fast + (rpm_ > 1.0 ? shake_ : 0.0);
        if (fault_ == WornBearing) v += rpm_ > 1.0 ? 0.3 + 3.0 * part : 0.0;
        if (fault_ == Imbalance) v += 13.0 * part * part;
        spread_ = spread_ * 1103515245u + 12345u;
        v *= 0.97 + 0.06 * static_cast<double>((spread_ >> 16) & 1023u) / 1023.0;
        seen_ += (v - seen_) * 0.02;                            // the effective value over 50 ms
        const auto put = [](const char* name, double x) { (void)machine::g_registry.set_int(name, static_cast<int32_t>(x + (x < 0.0 ? -0.5 : 0.5))); };
        if (++wait_ >= 100) wait_ = 0;                          // a Pt1000 terminal is no faster
        if (wait_ == 0) put("spindle_temp_front", fault_ == DeadSensor ? 8500.0 : (WATER + heat_[0]) * 10.0);
        if (wait_ == 0) put("spindle_temp_rear", (WATER + heat_[1]) * 10.0);
        if (wait_ == 0) put("spindle_temp_winding", (WATER + heat_[2]) * 10.0);
        put("spindle_vibration", seen_ * 100.0);
        put("drawbar_place", g_gear.drawbar() * 100.0);
        put("release_oil", g_gear.oil() * 10.0);
    }
    void fail(int how) noexcept { fault_ = how; g_gear.springs(how == WeakSprings ? 0.74f : 1.0f, how == Chip ? -0.6f : 0.0f); }
    void warm(double front, double rear, double winding) noexcept { heat_[0] = front - 22.0; heat_[1] = rear - 22.0; heat_[2] = winding - 22.0; }
    // From the page's model of the cut, mm/s; holds for 200 ms.
    void shake(double v) noexcept { shake_ = v; shake_ms_ = 200; }
    int fault() const noexcept { return fault_; }
private:
    double heat_[3]{}, rpm_ = 0.0, shake_ = 0.0, seen_ = 0.0;
    int fault_ = None;
    int32_t last_ = 0;
    uint32_t shake_ms_ = 0, spread_ = 1, wait_ = 99;
};
SpindleSense g_sense;

// The door of the enclosure: lifted by hand, with a switch and a lock. Springs keep the lock
// shut, so without power it stays shut. The safety relay opens it once every encoder has stood
// still for a while and miniOS runs nothing that would move by itself. miniOS sees only the switch.
class Door {
public:
    static constexpr int STILL_MS = 300;
    static constexpr float LIFT_MS = 1100.0f;
    void tick() noexcept {                                      // every ms
        if (++ms_ % 50 == 0) {
            bool moved = false;
            for (size_t i = 0; i < NUM_DRIVES; ++i) {
                const int32_t pos = g_drives[i]->cia_actual_pos(), by = pos - last_[i];
                moved = moved || by > static_cast<int32_t>(CPR[i] / 3600) || by < -static_cast<int32_t>(CPR[i] / 3600);    // 0.1 degrees of the motor
                last_[i] = pos;
            }
            still_ = moved ? 0 : still_ + 50;
        }
        const float before = at_;
        if (!ask_) at_ = at_ > 1.0f / LIFT_MS ? at_ - 1.0f / LIFT_MS : 0.0f;
        else if (at_ > 0.0f || !locked()) at_ = at_ + 1.0f / LIFT_MS < 1.0f ? at_ + 1.0f / LIFT_MS : 1.0f;
        // Only when it changes: `symbol_set door_closed` still works.
        if ((before > 0.0f) != (at_ > 0.0f)) (void)machine::g_registry.set_bool("door_closed", at_ <= 0.0f);
    }
    // What keeps it shut, or null.
    const char* locked() const noexcept {
        if (!g_mains_on) return "There is no power, and springs hold the lock shut.";
        using S = cnc::interp::State;
        const S st = cnc::interp::g_runtime.snapshot(0).state;
        const bool held = motion::g_motion.hold_active();
        if (!held && (st == S::Running || st == S::WaitingBarrier || st == S::WaitingMacro || st == S::Dwell)) return "A program is running. It opens at M0, at the end, or after RESET.";
        if (!held && (machine::toolchanger::g_service.state() == machine::toolchanger::State::Working ||
                      machine::toolsetter::g_service.state() == machine::toolsetter::State::Working ||
                      machine::workprobe::g_service.state() == machine::workprobe::State::Working)) return "The machine is changing or measuring something.";
        return still_ < STILL_MS ? "Something still turns or moves." : nullptr;
    }
    const char* ask(bool open) noexcept {
        const char* why = open && at_ <= 0.0f ? locked() : nullptr;
        if (!why) ask_ = open;
        return why;
    }
    float at() const noexcept { return at_; }
private:
    bool ask_ = false;
    float at_ = 0.0f;
    int still_ = 0;
    uint32_t ms_ = 0;
    int32_t last_[NUM_DRIVES]{};
};
Door g_door;

// ----- state for the page ----------------------------------------------------

#define SIM_FIELDS(X) \
    X(period_us) X(ring_c_ok) X(ring_s_ok) X(rings_paired) X(slot_x) X(slot_y) X(slot_y2) X(slot_z) X(slot_a) X(slot_c) X(slot_s) X(slot_chain) X(slot_arm) \
    X(time_ms) X(bus_state) X(slaves) X(lrw_wkc) X(lrw_expected) X(bus_fault) \
    X(estop) X(hold) X(stopping) X(queued) X(feed_override) X(program_state) X(program_line) X(program_fault_line) \
    X(feed) X(spindle_rpm) X(tool) X(mode) X(units_per_mm) \
    X(cmd_x) X(cmd_y) X(cmd_y2) X(cmd_z) X(cmd_a) X(cmd_c) X(cmd_s) X(cmd_chain) X(cmd_arm) X(pos_x) X(pos_y) X(pos_y2) X(pos_z) X(pos_a) X(pos_c) X(pos_s) X(pos_chain) X(pos_arm) X(fault_x) X(fault_y) X(fault_y2) X(fault_z) X(fault_a) X(fault_c) X(fault_s) X(fault_chain) X(fault_arm) X(enc_x) X(enc_y) X(enc_y2) X(enc_z) X(enc_a) X(enc_c) X(enc_s) X(enc_chain) X(enc_arm) X(cpr_x) X(cpr_y) X(cpr_y2) X(cpr_z) X(cpr_a) X(cpr_c) X(cpr_s) X(cpr_chain) X(cpr_arm) X(per_rev_x) X(per_rev_y) X(per_rev_y2) X(per_rev_z) X(per_rev_a) X(per_rev_c) X(per_rev_s) X(per_rev_chain) X(per_rev_arm) \
    X(cia_x) X(cia_y) X(cia_y2) X(cia_z) X(cia_a) X(cia_c) X(cia_s) X(cia_chain) X(cia_arm) X(sw_x) X(sw_y) X(sw_y2) X(sw_z) X(sw_a) X(sw_c) X(sw_s) X(sw_chain) X(sw_arm) X(cw_x) X(cw_y) X(cw_y2) X(cw_z) X(cw_a) X(cw_c) X(cw_s) X(cw_chain) X(cw_arm) X(err_x) X(err_y) X(err_y2) X(err_z) X(err_a) X(err_c) X(err_s) X(err_chain) X(err_arm) X(al_x) X(al_y) X(al_y2) X(al_z) X(al_a) X(al_c) X(al_s) X(al_chain) X(al_arm) \
    X(min_x) X(min_y) X(min_y2) X(min_z) X(min_a) X(min_c) X(min_s) X(min_chain) X(min_arm) X(max_x) X(max_y) X(max_y2) X(max_z) X(max_a) X(max_c) X(max_s) X(max_chain) X(max_arm) X(trq_x) X(trq_y) X(trq_y2) X(trq_z) X(trq_a) X(trq_c) X(trq_s) X(trq_chain) X(trq_arm) X(skew) X(max_skew) X(squaring) X(tcp) \
    X(brake_fitted) X(brake_closed) X(brake_a_closed) X(torque_z) X(torque_a) X(mains) \
    X(tool_held) X(tool_known) X(clamp_open) X(shutter) X(arm_low) X(arm_bolts) X(pot_low) X(jaw_0) X(jaw_1) X(changer_state) X(changer_step) X(changer_crash) \
    X(setter_on) X(setter_state) X(probe_on) X(probe_touch) X(probe_state) X(lock_mdeg) X(lock_ring) X(lock_state) X(table_turning) X(table_rpm) X(css) X(per_rev) \
    X(gear_model) X(gear_overload) X(gear_lost) X(gear_s_peak) X(gear_c_peak) X(gear_s_cut) X(gear_c_cut) X(gear_drop) X(gear_phase_nm) X(gear_limit_nm) X(gear_now_s) X(gear_now_c) X(gear_now_drop) \
    X(sync_on) X(sync_error) X(sync_peak) X(sync_limit) \
    X(gear_teeth) X(gear_module) X(gear_helix) X(gear_pressure) X(gear_side) X(gear_top) X(gear_bottom) X(gear_phase) X(gear_step) \
    X(coolant) X(door) X(door_locked) \
    X(spin_held) X(spin_fault) X(spin_front) X(spin_rear) X(spin_winding) X(spin_shake) X(spin_springs)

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
    s.period_us = static_cast<int32_t>(m.period_us());
    const auto& cr = motion::g_motion.axis(AXIS_OF[C]).ring;
    const auto& sr = motion::g_motion.axis(AXIS_OF[SPINDLE]).ring;
    s.ring_c_ok = cr.good() && !cr.stale;
    s.ring_s_ok = sr.good() && !sr.stale;
    s.rings_paired = s.ring_c_ok && s.ring_s_ok && cr.frame && cr.frame == sr.frame;
    s.slot_x = SLOT[X]; s.slot_y = SLOT[Y1]; s.slot_y2 = SLOT[Y2]; s.slot_z = SLOT[Z];
    s.slot_a = SLOT[A]; s.slot_c = SLOT[C]; s.slot_s = SLOT[SPINDLE];
    s.slot_chain = SLOT[CHAIN]; s.slot_arm = SLOT[ARM];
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
        pos[i]   = motion::g_motion.shown_position(AXIS_OF[i]);
        fault[i] = a.fault_latched;
        enc[i]   = d.cia_actual_pos();
        cpr[i]   = static_cast<int32_t>(CPR[i]);
        cia[i]   = static_cast<int32_t>(d.cia_state());
        sw[i]    = d.cia_statusword();
        cw[i]    = d.cia_controlword();
        err[i]   = d.cia_error_code();
        al[i]    = d.al_state();
        per_rev[i] = AXES[i].per_rev;                       // of AxisData::turns turns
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
    s.brake_a_closed = g_tilt.holds();
    s.torque_a     = g_tilt.torque();
    s.mains        = g_mains_on;
    s.tool_held     = g_gear.held();
    s.tool_known    = machine::toolchanger::g_service.known();
    s.clamp_open    = static_cast<int32_t>(g_gear.clamp() * 1000.0f);
    s.shutter       = static_cast<int32_t>(g_gear.door() * 1000.0f);
    s.arm_low       = static_cast<int32_t>(g_gear.low() * 1000.0f);
    s.arm_bolts     = static_cast<int32_t>(g_gear.bolts() * 1000.0f);
    s.pot_low       = static_cast<int32_t>(g_gear.pot() * 1000.0f);
    s.jaw_0         = g_gear.jaw(0);
    s.jaw_1         = g_gear.jaw(1);
    s.changer_state = static_cast<int32_t>(machine::toolchanger::g_service.state());
    s.changer_step  = static_cast<int32_t>(machine::toolchanger::g_service.step());
    s.changer_crash = g_gear.crash() ? g_gear.crash() : g_lock.crash();
    s.lock_ring     = static_cast<int32_t>(g_lock.ring() * 1000.0f);
    s.lock_state    = static_cast<int32_t>(machine::spindlelock::g_service.state());
    s.setter_on     = g_gear.touching();
    s.setter_state  = static_cast<int32_t>(machine::toolsetter::g_service.state());
    s.probe_on      = g_gear.awake();
    s.probe_touch   = g_gear.feels();
    s.probe_state   = static_cast<int32_t>(machine::workprobe::g_service.state());
    s.lock_mdeg     = -1;
    (void)motion::g_motion.oriented(AXIS_OF[SPINDLE], &s.lock_mdeg);
    s.table_turning = motion::g_motion.turning(AXIS_OF[C]);
    s.table_rpm     = s.table_turning ? motion::g_motion.axis(AXIS_OF[C]).target_velocity : 0;
    s.css           = snap.css;
    s.per_rev       = snap.per_rev;
    const auto& link = motion::g_motion.sync_link();
    s.sync_on       = link.on.load(std::memory_order_acquire);
    s.sync_error    = link.error.load(std::memory_order_relaxed);
    s.sync_peak     = link.peak.load(std::memory_order_relaxed);
    {
        const auto h = machine::spindlehealth::g_service.snapshot();
        using namespace machine::spindlehealth;
        s.spin_held = h.inhibit; s.spin_fault = g_sense.fault();
        s.spin_front = h.value[Front]; s.spin_rear = h.value[Rear]; s.spin_winding = h.value[Winding];
        s.spin_shake = h.value[Vibration]; s.spin_springs = h.value[Springs];
    }
    s.coolant = 0;
    static constexpr const char* kFluids[] = {"coolant_flood", "coolant_mist", "air_blast_cmd", "chip_conveyor"};
    for (int i = 0; i < 4; ++i) {
        bool on = false;
        (void)machine::g_registry.get_bool(kFluids[i], on);
        if (on) s.coolant |= 1 << i;
    }
    s.door          = static_cast<int32_t>(g_door.at() * 1000.0f);
    s.door_locked   = g_door.at() <= 0.0f && g_door.locked() != nullptr;
    // The conveyor's motor hangs on the safety relay.
    if (s.estop || !g_mains_on) s.coolant &= ~8;
    // Lengths in um, angles in 0.001 degrees.
    const auto& g   = cnc::interp::g_runtime.gear(0);
    const auto whole = [](double v) { return static_cast<int32_t>(v < 0.0 ? v - 0.5 : v + 0.5); };
    const auto& load = hal::wasm::gear_load::model;
    const double nm = load.radius*6.283185307179586/60; // 60 million units/rev
    s.gear_model = load.limit ? (load.hob ? 1 : 2) : 0;
    s.gear_overload = load.saturated;
    s.gear_lost = load.failed;
    s.gear_s_peak = whole(load.s.peak*1000);
    s.gear_c_peak = whole(load.c.peak*1000);
    s.gear_s_cut = whole(load.s.peak_cut*1000);
    s.gear_c_cut = whole(load.c.peak_cut*1000);
    s.gear_drop = whole(load.s.droop*1000);
    s.gear_phase_nm = whole(load.phase_peak*nm);
    s.gear_limit_nm = whole(load.limit*nm);
    s.gear_now_s = load.feeding ? whole(load.spindle_cut*1000) : 0;
    s.gear_now_c = load.feeding ? whole(load.work_cut*1000) : 0;
    s.gear_now_drop = load.feeding ? whole(load.s.rate*load.s_sign*60000/6.283185307179586) : 0;
    s.gear_teeth    = g.on ? g.gear.teeth : 0;
    s.gear_module   = whole(g.gear.module * 1000.0);
    s.gear_helix    = whole(g.gear.helix * 57295.779513);
    s.gear_pressure = whole(g.gear.pressure * 57295.779513);
    s.gear_side     = g.setup.side;
    s.gear_top      = whole(g.top * 1000.0);
    s.gear_bottom   = whole(g.bottom * 1000.0);
    s.gear_phase    = whole((g.phase - g.setup.start / 6.283185307179586) * 360000.0);
    s.gear_step     = g.cutting ? g.step : 0;
    s.sync_limit    = link.limit.load(std::memory_order_relaxed);
}

void place_drives() {
    g_coupler.place_io(0, 0x044C2C52, 0, 0, 0);
    g_di.place_io(1, 0x07113052, 0, 2, 1);
    g_do.place_io(2, 0x0AF93052, 2, 2, 2);
    g_ai.place_io(3, 0x0C5A3052, 4, 8, 1);
    // Reserve the X scale's process image without inventing independent metrology.
    g_scale.place_io(4, 0x13B23052, 12, 20, 1);
    g_terminal.place_terminal(5, 32, &read_ring);
    for (size_t i = 0; i < NUM_DRIVES; ++i) {
        g_drives[i]->place_on_bus(SLOT[i], PDO_BYTES, CPR[i]);
        g_drives[i]->set_process_offset(52 + (SLOT[i] - 6) * PDO_BYTES);
    }
    for (size_t i = 0; i < NUM_DRIVES; ++i) {
        if (i == SPINDLE) continue;
        g_drives[i]->set_shaft_position(static_cast<int32_t>(
            static_cast<int64_t>(AXES[i].start) * UNITS_PER_MM * CPR[i] * AXES[i].turns / AXES[i].per_rev));
    }
    for (const size_t i : {Z, A}) g_drives[i]->set_brake_delay_ms(BrakedLoad::DELAY_DISABLE_MS);
}

void set_axis_limits() {
    for (size_t i = 0; i < NUM_DRIVES; ++i) {
        if (i == SPINDLE) continue;
        motion::g_motion.axis(AXIS_OF[i]).apply_drive_limits(AXES[i].vmax * UNITS_PER_MM,
                                                             AXES[i].accel * UNITS_PER_MM);
        (void)motion::g_motion.arm_post_homing_limits(
            AXIS_OF[i], AXES[i].lo * UNITS_PER_MM, AXES[i].hi * UNITS_PER_MM);
    }
    // No move before the brake is open.
    for (const BrakedLoad* b : {&g_head, &g_tilt}) motion::g_motion.axis(AXIS_OF[b->drive()]).brake.release_delay_us = b->open_us() + 10'000;
    motion::g_motion.axis(AXIS_OF[SPINDLE]).apply_drive_limits(SPINDLE_MAX_RPM, SPINDLE_ACCEL_RPM);
}

} // namespace

namespace hal::wasm {

bool pass_through_drives(uint8_t* frame, size_t len) noexcept {
    if (!g_mains_on) return false;
    for (auto* d : g_io) if (!d->process_frame_in_place(frame, len)) return false;
    for (auto* d : g_drives) {
        if (!d->process_frame_in_place(frame, len)) return false;   // lost on the way
    }
    return g_terminal.process_frame_in_place(frame, len);
}

// The periods are those of the threads in kernel::boot::create_runtime_services.
void run_services(uint64_t tick) noexcept {
    motion::g_motion.sim_cycle();
    if (g_bus_on) ethercat::g_master_a.sim_cycle();
    for (auto* d : g_io) d->service_pending();
    for (auto* d : g_drives) d->service_pending();
    g_head.tick(*g_drives[Z]);
    g_tilt.tick(*g_drives[A]);
    g_gear.touch();
    g_gear.feel();
    g_lock.tick();
    tick_slip();
    tick_torque();
    if (tick % 4 == 0) {                                    // 1 ms
        g_gear.tick();
        g_sense.tick();
        g_door.tick();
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
    if (!machine::kincal::g_service.load(true)) uart.puts("[miniOS wasm] the machine's kinematics did not load\n");
    // The axes are zero with the tip of this tool on the table, so its length is
    // in the machine zero already.
    g_gear.fill();
    (void)machine::toolchanger::g_service.declare(1);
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
// The door, moved by hand. Null, or why it does not open.
SIM_EXPORT(sim_door) const char* sim_door(int32_t open) {
    const char* why = g_door.ask(open != 0);
    if (!why) return nullptr;
    kernel::util::k_snprintf(g_text, sizeof(g_text), "%s", why);
    return g_text;
}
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

// Simulation experiments only. Changing assumptions mid-cut would mix peaks.
SIM_EXPORT(sim_gear_model) int sim_gear_model(int kc, int scale_pc, int s_hz, int c_hz, int transverse_pc) {
    auto& p = hal::wasm::gear_load::model;
    if (p.active || kc<100 || kc>4000 || scale_pc<0 || scale_pc>500 || s_hz<20 || s_hz>350 ||
        c_hz<20 || c_hz>250 || transverse_pc < -100 || transverse_pc>100) return 0;
    p.kc = kc; p.load_scale = scale_pc*.01; p.s_hz = s_hz; p.c_hz = c_hz; p.transverse = transverse_pc*.01;
    return 1;
}
// Torque in 0.001 Nm, force in 0.1 N. Holds for 50 ms.
SIM_EXPORT(sim_cut_load) void sim_cut_load(int32_t spindle, int32_t table, int32_t x, int32_t y, int32_t z) {
    g_cut = {spindle * 1e-3, table * 1e-3, x * 0.1, y * 0.1, z * 0.1, 200};
}
// How the cut shakes the spindle, 0.01 mm/s. Holds for 200 ms.
SIM_EXPORT(sim_shake) void sim_shake(int32_t v) { g_sense.shake(v * 0.01); }
// What is wrong with the spindle: 0 nothing, 1 no cooling water, 2 a worn bearing, 3 out of balance,
// 4 weak springs of the clamp, 5 a chip in the gripper, 6 a broken sensor.
SIM_EXPORT(sim_spindle_fault) void sim_spindle_fault(int32_t how) { if (how >= 0 && how < SpindleSense::COUNT) g_sense.fail(how); }
SIM_EXPORT(sim_test_warm) void sim_test_warm(int32_t front, int32_t rear, int32_t winding) { g_sense.warm(front, rear, winding); }
SIM_EXPORT(sim_spindle_text) const char* sim_spindle_text() {
    static char text[96];
    machine::spindlehealth::g_service.message(text, sizeof(text));
    return text;
}
SIM_EXPORT(sim_test_health) const int32_t* sim_test_health() {
    static int32_t v[8];
    const auto h = machine::spindlehealth::g_service.snapshot();
    v[0] = static_cast<int32_t>(h.clamps); v[1] = h.spring_bar10; v[2] = h.new_bar10; v[3] = static_cast<int32_t>(h.turned_s);
    v[4] = static_cast<int32_t>(h.fast_s); v[5] = h.peak[machine::spindlehealth::Vibration]; v[6] = h.value[machine::spindlehealth::Drawbar];
    v[7] = static_cast<int32_t>(machine::spindlehealth::g_service.samples());
    return v;
}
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

// Test hook: everything the interpreter knows, one `name=value` a line, into the text
// buffer. Two runs that got to the same line must agree in all of it.
SIM_EXPORT(sim_test_modes) void sim_test_modes() {
    const auto& c = cnc::interp::g_runtime.channel_state(0);
    size_t at = 0;
    const auto put = [&at](const char* name, double v) {
        if (at + 48 < sizeof(g_text)) at += static_cast<size_t>(kernel::util::k_snprintf(g_text + at, sizeof(g_text) - at, "%s=%.4f\n", name, v));
    };
    put("state", static_cast<double>(c.state)); put("feed", c.feed_rate); put("absolute", c.absolute); put("motion", static_cast<double>(c.motion_mode));
    put("plane", static_cast<double>(c.plane)); put("inch", c.inch_mode); put("exact", c.exact_stop); put("cycle", c.canned_cycle);
    put("g99", c.retract_r_plane); put("cycle_r", c.cycle_r_counts); put("cycle_z", c.cycle_z_counts); put("cycle_q", c.cycle_q_counts);
    put("cycle_p", static_cast<double>(c.cycle_p_ms)); put("work", static_cast<double>(c.active_work)); put("tool", static_cast<double>(c.active_tool));
    put("next_tool", static_cast<double>(c.pending_tool)); put("t0", c.pending_none); put("knob", c.override_active); put("g43", c.tool_length_active);
    put("length_tool", static_cast<double>(c.length_tool)); put("length_x", c.tool_length_x_counts); put("length_y", c.tool_length_y_counts);
    put("length_z", c.tool_length_counts); put("tcp", c.tcp_active); put("contour", c.contour_on ? c.contour : 0); put("css_speed", c.css_speed);
    put("rpm_limit", c.rpm_limit); put("per_rev", c.per_rev); put("lock_at", c.lock_mdeg); put("spindle", c.restore.spindle); put("table", c.restore.table);
    put("table_rpm", c.restore.table_rpm); put("css", c.restore.css); put("mist", c.restore.mist); put("flood", c.restore.flood);
    put("gear", c.gear.on); put("spindle_s", c.spindle); put("spindle_on", c.spindle_on); put("known", static_cast<double>(c.restore.known));
    static constexpr const char* kShift[6] = {"g92_x", "g92_y", "g92_z", "g92_a", "g92_b", "g92_c"};
    for (size_t i = 0; i < 6; ++i) put(kShift[i], c.g92_offset[i]);
    static constexpr const char* kTip[3] = {"tip_x", "tip_y", "tip_z"};
    for (size_t i = 0; i < 3; ++i) put(kTip[i], c.tool_tip_pos[i]);
    static constexpr const char* kTo[5] = {"to_x", "to_y", "to_z", "to_a", "to_c"};
    for (size_t i = 0; i < 5; ++i) put(kTo[i], c.targets[i]);
}
SIM_EXPORT(sim_test_optional_stop) void sim_test_optional_stop(int on) { cnc::interp::g_runtime.set_optional_stop(on != 0); }
SIM_EXPORT(sim_test_stopped_line) uint32_t sim_test_stopped_line() { return static_cast<uint32_t>(op::stopped_line()); }

// Test hooks: a drive fault, and frames lost on the wire.
SIM_EXPORT(sim_test_drive_fault) void sim_test_drive_fault(uint32_t drive) {
    if (drive < NUM_DRIVES) g_drives[drive]->cia_inject_fault(200);
}
// Test hooks: M-codes for this machine from the text buffer (how many it has
// then), and a named signal to read (set < 0) or write.
SIM_EXPORT(sim_test_mcodes) uint32_t sim_test_mcodes() {
    (void)machine::mcodes::g_service.load_tsv(g_text, std::strlen(g_text));
    return static_cast<uint32_t>(machine::mcodes::g_service.count());
}
SIM_EXPORT(sim_test_signal) int32_t sim_test_signal(int32_t set) {
    bool value = false;
    if (set >= 0) return machine::g_registry.set_bool(g_text, set != 0) ? 1 : -1;
    return machine::g_registry.get_bool(g_text, value) ? (value ? 1 : 0) : -1;
}
// What a tool really measures: length against T1, radius or reach, in 0.1 um; then its
// number in the library and its extension.
SIM_EXPORT(sim_tool) const int32_t* sim_tool(int32_t number) {
    static int32_t out[6];
    const auto* t = g_gear.real(number);
    if (!t) return nullptr;
    out[0] = static_cast<int32_t>(t->length * 1e4 + (t->length < 0 ? -0.5 : 0.5));
    out[1] = static_cast<int32_t>(t->side * 1e4 + 0.5);
    out[2] = t->library; out[3] = t->ext;
    out[4] = static_cast<int32_t>(t->corner * 1e4 + 0.5); out[5] = static_cast<int32_t>(t->width * 1e4 + 0.5);
    return out;
}
// Which tool is really in each pocket of the chain, 0 = none, and how many pockets.
SIM_EXPORT(sim_pockets) const uint8_t* sim_pockets() { return g_gear.pockets(); }
SIM_EXPORT(sim_pocket_count) int32_t sim_pocket_count() { return ToolGear::POCKETS; }
// Test hooks: a line of the tool table, 0.1 um, and going on with a tool change.
SIM_EXPORT(sim_test_offset) const int32_t* sim_test_offset(int32_t number) {
    static int32_t out[7];
    if (number < 1 || number > static_cast<int32_t>(cnc::offsets::TOOL_OFFSET_COUNT)) return nullptr;
    const auto& t = cnc::offsets::g_service.tool_offsets()[number - 1];
    const auto whole = [](float v) { return static_cast<int32_t>(static_cast<double>(v) * 1e4 + (v < 0 ? -0.5 : 0.5)); };
    out[0] = whole(t.length); out[1] = whole(t.radius); out[2] = whole(t.length_x); out[3] = t.measured;
    out[4] = whole(t.corner); out[5] = whole(t.width); out[6] = whole(t.wear);
    return out;
}
// The tool gets shorter, 0.1 um.
SIM_EXPORT(sim_test_wear) void sim_test_wear(int32_t number, int32_t by) { g_gear.wear(number, by * 1e-4); }
SIM_EXPORT(sim_test_load) int32_t sim_test_load(int32_t number, int32_t item, int32_t ext) {
    return machine::toollibrary::g_service.load(static_cast<size_t>(number - 1), static_cast<size_t>(item), static_cast<uint8_t>(ext)) == nullptr;
}
// What stands on the table, um and 0.001 degrees. kind: 0 nothing, 1 a block of
// 2 a x 2 b, 2 a disc of radius a. nu, nv: nodes of its cuts, 0 = uncut; the page then
// fills the heights and the distances behind the pointer.
SIM_EXPORT(sim_work) float* sim_work(int32_t kind, int32_t a, int32_t b, int32_t top, int32_t bore, int32_t x, int32_t y, int32_t mdeg, int32_t nu, int32_t nv) {
    const auto n = nu > 0 && nv > 0 && nu < 2000 && nv < 2000 ? static_cast<size_t>(nu) * static_cast<size_t>(nv) + (kind == hal::wasm::Work::Disc ? 1 : 0) : 0;
    g_work.kind = n > hal::wasm::Work::NODES || kind < 0 || kind > 2 ? hal::wasm::Work::None : static_cast<hal::wasm::Work::Kind>(kind);
    g_work.a = a * 1e-3; g_work.b = b * 1e-3; g_work.top = top * 1e-3; g_work.bore = bore * 1e-3;
    g_work.x = x * 1e-3; g_work.y = y * 1e-3; g_work.turn = mdeg * 1.7453292519943295e-5;
    g_work.nu = n ? nu : 0; g_work.nv = n ? nv : 0;
    return g_work.height;
}
// How this machine really is: entry i of g_truth, in nanometres or nanoradians.
SIM_EXPORT(sim_truth) void sim_truth(int32_t i, int32_t v) { if (i >= 0 && i < 11) g_truth[i] = v * (i >= 8 || (i & 2) != 0 ? 1e-9 : 1e-6); }
// The curves: bow (k = 0) and S (1) of curve n, nm.
SIM_EXPORT(sim_bend) void sim_bend(int32_t n, int32_t k, int32_t v) { if (n >= 0 && n < 6 && k >= 0 && k < 2) g_bend[n][k] = v * 1e-6; }
// Entry i of machine::kincal::Errors::more: nanoradians, parts of 1e9, nanometres.
SIM_EXPORT(sim_more) void sim_more(int32_t i, int32_t v) { if (i >= 0 && static_cast<size_t>(i) < machine::kincal::MORE) g_more[i] = v * (i == machine::kincal::Droop ? 1e-6 : 1e-9); }
// What the last calibration with the ball says about X, Y and Z over the space where the
// ball was, as floats: 1 if there is one, 1 if with curves, 1 if it was measured with a
// correction in use; from and to in X, Y, Z of the tool tip, mm; then for 5 x 5 x 5 places,
// X fastest, how far the tip is off there, um: without any correction (3) and with it (3).
SIM_EXPORT(sim_axis_map) const float* sim_axis_map() {
    static float out[9 + 125 * 6];
    const auto& c = machine::kincal::g_service;
    const auto& r = c.result();
    double from[3], to[3];
    const bool there = c.reach(from, to);
    out[0] = there ? 1.0f : 0.0f; out[1] = r.curves ? 1.0f : 0.0f; out[2] = r.with ? 1.0f : 0.0f;
    if (!there) return out;
    for (size_t i = 0; i < 3; ++i) { out[3 + i] = static_cast<float>(from[i] - c.tip(i)); out[6 + i] = static_cast<float>(to[i] - c.tip(i)); }
    for (size_t n = 0; n < 125; ++n) {
        const size_t at[3] = {n % 5, n / 5 % 5, n / 25};
        double p[3], real[3], used[3];
        for (size_t i = 0; i < 3; ++i) p[i] = from[i] + (to[i] - from[i]) * static_cast<double>(at[i]) / 4.0;
        c.shift(r.found, p, real); c.shift(r.used, p, used);
        for (size_t i = 0; i < 3; ++i) { out[9 + 6 * n + i] = static_cast<float>(-real[i] * 1e3); out[12 + 6 * n + i] = static_cast<float>((used[i] - real[i]) * 1e3); }
    }
    return out;
}
// Test hook: what the last calibration found: 0-1 worst off before and after the fit, 2 at
// the positions that only check, 3-4 the tip over the table without and with the correction,
// 0.01 um; 5 positions, 6 checks, 7 curves; from 10 on bow and S of the curves, nm; 30 turns of
// the axes found, 31 sag; from 40 on Errors::more; from 60 on from and to of X, Y, Z, um.
SIM_EXPORT(sim_axis_result) int32_t sim_axis_result(int32_t i) {
    const auto& r = machine::kincal::g_service.result();
    const double v[] = {r.before_worst, r.after_worst, r.check_worst, r.drawn_worst, r.used_worst};
    if (!r.done || i < 0) return -1;
    if (i < 5) return static_cast<int32_t>(v[i] * 1e5 + 0.5);
    if (i < 8) return static_cast<int32_t>(i == 5 ? r.poses : i == 6 ? r.checks : r.curves ? 1u : 0u);
    using namespace machine::kincal;
    if (i == 30 || i == 31) return (i == 30 ? r.leans : r.sag) ? 1 : 0;
    if (i >= 40 && i < 40 + static_cast<int32_t>(MORE)) return static_cast<int32_t>(r.found.more[i - 40] * (i == 40 + Droop ? 1e6 : 1e9));
    if (i >= 60 && i < 66) return static_cast<int32_t>((i % 2 == 0 ? r.found.from : r.found.to)[(i - 60) / 2] * 1e3);
    return i >= 10 && i < 22 ? static_cast<int32_t>(r.found.bow[(i - 10) / 2][(i - 10) % 2] * 1e6) : -1;
}
// Test hook: what the calibration with the ball found, or has put to use, in the same units.
SIM_EXPORT(sim_axis_error) int32_t sim_axis_error(int32_t i, int32_t applied) {
    const auto& c = machine::kincal::g_service;
    if (i < 0 || i >= 11) return 0;
    const double v = (applied ? c.applied().v[i] : c.result().found.v[i]) * (i >= 8 || (i & 2) != 0 ? 1e9 : 1e6);
    return static_cast<int32_t>(v < 0.0 ? v - 0.5 : v + 0.5);
}
// 1 = put it to use, 0 = back to the drawing. Null if done, or why not.
SIM_EXPORT(sim_axis_apply) const char* sim_axis_apply(int32_t on) {
    const char* why = on ? machine::kincal::g_service.apply() : machine::kincal::g_service.clear();
    if (!why) return nullptr;
    kernel::util::k_snprintf(g_text, sizeof(g_text), "%s", why);
    return g_text;
}
// Test hook: 1 = SAVE the setup, 0 = load it. 1 if it worked.
SIM_EXPORT(sim_test_setup) int32_t sim_test_setup(int32_t save) { return (save ? cnc::setup::save_to("setup.cfg") : cnc::setup::load_from("setup.cfg")) ? 1 : 0; }
// Test hook: squareness as an operator enters it, urad, and switches it on.
SIM_EXPORT(sim_test_square) void sim_test_square(int32_t xy, int32_t xz, int32_t yz, int32_t on) {
    auto& m = motion::g_motion;
    (void)m.set_geometry_error("XY", xy); (void)m.set_geometry_error("XZ", xz); (void)m.set_geometry_error("YZ", yz);
    (void)m.enable_geometry(on != 0);
}
// Test hook: a pitch table for an axis: two places and how far it is off there, counts.
SIM_EXPORT(sim_test_pitch) void sim_test_pitch(int32_t axis, int32_t p0, int32_t e0, int32_t p1, int32_t e1) {
    auto& m = motion::g_motion;
    const auto i = static_cast<uint8_t>(axis);
    m.clear_linear_cal(i);
    (void)m.add_cal_point(i, p0, e0); (void)m.add_cal_point(i, p1, e1);
    (void)m.enable_linear_cal(i, true);
}
// A ball on a stem on the table: radius, centre, radius of the stem; um. Radius 0: none.
SIM_EXPORT(sim_ball) void sim_ball(int32_t r, int32_t x, int32_t y, int32_t z, int32_t stem, int32_t half, int32_t high, double turn) {
    g_work.ball = {r * 1e-3, x * 1e-3, y * 1e-3, z * 1e-3, stem * 1e-3, half * 1e-3, high * 1e-3, turn};
}
// Test hook: does a ball at this place of the table touch the work?
SIM_EXPORT(sim_test_touch) int32_t sim_test_touch(double x, double y, double z, double r) { return g_work.touches(x, y, z, r) ? 1 : 0; }
SIM_EXPORT(sim_work_edges) float* sim_work_edges() { return g_work.edge; }
// Test hook: 1 = no answer from the probe, 2 = its battery is low, 0 = all well.
SIM_EXPORT(sim_test_probe) void sim_test_probe(int32_t how) { g_gear.radio(how); }
// Test hook: what the last cycle found, by Renishaw's numbers from #185 on, 0.1 um.
SIM_EXPORT(sim_test_found) int32_t sim_test_found(int32_t number) {
    const auto& p = machine::workprobe::g_service;
    const int32_t i = number - machine::workprobe::FIRST_VAR;
    if (i < 0 || i >= machine::workprobe::VARS || !p.given(static_cast<machine::workprobe::Var>(i))) return INT32_MIN;
    const double v = p.var(static_cast<machine::workprobe::Var>(i)) * 1e4;
    return static_cast<int32_t>(v < 0.0 ? v - 0.5 : v + 0.5);
}
SIM_EXPORT(sim_probe_text) const char* sim_probe_text() {
    kernel::util::k_snprintf(g_text, sizeof(g_text), "%s", machine::workprobe::g_service.message());
    return g_text;
}
// Test hook: a work offset (0 = G54, 6 = the external one), 0.1 um or 0.0001 degrees.
SIM_EXPORT(sim_test_work_offset) int32_t sim_test_work_offset(int32_t idx, int32_t axis) {
    const auto& o = cnc::offsets::g_service;
    if (idx < 0 || idx > 6 || axis < 0 || axis > 5) return 0;
    const double v = static_cast<double>(idx == 6 ? o.external().axis[axis] : o.work_offsets()[static_cast<size_t>(idx)].value.axis[axis]) * 1e4;
    return static_cast<int32_t>(v < 0.0 ? v - 0.5 : v + 0.5);
}
SIM_EXPORT(sim_carry_on) int32_t sim_carry_on() { return machine::toolchanger::g_service.carry_on() == nullptr; }
// Test hook: 1 = the ring of the spindle lock is stuck, 2 = it loses its oil, 0 = it works.
// The pot of the tool chain: 0 whole, 1 no air, 2 it sinks, 3 and 4 its upper or lower switch is
// dead, 5 the belt of the chain has jumped a tooth.
SIM_EXPORT(sim_test_pot) void sim_test_pot(int32_t how) {
    if (how >= 0 && how < static_cast<int32_t>(ToolGear::PotFault::Count)) g_gear.spoil_pot(static_cast<ToolGear::PotFault>(how));
}
// The jaws of the arm: 0 whole, 1 a bolt jams, 2 the switch for them is dead, 3 it is always on.
SIM_EXPORT(sim_test_arm) void sim_test_arm(int32_t how) {
    if (how >= 0 && how < static_cast<int32_t>(ToolGear::ArmFault::Count)) g_gear.spoil_arm(static_cast<ToolGear::ArmFault>(how));
}
// A tool comes out of the spindle (0) or was never in this pocket (1 on).
SIM_EXPORT(sim_test_lose) void sim_test_lose(int32_t from) { if (from >= 0 && from <= static_cast<int32_t>(ToolGear::POCKETS)) g_gear.lose_tool(static_cast<size_t>(from)); }
// The life of a tool: seconds used, hours it may, wear expected by then on the side and the length, um.
// The tool setter is y and z um from where the drawing has it.
SIM_EXPORT(sim_setter) void sim_setter(int32_t y, int32_t z) { g_gear.move_setter(y * 1e-3, z * 1e-3); }
SIM_EXPORT(sim_test_life) void sim_test_life(int32_t number, int32_t used, int32_t limit, int32_t side, int32_t length) {
    if (number < 1 || number > static_cast<int32_t>(cnc::offsets::TOOL_OFFSET_COUNT)) return;
    (void)cnc::offsets::g_service.set_tool_used(static_cast<size_t>(number - 1), static_cast<uint32_t>(used));
    (void)machine::toollife::g_service.set(static_cast<size_t>(number - 1), static_cast<uint16_t>(limit), static_cast<int16_t>(side), static_cast<int16_t>(length));
}
// Seconds, hours it may, wear on the side and on the length, um.
SIM_EXPORT(sim_test_lifeline) const int32_t* sim_test_lifeline(int32_t number) {
    static int32_t out[4];
    if (number < 1 || number > static_cast<int32_t>(cnc::offsets::TOOL_OFFSET_COUNT)) return nullptr;
    const auto& t = cnc::offsets::g_service.tool_offsets()[number - 1];
    out[0] = static_cast<int32_t>(t.used_s); out[1] = t.limit_h; out[2] = t.side_um; out[3] = t.length_um;
    return out;
}
SIM_EXPORT(sim_test_used) int32_t sim_test_used(int32_t number) {
    return number < 1 || number > static_cast<int32_t>(cnc::offsets::TOOL_OFFSET_COUNT) ? -1 : static_cast<int32_t>(cnc::offsets::g_service.tool_offsets()[number - 1].used_s);
}
SIM_EXPORT(sim_test_lock) void sim_test_lock(int32_t how) { g_lock.break_it(how); }
// Test hooks: the table hangs behind its target by some counts, as under a heavy cut;
// its angle encoder goes silent.
SIM_EXPORT(sim_test_table_lag) void sim_test_table_lag(int32_t counts) { g_drives[C]->cia_set_sag(counts); }
SIM_EXPORT(sim_test_ring) void sim_test_ring(int32_t alive) { g_ring_dead[0] = alive == 0; }
SIM_EXPORT(sim_test_spindle_ring) void sim_test_spindle_ring(int32_t alive) { g_ring_dead[1] = alive == 0; }
SIM_EXPORT(sim_test_slip) void sim_test_slip() { g_slip = true; }
SIM_EXPORT(sim_test_drop_frames) void sim_test_drop_frames(uint32_t n) {
    ethercat::g_fake_slave.set_drop_next_frames(static_cast<uint16_t>(n));
}
