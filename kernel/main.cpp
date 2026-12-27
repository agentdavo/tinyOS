// SPDX-License-Identifier: MIT OR Apache-2.0

#include "kernel/main.hpp"

#include "core.hpp"
#include "miniOS.hpp"
#include "ui/ui_builder_tsv.hpp"

#include "trace.hpp"
#include "util.hpp"
#include "cli.hpp"
#include "ethercat/master.hpp"
#include "ethercat/bus_config.hpp"
#if MINIOS_FAKE_SLAVE
#include "ethercat/fake_slave.hpp"
#endif
#include "motion/motion.hpp"
#include "cnc/interpreter.hpp"
#include "cnc/programs.hpp"
#include "cnc/program_stream.hpp"
#include "automation/macro_runtime.hpp"
#include "automation/ladder_runtime.hpp"
#include "automation/probe_runtime.hpp"
#include "machine/toollibrary.hpp"
#include "machine/toolchanger.hpp"
#include "machine/toollife.hpp"
#include "machine/spindlehealth.hpp"
#include "machine/toolpods.hpp"
#include "machine/toolsetter.hpp"
#include "machine/kincal.hpp"
#include "machine/workprobe.hpp"
#include "machine/spindlelock.hpp"
#include "machine/pallet.hpp"
#include "cnc/jobs.hpp"
#include "machine/machine_topology.hpp"
#include "machine/runtime_placement.hpp"
#include "machine/motion_wiring.hpp"
#include "machine/mcodes.hpp"
#include "devices/embedded.hpp"
#include "devices/device_db.hpp"
#include "ui/splash.hpp"
#include "diag/cpu_load.hpp"
#include "hmi/hmi_service.hpp"
#include "kernel/usb/usb.hpp"

#include <atomic>

extern "C" void early_uart_puts(const char* str);
// UI/machine TSV blobs moved to the VFS layer (fs/vfs.cpp). The remaining
// embedded blobs here are subsystem-internal (macros/ladder/signals/
// topology/placement/hmi) and load straight into their owning service.
extern "C" {
extern const char _binary_embedded_macros_tsv_start[];
extern const char _binary_embedded_macros_tsv_end[];
extern const char _binary_embedded_mcodes_tsv_start[];
extern const char _binary_embedded_mcodes_tsv_end[];
extern const char _binary_embedded_ladder_tsv_start[];
extern const char _binary_embedded_ladder_tsv_end[];
extern const char _binary_embedded_signals_tsv_start[];
extern const char _binary_embedded_signals_tsv_end[];
extern const char _binary_embedded_topology_tsv_start[];
extern const char _binary_embedded_topology_tsv_end[];
extern const char _binary_embedded_placement_tsv_start[];
extern const char _binary_embedded_placement_tsv_end[];
extern const char _binary_embedded_hmi_tsv_start[];
extern const char _binary_embedded_hmi_tsv_end[];
}

#include "fs/vfs.hpp"

namespace {

void log_timestamped(const char* msg) {
    // One formatted line, one puts: the old version printed only us % 10000
    // (wrapping every 10 ms) and emitted five separate puts calls that
    // interleaved with other cores' output. early_uart_puts is arch-aware,
    // so it is a safe fallback before the platform UART exists.
    auto* tm = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    const unsigned long long us = tm ? tm->get_system_time_us() : 0ULL;
    char buf[192];
    kernel::util::k_snprintf(buf, sizeof(buf), "[boot] +%lluus %s\n", us, msg);
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
        uart->puts(buf);
    } else {
        early_uart_puts(buf);
    }
}

// RAII boot-phase scope. Logs "phase=<name> begin" on construction and
// "phase=<name> ok +<us>us" on destruction. The destructor is the
// crucial part: if a phase hangs or panics inside its body, the
// "ok" line never fires, so the last visible "[boot] +Xus phase=<name>
// begin" line tells you exactly where the kernel got stuck. This is
// the diagnostic that's been missing on rv64's flaky boot — CLAUDE.md
// notes ~1 in 10 cold runs reaches the CLI; with phase scopes the
// flake's failing phase is named on the wire.
//
// Each phase string lives for the program's lifetime (literal or
// static), so the pointer is safe to hold across the body's runtime.
struct BootPhase {
    const char* name;
    uint64_t    begin_us;

    explicit BootPhase(const char* n) noexcept : name(n) {
        auto* tm = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
        begin_us = tm ? (tm->get_system_time_ns() / 1000ULL) : 0;
        char buf[96];
        kernel::util::k_snprintf(buf, sizeof(buf), "phase=%s begin", name);
        log_timestamped(buf);
    }
    ~BootPhase() noexcept {
        auto* tm = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
        const uint64_t end_us = tm ? (tm->get_system_time_ns() / 1000ULL) : 0;
        const uint64_t took = (end_us > begin_us) ? (end_us - begin_us) : 0;
        char buf[96];
        kernel::util::k_snprintf(buf, sizeof(buf),
                                 "phase=%s ok +%luus",
                                 name, static_cast<unsigned long>(took));
        log_timestamped(buf);
    }

    BootPhase(const BootPhase&)            = delete;
    BootPhase& operator=(const BootPhase&) = delete;
};

void log_net_role(const char* role, uint8_t nic, uint8_t core, uint32_t num_nets) {
    char buf[128];
    if (nic < num_nets) {
        kernel::util::k_snprintf(buf, sizeof(buf),
                                 "[boot] net-role %s: eth%u -> core%u\n",
                                 role ? role : "unknown",
                                 static_cast<unsigned>(nic),
                                 static_cast<unsigned>(core));
    } else {
        kernel::util::k_snprintf(buf, sizeof(buf),
                                 "[boot] net-role %s: eth%u unavailable (nics=%u)\n",
                                 role ? role : "unknown",
                                 static_cast<unsigned>(nic),
                                 static_cast<unsigned>(num_nets));
    }
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
        uart->puts(buf);
    } else {
        early_uart_puts(buf);
    }
}

} // namespace

void kernel::boot::init_scheduler_and_trace() {
    trace::g_trace_manager.init();
#if TRACE_DEFAULT_ENABLED
    trace::g_trace_manager.set_enabled(true);
#else
    trace::g_trace_manager.set_enabled(false);
#endif
    static kernel::core::Scheduler scheduler_instance;
    static kernel::core::EDFPolicy edf_policy;
    scheduler_instance.set_policy(&edf_policy);
    kernel::g_scheduler_ptr = &scheduler_instance;
}

bool kernel::boot::create_scheduler_thread(void (*fn)(void*), void* arg, int prio,
                                           int affinity, const char* name, bool is_idle,
                                           uint64_t deadline_us) {
    return kernel::g_scheduler_ptr &&
           kernel::g_scheduler_ptr->create_thread(fn, arg, prio, affinity,
                                                  name, is_idle, deadline_us) != nullptr;
}

// ----------------------------------------------------------------------------
// Boot helpers called by kernel_main_rv64() (hal/riscv64/hal_qemu_rv64.cpp).
// ----------------------------------------------------------------------------
namespace kernel {
namespace boot {

void init_vfs() {
    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;
    if (uart) uart->puts("[vfs] register embedded defaults\n");
    kernel::vfs::register_embedded_defaults();
    if (uart) uart->puts("[vfs] probing block device\n");
    const bool blk_ok = kernel::g_platform->init_block_device();
    if (uart) uart->puts(blk_ok ? "[vfs] block device ready\n" : "[vfs] no block device\n");
    (void)kernel::vfs::mount_sd();
    // Layer SD-card *.ngc files behind the seeded program slots so the
    // operator's file browser surfaces real card contents, not just demo seeds.
    const size_t adopted = cnc::programs::g_store.scan_filesystem();
    if (uart && adopted > 0) {
        char msg[64];
        kernel::util::k_snprintf(msg, sizeof(msg), "[vfs] %u program file(s) adopted\n",
                                 static_cast<unsigned>(adopted));
        uart->puts(msg);
    }
}

void load_runtime_tsvs() {
    // UI template lives in VFS so either the embedded default or an SD-card
    // override can provide it.
    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;
    {
        const char* ui_data = nullptr; size_t ui_len = 0;
        const bool found = kernel::vfs::lookup("system/ui/embedded_ui.tsv", ui_data, ui_len);
        if (uart) {
            char buf[160];
            kernel::util::k_snprintf(buf, sizeof(buf),
                "[ui] tsv lookup: %s len=%lu\n",
                found ? "found" : "MISSING",
                static_cast<unsigned long>(ui_len));
            uart->puts(buf);
        }
        if (found && ui_len > 0) {
            const bool ok = ui_builder::load_tsv(ui_data, ui_len);
            if (uart) {
                char buf[160];
                if (ok) {
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "[ui] tsv loaded: root=%p\n",
                        static_cast<const void*>(ui_builder::root_widget()));
                } else {
                    const char* err = ui_builder::last_error();
                    kernel::util::k_snprintf(buf, sizeof(buf),
                        "[ui] tsv load FAILED at line %u: %s\n",
                        static_cast<unsigned>(ui_builder::last_error_line()),
                        err ? err : "(no error string)");
                }
                uart->puts(buf);
            }
        }
    }
    const uintptr_t macros_start = reinterpret_cast<uintptr_t>(&_binary_embedded_macros_tsv_start);
    const uintptr_t macros_end = reinterpret_cast<uintptr_t>(&_binary_embedded_macros_tsv_end);
    if (macros_end > macros_start) {
        (void)macros::g_runtime.load_tsv(reinterpret_cast<const char*>(macros_start), macros_end - macros_start);
    }
    const uintptr_t ladder_start = reinterpret_cast<uintptr_t>(&_binary_embedded_ladder_tsv_start);
    const uintptr_t ladder_end = reinterpret_cast<uintptr_t>(&_binary_embedded_ladder_tsv_end);
    if (ladder_end > ladder_start) {
        (void)ladder::g_runtime.load_tsv(reinterpret_cast<const char*>(ladder_start), ladder_end - ladder_start);
    }
    // The pockets name tools of the library, so before them.
    {
        const char* lib = nullptr; size_t len = 0;
        if (kernel::vfs::lookup("system/machine/embedded_tool_library.tsv", lib, len) && len > 0) {
            (void)machine::toollibrary::g_service.load_tsv(lib, len);
        }
    }
    {
        const char* tp_data = nullptr; size_t tp_len = 0;
        if (kernel::vfs::lookup("system/machine/embedded_toolpods.tsv", tp_data, tp_len) && tp_len > 0) {
            (void)machine::toolpods::g_service.load_tsv(tp_data, tp_len);
            machine::toolchanger::g_service.load();
        }
    }
    machine::toollife::g_service.load();
    machine::spindlehealth::g_service.load();
    {
        const char* pl_data = nullptr; size_t pl_len = 0;
        if (kernel::vfs::lookup("system/machine/embedded_pallets.tsv", pl_data, pl_len) && pl_len > 0) {
            (void)machine::pallet::g_service.load_tsv(pl_data, pl_len);
        }
    }
    {
        const char* jb_data = nullptr; size_t jb_len = 0;
        if (kernel::vfs::lookup("system/machine/embedded_jobs.tsv", jb_data, jb_len) && jb_len > 0) {
            (void)cnc::jobs::g_runtime.load_tsv(jb_data, jb_len);
        }
    }
    const uintptr_t signals_start = reinterpret_cast<uintptr_t>(&_binary_embedded_signals_tsv_start);
    const uintptr_t signals_end = reinterpret_cast<uintptr_t>(&_binary_embedded_signals_tsv_end);
    if (signals_end > signals_start) {
        (void)machine::g_registry.load_signal_tsv(reinterpret_cast<const char*>(signals_start), signals_end - signals_start);
    }
    machine::toolsetter::g_service.bind_signal();
    machine::workprobe::g_service.bind_signal();
    // They name macros and signals, so after both.
    machine::mcodes::g_service.load(_binary_embedded_mcodes_tsv_start,
                                    static_cast<size_t>(_binary_embedded_mcodes_tsv_end - _binary_embedded_mcodes_tsv_start));
    const uintptr_t topology_start = reinterpret_cast<uintptr_t>(&_binary_embedded_topology_tsv_start);
    const uintptr_t topology_end = reinterpret_cast<uintptr_t>(&_binary_embedded_topology_tsv_end);
    if (topology_end > topology_start) {
        (void)machine::topology::g_service.load_tsv(reinterpret_cast<const char*>(topology_start), topology_end - topology_start);
    }
    machine::spindlelock::g_service.start_up();
    // For the calibration with a ball. G43.4 is not given the drawing, only what was measured.
    (void)machine::kincal::g_service.load(false);
    const uintptr_t placement_start = reinterpret_cast<uintptr_t>(&_binary_embedded_placement_tsv_start);
    const uintptr_t placement_end = reinterpret_cast<uintptr_t>(&_binary_embedded_placement_tsv_end);
    if (placement_end > placement_start) {
        (void)machine::placement::g_service.load_tsv(reinterpret_cast<const char*>(placement_start), placement_end - placement_start);
    }
    const uintptr_t hmi_start = reinterpret_cast<uintptr_t>(&_binary_embedded_hmi_tsv_start);
    const uintptr_t hmi_end = reinterpret_cast<uintptr_t>(&_binary_embedded_hmi_tsv_end);
    if (hmi_end > hmi_start) {
        (void)hmi::g_service.load_tsv(reinterpret_cast<const char*>(hmi_start), hmi_end - hmi_start);
    }
}

void log_and_route_net_roles() {
    machine::placement::Config placement{};
    machine::placement::g_service.snapshot(placement);
    const uint32_t num_cores = kernel::g_platform->get_num_cores();
    const uint32_t num_nets = static_cast<uint32_t>(kernel::g_platform->get_num_nets());
    if (num_nets == 0) return;

    const uint8_t hmi_nic = placement.hmi_nic;
    const uint8_t hmi_core = machine::placement::g_service.sanitize_core(placement.hmi_irq_core, num_cores);
    log_net_role("hmi", hmi_nic, hmi_core, num_nets);
    if (hmi_nic < num_nets) {
        kernel::g_platform->route_net_irq(hmi_nic, 1u << hmi_core);
    }
    const uint8_t ec_a_nic = placement.ec_a_nic;
    log_net_role("ec_a", ec_a_nic,
                 machine::placement::g_service.sanitize_core(placement.ec_a_core, num_cores),
                 num_nets);
    if (ec_a_nic < num_nets) {
        ethercat::g_master_a.set_nic_index(static_cast<int>(ec_a_nic));
        kernel::g_platform->route_net_irq(ec_a_nic, 1u << machine::placement::g_service.sanitize_core(placement.ec_a_core, num_cores));
    }
#if MINIOS_FAKE_SLAVE
    const uint8_t fake_slave_nic = placement.fake_slave_nic;
    log_net_role("fake_slave", fake_slave_nic,
                 machine::placement::g_service.sanitize_core(placement.fake_slave_core, num_cores),
                 num_nets);
    if (fake_slave_nic < num_nets) {
        ethercat::g_fake_slave.set_nic_idx(static_cast<int>(fake_slave_nic));
        kernel::g_platform->route_net_irq(fake_slave_nic, 1u << machine::placement::g_service.sanitize_core(placement.fake_slave_core, num_cores));
    }
#else
    const uint8_t ec_b_nic = placement.ec_b_nic;
    log_net_role("ec_b", ec_b_nic,
                 machine::placement::g_service.sanitize_core(placement.ec_b_core, num_cores),
                 num_nets);
    if (ec_b_nic < num_nets) {
        ethercat::g_master_b.set_nic_index(static_cast<int>(ec_b_nic));
        kernel::g_platform->route_net_irq(ec_b_nic, 1u << machine::placement::g_service.sanitize_core(placement.ec_b_core, num_cores));
    }
#endif
}

// Wrap a CreateThreadFn call so a failed creation (thread table full) is
// loud on the wire instead of silently dropping a service. Returns the
// create result so callers can branch if they care.
static bool checked_create(CreateThreadFn create_thread, void (*fn)(void*), void* arg,
                           int prio, int affinity, const char* name,
                           bool is_idle, uint64_t deadline_us) {
    const bool ok = create_thread(fn, arg, prio, affinity, name, is_idle, deadline_us);
    if (!ok) {
        char buf[96];
        kernel::util::k_snprintf(buf, sizeof(buf),
                                 "[boot] FAILED to create thread: %s (table full?)\n",
                                 name ? name : "(unnamed)");
        if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
            uart->puts(buf);
        } else {
            early_uart_puts(buf);
        }
    }
    return ok;
}

void create_boot_services(CreateThreadFn create_thread) {
    machine::placement::Config placement{};
    machine::placement::g_service.snapshot(placement);
    const uint32_t num_cores = kernel::g_platform->get_num_cores();
    const int cli_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.cli_core, num_cores));
    const int uart_io_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.uart_io_core, num_cores));
    const int ui_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.ui_core, num_cores));

    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
        // Same deadline as the UI/HMI/housekeeper group so the EDF tie-breaker
        // (oldest last_scheduled_seq wins) rotates these into the same fair
        // pool. Setting 0 here would make them last-resort under EDF and
        // they'd never win against UI/HMI on their own core.
        (void)checked_create(create_thread, &cli::CLI::thread_entry, nullptr, 3, cli_core, "cli", false, 1000);
        (void)checked_create(create_thread, &cli::io::uart_io_entry, uart, 3, uart_io_core, "uart_io", false, 1000);
    }

    log_timestamped("cli...");
    // UI must be EDF-eligible with a deadline comparable to the housekeepers
    // (HMI/g-code/macro/ladder/probe all 1000us) so the yield-aware scheduler
    // rotates through UI as well. A much larger UI deadline (e.g. 16000us)
    // made UI lose every EDF comparison and starved it despite priority 10.
    // Actual UI refresh rate is enforced inside run_ui_main_loop via
    // wait_until_ns, not by the scheduler deadline.
    if (!create_thread(&kernel::ui::boot_ui_thread_entry, nullptr, 10, ui_core, "ui", false, 1000)) {
        log_timestamped("ui: FAILED");
    } else {
        log_timestamped("ui: ok");
    }
}

void create_runtime_services(CreateThreadFn create_thread) {
    machine::placement::Config placement{};
    machine::placement::g_service.snapshot(placement);
    const uint32_t num_cores = kernel::g_platform->get_num_cores();
    const uint32_t num_nets = static_cast<uint32_t>(kernel::g_platform->get_num_nets());
    const int motion_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.motion_core, num_cores));
    const int gcode_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.gcode_core, num_cores));
    const int ui_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.ui_core, num_cores));
    const int macro_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.macro_core, num_cores));
    const int ladder_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.ladder_core, num_cores));
    const int probe_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.probe_core, num_cores));
    const int bus_config_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.bus_config_core, num_cores));
    const int ec_a_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.ec_a_core, num_cores));
    const int hmi_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.hmi_irq_core, num_cores));
    const uint8_t hmi_nic = placement.hmi_nic;
    const uint8_t ec_a_nic = placement.ec_a_nic;
#if MINIOS_FAKE_SLAVE
    const int fake_slave_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.fake_slave_core, num_cores));
    const uint8_t fake_slave_nic = placement.fake_slave_nic;
#else
    const uint8_t ec_b_nic = placement.ec_b_nic;
#endif

    (void)checked_create(create_thread, &motion::Kernel::thread_entry, nullptr, 15, motion_core, "motion", false, 250);
    (void)checked_create(create_thread, &cnc::interp::Runtime::thread_entry, nullptr, 6, gcode_core, "gcode", false, 1000);
    (void)checked_create(create_thread, &cnc::stream::thread_entry, nullptr, 4, ui_core, "prog_file", false, 1000);
    (void)checked_create(create_thread, &macros::Runtime::thread_entry, nullptr, 6, macro_core, "macro", false, 1000);
    (void)checked_create(create_thread, &ladder::Runtime::thread_entry, nullptr, 7, ladder_core, "ladder", false, 1000);
    (void)checked_create(create_thread, &probe::Runtime::thread_entry, nullptr, 6, probe_core, "probe", false, 1000);
    // Job scheduler — low priority, decision-making only. Same core as
    // the macro runtime (cooperative; no real-time requirements). The
    // thread polls per-channel interpreter state every 250 ms.
    (void)checked_create(create_thread, &cnc::jobs::Runtime::thread_entry, nullptr, 5, macro_core, "jobs", false, 1000);
    if (num_nets > hmi_nic) {
        hmi::g_service.configure(hmi_nic);
        log_timestamped("hmi: eth0 service...");
        (void)checked_create(create_thread, &hmi::Service::thread_entry, &hmi::g_service, 8, hmi_core, "hmi", false, 1000);
    }
    if (num_nets > ec_a_nic) {
        ethercat::g_master_a.set_nic_index(static_cast<int>(ec_a_nic));
        (void)checked_create(create_thread, &ethercat::Master::thread_entry, &ethercat::g_master_a, 15, ec_a_core, "ec_a", false, ethercat::g_master_a.period_us());
        (void)checked_create(create_thread, &ethercat::bus_config_entry, &ethercat::g_master_a, 3, bus_config_core, "bus_cfg_a", false, 1000);
    }
    if (num_nets > (
#if MINIOS_FAKE_SLAVE
        fake_slave_nic
#else
        ec_b_nic
#endif
        )) {
#if MINIOS_FAKE_SLAVE
        ethercat::g_fake_slave.set_nic_idx(static_cast<int>(fake_slave_nic));
        (void)checked_create(create_thread, &ethercat::FakeSlave::thread_entry, &ethercat::g_fake_slave, 15, fake_slave_core, "fake_slave", false, 125);
#else
        const int ec_b_core = static_cast<int>(machine::placement::g_service.sanitize_core(placement.ec_b_core, num_cores));
        ethercat::g_master_b.set_nic_index(static_cast<int>(ec_b_nic));
        (void)checked_create(create_thread, &ethercat::Master::thread_entry, &ethercat::g_master_b, 15, ec_b_core, "ec_b", false, ethercat::g_master_b.period_us());
        (void)checked_create(create_thread, &ethercat::bus_config_entry, &ethercat::g_master_b, 3, bus_config_core, "bus_cfg_b", false, 1000);
#endif
    }
}

} // namespace boot
} // namespace kernel
