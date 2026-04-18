// SPDX-License-Identifier: MIT OR Apache-2.0
// rv64-specific glue between the shared scheduler and the rv64 trap/context
// switch primitives in cpu_rv64.S.
//
// Two callers reach cpu_context_switch_impl:
//
//   (A) Voluntary: Scheduler::yield() -> Scheduler::schedule() from a thread
//       context (no in-flight trap). cpu_context_switch_rv64 saves all GPRs +
//       FP state into old_tcb and restores them from new_tcb.
//
//   (B) Preemptive: trap_entry (cpu_rv64.S) saves the full interrupted state
//       into g_per_cpu_data[hart].current_thread, then calls into C; the C
//       handler may invoke Scheduler::preemptive_tick which calls
//       cpu_context_switch_impl. The trap-exit asm reloads from
//       g_per_cpu_data[hart].current_thread (which the scheduler has by then
//       repointed at the new TCB), so the call has nothing to do here — it
//       must just return so the C call chain unwinds to the trap exit.
//
// hal::qemu_virt_rv64::g_irq_in_progress[hart] discriminates the two cases;
// the trap dispatcher sets it across the preemptive path.

#include <cstddef>
#include <cstdint>

#include "miniOS.hpp"
#include "core.hpp"
#include "hal_qemu_rv64.hpp"

extern "C" void cpu_context_switch_rv64(kernel::core::TCB* old_tcb, kernel::core::TCB* new_tcb);

// Per-hart "we're inside the trap dispatcher" flag: lets cpu_context_switch_impl
// know the outgoing thread's state was already spilled by the trap entry path so
// it skips the voluntary save/restore. Defined in hal_qemu_rv64.cpp; declared
// here so the shim can read it without dragging the namespace in.
namespace hal::qemu_virt_rv64 {
extern "C" volatile uint64_t g_irq_in_progress[MAX_HARTS];
} // namespace hal::qemu_virt_rv64

// Arch-parity guard: cpu_rv64.S indexes g_irq_in_progress[] by (hartid * 8)
// for every hart the scheduler runs. If MAX_HARTS ever drops below MAX_CORES
// the trap handler would index past the array, so pin the relationship at
// compile time rather than discover it as a memory stomp at boot.
static_assert(hal::qemu_virt_rv64::MAX_HARTS >= kernel::core::MAX_CORES,
              "g_irq_in_progress[] must cover every core the rv64 trap asm indexes");

extern "C" void cpu_context_switch_impl(kernel::core::TCB* old_tcb, kernel::core::TCB* new_tcb) {
    uint64_t hart;
    asm volatile("csrr %0, mhartid" : "=r"(hart));
    if (hart < hal::qemu_virt_rv64::MAX_HARTS &&
        hal::qemu_virt_rv64::g_irq_in_progress[hart]) {
        return;
    }
    cpu_context_switch_rv64(old_tcb, new_tcb);
}

// is_dedicated_rt_core, the sync barriers and cpu_context_switch come from
// the shared hal.cpp; only the rv64-specific pieces live here.
namespace kernel {
namespace hal {

void fp_scrub_registers() noexcept {
    // The compiler preserves the callee-saved fs0-fs11 around this call, so
    // the effective scrub is the ft*/fa* registers and fcsr.
    const uint64_t junk = 0xA5A5A5A5A5A5A5A5ULL;
    asm volatile(
        ".irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31\n"
        "fmv.d.x f\\n, %0\n"
        ".endr\n"
        "fscsr   zero\n"
        :: "r"(junk)
        : "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "f8", "f9", "f10", "f11",
          "f12", "f13", "f14", "f15", "f16", "f17", "f18", "f19", "f20", "f21", "f22",
          "f23", "f24", "f25", "f26", "f27", "f28", "f29", "f30", "f31", "memory");
}

uint32_t fp_context_selftest(uint64_t duration_us) noexcept {
    uint64_t hart;
    asm volatile("csrr %0, mhartid" : "=r"(hart));
    uint64_t start;
    asm volatile("rdtime %0" : "=r"(start));
    const uint64_t end = start + (::hal::qemu_virt_rv64::TIMEBASE_HZ / 1'000'000ULL) * duration_us;
    const uint64_t p0 = 0x0123456789ABCDEFULL, p1 = 0xFEDCBA9876543210ULL,
                   p2 = 0x1111222233334444ULL, p3 = 0x5555666677778888ULL,
                   p4 = 0x99990000AAAABBBBULL, p5 = 0xCCCCDDDDEEEEFFFFULL,
                   p6 = 0x0F1E2D3C4B5A6978ULL, p7 = 0x8796A5B4C3D2E1F0ULL;
    uint64_t bad;
    if (hart < kernel::core::MAX_CORES) g_fp_scrub_in_irq[hart] = 1;
    // One asm block so the compiler can't touch the registers between load
    // and check. f8/f9/f18/f27 are callee-saved (fs0/fs1/fs2/fs11).
    asm volatile(
        "fmv.d.x f0,  %[p0]\n"
        "fmv.d.x f7,  %[p1]\n"
        "fmv.d.x f8,  %[p2]\n"
        "fmv.d.x f9,  %[p3]\n"
        "fmv.d.x f18, %[p4]\n"
        "fmv.d.x f27, %[p5]\n"
        "fmv.d.x f28, %[p6]\n"
        "fmv.d.x f31, %[p7]\n"
        "1:\n"
        "rdtime  t0\n"
        "bltu    t0, %[end], 1b\n"
        "li      %[bad], 0\n"
        "fmv.x.d t0, f0\n  xor t0, t0, %[p0]\n  snez t0, t0\n                  or %[bad], %[bad], t0\n"
        "fmv.x.d t0, f7\n  xor t0, t0, %[p1]\n  snez t0, t0\n  slli t0, t0, 1\n  or %[bad], %[bad], t0\n"
        "fmv.x.d t0, f8\n  xor t0, t0, %[p2]\n  snez t0, t0\n  slli t0, t0, 2\n  or %[bad], %[bad], t0\n"
        "fmv.x.d t0, f9\n  xor t0, t0, %[p3]\n  snez t0, t0\n  slli t0, t0, 3\n  or %[bad], %[bad], t0\n"
        "fmv.x.d t0, f18\n xor t0, t0, %[p4]\n  snez t0, t0\n  slli t0, t0, 4\n  or %[bad], %[bad], t0\n"
        "fmv.x.d t0, f27\n xor t0, t0, %[p5]\n  snez t0, t0\n  slli t0, t0, 5\n  or %[bad], %[bad], t0\n"
        "fmv.x.d t0, f28\n xor t0, t0, %[p6]\n  snez t0, t0\n  slli t0, t0, 6\n  or %[bad], %[bad], t0\n"
        "fmv.x.d t0, f31\n xor t0, t0, %[p7]\n  snez t0, t0\n  slli t0, t0, 7\n  or %[bad], %[bad], t0\n"
        : [bad] "=&r"(bad)
        : [p0] "r"(p0), [p1] "r"(p1), [p2] "r"(p2), [p3] "r"(p3),
          [p4] "r"(p4), [p5] "r"(p5), [p6] "r"(p6), [p7] "r"(p7), [end] "r"(end)
        : "t0", "f0", "f7", "f8", "f9", "f18", "f27", "f28", "f31", "memory");
    if (hart < kernel::core::MAX_CORES) g_fp_scrub_in_irq[hart] = 0;
    return static_cast<uint32_t>(bad);
}

void rvv_scrub_registers() noexcept {
#if defined(MINIOS_RVV) && MINIOS_RVV
    const uint64_t junk = 0x5A5A5A5A5A5A5A5AULL;
    asm volatile(
        "vsetivli zero, 2, e64, m1, ta, ma\n"
        ".irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31\n"
        "vmv.v.x v\\n, %0\n"
        ".endr\n"
        "vsetivli zero, 1, e8, m2, tu, mu\n"
        "li      t0, 3\n"
        "csrw    vxrm, t0\n"
        "li      t0, 1\n"
        "csrw    vxsat, t0\n"
        "csrw    vstart, zero\n"
        :: "r"(junk)
        : "t0",
          "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
          "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
          "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
          "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31",
          "memory");
#endif
}

uint32_t rvv_context_selftest(uint64_t duration_us) noexcept {
#if defined(MINIOS_RVV) && MINIOS_RVV
    uint64_t hart;
    asm volatile("csrr %0, mhartid" : "=r"(hart));
    uint64_t start;
    asm volatile("rdtime %0" : "=r"(start));
    const uint64_t end = start + (::hal::qemu_virt_rv64::TIMEBASE_HZ / 1'000'000ULL) * duration_us;

    // 8 distinct 128-bit lane patterns spanning all four vs8r.v/vl8r.v groups:
    // v0, v1, v7 (0..7), v8, v15 (8..15), v16 (16..23), v24, v31 (24..31).
    alignas(16) const uint64_t expected[8][2] = {
        { 0x0123456789ABCDEFULL, 0x1032547698BADCFEULL },
        { 0xFEDCBA9876543210ULL, 0xEFCDAB8967452301ULL },
        { 0x1111222233334444ULL, 0x5555666677778888ULL },
        { 0x99990000AAAABBBBULL, 0xCCCCDDDDEEEEFFFFULL },
        { 0x0F1E2D3C4B5A6978ULL, 0x8796A5B4C3D2E1F0ULL },
        { 0xDEADBEEFCAFEBABEULL, 0x0102030405060708ULL },
        { 0x13579BDF2468ACE0ULL, 0xFDB97531ECA86420ULL },
        { 0x7766554433221100ULL, 0x8899AABBCCDDEEFFULL },
    };
    alignas(16) uint64_t actual[8][2] = {};
    uint64_t exp_vtype = 0;
    uint64_t got_vl = 0, got_vtype = 0, got_vxrm = 0, got_vxsat = 0;

    if (hart < kernel::core::MAX_CORES) g_rvv_scrub_in_irq[hart] = 1;

    // Single asm block so the compiler cannot touch vector registers or vtype/vl
    // between load, spin (where timer IRQs scrub v0..v31 + vector CSRs), and readback.
    asm volatile(
        "vsetivli zero, 2, e64, m1, ta, ma\n"
        "csrr    %[exp_vtype], vtype\n"
        "li      t0, 2\n"
        "csrw    vxrm, t0\n"
        "csrw    vxsat, zero\n"
        "csrw    vstart, zero\n"
        "mv      t1, %[exp]\n"
        "vle64.v v0,  (t1)\n  addi t1, t1, 16\n"
        "vle64.v v1,  (t1)\n  addi t1, t1, 16\n"
        "vle64.v v7,  (t1)\n  addi t1, t1, 16\n"
        "vle64.v v8,  (t1)\n  addi t1, t1, 16\n"
        "vle64.v v15, (t1)\n  addi t1, t1, 16\n"
        "vle64.v v16, (t1)\n  addi t1, t1, 16\n"
        "vle64.v v24, (t1)\n  addi t1, t1, 16\n"
        "vle64.v v31, (t1)\n"
        "1:\n"
        "rdtime  t0\n"
        "bltu    t0, %[end], 1b\n"
        "csrr    %[got_vl],    vl\n"
        "csrr    %[got_vtype], vtype\n"
        "csrr    %[got_vxrm],  vxrm\n"
        "csrr    %[got_vxsat], vxsat\n"
        "vsetivli zero, 2, e64, m1, ta, ma\n"
        "csrw    vstart, zero\n"
        "mv      t1, %[act]\n"
        "vse64.v v0,  (t1)\n  addi t1, t1, 16\n"
        "vse64.v v1,  (t1)\n  addi t1, t1, 16\n"
        "vse64.v v7,  (t1)\n  addi t1, t1, 16\n"
        "vse64.v v8,  (t1)\n  addi t1, t1, 16\n"
        "vse64.v v15, (t1)\n  addi t1, t1, 16\n"
        "vse64.v v16, (t1)\n  addi t1, t1, 16\n"
        "vse64.v v24, (t1)\n  addi t1, t1, 16\n"
        "vse64.v v31, (t1)\n"
        "csrw    vxrm, zero\n"
        "csrw    vxsat, zero\n"
        : [exp_vtype] "=&r"(exp_vtype),
          [got_vl]    "=&r"(got_vl),
          [got_vtype] "=&r"(got_vtype),
          [got_vxrm]  "=&r"(got_vxrm),
          [got_vxsat] "=&r"(got_vxsat)
        : [exp] "r"(expected), [act] "r"(actual), [end] "r"(end)
        : "t0", "t1",
          "v0", "v1", "v7", "v8", "v15", "v16", "v24", "v31",
          "memory");

    if (hart < kernel::core::MAX_CORES) g_rvv_scrub_in_irq[hart] = 0;

    uint32_t bad = 0;
    for (uint32_t i = 0; i < 8; ++i) {
        if (actual[i][0] != expected[i][0] || actual[i][1] != expected[i][1]) {
            bad |= (1u << i);
        }
    }
    if (got_vl != 2)            bad |= (1u << 8);
    if (got_vtype != exp_vtype) bad |= (1u << 9);
    if (got_vxrm != 2)          bad |= (1u << 10);
    if (got_vxsat != 0)         bad |= (1u << 11);
    return bad;
#else
    (void)duration_us;
    return 0;
#endif
}

} // namespace hal
} // namespace kernel
