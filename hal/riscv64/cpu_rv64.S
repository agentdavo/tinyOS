/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* cpu_rv64.S — RISC-V M-mode boot + trap handler + context switch for miniOS.
 *
 * Entry state from QEMU -bios none -kernel: M-mode, a0 = hartid, a1 = DTB.
 * All harts enter _start. Hart 0 zeros BSS and runs .init_array, then calls
 * kernel_main_rv64(hartid). Secondaries spin on g_secondary_entry[hartid];
 * when non-zero they jump into it with a0=hartid.
 *
 * Trap vector:
 *   - Always save full interrupted GPRs (x1..x31 minus x0) + mepc/mstatus
 *     onto a per-hart IRQ stack (mscratch = top-of-irq-stack).  256-byte
 *     frame, 16-byte aligned.
 *   - If kernel_g_per_cpu_data[hartid].current_thread is non-null, copy the
 *     save into the TCB.
 *   - Call hal_trap_dispatch_rv64(hartid, mcause).
 *   - On return, reload current_thread (may have changed — this is how
 *     preemptive context switch happens) and restore from there.  If null,
 *     restore from the local IRQ-stack frame.
 *   - mret.
 *
 * Context switch (voluntary):
 *   cpu_context_switch_rv64(old_tcb, new_tcb) — saves all GPRs + pc/mstatus
 *   into old_tcb, restores all GPRs from new_tcb, then mrets to new_tcb.pc.
 *   Used from cooperative yield paths.
 *
 * TCB layout (byte offsets, must match kernel::core::TCB in core.hpp):
 *   0   ..  30*8    regs[31]  (regs[i] holds x(i+1); x0 has no slot)
 *   31*8 = 248      sp        (u64, also mirrored in regs[1])
 *   32*8 = 256      pc        (u64, = mepc on entry)
 *   33*8 = 264      pstate    (u64 — rv64 stores mstatus here)
 *   264+8 and beyond: C-side fields (entry_point, arg_ptr, stack_base, ...)
 *
 * CSR bit layout reminders:
 *   mstatus.MIE  = bit 3   mstatus.MPIE = bit 7
 *   mie.MTIE     = bit 7   mie.MEIE     = bit 11
 *   mcause.INT   = bit 63  code low bits: 7 = MTI, 11 = MEI, 3 = MSI
 */

    .equ STACK_SIZE,      0x4000      /* 16 KiB per-hart boot stack */
    .equ IRQ_STACK_SIZE,  0x1000      /* 4 KiB per-hart IRQ stack (matches hal_irq_stacks) */
    .equ MAX_CORES,       4
    .equ MSTATUS_FS,      0x00006000  /* FS[1:0] = 11 (Dirty) */
    .equ MSTATUS_VS,      0x00000600  /* VS[1:0] = 11 (Dirty) */

    .global g_irq_in_progress
    .extern hal_irq_stacks

    /* TCB offsets — must match kernel::core::TCB. The pstate field at
     * byte offset 264 stores mstatus. */
    .equ TCB_REGS_OFF,    0
    .equ TCB_SP_OFF,      (31*8)
    .equ TCB_PC_OFF,      (31*8 + 8)
    .equ TCB_MSTATUS_OFF, (31*8 + 16)
    .equ TCB_FP_OFF,      (31*8 + 24)       /* f0..f31, 8 bytes each (TCB.fp_regs) */
    .equ TCB_FCSR_OFF,    (TCB_FP_OFF + 512) /* fcsr (TCB.fp_ctrl[0]) */
    .equ TCB_VEC_OFF,     (TCB_FCSR_OFF + 16) /* v0..v31, 32*16 = 512B (TCB.vec_regs) */
    .equ TCB_VCTRL_OFF,   (TCB_VEC_OFF + 512) /* vstart,vxsat,vxrm,vl,vtype (TCB.vec_ctrl) */
    .equ TCB_VSTART_OFF,  (TCB_VCTRL_OFF + 0)
    .equ TCB_VXSAT_OFF,   (TCB_VCTRL_OFF + 8)
    .equ TCB_VXRM_OFF,    (TCB_VCTRL_OFF + 16)
    .equ TCB_VL_OFF,      (TCB_VCTRL_OFF + 24)
    .equ TCB_VTYPE_OFF,   (TCB_VCTRL_OFF + 32)

/* Save / restore the full FP state (f0..f31 + fcsr) to/from a TCB. Eager on
 * every switch: lp64d code uses f-registers freely, including the
 * callee-saved fs0..fs11. Requires mstatus.FS != Off, which _start and every
 * TCB mstatus seed guarantee. \tmp is clobbered. */
.macro SAVE_FP base, tmp
    .irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    fsd     f\n, (TCB_FP_OFF + \n*8)(\base)
    .endr
    frcsr   \tmp
    sd      \tmp, TCB_FCSR_OFF(\base)
.endm

.macro RESTORE_FP base, tmp
    ld      \tmp, TCB_FCSR_OFF(\base)
    fscsr   \tmp
    .irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    fld     f\n, (TCB_FP_OFF + \n*8)(\base)
    .endr
.endm

#if defined(MINIOS_RVV) && MINIOS_RVV
/* Save / restore the full RVV 1.0 VLEN=128 state (v0..v31 + vstart, vxsat,
 * vxrm, vl, vtype) to/from a TCB. Whole-register vs8r.v / vl8r.v ignore vl and
 * vtype (even when vill=1) and move 128 bytes per instruction. vstart is saved
 * first and zeroed before vs8r.v / vl8r.v (whole-register ops honor vstart),
 * and restored last on exit. Requires mstatus.VS != Off, guaranteed by _start
 * and every TCB mstatus seed. \tmp1 and \tmp2 are clobbered (neither may be x0). */
.macro SAVE_VEC base, tmp1, tmp2
    csrr    \tmp1, vstart
    sd      \tmp1, TCB_VSTART_OFF(\base)
    csrr    \tmp1, vxsat
    sd      \tmp1, TCB_VXSAT_OFF(\base)
    csrr    \tmp1, vxrm
    sd      \tmp1, TCB_VXRM_OFF(\base)
    csrr    \tmp1, vl
    sd      \tmp1, TCB_VL_OFF(\base)
    csrr    \tmp1, vtype
    sd      \tmp1, TCB_VTYPE_OFF(\base)
    csrw    vstart, zero
    addi    \tmp1, \base, TCB_VEC_OFF
    vs8r.v  v0, (\tmp1)
    addi    \tmp1, \tmp1, 128
    vs8r.v  v8, (\tmp1)
    addi    \tmp1, \tmp1, 128
    vs8r.v  v16, (\tmp1)
    addi    \tmp1, \tmp1, 128
    vs8r.v  v24, (\tmp1)
.endm

.macro RESTORE_VEC base, tmp1, tmp2
    csrw    vstart, zero
    addi    \tmp1, \base, TCB_VEC_OFF
    vl8r.v  v0, (\tmp1)
    addi    \tmp1, \tmp1, 128
    vl8r.v  v8, (\tmp1)
    addi    \tmp1, \tmp1, 128
    vl8r.v  v16, (\tmp1)
    addi    \tmp1, \tmp1, 128
    vl8r.v  v24, (\tmp1)
    ld      \tmp1, TCB_VL_OFF(\base)
    ld      \tmp2, TCB_VTYPE_OFF(\base)
    vsetvl  zero, \tmp1, \tmp2
    ld      \tmp1, TCB_VXSAT_OFF(\base)
    csrw    vxsat, \tmp1
    ld      \tmp1, TCB_VXRM_OFF(\base)
    csrw    vxrm, \tmp1
    ld      \tmp1, TCB_VSTART_OFF(\base)
    csrw    vstart, \tmp1
.endm
#else
.macro SAVE_VEC base, tmp1, tmp2
.endm
.macro RESTORE_VEC base, tmp1, tmp2
.endm
#endif

    /* IRQ-stack frame layout (256 bytes, 16-byte aligned). Offsets here
     * index into the frame; r<N> means "slot for x<N>".  Matches the order
     * TCB regs[] uses (regs[i] = x(i+1)) so copy-to-TCB is a bulk memcpy. */
    .equ FR_X1,   0           /* ra   */
    .equ FR_X2,   8           /* sp   (saved from mscratch) */
    .equ FR_X3,  16           /* gp   */
    .equ FR_X4,  24           /* tp   */
    .equ FR_X5,  32           /* t0   */
    .equ FR_X6,  40           /* t1   */
    .equ FR_X7,  48           /* t2   */
    .equ FR_X8,  56           /* s0/fp */
    .equ FR_X9,  64           /* s1   */
    .equ FR_X10, 72           /* a0   */
    .equ FR_X11, 80           /* a1   */
    .equ FR_X12, 88
    .equ FR_X13, 96
    .equ FR_X14,104
    .equ FR_X15,112
    .equ FR_X16,120
    .equ FR_X17,128
    .equ FR_X18,136
    .equ FR_X19,144
    .equ FR_X20,152
    .equ FR_X21,160
    .equ FR_X22,168
    .equ FR_X23,176
    .equ FR_X24,184
    .equ FR_X25,192
    .equ FR_X26,200
    .equ FR_X27,208
    .equ FR_X28,216
    .equ FR_X29,224
    .equ FR_X30,232
    .equ FR_X31,240
    .equ FR_MEPC,   248
    /* 256 = FR_MEPC + 8.  We also keep mstatus/mcause in scratch regs —
     * mcause is only needed for dispatch, mstatus is restored via TCB or
     * the local slot.  To keep 16-byte alignment we round FR size up to
     * 256 even though we only truly need 252.  Using 256 simplifies the
     * addi sp,-256 prologue. */

    /* -----------------------------------------------------------------
     * Boot entry — every hart lands here (QEMU -kernel).
     * ----------------------------------------------------------------- */
    .section .text.boot
    .global _start
_start:
    /* Mask all interrupts until kernel is ready. */
    csrw    mie, zero
    li      t0, 0x8             /* MIE bit */
    csrc    mstatus, t0

    /* Park any hart beyond MAX_CORES before indexing per-hart stacks. */
    li      t0, MAX_CORES
    bgeu    a0, t0, .L_primary_park

    /* Initialize mscratch to this hart's dedicated IRQ stack top BEFORE
     * writing mtvec = trap_entry, so any early synchronous trap (including
     * during .init_array ctors or secondary hart bring-up) never swaps
     * sp = 0 and faults recursively. Preserves a0 (hartid) and a1 (DTB). */
    lla     t0, hal_irq_stacks
    li      t1, IRQ_STACK_SIZE
    addi    t2, a0, 1
    mul     t1, t1, t2
    add     t0, t0, t1
    andi    t0, t0, -16
    csrw    mscratch, t0

    /* Install trap vector ASAP so faults become visible. */
    lla     t0, trap_entry
    csrw    mtvec, t0

    /* Enable FPU (FS=Dirty) so lp64d C++ doesn't trap on F/D insns. */
    li      t0, MSTATUS_FS
    csrs    mstatus, t0

#if defined(MINIOS_RVV) && MINIOS_RVV
    /* Enable RVV 1.0 (VS=Dirty) on every hart and initialize vector CSRs. */
    li      t0, MSTATUS_VS
    csrs    mstatus, t0
    vsetivli zero, 0, e32, m1, ta, ma
    csrw    vstart, zero
    csrw    vxsat, zero
    csrw    vxrm, zero
#endif

    /* Per-hart boot stack = _stacks_start + (hartid+1)*STACK_SIZE, 16B aligned. */
    lla     t0, _stacks_start
    li      t1, STACK_SIZE
    addi    t2, a0, 1
    mul     t1, t1, t2
    add     sp, t0, t1
    andi    sp, sp, -16

    /* Fence-off: secondaries wait on g_secondary_entry[hartid] spin-table. */
    bnez    a0, .L_secondary_spin

    /* Hart 0 only: QEMU passes the DTB pointer in a1. Stash it in a global
     * BEFORE we touch BSS — not because BSS wipes a1 (it doesn't), but
     * because the C++ ctors run next and one of them could clobber a1.
     * We stash to a dedicated .data symbol so it survives the .bss zero
     * pass (which only zeroes .bss between _bss_start/_bss_end). */
    lla     t0, g_dtb_ptr
    sd      a1, 0(t0)

    /* Zero BSS on hart 0. _bss_start/_bss_end are 8-byte aligned. */
    lla     t0, _bss_start
    lla     t1, _bss_end
.L_bss_zero_loop:
    bgeu    t0, t1, .L_bss_zero_done
    sd      zero, (t0)
    addi    t0, t0, 8
    j       .L_bss_zero_loop
.L_bss_zero_done:

    /* Run C++ global ctors (.init_array). */
    lla     s0, __init_array_start
    lla     s1, __init_array_end
.L_init_loop:
    bgeu    s0, s1, .L_init_done
    ld      t0, 0(s0)
    addi    s0, s0, 8
    beqz    t0, .L_init_loop
    jalr    t0
    j       .L_init_loop
.L_init_done:

    /* kernel_main_rv64(hartid). */
    csrr    a0, mhartid
    call    kernel_main_rv64

.L_primary_park:
    wfi
    j       .L_primary_park

    /* -----------------------------------------------------------------
     * Secondary spin-table. Each secondary hart polls its slot in
     * g_secondary_entry[] (extern uint64_t[MAX_CORES], see C side).
     * When hart 0 writes a non-zero function pointer, the secondary
     * jumps to it with a0 = hartid.
     * ----------------------------------------------------------------- */
.L_secondary_spin:
    /* t3 = &g_secondary_entry[hartid] */
    lla     t3, g_secondary_entry
    slli    t4, a0, 3
    add     t3, t3, t4
1:
    /* Acquire fence so we observe hart 0's store to g_secondary_entry[]. */
    fence   r,r
    ld      t5, 0(t3)
    bnez    t5, 3f
    /* Busy-poll instead of wfi: some QEMU versions don't cleanly wake
     * secondary harts via MSIP when the M-mode boot ran without SBI,
     * leaving them parked in wfi forever.  A short nop-pause is enough
     * to not peg the host CPU while we wait for hart 0 to publish the
     * entry pointer. */
    .rept 16
    nop
    .endr
    j       1b
3:
    /* Jump with hartid in a0.  hart_main() emits the "released from spin-table"
     * phase line as its first output so we can trace per-hart bring-up from
     * the C side without smearing through raw UART writes here. */
    jr      t5

    /* -----------------------------------------------------------------
     * Trap vector.  Saves full GPR set + mepc/mstatus onto the IRQ stack;
     * optionally copies the save into kernel_g_per_cpu_data[hartid].current_thread
     * if non-null; dispatches to C; reloads current_thread and restores.  This
     * makes "scheduler updated current_thread to a new TCB" a transparent
     * preemptive switch.
     * ----------------------------------------------------------------- */
    .section .text
    .balign 4
    .global trap_entry
trap_entry:
    /* Nothing may touch a GPR before the save below — every register holds
     * interrupted-thread state. (g_irq_in_progress used to be set here via
     * t0-t2, which clobbered them on every trap; it's now set after the
     * save.) */

    /* Swap to per-hart IRQ stack. mscratch = irq_sp_top coming in,
     * mscratch = old (interrupted) sp on exit of this instruction. */
    csrrw   sp, mscratch, sp
    addi    sp, sp, -256

    /* Save x1,x3..x31 first (x2=sp is held in mscratch; we'll recover it
     * below).  Order intentional: spill ra (x1) first so we can then clobber
     * it as a scratch. */
    sd      x1,  FR_X1(sp)
    sd      x3,  FR_X3(sp)
    sd      x4,  FR_X4(sp)
    sd      x5,  FR_X5(sp)
    sd      x6,  FR_X6(sp)
    sd      x7,  FR_X7(sp)
    sd      x8,  FR_X8(sp)
    sd      x9,  FR_X9(sp)
    sd      x10, FR_X10(sp)
    sd      x11, FR_X11(sp)
    sd      x12, FR_X12(sp)
    sd      x13, FR_X13(sp)
    sd      x14, FR_X14(sp)
    sd      x15, FR_X15(sp)
    sd      x16, FR_X16(sp)
    sd      x17, FR_X17(sp)
    sd      x18, FR_X18(sp)
    sd      x19, FR_X19(sp)
    sd      x20, FR_X20(sp)
    sd      x21, FR_X21(sp)
    sd      x22, FR_X22(sp)
    sd      x23, FR_X23(sp)
    sd      x24, FR_X24(sp)
    sd      x25, FR_X25(sp)
    sd      x26, FR_X26(sp)
    sd      x27, FR_X27(sp)
    sd      x28, FR_X28(sp)
    sd      x29, FR_X29(sp)
    sd      x30, FR_X30(sp)
    sd      x31, FR_X31(sp)

    /* Recover interrupted sp from mscratch and store it in the frame.
     * Re-prime mscratch with the irq-stack-top so re-entry is safe. */
    csrr    t0, mscratch
    sd      t0, FR_X2(sp)                   /* interrupted sp */
    /* Reset mscratch to irq_sp_top = sp + 256 (our frame top). */
    addi    t1, sp, 256
    csrw    mscratch, t1

    /* Save mepc. */
    csrr    t0, mepc
    sd      t0, FR_MEPC(sp)

    /* Mark this hart as handling a trap, so cpu_context_switch_impl knows
     * the outgoing thread is saved here and trap exit will restore from
     * current_thread (set after the GPR spill so t0-t2 are free). */
    csrr    t0, mhartid
    lla     t1, g_irq_in_progress
    slli    t2, t0, 3
    add     t1, t1, t2
    li      t2, 1
    sd      t2, 0(t1)

    /* ---- If g_per_cpu_data[hartid].current_thread != 0, copy frame into TCB ---- */
    /* PerCPUData is two pointers (16 bytes); current_thread is at offset 0.
     * kernel_g_per_cpu_data is a pointer slot holding the array's base.
     *
     * Do NOT gate this on g_irq_in_progress: we set that flag ourselves at
     * the top of trap_entry, so a "skip if set" check here was always
     * true and the interrupted state was never saved. Trap exit then
     * restored current_thread from its stale TCB, rewinding every thread
     * to its last voluntary switch point (or creation seed) on each tick —
     * the "threads re-run their entry prints, then wedge" rv64 symptom.
     * No guard is needed for cpu_context_switch_rv64: it runs with MIE=0
     * from entry to mret, so no interrupt can land mid-switch. */
    csrr    a0, mhartid
    lla     t1, kernel_g_per_cpu_data
    ld      t1, 0(t1)                       /* t1 = &g_per_cpu_data[0] */
    slli    t2, a0, 4                       /* hartid * 16 */
    add     t1, t1, t2                      /* &g_per_cpu_data[hartid] */
    ld      t1, 0(t1)                       /* current_thread (TCB* or 0) */
    beqz    t1, .L_trap_skip_tcb_save

    /* memcpy 31*8=248 bytes of regs + sp-slot from frame to TCB.
     * Frame regs[] = offsets 0..240 by 8, matches TCB_REGS_OFF..+30*8. */
    addi    t2, sp, 0                       /* t2 = src (frame) */
    addi    t3, t1, TCB_REGS_OFF            /* t3 = dst (TCB regs) */
    li      t4, 31                          /* 31 dwords */
.L_trap_copy_regs:
    ld      t5, 0(t2)
    sd      t5, 0(t3)
    addi    t2, t2, 8
    addi    t3, t3, 8
    addi    t4, t4, -1
    bnez    t4, .L_trap_copy_regs

    /* Also write TCB_SP_OFF (= regs[1] content, the saved interrupted sp). */
    ld      t5, FR_X2(sp)
    sd      t5, TCB_SP_OFF(t1)

    /* mepc -> TCB.pc */
    ld      t5, FR_MEPC(sp)
    sd      t5, TCB_PC_OFF(t1)

    /* mstatus -> TCB.mstatus */
    csrr    t5, mstatus
    sd      t5, TCB_MSTATUS_OFF(t1)

    /* FP and RVV state too — the C dispatcher and whatever thread it switches
     * to may both use f-registers and vector registers. */
    SAVE_FP  t1, t5
    SAVE_VEC t1, t5, t6

.L_trap_skip_tcb_save:
    /* ---- Dispatch C handler ---- */
    csrr    a0, mhartid
    csrr    a1, mcause
    call    hal_trap_dispatch_rv64

    /* ---- Restore ---- */
    /* Reload current_thread — the C handler may have swapped it via
     * Scheduler::preemptive_tick (transparent context switch). */
    csrr    a0, mhartid
    lla     t1, kernel_g_per_cpu_data
    ld      t1, 0(t1)                       /* t1 = &g_per_cpu_data[0] */
    slli    t2, a0, 4                       /* hartid * 16 */
    add     t1, t1, t2                      /* &g_per_cpu_data[hartid] */
    ld      t1, 0(t1)                       /* current_thread */
    beqz    t1, .L_trap_restore_frame

    /* Copy TCB regs[] into frame, mepc & mstatus into CSRs directly. */
    addi    t2, t1, TCB_REGS_OFF
    addi    t3, sp, 0
    li      t4, 31
.L_trap_copy_back:
    ld      t5, 0(t2)
    sd      t5, 0(t3)
    addi    t2, t2, 8
    addi    t3, t3, 8
    addi    t4, t4, -1
    bnez    t4, .L_trap_copy_back

    ld      t5, TCB_PC_OFF(t1)
    csrw    mepc, t5
    /* Mask MIE in the written value: MIE must stay 0 until mret (which
     * takes MIE from MPIE), otherwise an IRQ could nest mid-restore while
     * mscratch already holds the thread sp. */
    ld      t5, TCB_MSTATUS_OFF(t1)
    andi    t5, t5, ~0x8
    csrw    mstatus, t5
    RESTORE_FP  t1, t5
    RESTORE_VEC t1, t5, t6
    j       .L_trap_restore_frame_after_csrs

.L_trap_restore_frame:
    /* No TCB — restore mepc/mstatus from the local frame. */
    ld      t0, FR_MEPC(sp)
    csrw    mepc, t0
    /* (mstatus isn't saved in the local frame; a fresh trap inherits from
     *  the CPU state we leave.  The C handler hasn't modified it.) */

.L_trap_restore_frame_after_csrs:
    /* Clear g_irq_in_progress before returning to thread context. Without
     * this, the flag remains set after every trap and the NEXT timer would
     * skip saving to the TCB (corrupting the interrupted thread's state).
     * Must happen HERE, before the GPR restore: clearing it after the
     * restore (as this code used to) needs scratch registers and clobbered
     * the interrupted thread's t0/t1/t2 on every trap. MIE is 0 for the
     * whole trap, so nothing can observe the flag cleared early. */
    csrr    t0, mhartid
    lla     t1, g_irq_in_progress
    slli    t2, t0, 3
    add     t1, t1, t2
    sd      zero, 0(t1)

    /* Restore all GPRs from the frame.  We stage the thread sp into
     * mscratch FIRST using x5/t0 as the scratch, THEN restore t0 last so
     * it ends up with the interrupted value.  Leaving t0 till the end
     * avoids the classic "clobbered just-restored t0" bug.
     *
     * Also leave sp alone until after the mscratch stage — we need sp as
     * the frame base until the end. */

    /* Stage thread sp into mscratch via t0 (not yet restored). */
    ld      t0, FR_X2(sp)
    csrw    mscratch, t0                    /* mscratch = thread sp */

    /* Restore everything except t0 and sp.  Order is flexible. */
    ld      x1,  FR_X1(sp)
    ld      x3,  FR_X3(sp)
    ld      x4,  FR_X4(sp)
    ld      x6,  FR_X6(sp)
    ld      x7,  FR_X7(sp)
    ld      x8,  FR_X8(sp)
    ld      x9,  FR_X9(sp)
    ld      x10, FR_X10(sp)
    ld      x11, FR_X11(sp)
    ld      x12, FR_X12(sp)
    ld      x13, FR_X13(sp)
    ld      x14, FR_X14(sp)
    ld      x15, FR_X15(sp)
    ld      x16, FR_X16(sp)
    ld      x17, FR_X17(sp)
    ld      x18, FR_X18(sp)
    ld      x19, FR_X19(sp)
    ld      x20, FR_X20(sp)
    ld      x21, FR_X21(sp)
    ld      x22, FR_X22(sp)
    ld      x23, FR_X23(sp)
    ld      x24, FR_X24(sp)
    ld      x25, FR_X25(sp)
    ld      x26, FR_X26(sp)
    ld      x27, FR_X27(sp)
    ld      x28, FR_X28(sp)
    ld      x29, FR_X29(sp)
    ld      x30, FR_X30(sp)
    ld      x31, FR_X31(sp)

    /* Finally restore t0 (x5) — must be last among the GPRs. */
    ld      x5,  FR_X5(sp)

    /* Unwind the frame and swap sp <-> mscratch (which holds thread sp). */
    addi    sp, sp, 256                     /* sp = irq_sp_top */
    csrrw   sp, mscratch, sp                /* sp = thread sp, mscratch = irq_sp_top */

    mret

    /* -----------------------------------------------------------------
     * cpu_context_switch_rv64(old_tcb, new_tcb)
     *   a0 = old_tcb (may be null on first-switch)
     *   a1 = new_tcb
     *
     * Voluntary-yield switch.  Save full GPR state + pc + mstatus into
     * old, restore from new, then mret atomically.
     *
     * Why mret instead of `ret`: between loading sp from new_tcb and the
     * final ret, IRQs may be on. If a timer fires in that window, the trap
     * prologue spills CPU state into current_thread.TCB — which is the
     * NEW thread's TCB — corrupting the in-flight switch. Symptoms: trap
     * dispatch sees garbage regs, mret jumps into safe_strcpy/strlen with
     * a tiny `name` pointer (the rv64 boot crash chased in this commit).
     *
     * Disabling MIE at entry and using mret to atomically restore mepc +
     * mstatus from the new TCB closes the window cleanly.
     *
     * Design note: for newly-created threads the scheduler seeds
     * tcb.pc = thread_bootstrap and tcb.regs[x10-1] = TCB*, so mret to
     * mepc=tcb.pc enters bootstrap with a0=TCB pointer. tcb.pstate is the
     * mstatus seed (MPP=M, FS=Dirty, MPIE=1) so mret re-enables MIE.
     * ----------------------------------------------------------------- */
    .global cpu_context_switch_rv64
cpu_context_switch_rv64:
    /* Snapshot mstatus before disabling MIE so the saved value reflects
     * the caller's IRQ state, not our internal disable. */
    csrr    t1, mstatus
    csrci   mstatus, 0x8                /* MIE = 0 */

    /* Mark this hart as being in a context switch so trap_entry knows not
     * to spill into current_thread (which may be the new_tcb we're about
     * to load). Without this, a timer IRQ arriving after we load new_tcb
     * but before mret could have trap_entry save into new_tcb, corrupting
     * pc/mstatus and causing a fetch-from-zero fault on mret. */
    csrr    t2, mhartid
    lla     t3, g_irq_in_progress
    slli    t4, t2, 3                   /* hartid * 8 (uint64_t array) */
    add     t3, t3, t4
    li      t4, 1
    sd      t4, 0(t3)
    fence   rw, rw                      /* ensure store is visible before we touch the TCB */
    beqz    a0, .L_ctx_restore          /* first switch: skip save */

    /* Save every GPR into old_tcb, not just the callee-saved set, so a TCB
     * is always a complete snapshot regardless of which path saved it (the
     * trap path writes all 31). t1-t4 hold scratch values by now, but
     * they're caller-saved and dead at this call boundary. */
    sd      x1,  (TCB_REGS_OFF + 0*8)(a0)   /* ra */
    sd      x2,  (TCB_REGS_OFF + 1*8)(a0)   /* sp */
    sd      sp,  (TCB_SP_OFF)(a0)           /* mirror */
    sd      x3,  (TCB_REGS_OFF + 2*8)(a0)   /* gp */
    sd      x4,  (TCB_REGS_OFF + 3*8)(a0)   /* tp */
    sd      x5,  (TCB_REGS_OFF + 4*8)(a0)
    sd      x6,  (TCB_REGS_OFF + 5*8)(a0)
    sd      x7,  (TCB_REGS_OFF + 6*8)(a0)
    sd      x8,  (TCB_REGS_OFF + 7*8)(a0)   /* s0 */
    sd      x9,  (TCB_REGS_OFF + 8*8)(a0)   /* s1 */
    sd      x10, (TCB_REGS_OFF + 9*8)(a0)
    sd      x11, (TCB_REGS_OFF + 10*8)(a0)
    sd      x12, (TCB_REGS_OFF + 11*8)(a0)
    sd      x13, (TCB_REGS_OFF + 12*8)(a0)
    sd      x14, (TCB_REGS_OFF + 13*8)(a0)
    sd      x15, (TCB_REGS_OFF + 14*8)(a0)
    sd      x16, (TCB_REGS_OFF + 15*8)(a0)
    sd      x17, (TCB_REGS_OFF + 16*8)(a0)
    sd      x18, (TCB_REGS_OFF + 17*8)(a0)  /* s2 */
    sd      x19, (TCB_REGS_OFF + 18*8)(a0)
    sd      x20, (TCB_REGS_OFF + 19*8)(a0)
    sd      x21, (TCB_REGS_OFF + 20*8)(a0)
    sd      x22, (TCB_REGS_OFF + 21*8)(a0)
    sd      x23, (TCB_REGS_OFF + 22*8)(a0)
    sd      x24, (TCB_REGS_OFF + 23*8)(a0)
    sd      x25, (TCB_REGS_OFF + 24*8)(a0)
    sd      x26, (TCB_REGS_OFF + 25*8)(a0)
    sd      x27, (TCB_REGS_OFF + 26*8)(a0)  /* s11 */
    sd      x28, (TCB_REGS_OFF + 27*8)(a0)
    sd      x29, (TCB_REGS_OFF + 28*8)(a0)
    sd      x30, (TCB_REGS_OFF + 29*8)(a0)
    sd      x31, (TCB_REGS_OFF + 30*8)(a0)
    /* Resume pc = ra (the call site of cpu_context_switch_rv64). */
    sd      ra,  (TCB_PC_OFF)(a0)
    /* Save the pre-disable mstatus, fixing up the fields mret will consume:
     *   MPIE (bit 7)      = 1  -> MIE comes back on when this thread resumes.
     *   MPP  (bits 11-12) = M  -> mret stays in M-mode.
     *
     * MPP must be forced because RISC-V hardware *clears* mstatus.MPP to the
     * least-privileged supported mode (User here) as a side-effect of the
     * mret that first entered this thread. So while the thread runs in
     * M-mode, the MPP *field* in the live mstatus reads U. If we saved that
     * verbatim, the next mret restoring this TCB would drop to U-mode and the
     * very next instruction fetch of kernel text would fault (mcause=1,
     * tval=0) — observed at both mret sites (trap_entry and here). The trap
     * save path doesn't need this fixup: a trap from M-mode sets MPP=M in
     * hardware, so its captured mstatus already has MPP=M.
     *
     * MPP is only ever M (0b11) or U (0b00) in this kernel (no S-mode), so
     * OR-ing in 0x1800 reliably forces it to M. */
    li      t5, 0x1880                  /* MPIE | (MPP=M) */
    or      t1, t1, t5
    sd      t1,  (TCB_MSTATUS_OFF)(a0)
    SAVE_FP  a0, t5
    SAVE_VEC a0, t5, t6

.L_ctx_restore:
    /* mret will atomically restore PC and IRQ state from the new TCB.
     * Clear MIE in the value we write so IRQs stay masked until mret
     * (which sets MIE from MPIE); a voluntary-saved mstatus may carry
     * MIE=1 from the pre-disable snapshot. */
    ld      t0, (TCB_PC_OFF)(a1)
    csrw    mepc, t0
    ld      t0, (TCB_MSTATUS_OFF)(a1)
    andi    t0, t0, ~0x8
    csrw    mstatus, t0

    /* Clear g_irq_in_progress[hart] before mret — mirrors the trap-exit
     * path (.L_trap_restore_frame_after_csrs). The flag was set on entry so that a
     * timer firing mid-switch would NOT spill into new_tcb. If we mret to
     * the new thread without clearing, the flag stays at 1 and the next
     * trap that fires on this hart skips its TCB save (trap_entry
     * .L_trap_skip_tcb_save), then on trap-exit restores from a TCB whose caller-saved
     * state was never written — corrupting pc/regs of whatever ran in
     * between. Symptom: residual mcause=1 with mtval=0 / mepc landing on
     * a stale-zero TCB.pc (the open CLAUDE.md rv64 boot regression).
     * MIE is masked from line 455 onward so no trap can fire in this
     * window; clearing is safe. */
    csrr    t0, mhartid
    lla     t1, g_irq_in_progress
    slli    t2, t0, 3
    add     t1, t1, t2
    sd      zero, 0(t1)

    RESTORE_FP  a1, t0
    RESTORE_VEC a1, t0, t1

    /* Restore every GPR from new_tcb, a1 (x11, the base) last. The new
     * thread may have been switched out by a trap at an arbitrary
     * instruction, in which case its caller-saved regs are live; the old
     * callee-saved-only restore resumed it with the yielding thread's
     * ra, t0-t6 and a1-a7 and it returned into the wrong call chain (threads visibly
     * re-running their entry functions, then wedging). For a fresh thread
     * the seeded regs[] give ra = bootstrap, sp, a0 = TCB*. */
    fence   rw, rw
    ld      x1,  (TCB_REGS_OFF + 0*8)(a1)
    ld      x2,  (TCB_REGS_OFF + 1*8)(a1)
    ld      x3,  (TCB_REGS_OFF + 2*8)(a1)
    ld      x4,  (TCB_REGS_OFF + 3*8)(a1)
    ld      x5,  (TCB_REGS_OFF + 4*8)(a1)
    ld      x6,  (TCB_REGS_OFF + 5*8)(a1)
    ld      x7,  (TCB_REGS_OFF + 6*8)(a1)
    ld      x8,  (TCB_REGS_OFF + 7*8)(a1)
    ld      x9,  (TCB_REGS_OFF + 8*8)(a1)
    ld      x10, (TCB_REGS_OFF + 9*8)(a1)
    ld      x12, (TCB_REGS_OFF + 11*8)(a1)
    ld      x13, (TCB_REGS_OFF + 12*8)(a1)
    ld      x14, (TCB_REGS_OFF + 13*8)(a1)
    ld      x15, (TCB_REGS_OFF + 14*8)(a1)
    ld      x16, (TCB_REGS_OFF + 15*8)(a1)
    ld      x17, (TCB_REGS_OFF + 16*8)(a1)
    ld      x18, (TCB_REGS_OFF + 17*8)(a1)
    ld      x19, (TCB_REGS_OFF + 18*8)(a1)
    ld      x20, (TCB_REGS_OFF + 19*8)(a1)
    ld      x21, (TCB_REGS_OFF + 20*8)(a1)
    ld      x22, (TCB_REGS_OFF + 21*8)(a1)
    ld      x23, (TCB_REGS_OFF + 22*8)(a1)
    ld      x24, (TCB_REGS_OFF + 23*8)(a1)
    ld      x25, (TCB_REGS_OFF + 24*8)(a1)
    ld      x26, (TCB_REGS_OFF + 25*8)(a1)
    ld      x27, (TCB_REGS_OFF + 26*8)(a1)
    ld      x28, (TCB_REGS_OFF + 27*8)(a1)
    ld      x29, (TCB_REGS_OFF + 28*8)(a1)
    ld      x30, (TCB_REGS_OFF + 29*8)(a1)
    ld      x31, (TCB_REGS_OFF + 30*8)(a1)
    ld      x11, (TCB_REGS_OFF + 10*8)(a1)
    mret
