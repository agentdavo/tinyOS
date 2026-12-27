# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project identity

The project is **miniOS** — a freestanding, bare-metal C++20 RTOS targeting **RISC-V 64-bit (`riscv64`, `rv64gcbv_zvl128b`, `VLEN=128`)** for FPGA CNC controllers and verified on QEMU `virt`. The working directory is named `tinyOS` but all code, branding, and artifacts use `miniOS`. Build artifacts live under `build/riscv64/` (`build/riscv64/miniOS_kernel_riscv64.elf`). Source headers and Makefile are v1.7.

**Boot status**: `riscv64` boots cleanly on QEMU `virt` (`-cpu rv64,b=true,v=true,vlen=128 -smp 4 -bios none`) through spin-table SMP bring-up, RVV 1.0 vector context switching, virtio-gpu scanout configuration, FAT32 mount (when `sdcard.img` is attached), and into the UI + CLI + HMI + EtherCAT services. Every run reaches `miniOS CLI ready`, echoes `ci-ok`, logs `[ec0] cycle=250us`, and passes `test all` (`Tests completed: 21, 0 failed`).

### RV64GCBV kernel invariants

**Zero `libgcc.a` dependency.** With `B` (`Zba`/`Zbb`/`Zbs`) enabled on `rv64gcbv_zvl128b`, even `__builtin_bswap32` compiles to native `rev8`. Avoid `unsigned __int128` division and 128-bit to float conversions; verify `build/riscv64/miniOS_kernel_riscv64.elf.map` pulls zero unexpected `libgcc.a` objects (CI enforces this).

**Context-switch & trap invariants (`hal/riscv64/cpu_rv64.S`)** — preserved so regressions never return:
1. `trap_entry` spills all 31 GPRs first, then sets `g_irq_in_progress[hart] = 1`, then saves the full frame + `mepc` + `mstatus` + FP regs (`f0`–`f31`, `fcsr`) into `current_thread`'s TCB unconditionally.
2. `trap_entry` exit clears `g_irq_in_progress[hart] = 0` *before* restoring GPRs (using `t0`–`t2` safely before reload).
3. `cpu_context_switch_rv64` runs with `MIE=0` end-to-end, saves and restores all 31 GPRs + FP regs, and uses `mret` to atomically restore `mepc` + `mstatus` (`MPIE=1` re-enables `MIE` atomically).
4. Both `mret` paths mask `MIE` in the `mstatus` value they write before `mret` so an IRQ cannot nest mid-restore.
5. `Scheduler::yield` (`core.cpp`) always uses the calling hart's own ID, and `thread_bootstrap` defers `ZOMBIE` marking until `finish_exiting_thread` after switching off the exiting thread's stack.
6. `_start` initializes `mscratch` to `&hal_irq_stacks[hart][0x1000]` before installing `mtvec`, so any early trap lands on a valid per-hart IRQ stack.
7. `PLICDriver::enable_core_irqs` enables `MTIE`/`MEIE` in `mie` without flipping `mstatus.MIE`; `mret` into the first thread unmasks `MIE` atomically.
8. `start_core_scheduler` holds the per-core ready-queue lock around `pop_highest_priority_ready_task`.
9. `EDFPolicy::select_next_task` does a two-pass scan preferring a non-caller task on pass 1 so fixed-deadline cooperative yields rotate fairly.
10. Early-UART output is lock-atomic via `early_uart_lock_acquire`/`release` shared with `UARTDriver::puts`.

**FP and RVV 1.0 (`VLEN=128`) state are context-switched eagerly.** `TCB.fp_regs[64]` / `TCB.fp_ctrl[2]` hold `f0`–`f31` + `fcsr`; `TCB.vec_regs[512]` / `TCB.vec_ctrl[5]` hold `v0`–`v31` + `vstart`/`vxsat`/`vxrm`/`vl`/`vtype` (pinned by `static_assert`s in `core.hpp`). `SAVE_FP`/`RESTORE_FP` and `SAVE_VEC`/`RESTORE_VEC` (`vs8r.v`/`vl8r.v`) in `cpu_rv64.S` run on both traps and voluntary switches. `test fp` and `test rvv` verify register survival under 50 ms IRQ storms with trap-path register scrubbing.

**Diagnostic tips:**
- The rv64 trap dump prints `mtval`, `ra` (`regs[0]`), `sp` (`regs[1]`), and `current_thread->name` in a single locked `puts()`. Decode a trap PC with `riscv64-linux-gnu-addr2line -f -e build/riscv64/miniOS_kernel_riscv64.elf <addr>`.

**CLI**: `cli.cpp` is the only CLI implementation and is linked into every build — two threads on core 0 (`uart_io` owning the UART + SPSC queues, `cli` doing the line editor + dispatch). A successful boot prints `miniOS CLI ready. Type 'help'.`.

**Master cycle**: 250 µs (`ethercat/master.cpp`) — the ClearPath-EC minimum. `devices/clearpath_ec.tsv` 0x60C2 is held to (25, −5) to match. The CI workflow parses the `[ecN] cycle=<us>us` banner emitted from `Master::run_loop` entry and fails if any master logs <250 µs or a non-multiple of 250 µs; keep that banner's format stable.

## Build & run

Cross-compiled bare-metal RV64 kernel — do not try to build with the host compiler.

**Reference toolchain: GCC 15** (Ubuntu 26.04 `gcc-riscv64-linux-gnu` / `g++-riscv64-linux-gnu` / `binutils-riscv64-linux-gnu`). CI (`ci.yml`, `ui-screenshots.yml`, `pages.yml`) runs in an `ubuntu:26.04` container matching local WSL Ubuntu development. Older GCC releases are not supported.

```bash
make                       # build build/riscv64/miniOS_kernel_riscv64.elf (RVV=1, rv64gcbv_zvl128b)
make RVV=0                 # scalar RV64GCB build (no vector extension)
make FAKE_SLAVE=0          # physical-NIC / FPGA production build (no fake slave)
make clean
make run                   # boot in qemu-system-riscv64 with the CLI in this terminal (Ctrl+A X quits)
make debug                 # QEMU paused on :1234 + gdb-multiarch (gdb_init.gdb); serial goes to serial_core0.log
make docs                  # doxygen -> docs/
make ENABLE_TRACE=0        # boot with tracing disabled (sets TRACE_DEFAULT_ENABLED; code stays linked)
```

The build emits `build/riscv64/miniOS_kernel_riscv64.elf`. Always pass the build-dir ELF to QEMU manually, or use `make run` / `scripts/qemu_run.sh`.

`make run` is interactive: the serial CLI is on the terminal. To run one command from a script:

```bash
echo -e "test all\n" | qemu-system-riscv64 -M virt -cpu rv64,b=true,v=true,vlen=128 -smp 4 -m 128M -bios none -nographic -kernel build/riscv64/miniOS_kernel_riscv64.elf
```

For repo-local QEMU launches with networking + sdcard, prefer `scripts/qemu_run.sh riscv64 ...`.

For UI capture, prefer the guest-driven path instead of gdb framebuffer pokes:

```bash
bash scripts/qemu_dump_ui_pages.sh /tmp/ui_captures
```

The published gallery lives on GitHub Pages (https://agentdavo.github.io/tinyOS/ui/), rebuilt by `.github/workflows/pages.yml` on every UI change to `main`; screenshots are no longer committed. That script talks to the CLI over serial, issues `ui_page <id>` and `ui_dump <scale>`, and writes page `.ppm` / `.png` files. `ui_page` and `ui_dump` both force `kernel::ui::render_ui_once()` so the framebuffer reflects the requested page immediately. `kin <link> <mm|deg>` / `kin zoom <f>` pose and frame the machine view without drives.

### sdcard.img shadows the embedded defaults

Every file on `sdcard.img` (`/system/machine/*`, `/system/ui/embedded_ui.tsv`) **replaces** the kernel's `.incbin` copy of the same path at boot. After touching `machines/` or `devices/embedded_ui.tsv`, regenerate it with `python3 scripts/mkimg.py` (pure Python, byte-reproducible; `scripts/mkimg.sh` wraps it). CI fails if the committed image differs from the generated one. `.gitattributes` keeps the embedded TSV/OBJ/.S inputs LF on Windows checkouts; the parsers also tolerate CRLF.

### Target platform

- **`TARGET=riscv64`** (the target for real machines) — M-mode RV64IMAFDC (`-bios none`), NS16550A UART (`0x10000000`), PLIC (`0x0C000000`) + CLINT (`0x02000000`), spin-table SMP bring-up (hart 0 writes each secondary's entry address into `g_secondary_entry[]`), virtio-mmio at `0x10001000`/stride `0x1000`/8 slots, PCIe ECAM at `0x30000000`, FAT32 via virtio-blk when `sdcard.img` is attached.

- **`make wasm`** (simulation in the browser) — the same `CORE_CPP` compiled by clang for `wasm32` into `build/wasm/miniOS.wasm`, with `hal/wasm/` as the platform. Single-threaded on a simulated clock: `motion::Kernel::sim_cycle` and `Master::sim_cycle` run one 250 µs cycle per call, and nothing may wait inside a cycle. `machines/sim.html` is the machine around it, `node scripts/wasm_test.js` the test (also `wasm_motion_test.js`, `wasm_tools_test.js`, `wasm_gear_test.js`, `wasm_restart_test.js`, `wasm_probe_test.js`, `wasm_cut.js`, `wasm_mill_clearance.js`, `sim_physics_test.js`, `sim_flow_test.js`, `sim_door_test.js`; run their parts side by side). Code guarded by `__wasm__` must stay out of the RV64 build. `.github/workflows/simulator.yml` compiles and tests it on pull requests and before `pages.yml` publishes `machines/sim.html`. There `scripts/stamp_pages.js` writes commit and date on the pages and `machines/version.js` loads a newer version if there is one; a new page needs the `#version` line and that script. See `hal/wasm/README.md`.

### Tests

There is no host-runnable test binary for RV64. The CLI's `test` command runs the built-in suite defined in `cli.cpp::cmd_test`. Subtests: `status`, `motion`, `ec`, `devices`, `chain`, `mtl`, `fake_sdo`, `ec_synth`, `tcp`, `pallet`, `jobs`, `ui`, `fp`, `rvv`, `gles`, `fb`, `mem`, `kin`, `cnc`, `stop`, `cycle`. `test all` runs them all (`Tests completed: 21, 0 failed`). `rvv` verifies RVV 1.0 `VLEN=128` context switching under IRQ register scrubbing; `gles` verifies RVV vs scalar rasterizer/matrix parity (`max_diff <= 2`) and measures speedup; `kin` checks gles1 matrix conventions, chain-TSV validation, and FK/IK round trips; `ec_synth` runs 18 synthetic EtherCAT/CiA-402/DC/ESM/SDO/homing/drive-power/scaling/gantry tests; `cnc` exercises G-code parsing, modal replay, look-ahead, and closed-loop simulation; `stop` presses the real E-STOP / RESET / HOLD / jog buttons and moves axes 0 and 1; `cycle` checks the tool path against the programmed lines, M5 timing, HOLD on both channels, the door/ladder interlock, program swaps and SKIP. CI greps the serial log for `Tests completed:.*0 failed`. To add a subtest, edit the dispatch in `cmd_test`.

### Static analysis (matches CI)

```bash
bear -- make clean && make           # produces compile_commands.json
clang-tidy -p compile_commands.json <file>
```

## Architecture

Three-layer stack, each layer depends only on the ones below it:

1. **`core.hpp`/`core.cpp`** — pure kernel types: `TCB`, `Scheduler` (SMP-aware EDF, up to `MAX_CORES=4`), `Spinlock`/`ScopedLock`/`ScopedISRLock` (with priority inheritance), `PerCPUData`. No HAL dependency.
2. **`hal.hpp`** — abstract `Platform` plus `*Ops` interfaces (`UARTDriverOps`, `IRQControllerOps`, `TimerDriverOps`, `DMAControllerOps`, `MemoryOps`, `NetworkDriverOps`, `PowerOps`, `GPIODriverOps`, `WatchdogOps`, `DisplayOps`, `InputOps`, `USBHostControllerOps`). Pure virtuals only.
3. **`hal/riscv64/hal_qemu_rv64.{hpp,cpp}` + `cpu_rv64.S` + `rv64_stubs.cpp`** — concrete RV64 platform, plus shared MMIO drivers under `hal/shared/` (`virtio_net`, `virtio_gpu`, `virtio_blk`, `virtio_input`, `e1000`, `pci`, `xhci`, `fdt`, `soft_dma`, `input_driver`).

`kernel_globals.cpp` defines the singletons (`g_platform`, `g_scheduler_ptr`, trace/IRQ locks). `kernel_main_rv64()` instantiates `PlatformQEMUVirtRV64`, assigns `g_platform`, and delegates bring-up to the helpers in `kernel/main.cpp` (`kernel::boot::*`). For bringing miniOS up on an RV64 FPGA core or SBC, see `HARDWARE_PORT.md` at the repo root.

### Freestanding constraints

Kernel is built with `-ffreestanding -fno-exceptions -fno-rtti -nostartfiles -nostdlib` linked against `-lgcc` only. `cpp_runtime_stubs.cpp` and `freestanding_stubs.cpp` provide the C++ runtime bits (guards, pure-virtual handler, etc.) and libc-ish stubs. New code must not pull in libstdc++ or libc headers that require runtime support — use `<cstdint>`, `<span>`, `<array>`, `<atomic>`, `<string_view>` etc., which are header-only.

### CLI

Single implementation: `cli.cpp` (tab completion, history, full command table). Linked into every build. Adds commands by registering into the table in `cli.cpp`.

### Linked subsystems

The active kernel links `core`, `hal`, `util`, `trace`, `klog`, `cli`, `kernel_globals`, `kernel/main`, the freestanding/runtime stubs, the EtherCAT stack (including `ethercat/fake_slave.cpp` when `FAKE_SLAVE=1`), `motion`, `config/tsv`, `devices`, `diag`, `ui`, `render`, `automation` (macro/ladder/probe runtimes), `machine` (toolpods/topology/placement/motion_wiring/comp/batch), `hmi`, `cnc` (interpreter + MDI), `fs` (vfs + fat32), and the RV64 HAL + shared drivers. Adding a subsystem means appending its `.cpp` to `CORE_CPP` in the Makefile and calling its init from `kernel::boot::*`.

### Memory layout

Linker script `hal/riscv64/linker.ld` sets `RAM` origin `0x80000000` (128 MB) and `ENTRY(_start)`. CI asserts the entry point and first `LOAD` segment address (`0x80000000`) via `riscv64-linux-gnu-readelf`.

## Conventions worth knowing

- Two namespaces carry all kernel code: `kernel::core::` (types) and `kernel::hal::` (interfaces/drivers). Subsystems get their own namespaces (`ethercat::`, `motion::`, `cnc::`, `machine::`, `ui::`, `render::`, `hmi::`).
- Global kernel constants (`MAX_THREADS=16`, `MAX_CORES=4`, `DEFAULT_STACK_SIZE=4096`, etc.) live in `core.hpp` — change them there, not in subsystem headers.
- UI rendering: every whole-tree render (UI loop, `render_ui_once` from CLI/HMI) holds `ui_builder::lock_state()`, whose waiters yield. It is not recursive — never call `set_page` / `show_dialog` from a widget's `render()`. Bound widgets repaint via `poll_bind_dirty()` → `mark_dirty()`; containers pass that down through `subtree_dirty()` / `render_dirty_children()`, so a leaf must fully repaint its own rect.
- Machine model: chains, meshes and overlays are millimetres/degrees, Z up; motion counts map to chain units through `render::kinematic::kMotionCountsPerUnit`. `gles1::Mat4` is column-major (`m[col*4+row]`) with column vectors. See `render/MACHINE_MODEL.md` for the data flow and open findings.
- Stopping: every stop goes through `motion::Kernel::stop_axis` / `stop_all` / `trip_estop` / `reset_motion`, and operator code through `operator_api::emergency_stop` / `stop_motion` / `reset_alarm`. Never stop an axis by commanding zero velocity. Speed changes ramp at the axis's `accel_cps2`: HOLD (`hold_all`) stops both channels but not the spindle, slowing each path along its own line, and `set_axis_velocity` ramps to its goal. Move commands return false while an axis is stopping or the E-stop is latched; programs also pass their `stop_epoch()`.
- Tool path: `sync_move` queues a `PathBlock` on one queue per channel, and `cycle_paths` moves all its axes from a single speed along the line. Never give an axis its own look-ahead: an axis with nothing to do in a block must wait for the others. The queue holds 1,023 waiting moves (`PathQueue::DEPTH`); `G05.1 Q1 R1..R10` (R1 fastest, R10 most accurate) and `G05 P10000` set how corners are slowed, `G05.1 Q0` looks 40 moves ahead. Use `path_room` / `path_waiting` / `path_axes` to ask about the queue. Lock order is `path_lock_`, then `chain_lock`, both as `ScopedISRLock`.
- Large programs: `cnc::programs` keeps at most 256 KB of a program in memory (`MAX_PROGRAM_SIZE`); `large()` ones, up to 1024 MB, stay on the card and are read in 64 KB pieces by `cnc::stream::Reader`. A read never waits: `Wait` means try again next tick. Rewinding is always `open()` again. Line numbers of a large program are found by reading from its start, so a restart far into one takes time. `program_check <name>` reads a whole file and prints its size and CRC-32; `program_restart <line>` stages a restart.
- Motor torque: each servo reports 0x6077 (0.1 % of the motor's *peak* torque) in its cyclic frame; the panel binds `torque:x|y|y2|z|b|c|spindle`. A drive that does not map it shows `---`.
- Program order: lines are read ahead of the machine. In `Runtime::tick_channel`, anything that does not travel with the path waits for `channel_motion_complete` (`acts_at_once`); M5, M9 and the program end wait for the motion on their own line too. A channel whose program is `executing()` refuses `select`, `open_selected`, `write_program` and `start`.
- Door and ladder: `Kernel::cycle_permitted()` is the one test for `door_closed`, `door_interlock` and the ladder's `cycle_inhibit`. Everything that starts motion by itself (program, MDI, moving macro, probe, job queue, spindle) must ask it; jogging does not. If it goes false while something runs, `interlock_hold` stops the axes and the spindle. Only an operator's `request_resume` ends that, and it waits for the spindle to reach speed before the axes move; it is refused if the spindle was turning when the hold began and is not any more.
- Panel handlers run on the thread that reads touches, so they must never wait for a drive. A sequence that takes time is started, then stepped from `step_demo_tick` (see `start_homing` / `service_homing_locked`).
- Drive power: a drive is on only while motion requests it (`Axis::enabled`, set by RESET or `motion_enable`, never by a move or by the bus coming up), its master is not parked by a trip, and the drive has no latched trip of its own. `cia402::Drive::step()` never resets a fault or switches a drive back on without an operator reset. An axis that faults while its drive and bus are healthy (limit switch, load encoder, the other bus) ramps down and is held under power; do not make its target follow the feedback, or a vertical axis sinks. Moves are refused while an axis is off or faulted, so nothing waits for a drive to come on.
- Drive scale: motion counts are 10,000 per mm or degree (`motion::COUNTS_PER_UNIT`), so a position resolves 0.0001 and the 32-bit range is about ±214,000 mm. A drive that counts differently needs `units_per_rev` on its `role=servo` line in the topology TSV (motion counts per motor turn: 50000 for a 5 mm pitch screw); the drive's own counts per turn come from the bus config. Without it one motion count is one encoder count, so the axis moves the wrong distance. A spindle has 60 units per turn; `Drive::set_target` also carries the fraction of a unit, or it would turn in 6° steps.
- Two motors on one axis: `gantry=<primary axis>` and `max_skew=<counts>` on the second motor's topology line. `Kernel::cycle_gantry` commands both sides from the primary's command in the same cycle, and trips everything if the encoders disagree by more than `max_skew` or one side loses its drive. RESET never moves either side; past the limit the axis stays locked until `gantry_square <secondary>`. The second motor takes no moves of its own, and homing refuses the pair.
- A second scale: `turn_rpm=`/`turn_accel=` on a rotary axis's topology line let it run as a lathe spindle (M3/M4 P2, G96/G97, G95). `orient_steps=` lets the spindle be held at an angle (M19). `role=encoder axis=.. input=1|2 bits=.. [reversed=1]` binds a BiSS-C ring on an EL5042 to an axis; its settings go to 0x8008/0x8018, never to the supply voltage in sub-index 12.
- Gear skiving: `M86 I<teeth, minus = internal> K<module> J<helix, + right> [R pressure angle] [Q limit um] [P angle]` locks the table to the spindle, `M87 Z R S F [P passes] [I last pass] [Q crown um] [K allowance]` cuts, `M88` lets go. Geometry is in `cnc/gear.*`, the lock in `motion::Kernel::lock_table` / `watch_sync`, the panel page in `ui/gear_page.cpp` (writes `SKIVE.NGC`). While locked, both brake together on every stop: never stop one of the two on its own.
- Tools: `machine/toolchanger` (M6), `machine/toolsetter` (M37/M38), `machine/toollibrary` (`devices/embedded_tool_library.tsv`) and the `changer`/`setter` lines in the toolpods TSV. Pocket, holder and offsets are one row per tool number in `cnc::offsets`. The `changer` line's `longest` is the longest tool, from the spindle's face, that passes everything; the library refuses more. The browser machine has a chain of 30 pockets, its size in `CHANGER` of `sim_tools.js` and again in `mill_plates.py` (`PITCH` to `HINGE`), its driven wheel also in `kinematic.tsv`; the pot in the middle of the top row swings down for the change (three motor turns for each pocket: `units_per_rev` in the topology, `AXES` in `sim.cpp` and `CHANGER.turns` have to agree) and a swing arm on its own servo (`park`, `grip` and `swap` are taught on the panel's page Arm); the spindle stops at 45° for a change, which is how a Capto flange meets the jaws; a probe in the spindle is switched off before a change. Do not edit `hal/wasm/toolpods.tsv` or the library by hand: `machines/sim_tools.js` is the source, `node scripts/wasm_tools.js` writes both.
- Pot and tool life: the pot is swung by a valve with two coils (`pot_lift` / `pot_lower`), and `in_line` on the `changer` line is the switch that sees a carrier. Its cylinder is cushioned (`cushioned` in `sim.cpp`), and two screws end the swing (`PUSH` and the stops in `mill_plates.py`, again in `sim_mill.js`). `watch_pot` in `machine/toolchanger` stops everything if the switches do not fit what was commanded; the chain turns only while the pot is up. `machine/toollife` counts the time a tool cuts (`motion::Kernel::path_feeding`), warns at its limit (100 h unless set) and can step the wear offset with the hours; pages `ui/tool_pages.cpp`. A `T` alone is a preload, `machines/demo_tools.ngc` shows it.
- Frame of the browser machine: `scripts/mill_plates.py` (plates, folds, tubes), `scripts/mill_joints.py` (tabs and slots) and `scripts/mill_spindle.py` are the source; `scripts/mill_structure.py` solves it and writes `machines/sim_frame.js`, `machines/sim_parts.js` and `machines/cad/`. Never edit those by hand. The guides are THK SPS25LR (35 mm rails, `LY`) on X and Y, SPS20LR (30 mm, `LM`) on Z; the screws 32 x 5 on X and Y, 20 x 5 on Z (`SCREW`, their inertia in `LOADS` of `sim.cpp`). It needs Python with `netgen-mesher`, `ngsolve` and `scipy`; CI does not run it. The ends of the X, Y and Z screws are `SEAT` and `MOTOR` in `mill_plates.py` (`FIXED`: a ZKLN2052 at the motor of X and Y, a ZKLF1560 on Z; a floating 6002 at the other end; `SERVO`, `SERVO_Z` and `COUPLING`: Teknic's 3436J on X and Y and 2346F on Z, their torque and rotor in `LOADS` of `sim.cpp`; `BRAKE`: a mayr ROBA-stop-M 2 on the Z screw, its times at `g_head`); the page gets them as `Frame.guides.screws`, and `MOUNT` in `mill_structure.py` is how stiff each seat is. The side walls (`walls`) are weldments of their own, bolted to the base in the plane `JOINT`; anything that needs a wall of the base in the page (drops, shaders) takes it from `mill.bed` / `mill.keepIn` in `sim_mill.js`. The tilting table (340 mm, a torque motor of A at each end of the cradle, sized like Hiwin's TMRW15, both on one drive, each cradle arm running through a cone into the flange that holds the bearing; the table turns to 3000 rpm on a ZKLDF120), the bed it swings in, its slides and the electric cabinet on the back are sizes at the top of `mill_plates.py`; the page gets them as `Frame.tilt` and `Frame.drives`. `bedAt` / `flow` / `keepIn` in `sim_mill.js` say where coolant and chips run: change them together with the slides, and let no water end anywhere but in the trough. Material colours go through `SimSurface.tint`, surfaces through `finish`, and faces that may lie in one plane through `layers` (`machines/sim_surface.js`). See `machines/STRUCTURE.md`.
- Enclosure of the browser machine: `enclosure()` and `CABIN` in `mill_plates.py`; the page gets it as `Frame.room`. `keepIn`, `bedAt` and `flow` in `sim_mill.js` know its walls, apron and gutters, so change them together; `node scripts/sim_flow_test.js` fails if anything gets out. Both pages leave it out until its box is ticked, but its walls always count. The folds and rubber round the door are checked by `node scripts/sim_door_test.js` on the drawn sheets; whatever holds water there needs a way out to the apron. `cutAway` hides the panels between the eye and the work in close views. The door is `Door` in `hal/wasm/sim.cpp`: it writes `door_closed` only when it changes, and opens only when `locked()` says nothing. A new service that moves the machine by itself belongs in `locked()`.
- Spindle of the browser machine: `scripts/mill_spindle.py` holds its calculation and its parts; `--page machines/sim_spindle.js` writes the section for `machines/spindle.html` (never edit that file by hand), `mill_structure.py` the parts page. The motor is a Siemens 1FE1042-6WN (`LOADS` in `sim.cpp`), the stiffness at the face is again in `NOSE_K` of `sim_physics.js`, the nose, its flange and the eight nozzles in `sim_mill.js` and `NOSE`. A tool that goes in must leave every part free in all four states: milling, locked, released, no tool. `empty=` on the `changer` line is the switch that sees the clamp closed on nothing: M6 then stops, and a tool that goes missing stops everything (`watch_clamp` in `machine/toolchanger`).
- Spindle health: `machine/spindlehealth` with the `health` line of the toolpods TSV (names of the signals, limits), page `ui/spindle_page.cpp`. The first limit warns; the second sets the signal `spindle_inhibit`, one of the bits of `Kernel::cycle_permitted()`, so the machine is held as with an open door. Heat lets go when it has cooled, vibration only after RESET. Use `Kernel::cycle_refusal()` for the reason, never a fixed "the door is open". The springs of the clamp are measured by the oil pressure at which the drawbar begins to move, not by its place. The readings of the browser machine come from `SpindleSense` in `sim.cpp` (estimates), its faults from `sim_spindle_fault`; the page's cut (`shake` in `sim_physics.js`) can warn but never stop.
- Links to the browser machine: `machines/sim_link.js` turns what `sim.html` shows (demo, view, camera, running, speed, enclosure, castings) into the part of the address behind the `#` and back; a new demo or view button needs nothing. `address()` and `visit()` in `sim.js` use it. The camera is kept as for a wide window (`back()`). `node scripts/sim_link_test.js`.
- Spindle lock: `machine/spindlelock` with the `lock` line of the toolpods TSV: a toothed ring that oil pushes down and springs lift. M19 turns the spindle and presses it down, M18 lifts it, M3/M6/M37/M86 lift it first. While it is or may be down, `turn.held` in `motion::Kernel` refuses every spindle command: use `keep_spindle` / `free_spindle`, never clear the flag. Both inputs have to agree, or everything stops.
- M0/M1: the channel's state is `Paused`, which counts as `executing()`. Spindle, table and coolant are switched off after the line's motion, so the door may be opened; CYCLE START brings them back first. M1 pauses only with the M1 STOP switch on (`set_optional_stop`). In MDI both end the line.
- G28 goes to the reference point, `home=` on the axis's topology line, through the point on its line; without axis words Z goes first. It never homes a drive, and an axis without `home=` refuses it.
- Restart at a line: `scan_to` runs the lines before it through `dry_line` / `dry_code` (no motion, no outputs), `finish_scan` keeps the result in `ChannelState::restore`, and after CYCLE START `bring_back` sets the machine step by step: Z up, tool, outputs, other axes, lock, spindle or table, coolant, Z down. **A new G or M code needs its place in `dry_code` or `dry_line` too**; `node scripts/wasm_restart_test.js` compares both ways after every line. Clamps and outputs of macros are never switched by a restart (`by_hand`): the operator is told to. Lines it cannot know are refused: inside M86, G91 from an unplaced axis, behind a barrier.
- `state.spindle` is the last S; the spindle turns only if `spindle_on`.
- Tool setter: M37 P0 all, P1 length, P2 radius/reach, P3 calibrate, P4 end or nose radius, P5 wear (Q limit), P6 insert width, P7 calibrate the height only; P3 and P7 take only a tool of `kind=master` (T30, a 6.0000 mm pin) where the machine has one, and the simulator's beam has a true place of its own (`sim_setter`); M38 with the same P only compares, and `M38 P1` is one quick pass for breakage. `Job` in `machine/toolsetter.hpp` has the same numbers. `kind=laser` on the `setter` line is a beam along X: tools turn forwards, turning tools are locked with the edge to the beam, and coolant has to be off (M9 first). P4, P6 and a drill's diameter need the beam.
- Workpiece probe: `machine/workprobe` runs Renishaw's cycle numbers as `G65 P98xx` (`kCycles` lists each with its letters), results from #185 on; `P9802 .. A180` calibrates on a ball or pin that nobody has placed exactly, by half a turn of the spindle; `P9832`/`P9833` switch the probe on and off, `P9810` moves with it protected. The spindle is held at 0 while a probe is in it. Panel pages: `ui/measure_page.cpp` and PROBE. Offsets have an `external()` row on top of G54 and the others. In the browser the probe feels `hal/wasm/sim_work.hpp`, which the page fills from the stock when the probe wakes up.
- Where the axes really are: `machine/kincal`, measured with a 20.0000 mm ball on the table (`G65 P9881` begins, `P9880 K1` measures, `K2` only checks, `P9882` solves). 11 errors from 7 positions on, from 20 on also a bow and an S for each of the six straightness curves, valid only where the ball has been, from 24 on at three tilts or more also the pitch, roll and yaw of X and Y (growing evenly along the axis), how much longer Y and Z are than X, and how the cradle gives way under its weight (`Errors::more`; what the design says about that is the `sag` line of the toolpods TSV, from `scripts/mill_sag.py`, which the fit starts from). The motion kernel gets those by `set_leans` and `set_tilt_sag` and needs the length of the tool in the spindle (`set_tool_reach`, from `Service::tick`); the truth is written twice, in `hal/wasm/sim.cpp` `feel()` and `machines/sim_mill.js` `pose()`. Not seen by one ball: a length that X, Y and Z have wrong alike, X's yaw, what Z turns by. The rotary lines go to G43.4 through the chain that `rebuild` makes; squareness and straightness go through `motion::Kernel::apply_compensation`, which is the one place that moves a drive away from its command (pitch tables too). Both screws of Y always get the same. Saved in `[axes]` of the setup. Corrections move the drives at once, so whatever changes one, or loads a setup, asks `Runtime::machine_at_work()` first. Pages: `ui/axes_page.cpp` (5-AXIS, its charts and AXIS TILTS; "after" is only shown when it was measured with the correction in use).
- Physics of the cut in the browser: `machines/sim_physics.js` (each tooth, bending, chatter, chip temperature) and `sim_heat.js` (heat in the work, shaders or processor). They are estimates for the picture: miniOS gets only the load on the motors from them. Reading anything back from the graphics card stops the page until the card has drawn all it was given, fence or not: do it rarely, and only through `cardBusy` in `sim.js`, which also keeps the card at most two pictures behind. The room (`ROOM` in `sim_shop.js`) is closed, so that something lies behind every pixel; `SimShop.inside` keeps the camera in it. Numbers in a `HalfFloatType` target end at 65504: more is infinite on some cards and shows as black blocks.
- Machine M-codes: `machine/mcodes.cpp`, built-in ones plus `/system/machine/mcodes.tsv` from the card. Each names a signal, what it does and what it waits for; a timeout is an alarm.
- Drive commands: the cyclic frame rewrites the controlword and target every 250 µs, so an SDO write to 0x6040 does not last. Change `cia402::Drive` instead. While `Drive::homing` is set the master owns the drive's mode and target and motion only follows (`Master::service_homing`). Back-to-back `send_sdo_download` calls can be lost on a real drive; use the tracked form when the value matters.
- Lock discipline: use `ScopedISRLock` inside IRQ context, `ScopedLock` elsewhere. Any lock that IRQ-context code can take must be taken as `ScopedISRLock` everywhere, or a same-core holder deadlocks the IRQ (see `placement::Service`, `fs::vfs`). The CLI `trace` command dumps `trace::g_trace_manager`.
- License header (`SPDX-License-Identifier: MIT OR Apache-2.0`) goes at the top of every new source/header.

## Build artifacts and disk space

Disk space is short. On 2026-10-31 C: had 43.5 GB free, and the projects under `C:\projects` held about 450 GB. A session checks this repository for output it can remove when it starts, and again before it finishes a task that built or ran something. It looks at:
- build and output folders, temporary files, and anything `git status --ignored --short` lists;
- worktrees: remove one with `git worktree remove` once its branch is merged or dropped.

Remove only what can be rebuilt or is no longer needed. Never remove another session's work in progress, an uncommitted change, or results kept as evidence. If you are unsure, list the folders with their sizes and ask the lead. Say what you found and what you removed, with sizes. Files inside WSL count too, because WSL's disk image on C: grows but never shrinks by itself.

Here, build output is under `build/riscv64/`.
