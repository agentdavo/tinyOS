# Hardware Port Checklist (RISC-V 64-bit / FPGA)

A practical guide for taking miniOS off QEMU `virt` and onto a real **RISC-V 64-bit (`rv64gcbv_zvl128b`, `VLEN=128`) FPGA softcore or RV64 SBC**. Today CI exercises the kernel against `qemu-system-riscv64 -M virt -cpu rv64,b=true,v=true,vlen=128 -smp 4 -bios none`. This document describes what a board/SoC bring-up integrator has to change, what they get for free, and what to verify at each step.

## 1. Audience and outcome

This guide is for an integrator with RTL/SoC or kernel bring-up experience running miniOS directly in RISC-V **M-mode** (no OpenSBI or Linux underneath). "Ported" means, concretely:

1. The kernel boots from reset or bootloader, prints its banner over the board's UART, and reaches `miniOS CLI ready. Type 'help'.`.
2. All `MAX_CORES` (default 4 — `core.hpp`) come up via the spin-table and execute under the shared EDF scheduler.
3. The operator HMI renders to the board's display (HDMI, LVDS, parallel-LCD, MIPI-DSI — whatever linear framebuffer the SoC exposes).
4. At least one EtherCAT master is bound to a physical Ethernet MAC (`FAKE_SLAVE=0`) and the `[ec0] cycle=250us` banner appears.
5. A jog command from the CLI moves a real servo through CSP without tripping the deadline-fault safety latch.

If you reach step 5 with a 30-minute soak, the port is real.

## 2. Target core & SoC criteria

**Mandatory**

- **RV64GCBV (`VLEN=128`)** (M-mode + G + C + B (`Zba/Zbb/Zbs`) + V 1.0 `Zvl128b`). The Makefile compiles with `-march=rv64gcbv_zvl128b -mabi=lp64d -mcmodel=medany -mrvv-vector-bits=zvl` (or `RVV=0` for scalar `rv64gcb`) and verifies zero `libgcc.a` dependencies.
- **CLINT + PLIC** (SiFive-compatible `mtime`/`mtimecmp`/`msip` and PLIC priority/enable/claim registers).
- **≥ 4 harts** (`MAX_CORES = 4` in `core.hpp`). Fewer harts work by lowering `MAX_CORES` and adjusting `devices/embedded_placement.tsv`, though isolating `motion` (hart 1) and EtherCAT masters (harts 2/3) on dedicated tickless harts gives the cleanest jitter profile.
- **≥ 128 MB RAM**. `hal/riscv64/linker.ld` reserves a 128 MB region at `0x80000000`.
- **Standard FDT (optional but helpful)**. Boot reads `/cpus/timebase-frequency` and `pci-host-ecam-generic` from `a1` when present, falling back cleanly to compile-time constants when absent.

**Strongly recommended**

- **Two deterministic Ethernet MACs**: one for HMI/management (`eth0`) and one for real-time EtherCAT (`eth1`; optional second bus `eth2`). FPGA designs can map an AXI Ethernet / LiteEth / GMAC / PCIe e1000 directly into MMIO with zero-copy ring descriptors.
- **Linear RGB(A) framebuffer** (HDMI / DisplayPort / RGB-parallel scanout DMA). The operator UI renders directly into `Framebuffer::data()`.
- **SD / eMMC / QSPI flash** for `sdcard.img` / FAT32 (`setup.cfg`, machine TSVs, G-code programs up to 1024 MB each). Format the card as FAT32 **without a partition table**: miniOS does not read one yet.

## 3. What is QEMU-specific today and must change

| Concern | Where it lives | What changes |
|---|---|---|
| UART base `0x10000000` (NS16550A) | `hal/riscv64/hal_qemu_rv64.hpp` | Update `UART_BASE` to your SoC's 16550 base, or replace `UARTDriver::putc/getc/try_getc` for AXI UARTLite / LiteUART. |
| CLINT `0x02000000` & PLIC `0x0C000000` | `hal/riscv64/hal_qemu_rv64.hpp` | Match your FPGA memory map (`CLINT_BASE`, `PLIC_BASE`, and `plic_ctx(hart)` — QEMU uses `hart * 2` for M+S contexts; M-only FPGA PLICs may use `hart`). |
| Timebase fallback `10 MHz` | `TIMEBASE_HZ` in `hal_qemu_rv64.hpp` | Pass `/cpus/timebase-frequency` in the FDT (`a1`) or update `TIMEBASE_HZ` to match your FPGA `mtime` oscillator. |
| virtio-mmio bus at `0x10001000` (8 slots, stride `0x1000`) | `hal/riscv64/hal_qemu_rv64.hpp` | Does not exist on FPGA/silicon. Replace virtio-net/gpu/blk/input with native MAC, display DMA, SD/eMMC, and touch/HID drivers. |
| Net via virtio-net (+ PCIe e1000) | `PlatformQEMUVirtRV64::discover_virtio_nets` | Add a native MAC driver under `hal/shared/<mac>.cpp` implementing `kernel::hal::net::NetworkDriverOps` (`hal.hpp`). `hal/shared/e1000.cpp` is the reference template. |
| FAT32 root from virtio-blk | `init_block_device()` in `hal_qemu_rv64.cpp` | Implement `fs::BlockReader` over SDHCI / SPI-SD / AXI QSPI. |
| RAM origin `0x80000000` | `hal/riscv64/linker.ld` | Match your FPGA DDR base address. |
| Cache maintenance (`fence iorw, iorw`) | `MemoryOps::flush/invalidate_cache_range` | If your FPGA core has non-coherent DMA masters, emit `cbo.clean`/`cbo.inval` (Zicbom) or configure uncached DMA memory attributes via PMA/PMP. |
| `FAKE_SLAVE=1` default | `Makefile` | Build production FPGA images with `make FAKE_SLAVE=0`. |

## 4. What is real-hardware-ready today

- **SMP EDF scheduler** (`core.cpp`), priority-inheriting `Spinlock`, `ScopedISRLock`, deferred `ZOMBIE` teardown, and eager FP register context switching (`cpu_rv64.S`, verified by `test fp`).
- **Tickless dedicated RT harts**: harts hosting only `motion` or `ec_*` park `mtimecmp = ~0ULL` and wake exclusively on `wait_until_ns()` deadlines.
- **EtherCAT master & DC SYNC0**: 250/500 µs cyclic LRW, ESM walk, SDO expedited/segmented mailbox, ETG.1000 `0x0910`/`0x092C` FRMW reference-clock PI servo for physical NICs, deadline-fault → QuickStop latch.
- **Motion, G-code & 5-axis TCP**: S-curve trajectory generator, look-ahead, CiA-402 FSA, `default-5axis` kinematics, TSV macros/ladder, probing, and 2-tier calibration.
- **Operator HMI & 3D GLES1**: renders into any linear RGBA framebuffer; bring up display scanout and point `DisplayOps` at it.
- **ESI device DB & TSV runtime**: pure data + scheduler-thread code with zero QEMU dependencies.

## 5. Step-by-step bring-up checklist

1. **Build the production RV64 image.** Run `make FAKE_SLAVE=0 -j8` (override `CPU_FLAGS` in `Makefile` if your FPGA core supports additional extensions). *Verify:* `riscv64-linux-gnu-readelf -h build/riscv64/miniOS_kernel_riscv64.elf` shows `RISC-V` / `0x80000000` and `build/riscv64/miniOS_kernel_riscv64.elf.map` has no unexpected `libgcc.a` entries.
2. **Match DDR load address.** Adjust `RAM` origin in `hal/riscv64/linker.ld` if your FPGA DDR is not at `0x80000000`.
3. **Load ELF or flat binary.** Load via JTAG/OpenOCD, FSBL, or U-Boot (`riscv64-linux-gnu-objcopy -O binary` for raw load). Pass optional FDT pointer in `a1` (or `0` to use compile-time constants).
4. **Verify early UART.** Point `UART_BASE` in `hal/riscv64/hal_qemu_rv64.hpp` and `freestanding_stubs.cpp` at your UART. *Verify:* `[miniOS rv64] hart 0 up` appears over serial.
5. **Verify CLINT `mtime` & `TIMEBASE_HZ`.** Confirm `[miniOS rv64] timer init @ <N> MHz` matches your FPGA timer clock.
6. **Verify PLIC context indexing.** Check `plic_ctx(hart)` in `hal_qemu_rv64.cpp` (`hart * 2` if your PLIC has M+S contexts, `hart` if M-mode only). *Verify:* scheduler ticks advance on hart 0 and `test fp` passes.
7. **Verify SMP spin-table release.** All secondary harts enter `_start`, spin on `g_secondary_entry[mhartid]`, and join the scheduler once hart 0 writes `&hart_main`. *Verify:* no `secondary ready timeout` message in boot log, and `top` shows all 4 harts online.
8. **Verify cache coherency for DMA.** If DMA buffers are cached without hardware coherency, wire `MemoryOps::flush_cache_range` / `invalidate_cache_range` to Zicbom or uncached PMA windows.
9. **Bring up physical Ethernet (`eth0`, `eth1`).** Implement `kernel::hal::net::NetworkDriverOps` in `hal/shared/<mac>.cpp` and wire into `PlatformQEMUVirtRV64::get_net_ops`. *Verify:* `eth0` responds to ARP/UDP HMI probes (`scripts/hmi_udp_probe.py`).
10. **Connect EtherCAT slaves on `eth1`.** Boot with `FAKE_SLAVE=0`. *Verify:* `[ec0] cycle=250us` appears, `ec` reaches `OP` with `wkc_err=0`, and DC FRMW PI servo locks on physical slaves.
11. **Bring up persistent storage.** Bind your SD/eMMC/flash controller to `fs::BlockReader`. *Verify:* FAT32 mounts cleanly and `setup_save` / `setup_load` persists across reset.
12. **Bring up display scanout.** Wire `DisplayOps` to your FPGA framebuffer DMA. *Verify:* splash screen and TSV operator UI render cleanly on the panel.
13. **Verify input.** Connect touch controller, PS/2, or USB HID (`xhci`) to `InputOps`. *Verify:* page navigation and soft keys respond cleanly.
14. **Run built-in self-tests.** From CLI run `test fp`, `test kin`, `test cnc`, `test ui`, `test mem`. *Verify:* 0 failures.
15. **30-minute real-hardware soak.** Run continuous 250 µs or 500 µs CSP motion against real drives. *Verify:* `ec_hist` p99 stays well under 500 µs and deadline-fault count stays 0.

## 6. Known QEMU compromises to watch on hardware

- **Cycle-time CI gate**: QEMU TCG has wide host-scheduling variance (CI gates p99 ≤ 5000 µs). An RV64 FPGA core with dedicated tickless RT harts should achieve deterministic sub-100 µs jitter; tighten your production threshold accordingly.
- **DC-Sync FRMW PI servo**: physical NICs exercise the ETG.1000 `0x0910`/`0x092C` FRMW reference-clock loop for the first time on real slaves — verify `ec_dc` drift and consecutive-miss thresholds on your topology.
- **Vendor PDO sizes**: verify real drive ESI XML records against `devices/` TSV overrides.
- **Drive scale**: set `units_per_rev` for every servo in the topology TSV: 10,000 for each mm or degree the axis moves per motor turn (50000 for a 5 mm pitch screw). If one turn is no whole number of units, give the units of several turns and say how many: `units_per_rev=300000 per_turns=7`; a rounded value would let the axis creep. The emulated drives on RV64 count 1:1, so a missing value only shows on real hardware, as an axis that moves about 1/100 of the distance.
- **Vertical axis brake**: wire it to the drive's own brake output, and set the drive's delay-disable time (0x2170) longer than the brake takes to close. miniOS does not write that object. Test with the axis supported: E-stop, drive fault and power cut must each hold the load.
- **Two-motor axis**: set `gantry=` and `max_skew=` on the second motor, check that both motors turn the same way *before* coupling them to the bridge, and square the bridge by hand first. Homing such an axis is not supported yet.

## 7. Production deployment items

- **SIL-rated safety chain** (Safety-over-EtherCAT / hardware E-stop contactor drop-out independent of the application master).
- **Hardware watchdog** wired to `WatchdogOps` so a stalled cycle trips safe outputs.
- **Field-replaceable storage** (USB stick backup/restore in addition to SD/eMMC).
- **Multi-language HMI string tables** and field servo-tuning/Bode plots if required by your machine.

## Physical EtherCAT plan for the rotary axes

The [embedded topology](devices/embedded_topology.tsv) and [signal map](devices/embedded_signals.tsv)
are a proposed discovery order for the physical build with `FAKE_SLAVE=0`.
No live bus inventory was available. Compare station identities, serials,
axis ownership, polarity and every I/O point with the installed machine
before commissioning. The X scale is separate from the rotary terminal.

| Master | Zero-based slave | Device or function | Motion axis |
|---|---:|---|---|
| ec0 | 0–4 | Coupler, DI, DO, AI and existing X scale | X scale 0 |
| ec0 | 5 | EL5042 CH1, RESOLUTE BiSS-C, Ø255 RESA30 | C 4 |
| ec0 | 5 | Same EL5042 CH2, RESOLUTE BiSS-C, Ø75 RESA30 | S 16 |
| ec0 | 6–8 | X, Y and Z servos | 0, 1, 2 |
| ec0 | 9 | A tilt, one drive for the two aligned motors | 3 |
| ec0 | 10 | C direct-drive turning table | 4 |
| ec0 | 11 | S main spindle, formerly labelled C on ec1 | 16 |
| ec0 | 12 | Y2, right side of the gantry, coupled to Y1 | 5 |
| ec0 | 13 | 28-pocket magazine chain | 6 |
| ec0 | 14 | Tool exchange arm | 7 |
| ec0 | 15, 16 | Reserved handwheel and safety signal placeholders | none |
| ec1 | 0 | Auxiliary tool spindle B | 17 |

**Do not apply the old signal file to this bus.** XYZ shifted by one slot,
S moved from ec1 slot 0, and B moved from ec1 slot 1. The handwheel and
safety placeholders moved from slots 12 and 13 to 15 and 16. They do not
provide a working safety circuit. Verify the actual safety chain independently
with drives inhibited. These changes do not establish the installed A/C/S
drive types, ratings, encoder directions or mechanical limits. Each drive
needs its own supported identity, scaling, CSP mapping, torque feedback
and DC capability. Never substitute an XYZ drive profile for a torque motor.

### Gantry and magazine drives

Keep the signal and topology files together. The previous handwheel slot now
belongs to Y2 and the previous safety slot belongs to the magazine chain.
Verify the actual input terminal and polarity before commissioning. Never
use a motor's PDO bytes as an input for the handwheel or safety circuit.

* Left Y1 (slot 7) and right Y2 (slot 12) are a 1:1 pair on channel 0.
  Both use 50,000 motion units per motor turn (5 mm screw lead). The gantry
  skew limit is 3,000 units (0.30 mm). Verify the feedback direction,
  reference and squareness of both sides with the bridge stationary. Y2 has
  no independent G28 destination. The group cannot enter SafeOp if the
  configured gantry pairing, scale or skew setting disagrees with the link.
* Chain axis 6 uses 300,000 units per seven motor turns, exactly three
  motor turns per pocket and 84 per loop. Arm axis 7 uses 180,000 units per
  motor turn, or 20 motor turns per full revolution. Both are auxiliary
  servo axes without independent G28 destinations.
* These are drive bindings. The physical tool pods are still the legacy
  configuration. No automatic magazine exchange has been commissioned.
  Establish the pocket reference, arm park and swap positions, transfer
  clearances, interlocks and real clamp, pot, door and arm feedback before
  enabling automatic changes. The browser's simulated inventory, actuator
  outputs and sensor states are excluded from the physical configuration.

### Timing checks

* The controller and ec0 run at 250 µs (4 kHz). Both readheads use one
  terminal, with zero multiturn bits and 26 single-turn bits. The master
  checks the two Standard TxPDO assignments 0x1A00 then 0x1A01 and consumes
  two 10-byte status/position records per frame. Check the 5 V supply and
  wiring with the devices disconnected before powering the readheads.
  The controller does not select the encoder supply voltage.
* The EL5042 minimum depends on the selected channels, clock and data length.
  After setting the widths the master requests recalculation with 0x1C33:08
  and reads 0x1C33:05 and :06 in nanoseconds. See
  [Beckhoff cycle time](https://infosys.beckhoff.com/content/1033/el5042/12438106123.html)
  and [BiSS-C parameters](https://infosys.beckhoff.com/content/1033/el5042/12438472075.html).
  The drive checks use 0x1C32:05 and :06 alongside 0x60C2 readback.
* For the group, missing or zero timing values, a minimum above 250 µs,
  a calc/copy time above half the period or an incomplete SYNC0 setup
  keep the SafeOp gate closed. The common SYNC0 phase is the largest
  accepted calc/copy time plus 10 µs, relative to the DC cycle boundary.
  This scheduling allowance cannot establish actual cable delay or sample skew.
* Record the startup timing lines for every participant. Check `ec_slaves`
  and `ec` against the planned order, expected WKC, DC samples, drift,
  missed cycles and sync trips under representative traffic. Measure
  actual input latch skew and drive following error with timestamped traces.
  Confirm fresh same-frame C/S readings, sense and scaling before any
  powered process test. [Physical hobbing](machines/HOBBING.md) remains inhibited.

The following host check exercises the production TSV parser, mock CoE replies,
DC controller and paired encoder processing. It uses synthetic clock drift
and backlash-free angles. It cannot measure actual network timing.

```sh
g++ -std=c++20 -O2 -I. tests/rotary_bus.cpp machine/machine_topology.cpp config/tsv.cpp -o /tmp/rotary_bus
/tmp/rotary_bus
```
