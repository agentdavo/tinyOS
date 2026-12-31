# miniOS

**A CNC machine controller that boots straight onto the hardware, with no Linux underneath.**

miniOS is a small real-time operating system and a complete CNC control in one
program. It runs G-code, moves the axes, talks to the servo drives over
EtherCAT, and draws its own touchscreen interface. It is written in C++20 for
64-bit RISC-V, aimed at FPGA-based machine controllers, and you can try the
whole thing in an emulator without any hardware.

<p align="center">
  <a href="https://agentdavo.github.io/tinyOS/ui/"><img src="https://agentdavo.github.io/tinyOS/ui/screenshots/dashboard.png" width="45%" alt="Dashboard page: positions for five axes, cycle buttons and a large E-stop"></a>
  &nbsp;
  <a href="https://agentdavo.github.io/tinyOS/ui/"><img src="https://agentdavo.github.io/tinyOS/ui/screenshots/machine_view.png" width="45%" alt="Machine view page: a live 3D model of a five-axis milling machine"></a>
</p>
<p align="center">
  <em>The dashboard and the live 3D machine view, captured from the running system.<br>
  See every screen in the <a href="https://agentdavo.github.io/tinyOS/ui/">gallery</a>.</em>
</p>

The red alarms in the screenshots are expected. An emulator can't keep up with
the drive network's strict timing, so miniOS reports a fault, as it should.

> [!WARNING]
> **miniOS is a development project, not a certified safety system.** Automated
> testing runs entirely in an emulator with a simulated drive. Before you
> connect a real machine, fit a hardware E-stop that doesn't depend on this
> software, set up the brakes in the drives themselves, and test each axis
> unloaded.

## What it can do

- **Run G-code.** Straight and circular moves, work offsets, tool lengths,
  drilling cycles, and five-axis moves that keep the tool tip on the path. You
  can restart a program at any line: miniOS works out what every code before it
  did, shows you, and brings the machine to that state first.
- **Control motion smoothly.** Up to 32 axes in two independent groups, such as
  the mill and lathe sides of a mill-turn. It looks ahead through the program,
  and HOLD slows every axis together so the tool stays on its path.
- **Talk to industrial drives.** It has its own EtherCAT master, which updates
  the drives every 250 µs. Teknic ClearPath-EC servos and a range of Beckhoff
  I/O and encoder modules are already described.
- **Give the operator a proper screen.** Jogging, homing, probing, offsets,
  tool changes, alarms and a live 3D view, all drawn by miniOS itself.
- **Adapt without recompiling.** Machine geometry and screens are plain text
  files loaded from the SD card. Macros, interlocks and wiring are text files
  too, built into the kernel.

## Try it

You need Linux, or WSL on Windows, with GCC 15. Ubuntu 26.04 has everything:

```bash
sudo apt install build-essential python3 \
    gcc-riscv64-linux-gnu g++-riscv64-linux-gnu binutils-riscv64-linux-gnu \
    qemu-system-riscv
```

Build it and start it in the emulator:

```bash
git clone https://github.com/agentdavo/tinyOS.git
cd tinyOS
make -j$(nproc)
make run
```

After a few seconds you get a `miniOS>` prompt. Some commands to start with:

| Command | What it does |
| --- | --- |
| `help` | Lists every command |
| `status` | Shows the drives, axes and motion state |
| `test all` | Runs the built-in tests |
| `ec` | Shows the state of the drive network |

Press <kbd>Ctrl</kbd>+<kbd>A</kbd>, then <kbd>X</kbd>, to quit.

To see and click the touchscreen as well:

```bash
bash scripts/qemu_run.sh riscv64 --gui
```

**Drives stay off after power-up.** Press RESET on the screen to switch them on.
Until then, miniOS refuses to move them.

### Or run a machine in your browser

**[Open the simulator](https://agentdavo.github.io/tinyOS/machines/sim.html)**, press
RESET, then START. The same kernel, compiled to WebAssembly, runs a simulated
five-axis mill-turn machine: nine emulated servo drives, turning ballscrews, brakes on Z
and A, a chain of 28 tools that it changes with an arm and measures in a laser beam, a radio
probe for the workpiece, and a working touchscreen. It mills, turns, cuts gears by power
skiving, and finds the errors of its own axes with a ball on the table. It fits a phone too.
To build it yourself:

```bash
sudo apt install clang lld
make wasm
python3 -m http.server 8765 -d machines
```

Then open http://localhost:8765/sim.html.
[How it works](hal/wasm/README.md).

The machine's frame is a design of its own, welded from laser-cut plate. Its
**[parts page](https://agentdavo.github.io/tinyOS/machines/frame.html)** pulls it apart on screen
and has the parts list and the flat patterns. The
**[spindle](https://agentdavo.github.io/tinyOS/machines/spindle.html)** is shown cut open.
[What the stress model says](machines/STRUCTURE.md).

## Design your own machine and screens

These tools run in your browser, with nothing to install:

- **[Screen editor](https://agentdavo.github.io/tinyOS/editor/)**: drag and drop
  buttons, readouts and sliders to change the operator pages.
- **[Machine editor](https://agentdavo.github.io/tinyOS/machines/)**: build a 3D
  model of your machine and set how its axes move.

Both save plain text files with tab-separated columns. These are the main ones:

| To change | Edit |
| --- | --- |
| Operator screens | `devices/embedded_ui.tsv` |
| Machine geometry | `machines/kinematic_*.tsv` |
| Which drive moves which axis | `devices/embedded_topology.tsv` |
| Names for inputs and outputs | `devices/embedded_signals.tsv` |
| Macros (M300 to M399) | `devices/embedded_macros.tsv` |
| Other M-codes of your machine | `devices/embedded_mcodes.tsv` |
| Tools to choose from | `devices/embedded_tool_library.tsv` |
| Interlocks | `devices/embedded_ladder.tsv` |

After changing screens or machine geometry, run `python3 scripts/mkimg.py`. It
rebuilds the SD card image, which overrides the copies built into the kernel.

## How it works

miniOS runs on four processor cores and keeps the time-critical work apart from
everything else:

| Core | Job |
| --- | --- |
| 0 | Screen, command line, G-code and macros |
| 1 | Motion |
| 2 | First EtherCAT network |
| 3 | Second EtherCAT network, or the simulated drive |

A busy screen therefore can't hold up the axes. Finding your way around the code:

| Folder | Contents |
| --- | --- |
| `core.cpp`, `kernel/`, `hal/` | The operating system and hardware drivers |
| `ethercat/`, `devices/` | Drive network and device descriptions |
| `motion/`, `cnc/` | Motion control and G-code |
| `machine/`, `automation/` | Tooling, compensation, macros, interlocks and probing |
| `ui/`, `render/` | Touchscreen interface and 3D graphics |
| `hmi/`, `fs/` | Network access and file storage |

## Building for real hardware

The normal build includes a simulated drive. Leave it out for a real machine:

```bash
make FAKE_SLAVE=0      # real drives only
make RVV=0             # for processors without vector instructions
```

You can combine the two. Run `make clean` whenever you change these options.

The [hardware guide](./HARDWARE_PORT.md) covers what a
board needs, what to change and how to bring it up step by step.

## Find out more

- [Multi-channel motion](./motion/CHANNELS.md): running two programs in step
- [Machine models](./render/MACHINE_MODEL.md) and [machine files](./machines/README.md)
- [Screen editor reference](./tools/ui_editor/README.md): every widget, value and action
- [ClearPath-EC](./devices/clearpath_ec.md), [EK1100](./devices/ek1100_coupler.md)
  and [EL5042](./devices/el5042_biss.md) device notes
- [Developer notes](./CLAUDE.md): the rules to follow when changing the code

Run the same two QEMU checks as GitHub Actions from the repository root.

```sh
bash scripts/qemu_run.sh riscv64 600 --self-test
bash scripts/qemu_run.sh riscv64 90 --probe
```

The first command builds a separate fake-slave kernel in `build/selftest` and
runs `test all` once the CLI and bus configuration are ready. QEMU counts guest
instructions for time. Two in-memory Ethernet queues connect the master and
slave on separate harts. Both watchdogs stay enabled. The isolated `ec9` drive
test deliberately provokes a deadline trip and a cable fault. The stop suite
must finish without retries or missed cycles on the live masters.

The probe runs the regular build on the host clock with two VirtIO NICs and a
socket link. It checks OP and the working counter. CI also gates cycle p99.
Read `ec_hist` for misses where the worker started a full cycle late
(`late_release`) or elapsed work exceeded the cycle budget (`long_cycle`).
The remainder started late with too little time left. Host preemption can
affect all three counts. A latched watchdog can mask further timing failures
in the trip count. The `overrun_streaks` counter records each new run of
consecutive deadline misses that reaches the trip threshold, even while parked.

For a stricter wall-clock check, run
`bash scripts/qemu_run.sh riscv64 90 --probe-rt`. This requires the 250 µs
period, a sampled maximum below 250 µs, matching working counters, no WKC
errors, no missed deadlines and no watchdog trips. The regular probe warns
when this check fails. A dedicated EtherCAT core with a polling VirtIO NIC
actively waits between releases at 250 µs, consuming one core. Shared cores
keep yielding. The histogram times master work including preemption.
Add `--ec-hub` before `--probe-rt` to isolate host TCP overhead while retaining
both VirtIO devices and wall time. Validate frame round trips and drive
synchronisation on target hardware.

The project is called miniOS; only the repository is named `tinyOS`.

## License

You can use miniOS under either the [MIT license](./LICENSE) or the
[Apache License 2.0](./LICENSE-APACHE), whichever suits you.

The [libraries bundled with the machine editor](./machines/vendor/), Three.js and
JSZip, keep their own licenses.
