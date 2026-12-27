# SPDX-License-Identifier: MIT OR Apache-2.0
# miniOS — top-level Makefile (RISC-V 64-bit / rv64gcbv VLEN=128).
#
# Usage:
#   make                        # builds build/riscv64/miniOS_kernel_riscv64.elf
#   make run / make debug / make docs / make clean

TARGET ?= riscv64
BUILD_DIR := build
HAL_DIR := hal/$(TARGET)
OBJDIR  := $(BUILD_DIR)/$(TARGET)
ELF     := $(OBJDIR)/miniOS_kernel_$(TARGET).elf
MAP     := $(OBJDIR)/miniOS_kernel_$(TARGET).elf.map

# FAKE_SLAVE=1 (default): builds the in-kernel FakeIO slave on NIC 2,
# replacing ec_b on core 3. Define MINIOS_FAKE_SLAVE=1 in CFLAGS so
# core.cpp picks the alternate thread wiring and cli.cpp registers the
# `fake` / `fake_set` commands. Set FAKE_SLAVE=0 to disable and bring back
# the symmetric two-master layout.
FAKE_SLAVE ?= 1
# RVV=1 (default): enables RISC-V Vector 1.0 (RV64GCBV, VLEN=128, -mrvv-vector-bits=zvl)
# in compiler/assembler flags, kernel context switching, and QEMU CPU flags.
# Set RVV=0 for scalar-only rv64gcb builds.
RVV ?= 1
QEMU_EC_PORT ?= 20001

# Kernel-wide objects (platform-independent).
CORE_CPP = core.cpp hal.cpp util.cpp trace.cpp klog.cpp cli.cpp kernel_globals.cpp kernel/usb/usb.cpp \
           kernel/main.cpp \
           cpp_runtime_stubs.cpp freestanding_stubs.cpp \
           ethercat/master.cpp ethercat/frame.cpp ethercat/esm.cpp \
           ethercat/pdo.cpp ethercat/bus_config.cpp \
           motion/motion.cpp config/tsv.cpp \
           devices/device_db.cpp devices/embedded.cpp \
            diag/histogram.cpp diag/jitter.cpp diag/cpu_load.cpp \
ui/fb.cpp ui/splash.cpp ui/display.cpp ui/operator_api.cpp \
             ui/ui_builder_tsv.cpp ui/mcode_editor.cpp ui/tool_pages.cpp ui/gear_page.cpp ui/measure_page.cpp ui/axes_page.cpp ui/spindle_page.cpp machine/machine_registry.cpp machine/machine_topology.cpp machine/runtime_placement.cpp machine/motion_wiring.cpp machine/mcodes.cpp machine/toolchanger.cpp machine/toollife.cpp machine/spindlehealth.cpp machine/toolsetter.cpp machine/workprobe.cpp machine/kincal.cpp machine/spindlelock.cpp machine/toollibrary.cpp automation/macro_runtime.cpp automation/ladder_runtime.cpp automation/probe_runtime.cpp automation/signals.cpp machine/toolpods.cpp machine/pallet.cpp hmi/hmi_service.cpp \
              cnc/offsets.cpp cnc/programs.cpp cnc/program_stream.cpp cnc/interpreter.cpp cnc/gear.cpp cnc/mdi.cpp \
              cnc/setup.cpp cnc/jobs.cpp \
             render/gles1.cpp render/machine_model.cpp render/kinematic_model.cpp \
             render/obj_importer.cpp render/obj_registry.cpp render/stl_importer.cpp \
             fs/vfs.cpp fs/fat32.cpp fs/fs_fat32.cpp

# Binary blobs embedded via .incbin — built as a separate .S file so the raw
# TSV bytes get a predictable start/end symbol pair in .rodata.
CORE_S_EXTRA = devices/embedded_blob.S devices/embedded_ui.S devices/embedded_kinematics.S \
               devices/embedded_kinematic_obj.S devices/embedded_automation.S devices/embedded_signals.S \
               devices/embedded_topology.S devices/embedded_placement.S devices/embedded_hmi.S \
               devices/embedded_esi.S devices/embedded_machine_meshes.S

ifeq ($(FAKE_SLAVE),1)
    CORE_CPP += ethercat/fake_slave.cpp
endif

# Arch-neutral MMIO drivers under hal/shared/ — both arches link all of them.
HAL_SHARED_CPP = hal/shared/virtio_net.cpp hal/shared/virtio_gpu.cpp hal/shared/virtio_blk.cpp \
                 hal/shared/virtio_input.cpp hal/shared/e1000.cpp hal/shared/pci.cpp hal/shared/xhci.cpp \
                 hal/shared/netif.cpp hal/shared/tcp.cpp hal/shared/websocket.cpp hal/shared/soft_dma.cpp \
                 hal/shared/input_driver.cpp

# ----- riscv64 -----
ifeq ($(TARGET),riscv64)
    CROSS      = riscv64-linux-gnu-
ifeq ($(RVV),1)
    CPU_FLAGS  = -march=rv64gcbv_zvl128b -mabi=lp64d -mcmodel=medany -mrvv-vector-bits=zvl
    QEMU_CPU   = rv64,b=true,v=true,vlen=128
else
    CPU_FLAGS  = -march=rv64gcb -mabi=lp64d -mcmodel=medany
    QEMU_CPU   = rv64,b=true
endif
    CPU_S      = $(HAL_DIR)/cpu_rv64.S
    HAL_CPP    = $(HAL_DIR)/hal_qemu_rv64.cpp $(HAL_DIR)/rv64_stubs.cpp $(HAL_SHARED_CPP)
    LINKER     = $(HAL_DIR)/linker.ld
    # -fno-pic/-fno-pie stops the compiler from emitting GOT-indirect
    # address-of-symbol sequences. On a freestanding kernel nothing
    # populates the GOT at runtime, so `auipc+ld` from a zero slot would
    # jump to address 0 and hang silently.
    EXTRA_CF   = -fno-pic -fno-pie
    # -static -no-pie + --no-dynamic-linker force a fully-resolved
    # static ELF. Without them ld emits .dynamic/.rela.dyn and the
    # virtual-function tables in globals (e.g. g_platform_instance) get
    # left as runtime relocations that nothing ever applies, so the
    # vptr reads as zero and the first virtual call loads from 0x18.
    EXTRA_LDFLAGS = -static -no-pie \
                    -Wl,--no-dynamic-linker -Wl,--build-id=none
    QEMU_SYS   = qemu-system-riscv64
    # `virtio-mmio.force-legacy=false` makes QEMU expose transport version 2
    # on rv64 virt. Our shared virtio_net driver rejects legacy (v1) transports,
    # so without this flag the scanner finds the device MMIO window but init()
    # bails at the version check and `discover_virtio_net` returns 0.
    #
    # NIC layout: eth0 is the HMI/user-network NIC, while eth1/eth2 are a raw
    # L2 socket pair reserved for EtherCAT traffic. This matches the default
    # runtime placement profile:
    #   eth0 -> HMI on core0
    #   eth1 -> EtherCAT master A on core2
    #   eth2 -> EtherCAT master B or fake slave on core3
    QEMU_ARGS  = -M virt -cpu $(QEMU_CPU) -smp 4 -m 128M -bios none \
                 -global virtio-mmio.force-legacy=false \
                 -netdev user,id=n0 \
                 -device virtio-net-device,netdev=n0 \
                 -netdev socket,id=n1,listen=:$(QEMU_EC_PORT) \
                 -device virtio-net-device,netdev=n1 \
                 -netdev socket,id=n2,connect=127.0.0.1:$(QEMU_EC_PORT) \
                 -device virtio-net-device,netdev=n2 \
                 -device virtio-gpu-device \
                 -device virtio-keyboard-device \
                 -device virtio-tablet-device \
                 -drive if=none,file=sdcard.img,format=raw,id=miniosblk \
                 -device virtio-blk-device,drive=miniosblk
endif

ifndef CPU_S
    $(error Invalid TARGET: only 'riscv64' is supported)
endif

CC       = $(CROSS)g++
AS       = $(CROSS)gcc
LD       = $(CROSS)g++
OBJCOPY  = $(CROSS)objcopy
READELF  = $(CROSS)readelf

# DEBUG=1 builds with -O0 + symbols for gdb; DEBUG=0 builds with -O2 + LTO for
# real cycle-time measurement. Default: production (DEBUG=0).
DEBUG ?= 0
ifeq ($(DEBUG),1)
    OPT_FLAGS = -g -O0
else
    # -flto is tempting but the freestanding memset/memcpy stubs don't survive
    # cross-TU LTO unless explicitly preserved. Skip it; plain -O2 already
    # gets ~10× vs -O0 and the link is cleaner.
    OPT_FLAGS = -g -O2 -fno-plt
endif

CFLAGS  = $(OPT_FLAGS)
CFLAGS += -Wall -Wextra -fno-exceptions -fno-rtti -fno-PIE -Woverloaded-virtual
CFLAGS += -ffreestanding -ffunction-sections -fdata-sections
CFLAGS += -fno-stack-protector -fno-omit-frame-pointer
CFLAGS += -Wshadow -Wcast-align -Wdouble-promotion
CFLAGS += -std=c++20
CFLAGS += $(CPU_FLAGS) $(EXTRA_CF)
CFLAGS += -I. -I$(HAL_DIR)

# Surface MINIOS_FAKE_SLAVE and MINIOS_RVV to all TUs (always 0/1 so #if works).
CFLAGS += -DMINIOS_FAKE_SLAVE=$(FAKE_SLAVE) -DMINIOS_RVV=$(RVV)

# ENABLE_TRACE=0 boots with the trace manager disabled (trace.hpp's
# TRACE_DEFAULT_ENABLED). The code stays linked; this only flips the
# boot-time default.
ENABLE_TRACE ?= 1
CFLAGS += -DTRACE_DEFAULT_ENABLED=$(ENABLE_TRACE)

# Git hash stamped into the `version` CLI output. Falls back to
# "unknown" when git is unavailable (e.g. tarball build). The `+dirty`
# suffix flags uncommitted changes — useful when debugging what's on
# the metal vs what's on the branch.
GIT_HASH := $(shell (git -C "$(abspath $(dir $(lastword $(MAKEFILE_LIST))))" rev-parse --short HEAD 2>/dev/null || echo unknown) | tr -d '\n')
GIT_DIRTY := $(shell git -C "$(abspath $(dir $(lastword $(MAKEFILE_LIST))))" diff --quiet 2>/dev/null || echo +dirty)
CFLAGS += -DMINIOS_GIT_HASH=\"$(GIT_HASH)$(GIT_DIRTY)\"

# Header dependency tracking. Without -MMD/-MP, editing a header doesn't
# rebuild dependent .cpp files — adding a virtual to a class header in
# particular leaves stale .o files with mismatched vtable layouts. The
# kind of bug that ships clean builds but crashes incremental ones with
# elr=0 and no other clue. Generated .d files are included at the bottom
# of the Makefile so changes propagate.
CFLAGS += -MMD -MP

ASFLAGS = $(CPU_FLAGS) -DMINIOS_RVV=$(RVV) -g3

# $(CPU_FLAGS) at link time makes multilib toolchains (e.g. MSYS2's
# riscv64-unknown-elf-) pick the libgcc matching -march/-mabi rather than
# the default multilib.
LDFLAGS = $(OPT_FLAGS) $(CPU_FLAGS) -T $(LINKER) -nostartfiles -nostdlib \
          -Wl,--no-relax -Wl,-z,separate-code \
          -Wl,-z,now -Wl,-z,noexecstack \
          -Wl,--gc-sections \
          -Wl,--no-warn-rwx-segments $(EXTRA_LDFLAGS)
LIBS    = -Wl,--start-group -lgcc -Wl,--end-group

# Object list: cpu.S + HAL .cpp + kernel .cpps + extra .S. All flattened to top-level .o.
OBJ = $(addprefix $(OBJDIR)/,$(notdir $(CPU_S:.S=.o)) $(notdir $(HAL_CPP:.cpp=.o)) $(notdir $(CORE_CPP:.cpp=.o)) \
      $(notdir $(CORE_S_EXTRA:.S=.o)))

all: $(ELF)
	@echo "Built $(ELF)"

$(ELF): $(OBJ) $(LINKER)
	@echo "--- Linking $(ELF) ($(TARGET)) ---"
	$(LD) $(LDFLAGS) -Wl,-Map=$(MAP) -o $@ $(OBJ) $(LIBS)

# Pattern rules — match both hal/$arch/ sources and root sources.
$(OBJDIR):
	mkdir -p $(OBJDIR)

$(OBJDIR)/%.o: %.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: %.S | $(OBJDIR)
	$(AS) $(ASFLAGS) -x assembler-with-cpp -c -o $@ $<

$(OBJDIR)/%.o: $(HAL_DIR)/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: $(HAL_DIR)/%.S | $(OBJDIR)
	$(AS) $(ASFLAGS) -x assembler-with-cpp -c -o $@ $<

# Shared (arch-agnostic) HAL sources live under hal/shared/.
$(OBJDIR)/%.o: hal/shared/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: kernel/usb/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: hmi/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: machine/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: automation/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: ui/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/%.o: cnc/%.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJDIR)/virtio_blk.o: hal/shared/virtio_blk.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/fat32.o: fs/fat32.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/fs_fat32.o: fs/fs_fat32.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/virtio_net.o: hal/shared/virtio_net.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<

# Flattened-name rules for subsystems in subdirs (ethercat/, motion/, config/).
$(OBJDIR)/master.o: ethercat/master.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/frame.o: ethercat/frame.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/esm.o: ethercat/esm.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/embedded_ui.o: devices/embedded_ui.S devices/embedded_ui.tsv | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/embedded_automation.o: devices/embedded_automation.S \
                                  devices/embedded_macros.tsv \
                                  devices/embedded_ladder.tsv \
                                  devices/embedded_toolpods.tsv \
                                  devices/embedded_pallets.tsv \
                                  devices/embedded_jobs.tsv \
                                  devices/embedded_mcodes.tsv \
                                  devices/embedded_tool_library.tsv \
                                  | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/embedded_signals.o: devices/embedded_signals.S devices/embedded_signals.tsv | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/embedded_topology.o: devices/embedded_topology.S devices/embedded_topology.tsv | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/embedded_placement.o: devices/embedded_placement.S devices/embedded_placement.tsv | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/embedded_hmi.o: devices/embedded_hmi.S devices/embedded_hmi.tsv | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/pdo.o: ethercat/pdo.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/bus_config.o: ethercat/bus_config.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/fake_slave.o: ethercat/fake_slave.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/main.o: kernel/main.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/motion.o: motion/motion.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/tsv.o: config/tsv.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/device_db.o: devices/device_db.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/embedded.o: devices/embedded.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/histogram.o: diag/histogram.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/jitter.o: diag/jitter.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/cpu_load.o: diag/cpu_load.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/fb.o: ui/fb.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/display.o: ui/display.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/operator_api.o: ui/operator_api.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/offsets.o: cnc/offsets.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/programs.o: cnc/programs.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/gear.o: cnc/gear.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/interpreter.o: cnc/interpreter.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/mdi.o: cnc/mdi.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/setup.o: cnc/setup.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/splash.o: ui/splash.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/gles1.o: render/gles1.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/machine_model.o: render/machine_model.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/kinematic_model.o: render/kinematic_model.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/obj_importer.o: render/obj_importer.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/obj_registry.o: render/obj_registry.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/stl_importer.o: render/stl_importer.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OBJDIR)/vfs.o: fs/vfs.cpp | $(OBJDIR)
	$(CC) $(CFLAGS) -c -o $@ $<
# .incbin resolves paths relative to the assembler's include search paths
# (-I). The rule runs from the project root, so `devices/clearpath_ec.tsv`
# referenced inside embedded_blob.S resolves directly.
$(OBJDIR)/embedded_blob.o: devices/embedded_blob.S \
                            devices/clearpath_ec.tsv \
                            devices/beckhoff_ek.tsv \
                            devices/el5042_biss.tsv \
                            devices/el1809_din.tsv \
                            devices/el2809_dout.tsv \
                            devices/el3162_ain.tsv \
                            devices/el7201_9014_servo.tsv \
                            devices/el7211_9014_servo.tsv \
                            devices/el7221_9014_servo.tsv \
                            | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/embedded_kinematics.o: devices/embedded_kinematics.S machines/kinematic_mill3.tsv machines/kinematic_mill5.tsv machines/kinematic_millturn.tsv machines/kinematic_default_5axis.tsv | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
# Template meshes: devices/embedded_machine_meshes.S is generated by
# scripts/gen_machines.py and .incbins every machines/{mill3,mill5,millturn}_*.obj.
$(OBJDIR)/embedded_machine_meshes.o: devices/embedded_machine_meshes.S $(wildcard machines/mill3_*.obj machines/mill5_*.obj machines/millturn_*.obj) | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<
$(OBJDIR)/embedded_kinematic_obj.o: devices/embedded_kinematic_obj.S devices/demo_box.obj devices/demo_part.stl | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<

# Phase B ESI device blob — regenerated from ethercat/esi/*.xml by the
# stdlib-only python tool. The .incbin in devices/embedded_esi.S resolves
# this path relative to the project root, matching the other embedded_*.S
# rules above. The XML filename list is *not* a Make prerequisite because
# vendor filenames contain spaces (Make can't represent those in deps);
# the rule re-runs whenever the python source changes, and the user can
# `touch tools/esi_to_blob.py` to force a regenerate after editing XML.
ESI_PAYLOAD := $(BUILD_DIR)/esi_payload.bin

$(ESI_PAYLOAD): tools/esi_to_blob.py
	@mkdir -p $(BUILD_DIR)
	python3 tools/esi_to_blob.py --xml-dir ethercat/esi --output $@

$(OBJDIR)/embedded_esi.o: devices/embedded_esi.S $(ESI_PAYLOAD) | $(OBJDIR)
	$(AS) $(ASFLAGS) -I. -x assembler-with-cpp -c -o $@ $<

clean:
	rm -rf $(BUILD_DIR) miniOS_kernel_*.elf miniOS_kernel_*.elf.map serial_core0.log

run: $(ELF)
	$(QEMU_SYS) $(QEMU_ARGS) -nographic -kernel $(ELF)

GDB ?= gdb-multiarch

debug: $(ELF)
	@command -v $(GDB) >/dev/null || { echo "$(GDB) not found: install gdb-multiarch, or set GDB="; exit 1; }
	@echo "Kernel output goes to serial_core0.log"
	@# setsid: Ctrl+C in gdb must pause the kernel, not stop QEMU.
	@setsid $(QEMU_SYS) $(QEMU_ARGS) -display none -monitor none -serial file:serial_core0.log \
	    -kernel $(ELF) -S -gdb tcp:127.0.0.1:1234 & \
	qemu=$$!; trap 'kill $$qemu 2>/dev/null' EXIT; trap : INT; sleep 1; \
	$(GDB) $(ELF) -x gdb_init.gdb

docs:
	doxygen Doxyfile

# The same kernel for the browser: build/wasm/miniOS.wasm, copied next to the
# machine page that loads it (machines/sim.html). See hal/wasm/README.md.
wasm: $(ESI_PAYLOAD)
	$(MAKE) -f hal/wasm/Makefile CORE_CPP="$(CORE_CPP)" CORE_S_EXTRA="$(CORE_S_EXTRA)" \
	    GIT_HASH="$(GIT_HASH)$(GIT_DIRTY)"
	cp build/wasm/miniOS.wasm machines/miniOS.wasm

.PHONY: all clean run debug docs wasm

# Pull in compiler-emitted .d files so header edits trigger the correct
# .cpp rebuilds. The -include (with leading dash) skips silently if the
# .d files don't exist yet (first build), and -MP in CFLAGS adds the
# phony "header doesn't exist anymore" rule that prevents make from
# erroring after a header is deleted.
-include $(OBJ:.o=.d)
