# SPDX-License-Identifier: MIT OR Apache-2.0
# Browser build: `make wasm` at the top of the repository runs this with the
# kernel's own source lists (CORE_CPP, CORE_S_EXTRA), so both builds link the
# same files. Needs clang and lld (apt install clang lld) and the C++ headers of
# the RV64 cross compiler; no Emscripten.

OBJDIR := build/wasm
OUT    := $(OBJDIR)/miniOS.wasm
CXX    := clang++
GCCINC := /usr/riscv64-linux-gnu/include/c++/15

SRC := $(CORE_CPP) hal/wasm/hal_wasm.cpp hal/wasm/sim.cpp \
       hal/shared/soft_dma.cpp hal/shared/netif.cpp hal/shared/tcp.cpp hal/shared/websocket.cpp
OBJ := $(patsubst %.cpp,$(OBJDIR)/%.o,$(SRC)) $(OBJDIR)/blobs.o

# The machine on miniOS's own screen: exported from the page's model with
# `node scripts/wasm_machine_obj.js`, in the places of the mill5 template.
MESHES := base y x z spindle b c arm chain
slot = $(if $(filter arm,$1),mill5_column,$(if $(filter chain,$1),mill3_column,mill5_$1))

# hal/wasm/include comes first: it stands in for the few C library headers the
# C++ ones ask for.
CXXFLAGS := --target=wasm32 -std=c++20 -O2 -g0 -ffreestanding -fno-exceptions -fno-rtti \
            -ffunction-sections -fdata-sections -mbulk-memory -msign-ext \
            -Wall -Wextra -Wno-unused-parameter -Wno-unused-private-field \
            -nostdinc++ -isystem hal/wasm/include -isystem $(GCCINC) \
            -isystem $(GCCINC)/riscv64-linux-gnu -I. \
            -DMINIOS_FAKE_SLAVE=1 -DMINIOS_TILT_AXIS=\"A\" -DTRACE_DEFAULT_ENABLED=0 -DMINIOS_GIT_HASH=\"$(GIT_HASH)\"

LDFLAGS := --no-entry --gc-sections --stack-first -z stack-size=1048576 \
           --fatal-warnings --export-memory -s

$(OUT): $(OBJ)
	wasm-ld $(LDFLAGS) -o $@ $^
	@ls -l $@

$(OBJDIR)/%.o: %.cpp $(OBJDIR)/flags
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP -c -o $@ $<

# Changes only when the flags do, so that nothing else rebuilds everything.
.PHONY: force
$(OBJDIR)/flags: force
	@mkdir -p $(OBJDIR)
	@printf '%s\n' '$(filter-out -DMINIOS_GIT_HASH=%,$(CXXFLAGS))' | cmp -s - $@ || \
	    printf '%s\n' '$(filter-out -DMINIOS_GIT_HASH=%,$(CXXFLAGS))' > $@

# The panel's screens, with the letter of this machine's tilting axis.
$(OBJDIR)/embedded_ui.tsv: devices/embedded_ui.tsv hal/wasm/ui.sed
	@mkdir -p $(OBJDIR)
	sed -f hal/wasm/ui.sed $< > $@

$(OBJDIR)/blobs.S: $(OBJDIR)/embedded_ui.tsv $(CORE_S_EXTRA) scripts/wasm_blobs.py hal/wasm/topology.tsv hal/wasm/signals.tsv hal/wasm/kinematic.tsv hal/wasm/toolpods.tsv hal/wasm/mcodes.tsv $(MESHES:%=hal/wasm/mesh/%.obj) build/esi_payload.bin
	@mkdir -p $(OBJDIR)
	python3 scripts/wasm_blobs.py $@ \
	    --replace embedded_ui.tsv=$(OBJDIR)/embedded_ui.tsv \
	    --replace embedded_topology.tsv=hal/wasm/topology.tsv \
	    --replace embedded_signals.tsv=hal/wasm/signals.tsv \
	    --replace kinematic_default_5axis.tsv=hal/wasm/kinematic.tsv \
	    --replace embedded_toolpods.tsv=hal/wasm/toolpods.tsv \
	    --replace embedded_mcodes.tsv=hal/wasm/mcodes.tsv \
	    $(foreach m,$(MESHES),--replace $(call slot,$(m)).obj=hal/wasm/mesh/$(m).obj) $(CORE_S_EXTRA)

$(OBJDIR)/blobs.o: $(OBJDIR)/blobs.S $(wildcard devices/*.tsv machines/*.tsv machines/*.obj machines/*.stl)
	$(CXX) --target=wasm32 -I. -c -o $@ $<

-include $(OBJ:.o=.d)
