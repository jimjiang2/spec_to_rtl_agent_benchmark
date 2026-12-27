# ============================================================================
# Cocotb Simulation Makefile for VCS
# ============================================================================

# Testcase name - must match Python filename
tc ?= test_sanity

# Simulator
SIM ?= vcs

# Random seed
seed ?= 312

# Waveform generation (1=on, 0=off)
WAVE ?= 0

# Coverage enable (1=on, 0=off)
COV ?= 0

# ============================================================================
# Directories
# ============================================================================
PWD = $(shell pwd)
SIM_BUILD_DIR = $(PWD)/sim_builds/sim_build_$(tc)_$(seed)

# ============================================================================
# RTL Sources - MODIFY THESE
# ============================================================================
VERILOG_SOURCES = $(PWD)/../counter_8bit.v

# ============================================================================
# Testbench Sources
# ============================================================================
VERILOG_SOURCES += $(PWD)/tb/harness.sv

# ============================================================================
# Cocotb Configuration
# ============================================================================
TOPLEVEL_LANG = verilog
TOPLEVEL = harness
MODULE = testcase.$(tc)

# Python path for testcase import
PYTHONPATH := $(PWD):$(PYTHONPATH)
export PYTHONPATH

# Pass make seed to randomised testcases
export RANDOM_SEED = $(seed)

# ============================================================================
# VCS Options
# ============================================================================
# NOTE: Do NOT add VPI options here - cocotb Makefile handles it automatically
VCS_COM_ARGS += -full64 -LDFLAGS -Wl,--no-as-needed -sverilog -debug_access+all -kdb -lca
VCS_COM_ARGS += -timescale=1ns/1ps

# Waveform options
ifeq ($(WAVE),1)
    VCS_COM_ARGS += +define+WAVE_DUMP
    SIM_ARGS += +WAVE_DUMP
endif

# Coverage options
ifeq ($(COV),1)
    VCS_COM_ARGS += -cm line+cond+fsm+tgl+branch
    SIM_ARGS += -cm line+cond+fsm+tgl+branch
endif

# ============================================================================
# Targets
# ============================================================================
.PHONY: all clean clean_all clean_tc view_log verdi

all: sim

# Run simulation
sim:
	@mkdir -p $(SIM_BUILD_DIR)
	@echo "========================================"
	@echo "Running simulation: $(tc)"
	@echo "Seed: $(seed)"
	@echo "Waveform: $(WAVE)"
	@echo "Coverage: $(COV)"
	@echo "========================================"
	@echo "Logging output to: $(SIM_BUILD_DIR)/sim.log"
	cd $(SIM_BUILD_DIR) && \
	VERILOG_SOURCES="$(VERILOG_SOURCES)" \
	TOPLEVEL=$(TOPLEVEL) \
	MODULE=$(MODULE) \
	make -f $(shell cocotb-config --makefiles)/Makefile.sim SIM=$(SIM) \
		COMPILE_ARGS="$(VCS_COM_ARGS)" \
		SIM_ARGS="$(SIM_ARGS)" \
		PLUSARGS="+ntb_random_seed=$(seed)" 2>&1 | tee $(SIM_BUILD_DIR)/sim.log
	@echo "========================================"
	@echo "Simulation complete. Log saved to: $(SIM_BUILD_DIR)/sim.log"
	@echo "========================================"

# Clean current testcase build
clean_tc:
	rm -rf $(SIM_BUILD_DIR)

# Clean all simulation builds
clean_all:
	rm -rf $(PWD)/sim_builds

# Clean everything (alias)
clean: clean_all

# View simulation log
view_log:
	@cat $(SIM_BUILD_DIR)/sim.log 2>/dev/null || echo "Log not found. Run simulation first."

# Open Verdi to view waveform
verdi:
	cd $(SIM_BUILD_DIR) && verdi -dbdir sim_build/simv.daidir -ssf wave.fsdb -top harness &

# Help
help:
	@echo "========================================"
	@echo "Cocotb Simulation Makefile"
	@echo "========================================"
	@echo "Usage: make tc=<testcase> [options]"
	@echo ""
	@echo "Parameters:"
	@echo "  tc=<name>      Testcase name (default: test_sanity)"
	@echo "  seed=<num>     Random seed (default: 312)"
	@echo "  WAVE=1         Enable waveform dump"
	@echo "  COV=1          Enable coverage"
	@echo ""
	@echo "Targets:"
	@echo "  make sim       Run simulation (default)"
	@echo "  make clean_tc  Clean current testcase build"
	@echo "  make clean_all Clean all builds"
	@echo "  make view_log  View simulation log"
	@echo "  make verdi     Open Verdi waveform viewer"
	@echo "========================================"
