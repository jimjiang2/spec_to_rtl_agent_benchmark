# ============================================================================
# Cocotb + VCS Simulation Makefile for 01_uart_ctrl (aligned with ref_rtl_verify_env_example)
# ============================================================================

tc ?= tb1_smoke
SIM ?= vcs
seed ?= 312
WAVE ?= 0

PWD = $(shell pwd)
REPO_ROOT = $(abspath $(PWD)/../../..)
SIM_BUILD_DIR = $(PWD)/sim_builds/sim_build_$(tc)_$(seed)

RTL_SOURCES ?= $(PWD)/../ref_rtl/uart_ctrl.sv
VERILOG_SOURCES = $(RTL_SOURCES) $(PWD)/tb_unused_placeholder
VERILOG_SOURCES := $(RTL_SOURCES) $(PWD)/harness.sv

TOPLEVEL_LANG = verilog
TOPLEVEL = harness
MODULE = testcase.$(tc)

PYTHONPATH := $(PWD):$(REPO_ROOT):$(PYTHONPATH)
export PYTHONPATH
export RANDOM_SEED = $(seed)

VCS_COM_ARGS += -full64 -LDFLAGS -Wl,--no-as-needed -sverilog -debug_access+all -kdb -lca
VCS_COM_ARGS += -timescale=1ns/1ps

ifeq ($(WAVE),1)
    VCS_COM_ARGS += +define+WAVE_DUMP
    SIM_ARGS += +WAVE_DUMP
endif

.PHONY: all sim clean clean_tc clean_all

all: sim

sim:
	@mkdir -p $(SIM_BUILD_DIR)
	cd $(SIM_BUILD_DIR) && \
	VERILOG_SOURCES="$(VERILOG_SOURCES)" \
	TOPLEVEL=$(TOPLEVEL) \
	MODULE=$(MODULE) \
	make -f $(shell cocotb-config --makefiles)/Makefile.sim SIM=$(SIM) \
		COMPILE_ARGS="$(VCS_COM_ARGS)" \
		SIM_ARGS="$(SIM_ARGS)" \
		PLUSARGS="+ntb_random_seed=$(seed)" 2>&1 | tee $(SIM_BUILD_DIR)/sim.log

clean_tc:
	rm -rf $(SIM_BUILD_DIR)

clean_all:
	rm -rf $(PWD)/sim_builds

clean: clean_all
