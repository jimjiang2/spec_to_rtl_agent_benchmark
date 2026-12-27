TOPLEVEL_LANG := verilog
SIM ?= vcs
PWD := $(shell pwd)

BENCH_ROOT := $(abspath $(PWD)/../../..)
export PYTHONPATH := $(BENCH_ROOT):$(PWD):$(PYTHONPATH)

RTL_DIR ?= $(abspath $(PWD)/../ref_rtl)
RTL_SOURCES ?= $(sort $(wildcard $(RTL_DIR)/*.sv) $(wildcard $(RTL_DIR)/*.v))

VERILOG_SOURCES := $(RTL_SOURCES) $(PWD)/harness.sv
TOPLEVEL := harness

tc ?= tb1_smoke
MODULE := testcase.$(tc)

RANDOM_SEED ?= 312
export RANDOM_SEED

EXTRA_ARGS += -full64 -LDFLAGS -Wl,--no-as-needed -sverilog -debug_access+all -kdb -lca -timescale=1ns/1ps

ifeq ($(WAVE), 1)
    EXTRA_ARGS += +define+DUMP_WAVE
endif

include $(shell cocotb-config --makefiles)/Makefile.sim
