# stream_fifo unit test (fill/drain, full/empty, push+pop at both limits, backpressure)
#
#   make          compile + run, prints PASS/FAIL summary (exit 1 on failure)
#   make waves    rerun with full debug + Vivado waveform database (build/tb_stream_fifo.wdb)
#   make clean
#
# Vivado is loaded from tools/xilinx_env.sh (no setup needed in a fresh shell).

SHELL   := /bin/bash
TB      := tb_stream_fifo
SIM_DIR := $(abspath .)
IP_REPO := $(abspath ../..)
XENV    := source $(abspath ../../../../tools/xilinx_env.sh) vivado
BUILD   := build

SRCS := \
	$(IP_REPO)/common/stream_fifo.sv \
	$(SIM_DIR)/tb_stream_fifo.sv

.PHONY: all sim compile waves clean
all: sim

compile:
	mkdir -p $(BUILD)
	$(XENV) && cd $(BUILD) && xvlog --sv $(SRCS) --log xvlog.log > /dev/null
	$(XENV) && cd $(BUILD) && xelab $(TB) -snapshot $(TB) --log xelab.log > /dev/null

sim: compile
	$(XENV) && cd $(BUILD) && xsim $(TB) -runall --log xsim.log > /dev/null
	@grep -E "Results|ALL TESTS PASSED|FAILURES DETECTED|TIMEOUT" $(BUILD)/xsim.log
	@grep -q "ALL TESTS PASSED" $(BUILD)/xsim.log && ! grep -q "\[FAIL\]\|TIMEOUT" $(BUILD)/xsim.log

waves:
	mkdir -p $(BUILD)
	$(XENV) && cd $(BUILD) && xvlog --sv $(SRCS) --log xvlog.log > /dev/null
	$(XENV) && cd $(BUILD) && xelab $(TB) -snapshot $(TB)_dbg -debug all --log xelab_dbg.log > /dev/null
	$(XENV) && cd $(BUILD) && xsim $(TB)_dbg -tclbatch $(SIM_DIR)/wave_wdb.tcl --wdb $(TB).wdb --log xsim_dbg.log > /dev/null
	@echo "waves: $(BUILD)/$(TB).wdb"

clean:
	rm -rf $(BUILD) *.jou *.log .Xil xsim.dir
