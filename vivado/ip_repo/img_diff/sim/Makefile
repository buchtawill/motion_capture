# img_diff simulation (Vivado xsim)
#   make test     - generate regblock, compile, run all tests
#   make rdl      - (re)generate the PeakRDL register block
#   make compile / sim / clean
TB        ?= tb_img_diff
SNAPSHOT  := tb_sim
OUT_DIR   := sim_out/$(TB)

HDL_DIR   := $(abspath ../hdl)
RDL_DIR   := $(abspath ../rdl)
RDL_RTL   := $(RDL_DIR)/rdl_out/rtl
SIM_DIR   := $(abspath .)
XILINX_ENV := $(abspath ../../../../tools/xilinx_env.sh)

SRCS := $(RDL_RTL)/img_diff_regs_pkg.sv \
        $(RDL_RTL)/img_diff_regs.sv \
        $(HDL_DIR)/img_diff_out_fifo.sv \
        $(HDL_DIR)/img_diff_top.sv \
        $(HDL_DIR)/img_diff_wrapper.v \
        $(SIM_DIR)/$(TB).sv

.PHONY: all test rdl compile sim clean
all: test

rdl:
	$(MAKE) -C $(RDL_DIR) rtl

compile: rdl
	mkdir -p $(OUT_DIR)
	bash -c ". $(XILINX_ENV) && cd $(OUT_DIR) && xvlog --sv $(SRCS) --log xvlog.log"
	bash -c ". $(XILINX_ENV) && cd $(OUT_DIR) && xelab $(TB) -snapshot $(SNAPSHOT) -debug typical --log xelab.log"

sim:
	bash -c ". $(XILINX_ENV) && cd $(OUT_DIR) && xsim $(SNAPSHOT) -runall --log xsim.log" | tee $(OUT_DIR)/sim_stdout.log

test: compile sim
	@grep -q "ALL TESTS PASSED" $(OUT_DIR)/sim_stdout.log && echo "VERIFY: PASS" || (echo "VERIFY: FAIL"; exit 1)

clean:
	rm -rf sim_out *.jou *.log .Xil xsim.dir
