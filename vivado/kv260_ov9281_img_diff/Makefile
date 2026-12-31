# Vivado runs under a systemd memory cap (see README: Memory limit for Vivado builds)
VIVADO ?= $(CURDIR)/../../tools/vivado_limited.sh

# Vivado logs go to logs/<target>.log (overwritten each run) instead of vivado.log/.jou
# in this dir. Batch runs skip the journal (it would just replay the .tcl); gui keeps one.
LOG_DIR := logs
vivado_batch = $(VIVADO) -mode batch -nojournal -log $(LOG_DIR)/$(1).log -source $(2)

# KV260 / OV9281 + img_diff Vivado build. Each target runs ONE step on what already exists
# (bitstream also creates the project if it is missing). For a clean build
# from source: make full

# bash: bit-bin sources tools/xilinx_env.sh for bootgen
SHELL    := /bin/bash
PROJ_DIR := kv260_ov9281_img_diff_proj
BIT      := $(PROJ_DIR)/$(PROJ_DIR).bit
BIF      := $(PROJ_DIR)/fpgautil.bif

all:
	@echo "full:      clean + proj + bitstream (clean build from source)"
	@echo "proj:      wipe + recreate the project from src/"
	@echo "bitstream: synthesis, implementation, bitstream, .xsa, .bit.bin (creates project if missing)"
	@echo "bit-bin:   only redo the .bit.bin for fpgautil -b from the existing bitstream"
	@echo "gui:       open the existing project in the Vivado GUI"
	@echo "clean:     remove the project and logs/"
	@echo "Vivado logs: logs/<target>.log"

clean:
	rm -rf $(LOG_DIR)
	rm -f vivado*.jou vivado*.log vivado_pid*.str   # strays from runs outside make
	rm -rf .Xil NA $(PROJ_DIR)


proj: clean
	$(MAKE) -C ../ip_repo/img_diff/rdl rtl
	$(MAKE) -C ../ip_repo/isp rtl
	mkdir -p $(LOG_DIR)
	$(call vivado_batch,proj,create_proj.tcl)

# Created only if missing (never cleans). Order-only `|` below: the dir must
# exist, but its mtime changing as Vivado writes into it never retriggers this.
$(PROJ_DIR): | $(LOG_DIR)
	$(MAKE) -C ../ip_repo/img_diff/rdl rtl
	$(MAKE) -C ../ip_repo/isp rtl
	$(call vivado_batch,proj,create_proj.tcl)

# Always also writes the .bit.bin, so the two can never be out of step.
bitstream: | $(PROJ_DIR) $(LOG_DIR)
	$(call vivado_batch,bitstream,export_bitstream.tcl)
	$(MAKE) bit-bin

bit-bin:
	@test -f $(BIT) || { echo "No bitstream at $(BIT) -- run 'make bitstream' first."; exit 1; }
	@printf 'all:\n{\n $(notdir $(BIT))\n}\n' > $(BIF)
	source ../../tools/xilinx_env.sh vivado && cd $(PROJ_DIR) && bootgen -arch zynqmp -image $(notdir $(BIF)) -process_bitstream bin
	@echo "Generated $(PROJ_DIR)/$(PROJ_DIR).bit.bin"

# Each step as its own $(MAKE): strict order, and each step re-checks the
# filesystem (proj runs clean itself, then recreates the project).
full:
	$(MAKE) proj
	$(MAKE) bitstream

gui: | $(LOG_DIR)
	$(VIVADO) -log $(LOG_DIR)/gui.log -journal $(LOG_DIR)/gui.jou $(PROJ_DIR)/$(PROJ_DIR).xpr &

$(LOG_DIR):
	mkdir -p $@

.PHONY: all clean proj bitstream bit-bin full gui
