# Xilinx tool paths live in tools/xilinx_env.sh; each recipe sources it (no-op if already loaded).
SHELL := /bin/bash
XENV  := source $(abspath ../../tools/xilinx_env.sh) vitis


build_all:
	$(XENV) && vitis -s scripts/create_vitis.py

app_and_boot:
	$(XENV) && vitis -s scripts/build_app_only.py
	$(XENV) && xsdb scripts/program_and_boot.tcl

app_only:
	$(XENV) && vitis -s scripts/build_app_only.py

boot:
	$(XENV) && xsdb scripts/program_and_boot.tcl

boot_fpga:
	$(XENV) && xsdb scripts/boot_fpga.tcl

boot_fw:
	$(XENV) && xsdb scripts/boot_fw.tcl

dump_image:
	$(XENV) && xsdb scripts/dump_fb.tcl

clean:
	rm -rf workspace
	rm -rf .wsdata logs

.PHONY: build_all app_and_boot app_only boot boot_fpga boot_fw dump_image clean
