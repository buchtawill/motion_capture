# Xilinx tool paths live in tools/xilinx_env.sh; each recipe sources it (no-op if already loaded).
SHELL := /bin/bash
XENV  := source $(abspath ../../tools/xilinx_env.sh) vitis


build_vitis:
	$(XENV) && vitis -s create_vitis.py

clean:
	rm -rf workspace
	rm -rf .wsdata