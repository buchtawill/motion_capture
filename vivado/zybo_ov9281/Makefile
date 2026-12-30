# Vivado runs under a systemd memory cap (see README: Memory limit for Vivado builds)
VIVADO ?= $(CURDIR)/../../tools/vivado_limited.sh

all:
	@echo "project: clean and regenerate the Vivado project"
	@echo "bitstream:   regenerate project, then run synthesis/implementation/bitstream"

clean:
	rm -f vivado*.jou vivado*.log
	rm -rf .Xil NA zybo_ov9281_proj

project: clean
	$(VIVADO) -mode batch -source create_proj.tcl

bitstream: project
	$(VIVADO) -mode batch -source export_bitstream.tcl

.PHONY: all clean project bitstream
