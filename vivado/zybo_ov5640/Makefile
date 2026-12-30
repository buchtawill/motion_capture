# Vivado runs under a systemd memory cap (see README: Memory limit for Vivado builds)
VIVADO ?= $(CURDIR)/../../tools/vivado_limited.sh

# Use case: if you build, you also regenerate the project directory

all:
	@echo "project: make the project"
	@echo "build:   Run synthesis, implementation, bitstream"

clean:
	rm -f vivado*.jou vivado*.log
	rm -rf .Xil NA zybo_ov5640_proj

# Target is the directory itself. MAKE will check if directory exists.
zybo_ov5640_proj:
	@if [ ! -d "zybo_ov5640_proj" ]; then \
		$(VIVADO) -mode batch -source create_proj.tcl; \
	else \
		echo "Project directory 'zybo_ov5640_proj' already exists. Skipping creation."; \
	fi

proj: clean zybo_ov5640_proj

build: zybo_ov5640_proj
	$(VIVADO) -mode batch -source export_bitstream.tcl

.PHONY: all clean project build
