# TODO

Backlog of deferred work. Add new items at the top; move to a PLAN_*.md once work starts.

## Centralize Xilinx tool paths in one sourced env file

**Blocked on:** Linux dev machine (PetaLinux and the bash flow can't be tested from Windows).

**Problem.** Tool/install paths are hard-coded in several places:
- `boot_env.sh` (3 lines: PetaLinux, Vitis, Vivado `/tools/Xilinx/.../2024.1`)
- `vivado/ip_repo/{mocap,gfi,blob_detect_rle,blob_detect_grid}/sim/Makefile` (`VIVADO_SETTINGS :=`)
- `vivado/ip_repo/mocap/sim/Makefile:43` (`MOCAP_ENV := /home/will/Desktop/motion_capture/mocap_env/bin/activate`, breaks on any other user/machine)
- `vivado/*/Makefile`, `vitis/*/Makefile`, `.tcl` scripts (~30 more tool references; audit which rely on `boot_env.sh` having been sourced first)

`boot_env.sh` also always loads PetaLinux + Vitis + Vivado, even for a sim-only run.

**Approach.** Reuse the pattern from `C:\coding_projects\fpga-oscilloscope\tools\xilinx_env.sh`:
1. Add `tools/xilinx_env.sh`: `XILINX_ROOT` / `XILINX_VERSION` with env-var overrides, load only requested tools (`vivado vitis petalinux`), idempotent (skip if `XILINX_VIVADO` / `XILINX_VITIS` / `PETALINUX` already set), clear error if a settings file is missing.
2. Make `boot_env.sh` a thin caller: `source tools/xilinx_env.sh vivado vitis petalinux` + venv activate.
3. Sim Makefiles: replace `VIVADO_SETTINGS` with sourcing `tools/xilinx_env.sh vivado` in recipes; make `MOCAP_ENV` repo-relative.
4. `vivado/` and `vitis/` Makefiles source it too, so `make vivado` / `make vitis` work from a fresh shell.

**Open question (Windows).** The bash wrapper does not cover native Windows (Vivado uses `settings64.bat`; PetaLinux is Linux-only). Decide: WSL/Git Bash only, or add a `.bat`/`.ps1` twin for Vivado/Vitis. The oscilloscope repo has a `build.bat` for reference.
