# TODO

Backlog of deferred work. Add new items at the top; move to a PLAN_*.md once work starts.

## Experiment: boot without a bitstream in BOOT.BIN

**Added:** 2026-12-30.

`linux/kv260_ov9281_plnx/Makefile` `package` puts `--fpga system_wrapper.bit` (the mocap bitstream) into
BOOT.BIN, so the FSBL programs the PL at power-on. Every bitstream is (re)loaded at runtime anyway by
`apply_camera_overlay.sh` (`fpgautil -b ... -o ...`), and the boot device tree does not include `pl.dtsi`, so
the boot-time PL should not be needed.

**Try:** package BOOT.BIN without `--fpga`, boot, confirm Linux comes up and both the mocap and img_diff
bitstream + overlay pairs load and run. **Watch for:** PL clocks / resets / AFI state at boot, and anything
in the base tree that touches PL addresses. **Payoff:** BOOT.BIN no longer tied to one PL design (no repack
after a mocap bitstream change).

## mocap_wrapper accuracy / false-positive improvements + register architecture fixes

**Source:** RTL review of `vivado/ip_repo/mocap` (2026-12-27), done after the area optimization
(`AAR_mocap_area_optimization.md`; IP baseline ~3,550 LUT at 32/32). Area numbers below are estimates, not
synthesized. Suggested first batch: 1, 2, 3, 5 + register fixes B, C, then 4. Use the same cycle as the area work:
RTL change -> `make sweep` + `TOP=wrapper` regress -> `make synth` (`scripts/step_check.sh`). Items that change
results (2, 3, 4, 5) also need the Python golden model, RDL register map, and SW driver updated.

### Current datapath (as reviewed)

`s_axis` -> snoop FIFO -> GFI (optional 3x3 Gaussian) -> `run_extractor` (one global threshold, `pixel >= THRESHOLD`)
-> `row_merger` (8-connected labelling) -> `blob_table` (count, sum_x, sum_y, bbox) -> flatten -> copy -> double
buffer. Histogram + `PIXEL_SUM` snoop the raw input in parallel.

What limits accuracy today:
- **Binary centroid.** Every pixel above threshold counts equally, so `sum_x/count` loses the sub-pixel
  information in edge pixels.
- **A blob is anything above one global threshold.** No size, shape, or brightness test, so reflections, hot
  pixels, and bright windows all come out as blobs.
- **Labels aren't recycled.** Noise fragments use up the 32 IDs before merging, so a noisy frame can drop real
  markers.
- **A corrupted frame can't be identified.** When the snoop FIFO drops beats that frame's blobs are wrong, but
  `BLOB_FIFO_OVFL` is sticky across frames.

### Accuracy / false-positive methods

| # | Method | Helps with | Complexity | Projected area |
|---|---|---|---|---|
| 1 | **Per-frame error flags published with the results** (FIFO overflow, ID overflow, force-resync) so SW can discard that frame | Wrong blobs from damaged frames | Low | ~+10 LUT, +10 FF |
| 2 | **Min/max area filter at flatten** (two registers; skip blobs outside the range) | Hot pixels, specks, large bright regions | Low | ~+50 LUT, +40 FF |
| 3 | **Peak intensity per blob + high threshold**: blob forms at `T_low`, kept only if its peak reaches `T_high` (hysteresis) | Dim reflections; edge flicker at the threshold | Low-Medium | ~+150 LUT |
| 4 | **Intensity-weighted centroid**: add sum_w, sum_w*x, sum_w*y per blob, w = pixel - threshold | Sub-pixel centroid accuracy; biggest accuracy gain | Medium-High | ~+500-800 LUT, 0-4 DSP; record 160 -> ~270 bits |
| 5 | **More labels than output blobs** (e.g. 64-128 labels, still 32 results) | Real markers dropped on noisy frames | Low | ~+300-900 LUT (LUTRAM) |
| 6 | **ROI window + a few exclusion rectangles** | Known static bright spots | Low | ~+30 LUT per rectangle |
| 7 | **Coarse mask bitmap** (8x8-pixel blocks, SW-written) | Irregular static bright regions | Medium | +1 RAMB18, ~+80 LUT |
| 8 | **Timestamp latched at SOF**, published per frame | Timing accuracy for moving markers, multi-camera alignment | Low | ~+70 LUT, +130 FF |
| 9 | **Auto-threshold in SW from the existing histogram** | Lighting changes | SW only (needs fix B) | 0 |
| 10 | **Shape tests in SW** (bbox fill ratio, aspect ratio; a disc fills ~78%) + touches-border flag | Merged markers, streaks, clipped blobs | SW only | 0 (in HW: ~+100 LUT, +1 DSP) |
| 11 | **Frame-to-frame tracking in SW** | One-frame glints | SW only | 0 |
| 12 | **Local adaptive threshold** (pixel minus local background, more line buffers) | Uneven illumination | High | ~+600-1,200 LUT, +2-6 RAMB18 |
| 13 | **Strobe on/off frame differencing** | Ambient light, almost entirely | High | Needs a full frame store; doesn't fit in PL BRAM, would go through PS memory |

### Register / shadow architecture review

**Good:** the double buffer with `sw_owns` + `RESULTS_ACK` is sound and SVA-checked race-free; pulse commands are
separate from sticky `CTRL`; `BLOB_COUNT` and `PIXEL_SUM` are per-bank; the cycle-counter snapshot is atomic.

**Issues and fixes:**
- **A. Error bits are global and sticky**, not tied to a frame. Method 1 fixes this.
- **B. Configuration isn't latched per frame.** `THRESHOLD`, `HRES`, `VRES` are used live, so a mid-frame write
  gives a frame processed with mixed settings (only the GFI settings latch at SOF). Latch at SOF and publish the
  values used alongside `FRAME_ID`. ~+50 FF.
- **C. `BLOB_ADDR` autoinc fires on the first field read** (`BLOB_COUNT_RD`), so with autoinc on the other six
  fields come from the next blob (why the TB disables it). Trigger on the last field (`BLOB_YMAX`) or latch the
  whole record on the first read. ~0 area.
- **D. Autoinc is decoded outside the regblock**: `s_axi_araddr` is compared at the AR handshake, and the BRAM
  read relies on the AR->R gap for its 1-cycle latency. Works today but depends on PeakRDL internals. Use
  PeakRDL's `swacc` strobe, or an external register with a proper read acknowledge.
- **E. Keep-latest doesn't deliver the latest frame.** After an overrun, an ACK publishes nothing until another
  frame completes, and the overrun frame's histogram is scrubbed while its blobs survive. Either publish the
  pending bank on ACK (medium effort) or document it as "drop until the next frame".
- **F. No per-frame timestamp.** Method 8 covers this.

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
