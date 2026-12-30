# PLAN — img_diff on the existing PetaLinux project

Date: 2026-12-30. Branch `img_diff`. Goal: run the new `img_diff` bitstream (sequential frame subtraction,
`vivado/kv260_ov9281_img_diff`) from the SAME PetaLinux project as the mocap bitstream, with a new app that
reuses the mocap display code. Related: `vivado/ip_repo/img_diff/README.md`, `TODO.md` (BOOT.BIN experiment).

## Decisions

- **One PetaLinux project, one Linux image, two PL designs** loaded at runtime (`fpgautil -b ... -o ...`),
  same model as AMD's Kria apps. The project stays configured with the mocap XSA: FSBL / PMU / `psu_init` /
  `pcw.dtsi` only depend on the PS configuration, which must stay identical in both block designs.
- The boot device tree (`system-top.dts`) does not include `pl.dtsi`; PL devices only appear when an overlay
  is applied. `pl.dtsi` is used only by our overlays.
- **Per-bitstream PL device-tree fragments are generated at build time, never checked in**: `pl_mocap.dtsi`
  and `pl_diff.dtsi` (gitignored), produced from each Vivado project's current XSA. No stale snapshots.
- **Bitstreams are symlinks** into the Vivado project outputs (like the existing mocap `.bit.bin`), not copies.
- img_diff keeps the mocap address (0xA001_1000) and xlconcat In0-In2 (VDMA, CSI-2, IIC); it has no IRQ.

## Steps

0. **Prerequisite (mocap):** rebuild the mocap XSA with the `LEVEL_HIGH` frame-done IRQ. The generated
   `pl.dtsi` in the workspace (Aug 24) still says `interrupts = <0 92 1>` (edge); the build-time generator
   in step 1 picks up the fix automatically once the XSA is rebuilt.

1. **Device tree** (`recipes-bsp/device-tree/files/`)
   - `make dtsi` in `linux/kv260_ov9281_plnx/Makefile`: run the same generator PetaLinux uses (xsct +
     `device-tree-xlnx`, tag `xlnx_rel_v2024.1`, from the mirror in `build/downloads`; overlay mode, board
     `zynqmp-smk-k26-reva`, as in `device-tree.mss`) on
     `vivado/kv260_ov9281/kv260_ov9281_proj/kv260_ov9281_proj.xsa` -> `pl_mocap.dtsi` and
     `vivado/kv260_ov9281_img_diff/kv260_ov9281_img_diff_proj/kv260_ov9281_img_diff_proj.xsa` -> `pl_diff.dtsi`.
     `make build` depends on it. Validate once: generated `pl_mocap.dtsi` == PetaLinux's own `pl.dtsi` for the
     same XSA.
   - `camera-pipeline.dtsi`: shared sensor clock, I2C mux + OV9281, V4L2 capture node, CSI-2 -> VDMA link.
   - `mocap-pipeline-overlay.dts` = `pl_mocap.dtsi` + `camera-pipeline.dtsi` + mocap generic-uio node.
     Must compile to the same `.dtbo` as today.
   - `img-diff-overlay.dts` = `pl_diff.dtsi` + `camera-pipeline.dtsi` + img_diff generic-uio node (no IRQ).
   - `device-tree.bbappend`: add the new overlay and the `.dtsi` files (check the recipe copies `.dtsi` files
     without compiling them standalone).

2. **Bitstreams + scripts** (`recipes-apps/camera-fpga-files/`)
   - `files/kv260_ov9281_img_diff_proj.bit.bin`: symlink to the img_diff Vivado output.
   - Install `img-diff-overlay.dtbo` next to `mocap-pipeline-overlay.dtbo`.
   - `apply_camera_overlay.sh [mocap|img_diff]` (default `mocap`): same teardown, picks the bit/dtbo pair.
   - `run_img_diff.sh`: apply `img_diff`, then `img-diff-drm "$@"`.

3. **Shared library** (`recipes-libs/mocap-common/`)
   - `uio.hpp`: UIO find-by-name / open / mmap, factored out of `MocapPipeline` (no API change).
   - `img_diff_regs.h`: symlink to `vivado/ip_repo/img_diff/rdl/rdl_out/sw/img_diff_regs.h`.
   - `img_diff.hpp`: `ImgDiff` (stream / diff enable, size, errors + clear, frame count, max pixels).

4. **App** (`recipes-apps/img-diff-drm/`)
   - `files/`: symlinks to `mocap-hdmi-drm`'s `drm_display`, `v4l2_capture`, `signals`, `screen_capture`,
     `test_pattern`; own `main.cpp` + `Makefile`. Symlinks (not `FILESEXTRAPATHS`) so `cross_compile_apps.sh`,
     which builds each app's Makefile in place, works too.
   - `main.cpp`: mocap-hdmi-drm's loop minus blobs / box overlay / mocap IRQ / watchdog; `--diff` (default) /
     `--no-diff`, `--exposure N`; AE only with `--no-diff`; stats add FRAME_COUNT and decoded ERROR bits;
     `STREAM_EN` set before STREAMON, cleared on exit.
   - Enabled in `user-rootfsconfig` and `rootfs_config`.

5. **Verify**
   - `cross_compile_apps.sh` builds `mocap-hdmi-drm` and `img-diff-drm`.
   - `petalinux-build` produces both `.dtbo`; mocap `.dtbo` unchanged vs today.
   - Board: `apply_camera_overlay.sh` -> mocap as before; `run_img_diff.sh` -> live image, then difference
     image; FRAME_COUNT rises; no ERROR bits at 1280x800.

## Status (2026-12-30)

- img_diff RTL + testbench: done (xsim, all tests pass).
- Vivado img_diff project conversion + build: in progress (subagent).
- Steps 3-4: in progress (subagent).
- Steps 1-2: waiting for the img_diff XSA.
