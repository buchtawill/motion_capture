# REVIEW — HW/SW (PL / Linux) partition quality

Date: 2026-12-30. Reviewed at commit `b81c5257d9dbc686c1a25a8f4254b60ec745326e`
(`b81c525`, "Update to use memory limited version of vivado, and use .venv not mocap_env").

Scope: the KV260 / OV9281 Linux path — `vivado/ip_repo/mocap` (mocap_top +
register map), the PetaLinux meta-user layer (device tree overlay, kernel
patches, `mocap-common`, `mocap-hdmi-drm`, `mocap-server`) and the plan docs in
this directory. Based on reading code and docs only: the regression was not
run and nothing was measured on hardware.

> **Updated 2026-12-30 at `45e66c0`:** correctness/verification and resource/timing
> re-reviewed after the `mocap_optimize` merge — see
> [Re-review at 45e66c0](#re-review-2026-12-30-at-45e66c0-mocap_optimize-merge) below.
> The sections up to there are the original review at `b81c525`.

## Overall: ~7/10

The partition itself (what lives in PL vs Linux) is very good. The interface
between the two halves and the correctness of the blob core pull the score down.

## Ratings

| Criterion | Rating | Why |
|---|---|---|
| **Partitioning** (right work on the right side) | 9/10 | Per-pixel work (histogram, pixel sum, GFI noise filter, blob labelling) is in PL. SW does policy only: exposure control, centroid division (`SX/count`), drawing, networking. |
| **Data movement** (copies, CPU touching pixels) | 9/10 | Sensor DMA writes into the buffer the DP controller scans out (DRM dumb buffers imported by V4L2 as dma-bufs), and auto-exposure can use the HW histogram, so the CPU never needs pixels. Soft spot: per-frame results are read word-by-word over AXI-Lite (fine at 60 fps; the DMA path is already reserved in the register map as "Arch #2"). |
| **Interface contract** (registers, ownership, IRQ) | 6/10 | Strong idea: HW-owned double buffer, `RESULTS_ACK` handshake, `FRAME_ID`, `DROPPED_FRAMES`, single PeakRDL source for RTL and SW. Execution leaked: the frame-done IRQ is a level signal but was declared `EDGE_RISING`, which stalled `mocap-hdmi-drm` (see `README_mocap_irq_sensitivity.md`). |
| **Coupling and isolation** | 5/10 | Video is gated on `ENABLE`, so the kernel's V4L2 capture gets no frames unless a userspace UIO program arms the block. Blob results and video frames are not matched by frame ID in the display app, so boxes can lag the picture by a frame. |
| **Fault handling** | 6/10 | Video never stalls and the blob path degrades by dropping beats (right priority). But recovery from a blob-path desync is a SW watchdog doing a soft reset — treating the symptom of an RTL bug. |
| **Correctness and verification** | 6/10 | Bit-exact Python model, split tests, SVA and seeded runs are good practice. But `vivado/ip_repo/mocap/sim/scripts/xfail.txt` lists five open RTL bugs, including `fifo_ovfl`, which leaves the blob path column-shifted at the shipped 32/32 size. |
| **Use of standard Linux frameworks** | 8/10 | V4L2, DRM/KMS, dma-buf, device tree overlay, only three small kernel patches. UIO for the mocap block is pragmatic but limits it to one process with no kernel-side tie to the video frames. |
| **Resource and timing fit** | 6/10 | From earlier notes (may be stale): the 64/64 build used about half the LUTs and missed 200 MHz timing, so 32/32 ships. The blob table is expensive for what it produces. |

## Status of items at this commit

- IRQ sensitivity: `mocap_wrapper.v` now declares `SENSITIVITY LEVEL_HIGH`
  (committed in `b81c525`). Still to confirm: BD/bitstream regenerated, device
  tree interrupt type matches, and the stall is gone on hardware.

## Highest-value improvements

1. **Fix the open blob-core bugs** in `xfail.txt`, especially `fifo_ovfl` at
   32/32, so the watchdog becomes a safety net and not the fix.
2. **Decouple video from `ENABLE`** (pass video through by default, gate only
   the analysis), or move arming into a small kernel driver so V4L2 works on
   its own.
3. **Tag results with their frame end to end** (match `FRAME_ID` to the V4L2
   buffer sequence). Needed anyway once results go out by DMA (Arch #2) or for
   multiple cameras.

---

## Re-review 2026-12-30 at `45e66c0` (mocap_optimize merge)

Commit `45e66c0ddcd2fa4ab9d8091ce442a4c896873289` ("Merge branch 'mocap_optimize'
to main"), which brings in `320e4fa` (bug fixes) and `3ab3c91` (area
optimization; see `AAR_mocap_area_optimization.md`). Only the two criteria
below were re-reviewed; the other ratings stand.

Unlike the original review, these numbers were re-run on the Linux host:
- `make sweep JOBS=8` (32/32 and 64/64) and `make regress TOP=wrapper` (32/32),
  fresh random seeds.
- Out-of-context synth **+ opt/place/phys_opt/route** of `mocap_wrapper` at
  32/32, xck26-sfvc784-2LV-c, 5.000 ns clock (a scratch copy of
  `scripts/ooc_synth.tcl` with the implementation steps added and
  `HD.CLK_SRC` set on `aclk`).

### Correctness and verification: 6/10 → 8/10

**Improved:**
- `xfail.txt` is empty. All five open RTL bugs are fixed (`lost_merge`,
  `last_row`, `last_beat`, `blob_overflow`, `fifo_ovfl`), each with a test that
  fails without its fix.
- Re-run here: all 14 tests PASS at core 32/32, core 64/64 and wrapper 32/32.
- The area work was checked per step with a fixed-seed cycle-count diff plus
  the bit-exact Python goldens, and fixed a real TB flaw (xsim `$urandom`
  stimulus shifted whenever the RTL changed; now a TB-owned xorshift).

**Remaining gaps:**
- **GFI filter is never enabled in the full-IP regression** (bypass only). It
  is tested standalone in `tb_gfi`, where `clear` is tied to 0, so "filter on +
  cut-short frame" — the case the `fifo_ovfl` fix targets — is untested.
- **No hardware validation yet** of these fixes or of the `LEVEL_HIGH` IRQ.
- **Config not latched per frame** (`THRESHOLD`, `HRES`, `VRES`; `TODO.md` item
  B): a mid-frame write gives a frame processed with mixed settings.
- **Reads at/above `BLOB_COUNT` return stale data** instead of 0 (area change).
  Safe today: `BlobDetector::read_all` reads only below the count.
- **No coverage measurement and no formal**: directed tests with random timing
  jitter plus 11 SVA properties; nothing measures what is missed.
- Standalone `blob_detect_rle_top` (not shipped) still lacks the last-row
  idle-gating fix.

### Resource and timing fit: 6/10 → 8/10

| | Before (`b81c525`) | Now (`45e66c0`, measured here) |
|---|---|---|
| mocap IP LUTs | ~26k (blob table built from FFs) | **3,500** (3.0% of device) |
| FFs | ~19k | 2,594 |
| BRAM | 11 RAMB18 | 2.5 tiles (5 RAMB18) |
| DSP | — | 2 |
| Timing @ 200 MHz | 64/64 failed full-design P&R (WNS −0.71 ns) | **WNS +0.756 ns routed**, hold met (WHS +0.010 ns) |

- Area matches the AAR.
- AAR's +1.579 ns was post-synthesis; routing takes about half that margin.
- Worst path is now `u_blob_table/w_xs_reg[5]` → `p_sum_y_add0` DSP
  (sum_y multiply-add, 8 logic levels: 2 CARRY8 + DSP chain + 1 LUT; 4.128 ns,
  61% logic). The old union-find → attribute-mux path is gone.
- **Caveat:** an OOC route of the IP alone with an ideal clock is optimistic.
  The real number must come from the full KV260 design, and no implementation
  reports exist since the optimization.
- With this headroom, 64/64 or more labels than output blobs (`TODO.md` item 5)
  is now affordable; timing at 64/64 has not been checked.

### Overall: ~7 → 7.5–8

A solid 8 once:
1. the full KV260 design meets timing at 200 MHz, and
2. the bug fixes and `LEVEL_HIGH` IRQ are confirmed on hardware.

Next verification items: a mocap-level test with GFI enabled (including a
cut-short frame), and `tb_gfi` driving `clear`.
