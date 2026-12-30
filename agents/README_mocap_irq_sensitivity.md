# README — mocap frame-done IRQ: edge vs level

Date: 2026-11-13. Status: **open — RTL fix is sim-verified but must not ship
without the change described here.** Related: `PLAN_tb_modularization.md`
(Phase 3, ACK/PUBLISH race).

## TL;DR

`frame_done_irq_o` is a **level** signal (set on publish, held until SW writes
`CMD.RESULTS_ACK`) but it is configured as **rising-edge**. After the
ACK/PUBLISH race fix, one rare timing case leaves the line high with no new
edge, and `mocap-hdmi-drm` stalls. **Fix: make the interrupt `LEVEL_HIGH`**, and
optionally add a SW re-check after re-arming.

## Background: edge vs level

- **Edge-triggered:** the CPU reacts only to the low → high *transition*. A line
  that is already high does nothing.
- **Level-triggered:** the CPU reacts whenever the line *is* high. If it is
  still high when the IRQ is re-enabled, it fires again.

## Where it is configured today

| Place | Value |
|---|---|
| `vivado/ip_repo/mocap/hdl/mocap_wrapper.v:70` | `X_INTERFACE_PARAMETER = "SENSITIVITY EDGE_RISING"` |
| generated `pl.dtsi` (`mocap_wrapper@a0011000`) | `interrupts = <0 92 1>` (1 = `IRQ_TYPE_EDGE_RISING`) |
| RTL (`mocap_top.sv`) | `frame_done_irq_q`: set at `FC_PUBLISH`, cleared by `ack_pulse` / `rst_all` → a held level |

## The problem

Normally edge config is harmless — every frame produces a clean low → high:

```
frame A publishes   line ↑            → CPU interrupted, reads A
SW writes ACK       line ↓
frame B publishes   line ↑            → CPU interrupted, reads B
```

The ACK/PUBLISH race fix (ownership block in `mocap_top.sv`) makes an ACK that
lands on the single `FC_PUBLISH` cycle clear the IRQ *and* the publish re-set it
in the same cycle. So the line **never drops**:

```
frame A publishes   line ↑            → CPU interrupted, reads A
ACK + B publish     line stays HIGH   → no new edge, CPU never told about B
```

`mocap-hdmi-drm` (`recipes-apps/mocap-hdmi-drm/files/main.cpp`, ~637–653) does
`poll` → `drain_irq()` → read blobs → `ack()` → `arm_irq()` → back to `poll`,
and never re-checks STATUS. So:

1. It ACKs A, re-arms, and waits.
2. HW holds B for SW (`sw_owns=1`), but no edge comes, so B is never read or ACKed.
3. Every later frame takes the overrun path (`DROPPED_FRAMES++`).
4. The line never toggles again → **pipeline stuck** until the watchdog
   (`watchdog.cpp`) intervenes.

**Before** the RTL fix, the same coincidence lost ONE frame silently and
self-healed (the next frame produced a fresh edge). After the fix with edge
config, it stalls — strictly worse. Hence: do not ship the fix alone.

`mocap-hdmi-drm` is the only `arm_irq()` user. `MocapPipeline::wait_frame()`
(`recipes-libs/mocap-common/files/mocap_pipeline.hpp:262`) checks
`frame_done_pending()` before blocking and would be immune, but no app calls it.

**How rare:** the ACK must land on one specific cycle out of ~3.3M per frame
(200 MHz, 60 fps); most likely when SW runs about a frame late (under load).

## Evidence (sim, `tests/test_ack_race.svh` + `sim/wavecheck.py`)

- Coincidence reproduced via the real AXI frontdoor: ACK and PUBLISH on the same
  cycle (pre-fix cycle 770392; post-fix 770214).
- Waveforms, both pre- and post-fix: **3 publishes, only 2 IRQ rising edges.**
  Pre-fix the missing edge is the lost frame; post-fix frame B *is* published
  but produces no edge (line held high across the ACK).
- The TB's liveness step passes post-fix only because the TB calls
  `results_ack()` unconditionally — it is not IRQ-edge-driven like the drm app.

## The solution

### 1. Make the interrupt level-triggered (the fix)

The signal already *is* a level (status held until SW clears it). With level:

```
ACK + B publish     line stays HIGH
SW re-arms IRQ      line still high → fires immediately → CPU reads B
```

`uio_pdrv_genirq` masks the IRQ when it fires; `arm_irq()` (write 1 to
`/dev/uioN`) unmasks it, and a still-high level fires again. The drm app already
calls `ack()` *before* `arm_irq()`, which is the correct order for level: in the
normal case the ACK drops the line first, so nothing re-fires and there are no
spurious interrupts.

Steps:
1. `mocap_wrapper.v:70`: `SENSITIVITY EDGE_RISING` → `SENSITIVITY LEVEL_HIGH`
   (also update the header comment at lines 4–5).
2. Rebuild the block design + XSA (`make vivado_build PROJ=kv260_ov9281`).
3. `cd linux/kv260_ov9281_plnx && make config` — confirm `pl.dtsi` shows
   `interrupts = <0 92 4>` for `mocap_wrapper@a0011000`; rebuild the overlay
   (`petalinux-build -c device-tree`) and `make package`.
4. Validate on hardware:
   - frames flow; `/proc/interrupts` count for the mocap IRQ increments once per
     frame (no storm, no doubles);
   - `DROPPED_FRAMES` stays flat at steady state;
   - optional stress: slow the drm loop (e.g. sleep ~1 frame before `ack()`) to
     make the coincidence likely and confirm no stall.

### 2. SW safety net (optional; works with edge, no rebuild)

In the drm loop, right after `mocap_pipe->ack(); mocap_pipe->arm_irq();`, check
`mocap_pipe->frame_done_pending()` and, if set, process that frame immediately
(the same pattern `wait_frame()` uses). Covers any missed edge, and protects the
system until the new bitstream is built.

**Recommendation: do both.** Level is the real fix; the SW check is cheap
defence in depth.

## Related

- The same EDGE_RISING-on-a-held-level issue was flagged for `blob_detect_rle`
  in `INVESTIGATION_blob_detect_rle_review.md` (Cleanliness section).
- Ownership/IRQ protocol: `vivado/ip_repo/mocap/rdl/mocap_regs.rdl` header.
