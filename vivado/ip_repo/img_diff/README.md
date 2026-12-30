# img_diff — sequential frame subtraction IP

`out = max(cur - prev, 0)` per 8-bit pixel, `prev` = same pixel in the previous
frame, held in a one-frame UltraRAM delay line (9 px packed per 72-bit word).

## Files
- `hdl/img_diff_top.sv` – core (frame checker, gearboxes, URAM, register glue)
- `hdl/img_diff_out_fifo.sv` – 2-entry output FIFO (registered backpressure)
- `hdl/img_diff_wrapper.v` – Verilog shell for IP Integrator module reference
- `rdl/img_diff_regs.rdl` – register map (`make -C rdl rtl` -> `rdl_out/`, gitignored)
- `sim/` – xsim testbench (`make -C sim test`)

## Ports
`aclk`, `aresetn` (active low); `s_axi` AXI4-Lite slave (5-bit address, 0x00-0x14);
`s_axis` in / `m_axis` out: 32-bit tdata = 4 px (px0 in [7:0]), `tuser[0]` = SOF
(first beat of frame), `tlast` = end of line, `m_axis_tkeep` = 4'hF. No interrupt.
Parameter `DEPTH_WORDS` (default 4096*28 = 28 URAMs, 114,688 words = 1,032,192 px;
1280x800 needs 113,778 words).

## Registers
| Off | Name | Access | Notes |
|---|---|---|---|
| 0x00 | CTRL | RW | [0] STREAM_EN, [1] DIFF_EN |
| 0x04 | IMG_WIDTH | RW | 16b, default 1280, multiple of 4 |
| 0x08 | IMG_HEIGHT | RW | 16b, default 800 |
| 0x0C | ERROR | W1C | [0] DIM_ERR [1] EOL_EARLY [2] EOL_MISSING [3] SOF_EARLY [4] SOF_MISSING |
| 0x10 | FRAME_COUNT | RO | frames completed on m_axis, wraps |
| 0x14 | MAX_PIXELS | RO | DEPTH_WORDS*9 |

## Behaviour
- STREAM_EN=0: input beats accepted and dropped (tready=1), nothing output; frame tracking resets and the stored frame is invalidated.
- STREAM_EN=1, DIFF_EN=0: pass-through. DIFF_EN=1: clamped subtraction.
- The delay line stores every frame while STREAM_EN=1 (both modes). DIFF_EN, IMG_WIDTH, IMG_HEIGHT are latched at SOF.
- A DIFF frame outputs **all zeros** (same sideband/timing) when the stored frame is invalid: after reset, after DIFF_EN 0->1, after IMG_WIDTH/HEIGHT change, or after a frame with any error. That frame is stored, so the next good frame is a real diff.
- Frame checker (evaluated per beat): beats outside a frame (before the first SOF, or after an error until the next SOF) are dropped. Sideband is passed through as received; errors only flag + invalidate; re-sync on next SOF.
  - DIM_ERR (at SOF): width 0 / not multiple of 4, height 0, W*H > MAX_PIXELS, **or W*H < 20** (see below). Frame is passed through (DIFF_EN=0) or zeroed (DIFF_EN=1), not stored, not counted, no further checks until next SOF.
  - EOL_EARLY / EOL_MISSING: tlast position vs IMG_WIDTH (line ends at either).
  - SOF_EARLY: SOF mid-frame. SOF_MISSING: beat after IMG_HEIGHT lines without SOF (that beat and following ones are dropped).
- Backpressure from m_axis propagates to s_axis only when STREAM_EN=1.
- IMG_WIDTH/HEIGHT/DIM check is a 2-clock pipeline: keep regs stable >=2 clocks before SOF.

## Architecture / latency
S0 (checker + URAM read issue, combinational on input beat) -> S1 (write gearbox 4px->9px) -> S2 (read gearbox 9px->4px, subtract) -> 2-entry output FIFO.
One phase counter (beat mod 9) drives both gearboxes: words are written at phases 2,4,6,8 and read at 0,2,4,6, so each word is read before it is overwritten (read leads write by >=2 beats; no same-address collision). Last word of a frame is zero-padded and flushed in one extra cycle. Whole pipeline stalls on one enable derived from registered FIFO state.
**Latency: 3 clocks** (s_axis handshake -> m_axis_tvalid), 1 beat/clk throughput.

## Resources (estimate, not synthesized)
28 URAM288 (read latency 2, inferred `ram_style="ultra"`), ~400-600 LUT, ~500 FF, 1 DSP (W*H multiply). No BRAM.

## Simulation
`make -C sim test` (sources `tools/xilinx_env.sh`, regenerates the regblock via `.venv` PeakRDL). Uses DEPTH_WORDS=64. Prints `ALL TESTS PASSED` and `VERIFY: PASS`.
