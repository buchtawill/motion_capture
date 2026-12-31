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
Parameter `DEPTH_WORDS` (default 4096*28 = 28 URAM banks, 114,688 words = 1,032,192 px;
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
Token pipeline (one token per accepted beat, global stall on one enable derived from registered FIFO state):
S0 (checker, combinational on input beat) -> S1 (write gearbox 4px->9px; read request registered) -> S2 (URAM read reg) -> S3 (URAM output reg) -> S4 (bank-select AND-OR, groups of 7) -> S5 (group OR -> `rdat_q`; read gearbox 9px->4px, subtract) -> 2-entry output FIFO.
One phase counter (beat mod 9) drives both gearboxes: words are written at phases 2,4,6,8 and read at 0,2,4,6, so each word is read before it is overwritten (read leads write by >=2 beats; no same-address collision). Last word of a frame is zero-padded and flushed in one extra cycle.
**Latency: 6 clocks** (s_axis handshake -> m_axis_tvalid; was 3 before banking), 1 beat/clk throughput.

### Banked frame store
The delay line is `N_BANKS = ceil(DEPTH_WORDS / BANK_WORDS)` independent memories of `BANK_WORDS x 72` bits, each inferred as exactly one URAM288 (`ram_style="ultra"`, no cascade). `BANK_WORDS = 4096` when `DEPTH_WORDS >= 4096` (default: 28 banks); for simulation-sized depths (`DEPTH_WORDS < 4096`) it is 16, so the testbench (DEPTH 64) has 4 banks and exercises bank switching (DEPTH_WORDS must be > 16).
Access is strictly sequential, so read and write each keep a pointer `{one-hot bank, in-bank offset}` that increments with the word counter (offset wraps -> bank one-hot rotates) and resets to bank 0 / offset 0 at SOF, exactly where the old flat word address reset. No wide address compare/decode on the RAM side.
- Write: gearbox -> `wq` regs -> `wm` regs (we, offset, one-hot bank, data) -> bank `i` writes when `wm_we_q & wm_bank[i]`. No combinational path from the frame checker / register file into any bank. The write is not gated by the stall enable (a stalled write is just repeated with identical data; reads only occur on enabled edges).
- Read: pointer registered at S1; each bank read reg -> output reg (absorbed into URAM OREG) -> one-hot AND-OR with a 2-delayed copy of the bank select (7:1 groups, registered) -> OR of groups (registered). Never relies on same-address read/write collision; the write path was delayed by the same one stage as the read request, so the read-before-write margins are unchanged (min-frame flush margin 1 edge, same as before).

## Resources (routed, Vivado 2024.1, KV260, 200 MHz, as built into kv260_ov9281_img_diff)
img_diff_wrapper_0: 1984 LUT (1918 logic + 24 LUTRAM + 42 SRL), 1444 FF, 28 URAM288 (one per bank, cascade height 1, no CAS_* in timing paths), 1 DSP48E2, 0 BRAM. Worst img_diff setup path: +0.762 ns (wm_data_q -> bank DIN_B, 0 logic levels); whole-design clk_out200 WNS +0.623 ns is in the system_ila (not img_diff).

## Simulation
`make -C sim test` (sources `tools/xilinx_env.sh`, regenerates the regblock via `.venv` PeakRDL). Uses DEPTH_WORDS=64 (4 banks x 16 words); group [i] covers bank crossings, full-memory wrap, partial last words and random backpressure/gaps across banks. Prints `ALL TESTS PASSED` and `VERIFY: PASS`.
