# Investigation — Architectural review of `blob_detect_rle`

Date: 2026-11-12. Method: read-only code review (no Vivado/xsim on the review
machine, nothing was simulated). Entry point was
`vivado/ip_repo/blob_detect_rle/hdl/blob_detect_rle_wrapper.v`; reviewed with
`blob_detect_rle_top.sv`, `run_extractor.sv`, `row_merger.sv`, `blob_table.sv`,
`stream_fifo.sv`, the RDL, the Python model, the testbench, and
`agents/AAR_blob_detection.md`.

All findings are from reading the code and are unverified in simulation or
hardware. Items marked (shared) live in modules also used by
`vivado/ip_repo/mocap/hdl/mocap_top.sv`.

## Framing

- `blob_detect_rle_top.sv` + `blob_detect_rle_wrapper.v` are a predecessor of
  `mocap_top.sv` and are not instantiated in any block design. `mocap_top` fixed
  several issues below that were never back-ported.
- The wrapper hardcodes `MAX_BLOBS=128`, `MAX_RUNS_PER_ROW=640`, the config the
  AAR measured at ~89k LUTs (`blob_table`) and ~50k FFs (`row_merger`) on a
  117k-LUT device.

## Resource usage

The cost is storage built as FF arrays that could be RAM.

1. **`row_merger` row buffers** (shared). `RM_ROW_SWAP` copies all `curr_*` into
   `prev_*` in one cycle (`row_merger.sv`, RM_ROW_SWAP case), forcing FFs. The
   README calls it a BRAM ping-pong; it is a copy. Fix: one memory of
   `2*MAX_RUNS_PER_ROW` addressed `{bank, idx}`, flip the bank bit at row
   boundary. `RM_SCAN_RD` already registers the read, so no FSM change. Saves
   ~50k FFs and the 640:1 mux; allows going back to 640 runs/row.
2. **`blob_table` descriptor arrays** (shared; ~694 LUT/blob). Two things block
   RAM inference, both removable:
   - `BT_MERGE_RD` reads two addresses in one cycle -> read root_a then root_b
     in two cycles (merges are rare).
   - `BT_MERGE_UF` writes two addresses; the second (zeroing the loser) is
     redundant since flatten skips non-roots via `parent[i]==i`.
   - Conditional bbox writes become a full-word write of computed min/max.
   Result: a few hundred LUTs as LUTRAM, or ~3 RAMB36.
3. **`parent`/`rank`**: small async-read LUTRAMs with one muxed read address.
   Latch `rank` when a find terminates instead of reading both in `BT_MERGE_RD`.
4. **Clear pass**: `in_is_new` is plumbed into `blob_table` but unused. Use it to
   initialise a descriptor on first run (and `parent[id]=id`, `rank=0` at
   allocation); then `BT_CLEAR` and `result_ram` zeroing can go.
5. **Smaller**: coordinates are 16 bits where 11 suffice (add `COORD_W`);
   flatten always walks `MAX_BLOBS` entries rather than allocated count; two
   16-deep FIFOs on a passthrough that needs at most a register slice.

## Correctness problems

Shared modules (also affect `mocap_top`):

- **Lost merges.** `row_merger` holds one pending merge. A run bridging 3+
  differently-labelled previous-row runs overwrites the earlier merge, so the
  blob splits. The Python model unions every overlap, so RTL and model
  disagree. Tests only use circles, which never trigger it.
- **Last-row runs can be dropped.** `frame_done` fires one cycle after the last
  beat while a right-edge run on the last row may still be in `row_merger`.
  Flatten can start first; the run then sits in `RM_EMIT` (not left by `clear`)
  and is delivered into the next frame as a phantom.
- **`run_last_in_row` always 0.** Entry declared 50 bits, concat is 49, flag set
  at bit 49, unpacked from bit 48 (`run_extractor.sv` ~lines 55, 109, 127, 137).
  Unused, so unnoticed. Delete or use a packed struct.
- **Third run in a beat dropped.** Last beat of a row can yield two closed runs
  plus the end-of-row flush; buffer holds two.
- **Overflow handling.** On blob-ID overflow the run is still emitted with a
  stale ID; run-buffer overflow drops silently without setting `overflow`;
  `blob_count` is 7 bits so 128 blobs reads as 0.

Standalone top only:

- **Stream stalls when detector idle**: `s_ready` depends on `re_enable`, so
  IDLE/FINALIZE/DONE backpressure video (`mocap_top` snoops instead).
- **START mid-frame**: extractor enabled in `ST_WAIT_SOF` counts pre-SOF beats
  as pixels; a completed run wedges since `row_merger` is not yet enabled.
- **Finalize can hang**: `bt_flatten_start` is a one-cycle pulse, lost if
  `blob_table` is busy (`mocap_top` holds it level; that does not fix the
  dropped-run race above).
- **Auto-increment unusable**: fires on `BLOB_COUNT_RD` (first field), so an
  ascending read gets the other six fields from the next blob. TB disables it.
  Also hand-decodes `araddr == 6'h14`; use PeakRDL `swacc` on the last field.

## Cleanliness / readability

- Parameters not real: `BLOB_W` unused, `[6:0]`/`8'd` hardcoded;
  `AXIS_DATA_WIDTH` exposed but extractor fixed at 32. Wrapper should expose
  `MAX_BLOBS`/`MAX_RUNS_PER_ROW` as `parameter integer` like `mocap_wrapper.v`.
- Reset style: arrays and unreset pipeline regs share async-reset `always_ff`
  blocks, hindering RAM/DSP packing. Separate no-reset datapath/memory block;
  use sync reset.
- Dead code: `out_wr_count`, `cur_last`, `w_is_new`, `in_pix_tlast`,
  `in_fifo_empty`, `out_fifo_empty`.
- Duplication: `hdl/stream_fifo.sv` vs `common/stream_fifo.sv` (differ);
  file-scope `import` in the top pollutes `$unit`.
- `CTRL` mixes sticky config with pulses (the problem fixed in `mocap` by the
  CTRL/CMD split).
- IRQ declared `EDGE_RISING` in the wrapper but is a held level -> `LEVEL_HIGH`.
- Stale docs: README claims BRAM ping-pong, path compression, descriptor BRAM;
  RDL comments say `THRESHOLD` is `[15:8]` but the TB uses `[11:4]`.

## Suggested order

1. Decide whether the standalone top/wrapper should exist; prefer deleting, or a
   thin shell over the `mocap_top` structure, over maintaining two tops.
2. Fix the merge queue and end-of-frame drain; add comb/W-shaped and
   bottom-right-corner frames to `gen_stimulus.py` (and confirm the first two
   bugs in simulation before fixing).
3. Convert row buffers to ping-pong RAM, then the descriptor table to RAM.
4. Clean up parameters, structs, reset style.

## Open verification (needs Vivado/xsim)

Every correctness item above should be reproduced with a directed testbench
before being fixed. Resource estimates should be re-measured with
`kv260_ov9281/build_synth_impl.tcl` after each storage change.
