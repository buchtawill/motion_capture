# AAR — mocap_wrapper area optimization (2026-12-27)

Scope: `vivado/ip_repo/mocap` (mocap_top / mocap_wrapper) and the shared blocks it instantiates:
`common/stream_fifo.sv`, `blob_detect_rle/hdl/{run_extractor,row_merger,blob_table}.sv`, `gfi/hdl/gfi.sv`.
Config measured: the shipped kv260 generics **MAX_BLOBS=32, MAX_RUNS_PER_ROW=32**, part xck26-sfvc784-2LV-c,
200 MHz, out-of-context synthesis (`make -C vivado/ip_repo/mocap/sim synth`, `scripts/ooc_synth.tcl`).
Testbench / verification infrastructure: see `PLAN_mocap_tb_rearch.md`.

## Result

| Step | Change | LUT | FF | RAMB18 | OOC WNS |
|---|---|---|---|---|---|
| start | after the 5 bug fixes below | 26,116 | 19,242 | 11 | +1.579 ns |
| 1 | `stream_fifo`: storage write out of the async-reset process -> LUTRAM | 25,128 | 15,752 | 11 | +1.579 |
| 2 | `blob_table`: every array a single-write-port RAM | 3,921 | 4,895 | 11 | +1.579 |
| 3 | `row_merger`: bank-swapped run buffer -> LUTRAM | 3,555 | 2,474 | 11 | +1.579 |
| 4 | `gfi`: one BRAM per line buffer + sliding window | **3,550** | **2,594** | **5** | +1.579 |

-86% LUT, -87% FF, -6 RAMB18; device LUT use ~22% -> ~3%. Every step is **cycle-identical** to the RTL before it
(see Verification) and timing is unchanged (critical path is elsewhere).

Per-block after step 4: blob_table 949 LUT / 300 LUTRAM / 800 FF; mocap_regs 900 / 317 FF (untouched);
gfi 692 / 363 FF / 3 RAMB18; row_merger 163 / 48 LUTRAM / 163 FF; u_in_fifo 89 / 40 LUTRAM / 19 FF.
Baseline before the work: blob_table alone was 22,146 LUT / 11,636 FF (85% of the IP).

## Root causes (from the synth log, `Synth 8-4767 ... dissolved into registers`)

Every large block was a memory Vivado could not infer as RAM, so it became flip-flops plus wide read muxes:

1. **Memory written inside an async-reset `always_ff`** -> "RAM is sensitive to asynchronous reset signal".
   Hit: `stream_fifo.mem` (all 4 FIFO instances), `blob_table.result_ram/parent/rank`.
2. **Several writes to one array in one process** (different addresses/states) -> "RAM has multiple writes via
   different ports in same process". Hit: the 7 `blob_table` descriptor arrays (clear, accumulate, merge into the
   surviving root, *and* zeroing the merged-away root in the same cycle).
3. **Whole-array copy in one cycle** (`for` loop assigning every entry) -> can only be registers.
   Hit: `row_merger` RM_ROW_SWAP copying `curr_*` into `prev_*`.
4. **Replicated BRAMs for parallel read ports** (not a dissolve, just wasteful): `gfi` kept 3 copies of each of its
   3 line buffers (left/centre/right neighbour) = 9 RAMB18.

## RTL rules (apply to new code in this repo)

- Write memories in their **own `always_ff @(posedge clk)` with no reset**. Keep pointers/counters/FSM in the
  reset process.
- **One write port per memory**: drive `we/waddr/wdata` from a combinational block keyed on FSM state; states
  that write the same memory must be mutually exclusive.
- Don't clear entries a reader can never see: if validity comes from a count or a parent==self test, skip
  the per-entry clear (it adds a write port).
- No whole-array copies: double-buffer by **flipping a bank bit** and addressing `{bank, idx}`.
- Async-read (LUTRAM) results feeding arithmetic should pass through a pipeline register (the existing `*_RD`
  states already did this, which is why the cycle count didn't change).
- After synthesis, `grep dissolved` the log: `make synth` / `scripts/step_check.sh` print it; expect none.

## The four changes

1. **stream_fifo** (`common/stream_fifo.sv`): `mem` write moved to a non-reset process. Async read and the
   valid-gated output (`m_data = m_valid ? mem[rd_ptr] : '0`, the idle-sideband fix) unchanged.
2. **blob_table** (`blob_detect_rle/hdl/blob_table.sv`):
   - 7 descriptor arrays -> one packed 160-bit `desc_t desc_mem[]` (`ram_style="distributed"`), 1 write port,
     2 async read ports (A: find_root / root_a / flat_idx muxed by state; B: root_b) -> merges still read both
     roots in one cycle.
   - `parent`, `rank`, `result_ram`: each one write port in the shared non-reset process.
   - Port-control `always_comb`: BT_CLEAR writes init; BT_ACCUM writes find_root; BT_MERGE_UF writes only the
     surviving root (+ parent of the losing root, + rank on ties); BT_FLAT_EMIT writes result_ram.
   - **Merged-away root no longer zeroed** (flatten only emits `parent == self`, so it is never read).
   - **result_ram no longer cleared per frame** (`blob_count` bounds the valid entries). Behaviour change: a
     BLOB_ADDR read at or above BLOB_COUNT now returns stale data instead of 0 (SW reads below BLOB_COUNT only).
   - FSM states, ports, and per-op cycle counts unchanged.
3. **row_merger** (`blob_detect_rle/hdl/row_merger.sv`): `prev_*`/`curr_*` -> one `run_ent_t run_mem
   [0:2*2**RUN_W-1]` (xs, xe, bid; 39 b), prev = bank `bank_sel`, current = `~bank_sel`; RM_ROW_SWAP flips
   `bank_sel` (prev_count = 0 if the rows aren't adjacent). Write in RM_EMIT (`run_we`), async read in RM_SCAN_RD
   into the existing `ps_*_q`.
4. **gfi** (`gfi/hdl/gfi.sv`): `b0/b1/b2` one BRAM each. Each EMIT step reads the right neighbour (word c+1,
   clamped); centre/left are the previous read and previous centre. The read address is 0 during RECV and in the
   drain steps after an EMIT pass, which primes word 0 so column 0's window (left = centre = word 0) is ready on
   the first step, including the bottom-replicate pass. Pipeline depth/stalling unchanged.

## Bug fixes made just before (same session; exposed by the new tests)

All shared with mocap_top; tests `lost_merge`, `last_row`, `last_beat`, `blob_overflow`, `fifo_ovfl`.

| Bug | Fix |
|---|---|
| Lost merges: row_merger held one pending merge; a run bridging 3+ labels split the blob | RM_MERGE entered from the scan: each extra differently-labelled overlap is sent immediately, scan resumes after merge_ready |
| Last-row runs dropped / phantom in next frame: flatten started while the last runs were still in run_extractor / row_merger | `bt_flatten_start = FC_FINALIZE && !re_run_valid && rm_idle` (new `row_merger.idle` output); `clear` returns row_merger to IDLE from any state |
| Third run in a beat dropped: run_extractor buffered 2 runs/beat (max is 3) | 3-entry output buffer; packed `run_t` struct also fixes `run_last_in_row` always reading 0 (49/50-bit slice bug) |
| Blob-ID overflow emitted runs with a stale ID | RM_ALLOC drops the run (not emitted, not kept for the next row), matching the model |
| After FIFO overload at 32/32 the blob path stayed column-shifted (x=100 read 576, 572, ...) | `gfi` got a `clear` input (driven by `re_clear`): a force-resynced frame left GFI mid-row/mid-EMIT and its stale output became the next frame's first pixels |

Cost of the fixes: +104 LUT / +49 FF. Not applied: `blob_detect_rle_top` (standalone top) still flattens at
FINALIZE entry without the idle gating; `blob_count` is 7 bits (128 blobs would read 0; irrelevant at 32/64).

## Verification method

Per step (`vivado/ip_repo/mocap/sim/scripts/step_check.sh <tag>`, ~5 min regress + ~3 min synth):
1. `make regress REGRESS_SEED=1` at 32/32, per-test SIM TIME diffed against `build/cycles_ref.txt` ->
   identical = cycle-exact refactor.
2. `make sweep` (32/32, 64/64, random seeds) + `make regress TOP=wrapper`: bit-exact vs the Python goldens.
3. `make synth` at 32/32 (retried up to 3x).
GFI step additionally: `tb_gfi` with the filter enabled (the mocap regression runs GFI in bypass only):
25/25 bit-exact vs `gfi_model.py`, all timestamps identical to the pre-change run.

## Gotchas found

- **xsim `$urandom` is not a stable stimulus source across RTL changes**: the same `+SEED` produced different
  beat timing after an RTL edit (thread RNG seeding depends on the design's process layout), which made step 2
  look ~145 cycles different. Stimulus jitter now uses a TB-owned xorshift seeded by `+SEED`
  (`axis_src.next_rand`). Confirmed by building the old blob_table against the same TB: all 14 tests identical.
- `+FC_TRACE` (tb_top) prints every FC state change with its time; used to localise timing differences.
- Vivado on this Windows host intermittently fails with `couldn't read file ...` (its own install files or
  `.Xil` temp files). Transient; retry. `make synth` now deletes old reports first so a failed run can't be
  mistaken for a result.
- Earlier "keep `row_merger` in mind for RAM" guesses were wrong on magnitude: measure with the hierarchical
  report first (`util_hier.rpt`) — blob_table, not row_merger, was the problem.

## Left on the table (deliberately)

- `mocap_regs` (PeakRDL regblock) 900 LUT / 317 FF, incl. the 4 reserved DMA registers (128 FF). Kept by
  decision: small relative to the rest.
- Flatten directly into mocap_top's blob double-buffer (`wrapper_blob_buf`) and delete `result_ram` + FC_COPY:
  saves 32x160 bits of storage and shortens end-of-frame latency. Not cycle-identical, so not done here.
