# PLAN — Testbench modularization (mocap_wrapper first)

Started 2026-11-13. Status: **Phase 1 DONE (mocap_wrapper split + validated)**;
**Phase 3 partial: `ack_race` test + RTL fix DONE (sim-verified, uncommitted) —
DO NOT SHIP the fix without the IRQ-sensitivity change (see Phase 3 below).**
Phases 2, 3 (rest), 4 open.

## Why

`vivado/ip_repo/mocap/sim/tb_mocap_wrapper.sv` was one 1340-line module:
reusable infrastructure (lines 36–659) followed by one `initial begin :
test_seq` that ran Groups A–G back-to-back. Consequences:

- No way to run one test; every iteration recompiled and replayed the whole
  ~66 ms suite (Group G alone is ~28 ms of sim time).
- Groups shared DUT state (bank parity, FRAME_ID, DROPPED_FRAMES, sticky
  STATUS bits) so one failure could cascade and hide its root cause.
- One global 100 ms watchdog, bumped for Group G, which masked hangs in A–F.
- Adding the directed tests the `blob_detect_rle` arch review asked for
  (`INVESTIGATION_blob_detect_rle_review.md`) meant editing the monolith.

## Decision: `include`-based split, not UVM, not (yet) an interface

- **UVM:** xsim 2024.1 does ship UVM 1.2 (`xvlog -L uvm`, `xelab -L uvm`),
  but rejected: one DUT, one engineer, directed tests, and the Python golden
  models are already a stronger scoreboard than UVM would add. Cost would be
  ~1000–1500 lines of agent/sequencer boilerplate plus slower sims.
- **Interface (`mocap_if.sv`) deferred:** infra tasks share module state
  (`frame_mem`, pass/fail counters, `idle_sideband_err`) and there are 6
  backdoor `dut.` hierarchical refs (one inside `stream_frame`). Keeping
  everything in one module scope via `` `include `` made the move verbatim and
  zero-risk. Interface extraction is Phase 2.

## Phase 1 — what was built (mocap/sim/)

| File | Lines | Content |
|---|---|---|
| `tb_mocap_wrapper.sv` | 198 | top: includes, test table + budgets, `run_test`, `+TEST=` dispatcher, per-test summary, backstop |
| `mocap_env.svh` | 628 | original lines 36–659 **byte-identical** (+4-line header) |
| `tests/test_regs.svh` | 43 | Group B (reset defaults, HIST/BLOB autoinc+wrap) |
| `tests/test_datapath.svh` | 64 | Group A |
| `tests/test_edge_frames.svh` | 58 | Group D |
| `tests/test_pingpong.svh` | 73 | Groups C1 + C4 |
| `tests/test_ownership.svh` | 168 | Groups C2 + C3 (C3 nested in C2) |
| `tests/test_reset.svh` | 36 | Group E |
| `tests/test_cycle_cnt.svh` | 61 | Group F |
| `tests/test_fifo_ovfl.svh` | 157 | Group G |
| `run_regression.sh` | 22 | compile once, one xsim per test, PASS/FAIL table, nonzero exit on fail |
| `wavecheck.py` | — | clock-edge wave invariant checker (below) |
| `Makefile` | 131 | `TEST ?= all`, `-i $(SIM_DIR)`, `run`, `test-list`; `sim_fst` = `run` |

`run_test(name, budget, idx)`: idle all TB-driven bus signals (+`bp_enable`) →
`hw_reset()` → CMD.RESET → fork body vs per-test watchdog, `join_any`,
`disable fork` → per-test line with pass/fail/sideband deltas. Unknown `TEST`
→ `$fatal` (so a typo can't report SUCCESS with zero checks). Summary still
prints the exact `Results:` / `SUCCESS: ALL TESTS PASSED` lines scripts grep.

Order coupling: **no setup had to be added** — every group after regs already
began with its own `hw_reset()` + `arm_continuous(...)`.

Watchdog budgets (≈3× measured, min 2 ms): regs 2 ms, datapath 6, edge_frames
52, pingpong 35, ownership 18, reset 6, cycle_cnt 2, fifo_ovfl 84; backstop =
sum + 5 ms.

### Usage
```bash
cd vivado/ip_repo/mocap/sim
make sim                       # clean + compile + all tests (TEST=all)
make compile && make run TEST=pingpong   # iterate on one test, no recompile
make test-list
./run_regression.sh            # each test in its own xsim
make verify                    # all + cosim vs Python goldens
fst2vcd -f sim_out/tb_mocap_wrapper/tb_mocap_wrapper_all.fst | python3 wavecheck.py
```
Outputs: `sim_out/tb_mocap_wrapper/xsim_<TEST>.log`, `tb_mocap_wrapper_<TEST>.fst`
(was `tb_mocap_wrapper.fst`; nothing in the repo referenced the old name).

## Phase 1 — validation (2026-11-13)

Baseline captured from the unmodified TB before any change: **55 passed / 0
failed**, cosim blob `PASS: RTL output matches model.`, hist `MATCH`.

| Check | Result |
|---|---|
| `mocap_env.svh` vs original 36–659 | identical (diff = header only) |
| Test bodies vs original groups | verbatim; only diffs are per-test local decls (`rdata`, `irq_ok`) |
| Check-call sites (labels) | 45 sites, identical multiset |
| `make verify` (independent re-run) | 55/0, all 8 PASS, blob PASS, hist MATCH, 4m06s wall |
| `run_regression.sh` | regs 11 · datapath 8 · edge_frames 5 · pingpong 12 · ownership 7 · reset 5 · cycle_cnt 4 · fifo_ovfl 3 = **55** |
| xvlog/xelab/xsim warnings | 0 (baseline also 0) |

### Wave validation (`wavecheck.py`)
Independent of the TB's self-checks: samples ports + `dut.fc_state`,
`ack_pulse`, `frame_id_q`, `dropped_frames_q`, bank/ownership regs at each clk
posedge. Calibrated on baseline: 13,291,845 cycles × 5 ns = 66.459 ms =
baseline `$finish` time exactly.

Invariants (all TRUE on baseline, on split `all`, and on every per-test FST):
in-order bit-exact passthrough scoreboard, SOF/EOL counts in==out, zero
`s_axis_tready`-low cycles, zero m_axis sideband glitches, every `FC_PUBLISH`
cycle accounted for by exactly one FRAME_ID or DROPPED_FRAMES increment, no X
on outputs after reset.

Baseline vs split `all` — the ONLY differing counters:
- `reset_assertions` 10 → 17 (+7 = per-test resets; t=0 reset is x→0, uncounted)
- `cycles` 13,291,845 → 13,294,831 (+2,986 ≈ 7×420-cycle `hw_reset` + 8 CMD.RESET writes)

Identical: 2,304,000 beats, SOF 30, EOL 12,800, 22 publishes = 17 FRAME_ID +
5 drops, 17 IRQ rises, 16 ACKs, 18 bank flips. Per-test FSTs sum to the same
totals (beats 2,304,000; publishes 22; FRAME_ID 17; drops 5).

**Coverage gap surfaced:** `ack_during_publish = 0` in every run — the
`ack_pulse` vs `FC_PUBLISH` same-cycle race (`mocap_top.sv:712` gives ACK
priority; `FC_PUBLISH` is 1 cycle) is never exercised. A coincident ACK
silently loses the publish: no FRAME_ID bump, no IRQ, no DROPPED_FRAMES.

## Other testbenches re-run 2026-11-13 (unchanged by this work)

| TB | Result |
|---|---|
| `ip_repo/gfi` `make verify` | 25/0 PASS |
| `ip_repo/blob_detect_rle` `make verify` | cosim 7/7 PASS |
| `ip_repo/blob_detect_grid` `make sim` | 5/0 PASS (needed `rdl/ make rtl`; `rdl_out` is gitignored) |
| `kv260_ov9281/src/sim` tb_isp_histogram | 26/0 PASS |
| tb_stream_fifo | 32/0 PASS |
| tb_isp_math | 66/0 PASS |
| **tb_frame_rate** | **FAIL — stale, tests wrong DUT** (see below) |
| **mocap tb_mocap_wrapper_v** | **9 pass / 9 fail — pre-existing** (identical on clean HEAD `ddc25d5`) |

Pre-existing problems found (NOT fixed — each is its own change):
1. **`tb_mocap_wrapper_v` stale since `3ec77ec`.** Streams right after arm;
   since `e00ff6c` (SOF-gated snoop) frame 1's SOF arrives before
   `FC_WAIT_SOF`, frame is skipped → IRQ timeout, then FRAME_ID 1 where 2
   expected. The main TB got the `wait (fc_state == FC_WAIT_SOF)` fix, `_v`
   didn't. Hypothesis consistent with all 9 failures; not yet confirmed in sim.
2. **`tb_frame_rate` binds to the wrong module.** It instantiates
   `isp_wrapper` expecting the frame-rate counter map (CTRL/STATUS/CYCLE_COUNT
   at 0x0/0x4/0x8), but `isp_math_top.sv:34` declares `module isp_wrapper`, so
   it silently elaborates the ISP math top. `frame_rate_counter.sv` is not in
   its SRCS. Decide: retire it, or rename the module collision.
3. **`kv260_ov9281/src/sim/Makefile` never sources Vivado** (calls `xvlog`
   bare). Works only with `settings64.sh` pre-sourced.
4. **`blob_detect_grid` `make verify` broken:** `model` target calls
   `blob_detect_grid_model.py` without required `--input/--width/--height`.
5. **TB tests 64/64; the BD ships 32/32** (`mocap_env.svh` `MAX_BLOBS`/
   `MAX_RUNS_PER_ROW` = 64; `system.tcl` = 32). Deployed config is unsimulated.
6. `wave_vcd.tcl` logs `get_objects -r /*` → 4.1 GB VCD per `all` run.

## Phase 3 (partial) — ACK/PUBLISH race: test-first fix (2026-11-13)

**Bug** (`mocap_top.sv` ownership block): `ack_pulse` had priority over the
1-cycle `FC_PUBLISH`. An ACK landing on that cycle silently lost the publish —
no FRAME_ID++, no IRQ, no DROPPED_FRAMES++, write_bank not flipped. Also hit by
a stray ACK with nothing owned.

**Test** `tests/test_ack_race.svh` (13 checks): real AXI frontdoor ACK,
self-calibrated — measures L (AXI write→`ack_pulse`, =3) and P (COPY entry→
PUBLISH, =12 = 10 blobs + 2) on frame A, then launches frame B's ACK at
`cB + P − L` from a negedge. Non-vacuous: asserts `ack_pulse ∧ FC_PUBLISH`
actually coincided, and fails if P−L<1. Semantics pinned: a coincident ACK
drops nothing (DROPPED_FRAMES==0; the bank really was freed).

**Fail-first, proven twice** (agent run + independent clean-HEAD worktree,
cycle-identical: ack=publish=cycle 770392): 6 pass / **7 fail** — IRQ 0,
RESULTS_VALID 0, FRAME_ID 1 (exp 2), READ_BANK not flipped, publish cycles 2 ≠
FRAME_ID+DROPPED 1, liveness FRAME_ID 2 (exp 3: frame B lost permanently).
`wavecheck.py` (written before the test) independently flags it:
`INV_publish_accounted = False`, 3 publishes vs 2 FRAME_ID incs.

**Fix**: ownership block rewritten in project FSM style (`always_comb` `_d`
next-state + `always_ff` register-only). ACK clears, THEN (not else) PUBLISH
evaluates "free" as `!(sw_owns_q && !ack_pulse)` and its publish assignments
override the ACK's clears. All non-coincident behavior identical (case-by-case
review). Safe: whenever `sw_owns_q=1`, write_bank != read_bank.

**Verified post-fix** (independent run): `make verify` **68/0** (55 + 13),
blob PASS, hist MATCH, 0 warnings; `ack_race` 13/0; wavecheck all invariants
OK (3 publishes = 3 FRAME_ID incs). vs baseline only test-added activity moved.

### ⚠ Blocker before shipping: IRQ is EDGE_RISING, but it is a latched level
`mocap_wrapper.v:70` `SENSITIVITY EDGE_RISING` → `pl.dtsi` `interrupts =
<0 92 1>` (1 = edge). Post-fix, in the coincident cycle the ACK clears and the
publish re-sets `frame_done_irq_q`, so the line **stays high — no new rising
edge for frame B** (waves: 3 publishes, 2 rises). `mocap-hdmi-drm` (the only
`arm_irq()` user; nothing uses `wait_frame()`) does poll→drain→read→`ack()`→
`arm_irq()`→poll and never re-checks STATUS ⇒ B never handled, never ACKed,
every later frame overruns, line never toggles ⇒ stall until the watchdog.
Pre-fix the same event lost ONE frame and self-healed. So the RTL fix alone is
a regression on HW for this (rare) event. Remedies:
1. **LEVEL_HIGH** (recommended — it IS a latched, SW-cleared level): change the
   attribute, regen BD/XSA, `make config` → expect `<0 92 4>`. uio_pdrv_genirq
   re-fires on `arm_irq()` if the line is still high; the app's ack-before-arm
   order is already correct for level. Needs HW validation.
2. SW defence (works with edge, no rebuild): in the drm loop after
   `ack(); arm_irq();` re-check `frame_done_pending()` and process again — the
   pattern `wait_frame()` already uses.
Same EDGE-vs-level issue was flagged for `blob_detect_rle` in the arch review.
Full write-up: `agents/README_mocap_irq_sensitivity.md`.

## Next phases

- **Phase 2 — interface + shared infra.** Extract AXI-Lite/AXIS BFMs into
  `mocap_if.sv`; share with `tb_mocap_wrapper_v` (fixes the duplicated bus
  tasks and finding 1 at once). Hoist the five copy-pasted sim Makefiles into
  `vivado/ip_repo/sim_common.mk`.
- **Phase 3 — new directed tests** (now cheap: one file in `tests/` + one row
  in the test table): ~~`test_ack_race`~~ (done, above), comb/W-shaped frames (lost-merge bug),
  bottom-right-corner run (dropped-last-row bug), 3-runs-in-last-beat. Also run
  the suite at 32/32 via a param override.
- **Phase 4 — stimulus manifest.** Replace the magic-index `frame_files[13]`
  table (holes at 4, 6, 8, 9) with a `frames.manifest` emitted by
  `gen_stimulus.py`; scope `wave_vcd.tcl` down.
- Then apply the same split to the other large TBs (`tb_isp_math` 757 lines,
  `tb_isp_histogram` 547, `tb_blob_detect_grid` 534).
