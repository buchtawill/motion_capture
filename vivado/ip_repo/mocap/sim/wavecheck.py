#!/usr/bin/env python3
"""Clock-edge wave invariant checker for tb_mocap_wrapper (independent of the TB self-checks).
Usage:  fst2vcd -f sim_out/tb_mocap_wrapper/tb_mocap_wrapper_<TEST>.fst | python3 wavecheck.py
Streams the VCD on stdin, samples ~20 port/FSM signals at each clk posedge using the values
stable BEFORE the edge, and prints counters + INV_* invariants as JSON. See
agents/PLAN_tb_modularization.md for what each invariant means and the baseline numbers."""
import sys, json
TOP = "tb_mocap_wrapper"
WANT = {  # short name -> hierarchical path (relative to TOP)
 "clk":"clk","rstn":"aresetn",
 "s_tv":"s_axis_tvalid","s_tr":"s_axis_tready","s_tu":"s_axis_tuser","s_tl":"s_axis_tlast","s_td":"s_axis_tdata",
 "m_tv":"m_axis_tvalid","m_tr":"m_axis_tready","m_tu":"m_axis_tuser","m_tl":"m_axis_tlast","m_td":"m_axis_tdata",
 "irq":"frame_done_irq_o",
 "fc":"dut.fc_state","ack":"dut.ack_pulse","fid":"dut.frame_id_q","drop":"dut.dropped_frames_q",
 "wb":"dut.write_bank_q","rb":"dut.read_bank_q","own":"dut.sw_owns_q",
}
FC_PUBLISH = 8
path2id, id2name, scope = {}, {}, []
f = sys.stdin
for line in f:
    t = line.split()
    if not t: continue
    if t[0] == "$scope": scope.append(t[2])
    elif t[0] == "$upscope": scope.pop()
    elif t[0] == "$var":
        name = t[4]; full = ".".join(scope + [name])
        path2id.setdefault(full, t[3])
    elif t[0] == "$enddefinitions": break
for k, p in WANT.items():
    full = TOP + "." + p
    if full not in path2id: sys.exit(f"MISSING signal {full}")
    id2name.setdefault(path2id[full], []).append(k)
cur = {k: "x" for k in WANT}
def iv(v):
    try: return int(v, 2)
    except ValueError: return None
st = dict(cycles=0, s_beats=0, m_beats=0, s_sof=0, m_sof=0, s_eol=0, m_eol=0,
          tready_low_cycles=0, m_sideband_glitch=0, irq_rises=0, irq_falls=0,
          publish_cycles=0, ack_pulses=0, ack_during_publish=0, fid_incs=0, drop_incs=0,
          reset_assertions=0, data_mismatch=0, x_on_outputs_after_reset=0, bank_flips=0)
fifo = []  # passthrough scoreboard: s beats in, m beats out (in-order)
prev = None; pend_edge = False; pre = None
def evaluate(v):
    global prev
    st["cycles"] += 1
    rst = v["rstn"] == "1"
    if prev is not None and prev["rstn"] == "1" and v["rstn"] == "0": st["reset_assertions"] += 1
    if rst:
        for k in ("s_tr","m_tv","irq"):
            if v[k] not in ("0","1"): st["x_on_outputs_after_reset"] += 1
        if v["s_tr"] == "0": st["tready_low_cycles"] += 1
        if v["s_tv"]=="1" and v["s_tr"]=="1":
            st["s_beats"] += 1; st["s_sof"] += v["s_tu"]=="1"; st["s_eol"] += v["s_tl"]=="1"
            fifo.append((v["s_td"], v["s_tu"], v["s_tl"]))
        if v["m_tv"]=="1" and v["m_tr"]=="1":
            st["m_beats"] += 1; st["m_sof"] += v["m_tu"]=="1"; st["m_eol"] += v["m_tl"]=="1"
            if fifo:
                exp = fifo.pop(0)
                if (iv(exp[0]), exp[1], exp[2]) != (iv(v["m_td"]), v["m_tu"], v["m_tl"]): st["data_mismatch"] += 1
            else: st["data_mismatch"] += 1
        if v["m_tv"]=="0" and (v["m_tu"]=="1" or v["m_tl"]=="1"): st["m_sideband_glitch"] += 1
        fc = iv(v["fc"])
        if fc == FC_PUBLISH: st["publish_cycles"] += 1
        if v["ack"] == "1":
            st["ack_pulses"] += 1
            if fc == FC_PUBLISH: st["ack_during_publish"] += 1
        if prev is not None and prev["rstn"]=="1":
            if prev["irq"]=="0" and v["irq"]=="1": st["irq_rises"] += 1
            if prev["irq"]=="1" and v["irq"]=="0": st["irq_falls"] += 1
            a, b = iv(prev["fid"]), iv(v["fid"])
            if a is not None and b is not None and b == a + 1: st["fid_incs"] += 1
            a, b = iv(prev["drop"]), iv(v["drop"])
            if a is not None and b is not None and b == a + 1: st["drop_incs"] += 1
            if prev["wb"] != v["wb"]: st["bank_flips"] += 1
    else:
        fifo.clear()  # reset flushes the passthrough FIFO
    prev = dict(v)
for line in f:
    c = line[0]
    if c == "#":
        if pend_edge: evaluate(pre)
        pend_edge = False; pre = dict(cur); continue
    if c in "01xzXZ":
        val, ident = c.lower(), line[1:].strip()
    elif c in "bB":
        val, ident = line[1:].split()
        val = val.lower()
    else: continue
    names = id2name.get(ident)
    if not names: continue
    for n in names:
        if n == "clk" and cur["clk"] == "0" and val == "1": pend_edge = True
        cur[n] = val
if pend_edge: evaluate(pre)
st["passthrough_inflight_at_end"] = len(fifo)
# derived invariants
st["INV_beats_equal"]       = st["s_beats"] - st["m_beats"] == st["passthrough_inflight_at_end"]
st["INV_sof_equal"]         = st["s_sof"] == st["m_sof"]
st["INV_eol_equal"]         = st["s_eol"] == st["m_eol"]
st["INV_no_data_mismatch"]  = st["data_mismatch"] == 0
st["INV_no_backpressure"]   = st["tready_low_cycles"] == 0
st["INV_no_sideband_glitch"]= st["m_sideband_glitch"] == 0
st["INV_publish_accounted"] = st["publish_cycles"] == st["fid_incs"] + st["drop_incs"]
st["INV_no_x_outputs"]      = st["x_on_outputs_after_reset"] == 0
print(json.dumps(st, indent=1))
