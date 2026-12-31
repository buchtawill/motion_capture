`timescale 1ns / 1ps
// Self-checking testbench for img_diff (wrapper + top). Small URAM depth.
module tb_img_diff;
    localparam int DEPTH = 64;                 // 576 px capacity
    localparam int MAXPX = DEPTH * 9;

    logic aclk = 0, aresetn = 0;
    always #5 aclk = ~aclk;

    // AXI-Lite
    logic [4:0]  awaddr = 0, araddr = 0;
    logic        awvalid = 0, wvalid = 0, arvalid = 0;
    logic        awready, wready, arready, bvalid, rvalid;
    logic [31:0] wdata = 0, rdata;
    logic [1:0]  bresp, rresp;
    // streams
    logic [31:0] s_tdata = 0; logic s_tuser = 0, s_tlast = 0, s_tvalid = 0, s_tready;
    logic [31:0] m_tdata; logic [3:0] m_tkeep; logic m_tuser, m_tlast, m_tvalid, m_tready = 1;

    img_diff_wrapper #(.DEPTH_WORDS(DEPTH)) dut (
        .aclk(aclk), .aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(3'b0), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(araddr), .s_axi_arprot(3'b0), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1),
        .s_axis_tdata(s_tdata), .s_axis_tuser(s_tuser), .s_axis_tlast(s_tlast),
        .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
        .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tuser(m_tuser),
        .m_axis_tlast(m_tlast), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready));

    int pass_cnt = 0, fail_cnt = 0;
    task automatic check(input bit ok, input string msg);
        if (ok) pass_cnt++; else begin fail_cnt++; $display("  FAIL: %s  @%0t", msg, $time); end
    endtask

    // ---------------- AXI-Lite master ----------------
    task automatic axi_write(input [4:0] a, input [31:0] d);
        bit aw_d = 0, w_d = 0;
        awaddr <= a; awvalid <= 1; wdata <= d; wvalid <= 1;
        while (!(aw_d && w_d)) begin
            @(posedge aclk);
            if (awvalid && awready) begin awvalid <= 0; aw_d = 1; end
            if (wvalid && wready)   begin wvalid  <= 0; w_d  = 1; end
        end
        do @(posedge aclk); while (!bvalid);
    endtask
    task automatic axi_read(input [4:0] a, output [31:0] d);
        bit ar_d = 0;
        araddr <= a; arvalid <= 1;
        while (!ar_d) begin
            @(posedge aclk);
            if (arvalid && arready) begin arvalid <= 0; ar_d = 1; end
        end
        do @(posedge aclk); while (!rvalid);
        d = rdata;
    endtask

    localparam [4:0] A_CTRL = 0, A_W = 4, A_H = 8, A_ERR = 12, A_FC = 16, A_MAXP = 20;
    task automatic setup(input bit sen, input bit den, input int w, input int h);
        axi_write(A_W, w); axi_write(A_H, h); axi_write(A_CTRL, {30'd0, den, sen});
        repeat (8) @(posedge aclk);
    endtask
    logic [31:0] last_rd;
    task automatic rd(input [4:0] a); axi_read(a, last_rd); endtask
    task automatic wr32(input [4:0] a, input [31:0] d); axi_write(a, d); endtask

    // ---------------- output monitor ----------------
    typedef struct { logic [31:0] d; logic u, l; } beat_t;
    beat_t outq[$];
    int bp_pct = 0;
    always @(posedge aclk) begin
        if (m_tvalid && m_tready) outq.push_back('{m_tdata, m_tuser, m_tlast});
        m_tready <= ($urandom_range(99) >= bp_pct);
    end
    check_keep: assert property (@(posedge aclk) m_tvalid |-> m_tkeep == 4'hF);

    // input drops counter (stream_en=0 test)
    int s_acc = 0;
    always @(posedge aclk) if (s_tvalid && s_tready) s_acc++;

    // ---------------- stimulus ----------------
    typedef byte unsigned img_t[$];
    img_t model_prev;  // previous good frame as the TB models it
    int gap_pct = 0;

    function automatic img_t rand_img(int n);
        img_t q; for (int i = 0; i < n; i++) q.push_back($urandom_range(255)); return q;
    endfunction

    task automatic send_beat(input [31:0] d, input bit u, input bit l);
        while ($urandom_range(99) < gap_pct) @(posedge aclk);
        s_tdata <= d; s_tuser <= u; s_tlast <= l; s_tvalid <= 1;
        forever begin @(posedge aclk); if (s_tready) break; end
        s_tvalid <= 0; s_tuser <= 0; s_tlast <= 0;
    endtask

    // send w x h frame; short_row>=0: that line has one beat fewer (tlast early)
    // extra_lines: additional lines beyond h (no SOF). nolast_row>=0: tlast missing on that line
    task automatic send_frame(input img_t img, input int w, input int h,
                              input int short_row = -1, input int extra_lines = 0, input int nolast_row = -1);
        int idx = 0;
        for (int r = 0; r < h + extra_lines; r++) begin
            int nb = w / 4 - ((r == short_row) ? 1 : 0);
            for (int b = 0; b < nb; b++) begin
                logic [31:0] d = 0;
                for (int p = 0; p < 4; p++) d[8*p +: 8] = (idx + p < img.size()) ? img[idx + p] : 8'h5A;
                idx += 4;
                send_beat(d, (r == 0 && b == 0), (b == nb - 1) && (r != nolast_row));
            end
        end
    endtask

    task automatic drain(input int nbeats);
        int t = 0;
        while (outq.size() < nbeats && t < 20000) begin @(posedge aclk); t++; end
        repeat (30) @(posedge aclk);
    endtask

    // expected: mode 0 pass, 1 diff vs model_prev, 2 zeros
    task automatic run_frame(input int w, input int h, input int mode, input string name);
        img_t cur = rand_img(w * h), exp;
        int nb = w * h / 4, errs = 0;
        outq.delete();
        for (int i = 0; i < w * h; i++) begin
            case (mode)
                0: exp.push_back(cur[i]);
                1: exp.push_back(cur[i] > model_prev[i] ? cur[i] - model_prev[i] : 0);
                default: exp.push_back(0);
            endcase
        end
        fork send_frame(cur, w, h); join_none
        drain(nb);
        wait fork;
        check(outq.size() == nb, $sformatf("%s: beat count %0d != %0d", name, outq.size(), nb));
        for (int i = 0; i < nb && i < outq.size(); i++) begin
            logic [31:0] e;
            for (int p = 0; p < 4; p++) e[8*p +: 8] = exp[4*i + p];
            if (outq[i].d !== e) errs++;
            if (outq[i].u !== (i == 0)) errs++;
            if (outq[i].l !== ((i % (w / 4)) == (w / 4 - 1))) errs++;
        end
        check(errs == 0, $sformatf("%s: %0d data/sideband mismatches", name, errs));
        model_prev = cur;
    endtask

    // frame with injected error: just send, then drain; caller inspects ERROR
    task automatic run_bad(input int w, input int h, input int short_row, input int extra, input int nolast);
        img_t cur = rand_img(w * h + 8 * extra);
        outq.delete();
        send_frame(cur, w, h, short_row, extra, nolast);
        repeat (60) @(posedge aclk);
    endtask


    // back-to-back frames (no idle between frames), diff mode, compare all
    task automatic run_b2b(input int w, input int h, input int n, input string name);
        automatic img_t imgs[$]; automatic img_t exp; automatic int nb = w * h / 4;
        automatic int errs = 0;
        outq.delete();
        // prime so the first b2b frame is zeros-by-invalid is already consumed
        imgs.push_back(rand_img(w * h));
        for (int f = 1; f < n; f++) imgs.push_back(rand_img(w * h));
        fork
            begin for (int f = 0; f < n; f++) send_frame(imgs[f], w, h); end
        join_none
        drain(nb * n);
        wait fork;
        check(outq.size() == nb * n, $sformatf("%s: beats %0d != %0d", name, outq.size(), nb * n));
        for (int f = 0; f < n; f++)
            for (int i = 0; i < nb && f*nb+i < outq.size(); i++) begin
                logic [31:0] e;
                for (int p = 0; p < 4; p++) begin
                    int k = 4*i + p;
                    e[8*p +: 8] = (f == 0) ? 8'd0 : (imgs[f][k] > imgs[f-1][k] ? imgs[f][k] - imgs[f-1][k] : 8'd0);
                end
                if (outq[f*nb+i].d !== e) errs++;
            end
        check(errs == 0, $sformatf("%s: %0d mismatches", name, errs));
        model_prev = imgs[n-1];
    endtask

    int mp; logic [31:0] v;
    int fc0;

    initial begin
        $display("=== tb_img_diff start ===");
        repeat (5) @(posedge aclk); aresetn <= 1; repeat (5) @(posedge aclk);

        // ---- a: registers
        $display("[a] registers");
        rd(A_CTRL);
        check(last_rd == 0, "CTRL reset");
        rd(A_W);
        check(last_rd == 1280, "W reset");
        rd(A_H);
        check(last_rd == 800, "H reset");
        rd(A_ERR);
        check(last_rd == 0, "ERR reset");
        rd(A_FC);
        check(last_rd == 0, "FC reset");
        rd(A_MAXP);
        check(last_rd == MAXPX, "MAX_PIXELS");
        wr32(A_CTRL, 32'h3);
        rd(A_CTRL);
        check(last_rd == 3, "CTRL rw");
        wr32(A_CTRL, 32'h0);
        wr32(A_W, 36);
        rd(A_W);
        check(last_rd == 36, "W rw");
        wr32(A_H, 3);
        rd(A_H);
        check(last_rd == 3, "H rw");
        wr32(A_MAXP, 1);
        rd(A_MAXP);
        check(last_rd == MAXPX, "MAX_PIXELS RO");
        wr32(A_FC, 5);
        rd(A_FC);
        check(last_rd == 0, "FC RO");
        // force DIM_ERR (width 6) then W1C
        setup(1, 0, 6, 2);
        begin automatic img_t t = rand_img(16); send_frame(t, 8, 2); end   // beats of 8-wide lines
        repeat (30) @(posedge aclk);
        rd(A_ERR);
        check(last_rd == 1, "ERR DIM_ERR set");
        wr32(A_ERR, 32'h1);
        rd(A_ERR);
        check(last_rd == 0, "ERR W1C");
        setup(0, 0, 16, 4); outq.delete();

        // ---- b: stream_en = 0
        $display("[b] stream disabled");
        begin
            automatic int a0 = s_acc; automatic img_t t = rand_img(64); automatic int notrdy = 0;
            fork
                send_frame(t, 16, 4);
                begin repeat (200) begin @(posedge aclk); if (!s_tready) notrdy++; end end
            join
            check(notrdy == 0, "tready always high when disabled");
            check(s_acc - a0 == 16, "all beats accepted (dropped)");
            check(outq.size() == 0, "no output when disabled");
        end

        // ---- c: passthrough
        $display("[c] passthrough");
        setup(1, 0, 16, 4);
        run_frame(16, 4, 0, "pass 16x4");
        setup(1, 0, 36, 3);
        run_frame(36, 3, 0, "pass 36x3");
        setup(1, 0, 20, 5);
        run_frame(20, 5, 0, "pass 20x5");

        // ---- d: diff
        $display("[d] diff");
        setup(1, 0, 20, 5);
        run_frame(20, 5, 0, "pre-diff pass");            // stored (store always on)
        wr32(A_CTRL, 32'h3); repeat (4) @(posedge aclk);
        run_frame(20, 5, 2, "diff first frame zero");
        run_frame(20, 5, 1, "diff 2");
        run_frame(20, 5, 1, "diff 3");
        setup(1, 1, 16, 4);                               // dims change
        run_frame(16, 4, 2, "diff dim change zero");
        run_frame(16, 4, 1, "diff 16x4 a");
        run_frame(16, 4, 1, "diff 16x4 b");
        setup(1, 1, 36, 3);
        run_frame(36, 3, 2, "36x3 zero");
        run_frame(36, 3, 1, "36x3 a");
        run_frame(36, 3, 1, "36x3 b");
        setup(1, 1, 24, 7);
        run_frame(24, 7, 2, "24x7 zero");
        run_frame(24, 7, 1, "24x7 a");
        setup(1, 1, 32, 16);                               // 512 px, 57 words
        run_frame(32, 16, 2, "32x16 zero");
        run_frame(32, 16, 1, "32x16 a");
        run_frame(32, 16, 1, "32x16 b");
        // toggle diff off/on: passthrough then rising edge -> zeros
        wr32(A_CTRL, 32'h1); repeat (4) @(posedge aclk);
        run_frame(32, 16, 0, "toggle off pass");
        wr32(A_CTRL, 32'h3); repeat (4) @(posedge aclk);
        run_frame(32, 16, 2, "toggle on zero");
        run_frame(32, 16, 1, "toggle on diff");

        // ---- e: backpressure + gaps
        $display("[e] backpressure + gaps");
        bp_pct = 50; gap_pct = 40;
        setup(1, 1, 20, 5);
        run_frame(20, 5, 2, "bp zero");
        run_frame(20, 5, 1, "bp diff 20x5");
        run_frame(20, 5, 1, "bp diff 20x5 b");
        setup(1, 1, 36, 3);
        run_frame(36, 3, 2, "bp zero 36x3");
        run_frame(36, 3, 1, "bp diff 36x3");
        bp_pct = 80; gap_pct = 0;
        run_frame(36, 3, 1, "heavy bp diff 36x3");
        bp_pct = 0; gap_pct = 70;
        run_frame(36, 3, 1, "heavy gap diff 36x3");
        bp_pct = 0; gap_pct = 0;

        // ---- f: errors
        $display("[f] errors");
        setup(1, 1, 20, 5);
        run_frame(20, 5, 2, "f prime zero");
        run_frame(20, 5, 1, "f prime diff");
        wr32(A_ERR, 32'h1F);
        // short line (EOL_EARLY)
        run_bad(20, 5, 2, 0, -1);
        rd(A_ERR);
        v = last_rd;
        check(v[1] == 1, "EOL_EARLY set");
        check(v[0] == 0 && v[2] == 0, "only EOL_EARLY (no DIM/EOL_MISSING)");
        wr32(A_ERR, 32'h1F);
        run_frame(20, 5, 2, "after EOL_EARLY: zeros");
        run_frame(20, 5, 1, "recovers");
        rd(A_ERR);
        check(last_rd == 0, "no new errors on good frames");
        // long frame (SOF_MISSING)
        run_bad(20, 5, -1, 1, -1);
        rd(A_ERR);
        v = last_rd;
        check(v[4] == 1, "SOF_MISSING set");
        wr32(A_ERR, 32'h1F);
        run_frame(20, 5, 2, "after SOF_MISSING: zeros");
        run_frame(20, 5, 1, "recovers 2");
        // missing tlast (EOL_MISSING)
        run_bad(20, 5, -1, 0, 1);
        rd(A_ERR);
        v = last_rd;
        check(v[2] == 1, "EOL_MISSING set");
        wr32(A_ERR, 32'h1F);
        run_frame(20, 5, 2, "after EOL_MISSING: zeros");
        run_frame(20, 5, 1, "recovers 3");
        // short frame (SOF_EARLY): send 3 of 5 lines then a full frame
        begin
            automatic img_t part = rand_img(60);
            outq.delete();
            for (int r = 0; r < 3; r++)
                for (int b = 0; b < 5; b++) begin
                    automatic logic [31:0] d = 0;
                    for (int p = 0; p < 4; p++) d[8*p +: 8] = part[r*20 + b*4 + p];
                    send_beat(d, (r == 0 && b == 0), b == 4);
                end
            repeat (60) @(posedge aclk);
        end
        run_frame(20, 5, 2, "after SOF_EARLY: zeros");
        rd(A_ERR);
        v = last_rd;
        check(v[3] == 1, "SOF_EARLY set");
        wr32(A_ERR, 32'h1F);
        run_frame(20, 5, 1, "recovers 4");
        // DIM_ERR: too big for depth (32x20 = 640 > 576)
        setup(1, 1, 32, 20);
        run_bad(32, 20, -1, 0, -1);
        rd(A_ERR);
        v = last_rd;
        check(v[0] == 1, "DIM_ERR (too big) set");
        wr32(A_ERR, 32'h1F);
        setup(1, 1, 20, 5);
        run_frame(20, 5, 2, "after DIM_ERR: zeros");
        run_frame(20, 5, 1, "recovers 5");
        rd(A_ERR);
        check(last_rd == 0, "ERR clean at end of f");

        // ---- g: frame counter
        $display("[g] frame counter");
        rd(A_FC); fc0 = last_rd;
        for (int i = 0; i < 4; i++) run_frame(20, 5, 1, "count frame");
        rd(A_FC); check(last_rd == fc0 + 4, $sformatf("FRAME_COUNT +4 (%0d -> %0d)", fc0, last_rd));

        $display("[h] back-to-back frames");
        setup(1, 0, 20, 1); setup(1, 1, 20, 1);
        run_b2b(20, 1, 6, "b2b 20x1 (min)");
        setup(1, 1, 36, 3); run_b2b(36, 3, 5, "b2b 36x3");
        setup(1, 1, 20, 5); run_b2b(20, 5, 5, "b2b 20x5");
        setup(1, 1, 4, 7);  run_b2b(4, 7, 5, "b2b 4x7");
        bp_pct = 50; gap_pct = 30;
        setup(1, 1, 20, 5); run_b2b(20, 5, 5, "b2b 20x5 bp");
        setup(1, 1, 36, 3); run_b2b(36, 3, 5, "b2b 36x3 bp");
        bp_pct = 0; gap_pct = 0;

        // ---- i: bank crossings (DEPTH=64 words -> 4 banks x 16 words)
        $display("[i] bank crossings");
        bp_pct = 0; gap_pct = 0;
        setup(1, 1, 32, 16);                       // 57 words: ends mid-bank-3, partial last word
        run_frame(32, 16, 2, "bank 32x16 zero");
        run_frame(32, 16, 1, "bank 32x16 a");
        setup(1, 1, 24, 24);                       // 576 px = 64 words: fills all banks, wraps
        run_frame(24, 24, 2, "bank 24x24 zero");
        run_frame(24, 24, 1, "bank 24x24 a");
        run_frame(24, 24, 1, "bank 24x24 b");
        setup(1, 1, 36, 14);                       // 504 px = 56 words: ends exactly at bank 3 mid
        run_frame(36, 14, 2, "bank 36x14 zero");
        run_frame(36, 14, 1, "bank 36x14 a");
        setup(1, 1, 8, 20);                        // 160 px = 18 words: just over one bank, partial
        run_frame(8, 20, 2, "bank 8x20 zero");
        run_frame(8, 20, 1, "bank 8x20 a");
        setup(1, 1, 20, 8);                        // 160 px
        run_b2b(20, 8, 4, "bank b2b 20x8");
        setup(1, 1, 24, 24); run_b2b(24, 24, 4, "bank b2b 24x24 (full)");
        setup(1, 1, 32, 16); run_b2b(32, 16, 4, "bank b2b 32x16");
        // random backpressure + gaps across bank boundaries, multi-frame
        for (int t = 0; t < 6; t++) begin
            automatic int ws[6] = '{32, 24, 36, 20, 16, 28};
            automatic int hs[6] = '{16, 24, 14, 28, 36, 20};
            bp_pct = 20 + 12 * t; gap_pct = 10 + 10 * t;
            setup(1, 0, ws[t], hs[t]); setup(1, 1, ws[t], hs[t]);   // DIFF 0->1: stored frame invalid
            run_b2b(ws[t], hs[t], 4, $sformatf("bank rand b2b %0dx%0d bp%0d gap%0d", ws[t], hs[t], bp_pct, gap_pct));
            run_frame(ws[t], hs[t], 1, $sformatf("bank rand diff %0dx%0d", ws[t], hs[t]));
        end
        bp_pct = 0; gap_pct = 0;

        $display("=== PASS=%0d FAIL=%0d ===", pass_cnt, fail_cnt);
        if (fail_cnt == 0) $display("ALL TESTS PASSED"); else $display("SOME TESTS FAILED");
        $finish;
    end

    initial begin #50_000_000; $display("TIMEOUT"); $finish; end
endmodule
