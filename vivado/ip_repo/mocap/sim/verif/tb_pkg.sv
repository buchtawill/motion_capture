// tb_pkg.sv -- class-based environment for the mocap_top / mocap_wrapper testbench.
//
//   tb_stats      pass/fail counters shared by tests and SVA (tb_pass / tb_fail / tb_check)
//   axil_master   AXI4-Lite master on axil_if
//   frame         one video frame (words + geometry), loaded from the Python stimulus
//   expect_t      Python golden expectation for a frame (expect_NNNN.hex)
//   frame_db      frames.manifest: id -> geometry/threshold; loads frames + expectations
//   axis_src      drives s_axis at MIPI cadence (>= 4 cycles/beat + seeded jitter)
//   axis_sink     captures the m_axis passthrough, optional LFSR backpressure
//   env           owns all of the above + register helpers / result readout / checks
//   test_base     base class of every test (tests/test_*.sv)
//
// Datapath expectations come from the Python golden models (scripts/gen_expect.py),
// so pass/fail is decided in-sim. Blob lists are compared sorted by (ymin, xmin).

`timescale 1ns / 1ps

`include "mocap_regs_defines.svh"

package tb_pkg;

    // =========================================================================
    // Counters (also bumped by tb_sva via tb_fail)
    // =========================================================================
    int unsigned n_pass = 0;
    int unsigned n_fail = 0;

    function automatic void tb_pass(input string msg = "", input bit verbose = 0);
        n_pass++;
        if (verbose) $display("[%0t ns] [PASS] %s", $time, msg);
    endfunction

    function automatic void tb_fail(input string msg);
        n_fail++;
        $display("[%0t ns] [FAIL] %s", $time, msg);
    endfunction

    function automatic void tb_check(input bit cond, input string msg);
        if (cond) tb_pass(); else tb_fail(msg);
    endfunction

    function automatic void tb_check32(input string label, input logic [31:0] got, input logic [31:0] exp);
        if (got === exp) tb_pass();
        else tb_fail($sformatf("%s -- expected 0x%08x, got 0x%08x", label, exp, got));
    endfunction

    function automatic void tb_check1(input string label, input logic got, input logic exp);
        if (got === exp) tb_pass();
        else tb_fail($sformatf("%s -- expected %0b, got %0b", label, exp, got));
    endfunction

    // =========================================================================
    // Data types
    // =========================================================================
    typedef struct {
        logic [31:0] count, sum_x, sum_y, xmin, xmax, ymin, ymax;
    } blob_t;

    typedef logic [31:0] hist_t [256];

    // Insertion sort by (ymin, xmin) -- matches compare.py / gen_expect.py
    function automatic void sort_blobs(ref blob_t b[$]);
        for (int i = 1; i < b.size(); i++) begin
            blob_t key = b[i];
            int j = i - 1;
            while (j >= 0 && ({b[j].ymin, b[j].xmin} > {key.ymin, key.xmin})) begin
                b[j + 1] = b[j];
                j--;
            end
            b[j + 1] = key;
        end
    endfunction

    function automatic bit blob_eq(input blob_t a, input blob_t b);
        return a.count === b.count && a.sum_x === b.sum_x && a.sum_y === b.sum_y &&
               a.xmin  === b.xmin  && a.xmax  === b.xmax  && a.ymin  === b.ymin  && a.ymax === b.ymax;
    endfunction

    function automatic string blob_str(input blob_t b);
        return $sformatf("cnt=%0d sx=%0d sy=%0d x=[%0d,%0d] y=[%0d,%0d]",
                         b.count, b.sum_x, b.sum_y, b.xmin, b.xmax, b.ymin, b.ymax);
    endfunction

    // Read one hex word per line into q (skips blank lines / '//' comments).
    function automatic bit read_hex_file(input string fname, ref logic [31:0] q[$]);
        int fd, r;
        logic [31:0] w;
        string line;
        q.delete();
        fd = $fopen(fname, "r");
        if (fd == 0) return 0;
        while (!$feof(fd)) begin
            r = $fgets(line, fd);
            if (r <= 0) break;
            if (line.len() == 0 || line[0] == "/" || line[0] == "\n" || line[0] == "\r") continue;
            if ($sscanf(line, "%h", w) == 1) q.push_back(w);
        end
        $fclose(fd);
        return 1;
    endfunction

    // =========================================================================
    // frame / expectation / manifest
    // =========================================================================
    class frame;
        int          id = -1;
        int          hres, vres, threshold;
        logic [31:0] words[$];      // 4 px / word, LSB = leftmost pixel

        function int beats(); return (hres * vres) / 4; endfunction
        function bit eol(int i); return ((((i + 1) * 4) % hres) == 0); endfunction

        // Synthetic frame of a repeating 2-word pattern (used by the overload test)
        static function frame pattern(int w, int h, logic [31:0] even_w, logic [31:0] odd_w, int thr = 128);
            frame f = new();
            f.hres = w; f.vres = h; f.threshold = thr;
            for (int i = 0; i < (w * h) / 4; i++) f.words.push_back((i % 2 == 0) ? even_w : odd_w);
            return f;
        endfunction
    endclass

    class expect_t;
        int          id;
        logic [31:0] pixel_sum;
        hist_t       hist;
        blob_t       blobs[$];      // sorted by (ymin, xmin)
    endclass

    class frame_db;
        int    hres_of[int], vres_of[int], thr_of[int];
        string dir = ".";       // +STIM=<dir>: where gen_stimulus / gen_expect wrote their files

        function new();
            void'($value$plusargs("STIM=%s", dir));
        endfunction

        function string path(string f); return {dir, "/", f}; endfunction

        function void load_manifest();
            int fd, id, w, h, t;
            fd = $fopen(path("frames.manifest"), "r");
            if (fd == 0) $fatal(1, "frame_db: cannot open %s (run `make stim`)", path("frames.manifest"));
            while ($fscanf(fd, "%d %d %d %d", id, w, h, t) == 4) begin
                hres_of[id] = w; vres_of[id] = h; thr_of[id] = t;
            end
            $fclose(fd);
        endfunction

        function frame get_frame(int id);
            frame f = new();
            if (!hres_of.exists(id)) $fatal(1, "frame_db: frame %0d not in manifest", id);
            f.id = id; f.hres = hres_of[id]; f.vres = vres_of[id]; f.threshold = thr_of[id];
            if (!read_hex_file(path($sformatf("frame_%04d.hex", id)), f.words))
                $fatal(1, "frame_db: cannot open %s", path($sformatf("frame_%04d.hex", id)));
            while (f.words.size() < f.beats()) f.words.push_back('0);
            return f;
        endfunction

        function expect_t get_expect(int id);
            expect_t x = new();
            logic [31:0] q[$];
            int p, n;
            if (!read_hex_file(path($sformatf("expect_%04d.hex", id)), q))
                $fatal(1, "frame_db: cannot open %s", path($sformatf("expect_%04d.hex", id)));
            x.id = id;
            x.pixel_sum = q[0];
            for (int i = 0; i < 256; i++) x.hist[i] = q[1 + i];
            n = int'(q[257]);
            p = 258;
            for (int b = 0; b < n; b++) begin
                blob_t bl;
                bl.count = q[p]; bl.sum_x = q[p+1]; bl.sum_y = q[p+2];
                bl.xmin  = q[p+3]; bl.xmax = q[p+4]; bl.ymin = q[p+5]; bl.ymax = q[p+6];
                x.blobs.push_back(bl);
                p += 7;
            end
            return x;
        endfunction
    endclass

    // =========================================================================
    // AXI4-Lite master
    // =========================================================================
    class axil_master;
        virtual axil_if vif;
        function new(virtual axil_if v); vif = v; endfunction

        task write(input logic [6:0] addr, input logic [31:0] data);
            @(posedge vif.clk);
            vif.awaddr  <= addr;
            vif.awprot  <= 3'b000;
            vif.awvalid <= 1'b1;
            vif.wdata   <= data;
            vif.wstrb   <= 4'hF;
            vif.wvalid  <= 1'b1;
            fork
                begin wait (vif.awready); @(posedge vif.clk); vif.awvalid <= 1'b0; vif.awaddr <= '0; end
                begin wait (vif.wready);  @(posedge vif.clk); vif.wvalid  <= 1'b0; vif.wdata  <= '0; end
            join
            wait (vif.bvalid);
            @(posedge vif.clk);
        endtask

        task read(input logic [6:0] addr, output logic [31:0] data);
            @(posedge vif.clk);
            vif.araddr  <= addr;
            vif.arprot  <= 3'b000;
            vif.arvalid <= 1'b1;
            wait (vif.arready);
            @(posedge vif.clk);
            vif.arvalid <= 1'b0;
            vif.araddr  <= '0;
            wait (vif.rvalid);
            data = vif.rdata;
            @(posedge vif.clk);
        endtask

        function void idle();
            vif.awvalid = 1'b0; vif.wvalid = 1'b0; vif.arvalid = 1'b0;
        endfunction
    endclass

    // =========================================================================
    // AXI-Stream source (camera model)
    // =========================================================================
    class axis_src;
        virtual axis_if  vif;
        virtual probe_if p;
        int min_gap = 4;    // MIPI cadence: isp_histogram drains 1 px/clk -> >= 4 clk/beat
        int jitter  = 2;    // + 0..jitter extra cycles per beat
        // Jitter comes from a TB-owned xorshift seeded only by +SEED, NOT $urandom:
        // xsim's per-thread RNG seeding also depends on the design's process layout,
        // so with $urandom the same seed gave different stimulus timing after an
        // RTL change, and SIM TIME couldn't prove a refactor is cycle-identical.
        int unsigned rng = 32'h1234_5678;

        function new(virtual axis_if v, virtual probe_if pr); vif = v; p = pr; endfunction

        function void seed(int unsigned s); rng = (s == 0) ? 32'h1234_5678 : s; endfunction

        function int unsigned next_rand();
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            return rng;
        endfunction

        function void idle();
            vif.s_tvalid = 1'b0; vif.s_tlast = 1'b0; vif.s_tuser = 1'b0;
        endfunction

        task beat(input logic [31:0] data, input logic sof, input logic eol);
            int gap;
            vif.s_tdata  <= data;
            vif.s_tuser  <= sof;
            vif.s_tlast  <= eol;
            vif.s_tvalid <= 1'b1;
            @(posedge vif.clk);
            while (!vif.s_tready) @(posedge vif.clk);
            vif.s_tvalid <= 1'b0;
            vif.s_tdata  <= '0;
            vif.s_tuser  <= '0;
            vif.s_tlast  <= 1'b0;
            gap = min_gap + int'(next_rand() % (jitter + 1));
            repeat (gap) @(posedge vif.clk);
        endtask

        // Stream one frame. wait_ready: first wait for FC_WAIT_SOF (the blob core
        // can only capture a frame whose SOF arrives in that window; a real camera
        // streams continuously so a SOF always lands there eventually).
        task send(frame f, bit wait_ready = 1);
            if (wait_ready) begin
                @(posedge vif.clk);
                wait (p.fc_state == p.FC_WAIT_SOF);
            end
            for (int i = 0; i < f.beats(); i++) beat(f.words[i], (i == 0), f.eol(i));
        endtask

        // Back-to-back frames with ZERO inter-beat gap (overload stimulus only).
        task burst(frame f, int n_frames);
            for (int k = 0; k < n_frames; k++)
                for (int i = 0; i < f.beats(); i++) begin
                    vif.s_tdata  <= f.words[i];
                    vif.s_tuser  <= (i == 0);
                    vif.s_tlast  <= f.eol(i);
                    vif.s_tvalid <= 1'b1;
                    @(posedge vif.clk);
                    while (!vif.s_tready) @(posedge vif.clk);
                end
            vif.s_tvalid <= 1'b0;
            vif.s_tuser  <= '0;
            vif.s_tlast  <= 1'b0;
            @(posedge vif.clk);
        endtask
    endclass

    // =========================================================================
    // AXI-Stream sink (passthrough capture + optional backpressure)
    // =========================================================================
    class axis_sink;
        virtual axis_if  vif;
        virtual probe_if p;
        bit          capture = 0;
        bit          backpressure = 0;
        logic [31:0] data[$];
        logic        tuser[$], tlast[$];
        logic [7:0]  lfsr = 8'hA5;

        function new(virtual axis_if v, virtual probe_if pr); vif = v; p = pr; endfunction

        function void start_capture();
            data.delete(); tuser.delete(); tlast.delete();
            capture = 1;
        endfunction

        task run();
            forever begin
                @(posedge vif.clk);
                if (capture && vif.m_tvalid && vif.m_tready) begin
                    data.push_back(vif.m_tdata);
                    tuser.push_back(vif.m_tuser);
                    tlast.push_back(vif.m_tlast);
                end
                if (p.aresetn && backpressure) begin
                    lfsr = {lfsr[6:0], lfsr[7] ^ lfsr[5]};
                    vif.m_tready <= (lfsr[1:0] != 2'b00);
                end else begin
                    vif.m_tready <= 1'b1;
                end
            end
        endtask
    endclass

    // =========================================================================
    // Environment
    // =========================================================================
    class env;
        virtual probe_if p;
        axil_master      axil;
        axis_src         src;
        axis_sink        sink;
        frame_db         db;
        int              max_blobs;
        int              max_runs_per_row;

        // CTRL shadow (RESET / RESULTS_ACK are CMD pulses, never in CTRL)
        bit        ctrl_enable  = 0;
        bit        ctrl_hist_ai = 1;
        bit        ctrl_blob_ai = 1;
        bit [7:0]  ctrl_thresh  = 8'd128;

        localparam int IRQ_TIMEOUT = 2_000_000;

        function new(virtual axil_if a, virtual axis_if s, virtual probe_if pr, int mb, int mr);
            p    = pr;
            axil = new(a);
            src  = new(s, pr);
            sink = new(s, pr);
            db   = new();
            max_blobs        = mb;
            max_runs_per_row = mr;
        endfunction

        task start();
            db.load_manifest();
            fork sink.run(); join_none
        endtask

        // ---- reset ----------------------------------------------------------
        function void idle_bus();
            src.idle(); axil.idle();
            sink.backpressure = 0;
            sink.capture      = 0;
        endfunction

        task hw_reset();
            p.aresetn = 1'b0;
            repeat (20) @(posedge p.clk);
            p.aresetn = 1'b1;
            repeat (400) @(posedge p.clk);   // post-reset scrub of both histogram banks
            ctrl_enable = 0; ctrl_hist_ai = 1; ctrl_blob_ai = 1; ctrl_thresh = 8'd128;
        endtask

        task wait_clk(int n); repeat (n) @(posedge p.clk); endtask

        // ---- registers --------------------------------------------------------
        task wr(input logic [6:0] a, input logic [31:0] d); axil.write(a, d); endtask
        task rd(input logic [6:0] a, output logic [31:0] d); axil.read(a, d); endtask

        function logic [31:0] ctrl_word(bit blob_ai);
            return {16'h0, ctrl_thresh, 5'b0, blob_ai, ctrl_hist_ai, ctrl_enable};
        endfunction

        task ctrl_update(); wr(`MOCAP_REG_CTRL, ctrl_word(ctrl_blob_ai)); endtask
        task cmd(input logic [31:0] bits); wr(`MOCAP_REG_CMD, bits); endtask
        task reset_pulse(); cmd(`MOCAP_CMD_RESET); endtask
        task ack(); cmd(`MOCAP_CMD_RESULTS_ACK); endtask

        task arm(int hres, int vres, int thr);
            wr(`MOCAP_REG_HRES, 32'(hres));
            wr(`MOCAP_REG_VRES, 32'(vres));
            ctrl_thresh = 8'(thr); ctrl_enable = 1; ctrl_hist_ai = 1; ctrl_blob_ai = 1;
            ctrl_update();
        endtask

        task arm_frame(frame f); arm(f.hres, f.vres, f.threshold); endtask

        task read_status(output logic [31:0] s); rd(`MOCAP_REG_STATUS, s); endtask

        task blob_count(output int n);
            logic [31:0] s;
            read_status(s);
            n = int'(`MOCAP_STATUS_GET_BLOB_COUNT(s));
        endtask

        // ---- IRQ ----------------------------------------------------------------
        task wait_irq(output bit ok, input int timeout_cycles = IRQ_TIMEOUT, input bit fail_on_timeout = 1);
            int t = 0;
            ok = 1;
            while (!p.irq) begin
                @(posedge p.clk);
                if (++t > timeout_cycles) begin
                    if (fail_on_timeout) tb_fail("timeout waiting for frame_done_irq_o");
                    ok = 0;
                    return;
                end
            end
        endtask

        // ---- result readout -----------------------------------------------------
        task dump_histogram(output hist_t h);
            logic [31:0] v;
            wr(`MOCAP_REG_HIST_ADDR, 32'h0);
            for (int i = 0; i < 256; i++) begin
                rd(`MOCAP_REG_HIST_DATA, v);
                h[i] = v & 32'hFFFFF;
            end
        endtask

        // Blob fields are separate AXI reads, so BLOB_ADDR autoinc (which fires on
        // the BLOB_COUNT_RD read) is disabled while reading and BLOB_ADDR is set
        // per blob. Autoinc itself is covered by test_regs.
        task read_blobs(int n, output blob_t b[$]);
            b.delete();
            wr(`MOCAP_REG_CTRL, ctrl_word(0));
            for (int i = 0; i < n; i++) begin
                blob_t x;
                wr(`MOCAP_REG_BLOB_ADDR, 32'(i));
                rd(`MOCAP_REG_BLOB_COUNT_RD, x.count);
                rd(`MOCAP_REG_BLOB_SX,       x.sum_x);
                rd(`MOCAP_REG_BLOB_SY,       x.sum_y);
                rd(`MOCAP_REG_BLOB_XMIN,     x.xmin);
                rd(`MOCAP_REG_BLOB_XMAX,     x.xmax);
                rd(`MOCAP_REG_BLOB_YMIN,     x.ymin);
                rd(`MOCAP_REG_BLOB_YMAX,     x.ymax);
                b.push_back(x);
            end
            wr(`MOCAP_REG_CTRL, ctrl_word(ctrl_blob_ai));
        endtask

        // Everything SW sees for the published buffer
        typedef struct {
            hist_t       hist;
            logic [31:0] pixel_sum;
            logic [31:0] frame_id;
            int          blob_count;
            blob_t       blobs[$];
        } snap_t;

        task snapshot(output snap_t s);
            dump_histogram(s.hist);
            rd(`MOCAP_REG_PIXEL_SUM, s.pixel_sum);
            blob_count(s.blob_count);
            read_blobs(s.blob_count, s.blobs);
            rd(`MOCAP_REG_FRAME_ID, s.frame_id);
        endtask

        task check_unchanged(string label, snap_t prev);
            snap_t now;
            int hm = 0, bm = 0;
            snapshot(now);
            for (int i = 0; i < 256; i++) if (now.hist[i] !== prev.hist[i]) hm++;
            if (now.blob_count != prev.blob_count) bm++;
            else for (int i = 0; i < prev.blob_count; i++) if (!blob_eq(now.blobs[i], prev.blobs[i])) bm++;
            if (hm == 0 && bm == 0 && now.frame_id === prev.frame_id && now.pixel_sum === prev.pixel_sum)
                tb_pass({label, ": held buffer bit-identical (hist+pixel_sum+blobs+frame_id)"}, 1);
            else
                tb_fail($sformatf("%s: held buffer CHANGED -- hist_mism=%0d blob_mism=%0d frame_id %0d->%0d",
                                  label, hm, bm, prev.frame_id, now.frame_id));
        endtask

        // ---- golden checks ------------------------------------------------------
        // Compare the published buffer against the Python golden for frame id.
        task check_golden(string label, int id);
            expect_t x = db.get_expect(id);
            snap_t   s;
            int      hm = 0, bm = 0;
            snapshot(s);

            for (int i = 0; i < 256; i++)
                if (s.hist[i] !== x.hist[i]) begin
                    if (hm < 8) $display("[%0t ns]   %s: hist bin %0d got %0d exp %0d", $time, label, i, s.hist[i], x.hist[i]);
                    hm++;
                end
            tb_check(hm == 0, $sformatf("%s: %0d histogram bins differ from golden", label, hm));
            tb_check32({label, ": PIXEL_SUM == golden"}, s.pixel_sum, x.pixel_sum);
            tb_check32({label, ": BLOB_COUNT == golden"}, 32'(s.blob_count), 32'(x.blobs.size()));

            sort_blobs(s.blobs);
            for (int i = 0; i < s.blobs.size() && i < x.blobs.size(); i++)
                if (!blob_eq(s.blobs[i], x.blobs[i])) begin
                    if (bm < 8) $display("[%0t ns]   %s: blob %0d\n      rtl:    %s\n      golden: %s",
                                         $time, label, i, blob_str(s.blobs[i]), blob_str(x.blobs[i]));
                    bm++;
                end
            tb_check(bm == 0, $sformatf("%s: %0d blob descriptors differ from golden", label, bm));
            if (hm == 0 && bm == 0 && s.blob_count == x.blobs.size())
                $display("[%0t ns] [PASS] %s: frame %0d matches golden (%0d blobs)", $time, label, id, s.blob_count);
        endtask

        // Passthrough: m_axis == s_axis (data + tuser/tlast framing), in order.
        task check_passthrough(string label, frame f);
            int dm = 0, sm = 0;
            repeat (32) @(posedge p.clk);
            for (int i = 0; i < f.beats() && i < sink.data.size(); i++) begin
                if (sink.data[i] !== f.words[i]) begin
                    if (dm < 5) $display("[%0t ns]   %s: word %0d 0x%08x != 0x%08x", $time, label, i, sink.data[i], f.words[i]);
                    dm++;
                end
                if (sink.tuser[i] !== (i == 0) || sink.tlast[i] !== f.eol(i)) begin
                    if (sm < 5) $display("[%0t ns]   %s: beat %0d tuser %b tlast %b", $time, label, i, sink.tuser[i], sink.tlast[i]);
                    sm++;
                end
            end
            tb_check(dm == 0, $sformatf("%s: %0d passthrough data mismatches", label, dm));
            tb_check(sm == 0, $sformatf("%s: %0d passthrough tuser/tlast mismatches", label, sm));
            tb_check32({label, ": passthrough beat count"}, 32'(sink.data.size()), 32'(f.beats()));
        endtask
    endclass

    // =========================================================================
    // Test base
    // =========================================================================
    class test_base;
        env              e;
        string           name      = "test_base";
        longint unsigned budget_ns = 10_000_000;   // watchdog (simulated time)
        // (known open RTL bugs are listed in scripts/xfail.txt, not here)

        function new(env e); this.e = e; endfunction
        virtual task run(); endtask

        function void info(string msg); $display("[%0t ns] %s: %s", $time, name, msg); endfunction

        // Common flow: arm for frame f, stream it, wait for the IRQ.
        task frame_irq(frame f, output bit ok, input bit arm = 1);
            if (arm) e.arm_frame(f);
            e.src.send(f);
            e.wait_irq(ok);
        endtask

        // One directed frame from reset: stream, compare to golden, ACK.
        task golden_frame(int id, string label);
            frame f = e.db.get_frame(id);
            bit   ok;
            frame_irq(f, ok);
            if (ok) e.check_golden(label, id);
            e.ack();
        endtask
    endclass

    `include "test_list.svh"

endpackage
