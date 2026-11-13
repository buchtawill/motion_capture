// mocap_env.svh -- shared testbench infrastructure (included INSIDE module
// tb_mocap_wrapper; everything lives in one module scope so the `dut.` backdoor
// hierarchical references keep working).

    // =========================================================================
    // Clock / reset
    // =========================================================================
    localparam real CLK_HALF_NS = 2.5; // 200 MHz

    logic clk     = 1'b0;
    logic aresetn = 1'b0;
    always #CLK_HALF_NS clk = ~clk;

    // =========================================================================
    // Parameters (mirror DUT defaults)
    // =========================================================================
    localparam int MAX_BLOBS        = 64;
    localparam int MAX_RUNS_PER_ROW = 64;
    localparam int AXIS_DATA_WIDTH  = 32;
    // Sized for the largest frame used by any test in this suite (Group D
    // uses 1280x800 frames). Was previously sized only for 640x400, which
    // silently truncated/out-of-bounds-read frame_mem for the 1280x800 D1/D3
    // frames (caught via the xvlog/xsim "Too many words specified in data
    // file" $readmemh warning) -- fixed here, not an RTL issue.
    localparam int MAX_FRAME_WORDS  = 1280 * 800 / 4;

    // =========================================================================
    // AXI4-Lite signals (7-bit addr)
    // =========================================================================
    logic [6:0]  s_axi_awaddr  = '0;
    logic [2:0]  s_axi_awprot  = '0;
    logic        s_axi_awvalid = 1'b0;
    logic        s_axi_awready;
    logic [31:0] s_axi_wdata   = '0;
    logic [3:0]  s_axi_wstrb   = 4'hF;
    logic        s_axi_wvalid  = 1'b0;
    logic        s_axi_wready;
    logic [1:0]  s_axi_bresp;
    logic        s_axi_bvalid;
    logic        s_axi_bready  = 1'b1;
    logic [6:0]  s_axi_araddr  = '0;
    logic [2:0]  s_axi_arprot  = '0;
    logic        s_axi_arvalid = 1'b0;
    logic        s_axi_arready;
    logic [31:0] s_axi_rdata;
    logic [1:0]  s_axi_rresp;
    logic        s_axi_rvalid;
    logic        s_axi_rready  = 1'b1;

    // =========================================================================
    // AXI-Stream signals
    // =========================================================================
    logic [31:0] s_axis_tdata  = '0;
    logic [9:0]  s_axis_tdest  = '0;
    logic [0:0]  s_axis_tuser  = '0;
    logic        s_axis_tlast  = 1'b0;
    logic        s_axis_tvalid = 1'b0;
    logic        s_axis_tready;

    logic [31:0] m_axis_tdata;
    logic [3:0]  m_axis_tkeep;
    logic [0:0]  m_axis_tuser;
    logic        m_axis_tlast;
    logic        m_axis_tvalid;
    logic        m_axis_tready = 1'b1;

    logic        frame_done_irq_o;

    // =========================================================================
    // DUT
    // =========================================================================
    mocap_top #(
        .MAX_BLOBS        (MAX_BLOBS),
        .MAX_RUNS_PER_ROW (MAX_RUNS_PER_ROW),
        .AXIS_DATA_WIDTH  (AXIS_DATA_WIDTH)
    ) dut (
        .aclk             (clk),
        .aresetn          (aresetn),

        .s_axi_awaddr     (s_axi_awaddr),
        .s_axi_awprot     (s_axi_awprot),
        .s_axi_awvalid    (s_axi_awvalid),
        .s_axi_awready    (s_axi_awready),
        .s_axi_wdata      (s_axi_wdata),
        .s_axi_wstrb      (s_axi_wstrb),
        .s_axi_wvalid     (s_axi_wvalid),
        .s_axi_wready     (s_axi_wready),
        .s_axi_bresp      (s_axi_bresp),
        .s_axi_bvalid     (s_axi_bvalid),
        .s_axi_bready     (s_axi_bready),
        .s_axi_araddr     (s_axi_araddr),
        .s_axi_arprot     (s_axi_arprot),
        .s_axi_arvalid    (s_axi_arvalid),
        .s_axi_arready    (s_axi_arready),
        .s_axi_rdata      (s_axi_rdata),
        .s_axi_rresp      (s_axi_rresp),
        .s_axi_rvalid     (s_axi_rvalid),
        .s_axi_rready     (s_axi_rready),

        .s_axis_tdata     (s_axis_tdata),
        .s_axis_tdest     (s_axis_tdest),
        .s_axis_tuser     (s_axis_tuser),
        .s_axis_tlast     (s_axis_tlast),
        .s_axis_tvalid    (s_axis_tvalid),
        .s_axis_tready    (s_axis_tready),

        .m_axis_tdata     (m_axis_tdata),
        .m_axis_tkeep     (m_axis_tkeep),
        .m_axis_tuser     (m_axis_tuser),
        .m_axis_tlast     (m_axis_tlast),
        .m_axis_tvalid    (m_axis_tvalid),
        .m_axis_tready    (m_axis_tready),

        .frame_done_irq_o (frame_done_irq_o)
    );

    // =========================================================================
    // Test infrastructure
    // =========================================================================
    int pass_count = 0;
    int fail_count = 0;

    task automatic check(input string label, input logic got, input logic exp);
        if (got === exp) begin
            pass_count++;
        end else begin
            $display("[%0t ns] [FAIL] %s -- expected %0b, got %0b", $time, label, exp, got);
            fail_count++;
        end
    endtask

    task automatic check32(input string label, input logic [31:0] got, input logic [31:0] exp);
        if (got === exp) begin
            pass_count++;
        end else begin
            $display("[%0t ns] [FAIL] %s -- expected 0x%08x, got 0x%08x", $time, label, exp, got);
            fail_count++;
        end
    endtask

    task automatic pass_msg(input string label);
        pass_count++;
        $display("[%0t ns] [PASS] %s", $time, label);
    endtask

    task automatic fail_msg(input string label);
        fail_count++;
        $display("[%0t ns] [FAIL] %s", $time, label);
    endtask

    // =========================================================================
    // AXI4-Lite master tasks (ported from tb_blob_detect_rle.sv / tb_isp_math.sv)
    // =========================================================================
    task automatic axi_write(input logic [6:0] addr, input logic [31:0] data);
        @(posedge clk);
        s_axi_awaddr  <= addr;
        s_axi_awprot  <= 3'b000;
        s_axi_awvalid <= 1'b1;
        s_axi_wdata   <= data;
        s_axi_wstrb   <= 4'hF;
        s_axi_wvalid  <= 1'b1;
        fork
            begin wait (s_axi_awready); @(posedge clk); s_axi_awvalid <= 1'b0; s_axi_awaddr <= '0; end
            begin wait (s_axi_wready);  @(posedge clk); s_axi_wvalid  <= 1'b0; s_axi_wdata  <= '0; end
        join
        wait (s_axi_bvalid);
        @(posedge clk);
    endtask

    task automatic axi_read(input logic [6:0] addr, output logic [31:0] data);
        @(posedge clk);
        s_axi_araddr  <= addr;
        s_axi_arprot  <= 3'b000;
        s_axi_arvalid <= 1'b1;
        wait (s_axi_arready);
        @(posedge clk);
        s_axi_arvalid <= 1'b0;
        s_axi_araddr  <= '0;
        wait (s_axi_rvalid);
        data = s_axi_rdata;
        @(posedge clk);
    endtask

    // =========================================================================
    // CTRL shadow -- sticky bits tracked in TB since RESET/RESULTS_ACK are
    // write-only single-pulse (auto-clear) and readback of CTRL shows those
    // bits as 0 always.
    // =========================================================================
    logic       ctrl_enable_q   = 1'b0;
    logic       ctrl_hist_ai_q  = 1'b1;
    logic       ctrl_blob_ai_q  = 1'b1;
    logic [7:0] ctrl_thresh_q   = 8'd128;

    // Write the sticky CTRL settings from the SW shadow (no pulse bits -- those
    // live in the separate CMD register, so a CTRL write never re-triggers a
    // reset/ack/snapshot).
    task automatic ctrl_update(input bit do_reset = 0, input bit do_ack = 0);
        logic [31:0] w;
        w = {16'h0, ctrl_thresh_q,          // [15:8] THRESHOLD
             5'b000_00,                      // [7:3] reserved
             ctrl_blob_ai_q,                 // [2] BLOB_ADDR_AUTOINC
             ctrl_hist_ai_q,                 // [1] HIST_ADDR_AUTOINC
             ctrl_enable_q};                 // [0] ENABLE
        axi_write(`MOCAP_REG_CTRL, w);
        // Pulses go to the CMD doorbell (write-only single-pulse).
        if (do_reset) axi_write(`MOCAP_REG_CMD, `MOCAP_CMD_RESET);
        if (do_ack)   axi_write(`MOCAP_REG_CMD, `MOCAP_CMD_RESULTS_ACK);
    endtask

    // arm_continuous(hres,vres,thr) -- write HRES,VRES, CTRL(ENABLE|THRESHOLD|autoincs)
    task automatic arm_continuous(input int hres, input int vres, input int thr);
        axi_write(`MOCAP_REG_HRES, 32'(hres));
        axi_write(`MOCAP_REG_VRES, 32'(vres));
        ctrl_thresh_q  = 8'(thr);
        ctrl_enable_q  = 1'b1;
        ctrl_hist_ai_q = 1'b1;
        ctrl_blob_ai_q = 1'b1;
        ctrl_update();
    endtask

    task automatic results_ack();
        axi_write(`MOCAP_REG_CMD, `MOCAP_CMD_RESULTS_ACK);
    endtask

    task automatic do_reset_pulse();
        axi_write(`MOCAP_REG_CMD, `MOCAP_CMD_RESET);
    endtask

    // =========================================================================
    // Frame memory + hex loader
    // =========================================================================
    logic [31:0] frame_mem [0:MAX_FRAME_WORDS-1];
    int          cur_hres = 640;
    int          cur_vres = 400;

    task automatic load_frame_hex(input string fname, input int w, input int h);
        for (int i = 0; i < MAX_FRAME_WORDS; i++) frame_mem[i] = 32'h0;
        $readmemh(fname, frame_mem);
        cur_hres = w;
        cur_vres = h;
    endtask

    // =========================================================================
    // Stream one beat with random inter-beat gaps (ported from tb_blob_detect_rle)
    // =========================================================================
    task automatic stream_beat(input logic [31:0] data, input logic sof, input logic eol);
        int gap;
        s_axis_tdata  <= data;
        s_axis_tuser  <= sof;
        s_axis_tlast  <= eol;
        s_axis_tvalid <= 1'b1;
        @(posedge clk);
        while (!s_axis_tready) @(posedge clk);
        s_axis_tvalid <= 1'b0;
        s_axis_tdata  <= '0;
        s_axis_tuser  <= '0;
        s_axis_tlast  <= 1'b0;
        // isp_histogram (reused unmodified) unpacks one byte per clock, i.e. it
        // needs 4 clocks to drain each 4-pixel/32-bit beat out of its 16-deep
        // internal FIFO (isp_histogram.sv: "read side unpacks one byte per
        // clock ... so a shallow FIFO is enough to absorb bursts" -- an
        // assumption that the AVERAGE input cadence stays >= 4 cycles/beat,
        // matching real MIPI pixel-clock-vs-200MHz-sysclk headroom). The
        // original isp_math_top testbench (tb_isp_math.sv) already codifies
        // this with BEAT_GAP=4 ("gives the histogram... enough slack to drain
        // its internal FIFO continuously -- keeps fifo_err quiet"). This TB
        // mirrors that: a minimum 4-cycle gap plus jitter keeps the histogram
        // snoop's FIFO from overflowing (STATUS.HIST_FIFO_ERR / hist_err_o).
        gap = 4 + $urandom_range(0, 2);
        repeat (gap) @(posedge clk);
    endtask

    // stream_frame -- stream the currently loaded frame_mem as 4px/beat.
    //
    // The blob core is now a passthrough SNOOP that never backpressures the
    // camera, so it can only capture a frame whose SOF arrives while the FC FSM
    // is READY (FC_WAIT_SOF == 4'd4, i.e. after the per-frame histogram scrub).
    // A real camera streams continuously, so a SOF always eventually lands in
    // that window; since this TB issues exactly one frame per call, we first
    // wait for the ready window, then drive SOF. (run_extractor has no SOF input
    // and treats its first captured beat as pixel (0,0), so this alignment is
    // what keeps the blob/histogram results correct.)
    task automatic stream_frame();
        int total_beats;
        @(posedge clk);
        wait (dut.fc_state == 4'd4);   // FC_WAIT_SOF
        total_beats = (cur_hres * cur_vres) / 4;
        for (int i = 0; i < total_beats; i++) begin
            stream_beat(
                frame_mem[i],
                (i == 0) ? 1'b1 : 1'b0,
                (((i + 1) * 4) % cur_hres == 0) ? 1'b1 : 1'b0
            );
        end
    endtask

    // stream_frame_no_wait -- identical to stream_frame(), but does NOT wait
    // for FC_WAIT_SOF first. Used by Group G to model true continuous video:
    // after an overload frame, a real camera keeps streaming regardless of
    // where the FC FSM happens to be. run_extractor's SOF-resync (this fix)
    // relies on exactly this -- the SOF that force-completes an overflowed
    // frame is consumed by run_extractor while FC is still in FC_PROCESS,
    // not FC_WAIT_SOF, so a caller that blocked on FC_WAIT_SOF first would
    // deadlock (FC never reaches WAIT_SOF until run_extractor's resync
    // fires, which never happens because nothing is being streamed to
    // trigger it).
    task automatic stream_frame_no_wait();
        int total_beats;
        total_beats = (cur_hres * cur_vres) / 4;
        for (int i = 0; i < total_beats; i++) begin
            stream_beat(
                frame_mem[i],
                (i == 0) ? 1'b1 : 1'b0,
                (((i + 1) * 4) % cur_hres == 0) ? 1'b1 : 1'b0
            );
        end
    endtask

    // =========================================================================
    // Passthrough capture + LFSR backpressure (ported from tb_blob_detect_rle)
    // =========================================================================
    logic [31:0] pt_mem       [0:MAX_FRAME_WORDS-1];
    logic        pt_tuser_mem [0:MAX_FRAME_WORDS-1]; // SOF sideband, per output beat
    logic        pt_tlast_mem [0:MAX_FRAME_WORDS-1]; // EOL sideband, per output beat
    int          pt_wr     = 0;
    logic        pt_active = 1'b0;

    int s_axis_accept_cnt = 0;
    always @(posedge clk) begin
        if (s_axis_tvalid && s_axis_tready) s_axis_accept_cnt <= s_axis_accept_cnt + 1;
    end

    // Snoop the m_axis output beats: capture tdata AND the tuser/tlast sideband so
    // verify_passthrough can prove the framing is buffered verbatim (not just the
    // pixel payload). A mis-sliced/mis-typed sideband would show up here.
    always @(posedge clk) begin
        if (pt_active && m_axis_tvalid && m_axis_tready) begin
            pt_mem[pt_wr]       <= m_axis_tdata;
            pt_tuser_mem[pt_wr] <= m_axis_tuser;
            pt_tlast_mem[pt_wr] <= m_axis_tlast;
            pt_wr <= pt_wr + 1;
        end
    end

    // Idle-bus sideband check: with the payload gated by validity in stream_fifo,
    // the output must never expose a stale SOF/EOL bit while tvalid is low. This
    // is the direct regression guard for the ILA glitches at 2074 (tuser) and
    // 3492 (tlast) -- both were mem[rd_ptr] retaining an old framing beat that
    // rd_ptr wrapped back onto after DEPTH pops.
    int idle_sideband_err = 0;
    always @(posedge clk) begin
        if (aresetn && !m_axis_tvalid && (m_axis_tuser !== 1'b0 || m_axis_tlast !== 1'b0)) begin
            idle_sideband_err++;
            $error("[%0t] m_axis sideband set while tvalid=0 (tuser=%b tlast=%b) -- stale FIFO payload",
                   $time, m_axis_tuser, m_axis_tlast);
        end
    end

    logic bp_enable = 1'b0;
    logic [7:0] bp_lfsr = 8'hA5;
    always @(posedge clk) begin
        if (aresetn && bp_enable) begin
            bp_lfsr       <= {bp_lfsr[6:0], bp_lfsr[7] ^ bp_lfsr[5]};
            m_axis_tready <= (bp_lfsr[1:0] != 2'b00);
        end else begin
            m_axis_tready <= 1'b1;
        end
    end

    task automatic verify_passthrough(input int total_beats);
        int mismatches;
        int side_mismatches;      // tuser/tlast (framing) mismatches
        logic exp_sof, exp_eol;
        repeat (32) @(posedge clk);
        mismatches = 0;
        side_mismatches = 0;
        for (int i = 0; i < total_beats; i++) begin
            if (pt_mem[i] !== frame_mem[i]) begin
                if (mismatches < 5)
                    $display("[%0t ns] [FAIL]   passthrough mismatch word %0d: 0x%08x != 0x%08x",
                             $time, i, pt_mem[i], frame_mem[i]);
                mismatches++;
            end
            // Framing sideband must be buffered verbatim: SOF (tuser) only on the
            // first beat of the frame; EOL (tlast) on every beat that ends a line
            // -- exactly what stream_frame() drove into s_axis.
            exp_sof = (i == 0);
            exp_eol = ((((i + 1) * 4) % cur_hres) == 0);
            if (pt_tuser_mem[i] !== exp_sof || pt_tlast_mem[i] !== exp_eol) begin
                if (side_mismatches < 5)
                    $display("[%0t ns] [FAIL]   passthrough SIDEBAND beat %0d: tuser %b (exp %b), tlast %b (exp %b)",
                             $time, i, pt_tuser_mem[i], exp_sof, pt_tlast_mem[i], exp_eol);
                side_mismatches++;
            end
        end
        if (mismatches == 0)
            pass_count++;
        else begin
            $display("[%0t ns] [FAIL]   passthrough: %0d mismatches", $time, mismatches);
            fail_count++;
        end
        if (side_mismatches == 0)
            pass_msg("  passthrough tuser/tlast sideband buffered verbatim");
        else begin
            $display("[%0t ns] [FAIL]   passthrough tuser/tlast: %0d sideband mismatches",
                     $time, side_mismatches);
            fail_count++;
        end
        check32("  passthrough word count", 32'(pt_wr), 32'(total_beats));
    endtask

    // =========================================================================
    // wait_irq -- wait for frame_done_irq_o with timeout
    // =========================================================================
    task automatic wait_irq(input int timeout_cycles, output bit ok);
        int t;
        ok = 1'b1;
        t = 0;
        while (!frame_done_irq_o) begin
            @(posedge clk);
            t++;
            if (t > timeout_cycles) begin
                fail_msg("Timeout waiting for frame_done_irq_o");
                ok = 1'b0;
                return;
            end
        end
    endtask

    // try_wait_irq -- identical to wait_irq() but a timeout is NOT a suite
    // failure (no fail_msg/fail_count bump): used where an individual miss
    // is an expected, tolerated outcome rather than a bug (e.g. Group G's
    // recovery loop, where 1-2 post-overflow frames are architecturally
    // expected to be skipped/garbled while the SOF-resync catches up -- only
    // the aggregate "did it ever recover" check should be a hard failure).
    task automatic try_wait_irq(input int timeout_cycles, output bit ok);
        int t;
        ok = 1'b1;
        t = 0;
        while (!frame_done_irq_o) begin
            @(posedge clk);
            t++;
            if (t > timeout_cycles) begin
                ok = 1'b0;
                return;
            end
        end
    endtask

    localparam int IRQ_TIMEOUT = 2_000_000;

    // =========================================================================
    // Histogram dump: HIST_ADDR=0, read HIST_DATA 256x (autoinc chain --
    // single field per address, proven pattern from tb_isp_math.sv)
    // =========================================================================
    task automatic dump_histogram(output logic [31:0] hist [0:255]);
        logic [31:0] rdata;
        axi_write(`MOCAP_REG_HIST_ADDR, 32'h0);
        for (int i = 0; i < 256; i++) begin
            axi_read(`MOCAP_REG_HIST_DATA, rdata);
            hist[i] = rdata & 32'hFFFFF;
        end
    endtask

    // =========================================================================
    // Blob descriptor + read_blobs
    // =========================================================================
    typedef struct {
        logic [31:0] count, sum_x, sum_y, xmin, xmax, ymin, ymax;
    } blob_desc_t;

    // read_blobs -- read all 7 fields of each blob at an explicit BLOB_ADDR.
    //
    // We DISABLE BLOB_ADDR_AUTOINC for this window and set BLOB_ADDR explicitly
    // per blob. Reading the seven fields with autoinc enabled is unsafe: the
    // BLOB_COUNT_RD read triggers the auto-increment, so within a single blob the
    // count field ends up read from a different index than SX/SY/... The autoinc
    // feature itself is exercised separately in Group B. Continuous capture
    // (CTRL.ENABLE) stays on; HIST_ADDR_AUTOINC and THRESHOLD are preserved so
    // dump_histogram() and the running pipeline are unaffected.
    task automatic read_blobs(input int n, output blob_desc_t blobs [0:MAX_BLOBS-1]);
        axi_write(`MOCAP_REG_CTRL, `MOCAP_CTRL_ENABLE
                                 | `MOCAP_CTRL_HIST_ADDR_AUTOINC
                                 | `MOCAP_CTRL_THRESHOLD(8'd128)); // BLOB autoinc = 0
        for (int b = 0; b < n; b++) begin
            axi_write(`MOCAP_REG_BLOB_ADDR, 32'(b));
            axi_read(`MOCAP_REG_BLOB_COUNT_RD, blobs[b].count);
            axi_read(`MOCAP_REG_BLOB_SX,   blobs[b].sum_x);
            axi_read(`MOCAP_REG_BLOB_SY,   blobs[b].sum_y);
            axi_read(`MOCAP_REG_BLOB_XMIN, blobs[b].xmin);
            axi_read(`MOCAP_REG_BLOB_XMAX, blobs[b].xmax);
            axi_read(`MOCAP_REG_BLOB_YMIN, blobs[b].ymin);
            axi_read(`MOCAP_REG_BLOB_YMAX, blobs[b].ymax);
        end
        // Restore autoinc for any later autoinc-dependent access / next arm.
        axi_write(`MOCAP_REG_CTRL, `MOCAP_CTRL_ENABLE
                                 | `MOCAP_CTRL_HIST_ADDR_AUTOINC
                                 | `MOCAP_CTRL_BLOB_ADDR_AUTOINC
                                 | `MOCAP_CTRL_THRESHOLD(8'd128));
    endtask

    task automatic write_blobs_hex(input string filename, input int count,
                                    input blob_desc_t blobs [0:MAX_BLOBS-1]);
        int fd;
        fd = $fopen(filename, "w");
        if (fd == 0) begin
            $display("[%0t ns] [WARN] Could not open %s", $time, filename);
            return;
        end
        $fwrite(fd, "%08x\n", count);
        for (int b = 0; b < count; b++) begin
            $fwrite(fd, "%08x\n", blobs[b].count);
            $fwrite(fd, "%08x\n", blobs[b].sum_x);
            $fwrite(fd, "%08x\n", blobs[b].sum_y);
            $fwrite(fd, "%08x\n", blobs[b].xmin);
            $fwrite(fd, "%08x\n", blobs[b].xmax);
            $fwrite(fd, "%08x\n", blobs[b].ymin);
            $fwrite(fd, "%08x\n", blobs[b].ymax);
        end
        $fclose(fd);
    endtask

    task automatic write_hist_hex(input string filename, input logic [31:0] hist [0:255]);
        int fd;
        fd = $fopen(filename, "w");
        if (fd == 0) begin
            $display("[%0t ns] [WARN] Could not open %s", $time, filename);
            return;
        end
        for (int i = 0; i < 256; i++) $fwrite(fd, "%08x\n", hist[i]);
        $fclose(fd);
    endtask

    // =========================================================================
    // Snapshot / immutability proof (Group C2)
    // =========================================================================
    typedef struct {
        logic [31:0] hist [0:255];
        int          blob_count;
        blob_desc_t  blobs [0:MAX_BLOBS-1];
        logic [31:0] frame_id;
    } buffer_snap_t;

    task automatic snapshot_buffer(output buffer_snap_t snap);
        logic [31:0] status_val;
        dump_histogram(snap.hist);
        axi_read(`MOCAP_REG_STATUS, status_val);
        snap.blob_count = int'(`MOCAP_STATUS_GET_BLOB_COUNT(status_val));
        read_blobs(snap.blob_count, snap.blobs);
        axi_read(`MOCAP_REG_FRAME_ID, snap.frame_id);
    endtask

    task automatic assert_buffer_unchanged(input string label, input buffer_snap_t prev);
        buffer_snap_t now;
        int hist_mismatches, blob_mismatches;
        snapshot_buffer(now);

        hist_mismatches = 0;
        for (int i = 0; i < 256; i++)
            if (now.hist[i] !== prev.hist[i]) hist_mismatches++;

        blob_mismatches = 0;
        if (now.blob_count != prev.blob_count) blob_mismatches++;
        else begin
            for (int b = 0; b < prev.blob_count; b++) begin
                if (now.blobs[b].count !== prev.blobs[b].count ||
                    now.blobs[b].sum_x !== prev.blobs[b].sum_x ||
                    now.blobs[b].sum_y !== prev.blobs[b].sum_y ||
                    now.blobs[b].xmin  !== prev.blobs[b].xmin  ||
                    now.blobs[b].xmax  !== prev.blobs[b].xmax  ||
                    now.blobs[b].ymin  !== prev.blobs[b].ymin  ||
                    now.blobs[b].ymax  !== prev.blobs[b].ymax)
                    blob_mismatches++;
            end
        end

        if (hist_mismatches == 0 && blob_mismatches == 0 && now.frame_id === prev.frame_id)
            pass_msg({label, ": held buffer bit-identical (hist+blobs+frame_id)"});
        else begin
            fail_msg($sformatf("%s: held buffer CHANGED -- hist_mismatches=%0d blob_mismatches=%0d frame_id %0d->%0d",
                     label, hist_mismatches, blob_mismatches, prev.frame_id, now.frame_id));
        end
    endtask

    // =========================================================================
    // Golden-model comparison helpers
    // =========================================================================
    task automatic check_hist_vs_golden(input string label, input logic [31:0] hist [0:255],
                                         input int golden [0:255]);
        int mismatches;
        mismatches = 0;
        for (int i = 0; i < 256; i++) begin
            if (hist[i] !== 32'(golden[i])) begin
                if (mismatches < 8)
                    $display("[%0t ns] [FAIL]   %s: bin[%0d] got %0d expected %0d",
                             $time, label, i, hist[i], golden[i]);
                mismatches++;
            end
        end
        if (mismatches == 0) pass_msg({label, ": all 256 bins match golden"});
        else fail_msg($sformatf("%s: %0d bin mismatches", label, mismatches));
    endtask

    // =========================================================================
    // Test sequence
    // =========================================================================
    string  frame_files [13];
    int     frame_w [13];
    int     frame_h [13];

    initial begin
        frame_files[0]  = "frame_0000.hex"; frame_w[0]  = 1280; frame_h[0]  = 800;
        frame_files[1]  = "frame_0001.hex"; frame_w[1]  = 1280; frame_h[1]  = 720;
        frame_files[2]  = "frame_0002.hex"; frame_w[2]  = 640;  frame_h[2]  = 400;
        frame_files[3]  = "frame_0003.hex"; frame_w[3]  = 1280; frame_h[3]  = 800;
        frame_files[5]  = "frame_0005.hex"; frame_w[5]  = 640;  frame_h[5]  = 400;
        frame_files[7]  = "frame_0007.hex"; frame_w[7]  = 1280; frame_h[7]  = 800;
        frame_files[10] = "frame_0010.hex"; frame_w[10] = 640;  frame_h[10] = 400;
        frame_files[11] = "frame_0011.hex"; frame_w[11] = 640;  frame_h[11] = 400;
        frame_files[12] = "frame_0012.hex"; frame_w[12] = 640;  frame_h[12] = 400;
    end

    task automatic hw_reset();
        aresetn = 1'b0;
        repeat (20) @(posedge clk);
        aresetn = 1'b1;
        repeat (400) @(posedge clk); // post-reset histogram scrub of both banks
    endtask
