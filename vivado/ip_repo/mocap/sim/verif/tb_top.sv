// tb_top.sv -- top of the mocap testbench.
//
//   +TEST=<name>|all   test(s) to run (see `make tests`)
//   +SEED=<n>          seed for $urandom (beat jitter etc.), printed in the log
// DUT variant (compile define): default = SV core mocap_top; TOP_WRAPPER = the
// Verilog IP-Integrator shell mocap_wrapper (what Vivado instantiates).
// Generics MAX_BLOBS / MAX_RUNS_PER_ROW come from xelab -generic_top.
//
// PASS criteria (scripts/regress.sh): "SUCCESS: ALL TESTS PASSED" and no FAIL line.

`timescale 1ns / 1ps

module tb_top #(
    parameter int MAX_BLOBS        = 32,
    parameter int MAX_RUNS_PER_ROW = 32
);
    import tb_pkg::*;

    logic clk = 1'b0;
    always #2.5 clk = ~clk;   // 200 MHz

    axil_if  axil (clk);
    axis_if  axis (clk);
    probe_if p    (clk);

`ifdef TOP_WRAPPER
    mocap_wrapper #(
        .MAX_BLOBS        (MAX_BLOBS),
        .MAX_RUNS_PER_ROW (MAX_RUNS_PER_ROW)
    ) dut (
`else
    mocap_top #(
        .MAX_BLOBS        (MAX_BLOBS),
        .MAX_RUNS_PER_ROW (MAX_RUNS_PER_ROW),
        .AXIS_DATA_WIDTH  (32)
    ) dut (
`endif
        .aclk             (clk),
        .aresetn          (p.aresetn),
        .s_axi_awaddr     (axil.awaddr),
        .s_axi_awprot     (axil.awprot),
        .s_axi_awvalid    (axil.awvalid),
        .s_axi_awready    (axil.awready),
        .s_axi_wdata      (axil.wdata),
        .s_axi_wstrb      (axil.wstrb),
        .s_axi_wvalid     (axil.wvalid),
        .s_axi_wready     (axil.wready),
        .s_axi_bresp      (axil.bresp),
        .s_axi_bvalid     (axil.bvalid),
        .s_axi_bready     (axil.bready),
        .s_axi_araddr     (axil.araddr),
        .s_axi_arprot     (axil.arprot),
        .s_axi_arvalid    (axil.arvalid),
        .s_axi_arready    (axil.arready),
        .s_axi_rdata      (axil.rdata),
        .s_axi_rresp      (axil.rresp),
        .s_axi_rvalid     (axil.rvalid),
        .s_axi_rready     (axil.rready),
        .s_axis_tdata     (axis.s_tdata),
        .s_axis_tdest     (axis.s_tdest),
        .s_axis_tuser     (axis.s_tuser),
        .s_axis_tlast     (axis.s_tlast),
        .s_axis_tvalid    (axis.s_tvalid),
        .s_axis_tready    (axis.s_tready),
        .m_axis_tdata     (axis.m_tdata),
        .m_axis_tkeep     (axis.m_tkeep),
        .m_axis_tuser     (axis.m_tuser),
        .m_axis_tlast     (axis.m_tlast),
        .m_axis_tvalid    (axis.m_tvalid),
        .m_axis_tready    (axis.m_tready),
        .frame_done_irq_o (p.irq)
    );

    // ---- probes of DUT internals ----
`ifdef TOP_WRAPPER
    `define CORE dut.u_mocap_top
`else
    `define CORE dut
`endif
    assign p.fc_state      = `CORE.fc_state;
    assign p.ack_pulse     = `CORE.ack_pulse;
    assign p.read_bank     = `CORE.read_bank_q;
    assign p.hist_fifo_err = `CORE.hist_fifo_err_sticky;

    // +FC_TRACE: log every frame-control state change (cycle-level debug / timing diffs)
    bit         fc_trace = $test$plusargs("FC_TRACE");
    logic [3:0] fc_prev  = 4'hF;
    always @(posedge clk) begin
        if (fc_trace && p.fc_state !== fc_prev)
            $display("[FC_TRACE] %0t ns fc_state %0d -> %0d", $time, fc_prev, p.fc_state);
        fc_prev <= p.fc_state;
    end

    // =========================================================================
    // Test dispatch
    // =========================================================================
    env e;

    task automatic run_one(test_base t, ref int n_ok, ref int n_bad);
        int unsigned p0 = n_pass, f0 = n_fail;
        bit timed_out = 0;
        time t0;

        e.idle_bus();
        e.hw_reset();
        e.reset_pulse();

        $display("\n########## TEST %s (budget %0d ns) ##########", t.name, t.budget_ns);
        t0 = $time;
        // Isolating fork: `disable fork` must only kill this test's threads, not
        // env threads (axis_sink.run) spawned earlier from this same process.
        fork begin
            fork
                t.run();
                begin #(t.budget_ns * 1ns); timed_out = 1; end
            join_any
            disable fork;
        end join
        if (timed_out) tb_fail($sformatf("%s: TIMEOUT after %0d ns", t.name, t.budget_ns));

        if (n_fail == f0) n_ok++; else n_bad++;
        $display("[TEST] %s: %s (+%0d pass, +%0d fail) duration %0d ns", t.name,
                 (n_fail == f0) ? "PASS" : "FAIL", n_pass - p0, n_fail - f0, $time - t0);
    endtask

    initial begin : main
        string     test_name;
        int        seed;
        string     names[$];
        test_base  t;
        static int n_ok = 0, n_bad = 0;

        $timeformat(-9, 0, "", 1);
        if (!$value$plusargs("TEST=%s", test_name)) test_name = "all";
        if (!$value$plusargs("SEED=%d", seed)) seed = 1;
        process::self().srandom(seed);

        $display("==============================================");
        $display("  tb_top -- mocap testbench  TEST=%s SEED=%0d", test_name, seed);
`ifdef TOP_WRAPPER
        $display("  DUT=mocap_wrapper  MAX_BLOBS=%0d MAX_RUNS_PER_ROW=%0d", MAX_BLOBS, MAX_RUNS_PER_ROW);
`else
        $display("  DUT=mocap_top      MAX_BLOBS=%0d MAX_RUNS_PER_ROW=%0d", MAX_BLOBS, MAX_RUNS_PER_ROW);
`endif
        $display("==============================================");

        e = new(axil, axis, p, MAX_BLOBS, MAX_RUNS_PER_ROW);
        e.src.seed(seed);
        e.start();

        all_test_names(names);
        if (test_name != "all") begin
            names.delete();
            names.push_back(test_name);
        end
        foreach (names[i]) begin
            t = create_test(names[i], e);
            if (t == null) $fatal(1, "unknown TEST '%s' (see `make tests`)", names[i]);
            run_one(t, n_ok, n_bad);
        end

        $display("\n==============================================");
        $display("  Tests: %0d passed, %0d failed", n_ok, n_bad);
        $display("  Results: %0d passed, %0d failed", n_pass, n_fail);
        $display("==============================================");
        if (n_fail == 0) $display("  SUCCESS: ALL TESTS PASSED");
        else             $display("  ERROR: %0d FAILURE(S) DETECTED", n_fail);
        $finish;
    end
endmodule
