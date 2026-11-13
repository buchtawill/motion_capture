// tb_mocap_wrapper.sv
// Self-checking testbench for mocap_wrapper (fused histogram + RLE blob
// detector behind one AXI4-Lite regblock, race-free HW double buffer).
//
// See /home/will/Desktop/motion_capture/agents/PLAN_new_hw_pipeline.md for the
// architecture this testbench is proving (ping-pong ownership, keep-latest
// overrun, ACK protocol).
//
// Test groups:
//   A — datapath correctness (hist bins/pixel_sum, blobs, passthrough) vs.
//       Python golden models (isp_hist_model.py / blob_detect_rle_model.py)
//   B — register/contract (reset defaults, HIST_ADDR/BLOB_ADDR autoinc+wrap,
//       STATUS.READ_BANK / RESULTS_VALID)
//   C — double-buffer / ownership / race (the core of this DUT)
//   D — edge frames (all-black, single-pixel, overlapping-merge)
//   E — reset behavior mid-run
//
// NOTE on blob reads: BLOB_ADDR autoincrement fires on the address-phase of
//   a BLOB_COUNT_RD read (mocap_regs.sv: hwif_in.BLOB_ADDR.BLOB_ADDR.we
//   asserted at that read's decoded_reg_strb cycle), and the BLOB_ADDR
//   register FF updates on the very next clock. Because each AXI4-Lite
//   field is a *separate* transaction (separate AR handshake several cycles
//   later), reading all seven fields of one blob with autoinc enabled would
//   race: BLOB_COUNT_RD's autoinc could fire before SX/SY/... are read,
//   pulling them from the *next* index. read_blobs() below avoids this by
//   disabling BLOB_ADDR_AUTOINC and setting BLOB_ADDR explicitly per blob;
//   a dedicated Group-B check (`autoinc_blob`) isolates and verifies the
//   autoincrement/wrap behavior on its own so it is still covered.

//
// Layout (everything is `included into ONE module scope so the `dut.` backdoor
// hierarchical references keep working):
//   mocap_env.svh   -- signals, DUT, tasks, monitors (shared infrastructure)
//   tests/*.svh     -- one `task automatic test_<name>()` per file
//   this file       -- dispatcher (+TEST=<name>|all), per-test reset/watchdog,
//                      summary.  Run one test:  make run TEST=<name>

`timescale 1ns / 1ps

`include "mocap_regs_defines.svh"

module tb_mocap_wrapper;

`include "mocap_env.svh"

`include "tests/test_regs.svh"
`include "tests/test_datapath.svh"
`include "tests/test_edge_frames.svh"
`include "tests/test_pingpong.svh"
`include "tests/test_ownership.svh"
`include "tests/test_reset.svh"
`include "tests/test_cycle_cnt.svh"
`include "tests/test_fifo_ovfl.svh"
`include "tests/test_ack_race.svh"

    // =========================================================================
    // Test table (original group order) + per-test watchdog budgets (ns)
    // =========================================================================
    localparam int N_TESTS = 9;
    string          test_names   [N_TESTS] = '{"regs", "datapath", "edge_frames", "pingpong",
                                               "ownership", "reset", "cycle_cnt", "fifo_ovfl", "ack_race"};
    longint unsigned test_budgets [N_TESTS] = '{2_000_000, 6_000_000, 52_000_000, 35_000_000, 18_000_000, 6_000_000, 2_000_000, 84_000_000, 20_000_000};
    bit             test_ran     [N_TESTS];
    bit             test_ok      [N_TESTS];
    int             test_pass    [N_TESTS];
    int             test_fail    [N_TESTS];
    int             test_sb      [N_TESTS];
    longint unsigned test_ns     [N_TESTS];

    localparam longint unsigned WATCHDOG_MARGIN_NS = 5_000_000;

    task automatic run_test_body(input string name);
        case (name)
            "regs":        test_regs();
            "datapath":    test_datapath();
            "edge_frames": test_edge_frames();
            "pingpong":    test_pingpong();
            "ownership":   test_ownership();
            "reset":       test_reset();
            "cycle_cnt":   test_cycle_cnt();
            "fifo_ovfl":   test_fifo_ovfl();
            "ack_race":    test_ack_race();
            default:       $fatal(1, "run_test_body: unknown test '%s'", name);
        endcase
    endtask

    task automatic run_test(input string name, input longint unsigned budget_ns, input int idx);
        int  p0, f0, s0;
        bit  timed_out;
        time t0;

        // (1) idle every TB-driven bus signal (a prior killed test may have left them dirty)
        s_axis_tvalid = 1'b0;
        s_axis_tlast  = 1'b0;
        s_axis_tuser  = 1'b0;
        s_axi_awvalid = 1'b0;
        s_axi_wvalid  = 1'b0;
        s_axi_arvalid = 1'b0;
        bp_enable     = 1'b0;

        // (2) hardware reset, (3) CMD.RESET pulse
        hw_reset();
        do_reset_pulse();

        $display("\n########## TEST %s (budget %0d ns) ##########", name, budget_ns);
        p0 = pass_count; f0 = fail_count; s0 = idle_sideband_err;
        t0 = $time;
        timed_out = 1'b0;

        // (4) test body vs watchdog
        fork
            run_test_body(name);
            begin
                #(budget_ns * 1ns);
                timed_out = 1'b1;
            end
        join_any
        disable fork;
        if (timed_out) begin
            fail_count++;
            $display("[%0t ns] [FAIL] %s: TIMEOUT", $time, name);
        end

        // (5) per-test result line
        test_pass[idx] = pass_count - p0;
        test_fail[idx] = fail_count - f0;
        test_sb[idx]   = idle_sideband_err - s0;
        test_ns[idx]   = ($time - t0);
        test_ran[idx]  = 1'b1;
        test_ok[idx]   = (test_fail[idx] == 0) && (test_sb[idx] == 0);
        $display("[TEST] %s: %s (+%0d pass, +%0d fail, +%0d sideband)", name,
                 test_ok[idx] ? "PASS" : "FAIL", test_pass[idx], test_fail[idx], test_sb[idx]);
        $display("[TEST] %s: duration %0d ns", name, test_ns[idx]);
    endtask

    // =========================================================================
    // Main
    // =========================================================================
    initial begin : test_main
        string test_name;
        bit    found;

        $timeformat(-9, 0, "", 1);
        if (!$value$plusargs("TEST=%s", test_name)) test_name = "all";

        $display("==============================================");
        $display("  tb_mocap_wrapper -- self-checking test suite (TEST=%s)", test_name);
        $display("==============================================");

        found = (test_name == "all");
        for (int i = 0; i < N_TESTS; i++) if (test_names[i] == test_name) found = 1'b1;
        if (!found) begin
            $display("ERROR: unknown TEST '%s'. Valid names:", test_name);
            $display("  all");
            for (int i = 0; i < N_TESTS; i++) $display("  %s", test_names[i]);
            $fatal(1, "unknown TEST name");
        end

        for (int i = 0; i < N_TESTS; i++)
            if (test_name == "all" || test_name == test_names[i])
                run_test(test_names[i], test_budgets[i], i);

        // ---------------------------------------------------------------------
        // Summary
        // ---------------------------------------------------------------------
        $display("\n----------------------------------------------");
        $display("  Per-test results");
        $display("----------------------------------------------");
        for (int i = 0; i < N_TESTS; i++)
            if (test_ran[i])
                $display("  %-12s %s  (+%0d pass, +%0d fail, +%0d sideband)", test_names[i],
                         test_ok[i] ? "PASS" : "FAIL", test_pass[i], test_fail[i], test_sb[i]);

        if (idle_sideband_err != 0) begin
            fail_count += idle_sideband_err;
            $display("[%0t ns] [FAIL] %0d idle-bus sideband glitches (tuser/tlast set while tvalid=0)",
                     $time, idle_sideband_err);
        end
        $display("\n==============================================");
        $display("  Results: %0d passed, %0d failed", pass_count, fail_count);
        $display("==============================================");
        if (fail_count == 0)
            $display("  SUCCESS: ALL TESTS PASSED");
        else
            $display("  ERROR: %0d FAILURE(S) DETECTED", fail_count);

        $finish;
    end

    // Global backstop: sum of all per-test budgets + margin.
    initial begin : timeout_watchdog
        longint unsigned total_ns;
        total_ns = WATCHDOG_MARGIN_NS;
        foreach (test_budgets[i]) total_ns += test_budgets[i];
        #(total_ns * 1ns);
        $display("[TIMEOUT] Simulation exceeded global backstop of %0d ns", total_ns);
        $fatal;
    end

endmodule
