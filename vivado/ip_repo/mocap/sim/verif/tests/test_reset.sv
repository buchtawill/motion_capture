// test_reset: CTRL.ENABLE=0 + CMD.RESET mid-run returns to READY with cleared
// counters (was Group E).
class test_reset extends test_base;
    function new(env e); super.new(e); name = "reset"; budget_ns = 6_000_000; endfunction

    task run();
        frame        f = e.db.get_frame(10);
        logic [31:0] v;
        bit          ok;
        frame_irq(f, ok);
        e.rd(`MOCAP_REG_FRAME_ID, v);
        tb_check32("E: FRAME_ID == 1 before reset", v, 32'd1);

        e.ctrl_enable = 0;
        e.ctrl_update();        // stop continuous capture
        e.reset_pulse();        // clear dynamic state
        e.wait_clk(400);

        e.read_status(v);
        tb_check1("E: STATUS.READY returns after RESET", v[`MOCAP_STATUS_READY_B], 1'b1);
        tb_check1("E: STATUS.RESULTS_VALID low after RESET", v[`MOCAP_STATUS_RESULTS_VALID_B], 1'b0);
        e.rd(`MOCAP_REG_FRAME_ID, v);       tb_check32("E: FRAME_ID cleared after RESET", v, 32'h0);
        e.rd(`MOCAP_REG_DROPPED_FRAMES, v); tb_check32("E: DROPPED_FRAMES cleared after RESET", v, 32'h0);
    endtask
endclass
