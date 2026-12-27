// test_regs: reset defaults, HIST_ADDR / BLOB_ADDR autoinc + wrap (was Group B).
class test_regs extends test_base;
    function new(env e); super.new(e); name = "regs"; budget_ns = 2_000_000; endfunction

    task run();
        logic [31:0] v;
        e.rd(`MOCAP_REG_HRES, v);           tb_check32("B: HRES reset = 640", v[15:0], 16'd640);
        e.rd(`MOCAP_REG_VRES, v);           tb_check32("B: VRES reset = 400", v[15:0], 16'd400);
        e.rd(`MOCAP_REG_CTRL, v);           tb_check32("B: CTRL reset value", v, `MOCAP_CTRL_RESET_VALUE);
        e.rd(`MOCAP_REG_MAX_BLOBS_CFG, v);  tb_check32("B: MAX_BLOBS_CFG = MAX_BLOBS", v[15:0], 16'(e.max_blobs));
        e.rd(`MOCAP_REG_FRAME_ID, v);       tb_check32("B: FRAME_ID = 0 after reset", v, 32'h0);
        e.rd(`MOCAP_REG_DROPPED_FRAMES, v); tb_check32("B: DROPPED_FRAMES = 0 after reset", v, 32'h0);
        e.read_status(v);
        tb_check1("B: STATUS.RESULTS_VALID = 0 after reset", v[`MOCAP_STATUS_RESULTS_VALID_B], 1'b0);
        tb_check1("B: STATUS.OVERRUN = 0 after reset", v[`MOCAP_STATUS_OVERRUN_B], 1'b0);

        e.wr(`MOCAP_REG_HIST_ADDR, 32'd255);
        e.rd(`MOCAP_REG_HIST_DATA, v);      // consumes bin 255, autoinc fires
        e.rd(`MOCAP_REG_HIST_ADDR, v);
        tb_check32("B: HIST_ADDR wraps 255->0 on HIST_DATA read", v[7:0], 8'h0);

        e.wr(`MOCAP_REG_BLOB_ADDR, 32'(e.max_blobs - 1));
        e.rd(`MOCAP_REG_BLOB_COUNT_RD, v);  // autoinc wraps MAX_BLOBS-1 -> 0
        e.rd(`MOCAP_REG_BLOB_ADDR, v);
        tb_check32("B: BLOB_ADDR wraps MAX_BLOBS-1->0 on COUNT_RD read", v[7:0], 8'h0);

        e.wr(`MOCAP_REG_BLOB_ADDR, 32'd5);
        e.rd(`MOCAP_REG_BLOB_COUNT_RD, v);  // autoinc 5->6
        e.rd(`MOCAP_REG_BLOB_ADDR, v);
        tb_check32("B: BLOB_ADDR autoinc 5->6", v[7:0], 8'h6);
    endtask
endclass
