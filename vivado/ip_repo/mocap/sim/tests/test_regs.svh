// test_regs.svh -- Group B: reset defaults + HIST/BLOB autoinc+wrap
task automatic test_regs();
    logic [31:0] rdata;
        // =====================================================================
        // Group B -- register/contract: reset defaults
        // =====================================================================
        $display("\n===== Group B: reset defaults =====");
        axi_read(`MOCAP_REG_HRES, rdata);
        check32("B: HRES reset = 640", rdata[15:0], 16'd640);
        axi_read(`MOCAP_REG_VRES, rdata);
        check32("B: VRES reset = 400", rdata[15:0], 16'd400);
        axi_read(`MOCAP_REG_CTRL, rdata);
        check32("B: CTRL reset = autoincs=1, THRESHOLD=128, ENABLE=0",
                 rdata, `MOCAP_CTRL_RESET_VALUE);
        axi_read(`MOCAP_REG_MAX_BLOBS_CFG, rdata);
        check32("B: MAX_BLOBS_CFG = MAX_BLOBS", rdata[15:0], 16'(MAX_BLOBS));
        axi_read(`MOCAP_REG_FRAME_ID, rdata);
        check32("B: FRAME_ID = 0 after reset", rdata, 32'h0);
        axi_read(`MOCAP_REG_DROPPED_FRAMES, rdata);
        check32("B: DROPPED_FRAMES = 0 after reset", rdata, 32'h0);
        axi_read(`MOCAP_REG_STATUS, rdata);
        check("B: STATUS.RESULTS_VALID = 0 after reset", rdata[`MOCAP_STATUS_RESULTS_VALID_B], 1'b0);
        check("B: STATUS.OVERRUN = 0 after reset", rdata[`MOCAP_STATUS_OVERRUN_B], 1'b0);

        // =====================================================================
        // Group B -- HIST_ADDR / BLOB_ADDR autoinc + wrap (isolated checks)
        // =====================================================================
        $display("\n===== Group B: HIST_ADDR / BLOB_ADDR autoinc+wrap =====");
        axi_write(`MOCAP_REG_HIST_ADDR, 32'd255);
        axi_read(`MOCAP_REG_HIST_DATA, rdata); // consumes bin 255, autoinc fires
        axi_read(`MOCAP_REG_HIST_ADDR, rdata);
        check32("B: HIST_ADDR wraps 255->0 on HIST_DATA read (autoinc=1)", rdata[7:0], 8'h0);

        axi_write(`MOCAP_REG_BLOB_ADDR, 32'(MAX_BLOBS - 1));
        axi_read(`MOCAP_REG_BLOB_COUNT_RD, rdata); // triggers autoinc, wraps MAX_BLOBS-1 -> 0
        axi_read(`MOCAP_REG_BLOB_ADDR, rdata);
        check32("B: BLOB_ADDR wraps MAX_BLOBS-1->0 on COUNT_RD read (autoinc=1)", rdata[7:0], 8'h0);

        axi_write(`MOCAP_REG_BLOB_ADDR, 32'd5);
        axi_read(`MOCAP_REG_BLOB_COUNT_RD, rdata); // autoinc 5->6
        axi_read(`MOCAP_REG_BLOB_ADDR, rdata);
        check32("B: BLOB_ADDR autoinc 5->6", rdata[7:0], 8'h6);
endtask
