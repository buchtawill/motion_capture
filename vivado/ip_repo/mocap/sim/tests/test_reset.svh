// test_reset.svh -- Group E: reset mid-run
task automatic test_reset();
    bit irq_ok;
        // =====================================================================
        // Group E -- reset mid-run
        // =====================================================================
        $display("\n===== Group E: reset mid-run =====");
        begin : group_e
            logic [31:0] status_val, frame_id_val, dropped_val;

            hw_reset();
            load_frame_hex(frame_files[10], frame_w[10], frame_h[10]);
            arm_continuous(frame_w[10], frame_h[10], 128);
            stream_frame();
            wait_irq(IRQ_TIMEOUT, irq_ok);
            axi_read(`MOCAP_REG_FRAME_ID, frame_id_val);
            check32("E: FRAME_ID == 1 before reset", frame_id_val, 32'd1);

            // Mid-run reset. CMD.RESET clears dynamic state but is orthogonal to
            // the sticky CTRL.ENABLE, so to land in READY we must first push
            // ENABLE=0 to CTRL (settings) to stop continuous re-arming, THEN
            // pulse CMD.RESET to clear counters/buffers/FRAME_ID.
            ctrl_enable_q = 1'b0;
            ctrl_update();      // write CTRL with ENABLE=0 (stops continuous capture)
            do_reset_pulse();   // pulse CMD.RESET (clears dynamic state)
            repeat (400) @(posedge clk);

            axi_read(`MOCAP_REG_STATUS, status_val);
            check("E: STATUS.READY returns after RESET", status_val[`MOCAP_STATUS_READY_B], 1'b1);
            check("E: STATUS.RESULTS_VALID low after RESET", status_val[`MOCAP_STATUS_RESULTS_VALID_B], 1'b0);
            axi_read(`MOCAP_REG_FRAME_ID, frame_id_val);
            check32("E: FRAME_ID cleared after RESET", frame_id_val, 32'h0);
            axi_read(`MOCAP_REG_DROPPED_FRAMES, dropped_val);
            check32("E: DROPPED_FRAMES cleared after RESET", dropped_val, 32'h0);
        end
endtask
