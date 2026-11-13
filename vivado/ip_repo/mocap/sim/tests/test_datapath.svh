// test_datapath.svh -- Group A: datapath correctness
task automatic test_datapath();
    bit irq_ok;
        // =====================================================================
        // Group A -- datapath correctness on a single 640x400 frame (idx 2)
        // =====================================================================
        $display("\n===== Group A: datapath correctness (frame 2, 640x400) =====");
        begin : group_a
            logic [31:0] hist [0:255];
            longint      pixel_sum_check;
            blob_desc_t  blobs [0:MAX_BLOBS-1];
            logic [31:0] status_val, pixel_sum_val;
            int          blob_count;

            hw_reset();
            load_frame_hex(frame_files[2], frame_w[2], frame_h[2]);

            pt_active = 1'b0; @(posedge clk); pt_wr = 0; @(posedge clk); pt_active = 1'b1;
            bp_enable = 1'b1;

            arm_continuous(frame_w[2], frame_h[2], 128);
            stream_frame();

            wait_irq(IRQ_TIMEOUT, irq_ok);
            check("A: frame_done_irq after frame 2", frame_done_irq_o, 1'b1);
            check("A: no hist FIFO overflow (STATUS.HIST_FIFO_ERR clear)", dut.hist_fifo_err_sticky, 1'b0);

            dump_histogram(hist);
            write_hist_hex("hist_rtl_0002.hex", hist);

            axi_read(`MOCAP_REG_PIXEL_SUM, pixel_sum_val);
            pixel_sum_check = 0;
            for (int i = 0; i < 256; i++) pixel_sum_check += longint'(hist[i]) * longint'(i);
            check32("A: sum(bin[i]*i) == PIXEL_SUM", pixel_sum_val, pixel_sum_check[31:0]);

            // Backdoor cross-check against read_bank_q's live hist_mem
            begin
                int mism;
                mism = 0;
                if (dut.read_bank_q == 1'b0) begin
                    for (int i = 0; i < 256; i++)
                        if (dut.g_hist[0].u_hist.hist_mem[i] !== hist[i][19:0]) mism++;
                end else begin
                    for (int i = 0; i < 256; i++)
                        if (dut.g_hist[1].u_hist.hist_mem[i] !== hist[i][19:0]) mism++;
                end
                if (mism == 0) pass_msg("A: backdoor hist_mem == HIST_DATA dump");
                else fail_msg($sformatf("A: backdoor hist_mem mismatch count=%0d", mism));
            end

            // SW-visible path: STATUS.BLOB_COUNT is current/correct as of this
            // frame's IRQ (mocap_wrapper's FC_LATCH state captures bt_blob_count
            // after blob_table's own blob_count register settles).
            axi_read(`MOCAP_REG_STATUS, status_val);
            blob_count = int'(`MOCAP_STATUS_GET_BLOB_COUNT(status_val));
            check32("A: STATUS.BLOB_COUNT == 10 (frame 2 meta)", 32'(blob_count), 32'd10);
            read_blobs(blob_count, blobs);
            write_blobs_hex("blobs_rtl_0002.hex", blob_count, blobs);

            verify_passthrough((frame_w[2] * frame_h[2]) / 4);
            bp_enable = 1'b0;
            results_ack();
        end
endtask
