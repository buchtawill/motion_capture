// test_pingpong.svh -- Groups C1 + C4: ping-pong and continuous no-reprime
task automatic test_pingpong();
    bit irq_ok;
        // =====================================================================
        // Group C1 -- ping-pong: A->IRQ->read+verify+ACK->B->IRQ->read+verify+ACK
        // =====================================================================
        $display("\n===== Group C1: ping-pong double buffer =====");
        begin : group_c1
            logic [31:0] status_val, frame_id_a, frame_id_b;
            logic        read_bank_a, read_bank_b;
            int          blob_count;
            blob_desc_t  blobs [0:MAX_BLOBS-1];

            hw_reset();

            load_frame_hex(frame_files[10], frame_w[10], frame_h[10]);
            arm_continuous(frame_w[10], frame_h[10], 128);
            stream_frame();
            wait_irq(IRQ_TIMEOUT, irq_ok);
            axi_read(`MOCAP_REG_STATUS, status_val);
            read_bank_a = status_val[`MOCAP_STATUS_READ_BANK_B];
            axi_read(`MOCAP_REG_FRAME_ID, frame_id_a);
            check32("C1: frame A FRAME_ID == 1", frame_id_a, 32'd1);
            blob_count = int'(`MOCAP_STATUS_GET_BLOB_COUNT(status_val));
            read_blobs(blob_count, blobs);
            results_ack();

            load_frame_hex(frame_files[11], frame_w[11], frame_h[11]);
            stream_frame();
            wait_irq(IRQ_TIMEOUT, irq_ok);
            axi_read(`MOCAP_REG_STATUS, status_val);
            read_bank_b = status_val[`MOCAP_STATUS_READ_BANK_B];
            axi_read(`MOCAP_REG_FRAME_ID, frame_id_b);
            check32("C1: frame B FRAME_ID == 2", frame_id_b, 32'd2);
            check("C1: READ_BANK alternates A->B", read_bank_b, ~read_bank_a);
            results_ack();
        end

        // =====================================================================
        // Group C4 -- continuous no-reprime: ACK promptly, K=4 frames back-to-back
        // =====================================================================
        $display("\n===== Group C4: continuous no-reprime (K=4 frames) =====");
        begin : group_c4
            logic [31:0] status_val, dropped_val, frame_id_val;
            int          expected_blob_counts[4];

            hw_reset();
            expected_blob_counts[0] = 3;  // frame 10
            expected_blob_counts[1] = 7;  // frame 11
            expected_blob_counts[2] = 12; // frame 12
            expected_blob_counts[3] = 3;  // frame 10 again

            arm_continuous(frame_w[10], frame_h[10], 128);

            for (int k = 0; k < 4; k++) begin
                int fidx;
                fidx = (k == 3) ? 10 : (10 + k);
                load_frame_hex(frame_files[fidx], frame_w[fidx], frame_h[fidx]);
                stream_frame();
                wait_irq(IRQ_TIMEOUT, irq_ok);
                if (!irq_ok) continue;
                axi_read(`MOCAP_REG_STATUS, status_val);
                check32($sformatf("C4: frame %0d blob_count (STATUS.BLOB_COUNT)", k),
                        `MOCAP_STATUS_GET_BLOB_COUNT(status_val), 32'(expected_blob_counts[k]));
                axi_read(`MOCAP_REG_FRAME_ID, frame_id_val);
                check32($sformatf("C4: frame %0d FRAME_ID == %0d", k, k + 1), frame_id_val, 32'(k + 1));
                results_ack();
            end

            axi_read(`MOCAP_REG_DROPPED_FRAMES, dropped_val);
            check32("C4: DROPPED_FRAMES == 0 (prompt ACK)", dropped_val, 32'h0);
        end
endtask
