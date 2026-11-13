// test_edge_frames.svh -- Group D: edge frames
task automatic test_edge_frames();
    bit irq_ok;
        // =====================================================================
        // Group D -- edge frames: all-black (0 blobs), single-pixel (1 blob),
        //            overlapping-merge (1 blob)
        // =====================================================================
        $display("\n===== Group D: edge frames =====");
        begin : group_d
            logic [31:0] status_val;
            int          blob_count;
            blob_desc_t  blobs [0:MAX_BLOBS-1];

            // D1: all-black frame 3 -> 0 blobs
            hw_reset();
            load_frame_hex(frame_files[3], frame_w[3], frame_h[3]);
            arm_continuous(frame_w[3], frame_h[3], 128);
            stream_frame();
            wait_irq(IRQ_TIMEOUT, irq_ok);
            axi_read(`MOCAP_REG_STATUS, status_val);
            blob_count = int'(`MOCAP_STATUS_GET_BLOB_COUNT(status_val));
            check32("D: all-black frame -> 0 blobs (STATUS.BLOB_COUNT)", 32'(blob_count), 32'd0);
            results_ack();

            // D2: single-pixel frame 5 -> 1 blob (SW-visible path)
            hw_reset();
            load_frame_hex(frame_files[5], frame_w[5], frame_h[5]);
            arm_continuous(frame_w[5], frame_h[5], 128);
            stream_frame();
            wait_irq(IRQ_TIMEOUT, irq_ok);
            axi_read(`MOCAP_REG_STATUS, status_val);
            blob_count = int'(`MOCAP_STATUS_GET_BLOB_COUNT(status_val));
            check32("D: single-pixel frame -> 1 blob (STATUS.BLOB_COUNT)", 32'(blob_count), 32'd1);
            read_blobs(blob_count, blobs);
            check32("D: single-pixel blob count field == 1", blobs[0].count, 32'd1);
            check32("D: single-pixel blob xmin == 100", 32'(blobs[0].xmin), 32'd100);
            results_ack();

            // D3: overlapping-merge frame 7 -> 1 blob
            hw_reset();
            load_frame_hex(frame_files[7], frame_w[7], frame_h[7]);
            arm_continuous(frame_w[7], frame_h[7], 128);
            s_axis_accept_cnt = 0;
            stream_frame();
            wait_irq(IRQ_TIMEOUT, irq_ok);
            axi_read(`MOCAP_REG_STATUS, status_val);
            blob_count = int'(`MOCAP_STATUS_GET_BLOB_COUNT(status_val));
            // (Earlier iteration of this TB mis-sized frame_mem/MAX_FRAME_WORDS
            // for 640x400 only, silently truncating this 1280x800 frame and
            // producing a false "0 blobs" result that looked like an RTL merge
            // bug. Fixed by sizing MAX_FRAME_WORDS for the largest frame used
            // -- see its declaration above. With the correct frame data,
            // blob_table's merge path (BT_DO_MERGE/BT_FIND_MA/BT_FIND_MB/
            // BT_MERGE_UF) works correctly through mocap_wrapper's glue.)
            check32("D: overlapping blobs merge -> 1 blob (STATUS.BLOB_COUNT)", 32'(blob_count), 32'd1);
            results_ack();
        end
endtask
