// test_ack_race.svh -- RESULTS_ACK landing on the single FC_PUBLISH cycle.
// Self-calibrating: the ACK is issued through the real AXI frontdoor, timed so
// that ack_pulse coincides with fc_state==FC_PUBLISH of the second frame.

// ---- monitor (module scope; sampled values at each posedge) ----
int unsigned ar_cyc = 0;
int unsigned ar_copy_n = 0;          // number of FC_COPY entries seen
int unsigned ar_copy_cyc = 0;        // cycle of most recent FC_COPY entry
int unsigned ar_pub_cyc = 0;         // cycle of most recent FC_PUBLISH sample
int unsigned ar_ack_cyc = 0;         // cycle of most recent ack_pulse sample
int unsigned ar_ack_n = 0;
int unsigned ar_publish_cycles = 0;
bit          ar_coincidence = 1'b0;
logic [3:0]  ar_prev_state = 4'd0;

always @(posedge clk) begin
    if (dut.fc_state == 4'd7 && ar_prev_state != 4'd7) begin   // FC_COPY entry
        ar_copy_n   <= ar_copy_n + 1;
        ar_copy_cyc <= ar_cyc;
    end
    if (dut.fc_state == 4'd8) begin                            // FC_PUBLISH
        ar_pub_cyc        <= ar_cyc;
        ar_publish_cycles <= ar_publish_cycles + 1;
    end
    if (dut.ack_pulse) begin
        ar_ack_cyc <= ar_cyc;
        ar_ack_n   <= ar_ack_n + 1;
    end
    if (dut.ack_pulse && dut.fc_state == 4'd8) ar_coincidence <= 1'b1;
    ar_prev_state <= dut.fc_state;
    ar_cyc <= ar_cyc + 1;
end

task automatic test_ack_race();
    bit          irq_ok;
    logic [31:0] st, st_a, fid, drp;
    int          L, P, launch;
    int unsigned c0, cB, copy_n_before;
    $display("\n===== Group AR: RESULTS_ACK coincident with FC_PUBLISH =====");

    hw_reset();
    load_frame_hex(frame_files[2], frame_w[2], frame_h[2]);
    arm_continuous(frame_w[2], frame_h[2], 128);
    repeat (10) @(posedge clk);
    ar_publish_cycles = 0;
    ar_coincidence    = 1'b0;

    // ---- calibrate L: AXI write -> ack_pulse ----
    @(negedge clk);
    c0 = ar_cyc;
    axi_write(`MOCAP_REG_CMD, `MOCAP_CMD_RESULTS_ACK);
    repeat (20) @(posedge clk);
    L = int'(ar_ack_cyc) - int'(c0);
    ar_coincidence = 1'b0;

    // ---- frame A: no ACK ----
    stream_frame();
    wait_irq(IRQ_TIMEOUT, irq_ok);
    repeat (5) @(posedge clk);
    P = int'(ar_pub_cyc) - int'(ar_copy_cyc);
    axi_read(`MOCAP_REG_STATUS, st_a);
    axi_read(`MOCAP_REG_FRAME_ID, fid);
    check32("AR: setup: frame A FRAME_ID == 1", fid, 32'd1);
    $display("AR: [CAL] L=%0d P=%0d (A copy_cyc=%0d publish_cyc=%0d)", L, P, ar_copy_cyc, ar_pub_cyc);

    if (P - L < 1) begin
        fail_msg($sformatf("AR: calibration impossible: P=%0d L=%0d (need P-L>=1)", P, L));
        return;
    end

    // ---- frame B: ACK timed onto the FC_PUBLISH cycle ----
    copy_n_before = ar_copy_n;
    fork
        stream_frame();
        begin
            @(negedge clk);
            while (ar_copy_n == copy_n_before) @(negedge clk);
            cB = ar_copy_cyc;
            while (ar_cyc != cB + P - L) @(negedge clk);
            launch = int'(ar_cyc);
            axi_write(`MOCAP_REG_CMD, `MOCAP_CMD_RESULTS_ACK);
        end
    join
    repeat (50) @(posedge clk);
    $display("AR: [CAL] B: cB=%0d launch=%0d ack_cyc=%0d publish_cyc=%0d (expected ack=%0d)",
             cB, launch, ar_ack_cyc, ar_pub_cyc, cB + P);

    check("AR: ACK landed on the FC_PUBLISH cycle (non-vacuous)", ar_coincidence, 1);
    check("AR: frame_done_irq_o == 1", frame_done_irq_o, 1);
    axi_read(`MOCAP_REG_STATUS, st);
    axi_read(`MOCAP_REG_FRAME_ID, fid);
    axi_read(`MOCAP_REG_DROPPED_FRAMES, drp);
    check("AR: STATUS.RESULTS_VALID == 1", st[`MOCAP_STATUS_RESULTS_VALID_B], 1);
    check("AR: STATUS.FRAME_DONE_IRQ == 1", st[`MOCAP_STATUS_FRAME_DONE_IRQ_B], 1);
    check32("AR: FRAME_ID == 2", fid, 32'd2);
    check32("AR: DROPPED_FRAMES == 0", drp, 32'd0);
    check("AR: READ_BANK flipped vs frame A", st[`MOCAP_STATUS_READ_BANK_B], ~st_a[`MOCAP_STATUS_READ_BANK_B]);
    check32("AR: BLOB_COUNT == 10", `MOCAP_STATUS_GET_BLOB_COUNT(st), 32'd10);
    check32("AR: publish cycles == FRAME_ID + DROPPED_FRAMES", 32'(ar_publish_cycles), fid + drp);

    // ---- liveness ----
    results_ack();
    stream_frame();
    wait_irq(IRQ_TIMEOUT, irq_ok);
    check("AR: liveness: frame C IRQ", irq_ok, 1);
    axi_read(`MOCAP_REG_FRAME_ID, fid);
    axi_read(`MOCAP_REG_DROPPED_FRAMES, drp);
    check32("AR: liveness: FRAME_ID == 3", fid, 32'd3);
    check32("AR: liveness: DROPPED_FRAMES == 0", drp, 32'd0);
    results_ack();
endtask
