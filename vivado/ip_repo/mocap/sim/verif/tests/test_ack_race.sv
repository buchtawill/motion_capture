// test_ack_race: RESULTS_ACK issued through the real AXI frontdoor so that
// ack_pulse lands exactly on frame B's FC_PUBLISH cycle (self-calibrating).
class test_ack_race extends test_base;
    // monitor state (sampled at each posedge, before the DUT's NBA updates)
    int unsigned cyc = 0, copy_n = 0, copy_cyc = 0, pub_cyc = 0, ack_cyc = 0, publish_cycles = 0;
    bit          coincidence = 0;
    logic [3:0]  prev_state = 4'd0;

    function new(env e); super.new(e); name = "ack_race"; budget_ns = 20_000_000; endfunction

    task monitor();
        forever begin
            @(posedge e.p.clk);
            if (e.p.fc_state == e.p.FC_COPY && prev_state != e.p.FC_COPY) begin copy_n++; copy_cyc = cyc; end
            if (e.p.fc_state == e.p.FC_PUBLISH) begin pub_cyc = cyc; publish_cycles++; end
            if (e.p.ack_pulse) ack_cyc = cyc;
            if (e.p.ack_pulse && e.p.fc_state == e.p.FC_PUBLISH) coincidence = 1;
            prev_state = e.p.fc_state;
            cyc++;
        end
    endtask

    task run();
        frame        f    = e.db.get_frame(2);
        expect_t     gold = e.db.get_expect(2);
        logic [31:0] st, st_a, fid, drp;
        int          L, P, launch;
        int unsigned c0, cB, copy_before;
        bit          ok;

        fork monitor(); join_none
        e.arm_frame(f);
        e.wait_clk(10);
        publish_cycles = 0;

        // calibrate L: AXI write -> ack_pulse
        @(negedge e.p.clk);
        c0 = cyc;
        e.ack();
        e.wait_clk(20);
        L = int'(ack_cyc) - int'(c0);
        coincidence = 0;

        // frame A, no ACK: P = FC_COPY entry -> FC_PUBLISH
        e.src.send(f);
        e.wait_irq(ok);
        e.wait_clk(5);
        P = int'(pub_cyc) - int'(copy_cyc);
        e.read_status(st_a);
        e.rd(`MOCAP_REG_FRAME_ID, fid);
        tb_check32("AR: setup: frame A FRAME_ID == 1", fid, 32'd1);
        info($sformatf("[CAL] L=%0d P=%0d", L, P));
        if (P - L < 1) begin
            tb_fail($sformatf("AR: calibration impossible: P=%0d L=%0d (need P-L>=1)", P, L));
            disable fork;
            return;
        end

        // frame B: ACK timed onto the FC_PUBLISH cycle
        copy_before = copy_n;
        fork
            e.src.send(f);
            begin
                @(negedge e.p.clk);
                while (copy_n == copy_before) @(negedge e.p.clk);
                cB = copy_cyc;
                while (cyc != cB + P - L) @(negedge e.p.clk);
                launch = int'(cyc);
                e.ack();
            end
        join
        e.wait_clk(50);
        info($sformatf("[CAL] B: cB=%0d launch=%0d ack_cyc=%0d publish_cyc=%0d", cB, launch, ack_cyc, pub_cyc));

        tb_check1("AR: ACK landed on the FC_PUBLISH cycle (non-vacuous)", coincidence, 1'b1);
        tb_check1("AR: frame_done_irq_o == 1", e.p.irq, 1'b1);
        e.read_status(st);
        e.rd(`MOCAP_REG_FRAME_ID, fid);
        e.rd(`MOCAP_REG_DROPPED_FRAMES, drp);
        tb_check1("AR: STATUS.RESULTS_VALID == 1", st[`MOCAP_STATUS_RESULTS_VALID_B], 1'b1);
        tb_check1("AR: STATUS.FRAME_DONE_IRQ == 1", st[`MOCAP_STATUS_FRAME_DONE_IRQ_B], 1'b1);
        tb_check32("AR: FRAME_ID == 2", fid, 32'd2);
        tb_check32("AR: DROPPED_FRAMES == 0", drp, 32'd0);
        tb_check1("AR: READ_BANK flipped vs frame A", st[`MOCAP_STATUS_READ_BANK_B], ~st_a[`MOCAP_STATUS_READ_BANK_B]);
        tb_check32("AR: BLOB_COUNT == golden", `MOCAP_STATUS_GET_BLOB_COUNT(st), 32'(gold.blobs.size()));
        tb_check32("AR: publish cycles == FRAME_ID + DROPPED_FRAMES", 32'(publish_cycles), fid + drp);

        // liveness
        e.ack();
        e.src.send(f);
        e.wait_irq(ok);
        tb_check1("AR: liveness: frame C IRQ", ok, 1'b1);
        e.rd(`MOCAP_REG_FRAME_ID, fid);
        e.rd(`MOCAP_REG_DROPPED_FRAMES, drp);
        tb_check32("AR: liveness: FRAME_ID == 3", fid, 32'd3);
        tb_check32("AR: liveness: DROPPED_FRAMES == 0", drp, 32'd0);
        e.ack();
        disable fork;
    endtask
endclass
