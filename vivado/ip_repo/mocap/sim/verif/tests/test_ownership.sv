// test_ownership: held buffer stays bit-identical while unacked frames overrun,
// DROPPED_FRAMES / OVERRUN, and post-ACK state with no new frame (was C2 + C3).
//
// Note (unchanged from the old TB): the overrun path never flips the banks, and
// FC_PUBLISH -> FC_SCRUB scrubs write_bank right after an overrun publish, so a
// genuine keep-latest publish of frame C's histogram can't be observed without a
// 4th frame. C3 therefore checks that frame A's bank is still what SW reads.
class test_ownership extends test_base;
    function new(env e); super.new(e); name = "ownership"; budget_ns = 20_000_000; endfunction

    // Stream an unacked frame and wait for DROPPED_FRAMES to increment.
    task overrun(string label, frame f, inout logic [31:0] dropped);
        logic [31:0] now;
        int t = 0;
        e.src.send(f);
        e.rd(`MOCAP_REG_DROPPED_FRAMES, now);
        while (now <= dropped && t <= 500) begin
            e.wait_clk(200);
            e.rd(`MOCAP_REG_DROPPED_FRAMES, now);
            t++;
        end
        tb_check32({label, ": DROPPED_FRAMES incremented"}, now, dropped + 32'h1);
        dropped = now;
    endtask

    task run();
        frame        fa = e.db.get_frame(10);
        env::snap_t  snap_a, after;
        logic [31:0] dropped, st;
        bit          ok;

        frame_irq(fa, ok);
        e.snapshot(snap_a);
        info($sformatf("snapshotted frame A: %0d blobs, frame_id %0d", snap_a.blob_count, snap_a.frame_id));

        e.rd(`MOCAP_REG_DROPPED_FRAMES, dropped);
        overrun("C2 frame B", e.db.get_frame(11), dropped);
        e.check_unchanged("C2 (after B)", snap_a);
        overrun("C2 frame C", e.db.get_frame(12), dropped);
        e.check_unchanged("C2 (after C)", snap_a);

        e.read_status(st);
        tb_check1("C2/C3: STATUS.OVERRUN sticky set", st[`MOCAP_STATUS_OVERRUN_B], 1'b1);

        // ---- C3: ACK with no 4th frame -> SW still reads frame A's bank ----
        e.ack();
        e.wait_clk(500);
        e.read_status(st);
        tb_check32("C3: STATUS.BLOB_COUNT after ACK still frame A's",
                   `MOCAP_STATUS_GET_BLOB_COUNT(st), 32'(snap_a.blob_count));
        e.dump_histogram(after.hist);
        begin
            int hm = 0;
            for (int i = 0; i < 256; i++) if (after.hist[i] !== snap_a.hist[i]) hm++;
            tb_check(hm == 0, $sformatf("C3: post-ACK histogram changed vs frame A (%0d bins)", hm));
        end
    endtask
endclass
