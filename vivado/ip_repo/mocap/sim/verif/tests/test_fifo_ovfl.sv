// test_fifo_ovfl: sustained blob snoop-FIFO overflow (8 saturated checkerboard
// frames, zero gap) must not wedge the pipeline, and it must resync to a correct
// result on a sparse scene afterwards (was Group G).
//
// The burst is deliberately faster than MIPI cadence: it is the overload stimulus
// that drives BLOB_FIFO_OVFL, not a datapath-correctness check.
class test_fifo_ovfl extends test_base;
    localparam int N_OVERFLOW = 8;
    localparam int N_RECOVERY = 8;

    function new(env e); super.new(e); name = "fifo_ovfl"; budget_ns = 90_000_000; endfunction

    task run();
        frame        sat    = frame::pattern(640, 400, 32'hFF00FF00, 32'h00FF00FF);
        frame        sparse = e.db.get_frame(5);
        expect_t     gold   = e.db.get_expect(5);
        logic [31:0] st, fid0, fid1;
        int          resync_at = -1;
        bit          ok;

        e.arm_frame(sat);
        @(posedge e.p.clk);
        wait (e.p.fc_state == e.p.FC_WAIT_SOF);
        e.rd(`MOCAP_REG_FRAME_ID, fid0);

        e.src.burst(sat, N_OVERFLOW);

        e.rd(`MOCAP_REG_FRAME_ID, fid1);
        e.read_status(st);
        info($sformatf("burst: FRAME_ID %0d -> %0d over %0d frames, BLOB_FIFO_OVFL=%0b",
                       fid0, fid1, N_OVERFLOW, st[7]));
        tb_check1("G: STATUS.BLOB_FIFO_OVFL set during sustained overload", st[7], 1'b1);
        tb_check(int'(fid1) > int'(fid0), "G: pipeline wedged under sustained overload (FRAME_ID did not advance)");

        e.wait_irq(ok, 2000, 0);
        if (ok) e.ack();

        // Resync: the sparse frame's single blob must come back exactly as the golden.
        for (int k = 0; k < N_RECOVERY && resync_at < 0; k++) begin
            int    n;
            blob_t b[$];
            e.src.send(sparse, 0);
            e.wait_irq(ok, 500_000, 0);
            if (!ok) begin info($sformatf("resync frame %0d: no IRQ", k)); continue; end
            e.blob_count(n);
            if (n == gold.blobs.size()) begin
                e.read_blobs(n, b);
                if (n == 1 && blob_eq(b[0], gold.blobs[0])) resync_at = k;
                else if (n == 1) info($sformatf("resync frame %0d: rtl %s / golden %s", k,
                                                blob_str(b[0]), blob_str(gold.blobs[0])));
            end
            info($sformatf("resync frame %0d: %0d blobs%s", k, n, (resync_at == k) ? " (correct)" : ""));
            e.ack();
        end
        tb_check(resync_at >= 0, $sformatf("G: no correct result within %0d frames after overload", N_RECOVERY));
    endtask
endclass
