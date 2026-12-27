// test_pingpong: A->IRQ->read->ACK->B ping-pong (READ_BANK alternates), then
// K=4 frames back-to-back with prompt ACKs, each vs golden (was Groups C1 + C4).
class test_pingpong extends test_base;
    function new(env e); super.new(e); name = "pingpong"; budget_ns = 40_000_000; endfunction

    task run();
        frame        fa = e.db.get_frame(10), fb = e.db.get_frame(11);
        logic [31:0] st, fid;
        logic        bank_a;
        bit          ok;

        // ---- C1: ping-pong ----
        frame_irq(fa, ok);
        e.read_status(st);
        bank_a = st[`MOCAP_STATUS_READ_BANK_B];
        e.rd(`MOCAP_REG_FRAME_ID, fid);
        tb_check32("C1: frame A FRAME_ID == 1", fid, 32'd1);
        e.check_golden("C1: frame A", fa.id);
        e.ack();

        frame_irq(fb, ok, 0);
        e.read_status(st);
        e.rd(`MOCAP_REG_FRAME_ID, fid);
        tb_check32("C1: frame B FRAME_ID == 2", fid, 32'd2);
        tb_check1("C1: READ_BANK alternates A->B", st[`MOCAP_STATUS_READ_BANK_B], ~bank_a);
        e.check_golden("C1: frame B", fb.id);
        e.ack();

        // ---- C4: continuous, no re-prime ----
        begin
            int ids[4] = '{10, 11, 12, 10};
            e.hw_reset();
            e.arm_frame(fa);
            foreach (ids[k]) begin
                frame f = e.db.get_frame(ids[k]);
                e.src.send(f);
                e.wait_irq(ok);
                if (!ok) continue;
                e.check_golden($sformatf("C4: frame %0d (id %0d)", k, f.id), f.id);
                e.rd(`MOCAP_REG_FRAME_ID, fid);
                tb_check32($sformatf("C4: frame %0d FRAME_ID", k), fid, 32'(k + 1));
                e.ack();
            end
            e.rd(`MOCAP_REG_DROPPED_FRAMES, fid);
            tb_check32("C4: DROPPED_FRAMES == 0 (prompt ACK)", fid, 32'h0);
        end
    endtask
endclass
