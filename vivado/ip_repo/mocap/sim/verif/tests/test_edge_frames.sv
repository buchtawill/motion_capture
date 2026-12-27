// test_edge_frames: all-black, single pixel, nearly-touching and overlapping
// blobs, each vs the Python golden (was Group D, + frame 6). The all-white frame
// (4) is in test_last_row: its last-row run hits the known last-row-drop bug.
class test_edge_frames extends test_base;
    function new(env e); super.new(e); name = "edge_frames"; budget_ns = 70_000_000; endfunction

    task run();
        int ids[4] = '{3, 5, 6, 7};
        foreach (ids[k]) begin
            frame f = e.db.get_frame(ids[k]);
            bit   ok;
            e.hw_reset();
            frame_irq(f, ok);
            e.check_golden($sformatf("D: frame %0d", f.id), f.id);
            e.ack();
        end
    endtask
endclass
