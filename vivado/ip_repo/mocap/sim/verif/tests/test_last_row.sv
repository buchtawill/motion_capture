// test_last_row: runs on the last row must be counted -- a short run plus a
// bottom-right block (frame 21) and the all-white frame (4, whose last row is one
// full-width run). frame_done can fire while the last run is still in row_merger
// (known bug, scripts/xfail.txt); a phantom may then leak into the next frame, so
// a clean frame follows and must also match.
class test_last_row extends test_base;
    function new(env e); super.new(e); name = "last_row"; budget_ns = 20_000_000; endfunction
    task run();
        golden_frame(21, "last-row / corner runs");
        begin
            frame f = e.db.get_frame(10);
            bit   ok;
            e.src.send(f);
            e.wait_irq(ok);
            if (ok) e.check_golden("next frame after corner runs (no phantom)", 10);
            e.ack();
        end
        e.hw_reset();
        golden_frame(4, "all-white 1280x800 (full-width last row)");
    endtask
endclass
