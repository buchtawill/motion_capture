// test_datapath: one 640x400 frame end to end vs the Python golden, with random
// m_axis backpressure; passthrough data + framing verbatim (was Group A).
class test_datapath extends test_base;
    function new(env e); super.new(e); name = "datapath"; budget_ns = 8_000_000; endfunction

    task run();
        frame f = e.db.get_frame(2);
        bit   ok;
        e.sink.start_capture();
        e.sink.backpressure = 1;
        frame_irq(f, ok);
        tb_check1("A: frame_done_irq after frame 2", e.p.irq, 1'b1);
        tb_check1("A: no hist FIFO overflow (STATUS.HIST_FIFO_ERR clear)", e.p.hist_fifo_err, 1'b0);
        e.check_golden("A", f.id);
        e.check_passthrough("A", f);
        e.sink.backpressure = 0;
        e.ack();
    endtask
endclass
