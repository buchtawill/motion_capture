// test_last_beat: the last 4-px beat of a row closes two runs and flushes a third.
// run_extractor's buffer holds two (known bug, scripts/xfail.txt).
class test_last_beat extends test_base;
    function new(env e); super.new(e); name = "last_beat"; budget_ns = 6_000_000; endfunction
    task run(); golden_frame(22, "3 runs in last beat"); endtask
endclass
