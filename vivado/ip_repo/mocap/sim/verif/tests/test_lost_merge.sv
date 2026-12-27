// test_lost_merge: one run bridging 3 and 5 differently-labelled teeth must merge
// them all into one blob each. row_merger holds a single pending merge, so the
// RTL is expected to split these (known bug, scripts/xfail.txt).
class test_lost_merge extends test_base;
    function new(env e); super.new(e); name = "lost_merge"; budget_ns = 6_000_000; endfunction
    task run(); golden_frame(20, "comb (3 and 5 teeth)"); endtask
endclass
