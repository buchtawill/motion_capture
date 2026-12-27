// test_dense_row: under a full row, two rows of 40 runs connecting 1:1. Exercises
// the MAX_RUNS_PER_ROW cap: the golden uses the same generic, so at 32/32 the
// second row's runs past the cap become separate blobs, at 64/64 it is one blob.
// No run bridges 3+ labels and blob IDs never overflow, so no known bug applies.
class test_dense_row extends test_base;
    function new(env e); super.new(e); name = "dense_row"; budget_ns = 6_000_000; endfunction
    task run();
        logic [31:0] st;
        golden_frame(23, $sformatf("40-run row (MAX_RUNS_PER_ROW=%0d)", e.max_runs_per_row));
        e.read_status(st);
        tb_check1("dense_row: STATUS.BLOB_FIFO_OVFL clear (stimulus within throughput)", st[7], 1'b0);
    endtask
endclass
