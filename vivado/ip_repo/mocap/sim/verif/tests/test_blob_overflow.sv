// test_blob_overflow: 70 isolated dots > MAX_BLOBS. Golden keeps the first
// MAX_BLOBS blobs and drops the rest; STATUS.BLOB_OVERFLOW must be set. The RTL
// emits overflowing runs with a stale ID (known bug, scripts/xfail.txt).
class test_blob_overflow extends test_base;
    function new(env e); super.new(e); name = "blob_overflow"; budget_ns = 6_000_000; endfunction
    task run();
        logic [31:0] st;
        golden_frame(24, $sformatf("70 dots (MAX_BLOBS=%0d)", e.max_blobs));
        e.read_status(st);
        tb_check1("blob_overflow: STATUS.BLOB_OVERFLOW set", st[`MOCAP_STATUS_BLOB_OVERFLOW_B], 1'b1);
    endtask
endclass
