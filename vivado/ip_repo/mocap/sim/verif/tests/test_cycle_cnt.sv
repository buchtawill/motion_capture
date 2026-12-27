// test_cycle_cnt: free-running 64-bit cycle counter + CMD.CYCLE_SNAPSHOT (was Group F).
class test_cycle_cnt extends test_base;
    function new(env e); super.new(e); name = "cycle_cnt"; budget_ns = 2_000_000; endfunction

    task snap(output logic [63:0] s);
        logic [31:0] lo, hi;
        e.cmd(`MOCAP_CMD_CYCLE_SNAPSHOT);
        e.rd(`MOCAP_REG_CYCLE_SNAP_LO, lo);
        e.rd(`MOCAP_REG_CYCLE_SNAP_HI, hi);
        s = {hi, lo};
    endtask

    task run();
        logic [63:0] s1, s2;
        logic [31:0] lo, hi;

        // F1: ~1 tick/clk across a 1000-clk gap (+ small AXI overhead)
        snap(s1);
        e.wait_clk(1000);
        snap(s2);
        tb_check((s2 > s1) && (s2 - s1 >= 64'd1000) && (s2 - s1 < 64'd1400),
                 $sformatf("F1: cycle delta out of range: %0d (want ~1000)", s2 - s1));

        // F2: snapshot registers hold between snapshots
        snap(s1);
        e.wait_clk(500);
        e.rd(`MOCAP_REG_CYCLE_SNAP_LO, lo);
        e.rd(`MOCAP_REG_CYCLE_SNAP_HI, hi);
        tb_check32("F2: CYCLE_SNAP_LO stable between snapshots", lo, s1[31:0]);
        tb_check32("F2: CYCLE_SNAP_HI stable between snapshots", hi, s1[63:32]);

        // F3: survives CMD.RESET (counter resets on aresetn only)
        snap(s1);
        e.reset_pulse();
        e.wait_clk(50);
        snap(s2);
        tb_check(s2 > s1, $sformatf("F3: cycle counter cleared by CMD.RESET (%0d -> %0d)", s1, s2));
    endtask
endclass
