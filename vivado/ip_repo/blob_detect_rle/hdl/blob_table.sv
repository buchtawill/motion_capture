`timescale 1ns / 1ps

module blob_table #(
    parameter int MAX_BLOBS = 128
)(
    input  logic        clk,
    input  logic        rst_n,

    input  logic        clear,
    input  logic        flatten_start,

    // Labeled run input from row_merger
    input  logic [15:0] in_xs,
    input  logic [15:0] in_xe,
    input  logic [15:0] in_row,
    input  logic [6:0]  in_blob_id,
    input  logic        in_is_new,
    input  logic        in_valid,
    output logic        in_ready,

    // Merge input from row_merger
    input  logic        merge_valid,
    input  logic [6:0]  merge_a,
    input  logic [6:0]  merge_b,
    output logic        merge_ready,

    // Status
    output logic        flatten_done,
    output logic        busy,
    output logic [6:0]  blob_count,

    // Result BRAM read port
    input  logic [6:0]  result_rd_addr,
    output logic [159:0] result_rd_data
);

    localparam int BLOB_W = $clog2(MAX_BLOBS);

    // =========================================================================
    // Storage: every array is a RAM with ONE write port, written in its own
    // non-reset process, so Vivado infers distributed RAM instead of dissolving
    // it into flip-flops + wide read muxes (which was ~85% of mocap_wrapper).
    //
    //   desc_mem   one 160-bit descriptor word per blob ID. 1 write, 2 async
    //              reads (port A: find_root / root_a / flat_idx, port B: root_b).
    //   parent     union-find parent. 1 write, async reads (find walk, flatten).
    //   rank       union-by-rank. 1 write, 2 async reads (merge).
    //   result_ram flattened output, 1 write, 1 sync read.
    //
    // Only one of CLEAR / ACCUM / MERGE_UF / FLAT_EMIT is active in any cycle,
    // so one write port per array is enough and the FSM timing is unchanged.
    // Every descriptor read is consumed through the existing *_RD pipeline
    // registers, exactly as before.
    // =========================================================================
    typedef struct packed {
        logic [31:0] count;
        logic [31:0] sum_x;
        logic [31:0] sum_y;
        logic [15:0] xmin;
        logic [15:0] xmax;
        logic [15:0] ymin;
        logic [15:0] ymax;
    } desc_t;

    localparam desc_t DESC_INIT = '{count: '0, sum_x: '0, sum_y: '0,
                                    xmin: 16'hFFFF, xmax: '0, ymin: 16'hFFFF, ymax: '0};

    (* ram_style = "distributed" *) desc_t      desc_mem   [0:MAX_BLOBS-1];
    (* ram_style = "distributed" *) logic [6:0] parent     [0:MAX_BLOBS-1];
    (* ram_style = "distributed" *) logic [3:0] rank       [0:MAX_BLOBS-1];
    logic [159:0]                               result_ram [0:MAX_BLOBS-1];

    // write ports (driven combinationally from the FSM, below)
    logic        d_we;   logic [6:0] d_waddr;  desc_t      d_wdata;
    logic        p_we;   logic [6:0] p_waddr;  logic [6:0] p_wdata;
    logic        k_we;   logic [6:0] k_waddr;  logic [3:0] k_wdata;
    logic        r_we;   logic [6:0] r_waddr;  logic [159:0] r_wdata;
    // read addresses
    logic [6:0]  d_raddr_a;
    desc_t       d_rd_a, d_rd_b;

    always_ff @(posedge clk) begin
        if (d_we) desc_mem[d_waddr]   <= d_wdata;
        if (p_we) parent[p_waddr]     <= p_wdata;
        if (k_we) rank[k_waddr]       <= k_wdata;
        if (r_we) result_ram[r_waddr] <= r_wdata;
        result_rd_data <= result_ram[result_rd_addr];
    end

    // =========================================================================
    // FSM
    // =========================================================================
    typedef enum logic [3:0] {
        BT_IDLE      = 4'd0,
        BT_CLEAR     = 4'd1,
        BT_READY     = 4'd2,
        BT_ACCEPT    = 4'd3,
        BT_FIND      = 4'd4,
        BT_ACCUM     = 4'd5,
        BT_DO_MERGE  = 4'd6,
        BT_FIND_MA   = 4'd7,
        BT_FIND_MB   = 4'd8,
        BT_MERGE_UF  = 4'd9,
        BT_FLATTEN   = 4'd10,
        BT_FLAT_EMIT = 4'd11,
        BT_DONE      = 4'd12,
        BT_ACCUM_RD  = 4'd13,   // pipeline: latch blob_*[find_root] before RMW
        BT_MERGE_RD  = 4'd14    // pipeline: latch both roots' descriptors before merge
    } bt_state_t;

    bt_state_t state, state_next;

    // =========================================================================
    // Working registers
    // =========================================================================
    logic [7:0]  clr_idx;
    logic [15:0] w_xs, w_xe, w_row;
    logic [6:0]  w_blob_id;
    logic        w_is_new;

    // Find operation
    logic [6:0]  find_x;
    logic [6:0]  find_root;
    logic [3:0]  find_iter;

    // Merge operation
    logic [6:0]  mrg_a, mrg_b;
    logic [6:0]  root_a, root_b;

    // Flatten
    logic [7:0]  flat_idx;
    logic [6:0]  flat_out_id;

    // Run accumulation intermediates
    logic [15:0] run_len;
    logic [31:0] sum_x_add;

    // =========================================================================
    // Pipeline registers: isolate the 64:1 descriptor read-mux from the
    // arithmetic + write-back so neither the read fan-in nor the RMW forms one
    // long combinational path (closes 200 MHz timing). The FSM processes exactly
    // one run/merge at a time and returns to BT_READY between ops, so a latched
    // read is always consumed by the immediately following write with no RAW
    // hazard -- no forwarding needed.
    //   _a set: the single operand for BT_ACCUM (at find_root), and root_a's
    //           descriptor for a merge.
    //   _b set: root_b's descriptor for a merge.
    // =========================================================================
    logic [31:0] p_count_a, p_sum_x_a, p_sum_y_a;
    logic [15:0] p_xmin_a,  p_xmax_a,  p_ymin_a, p_ymax_a;
    logic [31:0] p_count_b, p_sum_x_b, p_sum_y_b;
    logic [15:0] p_xmin_b,  p_xmax_b,  p_ymin_b, p_ymax_b;
    logic [3:0]  p_rank_a,  p_rank_b;
    // Registered run products, computed in BT_ACCUM_RD so the DSP multiply
    // (sum_x_add / w_row*run_len) is NOT in series with the accumulate adder +
    // write-back in BT_ACCUM (that combined DSP+CARRY8 chain was the last path
    // over 5 ns). BT_ACCUM then does a clean 32-bit add of two registered values.
    logic [31:0] p_sum_x_add, p_sum_y_add, p_run_len;

    // Flatten pipeline: descriptor latched in BT_FLATTEN, emitted in BT_FLAT_EMIT
    logic        p_flat_emit;
    logic [31:0] p_flat_count, p_flat_sum_x, p_flat_sum_y;
    logic [15:0] p_flat_xmin,  p_flat_xmax,  p_flat_ymin, p_flat_ymax;

    always_comb begin
        run_len   = w_xe - w_xs + 16'd1;
        // (xs + xe) * run_len is always even, so >>1 is exact
        sum_x_add = (({16'h0, w_xs} + {16'h0, w_xe}) * {16'h0, run_len}) >> 1;
    end

    // =========================================================================
    // RAM port control (one writer per state)
    // =========================================================================
    // Merge: the lower-rank root is re-parented under the other (ties: b under a).
    assign d_rd_a = desc_mem[d_raddr_a];
    assign d_rd_b = desc_mem[root_b];

    wire       merge_into_b = (p_rank_a < p_rank_b);
    wire [6:0] mrg_keep     = merge_into_b ? root_b : root_a;
    wire [6:0] mrg_lose     = merge_into_b ? root_a : root_b;

    always_comb begin
        d_raddr_a = (state == BT_MERGE_RD) ? root_a :
                    (state == BT_FLATTEN)  ? flat_idx[6:0] : find_root;

        d_we = 1'b0; d_waddr = find_root; d_wdata = DESC_INIT;
        p_we = 1'b0; p_waddr = clr_idx[6:0]; p_wdata = clr_idx[6:0];
        k_we = 1'b0; k_waddr = clr_idx[6:0]; k_wdata = '0;
        r_we = 1'b0; r_waddr = flat_out_id;
        r_wdata = {p_flat_count, p_flat_sum_x, p_flat_sum_y,
                   p_flat_xmin,  p_flat_xmax,  p_flat_ymin, p_flat_ymax};

        case (state)
            BT_CLEAR: begin
                d_we = 1'b1; d_waddr = clr_idx[6:0]; d_wdata = DESC_INIT;
                p_we = 1'b1;   // parent[i] = i
                k_we = 1'b1;   // rank[i]   = 0
                // (result_ram isn't cleared: blob_count bounds the valid entries)
            end

            BT_ACCUM: begin
                d_we = 1'b1; d_waddr = find_root;
                d_wdata.count = p_count_a + p_run_len;
                d_wdata.sum_x = p_sum_x_a + p_sum_x_add;
                d_wdata.sum_y = p_sum_y_a + p_sum_y_add;
                d_wdata.xmin  = (w_xs  < p_xmin_a) ? w_xs  : p_xmin_a;
                d_wdata.xmax  = (w_xe  > p_xmax_a) ? w_xe  : p_xmax_a;
                d_wdata.ymin  = (w_row < p_ymin_a) ? w_row : p_ymin_a;
                d_wdata.ymax  = (w_row > p_ymax_a) ? w_row : p_ymax_a;
            end

            // The merged-away root is NOT zeroed: flatten only emits entries
            // with parent == self, so its stale descriptor is never read.
            BT_MERGE_UF: if (root_a != root_b) begin
                d_we = 1'b1; d_waddr = mrg_keep;
                d_wdata.count = p_count_a + p_count_b;
                d_wdata.sum_x = p_sum_x_a + p_sum_x_b;
                d_wdata.sum_y = p_sum_y_a + p_sum_y_b;
                d_wdata.xmin  = (p_xmin_a < p_xmin_b) ? p_xmin_a : p_xmin_b;
                d_wdata.xmax  = (p_xmax_a > p_xmax_b) ? p_xmax_a : p_xmax_b;
                d_wdata.ymin  = (p_ymin_a < p_ymin_b) ? p_ymin_a : p_ymin_b;
                d_wdata.ymax  = (p_ymax_a > p_ymax_b) ? p_ymax_a : p_ymax_b;
                p_we = 1'b1; p_waddr = mrg_lose; p_wdata = mrg_keep;
                if (!merge_into_b && p_rank_a == p_rank_b) begin
                    k_we = 1'b1; k_waddr = root_a; k_wdata = p_rank_a + 4'd1;
                end
            end

            BT_FLAT_EMIT: r_we = p_flat_emit;

            default: ;
        endcase
    end

    // =========================================================================
    // Next-state logic
    // =========================================================================
    always_comb begin
        state_next = state;
        case (state)
            BT_IDLE: begin
                if (clear)
                    state_next = BT_CLEAR;
            end
            BT_CLEAR: begin
                if (clr_idx == 8'(MAX_BLOBS - 1))
                    state_next = BT_READY;
            end
            BT_READY: begin
                if (in_valid)
                    state_next = BT_ACCEPT;
                else if (merge_valid)
                    state_next = BT_DO_MERGE;
                else if (flatten_start)
                    state_next = BT_FLATTEN;
            end
            BT_ACCEPT: begin
                state_next = BT_FIND;
            end
            BT_FIND: begin
                if (parent[find_x] == find_x || find_iter >= 4'd8)
                    state_next = BT_ACCUM_RD;
            end
            BT_ACCUM_RD: begin
                state_next = BT_ACCUM;
            end
            BT_ACCUM: begin
                state_next = BT_READY;
            end
            BT_DO_MERGE: begin
                state_next = BT_FIND_MA;
            end
            BT_FIND_MA: begin
                if (parent[find_x] == find_x || find_iter >= 4'd8)
                    state_next = BT_FIND_MB;
            end
            BT_FIND_MB: begin
                if (parent[find_x] == find_x || find_iter >= 4'd8)
                    state_next = BT_MERGE_RD;
            end
            BT_MERGE_RD: begin
                state_next = BT_MERGE_UF;
            end
            BT_MERGE_UF: begin
                state_next = BT_READY;
            end
            BT_FLATTEN: begin
                if (flat_idx >= 8'(MAX_BLOBS))
                    state_next = BT_DONE;
                else
                    state_next = BT_FLAT_EMIT;
            end
            BT_FLAT_EMIT: begin
                state_next = BT_FLATTEN;
            end
            BT_DONE: begin
                state_next = BT_IDLE;
            end
            default: state_next = BT_IDLE;
        endcase
    end

    // =========================================================================
    // Output assignments
    // =========================================================================
    always_comb begin
        in_ready     = (state == BT_READY) && !merge_valid;
        merge_ready  = (state == BT_READY);
        flatten_done = (state == BT_DONE);
        busy         = (state == BT_CLEAR);
    end

    // =========================================================================
    // Sequential logic
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= BT_IDLE;
            clr_idx     <= '0;
            blob_count  <= '0;
            flat_idx    <= '0;
            flat_out_id <= '0;
            find_x      <= '0;
            find_root   <= '0;
            find_iter   <= '0;
            w_xs        <= '0;
            w_xe        <= '0;
            w_row       <= '0;
            w_blob_id   <= '0;
            w_is_new    <= 1'b0;
            mrg_a       <= '0;
            mrg_b       <= '0;
            root_a      <= '0;
            root_b      <= '0;
        end else begin
            state <= state_next;

            case (state)
                BT_IDLE: begin
                    if (clear) begin
                        clr_idx <= '0;
                    end
                end

                BT_CLEAR: begin
                    // (RAM init writes come from the port-control block above)
                    clr_idx <= clr_idx + 8'd1;
                end

                BT_READY: begin
                    if (in_valid && !merge_valid) begin
                        w_xs      <= in_xs;
                        w_xe      <= in_xe;
                        w_row     <= in_row;
                        w_blob_id <= in_blob_id;
                        w_is_new  <= in_is_new;
                    end else if (merge_valid) begin
                        mrg_a <= merge_a;
                        mrg_b <= merge_b;
                    end
                end

                BT_ACCEPT: begin
                    find_x    <= w_blob_id;
                    find_iter <= '0;
                end

                BT_FIND: begin
                    if (parent[find_x] == find_x || find_iter >= 4'd8) begin
                        find_root <= find_x;
                    end else begin
                        // Single-step walk. Grandparent path-halving (parent[find_x]
                        // <= parent[parent[find_x]]) was removed: it needs a chained
                        // double 64:1 mux that sat on the critical path. Union-by-rank
                        // bounds tree height to <= log2(MAX_BLOBS) < 8, so finds still
                        // resolve within the find_iter cap.
                        find_x    <= parent[find_x];
                        find_iter <= find_iter + 4'd1;
                    end
                end

                // Pipeline stage 1: latch the descriptor at find_root (isolates the
                // 64:1 read-mux from the accumulate + write-back).
                BT_ACCUM_RD: begin
                    p_count_a   <= d_rd_a.count;    // d_raddr_a == find_root
                    p_sum_x_a   <= d_rd_a.sum_x;
                    p_sum_y_a   <= d_rd_a.sum_y;
                    p_xmin_a    <= d_rd_a.xmin;
                    p_xmax_a    <= d_rd_a.xmax;
                    p_ymin_a    <= d_rd_a.ymin;
                    p_ymax_a    <= d_rd_a.ymax;
                    // Register the DSP products here (own cycle), off critical path.
                    p_sum_x_add <= sum_x_add;
                    p_sum_y_add <= {16'h0, w_row} * {16'h0, run_len};
                    p_run_len   <= {16'h0, run_len};
                end

                // Pipeline stage 2 (BT_ACCUM): accumulate onto the latched values
                // and write back -- all in the port-control block (desc_mem write).

                BT_DO_MERGE: begin
                    find_x    <= mrg_a;
                    find_iter <= '0;
                end

                BT_FIND_MA: begin
                    if (parent[find_x] == find_x || find_iter >= 4'd8) begin
                        root_a    <= find_x;
                        find_x    <= mrg_b;
                        find_iter <= '0;
                    end else begin
                        // Single-step walk (see BT_FIND note); no double-mux.
                        find_x    <= parent[find_x];
                        find_iter <= find_iter + 4'd1;
                    end
                end

                BT_FIND_MB: begin
                    if (parent[find_x] == find_x || find_iter >= 4'd8) begin
                        root_b <= find_x;
                    end else begin
                        find_x    <= parent[find_x];
                        find_iter <= find_iter + 4'd1;
                    end
                end

                // Pipeline stage 1: latch both roots' descriptors + ranks (two
                // parallel 64:1 read-muxes, isolated from the merge arithmetic).
                BT_MERGE_RD: begin
                    p_count_a <= d_rd_a.count;      // d_raddr_a == root_a
                    p_sum_x_a <= d_rd_a.sum_x;
                    p_sum_y_a <= d_rd_a.sum_y;
                    p_xmin_a  <= d_rd_a.xmin;
                    p_xmax_a  <= d_rd_a.xmax;
                    p_ymin_a  <= d_rd_a.ymin;
                    p_ymax_a  <= d_rd_a.ymax;
                    p_rank_a  <= rank[root_a];
                    p_count_b <= d_rd_b.count;      // port B == root_b
                    p_sum_x_b <= d_rd_b.sum_x;
                    p_sum_y_b <= d_rd_b.sum_y;
                    p_xmin_b  <= d_rd_b.xmin;
                    p_xmax_b  <= d_rd_b.xmax;
                    p_ymin_b  <= d_rd_b.ymin;
                    p_ymax_b  <= d_rd_b.ymax;
                    p_rank_b  <= rank[root_b];
                end

                // Pipeline stage 2 (BT_MERGE_UF): union-by-rank on the latched
                // descriptors -- desc/parent/rank writes in the port-control block.

                // Pipeline stage 1: latch the descriptor at flat_idx and whether
                // it is a root-with-data. No increment here.
                BT_FLATTEN: begin
                    if (flat_idx < 8'(MAX_BLOBS)) begin
                        p_flat_emit  <= (parent[flat_idx[6:0]] == flat_idx[6:0]) &&
                                        (d_rd_a.count != 32'h0);   // d_raddr_a == flat_idx
                        p_flat_count <= d_rd_a.count;
                        p_flat_sum_x <= d_rd_a.sum_x;
                        p_flat_sum_y <= d_rd_a.sum_y;
                        p_flat_xmin  <= d_rd_a.xmin;
                        p_flat_xmax  <= d_rd_a.xmax;
                        p_flat_ymin  <= d_rd_a.ymin;
                        p_flat_ymax  <= d_rd_a.ymax;
                    end
                end

                // Pipeline stage 2: emit the latched root descriptor (result_ram
                // write in the port-control block).
                BT_FLAT_EMIT: begin
                    if (p_flat_emit) flat_out_id <= flat_out_id + 7'd1;
                    flat_idx <= flat_idx + 8'd1;
                end

                BT_DONE: begin
                    blob_count <= flat_out_id;
                    flat_idx    <= '0;
                    flat_out_id <= '0;
                end

                default: ;
            endcase
        end
    end

endmodule
