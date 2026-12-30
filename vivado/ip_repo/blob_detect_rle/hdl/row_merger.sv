`timescale 1ns / 1ps

module row_merger #(
    parameter int MAX_BLOBS        = 128,
    parameter int MAX_RUNS_PER_ROW = 640
)(
    input  logic        clk,
    input  logic        rst_n,

    input  logic        enable,
    input  logic        clear,

    // Run input from run_extractor
    input  logic [15:0] in_xs,
    input  logic [15:0] in_xe,
    input  logic [15:0] in_row,
    input  logic        in_last_in_row,
    input  logic        in_valid,
    output logic        in_ready,

    // Labeled run output to blob_table
    output logic [15:0] out_xs,
    output logic [15:0] out_xe,
    output logic [15:0] out_row,
    output logic [6:0]  out_blob_id,
    output logic        out_is_new,
    output logic        out_valid,
    input  logic        out_ready,

    // Merge events to blob_table
    output logic        merge_valid,
    output logic [6:0]  merge_a,
    output logic [6:0]  merge_b,
    input  logic        merge_ready,

    output logic        overflow,

    // No run in flight: waiting for input (or disabled) with nothing pending.
    // The parent must not flatten blob_table until this is high and the run
    // source is drained, or the frame's last runs are lost.
    output logic        idle
);

    localparam int BLOB_W = $clog2(MAX_BLOBS);
    localparam int RUN_W  = $clog2(MAX_RUNS_PER_ROW);

    // =========================================================================
    // Previous-row / current-row run buffers: ONE memory, two banks.
    // prev row = bank bank_sel, current row = bank ~bank_sel; RM_ROW_SWAP just
    // flips bank_sel. (The old separate prev_*/curr_* arrays were copied whole
    // in one cycle at every row swap, which forced them into flip-flops.)
    // One write (RM_EMIT, current bank) + one async read (RM_SCAN_RD, previous
    // bank, registered into ps_*_q as before) -> distributed RAM.
    // =========================================================================
    typedef struct packed {
        logic [15:0] xs;
        logic [15:0] xe;
        logic [6:0]  bid;
    } run_ent_t;

    (* ram_style = "distributed" *) run_ent_t run_mem [0:2*(2**RUN_W)-1];
    logic             bank_sel;
    logic [RUN_W-1:0] prev_count;
    logic [RUN_W-1:0] curr_count;
    logic             run_we;

    // =========================================================================
    // FSM
    // =========================================================================
    // RM_MERGE is entered FROM THE SCAN: every additional differently-labelled
    // overlap is sent to blob_table as soon as it is found (scan pauses until
    // merge_ready), so a run bridging N labels issues all N-1 merges. The old
    // single pending-merge register lost all but the last one.
    typedef enum logic [2:0] {
        RM_IDLE     = 3'd0,
        RM_ACCEPT   = 3'd1,
        RM_SCAN_RD  = 3'd2,
        RM_SCAN_CMP = 3'd3,
        RM_ALLOC    = 3'd4,
        RM_EMIT     = 3'd5,
        RM_MERGE    = 3'd6,
        RM_ROW_SWAP = 3'd7
    } rm_state_t;

    rm_state_t state, state_next;

    // =========================================================================
    // Working registers
    // =========================================================================
    logic [15:0] cur_xs, cur_xe, cur_row;
    logic        cur_last;
    logic [6:0]  cur_blob_id;
    logic        cur_is_new;
    logic        cur_has_match;

    logic [RUN_W-1:0] scan_ptr;
    logic [RUN_W-1:0] scan_start;

    // Timing pipeline registers (RM_SCAN_RD -> RM_SCAN_CMP): the old single-cycle
    // RM_SCAN state chained a MAX_RUNS_PER_ROW:1 array read straight into the
    // compare/merge logic and back into scan_ptr, forming the critical self-loop
    // at 200 MHz. Splitting the read (RM_SCAN_RD) from the compare (RM_SCAN_CMP)
    // registers the wide mux output so no state's combinational cone contains
    // both the array index and the comparator. Bit-exact: same prev[] entries
    // visited in the same order, just two clock cycles per entry instead of one.
    logic [15:0]       ps_xs_q, ps_xe_q;
    logic [6:0]        ps_bid_q;
    logic [RUN_W-1:0]  ps_ptr_q;
    logic              ps_valid_q;

    logic [6:0]  merge_queue_a, merge_queue_b;
    logic        merge_pending;

    logic [7:0]  next_blob_id;

    logic [15:0] last_seen_row;

    // Row boundary detection: swap needed when a run arrives from a new row
    // and the current row buffer has data to promote.
    logic need_swap;
    assign need_swap = in_valid && (in_row != last_seen_row) && (curr_count != '0);

    // RM_SCAN_CMP sees a second (or later) differently-labelled overlap
    wire scan_hit   = ps_valid_q && !(ps_xs_q > cur_xe + 16'd1) &&
                      (ps_xe_q + 16'd1 >= cur_xs) && (ps_xs_q <= cur_xe + 16'd1);
    wire scan_merge = scan_hit && cur_has_match && (ps_bid_q != cur_blob_id);

    // RM_ALLOC with no match and no free blob ID: drop the run (not emitted,
    // not kept for the next row) -- matches the golden model. Emitting it with
    // the stale cur_blob_id corrupted whichever blob that was.
    wire alloc_drop = !cur_has_match && (next_blob_id >= 8'(MAX_BLOBS));

    assign idle = ((state == RM_ACCEPT) && !in_valid) || (state == RM_IDLE);

    // current-row store (same condition as before: out handshake, buffer not full)
    assign run_we = !clear && (state == RM_EMIT) && out_valid && out_ready &&
                    (curr_count < RUN_W'(MAX_RUNS_PER_ROW - 1));

    always_ff @(posedge clk) begin
        if (run_we) run_mem[{~bank_sel, curr_count}] <= '{xs: cur_xs, xe: cur_xe, bid: cur_blob_id};
    end

    run_ent_t prev_rd;
    assign prev_rd = run_mem[{bank_sel, scan_ptr}];

    // =========================================================================
    // Next-state logic
    // =========================================================================
    always_comb begin
        state_next = state;

        // clear returns to IDLE from ANY state, so a run caught mid-flight at
        // the end of a frame can't leak into the next one
        if (clear) state_next = RM_IDLE;
        else case (state)
            RM_IDLE: begin
                if (enable && !clear)
                    state_next = RM_ACCEPT;
            end

            RM_ACCEPT: begin
                if (clear)
                    state_next = RM_IDLE;
                else if (need_swap)
                    state_next = RM_ROW_SWAP;
                else if (in_valid)
                    state_next = (prev_count == '0) ? RM_ALLOC : RM_SCAN_RD;
            end

            // Present scan_ptr as the prev[] read address; the array read is
            // registered into ps_*_q on the clock edge (mux -> FF only, no
            // comparator in this cone). Always falls through to the compare state.
            RM_SCAN_RD: begin
                state_next = RM_SCAN_CMP;
            end

            // Operate only on the registered ps_*_q -- no array indexing here, so
            // this cone is just comparator -> next-state / next scan_ptr.
            RM_SCAN_CMP: begin
                if (!ps_valid_q)
                    state_next = RM_ALLOC;
                else if (ps_xs_q > cur_xe + 16'd1)
                    state_next = RM_ALLOC;
                else if (scan_merge)
                    state_next = RM_MERGE;      // send it, then resume the scan
                else
                    state_next = RM_SCAN_RD;
            end

            RM_ALLOC: begin
                state_next = alloc_drop ? RM_ACCEPT : RM_EMIT;
            end

            RM_EMIT: begin
                if (out_valid && out_ready)
                    state_next = RM_ACCEPT;
            end

            RM_MERGE: begin
                if (merge_valid && merge_ready)
                    state_next = RM_SCAN_RD;    // scan_ptr already advanced
            end

            RM_ROW_SWAP: begin
                state_next = RM_ACCEPT;
            end

            default: state_next = RM_IDLE;
        endcase
    end

    // =========================================================================
    // Output assignments
    // =========================================================================
    always_comb begin
        in_ready = (state == RM_ACCEPT) && enable && !clear && !need_swap;

        out_valid   = (state == RM_EMIT);
        out_xs      = cur_xs;
        out_xe      = cur_xe;
        out_row     = cur_row;
        out_blob_id = cur_blob_id;
        out_is_new  = cur_is_new;

        merge_valid = (state == RM_MERGE) && merge_pending;
        merge_a     = merge_queue_a;
        merge_b     = merge_queue_b;
    end

    // =========================================================================
    // Sequential logic
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= RM_IDLE;
            prev_count    <= '0;
            curr_count    <= '0;
            bank_sel      <= 1'b0;
            scan_ptr      <= '0;
            scan_start    <= '0;
            next_blob_id  <= '0;
            overflow      <= 1'b0;
            cur_xs        <= '0;
            cur_xe        <= '0;
            cur_row       <= '0;
            cur_last      <= 1'b0;
            cur_blob_id   <= '0;
            cur_is_new    <= 1'b0;
            cur_has_match <= 1'b0;
            merge_pending <= 1'b0;
            merge_queue_a <= '0;
            merge_queue_b <= '0;
            last_seen_row <= 16'hFFFF;
            ps_xs_q       <= '0;
            ps_xe_q       <= '0;
            ps_bid_q      <= '0;
            ps_ptr_q      <= '0;
            ps_valid_q    <= 1'b0;
        end else begin
            state <= state_next;

            if (clear) begin
                prev_count    <= '0;
                curr_count    <= '0;
                scan_ptr      <= '0;
                scan_start    <= '0;
                next_blob_id  <= '0;
                overflow      <= 1'b0;
                merge_pending <= 1'b0;
                last_seen_row <= 16'hFFFF;
            end else begin
                case (state)
                    RM_ACCEPT: begin
                        if (in_valid && !need_swap) begin
                            cur_xs        <= in_xs;
                            cur_xe        <= in_xe;
                            cur_row       <= in_row;
                            cur_last      <= in_last_in_row;
                            cur_has_match <= 1'b0;
                            cur_is_new    <= 1'b0;
                            merge_pending <= 1'b0;
                            scan_ptr      <= scan_start;
                            last_seen_row <= in_row;
                        end
                    end

                    // Register the wide prev[] read; scan_ptr is the address this
                    // cycle, ps_ptr_q/ps_valid_q remember it for RM_SCAN_CMP.
                    RM_SCAN_RD: begin
                        ps_xs_q    <= prev_rd.xs;
                        ps_xe_q    <= prev_rd.xe;
                        ps_bid_q   <= prev_rd.bid;
                        ps_ptr_q   <= scan_ptr;
                        ps_valid_q <= (scan_ptr < prev_count);
                    end

                    // Same semantics as the old RM_SCAN body, but reading the
                    // registered ps_*_q instead of indexing prev_xs/prev_xe/prev_bid.
                    RM_SCAN_CMP: begin
                        if (ps_valid_q && !(ps_xs_q > cur_xe + 16'd1)) begin
                            // Check 8-connected overlap
                            if (scan_hit && !cur_has_match) begin
                                cur_blob_id   <= ps_bid_q;
                                cur_has_match <= 1'b1;
                                cur_is_new    <= 1'b0;
                            end else if (scan_merge) begin
                                merge_queue_a <= cur_blob_id;
                                merge_queue_b <= ps_bid_q;
                                merge_pending <= 1'b1;   // RM_MERGE sends it now
                            end

                            if (ps_xe_q + 16'd1 < cur_xs) begin
                                scan_start <= ps_ptr_q + 1'b1;
                            end

                            scan_ptr <= ps_ptr_q + 1'b1;
                        end
                    end

                    RM_ALLOC: begin
                        if (!cur_has_match) begin
                            if (next_blob_id < 8'(MAX_BLOBS)) begin
                                cur_blob_id  <= next_blob_id[6:0];
                                cur_is_new   <= 1'b1;
                                next_blob_id <= next_blob_id + 8'd1;
                            end else begin
                                overflow <= 1'b1;
                            end
                        end
                    end

                    RM_EMIT: begin
                        // (a dropped run, alloc_drop, never reaches EMIT, so it is
                        // neither emitted nor stored for the next row)
                        if (run_we) curr_count <= curr_count + 1'b1;   // (run_mem write above)
                    end

                    RM_MERGE: begin
                        if (merge_valid && merge_ready) begin
                            merge_pending <= 1'b0;
                        end
                    end

                    RM_ROW_SWAP: begin
                        // current bank becomes the previous row (if adjacent;
                        // otherwise prev_count = 0 makes its contents irrelevant)
                        bank_sel <= ~bank_sel;
                        if (in_row == last_seen_row + 16'd1)
                            prev_count <= curr_count;
                        else
                            prev_count <= '0;
                        curr_count    <= '0;
                        scan_start    <= '0;
                        scan_ptr      <= '0;
                        last_seen_row <= in_row;
                    end

                    default: ;
                endcase
            end
        end
    end

endmodule
