`timescale 1ns / 1ps
// img_diff_out_fifo.sv
// 2-entry output FIFO decoupling the img_diff pipeline from m_axis_tready.
// can_push is derived only from registered state (no combinational path from
// the downstream tready into the pipeline).  Sustains 1 beat/clk when
// push and pop happen every cycle.
module img_diff_out_fifo #(
    parameter int W = 35
) (
    input  logic         clk,
    input  logic         rst_n,
    output logic         can_push,   // room for one push this cycle
    input  logic         push,
    input  logic [W-1:0] din,
    output logic         valid,
    output logic [W-1:0] dout,
    input  logic         pop
);
    logic [W-1:0] ent_q [2];
    logic         wp_q, rp_q;
    logic [1:0]   cnt_q, cnt_n;

    assign can_push = (cnt_q != 2'd2);
    assign valid    = (cnt_q != 2'd0);
    assign dout     = ent_q[rp_q];

    always_comb begin
        cnt_n = cnt_q;
        case ({push, pop})
            2'b10:   cnt_n = cnt_q + 2'd1;
            2'b01:   cnt_n = cnt_q - 2'd1;
            default: cnt_n = cnt_q;
        endcase
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wp_q  <= 1'b0;
            rp_q  <= 1'b0;
            cnt_q <= 2'd0;
        end else begin
            cnt_q <= cnt_n;
            if (push) wp_q <= ~wp_q;
            if (pop)  rp_q <= ~rp_q;
        end
    end

    always_ff @(posedge clk) begin
        if (push) ent_q[wp_q] <= din;
    end
endmodule
