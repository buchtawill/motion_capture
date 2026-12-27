// tb_sva.sv -- protocol / invariant assertions, bound into every mocap_top instance
// (works for TOP=core and TOP=wrapper). Failures count through tb_pkg::tb_fail.

`timescale 1ns / 1ps

module tb_sva (
    input logic        clk,
    input logic        rstn,
    input logic        rst_all,
    input logic [3:0]  fc_state,
    input logic        ack_pulse,
    // m_axis passthrough
    input logic        m_tvalid,
    input logic        m_tready,
    input logic [31:0] m_tdata,
    input logic        m_tuser,
    input logic        m_tlast,
    // AXI-Lite responses
    input logic        bvalid,
    input logic        bready,
    input logic        rvalid,
    input logic        rready,
    input logic [31:0] rdata,
    // ownership / publish state
    input logic        irq,
    input logic        sw_owns,
    input logic        read_bank,
    input logic [31:0] frame_id,
    input logic [31:0] dropped,
    input logic [31:0] pub_pixel_sum0,
    input logic [31:0] pub_pixel_sum1,
    input logic [7:0]  pub_blob_count0,
    input logic [7:0]  pub_blob_count1
);
    import tb_pkg::tb_fail;

    localparam logic [3:0] FC_PUBLISH = 4'd8;

    // rst_all (CMD.RESET) clears state through the _d logic, so the next sampled
    // cycle still shows reset-induced changes. `disable iff` uses current (not
    // sampled) values, and by then rst_q has already been updated for this edge,
    // so mask with a 2-deep history.
    logic rst_q = 1'b1, rst_q2 = 1'b1;
    always_ff @(posedge clk) begin
        rst_q  <= rst_all || !rstn;
        rst_q2 <= rst_q;
    end

    // (xsim has no `default disable iff`: every assertion names `off` explicitly)
    wire off = !rstn || rst_all || rst_q || rst_q2;
    default clocking cb @(posedge clk); endclocking

    // ---- AXI-Stream (m_axis) ----
    // Sideband must be 0 while idle (guards the stale-FIFO-payload ILA glitches).
    a_idle_sideband: assert property (disable iff (off)!m_tvalid |-> (m_tuser == 1'b0 && m_tlast == 1'b0))
        else tb_fail($sformatf("SVA a_idle_sideband: m_axis tuser=%b tlast=%b while tvalid=0", m_tuser, m_tlast));

    // Beat held stable while stalled.
    a_axis_hold: assert property (disable iff (off)m_tvalid && !m_tready |=> m_tvalid && $stable(m_tdata) && $stable(m_tuser) && $stable(m_tlast))
        else tb_fail("SVA a_axis_hold: m_axis beat changed/dropped while tready=0");

    // ---- AXI-Lite responses held until accepted ----
    a_b_hold: assert property (disable iff (off)bvalid && !bready |=> bvalid)
        else tb_fail("SVA a_b_hold: BVALID dropped before BREADY");
    a_r_hold: assert property (disable iff (off)rvalid && !rready |=> rvalid && $stable(rdata))
        else tb_fail("SVA a_r_hold: RVALID/RDATA changed before RREADY");

    // ---- publish / ownership ----
    // Only FC_PUBLISH raises the IRQ, flips the read bank, or advances FRAME_ID / DROPPED_FRAMES.
    a_irq_from_publish: assert property (disable iff (off)$rose(irq) |-> $past(fc_state) == FC_PUBLISH)
        else tb_fail("SVA a_irq_from_publish: frame_done_irq rose outside FC_PUBLISH");
    a_bank_from_publish: assert property (disable iff (off)$changed(read_bank) |-> $past(fc_state) == FC_PUBLISH)
        else tb_fail("SVA a_bank_from_publish: read_bank changed outside FC_PUBLISH");
    a_frame_id_step: assert property (disable iff (off)$changed(frame_id) |-> frame_id == $past(frame_id) + 32'd1 && $past(fc_state) == FC_PUBLISH)
        else tb_fail($sformatf("SVA a_frame_id_step: FRAME_ID %0d -> %0d", $past(frame_id), frame_id));
    a_dropped_step: assert property (disable iff (off)$changed(dropped) |-> dropped == $past(dropped) + 32'd1 && $past(fc_state) == FC_PUBLISH)
        else tb_fail($sformatf("SVA a_dropped_step: DROPPED_FRAMES %0d -> %0d", $past(dropped), dropped));
    // Exactly one of FRAME_ID / DROPPED_FRAMES advances per publish.
    a_one_per_publish: assert property (disable iff (off)$past(fc_state) == FC_PUBLISH |-> ($changed(frame_id) != $changed(dropped)))
        else tb_fail("SVA a_one_per_publish: publish did not advance exactly one of FRAME_ID / DROPPED_FRAMES");

    // While SW owns the buffer (no ACK), the bank and its published results are frozen.
    a_held_bank: assert property (disable iff (off)sw_owns && !ack_pulse |=> $stable(read_bank))
        else tb_fail("SVA a_held_bank: read_bank moved while SW owns the buffer");
    a_held_results: assert property (disable iff (off)sw_owns && !ack_pulse |=>
            (read_bank ? (pub_pixel_sum1 == $past(pub_pixel_sum1) && pub_blob_count1 == $past(pub_blob_count1))
                       : (pub_pixel_sum0 == $past(pub_pixel_sum0) && pub_blob_count0 == $past(pub_blob_count0))))
        else tb_fail("SVA a_held_results: published PIXEL_SUM/BLOB_COUNT of the held bank changed");
endmodule

bind mocap_top tb_sva u_tb_sva (
    .clk             (aclk),
    .rstn            (aresetn),
    .rst_all         (rst_all),
    .fc_state        (fc_state),
    .ack_pulse       (ack_pulse),
    .m_tvalid        (m_axis_tvalid),
    .m_tready        (m_axis_tready),
    .m_tdata         (m_axis_tdata),
    .m_tuser         (m_axis_tuser[0]),
    .m_tlast         (m_axis_tlast),
    .bvalid          (s_axi_bvalid),
    .bready          (s_axi_bready),
    .rvalid          (s_axi_rvalid),
    .rready          (s_axi_rready),
    .rdata           (s_axi_rdata),
    .irq             (frame_done_irq_q),
    .sw_owns         (sw_owns_q),
    .read_bank       (read_bank_q),
    .frame_id        (frame_id_q),
    .dropped         (dropped_frames_q),
    .pub_pixel_sum0  (published_pixel_sum_q[0]),
    .pub_pixel_sum1  (published_pixel_sum_q[1]),
    .pub_blob_count0 (published_blob_count_q[0]),
    .pub_blob_count1 (published_blob_count_q[1])
);
