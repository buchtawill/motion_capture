`timescale 1ns / 1ps
// =============================================================================
// img_diff_top.sv
//
// Sequential-frame subtraction for 8-bit video (AXI4-Stream 4 px/beat).
//   out = max(cur - prev, 0) per pixel, prev = same pixel in previous frame.
// The previous frame lives in a one-frame UltraRAM delay line (9 px / 72-bit
// word), built from N_BANKS independent 1-URAM banks (BANK_WORDS x 72, no
// cascade) selected by a registered one-hot bank pointer.  Single clock domain.
// See README.md for the full description.
//
// Pipeline (one token per accepted input beat, global stall = pipe_en):
//   S0  (comb, input beat)  frame checker FSM
//   S1                      write gearbox 4px->9px; read request registered
//   S2                      URAM read (bank read reg)
//   S3                      URAM output register
//   S4                      bank-select AND-OR, 1st level (groups of 7)
//   S5                      bank-select OR, 2nd level -> rdat_q;
//                           read gearbox 9px->4px, subtract
//   FIFO                    2-entry output FIFO -> m_axis
// Write path: S1 gearbox -> wq regs -> wm regs -> bank write (we_q & onehot).
// Latency: 6 clocks (s_axis handshake -> m_axis_tvalid).
// =============================================================================
module img_diff_top #(
    parameter int DEPTH_WORDS = 4096*28      // UltraRAM depth in 72-bit words
) (
    input  logic         aclk,
    input  logic         aresetn,

    // AXI4-Lite slave
    input  logic [4:0]   s_axi_awaddr,
    input  logic [2:0]   s_axi_awprot,
    input  logic         s_axi_awvalid,
    output logic         s_axi_awready,
    input  logic [31:0]  s_axi_wdata,
    input  logic [3:0]   s_axi_wstrb,
    input  logic         s_axi_wvalid,
    output logic         s_axi_wready,
    output logic [1:0]   s_axi_bresp,
    output logic         s_axi_bvalid,
    input  logic         s_axi_bready,
    input  logic [4:0]   s_axi_araddr,
    input  logic [2:0]   s_axi_arprot,
    input  logic         s_axi_arvalid,
    output logic         s_axi_arready,
    output logic [31:0]  s_axi_rdata,
    output logic [1:0]   s_axi_rresp,
    output logic         s_axi_rvalid,
    input  logic         s_axi_rready,

    // AXI4-Stream slave (4 x 8-bit pixels / beat)
    input  logic [31:0]  s_axis_tdata,
    input  logic [0:0]   s_axis_tuser,
    input  logic         s_axis_tlast,
    input  logic         s_axis_tvalid,
    output logic         s_axis_tready,

    // AXI4-Stream master
    output logic [31:0]  m_axis_tdata,
    output logic [3:0]   m_axis_tkeep,
    output logic [0:0]   m_axis_tuser,
    output logic         m_axis_tlast,
    output logic         m_axis_tvalid,
    input  logic         m_axis_tready
);
    import img_diff_regs_pkg::*;

    // Banking: one URAM288 = 4096 x 72.  For simulation-sized memories
    // (DEPTH_WORDS < 4096) a 16-word bank is used so several banks (and bank
    // switching) are still exercised.
    localparam int BANK_WORDS = (DEPTH_WORDS >= 4096) ? 4096 : 16;
    localparam int N_BANKS    = (DEPTH_WORDS + BANK_WORDS - 1) / BANK_WORDS;
    localparam int OW         = $clog2(BANK_WORDS);
    localparam int GRP        = 7;                          // banks per mux group
    localparam int N_GRP      = (N_BANKS + GRP - 1) / GRP;
    localparam int RD_LAT     = 5;                          // token stages S1..S5

    // sequential word pointer: one-hot bank + in-bank offset
    typedef struct packed {
        logic [N_BANKS-1:0] bank;
        logic [OW-1:0]      off;
    } ptr_t;
    localparam ptr_t PTR0 = '{bank: N_BANKS'(1), off: '0};

    function automatic ptr_t ptr_inc(input ptr_t p);
        ptr_t r;
        if (p.off == OW'(BANK_WORDS - 1)) begin
            r.off  = '0;
            r.bank = {p.bank[N_BANKS-2:0], p.bank[N_BANKS-1]};
        end else begin
            r.off  = p.off + OW'(1);
            r.bank = p.bank;
        end
        return r;
    endfunction
    localparam logic [31:0] MAX_PIX = 32'(DEPTH_WORDS) * 32'd9;
    // Min frame = 20 px (>2 URAM words): guarantees the end-of-frame flush
    // write of frame N lands before frame N+1 reads that word.
    localparam logic [31:0] MIN_PIX = 32'd20;

    typedef enum logic [1:0] {FS_IDLE, FS_FRAME, FS_DONE} fstate_e;
    typedef enum logic [1:0] {MD_PASS = 2'd0, MD_DIFF = 2'd1, MD_ZERO = 2'd2} mode_e;

    typedef struct packed {
        logic        v;
        logic        first;   // first beat of frame (SOF accepted)
        logic        wr;      // beat is stored into the delay line
        logic        rd;      // beat consumes a fresh URAM word (diff mode)
        logic        eof;     // last beat of a (checked) frame
        mode_e       mode;
        logic [3:0]  phase;   // beat index mod 9 within the frame
        logic        tuser;
        logic        tlast;
        logic [31:0] data;
    } tok_t;

    // -------------------------------------------------------------------------
    // Register block
    // -------------------------------------------------------------------------
    img_diff_regs__in_t  hwif_in;
    img_diff_regs__out_t hwif_out;

    img_diff_regs u_regs (
        .clk(aclk), .rst_n(aresetn),
        .s_axil_awready(s_axi_awready), .s_axil_awvalid(s_axi_awvalid),
        .s_axil_awaddr(s_axi_awaddr),   .s_axil_awprot(s_axi_awprot),
        .s_axil_wready(s_axi_wready),   .s_axil_wvalid(s_axi_wvalid),
        .s_axil_wdata(s_axi_wdata),     .s_axil_wstrb(s_axi_wstrb),
        .s_axil_bready(s_axi_bready),   .s_axil_bvalid(s_axi_bvalid),
        .s_axil_bresp(s_axi_bresp),
        .s_axil_arready(s_axi_arready), .s_axil_arvalid(s_axi_arvalid),
        .s_axil_araddr(s_axi_araddr),   .s_axil_arprot(s_axi_arprot),
        .s_axil_rready(s_axi_rready),   .s_axil_rvalid(s_axi_rvalid),
        .s_axil_rdata(s_axi_rdata),     .s_axil_rresp(s_axi_rresp),
        .hwif_in(hwif_in), .hwif_out(hwif_out)
    );

    wire        stream_en = hwif_out.CTRL.STREAM_EN.value;
    wire        diff_en   = hwif_out.CTRL.DIFF_EN.value;
    wire [15:0] w_reg     = hwif_out.IMG_WIDTH.IMG_WIDTH.value;
    wire [15:0] h_reg     = hwif_out.IMG_HEIGHT.IMG_HEIGHT.value;

    assign m_axis_tkeep = 4'hF;

    // -------------------------------------------------------------------------
    // Dimension check (2-clock pipelined; registers must be stable >=2 clocks
    // before SOF)
    // -------------------------------------------------------------------------
    logic [31:0] prod_q;
    logic [15:0] w1_q, h1_q;
    logic        dim_ok_q;

    always_ff @(posedge aclk) begin
        w1_q   <= w_reg;
        h1_q   <= h_reg;
        prod_q <= w_reg * h_reg;
        dim_ok_q <= (w1_q != 16'd0) && (w1_q[1:0] == 2'b00) && (h1_q != 16'd0)
                    && (prod_q <= MAX_PIX) && (prod_q >= MIN_PIX);
    end

    // -------------------------------------------------------------------------
    // Global pipeline enable (registered FIFO state only)
    // -------------------------------------------------------------------------
    logic pipe_en;
    logic acc;

    assign s_axis_tready = pipe_en | ~stream_en;
    assign acc           = s_axis_tvalid & pipe_en & stream_en;

    // -------------------------------------------------------------------------
    // S0: frame checker / token generation
    // -------------------------------------------------------------------------
    fstate_e      fstate_q, fstate_n;
    logic [13:0]  col_q, col_n;
    logic [15:0]  row_q, row_n;
    logic [3:0]   phase_q, phase_n;
    ptr_t         rd_ptr_q, rd_ptr_n;
    logic         byp_q, byp_n;       // frame has DIM_ERR: no store, no checks
    logic         ldiff_q, ldiff_n;   // latched DIFF_EN
    logic         lzero_q, lzero_n;   // latched: stored frame invalid -> zeros
    logic [13:0]  w4_q, w4_n;         // beats per line
    logic [15:0]  h_q, h_n;           // lines per frame
    logic         ferr_q, ferr_n;     // error seen in current frame
    logic         sv_q, sv_n;         // stored frame valid
    logic         inv_pend_q, inv_pend_n;
    logic [15:0]  sw_q, sw_n, sh_q, sh_n;   // dims of stored frame
    logic         diff_d_q;

    tok_t         tok0;
    ptr_t         raddr;
    logic         err_dim, err_eol_early, err_eol_missing, err_sof_early, err_sof_missing;

    wire diff_rise = diff_en & ~diff_d_q;
    wire sof_b     = s_axis_tuser[0];

    // verilator-style temporaries (all assigned in the always_comb below)
    logic         proc, e_byp, e_diff, e_zero, e_ferr, fetch, col_last, eol, eof;
    logic [13:0]  e_w4, e_col;
    logic [15:0]  e_h, e_row;
    logic [3:0]   e_phase;
    logic         pend_eff, ferr_new;
    mode_e        e_mode;

    always_comb begin
        fstate_n   = fstate_q;
        col_n      = col_q;
        row_n      = row_q;
        phase_n    = phase_q;
        rd_ptr_n   = rd_ptr_q;
        byp_n      = byp_q;
        ldiff_n    = ldiff_q;
        lzero_n    = lzero_q;
        w4_n       = w4_q;
        h_n        = h_q;
        ferr_n     = ferr_q;
        sv_n       = sv_q;
        inv_pend_n = inv_pend_q | diff_rise;
        sw_n       = sw_q;
        sh_n       = sh_q;

        tok0            = '0;
        raddr           = rd_ptr_q;
        err_dim         = 1'b0;
        err_eol_early   = 1'b0;
        err_eol_missing = 1'b0;
        err_sof_early   = 1'b0;
        err_sof_missing = 1'b0;
        proc     = 1'b0;
        e_byp    = byp_q;
        e_diff   = ldiff_q;
        e_zero   = lzero_q;
        e_ferr   = ferr_q;
        e_w4     = w4_q;
        e_h      = h_q;
        e_col    = col_q;
        e_row    = row_q;
        e_phase  = phase_q;
        fetch    = 1'b0;
        col_last = 1'b0;
        eol      = 1'b0;
        eof      = 1'b0;
        ferr_new = 1'b0;
        pend_eff = inv_pend_q | diff_rise;
        e_mode   = MD_PASS;

        if (!stream_en) begin
            fstate_n = FS_IDLE;
            sv_n     = 1'b0;
        end else if (acc) begin
            if (sof_b) begin
                proc    = 1'b1;
                e_byp   = ~dim_ok_q;
                e_diff  = diff_en;
                e_zero  = diff_en & ~(sv_q & ~pend_eff & (sw_q == w_reg) & (sh_q == h_reg));
                e_w4    = w_reg[15:2];
                e_h     = h_reg;
                e_col   = '0;
                e_row   = '0;
                e_phase = '0;
                e_ferr  = 1'b0;
                if (fstate_q == FS_FRAME && !byp_q) err_sof_early = 1'b1;
                if (!dim_ok_q) err_dim = 1'b1;
                sv_n       = 1'b0;
                inv_pend_n = 1'b0;
                byp_n      = e_byp;
                ldiff_n    = e_diff;
                lzero_n    = e_zero;
                w4_n       = e_w4;
                h_n        = e_h;
            end else begin
                case (fstate_q)
                    FS_FRAME: proc = 1'b1;
                    FS_DONE: begin
                        err_sof_missing = 1'b1;
                        fstate_n        = FS_IDLE;
                        sv_n            = 1'b0;
                    end
                    default: ;
                endcase
            end
        end

        if (proc) begin
            fetch  = (e_phase != 4'd8) && !e_phase[0];
            e_mode = e_diff ? (e_zero || e_byp ? MD_ZERO : MD_DIFF) : MD_PASS;
            raddr  = sof_b ? PTR0 : rd_ptr_q;

            tok0.v     = 1'b1;
            tok0.first = sof_b;
            tok0.wr    = ~e_byp;
            tok0.rd    = (e_mode == MD_DIFF) && fetch;
            tok0.mode  = e_mode;
            tok0.phase = e_phase;
            tok0.tuser = s_axis_tuser[0];
            tok0.tlast = s_axis_tlast;
            tok0.data  = s_axis_tdata;

            rd_ptr_n = tok0.rd ? ptr_inc(raddr) : raddr;
            fstate_n = FS_FRAME;

            if (!e_byp) begin
                col_last        = ((e_col + 14'd1) == e_w4);
                eol             = col_last | s_axis_tlast;
                err_eol_missing = col_last & ~s_axis_tlast;
                err_eol_early   = ~col_last & s_axis_tlast;
                ferr_new        = e_ferr | err_eol_missing | err_eol_early;
                phase_n         = (e_phase == 4'd8) ? 4'd0 : e_phase + 4'd1;
                if (eol) begin
                    col_n = '0;
                    if ((e_row + 16'd1) == e_h) begin
                        eof      = 1'b1;
                        fstate_n = FS_DONE;
                        sv_n     = ~ferr_new;
                        sw_n     = {e_w4, 2'b00};
                        sh_n     = e_h;
                        row_n    = '0;
                    end else begin
                        row_n = e_row + 16'd1;
                    end
                end else begin
                    col_n = e_col + 14'd1;
                    row_n = e_row;
                end
                ferr_n  = ferr_new;
                tok0.eof = eof;
            end
        end
    end

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            fstate_q   <= FS_IDLE;
            sv_q       <= 1'b0;
            inv_pend_q <= 1'b0;
            diff_d_q   <= 1'b0;
        end else begin
            fstate_q   <= fstate_n;
            sv_q       <= sv_n;
            inv_pend_q <= inv_pend_n;
            diff_d_q   <= diff_en;
        end
    end

    always_ff @(posedge aclk) begin
        col_q    <= col_n;
        row_q    <= row_n;
        phase_q  <= phase_n;
        rd_ptr_q <= rd_ptr_n;
        byp_q    <= byp_n;
        ldiff_q  <= ldiff_n;
        lzero_q  <= lzero_n;
        w4_q     <= w4_n;
        h_q      <= h_n;
        ferr_q   <= ferr_n;
        sw_q     <= sw_n;
        sh_q     <= sh_n;
    end

    // -------------------------------------------------------------------------
    // Token pipeline S1 / S2
    // -------------------------------------------------------------------------
    tok_t sq [1:RD_LAT];
    tok_t s1_q, sl_q;          // write-gearbox stage / read-gearbox (last) stage
    assign s1_q = sq[1];
    assign sl_q = sq[RD_LAT];

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            for (int i = 1; i <= RD_LAT; i++) sq[i] <= '0;
        end else if (pipe_en) begin
            sq[1] <= tok0;
            for (int i = 2; i <= RD_LAT; i++) sq[i] <= sq[i-1];
        end
    end

    // -------------------------------------------------------------------------
    // S1: write gearbox (4 px beats -> 9 px words)
    // -------------------------------------------------------------------------
    logic [63:0]  wbuf_q, wbuf_n;
    logic [3:0]   wcnt_q, wcnt_n;
    ptr_t         wptr_q, wptr_n;
    logic         wq_we_q;
    ptr_t         wq_ptr_q;
    logic [71:0]  wq_data_q;
    logic         fl_pend_q, fl_pend_n;
    ptr_t         fl_ptr_q;
    logic [71:0]  fl_data_q;

    logic [3:0]   wcnt_eff, wtotal, wleft_cnt;
    logic [63:0]  wbuf_eff;
    logic [95:0]  wv;
    logic         w_act, w_full, w_part, w_emit, fl_set;
    ptr_t         wptr_eff;
    logic [63:0]  wleft;

    always_comb begin
        w_act     = s1_q.v & s1_q.wr;
        wcnt_eff  = (s1_q.phase == 4'd0) ? 4'd0 : wcnt_q;
        wbuf_eff  = (s1_q.phase == 4'd0) ? 64'd0 : wbuf_q;
        wv        = {32'd0, wbuf_eff} | (96'(s1_q.data) << (8 * wcnt_eff));
        wtotal    = wcnt_eff + 4'd4;
        w_full    = w_act && (wtotal >= 4'd9);
        w_part    = w_act && (wtotal < 4'd9) && s1_q.eof;
        w_emit    = w_full | w_part;
        wptr_eff  = s1_q.first ? PTR0 : wptr_q;
        wleft_cnt = w_full ? (wtotal - 4'd9) : wtotal;
        wleft     = w_full ? 64'(wv[95:72]) : wv[63:0];
        fl_set    = w_full && s1_q.eof && (wleft_cnt != 4'd0);

        wbuf_n    = wbuf_q;
        wcnt_n    = wcnt_q;
        wptr_n    = wptr_q;
        if (w_act) begin
            wbuf_n = wleft;
            wcnt_n = wleft_cnt;
            wptr_n = w_emit ? ptr_inc(wptr_eff) : wptr_eff;
        end
        fl_pend_n = fl_set;
    end

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            wq_we_q   <= 1'b0;
            fl_pend_q <= 1'b0;
        end else if (pipe_en) begin
            wq_we_q   <= fl_pend_q | w_emit;
            fl_pend_q <= fl_pend_n;
        end
    end

    always_ff @(posedge aclk) begin
        if (pipe_en) begin
            wbuf_q    <= wbuf_n;
            wcnt_q    <= wcnt_n;
            wptr_q    <= wptr_n;
            wq_ptr_q  <= fl_pend_q ? fl_ptr_q : wptr_eff;
            wq_data_q <= fl_pend_q ? fl_data_q : wv[71:0];
            fl_ptr_q  <= ptr_inc(wptr_eff);
            fl_data_q <= 72'(wleft);
        end
    end

    // -------------------------------------------------------------------------
    // Banked UltraRAM delay line.  N_BANKS x (BANK_WORDS x 72), each bank = one
    // URAM288, 1 write port + 1 read port, no cascade.  Access is sequential,
    // so a registered one-hot bank + in-bank offset replaces a wide address.
    //   write: gearbox -> wq regs -> wm regs -> bank (we = wm_we_q & bank[i])
    //          (the write is not gated by pipe_en: a stalled write is simply
    //          repeated with identical data; reads only happen on pipe_en edges)
    //   read : S0 pointer -> rq regs (S1) -> bank read reg (S2) -> output reg
    //          (S3) -> AND-OR 7:1 groups (S4) -> OR groups (S5, rdat_q)
    // -------------------------------------------------------------------------
    logic         wm_we_q;
    ptr_t         wm_ptr_q;
    logic [71:0]  wm_data_q;
    ptr_t         rq_ptr_q;
    logic [N_BANKS-1:0] selA_q, selB_q;
    logic [71:0]  bank_rd_q  [N_BANKS];
    logic [71:0]  bank_rd2_q [N_BANKS];
    logic [71:0]  grp_q      [N_GRP];
    logic [71:0]  rdat_q;

    always_ff @(posedge aclk) begin
        if (!aresetn)      wm_we_q <= 1'b0;
        else if (pipe_en)  wm_we_q <= wq_we_q;
    end

    always_ff @(posedge aclk) begin
        if (pipe_en) begin
            wm_ptr_q  <= wq_ptr_q;
            wm_data_q <= wq_data_q;
            rq_ptr_q  <= raddr;
            selA_q    <= rq_ptr_q.bank;
            selB_q    <= selA_q;
        end
    end

    for (genvar b = 0; b < N_BANKS; b++) begin : g_bank
        (* ram_style = "ultra" *) logic [71:0] mem [BANK_WORDS];
        wire we_b = wm_we_q & wm_ptr_q.bank[b];

        always_ff @(posedge aclk) begin
            if (we_b)    mem[wm_ptr_q.off] <= wm_data_q;
            if (pipe_en) bank_rd_q[b] <= mem[rq_ptr_q.off];
        end

        always_ff @(posedge aclk) begin
            if (pipe_en) bank_rd2_q[b] <= bank_rd_q[b];
        end
    end

    for (genvar g = 0; g < N_GRP; g++) begin : g_grp
        logic [71:0] acc_g;
        always_comb begin
            acc_g = '0;
            for (int k = 0; k < GRP; k++)
                if (g*GRP + k < N_BANKS)
                    acc_g = acc_g | (bank_rd2_q[g*GRP + k] & {72{selB_q[g*GRP + k]}});
        end
        always_ff @(posedge aclk) begin
            if (pipe_en) grp_q[g] <= acc_g;
        end
    end

    logic [71:0] rdat_n;
    always_comb begin
        rdat_n = '0;
        for (int g = 0; g < N_GRP; g++) rdat_n = rdat_n | grp_q[g];
    end

    always_ff @(posedge aclk) begin
        if (pipe_en) rdat_q <= rdat_n;
    end

    // -------------------------------------------------------------------------
    // S2: read gearbox (9 px words -> 4 px beats) + saturating subtract
    // -------------------------------------------------------------------------
    logic [63:0] rbuf_q, rbuf_n;
    logic [3:0]  rcnt_q, rcnt_n;
    logic [3:0]  rcnt_eff;
    logic [63:0] rbuf_eff;
    logic [95:0] rv;
    logic        r_fetch, r_act;
    logic [31:0] prev4, out_data;

    always_comb begin
        r_act    = sl_q.v && (sl_q.mode == MD_DIFF);
        r_fetch  = (sl_q.phase != 4'd8) && !sl_q.phase[0];
        rcnt_eff = (sl_q.phase == 4'd0) ? 4'd0 : rcnt_q;
        rbuf_eff = (sl_q.phase == 4'd0) ? 64'd0 : rbuf_q;
        rv       = {32'd0, rbuf_eff};
        if (r_fetch) rv = rv | (96'(rdat_q) << (8 * rcnt_eff));
        prev4    = rv[31:0];

        rbuf_n = rbuf_q;
        rcnt_n = rcnt_q;
        if (r_act) begin
            rbuf_n = rv[95:32];
            rcnt_n = rcnt_eff + (r_fetch ? 4'd9 : 4'd0) - 4'd4;
        end

        case (sl_q.mode)
            MD_DIFF: begin
                for (int i = 0; i < 4; i++)
                    out_data[8*i +: 8] = (sl_q.data[8*i +: 8] > prev4[8*i +: 8])
                                         ? (sl_q.data[8*i +: 8] - prev4[8*i +: 8]) : 8'd0;
            end
            MD_ZERO: out_data = 32'd0;
            default: out_data = sl_q.data;
        endcase
    end

    always_ff @(posedge aclk) begin
        if (pipe_en) begin
            rbuf_q <= rbuf_n;
            rcnt_q <= rcnt_n;
        end
    end

    // -------------------------------------------------------------------------
    // Output FIFO -> m_axis, frame counter
    // -------------------------------------------------------------------------
    logic        f_valid, f_pop;
    logic [34:0] f_dout;
    logic [31:0] frame_cnt_q;

    img_diff_out_fifo #(.W(35)) u_ofifo (
        .clk(aclk), .rst_n(aresetn),
        .can_push(pipe_en),
        .push(pipe_en & sl_q.v),
        .din({sl_q.eof, sl_q.tlast, sl_q.tuser, out_data}),
        .valid(f_valid), .dout(f_dout), .pop(f_pop)
    );

    assign m_axis_tvalid = f_valid;
    assign m_axis_tdata  = f_dout[31:0];
    assign m_axis_tuser  = f_dout[32];
    assign m_axis_tlast  = f_dout[33];
    assign f_pop         = f_valid & m_axis_tready;

    always_ff @(posedge aclk) begin
        if (!aresetn)                    frame_cnt_q <= 32'd0;
        else if (f_pop && f_dout[34])    frame_cnt_q <= frame_cnt_q + 32'd1;
    end

    // -------------------------------------------------------------------------
    // Register glue
    // -------------------------------------------------------------------------
    always_comb begin
        hwif_in.ERROR.DIM_ERR.hwset      = err_dim;
        hwif_in.ERROR.EOL_EARLY.hwset    = err_eol_early;
        hwif_in.ERROR.EOL_MISSING.hwset  = err_eol_missing;
        hwif_in.ERROR.SOF_EARLY.hwset    = err_sof_early;
        hwif_in.ERROR.SOF_MISSING.hwset  = err_sof_missing;
        hwif_in.FRAME_COUNT.FRAME_COUNT.next = frame_cnt_q;
        hwif_in.MAX_PIXELS.MAX_PIXELS.next   = MAX_PIX;
    end
endmodule
