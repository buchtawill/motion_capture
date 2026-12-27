// tb_if.sv -- interfaces between tb_top and the class-based environment (tb_pkg).

`timescale 1ns / 1ps

// AXI4-Lite slave port of mocap_top (7-bit byte address)
interface axil_if (input logic clk);
    logic [6:0]  awaddr  = '0;
    logic [2:0]  awprot  = '0;
    logic        awvalid = 1'b0;
    logic        awready;
    logic [31:0] wdata   = '0;
    logic [3:0]  wstrb   = 4'hF;
    logic        wvalid  = 1'b0;
    logic        wready;
    logic [1:0]  bresp;
    logic        bvalid;
    logic        bready  = 1'b1;
    logic [6:0]  araddr  = '0;
    logic [2:0]  arprot  = '0;
    logic        arvalid = 1'b0;
    logic        arready;
    logic [31:0] rdata;
    logic [1:0]  rresp;
    logic        rvalid;
    logic        rready  = 1'b1;
endinterface

// AXI-Stream video: s_axis (TB drives) and m_axis (TB sinks)
interface axis_if (input logic clk);
    // s_axis: camera -> DUT
    logic [31:0] s_tdata  = '0;
    logic [9:0]  s_tdest  = '0;
    logic [0:0]  s_tuser  = '0;
    logic        s_tlast  = 1'b0;
    logic        s_tvalid = 1'b0;
    logic        s_tready;
    // m_axis: DUT passthrough -> VDMA
    logic [31:0] m_tdata;
    logic [3:0]  m_tkeep;
    logic [0:0]  m_tuser;
    logic        m_tlast;
    logic        m_tvalid;
    logic        m_tready = 1'b1;
endinterface

// Reset, IRQ pin, and read-only probes of DUT internals (assigned in tb_top from
// the mocap_top instance, so the same tests run on TOP=core and TOP=wrapper).
interface probe_if (input logic clk);
    logic       aresetn = 1'b0;    // driven by env.hw_reset()
    logic       irq;               // frame_done_irq_o
    logic [3:0] fc_state;          // mocap_top.fc_state
    logic       ack_pulse;         // mocap_top.ack_pulse
    logic       read_bank;         // mocap_top.read_bank_q
    logic       hist_fifo_err;     // mocap_top.hist_fifo_err_sticky

    // FC FSM encodings (mocap_top.sv fc_state_t)
    localparam logic [3:0] FC_WAIT_SOF = 4'd4;
    localparam logic [3:0] FC_COPY     = 4'd7;
    localparam logic [3:0] FC_PUBLISH  = 4'd8;
endinterface
