//==============================================================================
// File        : axi4lite_to_apb4_bridge.sv
// Block       : Enhanced AXI4-Lite-to-APB4 Bridge (block top)
// Function    : Protocol conversion unit between AXI4-Lite (slave port, from
//               interconnect S1) and APB4 (master port, to APB4 decoder and
//               peripheral subsystem).
//
// Sub-blocks (instantiated below):
//   u_frontend  : bridge_axi_frontend  - independent AW/W/AR capture registers
//   u_rw_arb    : bridge_rw_arbiter    - one APB transaction at a time
//   u_addr_chk  : bridge_addr_check    - peripheral window check (DECERR)
//   u_fsm       : bridge_apb_fsm       - IDLE/SETUP/ACCESS/RESP + timeout
//   u_resp_gen  : bridge_resp_gen      - AXI B/R response channels
//
// APB4 master port convention:
//   m_apb_psel is a single "any peripheral selected" request from the bridge.
//   The APB4 decoder (apb4_decoder_peripherals) converts it, together with
//   m_apb_paddr, into the one-hot peripheral selects PSEL0..PSEL3.
//   Addresses outside the APB window are rejected by u_addr_chk (DECERR)
//   and never reach the APB bus.
//
// Synthesizable SystemVerilog.
//==============================================================================
module axi4lite_to_apb4_bridge #(
  parameter logic [31:0] APB_WINDOW_BASE = soc_map_pkg::APB_WINDOW_BASE,
  parameter logic [31:0] APB_WINDOW_SIZE = soc_map_pkg::APB_WINDOW_SIZE,
  parameter int unsigned TIMEOUT_CYCLES  = soc_map_pkg::TIMEOUT_CYCLES
)(
  input  logic        clk,
  input  logic        rst_n,

  // ---------------------------------------------------------------------------
  // AXI4-Lite slave interface (from interconnect S1)
  // ---------------------------------------------------------------------------
  input  logic [31:0] s_axi_awaddr,
  input  logic [2:0]  s_axi_awprot,
  input  logic        s_axi_awvalid,
  output logic        s_axi_awready,
  input  logic [31:0] s_axi_wdata,
  input  logic [3:0]  s_axi_wstrb,
  input  logic        s_axi_wvalid,
  output logic        s_axi_wready,
  output logic [1:0]  s_axi_bresp,
  output logic        s_axi_bvalid,
  input  logic        s_axi_bready,
  input  logic [31:0] s_axi_araddr,
  input  logic [2:0]  s_axi_arprot,
  input  logic        s_axi_arvalid,
  output logic        s_axi_arready,
  output logic [31:0] s_axi_rdata,
  output logic [1:0]  s_axi_rresp,
  output logic        s_axi_rvalid,
  input  logic        s_axi_rready,

  // ---------------------------------------------------------------------------
  // APB4 master interface (to APB4 decoder & peripheral subsystem)
  // ---------------------------------------------------------------------------
  output logic [31:0] m_apb_paddr,
  output logic        m_apb_pwrite,
  output logic        m_apb_psel,
  output logic        m_apb_penable,
  output logic [31:0] m_apb_pwdata,
  output logic [3:0]  m_apb_pstrb,
  output logic [2:0]  m_apb_pprot,
  input  logic        m_apb_pready,
  input  logic [31:0] m_apb_prdata,
  input  logic        m_apb_pslverr,

  // Debug / status
  output logic        timeout_flag_o
);

  // ---------------------------------------------------------------------------
  // Internal wiring
  // ---------------------------------------------------------------------------
  // Front-end outputs
  logic        wr_pending, rd_pending;
  logic [31:0] wr_addr, wr_data, rd_addr;
  logic [2:0]  wr_prot, rd_prot;
  logic [3:0]  wr_strb;
  logic        wr_clear, rd_clear;

  // R/W arbiter outputs
  logic        sel_rd, sel_wr, xfer_valid;
  logic        xfer_is_write;
  logic [31:0] xfer_addr, xfer_wdata;
  logic [2:0]  xfer_prot;
  logic [3:0]  xfer_wstrb;

  // Address check
  logic        in_window, unmapped;

  // FSM <-> response generator
  logic        fsm_start, fsm_busy, fsm_done;
  logic        resp_valid, resp_is_write, resp_ready;
  logic [1:0]  resp_code;
  logic [31:0] resp_rdata;

  // ---------------------------------------------------------------------------
  // AXI4-Lite Slave Front-End (independent AW / W / AR capture)
  // ---------------------------------------------------------------------------
  bridge_axi_frontend u_frontend (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_axi_awaddr  (s_axi_awaddr),
    .s_axi_awprot  (s_axi_awprot),
    .s_axi_awvalid (s_axi_awvalid),
    .s_axi_awready (s_axi_awready),
    .s_axi_wdata   (s_axi_wdata),
    .s_axi_wstrb   (s_axi_wstrb),
    .s_axi_wvalid  (s_axi_wvalid),
    .s_axi_wready  (s_axi_wready),
    .s_axi_araddr  (s_axi_araddr),
    .s_axi_arprot  (s_axi_arprot),
    .s_axi_arvalid (s_axi_arvalid),
    .s_axi_arready (s_axi_arready),
    .wr_pending_o  (wr_pending),
    .wr_addr_o     (wr_addr),
    .wr_prot_o     (wr_prot),
    .wr_data_o     (wr_data),
    .wr_strb_o     (wr_strb),
    .wr_clear_i    (wr_clear),
    .rd_pending_o  (rd_pending),
    .rd_addr_o     (rd_addr),
    .rd_prot_o     (rd_prot),
    .rd_clear_i    (rd_clear)
  );

  // ---------------------------------------------------------------------------
  // Read/Write arbitration: one APB transaction at a time
  // ---------------------------------------------------------------------------
  bridge_rw_arbiter #(
    .FIXED_READ_PRIORITY (1'b1)
  ) u_rw_arb (
    .req_rd_i     (rd_pending),
    .req_wr_i     (wr_pending),
    .sel_rd_o     (sel_rd),
    .sel_wr_o     (sel_wr),
    .xfer_valid_o (xfer_valid)
  );

  // Selected transaction payload
  assign xfer_is_write = sel_wr;
  assign xfer_addr     = sel_wr ? wr_addr : rd_addr;
  assign xfer_prot     = sel_wr ? wr_prot : rd_prot;
  assign xfer_wdata    = wr_data;
  // APB4 requires PSTRB = 4'b0000 for reads
  assign xfer_wstrb    = sel_wr ? wr_strb : 4'b0000;

  // Start the FSM only when it is idle
  assign fsm_start = xfer_valid & ~fsm_busy;

  // Hand the selected request to the FSM, then free the front-end buffers
  assign wr_clear  = fsm_start & sel_wr;
  assign rd_clear  = fsm_start & sel_rd;

  // ---------------------------------------------------------------------------
  // Peripheral window check (unmapped -> DECERR without APB access)
  // ---------------------------------------------------------------------------
  bridge_addr_check #(
    .WINDOW_BASE (APB_WINDOW_BASE),
    .WINDOW_SIZE (APB_WINDOW_SIZE)
  ) u_addr_chk (
    .addr_i      (xfer_addr),
    .in_window_o (in_window),
    .unmapped_o  (unmapped)
  );

  // ---------------------------------------------------------------------------
  // Bridge Control / APB Transaction FSM (IDLE -> SETUP -> ACCESS -> RESP)
  // ---------------------------------------------------------------------------
  bridge_apb_fsm #(
    .TIMEOUT_CYCLES (TIMEOUT_CYCLES)
  ) u_fsm (
    .clk            (clk),
    .rst_n          (rst_n),
    .start_i        (fsm_start),
    .is_write_i     (xfer_is_write),
    .unmapped_i     (unmapped),
    .addr_i         (xfer_addr),
    .prot_i         (xfer_prot),
    .wdata_i        (xfer_wdata),
    .wstrb_i        (xfer_wstrb),
    .busy_o         (fsm_busy),
    .done_o         (fsm_done),
    .m_apb_paddr    (m_apb_paddr),
    .m_apb_pwrite   (m_apb_pwrite),
    .m_apb_psel     (m_apb_psel),
    .m_apb_penable  (m_apb_penable),
    .m_apb_pwdata   (m_apb_pwdata),
    .m_apb_pstrb    (m_apb_pstrb),
    .m_apb_pprot    (m_apb_pprot),
    .m_apb_pready   (m_apb_pready),
    .m_apb_prdata   (m_apb_prdata),
    .m_apb_pslverr  (m_apb_pslverr),
    .resp_valid_o   (resp_valid),
    .resp_is_write_o(resp_is_write),
    .resp_code_o    (resp_code),
    .resp_rdata_o   (resp_rdata),
    .resp_ready_i   (resp_ready),
    .timeout_flag_o (timeout_flag_o)
  );

  // ---------------------------------------------------------------------------
  // AXI4-Lite Response Generator (B and R channels)
  // ---------------------------------------------------------------------------
  bridge_resp_gen u_resp_gen (
    .clk             (clk),
    .rst_n           (rst_n),
    .resp_valid_i    (resp_valid),
    .resp_is_write_i (resp_is_write),
    .resp_code_i     (resp_code),
    .resp_rdata_i    (resp_rdata),
    .resp_ready_o    (resp_ready),
    .m_axi_bresp     (s_axi_bresp),
    .m_axi_bvalid    (s_axi_bvalid),
    .m_axi_bready    (s_axi_bready),
    .m_axi_rdata     (s_axi_rdata),
    .m_axi_rresp     (s_axi_rresp),
    .m_axi_rvalid    (s_axi_rvalid),
    .m_axi_rready    (s_axi_rready)
  );

  // Wires reserved for future use
  logic unused_bridge;
  assign unused_bridge = &{1'b0, in_window, fsm_done};

endmodule : axi4lite_to_apb4_bridge
