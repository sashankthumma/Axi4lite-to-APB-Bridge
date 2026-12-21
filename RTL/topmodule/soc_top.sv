//==============================================================================
// File        : soc_top.sv
// Block       : Full DUT top level (integration / system-level DUT)
// Function    : Connects the three subsystems:
//
//   m0_* (CPU)  --> +------------------+  s1_*  +-------------------------+
//                   | AXI4-Lite        |------->| AXI4-Lite-to-APB4 Bridge|
//   m1_* (DMA)  --> | Interconnect     |        +------------+------------+
//                   +--------+---------+                     | APB4 (m_apb_*)
//                            | s0_*                          v
//                            v                    +-------------------------+
//                    (external memory controller) | APB4 Decoder &          |
//                                                 | Peripherals             |
//                                                 | GPIO/Timer/UART/SPI-WDT |
//                                                 +-------------------------+
//
// Top-level ports exposed:
//   - clk, rst_n
//   - AXI4-Lite master ports for CPU (m0_*) and DMA (m1_*)
//   - AXI4-Lite slave port to the optional memory controller (s0_*)
//   - No peripheral I/O pins: the register maps are internal. GPIO DATA/DIR
//     are stored registers, UART TX is looped back to RX and SPI TX to RX
//     inside apb4_uart / apb4_spi_wdt (see rtl/README.md, register maps).
//
// Synthesizable SystemVerilog.
//==============================================================================
module soc_top (
  input  logic        clk,
  input  logic        rst_n,

  // ---------------------------------------------------------------------------
  // Master 0 (CPU) AXI4-Lite interface
  // ---------------------------------------------------------------------------
  input  logic [31:0] m0_awaddr,
  input  logic [2:0]  m0_awprot,
  input  logic        m0_awvalid,
  output logic        m0_awready,
  input  logic [31:0] m0_wdata,
  input  logic [3:0]  m0_wstrb,
  input  logic        m0_wvalid,
  output logic        m0_wready,
  output logic [1:0]  m0_bresp,
  output logic        m0_bvalid,
  input  logic        m0_bready,
  input  logic [31:0] m0_araddr,
  input  logic [2:0]  m0_arprot,
  input  logic        m0_arvalid,
  output logic        m0_arready,
  output logic [31:0] m0_rdata,
  output logic [1:0]  m0_rresp,
  output logic        m0_rvalid,
  input  logic        m0_rready,

  // ---------------------------------------------------------------------------
  // Master 1 (DMA) AXI4-Lite interface
  // ---------------------------------------------------------------------------
  input  logic [31:0] m1_awaddr,
  input  logic [2:0]  m1_awprot,
  input  logic        m1_awvalid,
  output logic        m1_awready,
  input  logic [31:0] m1_wdata,
  input  logic [3:0]  m1_wstrb,
  input  logic        m1_wvalid,
  output logic        m1_wready,
  output logic [1:0]  m1_bresp,
  output logic        m1_bvalid,
  input  logic        m1_bready,
  input  logic [31:0] m1_araddr,
  input  logic [2:0]  m1_arprot,
  input  logic        m1_arvalid,
  output logic        m1_arready,
  output logic [31:0] m1_rdata,
  output logic [1:0]  m1_rresp,
  output logic        m1_rvalid,
  input  logic        m1_rready,

  // ---------------------------------------------------------------------------
  // Slave 0: optional memory controller AXI4-Lite interface
  // ---------------------------------------------------------------------------
  output logic [31:0] s0_awaddr,
  output logic [2:0]  s0_awprot,
  output logic        s0_awvalid,
  input  logic        s0_awready,
  output logic [31:0] s0_wdata,
  output logic [3:0]  s0_wstrb,
  output logic        s0_wvalid,
  input  logic        s0_wready,
  input  logic [1:0]  s0_bresp,
  input  logic        s0_bvalid,
  output logic        s0_bready,
  output logic [31:0] s0_araddr,
  output logic [2:0]  s0_arprot,
  output logic        s0_arvalid,
  input  logic        s0_arready,
  input  logic [31:0] s0_rdata,
  input  logic [1:0]  s0_rresp,
  input  logic        s0_rvalid,
  output logic        s0_rready
);

  // ---------------------------------------------------------------------------
  // Internal S1 AXI4-Lite: interconnect -> bridge
  // ---------------------------------------------------------------------------
  logic [31:0] s1_awaddr;
  logic [2:0]  s1_awprot;
  logic        s1_awvalid, s1_awready;
  logic [31:0] s1_wdata;
  logic [3:0]  s1_wstrb;
  logic        s1_wvalid, s1_wready;
  logic [1:0]  s1_bresp;
  logic        s1_bvalid, s1_bready;
  logic [31:0] s1_araddr;
  logic [2:0]  s1_arprot;
  logic        s1_arvalid, s1_arready;
  logic [31:0] s1_rdata;
  logic [1:0]  s1_rresp;
  logic        s1_rvalid, s1_rready;

  // ---------------------------------------------------------------------------
  // Internal APB4 bus: bridge -> APB4 decoder & peripherals
  // ---------------------------------------------------------------------------
  logic [31:0] apb_paddr;
  logic        apb_pwrite;
  logic        apb_psel;
  logic        apb_penable;
  logic [31:0] apb_pwdata;
  logic [3:0]  apb_pstrb;
  logic [2:0]  apb_pprot;
  logic [31:0] apb_prdata;
  logic        apb_pready;
  logic        apb_pslverr;

  logic        bridge_timeout;

  // ---------------------------------------------------------------------------
  // 1. AXI4-Lite Interconnect
  // ---------------------------------------------------------------------------
  axi4lite_interconnect u_interconnect (
    .clk         (clk),
    .rst_n       (rst_n),

    .m0_awaddr   (m0_awaddr),
    .m0_awprot   (m0_awprot),
    .m0_awvalid  (m0_awvalid),
    .m0_awready  (m0_awready),
    .m0_wdata    (m0_wdata),
    .m0_wstrb    (m0_wstrb),
    .m0_wvalid   (m0_wvalid),
    .m0_wready   (m0_wready),
    .m0_bresp    (m0_bresp),
    .m0_bvalid   (m0_bvalid),
    .m0_bready   (m0_bready),
    .m0_araddr   (m0_araddr),
    .m0_arprot   (m0_arprot),
    .m0_arvalid  (m0_arvalid),
    .m0_arready  (m0_arready),
    .m0_rdata    (m0_rdata),
    .m0_rresp    (m0_rresp),
    .m0_rvalid   (m0_rvalid),
    .m0_rready   (m0_rready),

    .m1_awaddr   (m1_awaddr),
    .m1_awprot   (m1_awprot),
    .m1_awvalid  (m1_awvalid),
    .m1_awready  (m1_awready),
    .m1_wdata    (m1_wdata),
    .m1_wstrb    (m1_wstrb),
    .m1_wvalid   (m1_wvalid),
    .m1_wready   (m1_wready),
    .m1_bresp    (m1_bresp),
    .m1_bvalid   (m1_bvalid),
    .m1_bready   (m1_bready),
    .m1_araddr   (m1_araddr),
    .m1_arprot   (m1_arprot),
    .m1_arvalid  (m1_arvalid),
    .m1_arready  (m1_arready),
    .m1_rdata    (m1_rdata),
    .m1_rresp    (m1_rresp),
    .m1_rvalid   (m1_rvalid),
    .m1_rready   (m1_rready),

    .s0_awaddr   (s0_awaddr),
    .s0_awprot   (s0_awprot),
    .s0_awvalid  (s0_awvalid),
    .s0_awready  (s0_awready),
    .s0_wdata    (s0_wdata),
    .s0_wstrb    (s0_wstrb),
    .s0_wvalid   (s0_wvalid),
    .s0_wready   (s0_wready),
    .s0_bresp    (s0_bresp),
    .s0_bvalid   (s0_bvalid),
    .s0_bready   (s0_bready),
    .s0_araddr   (s0_araddr),
    .s0_arprot   (s0_arprot),
    .s0_arvalid  (s0_arvalid),
    .s0_arready  (s0_arready),
    .s0_rdata    (s0_rdata),
    .s0_rresp    (s0_rresp),
    .s0_rvalid   (s0_rvalid),
    .s0_rready   (s0_rready),

    .s1_awaddr   (s1_awaddr),
    .s1_awprot   (s1_awprot),
    .s1_awvalid  (s1_awvalid),
    .s1_awready  (s1_awready),
    .s1_wdata    (s1_wdata),
    .s1_wstrb    (s1_wstrb),
    .s1_wvalid   (s1_wvalid),
    .s1_wready   (s1_wready),
    .s1_bresp    (s1_bresp),
    .s1_bvalid   (s1_bvalid),
    .s1_bready   (s1_bready),
    .s1_araddr   (s1_araddr),
    .s1_arprot   (s1_arprot),
    .s1_arvalid  (s1_arvalid),
    .s1_arready  (s1_arready),
    .s1_rdata    (s1_rdata),
    .s1_rresp    (s1_rresp),
    .s1_rvalid   (s1_rvalid),
    .s1_rready   (s1_rready)
  );

  // ---------------------------------------------------------------------------
  // 2. Enhanced AXI4-Lite-to-APB4 Bridge
  // ---------------------------------------------------------------------------
  axi4lite_to_apb4_bridge u_bridge (
    .clk             (clk),
    .rst_n           (rst_n),

    .s_axi_awaddr    (s1_awaddr),
    .s_axi_awprot    (s1_awprot),
    .s_axi_awvalid   (s1_awvalid),
    .s_axi_awready   (s1_awready),
    .s_axi_wdata     (s1_wdata),
    .s_axi_wstrb     (s1_wstrb),
    .s_axi_wvalid    (s1_wvalid),
    .s_axi_wready    (s1_wready),
    .s_axi_bresp     (s1_bresp),
    .s_axi_bvalid    (s1_bvalid),
    .s_axi_bready    (s1_bready),
    .s_axi_araddr    (s1_araddr),
    .s_axi_arprot    (s1_arprot),
    .s_axi_arvalid   (s1_arvalid),
    .s_axi_arready   (s1_arready),
    .s_axi_rdata     (s1_rdata),
    .s_axi_rresp     (s1_rresp),
    .s_axi_rvalid    (s1_rvalid),
    .s_axi_rready    (s1_rready),

    .m_apb_paddr     (apb_paddr),
    .m_apb_pwrite    (apb_pwrite),
    .m_apb_psel      (apb_psel),
    .m_apb_penable   (apb_penable),
    .m_apb_pwdata    (apb_pwdata),
    .m_apb_pstrb     (apb_pstrb),
    .m_apb_pprot     (apb_pprot),
    .m_apb_pready    (apb_pready),
    .m_apb_prdata    (apb_prdata),
    .m_apb_pslverr   (apb_pslverr),

    .timeout_flag_o  (bridge_timeout)
  );

  // ---------------------------------------------------------------------------
  // 3. APB4 Decoder & Peripheral Subsystem
  // ---------------------------------------------------------------------------
  apb4_decoder_peripherals u_apb_subsystem (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_apb_paddr   (apb_paddr),
    .s_apb_pwrite  (apb_pwrite),
    .s_apb_psel    (apb_psel),
    .s_apb_penable (apb_penable),
    .s_apb_pwdata  (apb_pwdata),
    .s_apb_pstrb   (apb_pstrb),
    .s_apb_pprot   (apb_pprot),
    .s_apb_prdata  (apb_prdata),
    .s_apb_pready  (apb_pready),
    .s_apb_pslverr (apb_pslverr)
  );

  // Reserved for future status/debug (e.g. route to a status register / pin)
  logic unused_timeout;
  assign unused_timeout = bridge_timeout;

endmodule : soc_top
