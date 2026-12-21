//==============================================================================
// File        : axi4lite_interconnect.sv
// Block       : AXI4-Lite Interconnect (standalone block-level DUT)
// Function    : Connects two AXI4-Lite masters:
//                 M0 = CPU (Master 0), M1 = DMA (Master 1)
//               to two AXI4-Lite slaves:
//                 S0 = optional memory controller / AXI4-Lite peripheral
//                 S1 = AXI4-Lite-to-APB4 Bridge
//
// Architecture (from LLD):
//   Master interfaces -> Round-Robin Arbiter -> AW/W/AR request muxes ->
//   Address Decoder (range match) -> Slave routing -> Slave interfaces ->
//   Response routing (B, R) -> requesting master
//
// Implementation decisions (where the LLD is silent):
//   * One transaction is processed at a time (per the LLD summary).
//   * A master requests when any of AWVALID / WVALID / ARVALID is high.
//     If a granted master presents ARVALID together with write channels, the
//     read is served first; pending write channels are arbitrated afterwards.
//   * AW and W are accepted independently (AW-before-W, W-before-AW, same
//     cycle) into capture registers before being forwarded to the slave.
//   * A write to an unmapped address still accepts AW+W from the master, then
//     returns BRESP=DECERR without touching any slave. A read to an unmapped
//     address returns RDATA=0, RRESP=DECERR.
//   * The Round-Robin pointer rotates after each completed transaction.
//
// Address map (default, see soc_map_pkg):
//   S0 : 0x0000_0000 - 0x0FFF_FFFF
//   S1 : 0x4000_0000 - 0x4000_3FFF  (APB peripheral window through the bridge)
//   Other addresses -> DECERR response to the requesting master, no slave.
//
// Synthesizable SystemVerilog (single clock, active-low async reset).
//==============================================================================
module axi4lite_interconnect #(
  parameter logic [31:0] S0_BASE = soc_map_pkg::S0_BASE,
  parameter logic [31:0] S0_SIZE = soc_map_pkg::S0_SIZE,
  parameter logic [31:0] S1_BASE = soc_map_pkg::S1_BASE,
  parameter logic [31:0] S1_SIZE = soc_map_pkg::S1_SIZE
)(
  input  logic        clk,
  input  logic        rst_n,

  // Master 0 (CPU) interface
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

  // Master 1 (DMA) interface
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

  // Slave 0 interface (optional memory controller)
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
  output logic        s0_rready,

  // Slave 1 interface (AXI4-Lite-to-APB4 Bridge)
  output logic [31:0] s1_awaddr,
  output logic [2:0]  s1_awprot,
  output logic        s1_awvalid,
  input  logic        s1_awready,
  output logic [31:0] s1_wdata,
  output logic [3:0]  s1_wstrb,
  output logic        s1_wvalid,
  input  logic        s1_wready,
  input  logic [1:0]  s1_bresp,
  input  logic        s1_bvalid,
  output logic        s1_bready,
  output logic [31:0] s1_araddr,
  output logic [2:0]  s1_arprot,
  output logic        s1_arvalid,
  input  logic        s1_arready,
  input  logic [31:0] s1_rdata,
  input  logic [1:0]  s1_rresp,
  input  logic        s1_rvalid,
  output logic        s1_rready
);

  // ---------------------------------------------------------------------------
  // FSM states
  // ---------------------------------------------------------------------------
  typedef enum logic [3:0] {
    ST_IDLE      = 4'd0,
    ST_WR_ACCEPT = 4'd1,
    ST_WR_S0     = 4'd2,
    ST_WR_S1     = 4'd3,
    ST_WR_DECERR = 4'd4,
    ST_RD_ACCEPT = 4'd5,
    ST_RD_S0     = 4'd6,
    ST_RD_S1     = 4'd7,
    ST_RD_DECERR = 4'd8
  } state_t;

  state_t state_q, state_d;

  // Owner master: 0 = M0 (CPU), 1 = M1 (DMA)
  logic owner_q;

  // ---------------------------------------------------------------------------
  // Request qualification and Round-Robin arbitration
  // ---------------------------------------------------------------------------
  logic       m0_req, m1_req;
  logic [1:0] live_req, arb_req, arb_gnt;
  logic       arb_advance;

  assign m0_req   = m0_awvalid | m0_wvalid | m0_arvalid;
  assign m1_req   = m1_awvalid | m1_wvalid | m1_arvalid;
  assign live_req = {m1_req, m0_req};

  // During an active transaction, freeze the arbiter on the owning master
  // (one-hot request = owner) so the grant stays stable.
  assign arb_req = (state_q == ST_IDLE) ? live_req
                                         : (owner_q ? 2'b10 : 2'b01);

  axi_rr_arbiter #(
    .N (2)
  ) u_arbiter (
    .clk       (clk),
    .rst_n     (rst_n),
    .req_i     (arb_req),
    .advance_i (arb_advance),
    .gnt_o     (arb_gnt)
  );

  // ---------------------------------------------------------------------------
  // Master-side selected signals (owner_q)
  // ---------------------------------------------------------------------------
  logic        owner_awvalid, owner_wvalid, owner_arvalid;
  logic        owner_bready, owner_rready;
  logic [31:0] owner_awaddr, owner_wdata, owner_araddr;
  logic [2:0]  owner_awprot, owner_arprot;
  logic [3:0]  owner_wstrb;

  assign owner_awvalid = owner_q ? m1_awvalid : m0_awvalid;
  assign owner_wvalid  = owner_q ? m1_wvalid  : m0_wvalid;
  assign owner_arvalid = owner_q ? m1_arvalid : m0_arvalid;
  assign owner_bready  = owner_q ? m1_bready  : m0_bready;
  assign owner_rready  = owner_q ? m1_rready  : m0_rready;
  assign owner_awaddr  = owner_q ? m1_awaddr  : m0_awaddr;
  assign owner_awprot  = owner_q ? m1_awprot  : m0_awprot;
  assign owner_wdata   = owner_q ? m1_wdata   : m0_wdata;
  assign owner_wstrb   = owner_q ? m1_wstrb   : m0_wstrb;
  assign owner_araddr  = owner_q ? m1_araddr  : m0_araddr;
  assign owner_arprot  = owner_q ? m1_arprot  : m0_arprot;

  // ---------------------------------------------------------------------------
  // Capture registers and progress flags
  // ---------------------------------------------------------------------------
  logic        aw_done_q, w_done_q;      // master-side capture done
  logic [31:0] awaddr_q, wdata_q;
  logic [2:0]  awprot_q;
  logic [3:0]  wstrb_q;

  logic        s_aw_done_q, s_w_done_q;  // slave-side AW/W accepted
  logic        s_ar_done_q;              // slave-side AR accepted

  logic [31:0] araddr_q;
  logic [2:0]  arprot_q;

  // Handshake and effective-address helper wires
  logic        wr_aw_hs, wr_w_hs, aw_done_next, w_done_next;
  logic [31:0] awaddr_eff, araddr_eff;
  logic        aw_hit_s0, aw_hit_s1, aw_unmapped;
  logic        ar_hit_s0, ar_hit_s1, ar_unmapped;
  logic        s_aw_hs, s_w_hs, s_ar_hs;

  assign wr_aw_hs     = (state_q == ST_WR_ACCEPT) & owner_awvalid & ~aw_done_q;
  assign wr_w_hs      = (state_q == ST_WR_ACCEPT) & owner_wvalid  & ~w_done_q;
  assign aw_done_next = aw_done_q | wr_aw_hs;
  assign w_done_next  = w_done_q  | wr_w_hs;

  assign awaddr_eff = (state_q == ST_WR_ACCEPT)
                      ? (aw_done_q ? awaddr_q : owner_awaddr)
                      : awaddr_q;
  assign araddr_eff = (state_q == ST_RD_ACCEPT) ? owner_araddr : araddr_q;

  assign s_aw_hs = ((state_q == ST_WR_S0) & ~s_aw_done_q & s0_awready) |
                   ((state_q == ST_WR_S1) & ~s_aw_done_q & s1_awready);
  assign s_w_hs  = ((state_q == ST_WR_S0) & ~s_w_done_q  & s0_wready) |
                   ((state_q == ST_WR_S1) & ~s_w_done_q  & s1_wready);
  assign s_ar_hs = ((state_q == ST_RD_S0) & ~s_ar_done_q & s0_arready) |
                   ((state_q == ST_RD_S1) & ~s_ar_done_q & s1_arready);

  // ---------------------------------------------------------------------------
  // Address decoders (AW and AR decoded independently)
  // ---------------------------------------------------------------------------
  axi_lite_addr_decoder #(
    .S0_BASE (S0_BASE), .S0_SIZE (S0_SIZE),
    .S1_BASE (S1_BASE), .S1_SIZE (S1_SIZE)
  ) u_dec_aw (
    .addr_i     (awaddr_eff),
    .hit_s0_o   (aw_hit_s0),
    .hit_s1_o   (aw_hit_s1),
    .unmapped_o (aw_unmapped)
  );

  axi_lite_addr_decoder #(
    .S0_BASE (S0_BASE), .S0_SIZE (S0_SIZE),
    .S1_BASE (S1_BASE), .S1_SIZE (S1_SIZE)
  ) u_dec_ar (
    .addr_i     (araddr_eff),
    .hit_s0_o   (ar_hit_s0),
    .hit_s1_o   (ar_hit_s1),
    .unmapped_o (ar_unmapped)
  );

  // ---------------------------------------------------------------------------
  // Output routing and next-state logic
  // ---------------------------------------------------------------------------
  always_comb begin
    // Defaults: slaves idle, masters see no response
    state_d     = state_q;
    arb_advance = 1'b0;

    m0_awready = 1'b0; m0_wready = 1'b0;
    m0_bresp   = axi4lite_pkg::AXI_RESP_OKAY;
    m0_bvalid  = 1'b0;
    m0_arready = 1'b0;
    m0_rdata   = 32'h0000_0000;
    m0_rresp   = axi4lite_pkg::AXI_RESP_OKAY;
    m0_rvalid  = 1'b0;

    m1_awready = 1'b0; m1_wready = 1'b0;
    m1_bresp   = axi4lite_pkg::AXI_RESP_OKAY;
    m1_bvalid  = 1'b0;
    m1_arready = 1'b0;
    m1_rdata   = 32'h0000_0000;
    m1_rresp   = axi4lite_pkg::AXI_RESP_OKAY;
    m1_rvalid  = 1'b0;

    s0_awaddr  = awaddr_q; s0_awprot = awprot_q; s0_awvalid = 1'b0;
    s0_wdata   = wdata_q;  s0_wstrb  = wstrb_q;  s0_wvalid  = 1'b0;
    s0_bready  = 1'b0;
    s0_araddr  = araddr_q; s0_arprot = arprot_q; s0_arvalid = 1'b0;
    s0_rready  = 1'b0;

    s1_awaddr  = awaddr_q; s1_awprot = awprot_q; s1_awvalid = 1'b0;
    s1_wdata   = wdata_q;  s1_wstrb  = wstrb_q;  s1_wvalid  = 1'b0;
    s1_bready  = 1'b0;
    s1_araddr  = araddr_q; s1_arprot = arprot_q; s1_arvalid = 1'b0;
    s1_rready  = 1'b0;

    case (state_q)
      // ----------------------------------------------------------------------
      ST_IDLE: begin
        if (|live_req) begin
          // Granted master has ARVALID? -> serve read first, otherwise write
          if ((arb_gnt[0] & m0_arvalid) | (arb_gnt[1] & m1_arvalid)) begin
            state_d = ST_RD_ACCEPT;
          end else begin
            state_d = ST_WR_ACCEPT;
          end
        end
      end

      // ----------------------------------------------------------------------
      // Accept AW and W independently from the owning master
      // ----------------------------------------------------------------------
      ST_WR_ACCEPT: begin
        if (!owner_q) begin
          m0_awready = ~aw_done_q;
          m0_wready  = ~w_done_q;
        end else begin
          m1_awready = ~aw_done_q;
          m1_wready  = ~w_done_q;
        end

        if (aw_done_next && w_done_next) begin
          if (aw_hit_s0)      state_d = ST_WR_S0;
          else if (aw_hit_s1) state_d = ST_WR_S1;
          else                state_d = ST_WR_DECERR;
        end
      end

      // ----------------------------------------------------------------------
      // Forward the write to Slave 0 and return B to the owning master
      // ----------------------------------------------------------------------
      ST_WR_S0: begin
        s0_awaddr  = awaddr_q;
        s0_awprot  = awprot_q;
        s0_awvalid = ~s_aw_done_q;
        s0_wdata   = wdata_q;
        s0_wstrb   = wstrb_q;
        s0_wvalid  = ~s_w_done_q;

        if (s_aw_done_q && s_w_done_q) begin
          s0_bready = owner_bready;
          if (!owner_q) begin
            m0_bvalid = s0_bvalid;
            m0_bresp  = s0_bresp;
          end else begin
            m1_bvalid = s0_bvalid;
            m1_bresp  = s0_bresp;
          end
          if (s0_bvalid && owner_bready) begin
            state_d     = ST_IDLE;
            arb_advance = 1'b1;
          end
        end
      end

      // ----------------------------------------------------------------------
      // Forward the write to Slave 1 (bridge) and return B to owning master
      // ----------------------------------------------------------------------
      ST_WR_S1: begin
        s1_awaddr  = awaddr_q;
        s1_awprot  = awprot_q;
        s1_awvalid = ~s_aw_done_q;
        s1_wdata   = wdata_q;
        s1_wstrb   = wstrb_q;
        s1_wvalid  = ~s_w_done_q;

        if (s_aw_done_q && s_w_done_q) begin
          s1_bready = owner_bready;
          if (!owner_q) begin
            m0_bvalid = s1_bvalid;
            m0_bresp  = s1_bresp;
          end else begin
            m1_bvalid = s1_bvalid;
            m1_bresp  = s1_bresp;
          end
          if (s1_bvalid && owner_bready) begin
            state_d     = ST_IDLE;
            arb_advance = 1'b1;
          end
        end
      end

      // ----------------------------------------------------------------------
      // Unmapped write address: no slave access, respond DECERR on B
      // ----------------------------------------------------------------------
      ST_WR_DECERR: begin
        if (!owner_q) begin
          m0_bvalid = 1'b1;
          m0_bresp  = axi4lite_pkg::AXI_RESP_DECERR;
        end else begin
          m1_bvalid = 1'b1;
          m1_bresp  = axi4lite_pkg::AXI_RESP_DECERR;
        end
        if (owner_bready) begin
          state_d     = ST_IDLE;
          arb_advance = 1'b1;
        end
      end

      // ----------------------------------------------------------------------
      // Accept AR from the owning master and decode destination
      // ----------------------------------------------------------------------
      ST_RD_ACCEPT: begin
        if (!owner_q) m0_arready = 1'b1;
        else          m1_arready = 1'b1;

        if (owner_arvalid) begin
          if (ar_hit_s0)      state_d = ST_RD_S0;
          else if (ar_hit_s1) state_d = ST_RD_S1;
          else                state_d = ST_RD_DECERR;
        end
      end

      // ----------------------------------------------------------------------
      // Forward the read to Slave 0 and return R to the owning master
      // ----------------------------------------------------------------------
      ST_RD_S0: begin
        s0_araddr  = araddr_q;
        s0_arprot  = arprot_q;
        s0_arvalid = ~s_ar_done_q;

        if (s_ar_done_q) begin
          s0_rready = owner_rready;
          if (!owner_q) begin
            m0_rvalid = s0_rvalid;
            m0_rdata  = s0_rdata;
            m0_rresp  = s0_rresp;
          end else begin
            m1_rvalid = s0_rvalid;
            m1_rdata  = s0_rdata;
            m1_rresp  = s0_rresp;
          end
          if (s0_rvalid && owner_rready) begin
            state_d     = ST_IDLE;
            arb_advance = 1'b1;
          end
        end
      end

      // ----------------------------------------------------------------------
      // Forward the read to Slave 1 (bridge) and return R to owning master
      // ----------------------------------------------------------------------
      ST_RD_S1: begin
        s1_araddr  = araddr_q;
        s1_arprot  = arprot_q;
        s1_arvalid = ~s_ar_done_q;

        if (s_ar_done_q) begin
          s1_rready = owner_rready;
          if (!owner_q) begin
            m0_rvalid = s1_rvalid;
            m0_rdata  = s1_rdata;
            m0_rresp  = s1_rresp;
          end else begin
            m1_rvalid = s1_rvalid;
            m1_rdata  = s1_rdata;
            m1_rresp  = s1_rresp;
          end
          if (s1_rvalid && owner_rready) begin
            state_d     = ST_IDLE;
            arb_advance = 1'b1;
          end
        end
      end

      // ----------------------------------------------------------------------
      // Unmapped read address: no slave access, respond DECERR on R
      // ----------------------------------------------------------------------
      ST_RD_DECERR: begin
        if (!owner_q) begin
          m0_rvalid = 1'b1;
          m0_rdata  = 32'h0000_0000;
          m0_rresp  = axi4lite_pkg::AXI_RESP_DECERR;
        end else begin
          m1_rvalid = 1'b1;
          m1_rdata  = 32'h0000_0000;
          m1_rresp  = axi4lite_pkg::AXI_RESP_DECERR;
        end
        if (owner_rready) begin
          state_d     = ST_IDLE;
          arb_advance = 1'b1;
        end
      end

      default: state_d = ST_IDLE;
    endcase
  end

  // ---------------------------------------------------------------------------
  // Sequential logic: state, owner, capture registers, progress flags
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state_q     <= ST_IDLE;
      owner_q     <= 1'b0;
      aw_done_q   <= 1'b0;
      w_done_q    <= 1'b0;
      s_aw_done_q <= 1'b0;
      s_w_done_q  <= 1'b0;
      s_ar_done_q <= 1'b0;
      awaddr_q    <= 32'h0000_0000;
      awprot_q    <= 3'b000;
      wdata_q     <= 32'h0000_0000;
      wstrb_q     <= 4'h0;
      araddr_q    <= 32'h0000_0000;
      arprot_q    <= 3'b000;
    end else begin
      state_q <= state_d;

      // Start of a new transaction: latch owner and clear all progress flags
      if ((state_q == ST_IDLE) && (state_d != ST_IDLE)) begin
        owner_q     <= arb_gnt[1];
        aw_done_q   <= 1'b0;
        w_done_q    <= 1'b0;
        s_aw_done_q <= 1'b0;
        s_w_done_q  <= 1'b0;
        s_ar_done_q <= 1'b0;
      end

      // Master-side AW / W capture (independent handshakes)
      if (state_q == ST_WR_ACCEPT) begin
        if (wr_aw_hs) begin
          aw_done_q <= 1'b1;
          awaddr_q  <= owner_awaddr;
          awprot_q  <= owner_awprot;
        end
        if (wr_w_hs) begin
          w_done_q <= 1'b1;
          wdata_q  <= owner_wdata;
          wstrb_q  <= owner_wstrb;
        end
      end

      // Slave-side AW / W handshake tracking
      if ((state_q == ST_WR_S0) || (state_q == ST_WR_S1)) begin
        if (s_aw_hs) s_aw_done_q <= 1'b1;
        if (s_w_hs)  s_w_done_q  <= 1'b1;
      end

      // Master-side AR capture
      if ((state_q == ST_RD_ACCEPT) && owner_arvalid) begin
        araddr_q <= owner_araddr;
        arprot_q <= owner_arprot;
      end

      // Slave-side AR handshake tracking
      if ((state_q == ST_RD_S0) || (state_q == ST_RD_S1)) begin
        if (s_ar_hs) s_ar_done_q <= 1'b1;
      end
    end
  end

  // Unmapped flags are only consumed by the FSM transition logic via the
  // decoders' hit signals; keep the flags referenced for completeness.
  logic unused_unmapped;
  assign unused_unmapped = &{1'b0, aw_unmapped, ar_unmapped};

endmodule : axi4lite_interconnect
