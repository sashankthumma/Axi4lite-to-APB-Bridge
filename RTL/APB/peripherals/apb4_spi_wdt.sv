//==============================================================================
// File        : apb4_spi_wdt.sv
// Block       : APB4 Peripheral - SPI / Watchdog (APB4 Slave 3)
// Base addr   : 0x4000_3000 - 0x4000_3FFF
// Function    : Combined SPI master (8-bit transfers) and watchdog timer.
//
// Register map (register map was not specified in the LLD; defined here):
//   0x000 SPI_CTRL    R/W  [0] EN, [1] START (write-1 trigger, self-clearing)
//   0x004 SPI_CLKDIV  R/W  [31:0] clock divider (clk cycles per bit, 0->1)
//   0x008 SPI_TXDATA  R/W  [7:0] transmit byte
//   0x00C SPI_STATUS  R    [0] BUSY, [1] DONE (sticky; cleared on next START)
//   0x010 SPI_RXDATA  R    [7:0] received byte (internal MOSI->MISO loopback)
//   0x020 WDT_CTRL    R/W  [0] EN                              (reset 0)
//   0x024 WDT_LOAD    R/W  [31:0] watchdog reload value; a write also
//                                 reloads WDT_COUNT with the merged value
//   0x028 WDT_COUNT   R    [31:0] current down-counter value
//   0x02C WDT_STATUS  R/W1C [0] TIMEOUT (sticky, W1C)          (reset 0)
//   Other offsets in the 4 KB block: read 0, writes ignored, PSLVERR=0.
//
// Behaviour:
//   * SPI: writing SPI_CTRL with EN=1 and START=1 while not busy starts an
//     8-bit transfer; the bit period is SPI_CLKDIV clk cycles (0 treated as 1).
//     Clock ticks are generated as clock enables (no derived clocks). After 8
//     bits, SPI_STATUS.DONE=1 and SPI_RXDATA holds the transmitted byte
//     (internal loopback, as no external SPI pins are defined in the docs).
//   * WDT: when WDT_CTRL.EN=1 the counter decrements every clock. When it hits
//     zero, WDT_STATUS.TIMEOUT is set and EN is auto-cleared. Writing
//     WDT_LOAD reloads the counter; writing 1 to WDT_STATUS[0] clears TIMEOUT.
//   * APB access is zero-wait-state: PREADY=1, PSLVERR=0 always. PPROT is
//     accepted but not enforced.
// Synthesizable SystemVerilog (single clock, active-low async reset).
//==============================================================================
module apb4_spi_wdt (
  input  logic        clk,
  input  logic        rst_n,

  // APB4 slave interface
  input  logic        psel_i,
  input  logic        penable_i,
  input  logic        pwrite_i,
  input  logic [31:0] paddr_i,
  input  logic [31:0] pwdata_i,
  input  logic [3:0]  pstrb_i,
  input  logic [2:0]  pprot_i,
  output logic [31:0] prdata_o,
  output logic        pready_o,
  output logic        pslverr_o
);

  localparam logic [11:0] ADDR_SPI_CTRL   = 12'h000;
  localparam logic [11:0] ADDR_SPI_CLKDIV = 12'h004;
  localparam logic [11:0] ADDR_SPI_TXDATA = 12'h008;
  localparam logic [11:0] ADDR_SPI_STATUS = 12'h00C;
  localparam logic [11:0] ADDR_SPI_RXDATA = 12'h010;
  localparam logic [11:0] ADDR_WDT_CTRL   = 12'h020;
  localparam logic [11:0] ADDR_WDT_LOAD   = 12'h024;
  localparam logic [11:0] ADDR_WDT_COUNT  = 12'h028;
  localparam logic [11:0] ADDR_WDT_STATUS = 12'h02C;

  // ---------------------------------------------------------------------------
  // SPI registers and engine
  // ---------------------------------------------------------------------------
  logic [31:0] spi_ctrl_q;
  logic [31:0] spi_clkdiv_q;
  logic [7:0]  spi_txdata_q;
  logic [7:0]  spi_rxdata_q;
  logic        spi_busy_q;
  logic        spi_done_q;
  logic [7:0]  spi_shift_q;
  logic [3:0]  spi_bits_q;
  logic [31:0] spi_div_cnt_q;

  // ---------------------------------------------------------------------------
  // Watchdog registers and counter
  // ---------------------------------------------------------------------------
  logic [31:0] wdt_ctrl_q;
  logic [31:0] wdt_load_q;
  logic [31:0] wdt_count_q;
  logic        wdt_timeout_q;

  logic        apb_wr, spi_start;
  logic [31:0] spi_div_max;
  logic [31:0] merged_load; // WDT_LOAD value after byte-strobe merge

  assign apb_wr     = psel_i & penable_i & pwrite_i;
  assign spi_start  = apb_wr & (paddr_i[11:0] == ADDR_SPI_CTRL) &
                      pstrb_i[0] & pwdata_i[0] & pwdata_i[1] & ~spi_busy_q;
  assign spi_div_max = (spi_clkdiv_q == 32'h0000_0000) ? 32'h0000_0000
                                                      : (spi_clkdiv_q - 32'd1);

  // Byte-strobe merge for the WDT_LOAD reload value
  always_comb begin
    merged_load = wdt_load_q;
    if (pstrb_i[0]) merged_load[7:0]   = pwdata_i[7:0];
    if (pstrb_i[1]) merged_load[15:8]  = pwdata_i[15:8];
    if (pstrb_i[2]) merged_load[23:16] = pwdata_i[23:16];
    if (pstrb_i[3]) merged_load[31:24] = pwdata_i[31:24];
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      spi_ctrl_q    <= 32'h0000_0000;
      spi_clkdiv_q  <= 32'h0000_0000;
      spi_txdata_q  <= 8'h00;
      spi_rxdata_q  <= 8'h00;
      spi_busy_q    <= 1'b0;
      spi_done_q    <= 1'b0;
      spi_shift_q   <= 8'h00;
      spi_bits_q    <= 4'd0;
      spi_div_cnt_q <= 32'h0000_0000;
      wdt_ctrl_q    <= 32'h0000_0000;
      wdt_load_q    <= 32'h0000_0000;
      wdt_count_q   <= 32'h0000_0000;
      wdt_timeout_q <= 1'b0;
    end else begin
      // ---- SPI engine: shift one bit per divider tick -----------------------
      if (spi_busy_q) begin
        if (spi_div_cnt_q >= spi_div_max) begin
          spi_div_cnt_q <= 32'h0000_0000;
          spi_shift_q   <= {spi_shift_q[6:0], 1'b0};
          if (spi_bits_q == 4'd1) begin
            spi_busy_q  <= 1'b0;
            spi_bits_q  <= 4'd0;
            spi_done_q  <= 1'b1;
            spi_rxdata_q <= spi_txdata_q; // internal loopback
          end else begin
            spi_bits_q <= spi_bits_q - 4'd1;
          end
        end else begin
          spi_div_cnt_q <= spi_div_cnt_q + 32'd1;
        end
      end

      // ---- Watchdog down-counter --------------------------------------------
      if (wdt_ctrl_q[0]) begin
        if (wdt_count_q <= 32'd1) begin
          wdt_count_q    <= 32'h0000_0000;
          wdt_timeout_q  <= 1'b1;
          wdt_ctrl_q[0]  <= 1'b0;       // auto-disable on timeout
        end else begin
          wdt_count_q <= wdt_count_q - 32'd1;
        end
      end

      // ---- APB register writes (override engine on same cycle) --------------
      if (apb_wr) begin
        case (paddr_i[11:0])
          ADDR_SPI_CTRL: begin
            if (pstrb_i[0]) begin
              spi_ctrl_q[7:0] <= pwdata_i[7:0];
              spi_ctrl_q[1]   <= 1'b0;  // START is self-clearing
            end
            if (pstrb_i[1]) spi_ctrl_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) spi_ctrl_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) spi_ctrl_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_SPI_CLKDIV: begin
            if (pstrb_i[0]) spi_clkdiv_q[7:0]   <= pwdata_i[7:0];
            if (pstrb_i[1]) spi_clkdiv_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) spi_clkdiv_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) spi_clkdiv_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_SPI_TXDATA: begin
            if (pstrb_i[0]) spi_txdata_q <= pwdata_i[7:0];
          end
          ADDR_WDT_CTRL: begin
            if (pstrb_i[0]) wdt_ctrl_q[7:0]   <= pwdata_i[7:0];
            if (pstrb_i[1]) wdt_ctrl_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) wdt_ctrl_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) wdt_ctrl_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_WDT_LOAD: begin
            wdt_load_q  <= merged_load;
            wdt_count_q <= merged_load;   // write also reloads the counter
          end
          ADDR_WDT_STATUS: begin
            if (pstrb_i[0] && pwdata_i[0]) wdt_timeout_q <= 1'b0; // W1C
          end
          default: ; // read-only / undefined offsets: writes ignored
        endcase
      end

      // SPI transfer start (after register writes so TXDATA can be updated first)
      if (spi_start) begin
        spi_busy_q    <= 1'b1;
        spi_done_q    <= 1'b0;
        spi_bits_q    <= 4'd8;
        spi_div_cnt_q <= 32'h0000_0000;
        spi_shift_q   <= spi_txdata_q;
      end
    end
  end

  always_comb begin
    pready_o  = 1'b1;
    pslverr_o = 1'b0;
    case (paddr_i[11:0])
      ADDR_SPI_CTRL:   prdata_o = spi_ctrl_q;
      ADDR_SPI_CLKDIV: prdata_o = spi_clkdiv_q;
      ADDR_SPI_TXDATA: prdata_o = {24'h000000, spi_txdata_q};
      ADDR_SPI_STATUS: prdata_o = {30'h0000_0000, spi_done_q, spi_busy_q};
      ADDR_SPI_RXDATA: prdata_o = {24'h000000, spi_rxdata_q};
      ADDR_WDT_CTRL:   prdata_o = wdt_ctrl_q;
      ADDR_WDT_LOAD:   prdata_o = wdt_load_q;
      ADDR_WDT_COUNT:  prdata_o = wdt_count_q;
      ADDR_WDT_STATUS: prdata_o = {31'h0000_0000, wdt_timeout_q};
      default:         prdata_o = 32'h0000_0000;
    endcase
  end

  logic unused;
  assign unused = &{1'b0, pprot_i};

endmodule : apb4_spi_wdt
