//==============================================================================
// File        : apb4_uart.sv
// Block       : APB4 Peripheral - UART (APB4 Slave 2)
// Base addr   : 0x4000_2000 - 0x4000_2FFF
// Function    : Serial transmitter/receiver with programmable baud divider.
//
// Register map (register map was not specified in the LLD; defined here):
//   0x000 UART_CTRL   R/W  [0] EN (transmitter enable)        (reset 0)
//   0x004 UART_BAUD   R/W  [31:0] baud divider (clk/bit)      (reset 0 -> 1)
//   0x008 UART_STATUS R    [0] TX_BUSY, [1] TX_DONE, [2] RX_VALID
//   0x00C UART_TXDATA W    [7:0] write transmit byte (starts TX)
//   0x010 UART_RXDATA R    [7:0] received byte (read clears RX_VALID)
//   Other offsets in the 4 KB block: read 0, writes ignored, PSLVERR=0.
//
// Behaviour:
//   * A TX frame is 1 start bit + 8 data bits (LSB first) + 1 stop bit, timed
//     by the baud divider: one bit per BAUD clock cycles (BAUD=0 treated as 1).
//     Baud ticks are generated as clock enables (no derived clocks).
//   * Writing TXDATA starts a transmission when CTRL.EN=1 and TX_BUSY=0;
//     writes while disabled or busy are ignored.
//   * When the frame completes, TX_DONE is set and the byte is looped back
//     internally to RXDATA with RX_VALID=1 (no external UART pins are defined
//     in the architecture documents, so internal loopback is used so the
//     register path can be verified end-to-end).
//   * TX_DONE is cleared when a new transmission starts. RX_VALID is cleared
//     when RXDATA is read by the APB master.
//   * APB access itself is zero-wait-state: PREADY=1, PSLVERR=0 always.
//     PPROT is accepted but not enforced.
// Synthesizable SystemVerilog (single clock, active-low async reset).
//==============================================================================
module apb4_uart (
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

  localparam logic [11:0] ADDR_CTRL   = 12'h000;
  localparam logic [11:0] ADDR_BAUD   = 12'h004;
  localparam logic [11:0] ADDR_STATUS = 12'h008;
  localparam logic [11:0] ADDR_TXDATA = 12'h00C;
  localparam logic [11:0] ADDR_RXDATA = 12'h010;

  // Register file
  logic [31:0] ctrl_q;
  logic [31:0] baud_q;
  logic [31:0] rx_data_q;

  // Status flags
  logic tx_busy_q, tx_done_q, rx_valid_q;

  // TX engine
  logic [9:0]  tx_shift_q;   // {stop, data[7:0], start}
  logic [7:0]  tx_byte_q;
  logic [3:0]  tx_bits_q;    // remaining bits (10..1)
  logic [31:0] baud_cnt_q;

  logic        apb_wr, apb_rd, tx_start;
  logic [31:0] baud_max;

  assign apb_wr   = psel_i & penable_i & pwrite_i;
  assign apb_rd   = psel_i & penable_i & ~pwrite_i;
  assign tx_start = apb_wr & (paddr_i[11:0] == ADDR_TXDATA) &
                    ctrl_q[0] & ~tx_busy_q;
  assign baud_max = (baud_q == 32'h0000_0000) ? 32'h0000_0000 : (baud_q - 32'd1);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctrl_q     <= 32'h0000_0000;
      baud_q     <= 32'h0000_0000;
      rx_data_q  <= 32'h0000_0000;
      tx_busy_q  <= 1'b0;
      tx_done_q  <= 1'b0;
      rx_valid_q <= 1'b0;
      tx_shift_q <= 10'h000;
      tx_byte_q  <= 8'h00;
      tx_bits_q  <= 4'd0;
      baud_cnt_q <= 32'h0000_0000;
    end else begin
      // 1) APB read side effect: reading RXDATA clears RX_VALID
      if (apb_rd && (paddr_i[11:0] == ADDR_RXDATA)) begin
        rx_valid_q <= 1'b0;
      end

      // 2) TX engine: shift one bit per baud tick (clock enable)
      if (tx_busy_q) begin
        if (baud_cnt_q >= baud_max) begin
          baud_cnt_q <= 32'h0000_0000;
          if (tx_bits_q == 4'd1) begin
            // Last bit sent: frame complete, internal loopback to RX
            tx_busy_q  <= 1'b0;
            tx_bits_q  <= 4'd0;
            tx_done_q  <= 1'b1;
            rx_data_q  <= {24'h000000, tx_byte_q};
            rx_valid_q <= 1'b1;
          end else begin
            tx_shift_q <= {1'b1, tx_shift_q[9:1]};
            tx_bits_q  <= tx_bits_q - 4'd1;
          end
        end else begin
          baud_cnt_q <= baud_cnt_q + 32'd1;
        end
      end

      // 3) APB register writes (override engine actions on same cycle)
      if (apb_wr) begin
        case (paddr_i[11:0])
          ADDR_CTRL: begin
            if (pstrb_i[0]) ctrl_q[7:0]   <= pwdata_i[7:0];
            if (pstrb_i[1]) ctrl_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) ctrl_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) ctrl_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_BAUD: begin
            if (pstrb_i[0]) baud_q[7:0]   <= pwdata_i[7:0];
            if (pstrb_i[1]) baud_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) baud_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) baud_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_TXDATA: begin
            if (tx_start) begin
              tx_busy_q  <= 1'b1;
              tx_done_q  <= 1'b0;
              tx_byte_q  <= pwdata_i[7:0];
              tx_shift_q <= {1'b1, pwdata_i[7:0], 1'b0};
              tx_bits_q  <= 4'd10;
              baud_cnt_q <= 32'h0000_0000;
            end
          end
          default: ; // STATUS/RXDATA are not writable; undefined offsets ignored
        endcase
      end
    end
  end

  always_comb begin
    pready_o  = 1'b1;
    pslverr_o = 1'b0;
    case (paddr_i[11:0])
      ADDR_CTRL:   prdata_o = ctrl_q;
      ADDR_BAUD:   prdata_o = baud_q;
      ADDR_STATUS: prdata_o = {29'h0000_0000, rx_valid_q, tx_done_q, tx_busy_q};
      ADDR_RXDATA: prdata_o = rx_data_q;
      default:     prdata_o = 32'h0000_0000;
    endcase
  end

  logic unused;
  assign unused = &{1'b0, pprot_i};

endmodule : apb4_uart
