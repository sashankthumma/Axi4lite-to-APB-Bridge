//==============================================================================
// File        : apb4_timer.sv
// Block       : APB4 Peripheral - Timer (APB4 Slave 1)
// Base addr   : 0x4000_1000 - 0x4000_1FFF
// Function    : Programmable 32-bit up-counter timer peripheral.
//
// Register map (register map was not specified in the LLD; defined here):
//   0x000 TIMER_CTRL   R/W   [0] EN, [1] AUTO_RELOAD        (reset 0)
//   0x004 TIMER_LOAD   R/W   [31:0] compare/period value    (reset 0)
//   0x008 TIMER_COUNT  R/W   [31:0] current counter value   (reset 0)
//   0x00C TIMER_STATUS R/W1C [0] MATCH (sticky, W1C)        (reset 0)
//   Other offsets in the 4 KB block: read 0, writes ignored, PSLVERR=0.
//
// Behaviour:
//   * When CTRL.EN=1, COUNTER increments every clock.
//   * When COUNTER >= LOAD: STATUS.MATCH is set.
//       - CTRL.AUTO_RELOAD=1 : COUNTER restarts from 0 (periodic, continues)
//       - CTRL.AUTO_RELOAD=0 : CTRL.EN is cleared (one-shot, counter holds)
//   * Writing TIMER_STATUS clears MATCH when bit0 is written with 1
//     (qualified by PSTRB[0]).
//   * Byte writes supported through PSTRB on all writable registers.
//   * Zero wait states: PREADY=1, PSLVERR=0 always. PPROT not enforced.
//   * If LOAD=0 and EN=1, MATCH is set immediately (counter >= LOAD).
// Synthesizable SystemVerilog (single clock, active-low async reset).
//==============================================================================
module apb4_timer (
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
  localparam logic [11:0] ADDR_LOAD   = 12'h004;
  localparam logic [11:0] ADDR_COUNT  = 12'h008;
  localparam logic [11:0] ADDR_STATUS = 12'h00C;

  logic [31:0] ctrl_q;
  logic [31:0] load_q;
  logic [31:0] count_q;
  logic [31:0] status_q;
  logic        apb_wr;

  assign apb_wr = psel_i & penable_i & pwrite_i;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctrl_q   <= 32'h0000_0000;
      load_q   <= 32'h0000_0000;
      count_q  <= 32'h0000_0000;
      status_q <= 32'h0000_0000;
    end else begin
      // ---- hardware counting (overridden below by APB writes if same cycle)
      if (ctrl_q[0]) begin
        if (count_q >= load_q) begin
          status_q[0] <= 1'b1;
          if (ctrl_q[1]) begin
            count_q <= 32'h0000_0000;     // auto reload: restart from 0
          end else begin
            ctrl_q[0] <= 1'b0;            // one-shot: stop
          end
        end else begin
          count_q <= count_q + 32'd1;
        end
      end

      // ---- APB register writes
      if (apb_wr) begin
        case (paddr_i[11:0])
          ADDR_CTRL: begin
            if (pstrb_i[0]) ctrl_q[7:0]   <= pwdata_i[7:0];
            if (pstrb_i[1]) ctrl_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) ctrl_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) ctrl_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_LOAD: begin
            if (pstrb_i[0]) load_q[7:0]   <= pwdata_i[7:0];
            if (pstrb_i[1]) load_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) load_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) load_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_COUNT: begin
            if (pstrb_i[0]) count_q[7:0]   <= pwdata_i[7:0];
            if (pstrb_i[1]) count_q[15:8]  <= pwdata_i[15:8];
            if (pstrb_i[2]) count_q[23:16] <= pwdata_i[23:16];
            if (pstrb_i[3]) count_q[31:24] <= pwdata_i[31:24];
          end
          ADDR_STATUS: begin
            // W1C: writing 1 to bit0 clears MATCH
            if (pstrb_i[0] && pwdata_i[0]) status_q[0] <= 1'b0;
          end
          default: ; // undefined offset: writes ignored
        endcase
      end
    end
  end

  always_comb begin
    pready_o  = 1'b1;
    pslverr_o = 1'b0;
    case (paddr_i[11:0])
      ADDR_CTRL:   prdata_o = ctrl_q;
      ADDR_LOAD:   prdata_o = load_q;
      ADDR_COUNT:  prdata_o = count_q;
      ADDR_STATUS: prdata_o = status_q;
      default:     prdata_o = 32'h0000_0000;
    endcase
  end

  logic unused;
  assign unused = &{1'b0, pprot_i};

endmodule : apb4_timer
