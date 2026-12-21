//==============================================================================
// File        : apb4_gpio.sv
// Block       : APB4 Peripheral - GPIO (APB4 Slave 0)
// Base addr   : 0x4000_0000 - 0x4000_0FFF
// Function    : General-purpose digital input/output peripheral.
//
// Register map (register map was not specified in the LLD; defined here):
//   0x000 GPIO_DATA  R/W  [31:0] output data register        (reset 0x0000_0000)
//   0x004 GPIO_DIR   R/W  [31:0] direction: 1=output, 0=input (reset 0x0000_0000)
//   Other offsets in the 4 KB block: read 0, writes ignored, PSLVERR=0.
//
// Behaviour:
//   * Byte writes are supported through PSTRB (per-byte write enable).
//   * APB access is zero-wait-state: PREADY=1, PSLVERR=0 always.
//   * PPROT is accepted but not enforced.
//   * No external GPIO pins are defined in the architecture documents, so
//     GPIO_DIR is a plain readable/writable register and GPIO_DATA reads back
//     the last value written (a loopback style register model).
// Synthesizable SystemVerilog (single clock, active-low async reset).
//==============================================================================
module apb4_gpio (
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

  localparam logic [11:0] ADDR_DATA = 12'h000;
  localparam logic [11:0] ADDR_DIR  = 12'h004;

  logic [31:0] data_q, dir_q;
  logic        apb_wr;

  // Zero wait states: write commits during the first ACCESS cycle
  assign apb_wr = psel_i & penable_i & pwrite_i;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      data_q <= 32'h0000_0000;
      dir_q  <= 32'h0000_0000;
    end else if (apb_wr) begin
      case (paddr_i[11:0])
        ADDR_DATA: begin
          if (pstrb_i[0]) data_q[7:0]   <= pwdata_i[7:0];
          if (pstrb_i[1]) data_q[15:8]  <= pwdata_i[15:8];
          if (pstrb_i[2]) data_q[23:16] <= pwdata_i[23:16];
          if (pstrb_i[3]) data_q[31:24] <= pwdata_i[31:24];
        end
        ADDR_DIR: begin
          if (pstrb_i[0]) dir_q[7:0]   <= pwdata_i[7:0];
          if (pstrb_i[1]) dir_q[15:8]  <= pwdata_i[15:8];
          if (pstrb_i[2]) dir_q[23:16] <= pwdata_i[23:16];
          if (pstrb_i[3]) dir_q[31:24] <= pwdata_i[31:24];
        end
        default: ; // undefined offset: writes ignored
      endcase
    end
  end

  always_comb begin
    pready_o  = 1'b1;
    pslverr_o = 1'b0;
    case (paddr_i[11:0])
      ADDR_DATA: prdata_o = data_q;
      ADDR_DIR:  prdata_o = dir_q;
      default:   prdata_o = 32'h0000_0000;
    endcase
  end

  logic unused;
  assign unused = &{1'b0, pprot_i};

endmodule : apb4_gpio
