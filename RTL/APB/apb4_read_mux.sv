//==============================================================================
// File        : apb4_read_mux.sv
// Block       : APB4 Decoder & Peripheral Subsystem (Read Return MUX)
// Function    : Selects PRDATA, PREADY and PSLVERR from the active peripheral
//               using the one-hot PSEL vector.
//
// Default response logic (LLD section 3.2.9):
//   If no peripheral is selected and the access is unmapped (unmapped_i=1):
//     PRDATA  = 32'h0000_0000
//     PREADY  = 1'b1   (completes the transfer, bus never hangs)
//     PSLVERR = 1'b1   (error indication)
//   Idle (no PSEL, not unmapped):
//     PRDATA = 0, PREADY = 1, PSLVERR = 0
//
// Synthesizable SystemVerilog (purely combinational).
//==============================================================================
module apb4_read_mux (
  input  logic [3:0]  psel_i,        // one-hot {PSEL3, PSEL2, PSEL1, PSEL0}
  input  logic        unmapped_i,    // selected transfer hit no peripheral

  input  logic [31:0] prdata0_i,
  input  logic [31:0] prdata1_i,
  input  logic [31:0] prdata2_i,
  input  logic [31:0] prdata3_i,

  input  logic        pready0_i,
  input  logic        pready1_i,
  input  logic        pready2_i,
  input  logic        pready3_i,

  input  logic        pslverr0_i,
  input  logic        pslverr1_i,
  input  logic        pslverr2_i,
  input  logic        pslverr3_i,

  output logic [31:0] prdata_o,
  output logic        pready_o,
  output logic        pslverr_o
);

  always_comb begin
    // Default response (unmapped or idle)
    prdata_o  = 32'h0000_0000;
    pready_o  = 1'b1;
    pslverr_o = 1'b0;

    case (1'b1)
      psel_i[0]: begin
        prdata_o  = prdata0_i;
        pready_o  = pready0_i;
        pslverr_o = pslverr0_i;
      end
      psel_i[1]: begin
        prdata_o  = prdata1_i;
        pready_o  = pready1_i;
        pslverr_o = pslverr1_i;
      end
      psel_i[2]: begin
        prdata_o  = prdata2_i;
        pready_o  = pready2_i;
        pslverr_o = pslverr2_i;
      end
      psel_i[3]: begin
        prdata_o  = prdata3_i;
        pready_o  = pready3_i;
        pslverr_o = pslverr3_i;
      end
      default: begin
        // No peripheral selected
        if (unmapped_i) begin
          // Default error response: complete the transfer with error
          prdata_o  = 32'h0000_0000;
          pready_o  = 1'b1;
          pslverr_o = 1'b1;
        end else begin
          prdata_o  = 32'h0000_0000;
          pready_o  = 1'b1;
          pslverr_o = 1'b0;
        end
      end
    endcase
  end

endmodule : apb4_read_mux
