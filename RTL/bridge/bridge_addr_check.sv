//==============================================================================
// File        : bridge_addr_check.sv
// Block       : AXI4-Lite-to-APB4 Bridge
// Function    : Checks whether the incoming AXI4-Lite address falls inside the
//               APB peripheral window (default 0x4000_0000 - 0x4000_3FFF).
//               in_window_o = 1 : forward to APB decoder / peripheral
//               unmapped_o  = 1 : FSM is bypassed, respond DECERR to the master
//
// Synthesizable SystemVerilog (purely combinational).
//==============================================================================
module bridge_addr_check #(
  parameter logic [31:0] WINDOW_BASE = soc_map_pkg::APB_WINDOW_BASE,
  parameter logic [31:0] WINDOW_SIZE = soc_map_pkg::APB_WINDOW_SIZE
)(
  input  logic [31:0] addr_i,
  output logic        in_window_o,
  output logic        unmapped_o
);

  logic [32:0] addr33, base33, limit33;

  always_comb begin
    addr33  = {1'b0, addr_i};
    base33  = {1'b0, WINDOW_BASE};
    limit33 = {1'b0, WINDOW_BASE} + {1'b0, WINDOW_SIZE};

    in_window_o = (addr33 >= base33) && (addr33 < limit33);
    unmapped_o  = ~in_window_o;
  end

endmodule : bridge_addr_check
