//==============================================================================
// File        : apb4_addr_decoder.sv
// Block       : APB4 Decoder & Peripheral Subsystem
// Function    : Centralized address decoder. Compares PADDR[31:0] against the
//               four 4 KB peripheral ranges and produces hit signals / default
//               unmapped flag.
//
//   GPIO         0x4000_0000 - 0x4000_0FFF  -> hit_gpio_o    (PSEL0)
//   Timer        0x4000_1000 - 0x4000_1FFF  -> hit_timer_o   (PSEL1)
//   UART         0x4000_2000 - 0x4000_2FFF  -> hit_uart_o    (PSEL2)
//   SPI/Watchdog 0x4000_3000 - 0x4000_3FFF  -> hit_spi_wdt_o (PSEL3)
//   anything else                           -> unmapped_o = 1
//
// Synthesizable SystemVerilog (purely combinational).
//==============================================================================
module apb4_addr_decoder #(
  parameter logic [31:0] GPIO_BASE    = soc_map_pkg::GPIO_BASE,
  parameter logic [31:0] TIMER_BASE   = soc_map_pkg::TIMER_BASE,
  parameter logic [31:0] UART_BASE    = soc_map_pkg::UART_BASE,
  parameter logic [31:0] SPI_WDT_BASE = soc_map_pkg::SPI_WDT_BASE,
  parameter logic [31:0] PERIPH_SIZE  = soc_map_pkg::PERIPH_SIZE
)(
  input  logic [31:0] paddr_i,
  output logic        hit_gpio_o,
  output logic        hit_timer_o,
  output logic        hit_uart_o,
  output logic        hit_spi_wdt_o,
  output logic        unmapped_o
);

  function automatic logic in_range (
    input logic [31:0] addr,
    input logic [31:0] base,
    input logic [31:0] size
  );
    logic [32:0] a33, b33, l33;
    begin
      a33 = {1'b0, addr};
      b33 = {1'b0, base};
      l33 = {1'b0, base} + {1'b0, size};
      in_range = (a33 >= b33) && (a33 < l33);
    end
  endfunction

  always_comb begin
    hit_gpio_o    = in_range(paddr_i, GPIO_BASE,    PERIPH_SIZE);
    hit_timer_o   = in_range(paddr_i, TIMER_BASE,   PERIPH_SIZE);
    hit_uart_o    = in_range(paddr_i, UART_BASE,    PERIPH_SIZE);
    hit_spi_wdt_o = in_range(paddr_i, SPI_WDT_BASE, PERIPH_SIZE);
    unmapped_o    = ~(hit_gpio_o | hit_timer_o | hit_uart_o | hit_spi_wdt_o);
  end

endmodule : apb4_addr_decoder
