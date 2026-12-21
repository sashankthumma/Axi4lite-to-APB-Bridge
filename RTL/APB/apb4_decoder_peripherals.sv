//==============================================================================
// File        : apb4_decoder_peripherals.sv
// Block       : APB4 Decoder & Peripheral Subsystem (block top)
// Function    : APB4 slave port (from the bridge) -> centralized address
//               decoder -> one-hot PSEL0..PSEL3 -> shared APB bus -> four
//               APB4 peripherals -> read-return MUX -> APB4 response.
//
//   PSEL0 : GPIO         0x4000_0000 - 0x4000_0FFF
//   PSEL1 : Timer        0x4000_1000 - 0x4000_1FFF
//   PSEL2 : UART         0x4000_2000 - 0x4000_2FFF
//   PSEL3 : SPI/Watchdog 0x4000_3000 - 0x4000_3FFF
//
// Shared APB bus (to all peripherals): PADDR, PWRITE, PENABLE, PWDATA,
// PSTRB, PPROT. Individual selects PSEL0..PSEL3. Only the selected peripheral
// responds; the read-return MUX forwards its PRDATA/PREADY/PSLVERR.
// Unmapped addresses -> default response (PREADY=1, PSLVERR=1, PRDATA=0).
//
// Synthesizable SystemVerilog.
//==============================================================================
module apb4_decoder_peripherals #(
  parameter logic [31:0] GPIO_BASE    = soc_map_pkg::GPIO_BASE,
  parameter logic [31:0] TIMER_BASE   = soc_map_pkg::TIMER_BASE,
  parameter logic [31:0] UART_BASE    = soc_map_pkg::UART_BASE,
  parameter logic [31:0] SPI_WDT_BASE = soc_map_pkg::SPI_WDT_BASE,
  parameter logic [31:0] PERIPH_SIZE  = soc_map_pkg::PERIPH_SIZE
)(
  input  logic        clk,
  input  logic        rst_n,

  // APB4 slave port (from bridge APB4 master interface)
  input  logic [31:0] s_apb_paddr,
  input  logic        s_apb_pwrite,
  input  logic        s_apb_psel,
  input  logic        s_apb_penable,
  input  logic [31:0] s_apb_pwdata,
  input  logic [3:0]  s_apb_pstrb,
  input  logic [2:0]  s_apb_pprot,
  output logic [31:0] s_apb_prdata,
  output logic        s_apb_pready,
  output logic        s_apb_pslverr
);

  // ---------------------------------------------------------------------------
  // Address decode -> one-hot peripheral selects
  // ---------------------------------------------------------------------------
  logic hit_gpio, hit_timer, hit_uart, hit_spi_wdt, unmapped;

  logic psel_gpio, psel_timer, psel_uart, psel_spi_wdt;
  logic unmapped_access;

  apb4_addr_decoder #(
    .GPIO_BASE    (GPIO_BASE),
    .TIMER_BASE   (TIMER_BASE),
    .UART_BASE    (UART_BASE),
    .SPI_WDT_BASE (SPI_WDT_BASE),
    .PERIPH_SIZE  (PERIPH_SIZE)
  ) u_decoder (
    .paddr_i      (s_apb_paddr),
    .hit_gpio_o   (hit_gpio),
    .hit_timer_o  (hit_timer),
    .hit_uart_o   (hit_uart),
    .hit_spi_wdt_o(hit_spi_wdt),
    .unmapped_o   (unmapped)
  );

  assign psel_gpio    = s_apb_psel & hit_gpio;
  assign psel_timer   = s_apb_psel & hit_timer;
  assign psel_uart    = s_apb_psel & hit_uart;
  assign psel_spi_wdt = s_apb_psel & hit_spi_wdt;

  // An unmapped ACCESS: transfer requested but no peripheral matched
  assign unmapped_access = s_apb_psel & unmapped;

  // ---------------------------------------------------------------------------
  // Peripheral response wires (Read Return MUX inputs)
  // ---------------------------------------------------------------------------
  logic [31:0] prdata_gpio, prdata_timer, prdata_uart, prdata_spi_wdt;
  logic        pready_gpio, pready_timer, pready_uart, pready_spi_wdt;
  logic        pslverr_gpio, pslverr_timer, pslverr_uart, pslverr_spi_wdt;

  // ---------------------------------------------------------------------------
  // APB4 Peripheral 0: GPIO (0x4000_0000)
  // ---------------------------------------------------------------------------
  apb4_gpio u_gpio (
    .clk       (clk),
    .rst_n     (rst_n),
    .psel_i    (psel_gpio),
    .penable_i (s_apb_penable),
    .pwrite_i  (s_apb_pwrite),
    .paddr_i   (s_apb_paddr),
    .pwdata_i  (s_apb_pwdata),
    .pstrb_i   (s_apb_pstrb),
    .pprot_i   (s_apb_pprot),
    .prdata_o  (prdata_gpio),
    .pready_o  (pready_gpio),
    .pslverr_o (pslverr_gpio)
  );

  // ---------------------------------------------------------------------------
  // APB4 Peripheral 1: Timer (0x4000_1000)
  // ---------------------------------------------------------------------------
  apb4_timer u_timer (
    .clk       (clk),
    .rst_n     (rst_n),
    .psel_i    (psel_timer),
    .penable_i (s_apb_penable),
    .pwrite_i  (s_apb_pwrite),
    .paddr_i   (s_apb_paddr),
    .pwdata_i  (s_apb_pwdata),
    .pstrb_i   (s_apb_pstrb),
    .pprot_i   (s_apb_pprot),
    .prdata_o  (prdata_timer),
    .pready_o  (pready_timer),
    .pslverr_o (pslverr_timer)
  );

  // ---------------------------------------------------------------------------
  // APB4 Peripheral 2: UART (0x4000_2000)
  // ---------------------------------------------------------------------------
  apb4_uart u_uart (
    .clk       (clk),
    .rst_n     (rst_n),
    .psel_i    (psel_uart),
    .penable_i (s_apb_penable),
    .pwrite_i  (s_apb_pwrite),
    .paddr_i   (s_apb_paddr),
    .pwdata_i  (s_apb_pwdata),
    .pstrb_i   (s_apb_pstrb),
    .pprot_i   (s_apb_pprot),
    .prdata_o  (prdata_uart),
    .pready_o  (pready_uart),
    .pslverr_o (pslverr_uart)
  );

  // ---------------------------------------------------------------------------
  // APB4 Peripheral 3: SPI / Watchdog (0x4000_3000)
  // ---------------------------------------------------------------------------
  apb4_spi_wdt u_spi_wdt (
    .clk       (clk),
    .rst_n     (rst_n),
    .psel_i    (psel_spi_wdt),
    .penable_i (s_apb_penable),
    .pwrite_i  (s_apb_pwrite),
    .paddr_i   (s_apb_paddr),
    .pwdata_i  (s_apb_pwdata),
    .pstrb_i   (s_apb_pstrb),
    .pprot_i   (s_apb_pprot),
    .prdata_o  (prdata_spi_wdt),
    .pready_o  (pready_spi_wdt),
    .pslverr_o (pslverr_spi_wdt)
  );

  // ---------------------------------------------------------------------------
  // Read Return MUX + default response logic
  // ---------------------------------------------------------------------------
  apb4_read_mux u_read_mux (
    .psel_i    ({psel_spi_wdt, psel_uart, psel_timer, psel_gpio}),
    .unmapped_i(unmapped_access),
    .prdata0_i (prdata_gpio),
    .prdata1_i (prdata_timer),
    .prdata2_i (prdata_uart),
    .prdata3_i (prdata_spi_wdt),
    .pready0_i (pready_gpio),
    .pready1_i (pready_timer),
    .pready2_i (pready_uart),
    .pready3_i (pready_spi_wdt),
    .pslverr0_i(pslverr_gpio),
    .pslverr1_i(pslverr_timer),
    .pslverr2_i(pslverr_uart),
    .pslverr3_i(pslverr_spi_wdt),
    .prdata_o  (s_apb_prdata),
    .pready_o  (s_apb_pready),
    .pslverr_o (s_apb_pslverr)
  );

endmodule : apb4_decoder_peripherals
