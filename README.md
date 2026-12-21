# AXI4-Lite to APB Bridge with SoC Integration

## Project Overview
This project implements an SoC architecture integrating an AXI4-Lite interconnect, an AXI4-Lite to APB bridge, and multiple APB peripherals.

## Architecture

The system consists of:

1. AXI4-Lite Interconnect
2. AXI4-Lite to APB Bridge
3. APB Peripheral Subsystem
4. SoC Top Module

## Design Modules

- **Interconnect:** Handles AXI4-Lite transaction routing and arbitration.
- **AXI4-Lite to APB Bridge:** Converts AXI4-Lite transactions into APB protocol transactions.
- **APB Peripherals:** Respond to APB read and write requests.
- **SoC Top:** Integrates all the design components.

## Tools
- SystemVerilog / Verilog
- QuestaSim
- RTL Design

## Project Status
RTL design and SoC integration.
