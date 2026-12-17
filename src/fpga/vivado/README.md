# Vivado project

| File | Content |
|---|---|
| `block_design.tcl` | the complete block design `ue_9a`, exported by Vivado 2025.2 from the project of the released bitstream: 248 cells, 584 nets, all IP settings, the address map |
| `constraints/floorplan.xdc` | soft regions, sites of the SD-FEC blocks, implementation only |
| `constraints/ddr4_pins.xdc`, `mts_pins.xdc`, `trx_ctrl_pins.xdc` | pins and input clocks |
| `build.tcl` | creates the project, synthesises, implements, writes `ue_fabric.bit` / `.hwh` |
| `hooks/` | extra timing margin during placement, removed before routing |
| `close_timing.tcl` | timing closure after the implementation; the released bitstream needed it |

Clocks: 122.88 MHz radio front end and uplink, 245.76 MHz receive and decoder cores, 300 MHz DDR4, 150 MHz rings, 100 MHz control.
