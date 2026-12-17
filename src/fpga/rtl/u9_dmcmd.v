// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// u9_dmcmd.v: Widens the data-mover commands to 40-bit addresses.
// ue_recmux's DataMover command (72 bit: 32-bit address, ue_u9msg.h u9_dm_cmd) -> the DataMover's 40-bit address
// command (80 bit): BTT / type / DSA / EOF / DRR [31:0] and SADDR [63:32] unchanged, SADDR [39:32] = ADDR_HI (0x10:
// PL DDR4 at 0x10_0000_0000 in every fabric master's map, as in the O-DU), TAG / reserved moved up.
// ue_recmux's pl_base register then holds the low 32 bits (payload ring at +1 GB: 0x4000_0000).
`timescale 1ns / 1ps
module u9_dmcmd #(parameter [7:0] ADDR_HI = 8'h10) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_cmd:m_cmd, ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_cmd TDATA" *)  input  wire [71:0] s_cmd_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_cmd TVALID" *) input  wire        s_cmd_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_cmd TREADY" *) output wire        s_cmd_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_cmd TDATA" *)  output wire [79:0] m_cmd_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_cmd TVALID" *) output wire        m_cmd_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_cmd TREADY" *) input  wire        m_cmd_tready
);
    assign m_cmd_tdata  = {s_cmd_tdata[71:64], ADDR_HI, s_cmd_tdata[63:0]};
    assign m_cmd_tvalid = s_cmd_tvalid;
    assign s_cmd_tready = m_cmd_tready;
endmodule
