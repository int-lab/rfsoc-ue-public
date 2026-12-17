// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ulgrec_drop.v: Queue of ue_ulgrant's records that drops instead of blocking.
// Best effort: a 16-deep queue; full = dropped and counted. It never holds a grant.
//   * s_tready = 1 always: ue_ulgrant's blocking record writes never wait (its REC_OUT is a plain stream write).
//   * Whole records only (framed by TLAST; a ULG_REC is 9 words): the copy decision is taken at the record's first word
//     and holds to its TLAST - copied when the FIFO had room then (f_afull registered low: prog_full leaves >= 16 free,
//     more than one record), else the whole record is dropped and counted (the host sees the seq gap).
//   * Resets: rst_n = rstn_ul (FAB_RST UL; the same as ue_ulgrant's and the FIFO's write side): framing restarts,
//     nothing is offered while low.
module ulgrec_drop (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s:m, ASSOCIATED_RESET rst_n:rst_n_sys" *)
    input  wire         clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         rst_n,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n_sys RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         rst_n_sys,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TDATA" *)  input  wire [63:0] s_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TKEEP" *)  input  wire [7:0]  s_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TSTRB" *)  input  wire [7:0]  s_tstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TLAST" *)  input  wire        s_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TVALID" *) input  wire        s_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TREADY" *) output wire        s_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TDATA" *)  output reg  [63:0] m_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TLAST" *)  output reg         m_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TVALID" *) output reg         m_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TREADY" *) input  wire        m_tready,
    input  wire         f_afull,
    output reg  [31:0]  n_rec,
    output reg  [31:0]  n_drop
);
    assign s_tready = 1'b1;
    reg  in_rec = 1'b0;   // inside a record (its first word was seen)
    reg  cp = 1'b0;       // the current record is copied
    reg  af_r = 1'b1;
    wire first = s_tvalid && !in_rec;
    wire room  = !af_r && (!m_tvalid || m_tready);
`ifdef ULGREC_MUT_PERWORD
    wire take  = s_tvalid && room;
`else
    wire take  = s_tvalid && (first ? room : cp);
`endif
    always @(posedge clk) begin
        af_r <= f_afull;
        if (!rst_n) begin
            in_rec <= 1'b0; cp <= 1'b0; m_tvalid <= 1'b0; m_tdata <= 64'd0; m_tlast <= 1'b0;
        end else begin
            if (m_tvalid && m_tready) m_tvalid <= 1'b0;
            if (s_tvalid) begin
                in_rec <= !s_tlast;
                if (first) cp <= room;
                if (take) begin m_tvalid <= 1'b1; m_tdata <= s_tdata; m_tlast <= s_tlast; end
            end
        end
        if (!rst_n_sys) begin
            n_rec <= 32'd0; n_drop <= 32'd0;
        end else if (rst_n && first) begin
            if (room) n_rec <= n_rec + 32'd1; else n_drop <= n_drop + 32'd1;
        end
    end
endmodule
