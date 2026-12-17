// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// u9j_glue.v: Copies the decoder's TB results to ue_fack.
// u9j_tbfork: an AXI-Stream pass-through on ue_pdsch_dec_ctl's record stream (256-bit beats, one beat per unit: kind 0 =
// slot-open word, kind 1 = TB record, ue_u5.h "UE ctl record"; d8_clk) between ue_pdsch_dec_ctl/rec and rec_fifo.
//   * s -> m is WIRES ONLY (m_tdata = s_tdata, m_tvalid = s_tvalid, s_tready = m_tready): the fork can never hold,
//     delay or change the DL record path.
//   * On every accepted beat (s_tvalid & m_tready) of kind 1 with [197] = 1 (the record's constant marker) it builds
//     the 64-bit TB event of ue_fack.h: [31:0] handle = rec[48:17], [41:32] frame = rec[11:2], [46:42] slot =
//     rec[16:12], [51:47] pid = rec[69:65], [52] nack = rec[70], [53] stale = rec[160], [57:54] reject reason =
//     rec[165:162], [58] abort = rec[166], [59] all-zero = rec[161], [60] 1 (kind 1), [63:61] 0.
//   * The event is offered only when the event FIFO had room at capture (ev_afull = tbev_cdc's prog_full, registered,
//     and ul_rstn high); else it is DROPPED and counted (n_drop): a dropped event = NACK-default at the bind (safe).
//     An offered event holds ev_tvalid until ev_tready (AXIS rule); a new TB record that comes while one is still
//     offered is dropped and counted (cannot happen with prog_full >= 2 free: the FIFO takes one beat per clock).
//   * Resets: rst_n = d8 system reset (counters); ul_rstn = FAB_RST UL, d8 copy (rstgen/rstn_ul8), the same reset as the
//     event FIFO's s_axis_aresetn: while it is low nothing is offered (events count as drops).
module u9j_tbfork (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s:m:ev, ASSOCIATED_RESET rst_n:ul_rstn" *)
    input  wire         clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         rst_n,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 ul_rstn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         ul_rstn,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TDATA" *)  input  wire [255:0] s_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TVALID" *) input  wire         s_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TREADY" *) output wire         s_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TDATA" *)  output wire [255:0] m_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TVALID" *) output wire         m_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TREADY" *) input  wire         m_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 ev TDATA" *)  output reg  [63:0]  ev_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 ev TVALID" *) output reg          ev_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 ev TREADY" *) input  wire         ev_tready,
    input  wire         ev_afull,
    output reg  [31:0]  n_ev,
    output reg  [31:0]  n_drop
);
    assign m_tdata  = s_tdata;
    assign m_tvalid = s_tvalid;
    assign s_tready = m_tready;
    wire hs  = s_tvalid & m_tready;
    wire tb  = hs && s_tdata[1:0] == 2'd1 && s_tdata[197];
    reg  af_r = 1'b1;
    wire [63:0] ev = {3'd0, 1'b1, s_tdata[161], s_tdata[166], s_tdata[165:162], s_tdata[160], s_tdata[70],
                      s_tdata[69:65], s_tdata[16:12], s_tdata[11:2], s_tdata[48:17]};
    wire room = !af_r && ul_rstn && !(ev_tvalid && !ev_tready);
    always @(posedge clk) begin
        af_r <= ev_afull;
        if (!rst_n || !ul_rstn) begin
            ev_tvalid <= 1'b0; ev_tdata <= 64'd0;
        end else begin
            if (ev_tvalid && ev_tready) ev_tvalid <= 1'b0;
            if (tb && room) begin ev_tvalid <= 1'b1; ev_tdata <= ev; end
        end
        if (!rst_n) begin
            n_ev <= 32'd0; n_drop <= 32'd0;
        end else begin
            if (ev_tvalid && ev_tready && ul_rstn) n_ev <= n_ev + 32'd1;
            if (tb && !room) n_drop <= n_drop + 32'd1;
        end
    end
endmodule
