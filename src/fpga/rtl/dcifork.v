// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// dcifork.v: Copies the uplink DCIs of the PDCCH record stream to ue_ulgrant.
//
// An AXI-Stream pass-through on ue_pdcch_ctl's record stream rec_out (32-bit words, d8_clk, RST_PC domain) between
// ue_pdcch_ctl/rec_out and the u6_rec FIFO (-> ue_recmux/u6, the host's DCI records), plus a copy of every WHOLE record
// toward ue_ulgrant.fork (through an async FIFO d8 -> rf, 512 deep, prog_full at 480 = at least 32 free):
//   * s -> m is WIRES ONLY (m_tdata = s_tdata, m_tvalid = s_tvalid, s_tready = m_tready): the fork can never hold,
//     delay or change the host's record path.
//   * Framing (as the host's parser and ue_pdcch_ctl's writer, ue_pdcch_ctl.cpp:15-23): a record starts with its magic
//     in [31:24]: 0xD0 = DCI record (16 words), 0x51 = slot record (8 words). A word that should start a record but has
//     another magic is not copied (n_bad; never expected: the writer emits whole records).
//   * The copy decision is taken at the record's FIRST word and holds for the whole record: copied only when the fork
//     FIFO had room at that word (f_afull registered low, ul_rstn high, the output register free or emptying); with
//     >= 32 free at the decision and one word per clock in and <= one per clock written, the 16 words always fit, so a
//     copied record is never cut (n_ovf counts the impossible case of an offered word not taken).
//   * A record that cannot be copied is DROPPED WHOLE and counted (n_drop); the drops not yet reported are counted in
//     `pend` (saturating at 255). While pend > 0 every further record is dropped too, until the drop marker 0xDF <<
//     24 | pend is on the fork stream: no record that came after a lost one can reach ue_ulgrant before the marker.
//     The marker goes out (a) in a clock with no input word, record boundary, room; or (b) in place of the first word
//     of the next record that finds room (that record is then dropped too and counted in the marker's n).
//   * Resets: rst_n = d8 system reset (counters); ul_rstn = FAB_RST UL, d8 copy (rstgen/rstn_ul8), the same reset as
//     the fork FIFO's s_axis_aresetn and ue_ulgrant's: while it is low nothing is offered, records count as drops, and
//     `pend` is cleared (ue_ulgrant's reset clears the TB store anyway). The framing counter `pos` follows the input
//     stream under rst_n only, so a FAB_RST UL in the middle of a record never mis-frames the next one.
module dcifork (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s:m:f, ASSOCIATED_RESET rst_n:ul_rstn" *)
    input  wire         clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         rst_n,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 ul_rstn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         ul_rstn,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TDATA" *)  input  wire [31:0] s_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TVALID" *) input  wire        s_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s TREADY" *) output wire        s_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TDATA" *)  output wire [31:0] m_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TVALID" *) output wire        m_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TREADY" *) input  wire        m_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 f TDATA" *)  output reg  [31:0] f_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 f TVALID" *) output reg         f_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 f TREADY" *) input  wire        f_tready,
    input  wire         f_afull,
    output reg  [31:0]  n_rec,
    output reg  [31:0]  n_drop,
    output reg  [31:0]  n_bad,
    output reg  [31:0]  n_ovf
);
    assign m_tdata  = s_tdata;
    assign m_tvalid = s_tvalid;
    assign s_tready = m_tready;
    wire        hs    = s_tvalid & m_tready;
    reg  [4:0]  pos   = 5'd0;          // words still to come in the current record (0: the next word starts one)
    reg         cp    = 1'b0;          // the current record is being copied
    reg  [7:0]  pend  = 8'd0;          // records dropped and not yet reported by a marker
    reg         af_r  = 1'b1;
    wire        start = hs && pos == 5'd0;
    wire [7:0]  mg    = s_tdata[31:24];
    wire [4:0]  len   = mg == 8'hD0 ? 5'd16 : mg == 8'h51 ? 5'd8 : 5'd0;
    wire        oreg_free = !f_tvalid || f_tready;
    wire        room  = !af_r && ul_rstn && oreg_free;
`ifdef DCIFORK_MUT_NOPEND
    wire        pass  = room;
`else
    wire        pass  = room && pend == 8'd0;
`endif
    wire [31:0] marker = {8'hDF, 16'd0, pend};
    wire [7:0]  pend1  = pend == 8'hFF ? 8'hFF : pend + 8'd1;
    always @(posedge clk) begin
        af_r <= f_afull;
        // ---- framing (rst_n only: follows the input stream whatever the UL stage does)
        if (!rst_n) begin
            pos <= 5'd0;
        end else if (hs) begin
            if (pos == 5'd0) pos <= len == 5'd0 ? 5'd0 : len - 5'd1;
            else pos <= pos - 5'd1;
        end
        // ---- the fork output register
        if (!rst_n || !ul_rstn) begin
            f_tvalid <= 1'b0; f_tdata <= 32'd0; cp <= 1'b0; pend <= 8'd0;
        end else begin
            if (f_tvalid && f_tready) f_tvalid <= 1'b0;
            if (start && len != 5'd0) begin
                if (pass) begin
                    cp <= 1'b1; f_tvalid <= 1'b1; f_tdata <= s_tdata;
                end else if (room && pend != 8'd0) begin
                    cp <= 1'b0; f_tvalid <= 1'b1; f_tdata <= {8'hDF, 16'd0, pend1}; pend <= 8'd0;
                end else begin
                    cp <= 1'b0; pend <= pend1;
                end
            end else if (hs && pos != 5'd0) begin
`ifdef DCIFORK_MUT_CUT
                if (cp && room) begin f_tvalid <= 1'b1; f_tdata <= s_tdata; end
`else
                if (cp) begin f_tvalid <= 1'b1; f_tdata <= s_tdata; end
`endif
            end else if (!hs && pos == 5'd0 && pend != 8'd0 && room) begin
                f_tvalid <= 1'b1; f_tdata <= marker; pend <= 8'd0;
            end
        end
        // ---- counters
        if (!rst_n) begin
            n_rec <= 32'd0; n_drop <= 32'd0; n_bad <= 32'd0; n_ovf <= 32'd0;
        end else begin
            if (start && len != 5'd0 && pass) n_rec <= n_rec + 32'd1;
            if (start && len != 5'd0 && !pass) n_drop <= n_drop + 32'd1;
            if (start && len == 5'd0) n_bad <= n_bad + 32'd1;
            if (ul_rstn && f_tvalid && !f_tready && ((start && len != 5'd0 && (pass || (room && pend != 8'd0))) ||
                (hs && pos != 5'd0 && cp))) n_ovf <= n_ovf + 32'd1;
        end
    end
endmodule
