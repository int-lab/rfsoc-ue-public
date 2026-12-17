// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// cnt_gray_cdc.v: Carries a counter from one clock domain into another (Gray code).
// (ue_u3.bit): carry the low W bits of a free-running event counter from one clock domain into another. Used for
// mac_rx's frame-overflow counter (MAC receive clock, 156.25 MHz) -> ue_rxpk.macovf16 (rf_clk, 122.88 MHz) (HLS
// README "open items": the mac_rx overflow count needs a clock-domain crossing). xpm_cdc_gray converts to Gray code
// in the source domain, so the destination sees either the old or the new value, never a mix; it is valid because the
// counter steps by at most 1 per source clock (mac_rx counts one per skipped frame). XPM carries its own timing
// constraints (max delay, datapath only).
`timescale 1ns / 1ps
module cnt_gray_cdc #(
    parameter integer W = 16
) (
    input  wire         src_clk,
    input  wire [31:0]  src_cnt,
    input  wire         dst_clk,
    output wire [W-1:0] dst_cnt
);
    xpm_cdc_gray #(
        .DEST_SYNC_FF(3), .INIT_SYNC_FF(0), .REG_OUTPUT(1), .SIM_ASSERT_CHK(0), .SIM_LOSSLESS_GRAY_CHK(0), .WIDTH(W)
    ) u_gray (
        .src_clk(src_clk), .src_in_bin(src_cnt[W-1:0]), .dest_clk(dst_clk), .dest_out_bin(dst_cnt)
    );
endmodule
