// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_time.cpp: Time base of the fabric: sample counter, start, common control bits.
// ue_time: the board's time base and the control bits every core shares.
//  - tick: rf_clk ticks since START (0 while stopped). Every core derives the sample counter and the sample strobe
//    from it (ue3_common.h cnt_of / ce_of), so all cores agree on the time to a constant wire delay.
//  - rate61 is latched at START (rate switch = stop, write rate, start; the counter restarts).
//  - PPS: two-flop synchroniser, the sample counter is latched at every rising edge; pps_n counts edges, pps_delta =
//    difference of the last two latches (= the sample rate when the GPSDO is locked).
//  - cycles: free-running clock counter.
#include "../common/ue3_common.h"

void ue_time(ap_uint<1> run, ap_uint<1> rate61, ap_uint<1> loop, ap_uint<1> tx_en, ap_uint<1> test_mode, ap_uint<1> pps,
             ap_uint<64> &tick, ap_uint<1> &run_o, ap_uint<1> &rate_o, ap_uint<1> &loop_o, ap_uint<1> &txen_o,
             ap_uint<1> &test_o, ap_uint<32> &now32, ap_uint<16> &pps_ev,
             ap_uint<64> &pps_latch, ap_uint<32> &pps_n, ap_uint<32> &pps_delta, ap_uint<64> &cnt_now, ap_uint<32> &cycles)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=s_axilite port=run bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rate61 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=loop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=test_mode bundle=ctrl
#pragma HLS INTERFACE mode=ap_none port=pps
#pragma HLS INTERFACE mode=ap_none port=tick
#pragma HLS INTERFACE mode=ap_none port=run_o
#pragma HLS INTERFACE mode=ap_none port=rate_o
#pragma HLS INTERFACE mode=ap_none port=loop_o
#pragma HLS INTERFACE mode=ap_none port=txen_o
#pragma HLS INTERFACE mode=ap_none port=test_o
#pragma HLS INTERFACE mode=ap_none port=now32
#pragma HLS INTERFACE mode=ap_none port=pps_ev
#pragma HLS INTERFACE mode=s_axilite port=pps_latch bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pps_n bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pps_delta bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cnt_now bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cycles bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<64> t = 0;
    static ap_uint<1> running = 0, r61 = 0;
    static ap_uint<16> idx = 0; static ap_uint<5> slot = 0; static ap_uint<10> frame = 0;
    static ap_uint<1> p1 = 0, p2 = 0, p3 = 0;
    static ap_uint<64> r_latch = 0; static ap_uint<32> r_n = 0, r_delta = 0, r_cyc = 0;

    bool want = run;
    ap_uint<64> tk = 0;
    if (want && !running) { r61 = rate61; t = 0; idx = 0; slot = 0; frame = 0; }   // START: counter from 0
    if (want) { tk = t; t = t + 1; } else { t = 0; }
    running = want;
    bool r = r61;                                                                  // the latched value
    ap_uint<64> c = cnt_of(tk, r);
    // trx_ctrl frame clock (ticks)
    ap_uint<32> n32 = (ap_uint<1>(0), frame, slot, idx);
    if (want) {
        if (idx == 61439) { idx = 0; if (slot == 19) { slot = 0; frame++; } else slot++; } else idx++;
    }
    // PPS: synchronise, rising edge -> latch the sample counter
    bool rise = p2 && !p3;
    if (rise && want) { r_delta = ap_uint<32>(c - r_latch); r_latch = c; r_n++; }
    p3 = p2; p2 = p1; p1 = pps;
    r_cyc++;

    tick = tk; run_o = want ? 1 : 0; rate_o = r; loop_o = loop; txen_o = tx_en; test_o = test_mode;
    now32 = n32; pps_ev = r_n(15, 0);
    pps_latch = r_latch; pps_n = r_n; pps_delta = r_delta; cnt_now = c; cycles = r_cyc;
}
