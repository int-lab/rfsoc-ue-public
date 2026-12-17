// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// trx_ctrl.cpp: Control lines of an external RF front end from the TDD tables.
// trx_ctrl (from the author's O-RU): front-end control lines from the TDD tables.
//  - Input: the frame clock `now` of ofdm_tx (index [15:0], slot [20:16], frame [30:21]) and the transmit path's raw pins (tx_on, ul_on).
//  - Four windows. Window w uses table T_w (wsel bit w: 0 = DL table, 1 = UL table) and signed offsets lo_w <= hi_w:
//    on at frame position t when T_w is set at t + lo_w OR at t + hi_w. That equals "some table sample in [t + lo_w,
//    t + hi_w]" for hi_w - lo_w <= 4383, since every run of table symbols is at least one symbol long. Offsets are
//    limited to |d| <= 61439 (one slot); the driver enforces both rules.
//  - en = 0: the safe state, DL windows 0 and UL windows 1 ("receive").
//  - Six pins, 5 bits each in pin_cfg: [3:0] source (0 low, 1-4 window 0-3, 5 tx_on, 6 ul_on, 7 frame pulse,
//    8 windows 0 and 1 both, 9 neither), [4] invert.
//  - Evidence: per frame (latched at index 0 of slot 0, counted in `frames`) the high ticks of each window and pin and
//    the conflict ticks (windows 0 and 1 both on); per window the running count of rising edges and the frame
//    position of the latest rising and falling edge.
//  - Tables (20 slots x 14-bit symbol mask) are written through scalars like ofdm_tx: tbl_widx [4:0] slot,
//    [5] 0 = DL / 1 = UL, tbl_wval, then change tbl_wseq.
#include <ap_int.h>

#define NSLOT 20
#define SLOT 61440

static bool tbl_bit(const ap_uint<14> dl[NSLOT], const ap_uint<14> ul[NSLOT], bool use_ul,
                    ap_uint<5> slot, ap_uint<16> idx, ap_int<18> d)
{
#pragma HLS INLINE
    ap_int<19> p = ap_int<19>(idx) + d;
    ap_uint<5> s = slot;
    if (p < 0) { p += SLOT; s = (slot == 0) ? ap_uint<5>(NSLOT - 1) : ap_uint<5>(slot - 1); }
    else if (p >= SLOT) { p -= SLOT; s = (slot == NSLOT - 1) ? ap_uint<5>(0) : ap_uint<5>(slot + 1); }
    // symbol of p: symbol 0 = [0, 4448), symbol k >= 1 starts at 4448 + (k - 1) * 4384
    ap_uint<4> sym = 0;
    for (int k = 1; k < 14; k++) {
#pragma HLS UNROLL
        if (p >= 4448 + (k - 1) * 4384) sym = k;
    }
    ap_uint<14> row = use_ul ? ul[s] : dl[s];
    return row[sym];
}

void trx_ctrl(ap_uint<32> now, ap_uint<1> raw_tx, ap_uint<1> raw_ul, ap_uint<1> raw_fp, ap_uint<6> &pins,
              ap_uint<1> en, ap_uint<32> tbl_wseq, ap_uint<6> tbl_widx, ap_uint<14> tbl_wval, ap_uint<4> wsel,
              ap_int<18> lo0, ap_int<18> hi0, ap_int<18> lo1, ap_int<18> hi1,
              ap_int<18> lo2, ap_int<18> hi2, ap_int<18> lo3, ap_int<18> hi3, ap_uint<30> pin_cfg,
              ap_uint<32> &state, ap_uint<32> &frames,
              ap_uint<32> &hw0, ap_uint<32> &hw1, ap_uint<32> &hw2, ap_uint<32> &hw3,
              ap_uint<32> &hp0, ap_uint<32> &hp1, ap_uint<32> &hp2, ap_uint<32> &hp3, ap_uint<32> &hp4, ap_uint<32> &hp5,
              ap_uint<32> &hconf,
              ap_uint<32> &ne0, ap_uint<32> &ne1, ap_uint<32> &ne2, ap_uint<32> &ne3,
              ap_uint<32> &rise0, ap_uint<32> &rise1, ap_uint<32> &rise2, ap_uint<32> &rise3,
              ap_uint<32> &fall0, ap_uint<32> &fall1, ap_uint<32> &fall2, ap_uint<32> &fall3)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=ap_none port=raw_tx
#pragma HLS INTERFACE mode=ap_none port=raw_ul
#pragma HLS INTERFACE mode=ap_none port=raw_fp
#pragma HLS INTERFACE mode=ap_none port=pins
#pragma HLS INTERFACE mode=s_axilite port=en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tbl_wseq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tbl_widx bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tbl_wval bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=wsel bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lo0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hi0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lo1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hi1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lo2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hi2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lo3 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hi3 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pin_cfg bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=frames bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hw0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hw1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hw2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hw3 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hp0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hp1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hp2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hp3 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hp4 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hp5 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hconf bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ne0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ne1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ne2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ne3 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rise0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rise1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rise2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rise3 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fall0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fall1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fall2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fall3 bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp

    static ap_uint<14> dl_tbl[NSLOT], ul_tbl[NSLOT];
#pragma HLS ARRAY_PARTITION variable=dl_tbl complete
#pragma HLS ARRAY_PARTITION variable=ul_tbl complete
    static ap_uint<32> last_w = 0;
    static ap_uint<4> wprev = 0;
    static ap_uint<32> a_w[4] = {0, 0, 0, 0}, a_p[6] = {0, 0, 0, 0, 0, 0}, a_c = 0;
#pragma HLS ARRAY_PARTITION variable=a_w complete
#pragma HLS ARRAY_PARTITION variable=a_p complete
    static ap_uint<32> r_w[4] = {0, 0, 0, 0}, r_p[6] = {0, 0, 0, 0, 0, 0}, r_c = 0, r_fr = 0;
#pragma HLS ARRAY_PARTITION variable=r_w complete
#pragma HLS ARRAY_PARTITION variable=r_p complete
    static ap_uint<32> r_ne[4] = {0, 0, 0, 0}, r_ri[4] = {0, 0, 0, 0}, r_fa[4] = {0, 0, 0, 0};
#pragma HLS ARRAY_PARTITION variable=r_ne complete
#pragma HLS ARRAY_PARTITION variable=r_ri complete
#pragma HLS ARRAY_PARTITION variable=r_fa complete
    static ap_uint<6> r_pins = 0;

    if (tbl_wseq != last_w) {
        last_w = tbl_wseq;
        if (tbl_widx[5]) ul_tbl[tbl_widx(4, 0)] = tbl_wval; else dl_tbl[tbl_widx(4, 0)] = tbl_wval;
    }

    ap_uint<16> idx = now(15, 0);
    ap_uint<5> slot = now(20, 16);
    bool f_start = (idx == 0 && slot == 0);

    const ap_int<18> lo[4] = {lo0, lo1, lo2, lo3}, hi[4] = {hi0, hi1, hi2, hi3};
    ap_uint<4> wv = 0;
    for (int w = 0; w < 4; w++) {
#pragma HLS UNROLL
        bool use_ul = wsel[w];
        bool on = tbl_bit(dl_tbl, ul_tbl, use_ul, slot, idx, lo[w]) || tbl_bit(dl_tbl, ul_tbl, use_ul, slot, idx, hi[w]);
        wv[w] = en ? on : use_ul;
    }
    bool conf = wv[0] && wv[1];

    ap_uint<6> pv = 0;
    for (int k = 0; k < 6; k++) {
#pragma HLS UNROLL
        ap_uint<5> c = pin_cfg(5 * k + 4, 5 * k);
        ap_uint<4> src = c(3, 0);
        bool v = (src == 1) ? bool(wv[0]) : (src == 2) ? bool(wv[1]) : (src == 3) ? bool(wv[2]) : (src == 4) ? bool(wv[3])
               : (src == 5) ? bool(raw_tx) : (src == 6) ? bool(raw_ul) : (src == 7) ? bool(raw_fp)
               : (src == 8) ? conf : (src == 9) ? (!wv[0] && !wv[1]) : false;
        pv[k] = v ^ bool(c[4]);
    }

    // per-frame high ticks: latch at the first tick of a frame (excluding it), then count it into the new frame
    if (f_start) {
        for (int w = 0; w < 4; w++) {
#pragma HLS UNROLL
            r_w[w] = a_w[w]; a_w[w] = 0;
        }
        for (int k = 0; k < 6; k++) {
#pragma HLS UNROLL
            r_p[k] = a_p[k]; a_p[k] = 0;
        }
        r_c = a_c; a_c = 0; r_fr++;
    }
    for (int w = 0; w < 4; w++) {
#pragma HLS UNROLL
        if (wv[w]) a_w[w]++;
        if (wv[w] && !wprev[w]) { r_ne[w]++; r_ri[w] = now; }
        if (!wv[w] && wprev[w]) r_fa[w] = now;
    }
    for (int k = 0; k < 6; k++) {
#pragma HLS UNROLL
        if (pv[k]) a_p[k]++;
    }
    if (conf) a_c++;
    wprev = wv;

    pins = r_pins;          // registered: the pins show the previous tick's evaluation (one tick, in P)
    r_pins = pv;
    state = (ap_uint<19>(0), ap_uint<1>(conf), wv, ap_uint<2>(0), pv);   // [5:0] pins (this tick), [11:8] windows, [12] conflict
    frames = r_fr;
    hw0 = r_w[0]; hw1 = r_w[1]; hw2 = r_w[2]; hw3 = r_w[3];
    hp0 = r_p[0]; hp1 = r_p[1]; hp2 = r_p[2]; hp3 = r_p[3]; hp4 = r_p[4]; hp5 = r_p[5];
    hconf = r_c;
    ne0 = r_ne[0]; ne1 = r_ne[1]; ne2 = r_ne[2]; ne3 = r_ne[3];
    rise0 = r_ri[0]; rise1 = r_ri[1]; rise2 = r_ri[2]; rise3 = r_ri[3];
    fall0 = r_fa[0]; fall1 = r_fa[1]; fall2 = r_fa[2]; fall3 = r_fa[3];
}
