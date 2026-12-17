// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ringr.cpp: Software -> fabric: reads frames from the shared-memory rings of the A53 and the R5.
// Layout: ring_defs.h.
// Input: frames the A53 (ring A: REG_WRITE, jobs, UL_STAGE, keep-alives) and the R5 (ring R: per-slot jobs)
// write into PS DDR (complete Ethernet / IPv4 / UDP / UQ1 frames, the 42-byte header from the software's template).
// Output: the same 128-bit AXI-Stream the 10G receive path fed ue_rxp.in_r (byte 0 in bits 7:0 of beat 0, TKEEP on
// the last beat only, TLAST there; no preamble, no FCS), into ring_rx_fifo (128 bit, packet mode, 2 048 deep,
// pl_clk0 -> clk_rf). No width converter: the slot's 16-byte words are the beats.
//
// In plain words: whenever a ring has a frame (prod != cons) and the output FIFO has room for a whole frame
// (out_afull = 0), the core takes the oldest frame of ring R if there is one, else of ring A (arbitration at frame
// boundaries, R first; order is kept only WITHIN a ring (1)), reads its descriptor, checks it, streams the frame out
// and moves that ring's consumer index. A frame whose length is outside 80..8 176 or differs from its IPv4 total
// length + 14 is skipped (not sent) and counted bad_len_*; a descriptor seq that is not the previous + 1 is counted
// seq_gap_* (the frame still goes out: ue_rxp's own checks stay the defence in depth). drop16 (= bad_len_a +
// bad_len_r + seq_gap_a + seq_gap_r, 16 bit, wraps) goes through ovf_cdc to ue_rxpk.macovf16 (renamed
// ring_in_drop16).
//
// One frame per call (ap_ctrl_none), idle calls end at once. The length check needs beat 1 (IPv4 total length at
// bytes 16-17), so beats go out one word late inside the burst read loop; nothing of a refused frame reaches the FIFO
// (packet mode cannot take a frame back). The bench measures service time instead.
#include "../common/ue_ring.h"
#ifndef __SYNTHESIS__
bool ringr_csim_reset = false;
#endif

static inline ap_uint<5> rr_nl(ap_uint<8> n) {
#pragma HLS INLINE
    return n > RING_NLOG2_MAX ? ap_uint<5>(RING_NLOG2_MAX) : ap_uint<5>(n);
}

void ue_ringr(ap_uint<128> *ddr, hls::stream<rpkt128_t> &out, ap_uint<1> out_afull, ap_uint<1> rst,
              ap_uint<64> base_a, ap_uint<64> base_r, ap_uint<64> desc_a, ap_uint<64> desc_r, ap_uint<8> n_log2_a,
              ap_uint<8> n_log2_r, ap_uint<32> prod_a, ap_uint<32> prod_r, ap_uint<8> ctl,
              ap_uint<32> &cons_a, ap_uint<32> &cons_r, ap_uint<16> &drop16,
              ap_uint<32> &frames_a, ap_uint<32> &frames_r, ap_uint<32> &bad_len_a, ap_uint<32> &bad_len_r,
              ap_uint<32> &seq_gap_a, ap_uint<32> &seq_gap_r, ap_uint<32> &state)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=out
#pragma HLS INTERFACE mode=m_axi port=ddr offset=off bundle=gmem max_read_burst_length=64 num_read_outstanding=4 max_write_burst_length=2 num_write_outstanding=1 depth=4194304
#pragma HLS INTERFACE mode=ap_none port=out_afull
#pragma HLS INTERFACE mode=ap_none port=rst
#pragma HLS INTERFACE mode=ap_none port=drop16 register
#pragma HLS INTERFACE mode=s_axilite port=base_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=base_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=desc_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=desc_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_log2_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_log2_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=prod_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=prod_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ctl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cons_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cons_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=frames_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=frames_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=bad_len_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=bad_len_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=seq_gap_a bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=seq_gap_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
    static ap_uint<32> ca = 0, cr = 0, ea = 0, er = 0;
    static ap_uint<32> k_fa = 0, k_fr = 0, k_ba = 0, k_br = 0, k_ga = 0, k_gr = 0;
    static ap_uint<2> en_q = 0;
    static bool clr_q = false;
#pragma HLS RESET variable=ca
#pragma HLS RESET variable=cr
#pragma HLS RESET variable=ea
#pragma HLS RESET variable=er
#pragma HLS RESET variable=k_fa
#pragma HLS RESET variable=k_fr
#pragma HLS RESET variable=k_ba
#pragma HLS RESET variable=k_br
#pragma HLS RESET variable=k_ga
#pragma HLS RESET variable=k_gr
#pragma HLS RESET variable=en_q
#pragma HLS RESET variable=clr_q
#ifndef __SYNTHESIS__
    if (ringr_csim_reset) {
        ca = cr = ea = er = 0, k_fa = k_fr = k_ba = k_br = k_ga = k_gr = 0, en_q = 0, clr_q = false;
        ringr_csim_reset = false;
    }
#endif
    const bool clr = ctl[2] == 1 || rst == 1;
    const bool en_a = ctl[0] == 1, en_r = ctl[1] == 1;
    const ap_uint<32> p_a = prod_a, p_r = prod_r;
    if (clr) {
        ca = cr = ea = er = 0, k_fa = k_fr = k_ba = k_br = k_ga = k_gr = 0;
    } else {
        const bool av_r = en_r && p_r != cr;
        const bool av_a = en_a && p_a != ca;
        const bool room = out_afull == 0;
        if ((av_r || av_a) && room) {
            const bool q = av_r;                       // ring R first (per-slot jobs of the R5)
            const ap_uint<5> nl = q ? rr_nl(n_log2_r) : rr_nl(n_log2_a);
            const ap_uint<32> c = q ? cr : ca;
            const ap_uint<16> slot = ap_uint<16>(c & ((ap_uint<32>(1) << nl) - 1));
            const ap_uint<36> dw = (q ? desc_r(39, 4) : desc_a(39, 4)) + slot;
            const ap_uint<36> fw = (q ? base_r(39, 4) : base_a(39, 4)) + (ap_uint<36>(slot) << 9);
            const ap_uint<128> d = ddr[dw];
            const ap_uint<16> len = d(15, 0);
            const ap_uint<32> seq = d(63, 32);
            const ap_uint<32> e = q ? er : ea;
            const bool gap = seq != e;
            if (q) er = seq + 1; else ea = seq + 1;
            const bool lok = len >= RING_MIN_LEN_S2B && len <= RING_MAX_LEN;
            bool ok = false;
            if (lok) {
                const ap_uint<10> nw = (len + 15) >> 4;
                ap_uint<128> prev = 0;
            rd:
                for (ap_uint<10> i = 0; i < nw; i++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=5 max=511
                    const ap_uint<128> w = ddr[fw + i];
                    if (i == 1) {
                        const ap_uint<16> ipl = (w(7, 0), w(15, 8));  // bytes 16-17: IPv4 total length (big-endian)
                        ok = ap_uint<17>(ipl) + RING_ETH_HDR == len;
                    }
                    if (i >= 1 && ok) {
                        rpkt128_t b;
                        b.data = prev; b.keep = 0xFFFF; b.strb = 0xFFFF; b.last = 0;
                        out.write(b);
                    }
                    prev = w;
                }
                if (ok) {
                    const ap_uint<5> rem = len(3, 0) == 0 ? ap_uint<5>(16) : ap_uint<5>(len(3, 0));
                    rpkt128_t b;
                    b.data = prev;
                    b.keep = ap_uint<16>((ap_uint<17>(1) << rem) - 1);
                    b.strb = b.keep; b.last = 1;
                    out.write(b);
                }
            }
            if (q) {
                cr++;
                if (ok) k_fr++; else k_br++;
                if (gap) k_gr++;
            } else {
                ca++;
                if (ok) k_fa++; else k_ba++;
                if (gap) k_ga++;
            }
        }
    }
    clr_q = clr;
    en_q = (ap_uint<1>(en_r), ap_uint<1>(en_a));
    cons_a = ca, cons_r = cr;
    drop16 = ap_uint<16>(k_ba + k_br + k_ga + k_gr);
    frames_a = k_fa, frames_r = k_fr, bad_len_a = k_ba, bad_len_r = k_br, seq_gap_a = k_ga, seq_gap_r = k_gr;
    state = (ap_uint<28>(0), ap_uint<1>(clr_q), ap_uint<1>(0), en_q);
}
