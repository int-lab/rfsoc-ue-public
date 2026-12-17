// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_cbtap.cpp: Writes the CORESET symbols of the resource-element stream into the CORESET buffer.
// In plain words. Listens to the RE_DL packets (a copy of ue_rering's input, never back-pressured: one ring write per
// clock, so a payload beat takes 2 clocks, as ue_rering), and keeps symbols 0, 1 and 2 of the last two slots in the
// CORESET buffer: slot parity = bank, address bank * 9828 + symbol * 3276 + RE. A symbol is complete when both halves
// arrived whole. A new slot takes its bank at its first packet.
//   pk_in pkt_t
//   mem write port of the buffer
//   tag0/1 {valid [31], complete symbols [18:16], frame [14:5], slot [4:0]}
//   n_sym symbols completed
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
#define CT_NRE 3276
#define CT_BANK (3 * CT_NRE)
#define CT_DEPTH (2 * CT_BANK)
typedef ap_axiu<64, 0, 0, 0> ct_pkt_t;

void ue_cbtap(hls::stream<ct_pkt_t> &pk_in, ap_uint<32> mem[CT_DEPTH], ap_uint<32> &tag0, ap_uint<32> &tag1,
              ap_uint<32> &n_sym, ap_uint<32> &n_bad) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=pk_in
#pragma HLS INTERFACE mode=ap_memory port=mem storage_type=ram_1p latency=1
#pragma HLS INTERFACE mode=ap_none port=tag0
#pragma HLS INTERFACE mode=ap_none port=tag1
#pragma HLS INTERFACE mode=ap_none port=n_sym
#pragma HLS INTERFACE mode=ap_none port=n_bad
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<5> t_slot[2] = {0, 0};
    static ap_uint<10> t_fr[2] = {0, 0};
    static ap_uint<3> t_done[2] = {0, 0}, up_m[2] = {0, 0}, lo_m[2] = {0, 0};
    static ap_uint<1> t_val[2] = {0, 0};
#pragma HLS ARRAY_PARTITION variable = t_slot complete
#pragma HLS ARRAY_PARTITION variable = t_fr complete
#pragma HLS ARRAY_PARTITION variable = t_done complete
#pragma HLS ARRAY_PARTITION variable = up_m complete
#pragma HLS ARRAY_PARTITION variable = lo_m complete
#pragma HLS ARRAY_PARTITION variable = t_val complete
    static ap_uint<1> have = 0;
    static ap_uint<15> cur = 0x7FFF;
    static ap_uint<4> hb = 0;
    static bool skip = false, ph = false, hl = false, wr = false;   // wr: this packet's REs are stored (symbol < 3)
    static ap_uint<16> h_fl = 0, h_ns = 0, h_first = 0;
    static bool h_magok = false, h_nsok = false, h_fit = false;   // header checks, each done when its beat arrives
    static ap_uint<32> h_aux0 = 0;
    static ap_uint<1> pb = 0;
    static ap_uint<2> psym = 0;
    static bool pup = false, plo = false;
    static ap_uint<15> ad = 0;
    static ap_uint<12> pcnt = 0, pnb = 0;
    static ap_uint<32> hi = 0, c_sym = 0, c_bad = 0;

    bool pend = false, pend_ok = false;
    if (ph) {   // second RE of the held beat
        if (wr) mem[ad] = hi;
        ad++;
        ph = false;
        if (hl) { pend = true; pend_ok = pcnt == pnb; }
    } else {
        ct_pkt_t b;
        if (pk_in.read_nb(b)) {
            const ap_uint<64> d = b.data;
            if (skip) {
                if (b.last) { skip = false; hb = 0; }
            } else if (hb < 10) {
                if (hb == 5) { h_magok = d(31, 16) == 0x5155 && d(47, 40) == 0x10; h_fl = d(63, 48); }
                if (hb == 6) { h_ns = d(15, 0); h_nsok = !d[0] && d(15, 0) != 0; h_aux0(15, 0) = d(63, 48); }
                if (hb == 7) { h_aux0(31, 16) = d(15, 0); }
                if (hb == 8) {
                    const ap_uint<16> f8 = d(31, 16);
                    h_first = f8;
                    h_fit = d(47, 32) <= CT_NRE && ap_uint<17>(f8) + h_ns <= d(47, 32);
                }
                if (b.last) hb = 0;
                else if (hb == 9) {
                    const ap_uint<4> sy = h_aux0(18, 15);
                    const ap_uint<5> sl = h_aux0(14, 10);
                    const ap_uint<15> fs = (ap_uint<15>(h_aux0(9, 0)) << 5) | ap_uint<15>(sl);
                    const ap_uint<16> f0 = h_first;
                    const bool ok = h_magok && h_nsok && h_fit && sy < 14 && sl < 20;
                    if (!ok) { c_bad++; skip = true; }
                    else {
                        const ap_uint<1> bk = sl[0];
                        if (!have || fs != cur) {   // a new slot: its bank, its tag at once
                            t_slot[bk] = sl; t_fr[bk] = h_aux0(9, 0); t_done[bk] = 0; t_val[bk] = 1; up_m[bk] = 0; lo_m[bk] = 0;
                            cur = fs; have = 1;
                        }
                        pb = bk; psym = sy(1, 0); pup = h_fl[2]; plo = h_fl[3];
                        wr = sy < 3;
                        // bank * 9 828 + symbol * 3 276 + first (constants, no multiplier; symbols >= 3 are not written)
                        const ap_uint<15> so = sy(1, 0) == 0 ? ap_uint<15>(0) : sy(1, 0) == 1 ? ap_uint<15>(CT_NRE)
                                                                                         : ap_uint<15>(2 * CT_NRE);
                        ad = (bk ? ap_uint<15>(CT_BANK) : ap_uint<15>(0)) + so + f0;
                        pnb = h_ns(12, 1); pcnt = 0;
                        hb = 10;
                    }
                } else hb++;
            } else {
                if (pcnt == pnb) {   // longer than nsamps / 2: nothing written
                    if (b.last) hb = 0; else skip = true;
                } else {
                    if (wr) mem[ad] = d(31, 0);
                    hi = d(63, 32);
                    ad++; pcnt++;
                    ph = true; hl = b.last;
                    if (b.last) hb = 0;
                }
            }
        }
    }
    if (pend && pend_ok && wr) {
        ap_uint<3> u = up_m[pb], l = lo_m[pb];
        if (pup) u[psym] = 1;
        if (plo) l[psym] = 1;
        up_m[pb] = u; lo_m[pb] = l;
        const bool done = u[psym] && l[psym] && !t_done[pb][psym];
        if (done) { t_done[pb][psym] = 1; c_sym++; }
    }
    ap_uint<32> g0 = 0, g1 = 0;
    g0[31] = t_val[0]; g0(18, 16) = t_done[0]; g0(14, 5) = t_fr[0]; g0(4, 0) = t_slot[0];
    g1[31] = t_val[1]; g1(18, 16) = t_done[1]; g1(14, 5) = t_fr[1]; g1(4, 0) = t_slot[1];
    tag0 = g0; tag1 = g1; n_sym = c_sym; n_bad = c_bad;
}
