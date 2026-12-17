// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_srs.cpp: SRS generator.
#include "../common/ue_u7.h"
#define SRS_SLOTS 4
#define SRS_MAXSC 1632

void ue_srs(hls::stream<u7w_t> &jin, hls::stream<re_t> &re_out, const ap_uint<32> seq[SRS_SLOTS * SRS_MAXSC],
            ap_uint<16> fft, ap_uint<32> &pdus, ap_uint<32> &rejected) {
#pragma HLS INTERFACE mode = axis port = jin register_mode = both
#pragma HLS INTERFACE mode = axis port = re_out register_mode = both
#pragma HLS INTERFACE mode = bram port = seq storage_type = rom_1p latency = 1
#pragma HLS INTERFACE mode = s_axilite port = fft
#pragma HLS INTERFACE mode = s_axilite port = pdus
#pragma HLS INTERFACE mode = s_axilite port = rejected
#pragma HLS INTERFACE mode = ap_ctrl_hs port = return
    static ap_uint<32> n_pdu = 0, n_rej = 0;
    const ap_uint<64> w0 = jin.read().data;
    const ap_uint<64> w1 = jin.read().data;
    const ap_uint<12> first = w0(11, 0);
    const ap_uint<4> ktc = w0(15, 12);
    const ap_uint<11> msc = w0(26, 16);
    const ap_uint<4> l0 = w0(30, 27);
    const ap_uint<3> nsym = w0(33, 31);
    const ap_uint<2> slot = w0(35, 34);
    const ap_uint<16> gain = w1(15, 0);
    // checks: comb 2 / 4 / 8, 1 / 2 / 4 symbols inside the slot, the last RE inside the carrier
    const ap_uint<16> lastk = first + ap_uint<16>(ktc) * (msc - 1);
    if (!(ktc == 2 || ktc == 4 || ktc == 8) || msc == 0 || msc > SRS_MAXSC || !(nsym == 1 || nsym == 2 || nsym == 4) ||
        l0 + nsym > 14 || lastk >= fft) {
        n_rej++;
        rejected = n_rej;
        pdus = n_pdu;
        return;
    }
    const ap_uint<13> base = slot * SRS_MAXSC;
    ap_uint<3> l = 0;
    ap_uint<11> k = 0;
    ap_uint<12> sc = first;
    const ap_uint<14> total = nsym * msc;
MAP:
    for (ap_uint<14> i = 0; i < total; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 12 max = 6528
        const ap_uint<32> v = seq[base + k];
        const ap_int<16> re = gain_q610(ap_int<16>(v(15, 0)), gain), im = gain_q610(ap_int<16>(v(31, 16)), gain);
        re_out.write(mk_re(l0 + l, sc, re, im, i == total - 1));
        if (k == msc - 1) {
            k = 0;
            l++;
            sc = first;
        } else {
            k++;
            sc += ktc;
        }
    }
    n_pdu++;
    pdus = n_pdu;
    rejected = n_rej;
}
