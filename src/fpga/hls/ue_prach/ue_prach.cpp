// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_prach.cpp: PRACH generator (frequency domain).
#include "../common/ue_u7.h"
#define PR_NZC 139
#define PR_ROOTS 64
#define PR_DFTMAX 4096
typedef ap_axiu<32, 0, 0, 0> smp_t;

void ue_prach(hls::stream<u7w_t> &jin, hls::stream<smp_t> &bins, const ap_uint<32> xu[PR_ROOTS * PR_NZC],
              const ap_uint<32> ru[PR_NZC], ap_uint<16> amp, ap_uint<32> &preambles, ap_uint<32> &rejected) {
#pragma HLS INTERFACE mode = axis port = jin register_mode = both
#pragma HLS INTERFACE mode = axis port = bins register_mode = both
#pragma HLS INTERFACE mode = s_axilite port = amp
#pragma HLS INTERFACE mode = s_axilite port = preambles
#pragma HLS INTERFACE mode = s_axilite port = rejected
#pragma HLS INTERFACE mode = bram port = xu storage_type = rom_1p latency = 1
#pragma HLS INTERFACE mode = bram port = ru storage_type = rom_1p latency = 1
#pragma HLS INTERFACE mode = ap_ctrl_hs port = return
    static ap_uint<32> binram[PR_DFTMAX];
#pragma HLS BIND_STORAGE variable = binram type = ram_s2p impl = bram latency = 2
    static ap_uint<32> n_pre = 0, n_rej = 0;
    ap_uint<64> w[3];
    for (int i = 0; i < 3; i++) {
#pragma HLS PIPELINE II = 1
        w[i] = jin.read().data;
    }
    const ap_uint<6> root = w[0](5, 0);
    const ap_uint<8> shift = w[0](15, 8);
    const ap_uint<12> k0 = w[0](27, 16);
    const ap_uint<2> dcode = w[0](29, 28);
    const ap_uint<16> gain = w[2](15, 0);
    const ap_uint<13> dftlen = dcode == 0 ? 4096 : dcode == 1 ? 2048 : 1024;
    if (dcode == 3 || shift >= PR_NZC || k0 >= dftlen) {
        n_rej++;
        rejected = n_rej;
        preambles = n_pre;
        return;
    }
    ap_uint<12> k = k0;
    ap_uint<8> off2 = 0;
    const ap_uint<14> base = root * PR_NZC;
MAP:
    for (int n = 0; n < PR_NZC; n++) {
#pragma HLS PIPELINE II = 1
        const ap_uint<32> x = xu[base + n];
        const ap_uint<32> r = ru[off2];
        const ap_int<16> xr = x(15, 0), xi = x(31, 16), rr = r(15, 0), ri = r(31, 16);
        const ap_int<16> tr = ap_int<16>((ap_int<32>(xr) * ap_int<17>(amp)) >> 15);   // c16xmulConstShift
        const ap_int<16> ti = ap_int<16>((ap_int<32>(xi) * ap_int<17>(amp)) >> 15);
        const ap_int<16> pr = ap_int<16>((ap_int<33>(tr) * rr - ap_int<33>(ti) * ri) >> 15);   // c16mulShift
        const ap_int<16> pi = ap_int<16>((ap_int<33>(tr) * ri + ap_int<33>(ti) * rr) >> 15);
        ap_uint<32> o;
        o(15, 0) = ap_uint<16>(gain_q610(pr, gain));
        o(31, 16) = ap_uint<16>(gain_q610(pi, gain));
        binram[k] = o;
        k = (k + 1 == dftlen) ? ap_uint<12>(0) : ap_uint<12>(k + 1);
        off2 = (off2 + shift >= PR_NZC) ? ap_uint<8>(off2 + shift - PR_NZC) : ap_uint<8>(off2 + shift);
    }
OUT:
    for (int i = 0; i < dftlen; i++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 1024 max = 4096
        smp_t s;
        s.data = binram[i];
        binram[i] = 0;
        s.keep = -1;
        s.strb = -1;
        s.last = (i == dftlen - 1);
        bins.write(s);
    }
    n_pre++;
    preambles = n_pre;
    rejected = n_rej;
}
