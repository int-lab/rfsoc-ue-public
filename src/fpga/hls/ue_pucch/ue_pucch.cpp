// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pucch.cpp: PUCCH formats 0, 1 and 2.
// One PDU per call (ap_ctrl_hs); output = RE words (common/ue_u7.h) in OAI's write order, to the grid composer; the
// PDU's gain is applied here.
//  * Sequences: base sequence (TS 38.211 Table 5.2.2.2-2, OAI's table), phasor = OAI's lround(32767 cos/sin(a n)) with
//    a = 0.5235987756 k in double (ROM from gen_pucch_tables.c), u from group / sequence hopping (OAI's
//    nr_group_sequence_hopping incl. its value-3 case = u 0), k = (m0 + m_cs + n_cs) mod 12 with n_cs from the Gold
//    sequence (c_init = hopping id) at 14*8*slot + 8*(l + l').
//  * F1: OAI's BPSK / QPSK d at (amp * 23170) >> 15, y = d * r, OCC w_i(m) with OAI's index rule (z index = number of
//    earlier odd symbols; with hopping m' 0 / 1 from the m0Hop / m1Hop tables), DMRS r * amp on even symbols.
//  * F2: Reed-Muller (32, A), A = 3 ... 11 (OAI's encodeSmallBlock + fill_pattern), scrambling c_init = RNTI 2^15 +
//    n_ID, QPSK at (amp * 23170) >> 15, data on n mod 3 != 1, DMRS on n mod 3 = 1 from c_init(slot, symbol, DMRS id)
//    bits 8 * PRB + 2 kk. Rejected (counted): F2 with A < 3 (OAI divides by zero) or A > 11, F3 / F4. Arithmetic as
//    OAI's c16mulShift / c16mulRealShift: 32-bit products, arithmetic shift (floor), int16 truncation.
#include "../common/ue_u7.h"
#include "pucch_tables.h"
#include "../common/pdsch_tables.h"

typedef ap_uint<31> gs_t;
typedef ap_int<16> s16;
struct c16 { s16 r, i; };

static gs_t mat31(const unsigned int rows[31], gs_t s) {
#pragma HLS INLINE
    gs_t r = 0;
    for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
        r[k] = (s & gs_t(rows[k])).xor_reduce();
    }
    return r;
}
static ap_uint<64> gold64(gs_t x1, gs_t x2) {
#pragma HLS INLINE
    ap_uint<64> o = 0;
    for (int j = 0; j < 64; j++) {
#pragma HLS UNROLL
        o[j] = (x1 & gs_t(G1O[j])).xor_reduce() ^ (x2 & gs_t(G2O[j])).xor_reduce();
    }
    return o;
}
// c(64 w ... 64 w + 63) for w < nw
static void gold_tab(ap_uint<31> cinit, ap_uint<64> tab[40], int nw) {
#pragma HLS INLINE off
    gs_t s1 = X1_1600, s2 = mat31(X2J, cinit);
GT:
    for (int w = 0; w < 40; w++) {
#pragma HLS PIPELINE II = 1
        if (w < nw) {
            tab[w] = gold64(s1, s2);
            s1 = mat31(G1N, s1); s2 = mat31(G2N, s2);
        }
    }
}
static ap_uint<8> bits8(const ap_uint<64> tab[40], ap_uint<12> pos) {
#pragma HLS INLINE
    const ap_uint<6> w = pos >> 6;
    const ap_uint<128> two = (tab[w + 1], tab[w]);
    return ap_uint<8>(two >> pos(5, 0));
}
static s16 mshr(ap_int<33> x) {   // (int32 sum) >> 15, cast to int16 (OAI's c16mulShift / c16mulRealShift)
#pragma HLS INLINE
    return s16(ap_int<32>(x) >> 15);
}
static c16 cmul(c16 a, c16 b) {
#pragma HLS INLINE
    c16 y;
    y.r = mshr(ap_int<33>(a.r * b.r) - ap_int<33>(a.i * b.i));
    y.i = mshr(ap_int<33>(a.r * b.i) + ap_int<33>(a.i * b.r));
    return y;
}
static c16 rmul(c16 a, ap_int<17> b) {
#pragma HLS INLINE
    c16 y;
    y.r = mshr(ap_int<33>(a.r * b));
    y.i = mshr(ap_int<33>(a.i * b));
    return y;
}

void ue_pucch(hls::stream<u7w_t> &jin, hls::stream<re_t> &re_out, ap_uint<16> amp, ap_uint<32> &pdus, ap_uint<32> &rejected)
{
#pragma HLS INTERFACE mode=axis port=jin register_mode=both
#pragma HLS INTERFACE mode=axis port=re_out register_mode=both
#pragma HLS INTERFACE mode=s_axilite port=amp bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pdus bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rejected bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=return bundle=ctrl
    static ap_uint<32> c_pdu = 0, c_rej = 0;
    ap_uint<64> w[3];
    ap_uint<2> n = 0;
    bool last = false;
RD:
    while (!last) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 3
        u7w_t x = jin.read();
        last = x.last;
        if (n < 3) w[n] = x.data;
        n++;
    }
    const ap_uint<2> fmt = w[0](1, 0);
    const ap_uint<5> slot = w[0](6, 2);
    const ap_uint<4> S = w[0](10, 7), L = w[0](14, 11);
    const bool hop = w[0][15];
    const ap_uint<2> gh = (ap_uint<2>(w[0][17]) << 1) | ap_uint<2>(w[0][16]);
    const ap_uint<4> m0 = w[0](21, 18), mcs = w[0](25, 22);
    const ap_uint<3> occ = w[0](28, 26);
    const ap_uint<5> nbit = w[0](33, 29);
    const ap_uint<9> prb0 = w[0](42, 34), prb1 = w[0](51, 43);
    const ap_uint<5> nprb = w[0](56, 52);
    const ap_uint<32> pay = w[1](31, 0);
    const ap_uint<10> hid = w[1](41, 32);
    const ap_uint<16> rnti = w[1](57, 42);
    const ap_uint<16> dsid = w[2](15, 0), msid = w[2](31, 16), gain = w[2](47, 32);
    const ap_int<17> a = ap_int<17>(ap_uint<17>(amp));
    const s16 base = s16((a * 23170) >> 15);
    bool ok = n == 3 && L >= 1 && ap_uint<5>(S) + L <= 14 && fmt <= 2;
    if (fmt == 2) ok = ok && nbit >= 3 && nbit <= 11 && nprb >= 1 && nprb <= 16 && L <= 2;
    if (fmt == 0) ok = ok && L <= 2;
    if (fmt == 1) ok = ok && L >= 4 && nbit <= 2;
    if (!ok) { c_rej++; rejected = c_rej; pdus = c_pdu; return; }

    if (fmt != 2) {
        // ---------------------------------------------------------------- F0 / F1
        ap_uint<64> tcs[40], tgh[40];
        gold_tab(hid, tcs, 38);
        gold_tab(hid / 30, tgh, 7);
        ap_uint<5> u[2];
        for (int h = 0; h < 2; h++) {
            ap_uint<5> fss = 0, fgh = 0;
            if (gh == 0 || gh == 1) fss = hid % 30;
            if (gh == 2) fss = hid % 30;
            if (gh == 1) fgh = bits8(tgh, ap_uint<12>(8 * (2 * slot + h))) % 30;
            u[h] = (fgh + fss) % 30;
        }
        c16 d = {0, 0};
        if (nbit == 1) { d.r = pay[0] ? s16(-base) : base; d.i = d.r; }
        if (nbit == 2) { d.r = pay[0] ? s16(-base) : base; d.i = pay[1] ? s16(-base) : base; }
        const ap_uint<4> half = L >> 1;
        const ap_uint<3> nd0 = hop ? NSF_D_M0HOP[L - 1] : NSF_D_NOHOP[L - 1], nd1 = NSF_D_M1HOP[L - 1];
        const ap_uint<3> nr0 = hop ? NSF_R_M0HOP[L - 1] : NSF_R_NOHOP[L - 1], nr1 = NSF_R_M1HOP[L - 1];
    SYM:
        for (ap_uint<4> l = 0; l < L; l++) {
        RE:
            for (int nn = 0; nn < 12; nn++) {
#pragma HLS PIPELINE II = 1
                const bool second = fmt == 0 ? (hop && l == 1) : (hop && l >= half);
                const ap_uint<5> uu = fmt == 0 ? u[hop ? ap_uint<1>(l[0]) : ap_uint<1>(0)] : u[second ? 1 : 0];
                const ap_uint<9> prb = second ? prb1 : prb0;
                const ap_uint<8> ncs = bits8(tcs, ap_uint<12>(112 * slot + 8 * (l + S)));
                const ap_uint<4> k = (ap_uint<9>(m0) + (fmt == 0 ? mcs : ap_uint<4>(0)) + ncs) % 12;
                const ap_uint<8> ai = k * 12 + nn;
                const c16 ang = {s16(ANG_C[ai]), s16(ANG_S[ai])};
                const c16 tb = {s16(LP_RE[uu * 12 + nn]), s16(LP_IM[uu * 12 + nn])};
                const c16 seq = cmul(ang, tb);
                c16 v;
                if (fmt == 0) {
                    v = rmul(seq, a);
                } else {
                    // z index j: odd symbols use the number of earlier odd symbols, even (DMRS) symbols too
                    const ap_uint<3> j = l >> 1;
                    const bool dat = l[0];
                    const ap_uint<3> N0 = dat ? nd0 : nr0, N1 = dat ? nd1 : nr1;
                    const bool m1 = hop && j >= N0;
                    const ap_uint<3> N = m1 ? N1 : N0, m = m1 ? ap_uint<3>(j - N0) : j;
                    const ap_uint<9> oi = ap_uint<9>(N) * 49 + occ * 7 + m;
                    const c16 wv = {s16(OCC_RE[oi]), s16(OCC_IM[oi])};
                    v = dat ? cmul(wv, cmul(seq, d)) : cmul(wv, rmul(seq, a));
                }
                re_out.write(mk_re(S + l, ap_uint<12>(prb * 12 + nn), gain_q610(v.r, gain), gain_q610(v.i, gain), l == L - 1 && nn == 11));
            }
        }
    } else {
        // ---------------------------------------------------------------- F2
        ap_uint<32> pat = 0;
        for (int j = 0; j < 11; j++) {
#pragma HLS UNROLL
            if (j < nbit && pay[j]) pat ^= ap_uint<32>(RM_BASIS[j]);
        }
        ap_uint<64> tsc[40];
        gold_tab(ap_uint<31>((ap_uint<32>(rnti) << 15) + dsid), tsc, 9);
        const ap_uint<10> nre = ap_uint<10>(nprb) * 12;
        ap_uint<10> s = 0;        // QPSK symbol index (continues over the symbols, as OAI's outSample + k)
    F2S:
        for (ap_uint<2> l = 0; l < L; l++) {
            ap_uint<64> tdm[40];
            const ap_uint<5> sym = S + l;
            const ap_uint<64> x2 = ((ap_uint<64>(1) << 17) * (ap_uint<64>(14) * slot + sym + 1) * (ap_uint<64>(2) * msid + 1) + ap_uint<64>(2) * msid) % (ap_uint<64>(1) << 31);
            gold_tab(ap_uint<31>(x2), tdm, 39);
            ap_uint<12> db = ap_uint<12>(8) * prb0;   // DMRS bit index
        F2R:
            for (ap_uint<10> e = 0; e < nre; e++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 192
                const ap_uint<4> nn = e % 12;
                c16 v;
                if (nn % 3 != 1) {
                    const ap_uint<10> b0 = 2 * s, b1 = b0 + 1;
                    const ap_uint<8> c0 = bits8(tsc, ap_uint<12>(b0)), c1 = bits8(tsc, ap_uint<12>(b1));
                    const bool t0 = pat[b0 & 31] ^ c0[0], t1 = pat[b1 & 31] ^ c1[0];
                    v.r = t0 ? s16(-base) : base; v.i = t1 ? s16(-base) : base;
                    s++;
                } else {
                    const ap_uint<8> g = bits8(tdm, db);
                    v.r = g[0] ? s16(-base) : base; v.i = g[1] ? s16(-base) : base;   // baseVal * (1 - 2c)
                    db += 2;
                }
                re_out.write(mk_re(sym, ap_uint<12>(prb0 * 12 + e), gain_q610(v.r, gain), gain_q610(v.i, gain), l == L - 1 && e == nre - 1));
            }
        }
    }
    c_pdu++;
    pdus = c_pdu; rejected = c_rej;
}
