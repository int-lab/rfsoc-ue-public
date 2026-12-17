// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdcch_cand.cpp: PDCCH: one candidate's LLRs, de-interleaved, descrambled and rate-recovered.
// ue_pdcch_cand: LLR buffer, REG-bundle de-interleaving of one candidate, descrambling, polar rate recovery.
// OAI reference: nr_pdcch_demapping_deinterleaving (NR_UE_TRANSPORT/dci_nr.c:54-158),
// nr_pdcch_unscrambling (dci_nr.c:427-444), nr_polar_rate_matching_int16 (nrPolar_tools/nr_polar_decoder.c:585-607)
// with the rate-matching pattern of nr_polar_init (TS 38.212 5.4.1).
//
// In plain words. Two commands (ue_u6.h):
//   LOAD: store the LLRs of one CORESET symbol (from ue_pdcch_est) in row "sym" of the LLR buffer.
//   DEC : make the decoder input d~ of one candidate (aggregation level L, first CCE) for one DCI size A:
//     1. which REG bundles belong to the candidate. Not interleaved: bundles CCE .. CCE + L - 1 (6 REGs each).
//        Interleaved: bundle j of the CORESET sits at f(j) = (r C + c + n_shift) mod (N_REG / Lb), j = c R + r.
//        OAI copies a candidate's bundles in rising order of f, so the block walks f = 0, 1, 2, ... once, computes
//        the inverse j(f) with counters and keeps the f that fall into the candidate (at most 48).
//     2. copy: for every symbol of the CORESET, for every kept bundle, its Lb / duration RBs x 9 REs, one RE (two
//        LLRs) per clock. This is OAI's e_rx (test point C-f).
//     3. descrambling with the Gold sequence of c_init (sign flip, test point C-g); the 1600 warm-up steps are one
//        matrix product (scripts/u6_tables.py).
//     4. rate recovery: LLR i goes to position J((i + offset) mod N) of d~ (J = sub-block interleaver). Repetition
//        (E >= N): values that meet at one position are added. Puncturing: positions without an LLR are 0.
//        Shortening: they are 32767. The I LLRs always land on even positions and the Q LLRs on odd ones, so two
//        memories take one write each per clock.
//     5. d~ goes out, 8 values per beat (N / 8 beats). Sequential block (ap_ctrl_hs), one command per start.
#include "../common/ue_u6.h"
#include "../common/u6_tables.h"

#ifndef __SYNTHESIS__
#include <vector>
struct upcd_probe_t {
    std::vector<short> e_rx;     // 2 per RE (C-f)
    std::vector<short> unscr;    // E values (C-g)
    std::vector<short> dt;       // N values (d~)
    long cycles;
};
upcd_probe_t upcd_probe;
#endif

namespace upcd {
static inline ap_uint<31> gmat(const ap_uint<31> m[31], ap_uint<31> x) {
#pragma HLS INLINE
    ap_uint<31> y;
    for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
        y[k] = (m[k] & x).xor_reduce();
    }
    return y;
}
}

void ue_pdcch_cand(hls::stream<u6_w32> &cmd_in, hls::stream<u6_llr4_t> &llr_in, hls::stream<u6_d8_t> &d_out) {
#pragma HLS INTERFACE axis port = cmd_in
#pragma HLS INTERFACE axis port = llr_in
#pragma HLS INTERFACE axis port = d_out
    using namespace upcd;
    static u6_llr4_t lbuf[3 * 608];         // LLR buffer: row = symbol of the occasion, 4 REs per word
    static ap_int<10> dE[256], dO[256];     // d~ even / odd positions (sums of up to 4 LLRs)
#pragma HLS ARRAY_PARTITION variable = dE type = cyclic factor = 4
#pragma HLS ARRAY_PARTITION variable = dO type = cyclic factor = 4
    ap_uint<9> ford[48];                    // the candidate's bundles in rising order of f

    const u6_w32 c0 = cmd_in.read();
    const ap_uint<4> typ = c0(31, 28);
    if (typ == U6_CAND_LOAD) {
        const ap_uint<12> n_re = c0(13, 0);
        const ap_uint<2> sym = c0(17, 16);
        const ap_uint<11> base = sym == 0 ? 0 : sym == 1 ? 608 : 1216;
    LD:
        for (int b = 0; b < 608; b++) {
#pragma HLS PIPELINE II = 1
            if (4 * b >= n_re) break;
            lbuf[base + b] = llr_in.read();
        }
        return;
    }
    const u6_w32 c1 = cmd_in.read();
    const ap_uint<31> cinit = cmd_in.read();
    (void)cmd_in.read();
    const ap_uint<3> alc = c0(2, 0);
    const ap_uint<8> cce = c0(15, 8);
    const ap_uint<7> A = c0(22, 16);
    const ap_uint<9> n_rb = c1(8, 0);
    const ap_uint<2> dur = c1(11, 10);
    const ap_uint<3> Lbi = c1(14, 12);
    const ap_uint<3> R = c1(18, 16);
    const ap_uint<10> nshift = c1(28, 19);
    const ap_uint<5> Lc = ap_uint<5>(1) << alc;                      // aggregation level
    const bool il = Lbi != 0;
    const ap_uint<3> Lb = il ? Lbi : ap_uint<3>(6);                  // REG bundle size 2, 3, 6
    const ap_uint<2> nbc = Lb == 6 ? 1 : Lb == 3 ? 2 : 3;            // bundles per CCE
    const ap_uint<3> Brb = Lb == 6 ? (dur == 1 ? 6 : dur == 2 ? 3 : 2) : Lb == 3 ? (dur == 3 ? 1 : 3) : (dur == 2 ? 1 : 2);   // Lb / dur
    const ap_uint<10> nreg = n_rb * dur;
    const ap_uint<9> M = Lb == 6 ? ap_uint<9>(nreg / 6) : Lb == 3 ? ap_uint<9>(nreg / 3) : ap_uint<9>(nreg / 2);   // bundles (f range)
    const ap_uint<9> ncce = nreg / 6;
    const ap_uint<9> maxb = ncce * nbc;                              // OAI's max_bundles
    const ap_uint<9> sb = cce * nbc;                                 // first bundle of the candidate
    const ap_uint<7> nbk = Lc * nbc;                                 // bundles of the candidate (<= 48)
    // C = N_regs / (R Lb) as OAI (integer division); the division runs once per command
    const ap_uint<9> C = il ? ap_uint<9>(M / R) : ap_uint<9>(0);
#ifndef __SYNTHESIS__
    upcd_probe.e_rx.clear(); upcd_probe.unscr.clear(); upcd_probe.dt.clear();
    upcd_probe.cycles = 8 + 20;
#endif
    // ---- 1. bundles in rising order of f
    ap_uint<6> nk = 0;
    if (!il) {
    ORD0:
        for (int j = 0; j < 48; j++) {
#pragma HLS PIPELINE II = 1
            if (j >= nbk) break;
            ford[j] = sb + j;
        }
        nk = nbk;
#ifndef __SYNTHESIS__
        upcd_probe.cycles += nbk;
#endif
    } else {
        // f = 0 .. maxb - 1; y = (f - n_shift) mod M = r C + c; j = c R + r
        ap_uint<10> ns = nshift;
        while (ns >= M) ns -= M;                                    // n_shift mod M (n_shift < 1024, M >= 1)
        ap_uint<9> y = ns == 0 ? ap_uint<9>(0) : ap_uint<9>(M - ns);
        ap_uint<4> r = 0;
        ap_uint<9> c = y;
        while (c >= C && C != 0) { c -= C; r++; }                   // r = y / C, c = y mod C (at most R - 1 rounds)
    ORD1:
        for (int f = 0; f < 512; f++) {
#pragma HLS PIPELINE II = 1
            if (f >= maxb) break;
            const ap_uint<12> j = c * R + r;
            const bool in = r < R && j >= sb && j < sb + nbk;       // r >= R: y beyond R C (no bundle maps there)
            if (in) { ford[nk] = f; nk++; }
            if (y + 1 == M) { y = 0; r = 0; c = 0; }
            else { y++; if (c + 1 == C) { c = 0; r++; } else c++; }
        }
#ifndef __SYNTHESIS__
        upcd_probe.cycles += maxb + 12;
#endif
    }
    // ---- polar size and rate-matching mode of (A, AL): N = 128 (AL 1), 256 (AL 2), 512 (AL >= 4)
    const ap_uint<4> n = alc == 0 ? 7 : alc == 1 ? 8 : 9;
    const ap_uint<10> N = ap_uint<10>(1) << n;
    const ap_uint<11> E = ap_uint<11>(108) << alc;
    const bool rep = alc >= 3;
    const bool shrt = alc == 0 && A >= 24;                          // K / E > 7 / 16 with K = A + 24, E = 108
    const ap_uint<10> off = (rep || shrt) ? ap_uint<10>(0) : ap_uint<10>(N - E);   // puncturing: the first N - E are dropped
    // ---- 2..4. copy, descramble, rate recovery
    ap_uint<256> wrE = 0, wrO = 0;                                  // positions written so far
    ap_uint<31> x1 = U6_X1_1600, x2 = gmat(U6_J2_1600, cinit);
    ap_uint<2> sym = 0;
    ap_uint<6> kb = 0;                                              // bundle of the candidate
    ap_uint<3> rbi = 0;                                             // RB in the bundle
    ap_uint<4> rei = 0;                                             // RE in the RB (0..8)
    ap_uint<10> yv = off;                                           // (i + offset) mod N of the I LLR
    ap_uint<12> fbase = ford[0] * Brb * 9;                          // first RE of the bundle in its symbol row
    const ap_uint<11> nre_c = ap_uint<11>(54) << alc;               // REs of the candidate
CP:
    for (int e = 0; e < 864; e++) {
#pragma HLS PIPELINE II = 1
#pragma HLS DEPENDENCE variable = dE type = inter direction = RAW distance = 32 dependent = true
#pragma HLS DEPENDENCE variable = dO type = inter direction = RAW distance = 32 dependent = true
        if (e >= nre_c) break;
        const ap_uint<12> ra = fbase + rbi * 9 + rei;               // RE in the row
        const ap_uint<11> base = sym == 0 ? 0 : sym == 1 ? 608 : 1216;
        const u6_llr4_t w = lbuf[base + (ra >> 2)];
        const ap_uint<12> re12 = w >> (12 * ra(1, 0));
        const ap_int<6> li = ap_int<6>(re12(5, 0)), lq = ap_int<6>(re12(11, 6));
        // descrambling: two sequence bits per RE
        const ap_uint<1> c0b = x1[0] ^ x2[0], c1b = x1[1] ^ x2[1];
        for (int t = 0; t < 2; t++) {
            const ap_uint<1> n1b = x1[3] ^ x1[0], n2b = x2[3] ^ x2[2] ^ x2[1] ^ x2[0];
            x1 = (x1 >> 1) | (ap_uint<31>(n1b) << 30);
            x2 = (x2 >> 1) | (ap_uint<31>(n2b) << 30);
        }
        const ap_int<7> ui = c0b ? ap_int<7>(-li) : ap_int<7>(li), uq = c1b ? ap_int<7>(-lq) : ap_int<7>(lq);
        // rate recovery: position p = J(y) = PSUB[y / B] * B + y % B, B = N / 32; y even -> p even
        const ap_uint<5> blk = yv >> (n - 5);
        const ap_uint<10> inb = yv & ap_uint<10>((ap_uint<10>(1) << (n - 5)) - 1);
        const ap_uint<10> p = (ap_uint<10>(PSUB[blk]) << (n - 5)) | inb;
        const ap_uint<8> pa = p >> 1;
        dE[pa] = wrE[pa] ? ap_int<10>(dE[pa] + ui) : ap_int<10>(ui);
        dO[pa] = wrO[pa] ? ap_int<10>(dO[pa] + uq) : ap_int<10>(uq);
        wrE[pa] = 1; wrO[pa] = 1;
        yv = yv + 2;
        if (n == 7) yv(9, 7) = 0; else if (n == 8) yv(9, 8) = 0; else yv[9] = 0;
#ifndef __SYNTHESIS__
        upcd_probe.e_rx.push_back((short)li); upcd_probe.e_rx.push_back((short)lq);
        upcd_probe.unscr.push_back((short)ui); upcd_probe.unscr.push_back((short)uq);
        upcd_probe.cycles++;
#endif
        // next RE: RE in RB, RB in bundle, bundle in candidate, symbol
        if (rei == 8) {
            rei = 0;
            if (rbi + 1 == Brb) {
                rbi = 0;
                ap_uint<6> kn = kb + 1;
                if (kn == nk) { kn = 0; sym++; }
                kb = kn;
                fbase = ford[kn] * Brb * 9;
            } else rbi++;
        } else rei++;
    }
    // ---- 5. d~ out
OUT:
    for (int b = 0; b < 64; b++) {
#pragma HLS PIPELINE II = 1
        if (b >= (N >> 3)) break;
        u6_d8_t o = 0;
        for (int j = 0; j < 4; j++) {
            const ap_uint<8> pa = 4 * b + j;
            const ap_int<16> fill = shrt ? 32767 : 0;
            const ap_int<16> ve = wrE[pa] ? ap_int<16>(dE[pa]) : fill, vo = wrO[pa] ? ap_int<16>(dO[pa]) : fill;
            o(32 * j + 15, 32 * j) = ve;
            o(32 * j + 31, 32 * j + 16) = vo;
#ifndef __SYNTHESIS__
            upcd_probe.dt.push_back((short)ve); upcd_probe.dt.push_back((short)vo);
#endif
        }
        d_out.write(o);
#ifndef __SYNTHESIS__
        upcd_probe.cycles++;
#endif
    }
}
