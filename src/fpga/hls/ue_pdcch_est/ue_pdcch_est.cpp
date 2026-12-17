// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdcch_est.cpp: PDCCH: channel estimation, matched filter and LLRs of one CORESET symbol.
// ue_pdcch_est: PDCCH DMRS channel estimate, RE extraction, channel level, matched filter, LLR clip for one CORESET
// symbol; OAI reference: nr_rx_pdcch_symbol (NR_UE_TRANSPORT/dci_nr.c:265-341), nr_pdcch_channel_estimation
// (NR_UE_ESTIMATION/nr_dl_channel_estimation.c:686-760, CH_INTERP 0), nr_gold_pdcch (NR_REFSIG/refsig.c:89),
// get_modulated (NR_REFSIG/nr_dmrs_rx.c:30), nr_pdcch_extract_rbs_single (dci_nr.c:177), signal_energy_nodc
// (TOOLS/signal_energy.c:50-91, the AVX2 path of this workstation), log2_approx, mult_cpx_conj_vector
// (sse_intrin.h:168), nr_pdcch_llr (dci_nr.c:161). The integer float lanes (rne24), log2_approx and roundf_i are the
// O-DU's du_pusch_eq, the Gold jump tables are scripts/u6_tables.py.
//
// In plain words. The block gets the n_rb * 12 REs of the CORESET in one OFDM symbol, lowest RE first.
//   Pass 1 (one RE per clock):
//     - RE 1, 5, 9 of each RB are pilots. Each is multiplied by the known (conjugated) QPSK pilot, >> 15, cut to
//       16 bit; the three are summed, divided by 3 (rounding towards zero) and the two low bits are cleared (OAI's
//       mulhi with 16384, then << 2). This one value h is the channel of the whole RB.
//     - the other 9 REs of the RB are stored.
//     - channel level: |h|^2 of every stored RE (9 per RB), summed in OAI's float order: 8 lanes, then 4, one 4-lane
//       step if 4 or more values are left, the horizontal sum, then the last values one by one.
//   Level: avg = roundf(sum / (n_rb * 9)); log2_maxh = log2_approx(avg) / 2 + 5.
//   Pass 2 (4 REs per clock): conj(h) * y >> log2_maxh, saturated to 16 bit, clipped to [-32, 31] -> LLRs.
// Interfaces: cmd_in (3 words, ue_u6.h), re_in (n_rb * 12 REs), llr_out (ceil(n_rb * 9 / 4) beats of 4 REs), sts_out
// (2 words: avg; log2_maxh). Sequential block (ap_ctrl_hs), one symbol per start.
#include "../common/ue_u6.h"
#include "../common/u6_tables.h"
#include "../common/u6_rne24.h"

#ifndef __SYNTHESIS__
#include <vector>
struct upe_probe_t {
    int n_rb;
    std::vector<short> h;        // 2 per RB (C-c)
    std::vector<short> y;        // 2 per data RE (rxF_ext)
    std::vector<short> comp;     // 2 per data RE (C-d)
    long avg;
    int log2_maxh;
    long cycles;
};
upe_probe_t upe_probe;
#endif

namespace upe {
typedef ap_int<16> s16;
static inline ap_uint<31> gmat(const ap_uint<31> m[31], ap_uint<31> x) {
#pragma HLS INLINE
    ap_uint<31> y;
    for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
        y[k] = (m[k] & x).xor_reduce();
    }
    return y;
}
// OAI log2_approx (PHY/TOOLS/log2_approx.c:7-20): msb + 1 if x > floor(2^31.5) >> clz, else msb; 0 -> 0
static inline ap_uint<6> log2_approx(ap_uint<32> x) {
#pragma HLS INLINE
    ap_uint<5> msb = 0;
    for (int b = 0; b < 32; b++) {
#pragma HLS UNROLL
        if (x[b]) msb = b;
    }
    ap_uint<32> th = ap_uint<32>(3037000499u) >> (31 - msb);
    if (x == 0) return 0;
    return x > th ? ap_uint<6>(msb + 1) : ap_uint<6>(msb);
}
// roundf (half away from zero) of a float, exactly, as an integer (|q| < 2^40 here)
static inline ap_int<42> roundf_i(float q) {
#pragma HLS INLINE
    union { float f; unsigned int u; } cv;
    cv.f = q;
    ap_uint<32> b = cv.u;
    ap_uint<8> e = b(30, 23);
    ap_uint<24> m = (ap_uint<24>(1) << 23) | ap_uint<24>(b(22, 0));
    ap_uint<41> r = 0;
    if (e < 126) r = 0;
    else if (e >= 150) r = ap_uint<41>(m) << (e - 150);
    else {
        ap_uint<5> sh = 150 - e;                           // 1..24
        ap_uint<24> ip = m >> sh;
        ap_uint<1> half = (m >> (sh - 1)) & 1;
        r = ap_uint<41>(ip) + half;
    }
    return b[31] ? ap_int<42>(-ap_int<42>(r)) : ap_int<42>(r);
}
static inline s16 sat16(ap_int<34> v) {
#pragma HLS INLINE
    return v > 32767 ? s16(32767) : v < -32768 ? s16(-32768) : s16(v);
}
static inline ap_int<6> clip6(s16 v) {
#pragma HLS INLINE
    return v > 31 ? ap_int<6>(31) : v < -32 ? ap_int<6>(-32) : ap_int<6>(v);
}
} // namespace upe

void ue_pdcch_est(hls::stream<u6_w32> &cmd_in, hls::stream<u6_re_t> &re_in, hls::stream<u6_llr4_t> &llr_out,
                  hls::stream<u6_w32> &sts_out) {
#pragma HLS INTERFACE axis port = cmd_in
#pragma HLS INTERFACE axis port = re_in
#pragma HLS INTERFACE axis port = llr_out
#pragma HLS INTERFACE axis port = sts_out
    using namespace upe;
    static ap_uint<32> ybuf[4][608];        // data REs: entry e at [e % 4][e / 4] (4 per clock in pass 2)
#pragma HLS ARRAY_PARTITION variable = ybuf dim = 1 type = complete
    static ap_uint<32> hbE[136], hbO[136];  // h of RB r: even RBs / odd RBs at [r / 2] (pass 2 needs RB r and r + 1 together)

    const u6_w32 c0 = cmd_in.read();
    const ap_uint<31> cinit = cmd_in.read();
    (void)cmd_in.read();
    const ap_uint<9> n_rb = c0(8, 0), pil_rb = c0(24, 16);
    const ap_uint<12> n_re = n_rb * 9;      // <= 2430
    // ---- Gold: 1600 warm-up steps by one matrix, then 6 sequence bits per RB before the CORESET's first pilot
    ap_uint<31> x1 = U6_X1_1600, x2 = gmat(U6_J2_1600, cinit);
GJ:
    for (int j = 0; j < 9; j++) {
#pragma HLS PIPELINE II = 1
        if (pil_rb[j]) { x1 = gmat(U6_J1_RB[j], x1); x2 = gmat(U6_J2_RB[j], x2); }
    }
    // ---- pass 1
    // level registers: [0..7] the 8 float lanes (exact integers, rne24 = the float rounding), [8..13] the up to 6
    // values after the last full group of 8 (already converted)
    ap_int<44> lreg[16];
LZ:
    for (int j = 0; j < 16; j++) {
#pragma HLS PIPELINE II = 1
        lreg[j] = 0;
    }
    const ap_uint<12> len8 = n_re & ~ap_uint<12>(7);
    ap_int<18> sr = 0, si = 0;
    ap_uint<4> pos = 0;                     // RE in the RB
    ap_uint<9> rb = 0;
    ap_uint<12> ye = 0;                     // data RE count
    ap_uint<12> le = 0;                     // level value count
    ap_int<33> lv = 0;                      // |h|^2 of the RB whose 9 level values are being added
    ap_uint<4> lcnt = 0;                    // level values of that RB still to add
    const ap_uint<13> n12 = n_rb * 12;
P1:
    for (int k = 0; k < 3240 + 10; k++) {
#pragma HLS PIPELINE II = 1
// a lane is used again 8 level values later, and at most one value is added per clock: the add may take up to 8 clocks
#pragma HLS DEPENDENCE variable = lreg type = inter direction = RAW distance = 8 dependent = true
        if (k >= n12 + 10) break;           // 10 more rounds: the last RB's 9 level values
        // level: one value per clock (value le of the symbol = RB le / 9)
        if (lcnt != 0) {
            const ap_int<44> x = rne24(ap_int<44>(lv));          // cvtepi32_ps
            const bool tl = le >= len8;
            const ap_uint<4> ix = tl ? ap_uint<4>(8 + ap_uint<3>(le - len8)) : ap_uint<4>(le(2, 0));
            const ap_int<44> old = lreg[ix];
            lreg[ix] = tl ? x : rne24(old + x);
            le++;
            lcnt--;
        }
        if (k < n12) {
            const u6_re_t re = re_in.read();
            const s16 xr = s16(re(15, 0)), xi = s16(re(31, 16));
            if (pos == 1 || pos == 5 || pos == 9) {
                // pilot (already conjugated): r = b0 ? -23170 : 23170, i = b1 ? 23170 : -23170
                const ap_uint<1> b0 = x1[0] ^ x2[0], b1 = x1[1] ^ x2[1];
                for (int t = 0; t < 2; t++) {
                    const ap_uint<1> n1b = x1[3] ^ x1[0], n2b = x2[3] ^ x2[2] ^ x2[1] ^ x2[0];
                    x1 = (x1 >> 1) | (ap_uint<31>(n1b) << 30);
                    x2 = (x2 >> 1) | (ap_uint<31>(n2b) << 30);
                }
                const bool ipos = b1;
                // (p.r x.r - p.i x.i) >> 15 and (p.r x.i + p.i x.r) >> 15, cut to int16 (c16mulShift)
                const ap_int<18> ar = (b0 ? ap_int<18>(-xr) : ap_int<18>(xr)) - (ipos ? ap_int<18>(xi) : ap_int<18>(-xi));
                const ap_int<18> ai = (b0 ? ap_int<18>(-xi) : ap_int<18>(xi)) + (ipos ? ap_int<18>(xr) : ap_int<18>(-xr));
                const ap_int<34> pr = ar * ap_int<16>(23170), pi = ai * ap_int<16>(23170);
                const s16 chr = s16(pr >> 15), chi = s16(pi >> 15);
                const ap_int<18> nr = sr + chr, ni = si + chi;
                if (pos == 9) {
                    s16 hr = s16(nr / 3), hi = s16(ni / 3);         // C division: towards zero
                    hr(1, 0) = 0; hi(1, 0) = 0;                     // mulhi(x, 16384) << 2
                    ap_uint<32> hw = 0;
                    hw(15, 0) = hr; hw(31, 16) = hi;
                    if (rb[0]) hbO[rb >> 1] = hw; else hbE[rb >> 1] = hw;
                    const ap_int<33> e2 = hr * hr + hi * hi;        // madd_epi16: wraps at 2^31
                    lv = ap_int<32>(e2);
                    lcnt = 9;
                    sr = 0; si = 0;
#ifndef __SYNTHESIS__
                    upe_probe.h.push_back((short)hr); upe_probe.h.push_back((short)hi);
#endif
                } else { sr = nr; si = ni; }
            } else {
                ybuf[ye(1, 0)][ye >> 2] = re;
                ye++;
#ifndef __SYNTHESIS__
                upe_probe.y.push_back((short)xr); upe_probe.y.push_back((short)xi);
#endif
            }
            if (pos == 11) { pos = 0; rb++; } else pos++;
        }
    }
    // ---- level: fold 8 -> 4 lanes, one 4-lane step, horizontal sum, scalar tail: one float adder (rne24), 13 steps
    const ap_uint<3> rem = n_re(2, 0);      // values after the last full group of 8: 0, 2, 4, 6
    const bool sse = rem >= 4, sc2 = rem[1];
    const ap_uint<4> t0 = sse ? 12 : 8;     // the last two values (added one by one to the float sum)
FIN:
    for (int st = 0; st < 13; st++) {
        ap_uint<4> d, a, b;
        bool en = true;
        if (st < 4) { d = st; a = st + 4; b = st; }                                   // acc128 = hi half + lo half
        else if (st < 8) { d = st - 4; a = st - 4; b = st + 4; en = sse; }            // the 4-lane step
        else if (st == 8) { d = 0; a = 0; b = 2; }                                    // sum2 = acc128 + movehl
        else if (st == 9) { d = 1; a = 1; b = 3; }
        else if (st == 10) { d = 0; a = 0; b = 1; }                                   // sum1
        else if (st == 11) { d = 0; a = 0; b = t0; en = sc2; }                        // scalar tail
        else { d = 0; a = 0; b = t0 + 1; en = sc2; }
        if (en) {
            const ap_int<44> va = lreg[a], vb = lreg[b];
            lreg[d] = rne24(va + vb);
        }
    }
    const ap_int<44> acc = lreg[0];
    const float fq = (float)acc.to_int64() / (float)n_re.to_int();      // exact conversions (acc is rne24-rounded)
    const ap_int<42> avg42 = roundf_i(fq);
    const ap_uint<32> avg = ap_uint<32>(avg42);                      // (uint32_t) roundf, then int avg[]
    const ap_int<32> avgs = ap_int<32>(avg);
    const ap_uint<6> l2 = (log2_approx(ap_uint<32>(avgs)) >> 1) + 5; // log2_approx takes the unsigned value
    sts_out.write(avg);
    sts_out.write(u6_w32(l2));
#ifndef __SYNTHESIS__
    upe_probe.n_rb = n_rb; upe_probe.avg = (long)(int)avgs; upe_probe.log2_maxh = l2;
    upe_probe.cycles = 3 + 9 + 2 + (long)n12 + 10 + 2 + 20 + (n_re + 3) / 4 + 6;   // model: loops + level tail (float divide)
#endif
    // ---- pass 2: 4 REs per clock
    ap_uint<9> prb = 0;
    ap_uint<4> pp = 0;                      // position of RE 4 b in its RB (0..8)
P2:
    for (int b = 0; b < 608; b++) {
#pragma HLS PIPELINE II = 1
        if (4 * b >= n_re) break;
        const ap_uint<9> prb1 = prb + 1;
        const ap_uint<32> he = hbE[prb1 >> 1], ho = hbO[prb >> 1];      // RB prb and prb + 1: one even, one odd
        const ap_uint<32> h0 = prb[0] ? ho : he, h1 = prb[0] ? he : ho;
        u6_llr4_t o = 0;
        for (int j = 0; j < 4; j++) {
            const ap_uint<32> y = ybuf[j][b];
            const ap_uint<32> h = (pp + j >= 9) ? h1 : h0;
            const s16 hr = s16(h(15, 0)), hi = s16(h(31, 16)), yr = s16(y(15, 0)), yi = s16(y(31, 16));
            const ap_int<17> nhi = hi == -32768 ? ap_int<17>(-32768) : ap_int<17>(-hi);   // sign_epi16 wraps
            const ap_int<32> mr = ap_int<32>(hr * yr + hi * yi);     // madd_epi16 (32-bit wrap)
            const ap_int<32> mi = ap_int<32>(nhi * yr + hr * yi);
            const s16 cr = sat16(mr >> l2), ci = sat16(mi >> l2);    // srai, packs_epi32
            const bool valid = 4 * b + j < n_re;
            o(12 * j + 5, 12 * j) = valid ? clip6(cr) : ap_int<6>(0);
            o(12 * j + 11, 12 * j + 6) = valid ? clip6(ci) : ap_int<6>(0);
#ifndef __SYNTHESIS__
            if (valid) { upe_probe.comp.push_back((short)cr); upe_probe.comp.push_back((short)ci); }
#endif
        }
        llr_out.write(o);
        if (pp + 4 >= 9) { pp = pp + 4 - 9; prb = prb1; } else pp = pp + 4;
    }
}
