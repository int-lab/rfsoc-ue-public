// SPDX-License-Identifier: LicenseRef-CSSL-1.0
// Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
// ue_polar_sc.cpp: PDCCH: successive-cancellation polar decoder.
//
// In plain words. The decoder gets N soft values d~ (N = 128, 256 or 512) and the information set (which of the N
// positions carry bits, the others are "frozen" = 0). It walks OAI's tree: a node of size 2s makes s values for its
// left child (F: sign * min), decodes the left child, makes s values for the right child (G: b + a or b - a,
// depending on the left child's bits), decodes the right child, and combines the bits. Sub-trees with only frozen
// positions are skipped, as in OAI. A leaf decides bit 1 if its value is <= 0.
//
// How it is built (v2, after the first C synthesis: one op per clock gave a 20 ns path).
//   - The op order is OAI's (the non-recursive form of the same walk): for leaf block k the first op is G at the
//     level of k's lowest set bit (F at the root for k = 0), then F down to the block.
//   - Levels 6..9 (child size 32..256): 8 processing elements, values in LUT RAM words of 8 x 16 bit, one word per
//     clock (OPW loop, II = 1, no feedback inside the loop).
//   - Levels 2..5 (a block of 32 leaves): all values in registers, one op per TWO clocks, one array of 16 processing
//     elements shared by the four levels.
//   - Level 1 (a pair of leaves) is one op: bit 0 from the sign rule of F, bit 1 from b + a or b - a chosen by bit 0.
//     Only the signs are needed there, so no saturation logic (saturation keeps sign and zero).
//   - Bits (OAI's beta) are kept in place: a finished node of size 2s holds (left xor right | right).
// OAI's five rules (s = child size):
//   1. F, s >= 4 (SIMD abs / min / sign): 0 if a or b is 0, else -32768 if a or b is -32768, else sign * min.
//      F, s <= 2 (scalar form): -32768 if a or b is -32768, else sign * min.
//   2. G, left child all frozen: a + b, saturated to [-32768, 32767] for s >= 8 and to [-32767, 32767] for s < 8.
//   3. G, left child decoded: b - sign(a, beta) with subs_epi16: bit 1 -> b - a; bit 0 -> b + a, but for a = -32768
//      the negation wraps and the result is sat(b + 32768).
//   4. Leaf: bit = (alpha <= 0).
//   5. Bits: (left xor right | right); an all-frozen child counts as zeros.
// Interfaces: cfg_in (word 0 = n = log2 N; then N / 32 words of the information set, bit i of word k = position 32 k
// + i), d_in (N / 8 beats of 8 values), u_out (N / 32 words of decided bits u^, frozen positions 0).
#include "../common/ue_u6.h"

#ifndef __SYNTHESIS__
long usc_cycles = 0;   // bench: clock estimate of the last decode (loop iterations + 2 per loop entry)
#endif

namespace usc {
typedef ap_int<16> s16;
enum { M_F4 = 0, M_F2 = 1, M_GA8 = 2, M_GA4 = 3, M_GB = 4 };

// One processing element: F or G of the pair (a, b). One 18-bit adder and one subtracter serve both:
//   G: t = b + a or b - a, then saturation;
//   F: sign(a) sign(b) min(|a|, |b|) without an abs: with equal signs t = b - a tells which magnitude is smaller, with
//      different signs t = b + a does; the result is +-a or +-b (one 2:1 mux, one conditional negation).
static inline s16 pe(s16 a, s16 b, ap_uint<3> mode, ap_uint<1> beta) {
#pragma HLS INLINE
    const bool am = a == -32768, bm = b == -32768, az = a == 0, bz = b == 0;
    const bool sa = a[15], sb = b[15];
    const bool isf = mode == M_F4 || mode == M_F2;
    bool gsub = mode == M_GB && (beta == 1 || am);                  // rule 3: -(-32768) wraps, so b - a also then
    // both results once; F and G pick their own (the beta bit must not sit in front of F's compare logic)
    const ap_int<18> tS = ap_int<18>(b) - ap_int<18>(a), tA = ap_int<18>(b) + ap_int<18>(a);
    const ap_int<18> t = (sa == sb) ? tS : tA;                      // F
    const ap_int<18> tg = gsub ? tS : tA;                           // G
    // F: |a| < |b| ?  equal signs: (b - a > 0) for positive, (b - a < 0) for negative values;
    //                 different signs: a >= 0 > b: a + b < 0;  a < 0 <= b: a + b > 0
    const bool tneg = t[17], tz = t == 0;
    const bool a_smaller = sa ? (sb ? tneg : (!tneg && !tz)) : (sb ? tneg : (!tneg && !tz));
    const s16 pick = a_smaller ? a : b;
    const bool pneg = a_smaller ? sb : sa;                          // times the sign of the other value
    s16 f = pneg ? s16(-pick) : pick;
    bool simd = mode == M_F4;
    if (simd && (az || bz)) f = 0;
    else if (am || bm) f = -32768;
    bool lo7 = mode == M_GA4;
    const s16 g = tg > 32767 ? s16(32767) : (lo7 ? (tg < -32767 ? s16(-32767) : s16(tg)) : (tg < -32768 ? s16(-32768) : s16(tg)));
    return isf ? f : g;
}
static inline bool dec18(ap_int<18> t) {
#pragma HLS INLINE
    return t <= 0;
}

// one block of 32 leaves (levels 5..1): one op, or one skipped all-frozen sub-tree, per loop round (2 clocks)
static void low32(const s16 a5[32], ap_uint<32> info, ap_uint<32> &u_o, ap_uint<32> &b_o) {
#pragma HLS INLINE
    s16 a4[16], a3[8], a2[4], a1[2];
#pragma HLS ARRAY_PARTITION variable = a4 complete
#pragma HLS ARRAY_PARTITION variable = a3 complete
#pragma HLS ARRAY_PARTITION variable = a2 complete
#pragma HLS ARRAY_PARTITION variable = a1 complete
    ap_uint<16> nf1; ap_uint<8> nf2; ap_uint<4> nf3; ap_uint<2> nf4;   // "not all frozen" per node of level 1..4
    for (int j = 0; j < 16; j++) {
#pragma HLS UNROLL
        nf1[j] = info[2 * j] | info[2 * j + 1];
    }
    for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
        nf2[j] = nf1[2 * j] | nf1[2 * j + 1];
    }
    for (int j = 0; j < 4; j++) {
#pragma HLS UNROLL
        nf3[j] = nf2[2 * j] | nf2[2 * j + 1];
    }
    for (int j = 0; j < 2; j++) {
#pragma HLS UNROLL
        nf4[j] = nf3[2 * j] | nf3[2 * j + 1];
    }
    ap_uint<32> bv = 0, uu = 0;
    ap_uint<6> i = 0;      // first leaf of the child the next op makes
    ap_uint<3> l = 5;      // level of the node the op is applied at (child = level l - 1); l = 1: the leaf pair
LOW:
    while (i < 32) {
#pragma HLS PIPELINE II = 2
#ifndef __SYNTHESIS__
        usc_cycles += 2;
#endif
        const ap_uint<5> ii = i(4, 0);
        bool cnf, lnf;
        ap_uint<16> bb;                                             // bits of the left sibling (G only)
        switch (int(l)) {
        case 5: cnf = nf4[ii(4, 4)]; lnf = nf4[0]; bb = bv(15, 0); break;
        case 4: cnf = nf3[ii(4, 3)]; lnf = nf3[ii(4, 3) ^ 1]; bb = ii[4] ? bv(23, 16) : bv(7, 0); break;
        case 3: { cnf = nf2[ii(4, 2)]; lnf = nf2[ii(4, 2) ^ 1];
                  const ap_uint<2> q = ii(4, 3);
                  bb = q == 0 ? bv(3, 0) : q == 1 ? bv(11, 8) : q == 2 ? bv(19, 16) : bv(27, 24); } break;
        case 2: { cnf = nf1[ii(4, 1)]; lnf = nf1[ii(4, 1) ^ 1];
                  const ap_uint<3> q = ii(4, 2);
                  ap_uint<2> t = 0;
                  for (int z = 0; z < 8; z++) {
#pragma HLS UNROLL
                      if (q == z) t = bv(4 * z + 1, 4 * z);
                  }
                  bb = t; } break;
        default: cnf = true; lnf = true; bb = 0; break;
        }
        const bool is_g = l == 5 ? bool(ii[4]) : l == 4 ? bool(ii[3]) : l == 3 ? bool(ii[2]) : bool(ii[1]);
        ap_uint<2> pr = 0;                                          // the pair's bits (l = 1)
        // one array of 16 processing elements for the levels 5..2: lane j takes (a_l[j], a_l[j + s]); the lanes
        // above the level's width compute on level-5 values and are not stored
        s16 r[16];
        const ap_uint<3> md = !is_g ? ap_uint<3>(l == 2 ? M_F2 : M_F4) : !lnf ? ap_uint<3>(l >= 4 ? M_GA8 : M_GA4) : ap_uint<3>(M_GB);
        for (int j = 0; j < 16; j++) {
#pragma HLS UNROLL
            s16 x = a5[j], y = a5[j + 16];
            if (j < 8 && l == 4) { x = a4[j]; y = a4[j + 8]; }
            if (j < 4 && l == 3) { x = a3[j]; y = a3[j + 4]; }
            if (j < 2 && l == 2) { x = a2[j]; y = a2[j + 2]; }
            r[j] = pe(x, y, md, bb[j]);
        }
        if (cnf) {
            switch (int(l)) {
            case 5: for (int j = 0; j < 16; j++) a4[j] = r[j]; break;
            case 4: for (int j = 0; j < 8; j++) a3[j] = r[j]; break;
            case 3: for (int j = 0; j < 4; j++) a2[j] = r[j]; break;
            case 2: for (int j = 0; j < 2; j++) a1[j] = r[j]; break;
            default: {
                // leaf pair: u0 = (F2(a, b) <= 0), u1 = (G <= 0); saturation does not change sign or zero
                const s16 a = a1[0], b = a1[1];
                const ap_uint<32> ish = info >> (ap_uint<5>(ii) & ap_uint<5>(30));
                const bool i0 = ish[0], i1 = ish[1];
                const bool am = a == -32768, bm = b == -32768;
                const bool u0 = i0 && (am || bm || a == 0 || b == 0 || a[15] != b[15]);
                const bool sub = i0 && (u0 || am);                  // rule 3 (rule 2 = plain a + b when leaf 0 is frozen)
                const ap_int<18> t = sub ? ap_int<18>(b) - ap_int<18>(a) : ap_int<18>(b) + ap_int<18>(a);
                const bool u1 = i1 && dec18(t);
                pr[0] = u0; pr[1] = u1;
            } break;
            }
        }
        if (cnf && l > 1) {
            l = l - 1;                                              // go down
        } else {
            // the child [i, i + sz) is finished (the decided pair, or an all-frozen sub-tree = zeros)
            const ap_uint<6> sz = l == 1 ? ap_uint<6>(2) : ap_uint<6>(ap_uint<6>(1) << (l - 1));
            const ap_uint<6> hi = i + sz;
            ap_uint<32> nb = bv;
            if (l == 1) {
                ap_uint<32> pm = 0, pu = 0, pb = 0;                 // the pair's two positions; bits; bits in place
                for (int z = 0; z < 16; z++) {
#pragma HLS UNROLL
                    const bool here = ii(4, 1) == z;
                    pm[2 * z] = here; pm[2 * z + 1] = here;
                    pu[2 * z] = pr[0]; pu[2 * z + 1] = pr[1];
                    pb[2 * z] = pr[0] ^ pr[1];                      // in place: (bit 1 | bit 0 xor bit 1)
                    pb[2 * z + 1] = pr[1];
                }
                uu = uu | (pu & pm);
                nb = (bv & ~pm) | (pb & pm);
            }
            const ap_uint<3> lc = l == 1 ? ap_uint<3>(1) : ap_uint<3>(l - 1);   // level of the finished child
            for (int m = 1; m < 5; m++) {
#pragma HLS UNROLL
                {                           // every node of level m + 1 that ends at hi: left ^= right
            }
                const int s = 1 << m;
                const bool act = m >= int(lc) && (hi & ap_uint<6>(2 * s - 1)) == 0;
                const ap_uint<5> q = ap_uint<5>((hi >> (m + 1)) - 1);
                ap_uint<32> mask = 0;
                for (int p = 0; p < 32; p++) {
#pragma HLS UNROLL
                    mask[p] = act && !((p >> m) & 1) && q == (p >> (m + 1));
                }
                nb = nb ^ ((nb >> s) & mask);
            }
            bv = nb;
            i = hi;
            ap_uint<3> t = 5;                                       // lowest set bit of hi -> the level of the next G
            for (int b = 4; b >= 1; b--) {
#pragma HLS UNROLL
                if (hi[b]) t = b;
            }
            l = t + 1;
        }
    }
    u_o = uu;
    b_o = bv;
}
} // namespace usc

void ue_polar_sc(hls::stream<u6_w32> &cfg_in, hls::stream<u6_d8_t> &d_in, hls::stream<u6_w32> &u_out) {
#pragma HLS INTERFACE axis port = cfg_in
#pragma HLS INTERFACE axis port = d_in
#pragma HLS INTERFACE axis port = u_out
    using namespace usc;
    // alpha of the node of level 9 / 8 / 7 / 6: words of 16 values, lower and upper half separate (F / G read a pair)
    // alpha of the nodes of level 9 / 8 / 7 / 6 in words of 8 values: one LUT RAM for the lower halves and one for
    // the upper halves (F / G read a pair); a level's words start at OFF(level): level 9: 0..31, level 8: 32..47,
    // level 7: 48..55, level 6: 56..59. An op reads level l and writes level l - 1, so reads and writes of one OPW
    // loop never meet at one address (the DEPENDENCE pragmas below state this).
    static ap_uint<128> ALo[64], AHi[64];
#pragma HLS BIND_STORAGE variable = ALo type = ram_s2p impl = lutram
#pragma HLS BIND_STORAGE variable = AHi type = ram_s2p impl = lutram
    s16 a5[32];
#pragma HLS ARRAY_PARTITION variable = a5 complete
    ap_uint<32> infow[16], BW[16];
#pragma HLS ARRAY_PARTITION variable = infow complete
#pragma HLS ARRAY_PARTITION variable = BW complete

    const ap_uint<4> n = ap_uint<4>(cfg_in.read());                 // 7, 8, 9
    const ap_uint<5> nblk = ap_uint<5>(1) << (n - 5);               // 4, 8, 16 blocks of 32 leaves
    ap_uint<16> nf5 = 0;
#ifndef __SYNTHESIS__
    usc_cycles = 3;
#endif
CFG:
    for (int b = 0; b < 16; b++) {
#pragma HLS PIPELINE II = 1
        if (b >= nblk) break;
        const u6_w32 w = cfg_in.read();
        infow[b] = w;
        nf5[b] = w != 0;
#ifndef __SYNTHESIS__
        usc_cycles++;
#endif
    }
    ap_uint<8> nf6; ap_uint<4> nf7; ap_uint<2> nf8;
    for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
        nf6[j] = nf5[2 * j] | nf5[2 * j + 1];
    }
    for (int j = 0; j < 4; j++) {
#pragma HLS UNROLL
        nf7[j] = nf6[2 * j] | nf6[2 * j + 1];
    }
    for (int j = 0; j < 2; j++) {
#pragma HLS UNROLL
        nf8[j] = nf7[2 * j] | nf7[2 * j + 1];
    }

LOAD:
    for (int bt = 0; bt < 64; bt++) {
#pragma HLS PIPELINE II = 1
        if (bt >= nblk * 4) break;
        const ap_uint<128> wd = d_in.read();                        // one beat = one word of 8 values
        const ap_uint<7> H = ap_uint<7>(nblk) << 1;                 // words per half of the root: 32, 16, 8
        const ap_uint<6> off = n == 9 ? 0 : n == 8 ? 32 : 48;
        if (bt >= H) AHi[ap_uint<6>(off + (bt - H))] = wd; else ALo[ap_uint<6>(off + bt)] = wd;
#ifndef __SYNTHESIS__
        usc_cycles++;
#endif
    }

BLK:
    for (int k = 0; k < 16; k++) {
        if (k >= nblk) break;
        const ap_uint<4> kk = k;
        ap_uint<4> ls = n;                                           // level of the first op of this descent
        if (k != 0) ls = kk[0] ? 6 : kk[1] ? 7 : kk[2] ? 8 : 9;      // 6 + lowest set bit of k
        bool live = true;
    DESC:
        for (int l = ls; l >= 6; l--) {                              // only the ops of this descent cost clocks
            if (!live) break;
            const ap_uint<4> c = kk >> (l - 6);                      // child index at level l - 1
            bool cnf, lnf;
            switch (l) {
            case 9: cnf = nf8[c(0, 0)]; lnf = nf8[c(0, 0) ^ 1]; break;
            case 8: cnf = nf7[c(1, 0)]; lnf = nf7[c(1, 0) ^ 1]; break;
            case 7: cnf = nf6[c(2, 0)]; lnf = nf6[c(2, 0) ^ 1]; break;
            default: cnf = nf5[c]; lnf = nf5[c ^ 1]; break;
            }
            if (!cnf) { live = false; break; }
            const bool is_g = c[0];
            const ap_uint<3> md = is_g ? (lnf ? M_GB : M_GA8) : M_F4;
            const ap_uint<6> W = ap_uint<6>(1) << (l - 4);          // 8-value words of the child
            const ap_uint<4> fl = ap_uint<4>((c ^ 1) << (l - 6));    // first block of the left sibling
#ifndef __SYNTHESIS__
            usc_cycles += 2;
#endif
            const ap_uint<6> roff = l == 9 ? 0 : l == 8 ? 32 : l == 7 ? 48 : 56;   // OFF(l)
            const ap_uint<6> woff = l == 9 ? 32 : l == 8 ? 48 : 56;                 // OFF(l - 1)
            const ap_uint<6> Hc = W >> 1;                           // words per half of the child
        OPW:
            for (int w = 0; w < 32; w++) {
#pragma HLS PIPELINE II = 1
#pragma HLS DEPENDENCE variable = ALo type = inter dependent = false
#pragma HLS DEPENDENCE variable = AHi type = inter dependent = false
                if (w >= W) break;
                const ap_uint<128> av = ALo[ap_uint<6>(roff + w)], bv = AHi[ap_uint<6>(roff + w)];
                const ap_uint<32> be32 = BW[ap_uint<4>(fl + (w >> 2))];
                const ap_uint<2> bq = w & 3;
                const ap_uint<8> be = bq == 0 ? be32(7, 0) : bq == 1 ? be32(15, 8) : bq == 2 ? be32(23, 16) : be32(31, 24);
                ap_uint<128> o;
                for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
                    const s16 r = pe(s16(av(16 * j + 15, 16 * j)), s16(bv(16 * j + 15, 16 * j)), md, be[j]);
                    o(16 * j + 15, 16 * j) = r;
                    if (l == 6) for (int q = 0; q < 4; q++) if (bq == q) a5[8 * q + j] = r;
                }
                if (l != 6) {
                    if (w >= Hc) AHi[ap_uint<6>(woff + (w - Hc))] = o; else ALo[ap_uint<6>(woff + w)] = o;
                }
#ifndef __SYNTHESIS__
                usc_cycles++;
#endif
            }
        }
        ap_uint<32> u32 = 0, b32 = 0;
        if (live) {
#ifndef __SYNTHESIS__
            usc_cycles += 2;
#endif
            low32(a5, infow[kk], u32, b32);
        }
        u_out.write(u32);
        // bits in place: block k, then every node of level 6 + m that ends with block k: left ^= right
        ap_uint<32> nb[16];
        for (int b = 0; b < 16; b++) {
#pragma HLS UNROLL
            nb[b] = (b == k) ? b32 : BW[b];
        }
        for (int m = 0; m < 4; m++) {
#pragma HLS UNROLL
            const int s = 1 << m;
            const bool act = (kk & ap_uint<4>(2 * s - 1)) == ap_uint<4>(2 * s - 1);   // bits 0..m of k are ones
            for (int b = 0; b < 16; b++) {
#pragma HLS UNROLL
                if (!((b >> m) & 1) && act && (b >> (m + 1)) == (kk >> (m + 1))) nb[b] = nb[b] ^ nb[b + s];
            }
        }
        for (int b = 0; b < 16; b++) {
#pragma HLS UNROLL
            BW[b] = nb[b];
        }
#ifndef __SYNTHESIS__
        usc_cycles += 2;
#endif
    }
}
