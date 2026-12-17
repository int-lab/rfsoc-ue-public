// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_idft4096_impl.h: Inverse DFT of the channel estimator: implementation.
// du_idft4096 (from the author's O-DU): implementation (template on an instance id so that a C-sim can run two instances, each with
// its own static state; the synthesis top du_idft4096() is instance 0). See du_idft4096.h. It also has a 2048-point mode.
// The mode travels with each transform: icur = the mode of the transform being input (the n2048 pin taken with its
// first sample), bm0
// bm1 = the mode of the transform held in input buffer 0 / 1, emode = the engine's (taken when P starts), opmode /
// omode = the read-out's (armed at R's start / active while the read-out runs). In 2048 mode: sample i goes to leaf
// address IDFT_LP[2i] (the standalone 2048 tree's leaf order, all < 2048), TLAST / buffer flip after 2048 samples,
// the sweeps P, A, B, C run unchanged (the E subtree = OAI's idft2048 tree; leaves outside it work on stale data,
// ignored), R copies E[k], E[k + 1024] unscaled (before the 1/sqrt2 mulhrs) to output positions k, k + 1024 and
// writes nothing to banks 4..7, and the read-out sends 2048 samples.
#ifndef DU_IDFT4096_IMPL_H
#define DU_IDFT4096_IMPL_H
#include "du_idft4096_rom.h"

namespace idft {
typedef ap_int<16> s16;
struct c16 {
    s16 r, i;
};
static inline c16 unpk(ap_uint<32> w) {
#pragma HLS INLINE
    c16 c;
    c.r = s16(w(15, 0));
    c.i = s16(w(31, 16));
    return c;
}
static inline ap_uint<32> pk(c16 c) {
#pragma HLS INLINE
    ap_uint<32> w;
    w(15, 0) = ap_uint<16>(c.r);
    w(31, 16) = ap_uint<16>(c.i);
    return w;
}
static inline s16 sat(ap_int<18> v) {
#pragma HLS INLINE
    return v > 32767 ? s16(32767) : v < -32768 ? s16(-32768) : s16(v);
}
static inline s16 adds(s16 a, s16 b) {   // _mm256_adds_epi16
#pragma HLS INLINE
    return sat(ap_int<18>(a) + ap_int<18>(b));
}
static inline s16 subs(s16 a, s16 b) {
#pragma HLS INLINE
    return sat(ap_int<18>(a) - ap_int<18>(b));
}
static inline s16 addw(s16 a, s16 b) {   // _mm256_add_epi16 (wraps)
#pragma HLS INLINE
    return s16(ap_int<17>(a) + ap_int<17>(b));
}
static inline s16 subw(s16 a, s16 b) {
#pragma HLS INLINE
    return s16(ap_int<17>(a) - ap_int<17>(b));
}
static inline s16 negw(s16 a) {          // sign_epi16 by -1: -(-32768) = -32768
#pragma HLS INLINE
    return s16(-ap_int<17>(a));
}
static inline s16 rnd15(ap_int<32> p) {  // mulhrs: (p + 0x4000) >> 15, 16-bit
#pragma HLS INLINE
    return s16((p + ap_int<32>(0x4000)) >> 15);
}
static inline s16 mulc(s16 a) {          // mulhrs(a, 23170)
#pragma HLS INLINE
    return rnd15(ap_int<32>(a) * ap_int<32>(23170));
}
static inline c16 cadds(c16 a, c16 b) { c16 r; r.r = adds(a.r, b.r); r.i = adds(a.i, b.i); return r; }
static inline c16 csubs(c16 a, c16 b) { c16 r; r.r = subs(a.r, b.r); r.i = subs(a.i, b.i); return r; }
static inline c16 caddw(c16 a, c16 b) { c16 r; r.r = addw(a.r, b.r); r.i = addw(a.i, b.i); return r; }
static inline c16 csubw(c16 a, c16 b) { c16 r; r.r = subw(a.r, b.r); r.i = subw(a.i, b.i); return r; }
static inline c16 cpj(c16 a) { c16 r; r.r = negw(a.i); r.i = a.r; return r; }   // * (+j), inverse direction
static inline c16 cmj(c16 a) { c16 r; r.r = a.i; r.i = negw(a.r); return r; }   // * (-j)
static inline c16 cmulc(c16 a) { c16 r; r.r = mulc(a.r); r.i = mulc(a.i); return r; }

// dft8x8_q15_256_dir, DFT_DIR_INVERSE, one lane (= du_idft4096.c dft8_inv)
static inline void dft8(const c16 x[8], c16 Y[8]) {
#pragma HLS INLINE
    const c16 s04 = cadds(x[0], x[4]), d04 = csubs(x[0], x[4]);
    const c16 s15 = cadds(x[1], x[5]), d15 = csubs(x[1], x[5]);
    const c16 s26 = cadds(x[2], x[6]), d26 = csubs(x[2], x[6]);
    const c16 s37 = cadds(x[3], x[7]), d37 = csubs(x[3], x[7]);
    const c16 s02 = cadds(s04, s26), d02 = csubs(s04, s26);
    const c16 s13 = cadds(s15, s37), d13 = csubs(s15, s37);
    Y[0] = cadds(s02, s13);
    Y[4] = csubs(s02, s13);
    Y[2] = cadds(d02, cpj(d13));
    Y[6] = cadds(d02, cmj(d13));
    const c16 p = cadds(d15, d37), q = csubs(d15, d37);
    const c16 bmj = cadds(d04, cpj(d26)), bpj = cadds(d04, cmj(d26));
    const c16 t1 = cmulc(cadds(q, cpj(p))), t3 = cmulc(cadds(q, cmj(p)));
    Y[1] = cadds(bmj, t1);
    Y[5] = csubs(bmj, t1);
    Y[7] = cadds(bpj, t3);
    Y[3] = csubs(bpj, t3);
}

static inline ap_uint<3> bank(ap_uint<12> a) {   // conflict-free bank of work / input address a
#pragma HLS INLINE
    ap_uint<3> b;
    b[0] = a[0] ^ a[3] ^ a[6] ^ a[9];
    b[1] = a[1] ^ a[4] ^ a[7] ^ a[10];
    b[2] = a[2] ^ a[5] ^ a[8] ^ a[11];
    return b;
}
enum { PH_IDLE = 0, PH_P = 1, PH_A = 2, PH_B = 3, PH_C = 4, PH_GAP = 5, PH_WOUT = 6 };
enum { OP_NOP = 0, OP_P = 1, OP_A = 2, OP_B = 3, OP_C = 4, OP_R = 5 };
}  // namespace idft

template <int ID>
void du_idft4096_t(hls::stream<iq_t> &in, hls::stream<iq_t> &out, ap_uint<1> out_afull, ap_uint<1> n2048, ap_uint<32> clr_seq,
                   ap_uint<32> &n_in, ap_uint<32> &n_out, ap_uint<32> &in_err, ap_uint<32> &out_lost,
                   ap_uint<32> &state) {
#pragma HLS INLINE
    using namespace idft;
    // ---------------------------------------------------------------- memories (8 banks x 512 words each)
    static ap_uint<32> IN0[8][512], IN1[8][512], WK[8][512], OB[8][512];
#pragma HLS ARRAY_PARTITION variable=IN0 complete dim=1
#pragma HLS ARRAY_PARTITION variable=IN1 complete dim=1
#pragma HLS ARRAY_PARTITION variable=WK complete dim=1
#pragma HLS ARRAY_PARTITION variable=OB complete dim=1
#pragma HLS BIND_STORAGE variable=IN0 type=ram_s2p impl=bram
#pragma HLS BIND_STORAGE variable=IN1 type=ram_s2p impl=bram
#pragma HLS BIND_STORAGE variable=WK type=ram_s2p impl=bram
#pragma HLS BIND_STORAGE variable=OB type=ram_s2p impl=bram
#pragma HLS DEPENDENCE variable=IN0 inter false
#pragma HLS DEPENDENCE variable=IN1 inter false
#pragma HLS DEPENDENCE variable=WK inter false
#pragma HLS DEPENDENCE variable=OB inter false
    static ap_uint<32> DCM[64];   // per dft64 block: the special-rounded DC term (A writes, B reads)
#pragma HLS BIND_STORAGE variable=DCM type=ram_s2p impl=lutram
#pragma HLS DEPENDENCE variable=DCM inter false
#pragma HLS ARRAY_PARTITION variable=IDFT_W128 cyclic factor=8
#pragma HLS ARRAY_PARTITION variable=IDFT_C64 complete dim=1

    // ---------------------------------------------------------------- state
    static ap_uint<32> last_clr = 0, r_in = 0, r_out = 0, r_err = 0, r_lost = 0;
    static ap_uint<12> icnt = 0;
    static ap_uint<1> isel = 0, esel = 0;
    static ap_uint<2> bst0 = 0, bst1 = 0;          // input buffer: 0 empty, 1 full, 2 owned by the engine (P, A)
    static ap_uint<3> ph = PH_IDLE, nxt = PH_IDLE;
    static ap_uint<12> cnt = 0;                    // sweep counter (P, A, B) / butterfly-pair index k (C, R)
    static ap_uint<5> nd = 0;                      // combine node 0..20 (level order)
    // registered per-node / per-level parameters of C and R (keep the sequencer's II = 1 recurrence short)
    static ap_uint<3> lvr = 0;                     // level: N = 256 << lvr
    static ap_uint<12> baser = 0, q4r = 64, q8r = 32, kend = 31;
    static ap_uint<11> srb = 0;                    // twiddle row of k = 0: N/4 - 64
    static ap_uint<1> oc_ok = 1;                   // registered: R may write (previous read-out ended or far enough)
    static ap_uint<7> gcnt = 0;
    static ap_int<32> dcr = 0, dci = 0;            // DC accumulators (A)
    static ap_uint<1> obusy = 0, opend = 0;        // read-out running / armed (starts when the previous one ended)
    static ap_uint<7> owait = 0;
    static ap_uint<12> ocnt = 0;
    // per-transform mode (1 = 2048 points)
    static ap_uint<1> icur = 0, bm0 = 0, bm1 = 0, emode = 0, opmode = 0, omode = 0;
    // Without these pragmas (syn.rtl.reset = control, the default) only the FSM / pipeline-valid bits reset: icnt and the
    // read-out count kept their values, and every later transform was the tail of one job + the head of the next until
    // the bitstream was reloaded. The counters (r_in .. r_lost, last_clr) are deliberately NOT reset: in_err must survive
    // the reset as the board's witness. Memories need no reset (every transform rewrites what it reads). No effect in C
    // simulation.
#pragma HLS RESET variable=icnt
#pragma HLS RESET variable=isel
#pragma HLS RESET variable=esel
#pragma HLS RESET variable=bst0
#pragma HLS RESET variable=bst1
#pragma HLS RESET variable=ph
#pragma HLS RESET variable=nxt
#pragma HLS RESET variable=cnt
#pragma HLS RESET variable=nd
#pragma HLS RESET variable=lvr
#pragma HLS RESET variable=baser
#pragma HLS RESET variable=q4r
#pragma HLS RESET variable=q8r
#pragma HLS RESET variable=kend
#pragma HLS RESET variable=srb
#pragma HLS RESET variable=oc_ok
#pragma HLS RESET variable=gcnt
#pragma HLS RESET variable=dcr
#pragma HLS RESET variable=dci
#pragma HLS RESET variable=obusy
#pragma HLS RESET variable=opend
#pragma HLS RESET variable=owait
#pragma HLS RESET variable=ocnt
#pragma HLS RESET variable=icur
#pragma HLS RESET variable=bm0
#pragma HLS RESET variable=bm1
#pragma HLS RESET variable=emode
#pragma HLS RESET variable=opmode
#pragma HLS RESET variable=omode

    if (clr_seq != last_clr) {
        last_clr = clr_seq;
        r_in = 0; r_out = 0; r_err = 0; r_lost = 0;
    }

    const ap_uint<1> es = esel;                    // engine buffer of this clock (A flips esel in its last clock)
    const ap_uint<1> oc_ok_n = !obusy || (ocnt > ap_uint<13>(cnt) + 3587);
    // ================================================================ input stage (natural order -> leaf layout)
    const ap_uint<1> isw = isel;                   // input buffer of this clock
    const ap_uint<2> b0s = bst0, b1s = bst1;       // buffer states at the start of the clock (input and engine both
                                                   // decide on these; they never change the same buffer in one clock)
    ap_uint<2> b0n = b0s, b1n = b1s;
    bool iw = false;
    ap_uint<3> ibk = 0; ap_uint<9> ioff = 0; ap_uint<32> idat = 0;
    {
        const bool room = isw ? (b1s == 0) : (b0s == 0);
        iq_t x;
        if (room && in.read_nb(x)) {
            // icur is this transform's mode from its second sample on; at icnt 0 the address (0) and the last test
            // (never) do not depend on the mode, so the pin is only stored there
            const ap_uint<1> im = icur;
            const ap_uint<12> a = IDFT_LP[im ? ap_uint<12>(icnt << 1) : icnt];
            const bool lst = im ? (icnt == 2047) : (icnt == 4095);
            iw = true; ibk = bank(a); ioff = a >> 3; idat = x.data;
            if (icnt == 0) icur = n2048;
            if (x.last != lst) r_err++;
            if (lst) {
                if (isw) { b1n = 1; bm1 = im; } else { b0n = 1; bm0 = im; }
                isel = ~isel;
                r_in++;
                icnt = 0;
            } else icnt++;
        }
    }

    // ================================================================ engine sequencer: one operation per clock
    ap_uint<3> op = OP_NOP;
    ap_uint<12> ra[8], wa[8];   // read / write address of each lane
#pragma HLS ARRAY_PARTITION variable=ra complete
#pragma HLS ARRAY_PARTITION variable=wa complete
    for (int i = 0; i < 8; i++) { ra[i] = 0; wa[i] = 0; }
    ap_uint<1> is128 = 0, s128 = 0;
    ap_uint<3> jj = 0;           // A: column j, B: row k
    ap_uint<6> blk = 0;          // A, B: dft64 block
    ap_uint<6> pn0 = 0;          // P: n0
    ap_uint<11> srr0 = 0, srr1 = 0;   // C, R: twiddle rows of the two butterflies
    bool start_out = false;
    switch (ph) {
    case PH_IDLE: {
        const bool full = es ? (b1s == 1) : (b0s == 1);
        if (full) {
            if (es) b1n = 2; else b0n = 2;
            ph = PH_P; cnt = 0;
            emode = es ? bm1 : bm0;
        }
    } break;
    case PH_P: {   // dft128 pre-stage: leaf cnt[8:4], group cnt[3:0]: n = n0 + {0, 2, 4, 6}, pairs (n, n + 64)
        op = OP_P;
        const ap_uint<12> base = ap_uint<12>(IDFT_L128[cnt(8, 4)]) << 7;
        const ap_uint<4> g = cnt(3, 0);
        pn0 = (ap_uint<6>(g(3, 1)) << 3) | g[0];
        for (int i = 0; i < 4; i++) {
            ra[2 * i] = base | (pn0 + 2 * i);
            ra[2 * i + 1] = base | (pn0 + 2 * i) | 64;
            wa[2 * i] = ra[2 * i];
            wa[2 * i + 1] = ra[2 * i + 1];
        }
        if (cnt == 335) { ph = PH_GAP; nxt = PH_A; cnt = 0; } else cnt++;
    } break;
    case PH_A: {   // column j of block b: read 64b + 8m + j (m = lane), write H[k][j] (k = lane)
        op = OP_A;
        blk = cnt(8, 3); jj = cnt(2, 0);
        is128 = IDFT_IS128[blk(5, 1)]; s128 = blk[0];
        for (int i = 0; i < 8; i++) {
            ra[i] = (ap_uint<12>(blk) << 6) | (ap_uint<12>(i) << 3) | jj;
            wa[i] = is128 ? ap_uint<12>((ap_uint<12>(blk(5, 1)) << 7) | (ap_uint<12>(jj) << 4) | (ap_uint<12>(i) << 1) | s128)
                          : ap_uint<12>((ap_uint<12>(blk) << 6) | (ap_uint<12>(jj) << 3) | i);
        }
        if (cnt == 511) {
            if (es) b1n = 0; else b0n = 0;
            esel = ~esel;
            ph = PH_GAP; nxt = PH_B; cnt = 0;
        } else cnt++;
    } break;
    case PH_B: {   // row k of block b: H[k][j] (j = lane) -> out[8 l + k] (l = lane), in place
        op = OP_B;
        blk = cnt(8, 3); jj = cnt(2, 0);
        is128 = IDFT_IS128[blk(5, 1)]; s128 = blk[0];
        for (int i = 0; i < 8; i++) {
            ra[i] = is128 ? ap_uint<12>((ap_uint<12>(blk(5, 1)) << 7) | (ap_uint<12>(i) << 4) | (ap_uint<12>(jj) << 1) | s128)
                          : ap_uint<12>((ap_uint<12>(blk) << 6) | (ap_uint<12>(i) << 3) | jj);
            wa[i] = ra[i];
        }
        if (cnt == 511) {
            ph = PH_GAP; nxt = PH_C; cnt = 0; nd = 0;
            lvr = 0; baser = ap_uint<12>(IDFT_NODE[0]) << 8; q4r = 64; q8r = 32; kend = 31; srb = 0;
        } else cnt++;
    } break;
    case PH_C: {   // node nd, butterflies k = cnt and k + N/8; lanes 4h + {E[k], E[k+N/4], O1[k], O3[k]}
        const ap_uint<3> lv = lvr;
        const ap_uint<12> base = baser, q4 = q4r, q8 = q8r;
        // R overwrites positions k + {0, 512, ..., 3584}: it waits until the read-out of the previous transform has
        // passed k + 3584 (or ended), so that R overlaps the read-out's tail and the core keeps 4096 clocks/transform
        // (obusy is the previous transform's read-out before R starts (cnt 0) and while this one's is still armed;
        // oc_ok is registered from the last clock with 3 positions of margin: ocnt and cnt each advance <= 1 per clock)
        const bool hold = (lv == 4) && (cnt == 0 || opend) && !oc_ok;
        op = hold ? OP_NOP : (lv == 4) ? OP_R : OP_C;
        for (int h = 0; h < 2; h++)
            for (int j = 0; j < 4; j++) {
                // base (multiple of N), k < N/8, N/8, j N/4: bit-disjoint fields -> OR, no carry chain
                ra[4 * h + j] = base | cnt | (h ? q8 : ap_uint<12>(0)) | ap_uint<12>(q4 * j);
                wa[4 * h + j] = ra[4 * h + j];
            }
        srr0 = srb + cnt;
        srr1 = srr0 + q8;
        if (lv == 4 && cnt == 0 && !hold) start_out = true;
        if (hold) {
        } else if (cnt == kend) {
            cnt = 0;
            if (lv == 4) { ph = PH_IDLE; nd = 0; }
            else {
                const ap_uint<5> n1 = nd + 1;
                const bool lvl_end = (n1 == 11 || n1 == 16 || n1 == 19 || n1 == 20);
                nd = n1;
                baser = ap_uint<12>(IDFT_NODE[n1]) << 8;
                if (lvl_end) {
                    ph = PH_GAP; nxt = (n1 == 20) ? PH_WOUT : PH_C;
                    lvr = lv + 1; q4r = q4 << 1; q8r = q8 << 1; kend = (q8 << 1) - 1; srb = ap_uint<11>((q4 << 1) - 64);
                }
            }
        } else cnt++;
    } break;
    case PH_GAP: {
        if (gcnt == IDFT_GAP - 1) { gcnt = 0; ph = nxt; } else gcnt++;
    } break;
    case PH_WOUT: {   // one transform's read-out armed at a time
        if (!opend) ph = PH_C;
    } break;
    default: ph = PH_IDLE; break;
    }

    // ================================================================ read (8 lanes -> 8 distinct banks)
    ap_uint<3> rb[8], wbk[8];
    ap_uint<9> ro[8], wo[8];
#pragma HLS ARRAY_PARTITION variable=rb complete
#pragma HLS ARRAY_PARTITION variable=wbk complete
#pragma HLS ARRAY_PARTITION variable=ro complete
#pragma HLS ARRAY_PARTITION variable=wo complete
    for (int i = 0; i < 8; i++) {
        rb[i] = bank(ra[i]); ro[i] = ra[i] >> 3;
        if (op == OP_R) { wbk[i] = wa[i] >> 9; wo[i] = wa[i](8, 0); }
        else { wbk[i] = bank(wa[i]); wo[i] = wa[i] >> 3; }
    }
    ap_uint<9> roff[8], woff[8];
    ap_uint<3> wlane[8];
#pragma HLS ARRAY_PARTITION variable=roff complete
#pragma HLS ARRAY_PARTITION variable=woff complete
#pragma HLS ARRAY_PARTITION variable=wlane complete
    for (int b = 0; b < 8; b++) {
        roff[b] = 0; woff[b] = 0; wlane[b] = 0;
        for (int i = 0; i < 8; i++) {
            if (rb[i] == b) roff[b] = ro[i];
            if (wbk[i] == b) { woff[b] = wo[i]; wlane[b] = i; }
        }
    }
    ap_uint<32> rin[8], rwk[8];
#pragma HLS ARRAY_PARTITION variable=rin complete
#pragma HLS ARRAY_PARTITION variable=rwk complete
    for (int b = 0; b < 8; b++) {
        const ap_uint<32> x0 = IN0[b][roff[b]], x1 = IN1[b][roff[b]];
        rin[b] = es ? x1 : x0;
        rwk[b] = WK[b][roff[b]];
    }
    c16 v[8];
    for (int i = 0; i < 8; i++) v[i] = unpk((op == OP_P || op == OP_A) ? rin[rb[i]] : rwk[rb[i]]);

    // ================================================================ arithmetic
    c16 Y[8];
    dft8(v, Y);                                    // A: column, B: row
    const ap_uint<6> dcb = blk;
    const c16 dcm = unpk(DCM[dcb]);
    // P operands
    c16 sP[4], dP[4];
    for (int i = 0; i < 4; i++) { sP[i] = cadds(v[2 * i], v[2 * i + 1]); dP[i] = csubs(v[2 * i], v[2 * i + 1]); }
    // P units 0..3 = dP[i] x W128(n_i); C/R units 2h = O1 x W^k / 2, 2h + 1 = O3 x W^3k / 2
    const ap_uint<64> sr0 = IDFT_SR[srr0], sr1 = IDFT_SR[srr1];
    c16 cx[7], cw[7];
    for (int u = 0; u < 7; u++) {
        c16 x, w;
        x.r = 0; x.i = 0; w.r = 0; w.i = 0;
        if (op == OP_A) { x = Y[u + 1]; w = unpk(IDFT_C64[u + 1][jj]); }
        else if (op == OP_P) { if (u < 4) { x = dP[u]; w = unpk(IDFT_W128[pn0 + 2 * u]); } }
        else if (u < 4) {
            const int h = u >> 1;
            x = v[4 * h + 2 + (u & 1)];
            const ap_uint<64> s = h ? sr1 : sr0;
            if (u & 1) { w.r = s16(s(47, 32)); w.i = s16(s(63, 48)); }
            else { w.r = s16(s(15, 0)); w.i = s16(s(31, 16)); }
        }
        cx[u] = x; cw[u] = w;
    }
    ap_int<32> p0[7], p1[7], p2[7], p3[7];
#pragma HLS BIND_OP variable=p0 op=mul impl=dsp latency=2
#pragma HLS BIND_OP variable=p1 op=mul impl=dsp latency=2
#pragma HLS BIND_OP variable=p2 op=mul impl=dsp latency=2
#pragma HLS BIND_OP variable=p3 op=mul impl=dsp latency=2
    for (int u = 0; u < 7; u++) {
        const s16 nwi = s16(-ap_int<17>(cw[u].i));   // |wi| <= 23170 in every table: exact
        p0[u] = ap_int<32>(cx[u].r) * ap_int<32>(cw[u].r);
        p1[u] = ap_int<32>(cx[u].i) * ap_int<32>(nwi);
        p2[u] = ap_int<32>(cx[u].i) * ap_int<32>(cw[u].r);
        p3[u] = ap_int<32>(cx[u].r) * ap_int<32>(cw[u].i);
    }
    c16 cmp_[7], cmm[7];   // prepack (A, P): round each product, saturating sum; madd (C, R): sum, round, saturate
    for (int u = 0; u < 7; u++) {
        cmp_[u].r = adds(rnd15(p0[u]), rnd15(p1[u]));
        cmp_[u].i = adds(rnd15(p2[u]), rnd15(p3[u]));
        const ap_int<33> mr = ap_int<33>(p0[u]) + p1[u] + 0x4000, mi = ap_int<33>(p3[u]) + p2[u] + 0x4000;
        const ap_int<33> qr = mr >> 15, qi = mi >> 15;
        cmm[u].r = qr > 32767 ? s16(32767) : qr < -32768 ? s16(-32768) : s16(qr);
        cmm[u].i = qi > 32767 ? s16(32767) : qi < -32768 ? s16(-32768) : s16(qi);
    }
    // shared x 23170 (P: the pair sums; C/R: E[k], E[k + N/4] of both butterflies)
    c16 kc[4];
    for (int m = 0; m < 4; m++) kc[m] = cmulc((op == OP_P) ? sP[m] : v[4 * (m >> 1) + (m & 1)]);

    // ================================================================ lane results
    c16 res[8];
    if (op == OP_P) {
        for (int i = 0; i < 4; i++) { res[2 * i] = kc[i]; res[2 * i + 1] = cmp_[i]; }
    } else if (op == OP_A) {
        res[0].r = s16(Y[0].r >> 3); res[0].i = s16(Y[0].i >> 3);
        for (int k = 1; k < 8; k++) res[k] = cmp_[k - 1];
    } else if (op == OP_B) {
        for (int l = 0; l < 8; l++) res[l] = Y[l];
        if (jj == 0) res[0] = dcm;
    } else {
        for (int h = 0; h < 2; h++) {
            const c16 t1 = cmm[2 * h], t2 = cmm[2 * h + 1];
            const c16 a = caddw(t1, t2), d = csubw(t1, t2), bv = cpj(d);
            const c16 e0 = kc[2 * h], e1 = kc[2 * h + 1];
            res[4 * h + 0] = caddw(e0, a);
            res[4 * h + 2] = csubw(e0, a);
            res[4 * h + 1] = caddw(e1, bv);
            res[4 * h + 3] = csubw(e1, bv);
            if (op == OP_R && emode) {   // 2048 mode: the 2048 node's result E[k], E[k + 1024], before the 1/sqrt2
                res[4 * h + 0] = v[4 * h + 0]; res[4 * h + 1] = v[4 * h + 1];
            }
        }
    }
    // DC term of the dft64 block (A): round_half_away(sum_j H[0][j] / 8) from the unshifted H[0][j], saturated
    if (op == OP_A) {
        const ap_int<32> sr_ = (jj == 0 ? ap_int<32>(0) : dcr) + Y[0].r, si_ = (jj == 0 ? ap_int<32>(0) : dci) + Y[0].i;
        dcr = sr_; dci = si_;
        if (jj == 7) {
            const ap_int<32> rr = (sr_ + 4 + (sr_ < 0 ? -1 : 0)) >> 3, ii = (si_ + 4 + (si_ < 0 ? -1 : 0)) >> 3;
            c16 dc;
            dc.r = rr > 32767 ? s16(32767) : rr < -32768 ? s16(-32768) : s16(rr);
            dc.i = ii > 32767 ? s16(32767) : ii < -32768 ? s16(-32768) : s16(ii);
            DCM[blk] = pk(dc);
        }
    }

    // ================================================================ write back (one write site per bank and memory)
    const bool we_in = (op == OP_P), we_wk = (op == OP_A || op == OP_B || op == OP_C), we_ob = (op == OP_R);
    for (int b = 0; b < 8; b++) {
        const ap_uint<32> wd = pk(res[wlane[b]]);
        const bool e0 = we_in && es == 0, e1 = we_in && es == 1;
        const bool i0 = iw && isw == 0 && ibk == b, i1 = iw && isw == 1 && ibk == b;
        if (e0 || i0) IN0[b][e0 ? woff[b] : ioff] = e0 ? wd : idat;
        if (e1 || i1) IN1[b][e1 ? woff[b] : ioff] = e1 ? wd : idat;
        if (we_wk) WK[b][woff[b]] = wd;
        if (we_ob && !(emode && b >= 4)) OB[b][woff[b]] = wd;   // 2048 mode: R writes positions 0 .. 2047 only
    }

    // ================================================================ output stage (natural order, 1 per clock)
    {
        const ap_uint<32> od = OB[ocnt(11, 9)][ocnt(8, 0)];
        if (obusy) {
            if (!out_afull) {
                iq_t o;
                const bool olst = omode ? (ocnt == 2047) : (ocnt == 4095);
                o.data = od; o.keep = -1; o.strb = -1; o.last = olst;
                if (!out.write_nb(o)) r_lost++;
                if (olst) { obusy = 0; r_out++; }
                ocnt++;
            }
        }
        if (owait != 0) owait--;
        if (!obusy && opend && owait == 0) { obusy = 1; opend = 0; ocnt = 0; omode = opmode; }
        if (start_out) { opend = 1; owait = IDFT_MARGIN; opmode = emode; }
    }

    oc_ok = oc_ok_n;
    bst0 = b0n; bst1 = b1n;
    n_in = r_in; n_out = r_out; in_err = r_err; out_lost = r_lost;
    state = (ap_uint<32>(ph) << 0) | (ap_uint<32>(bst0) << 4) | (ap_uint<32>(bst1) << 6) | (ap_uint<32>(obusy) << 8) |
            (ap_uint<32>(esel) << 9) | (ap_uint<32>(isel) << 10) | (ap_uint<32>(nd) << 11) | (ap_uint<32>(cnt) << 16) |
            (ap_uint<32>(emode) << 3) | (ap_uint<32>(omode) << 28) | (ap_uint<32>(icur) << 29);
}
#endif
