// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_meas.cpp: CSI-RS and CSI-IM measurement sums.
// ue_meas: CSI-RS / CSI-IM measurement sums. OAI reference: csi_rx.c nr_get_csi_rs_signal (154-252, loop order, RSRP
// and gap-noise sums), nr_csi_rs_channel_estimation (254-311, LS = c16MulConjShift(tx, rx, 9) = conj(tx) rx >> 9
// summed per RB and port in int16), nr_csi_im_power_estimation (1010-1070); generator nr_phy_common_csirs.c (sequence
// index m' = (int)(n alpha) + k' + (int)(rho k_bar / 12), value (beta wt wf q) >> 15, q = +-16384). Sequential block
// (ap_ctrl_hs), one start per job; the loops run at II = 1 (one ring read per tick).
#include "../common/ue_u8.h"
#include "../common/csirs_tables.h"

#ifndef __SYNTHESIS__
void (*u8_tap_tx)(int, int, int, short, short) = 0;
#endif

typedef ap_uint<31> gs_t;  // Gold state, bit i = x(n + i)  (the convention of the O-DU's du_csirs)

template <int S> static gs_t adv_x1(gs_t s) {
#pragma HLS INLINE
    for (int i = 0; i < S; i++) {
#pragma HLS UNROLL
        ap_uint<1> nb = s[3] ^ s[0];
        s = (nb, ap_uint<30>(s >> 1));
    }
    return s;
}
template <int S> static gs_t adv_x2(gs_t s) {
#pragma HLS INLINE
    for (int i = 0; i < S; i++) {
#pragma HLS UNROLL
        ap_uint<1> nb = s[3] ^ s[2] ^ s[1] ^ s[0];
        s = (nb, ap_uint<30>(s >> 1));
    }
    return s;
}
// x2 after the 1600-step skip: bit k = parity(c_init & row k) of the jump matrix
static gs_t x2_skip(ap_uint<31> cinit) {
#pragma HLS INLINE
    gs_t r = 0;
    for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
        r[k] = (cinit & ap_uint<31>(CS_X2_ROWS[k])).xor_reduce();
    }
    return r;
}

// ---------------------------------------------------------------------------------------------------------- meas_gen
// The Gold sequence c(0 .. 16 nw - 1) of every symbol the resource uses (offset l - l0 = 0..3), 16 bits per tick.
// c_init = 2^10 (14 slot + l + 1)(2 n_ID + 1) + n_ID (< 2^30 for slot <= 31, l <= 13, n_ID <= 1023: no mod needed).
static void meas_gen(const u8_job_t &j, ap_uint<16> seq[4][U8_SEQW]) {
#pragma HLS INLINE off
    // symbols in use and the highest sequence index m' (RB start + nrb - 1, k' = k_prime, largest rho k_bar / 12)
    ap_uint<4> used = 0;
    ap_uint<3> kpn_max = 0;
    for (int i = 0; i < 4; i++) {
#pragma HLS UNROLL
        if (i < j.size) {
            used[j.loff[i]] = 1;
            if (j.lprime >= 1) used[j.loff[i] + 1] = 1;
            if (j.lprime >= 2) used[j.loff[i] + 2] = 1;
            if (j.lprime >= 3) used[j.loff[i] + 3] = 1;
            const ap_uint<3> kpn = ap_uint<7>(j.rho_x2 * j.kbar[i]) / 24;
            if (kpn > kpn_max) kpn_max = kpn;
        }
    }
    const ap_uint<10> rb_last = j.start + j.nrb - 1;
    const ap_uint<12> mmax = ((ap_uint<14>(rb_last) * j.alpha_x2) >> 1) + j.kprime + kpn_max;
    ap_uint<9> nw = (ap_uint<14>(mmax + 1) * 2 + 15) >> 4;
    if (nw > U8_SEQW) nw = U8_SEQW;
GEN_SYM:
    for (int s = 0; s < 4; s++) {
        if (!used[s]) continue;
        const ap_uint<5> l = j.l0 + s;
        const ap_uint<9> a14 = ap_uint<9>(j.slot) * 14 + l + 1;
        const ap_uint<11> n2 = ap_uint<11>(j.scramb) * 2 + 1;
        const ap_uint<31> ci = (ap_uint<31>(ap_uint<20>(a14 * n2)) << 10) | ap_uint<31>(j.scramb);
        gs_t g1 = CS_X1_1600, g2 = x2_skip(ci);
    GEN_W:
        for (ap_uint<9> w = 0; w < nw; w++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 128
            seq[s][w] = (g1 ^ g2)(15, 0);
            g1 = adv_x1<16>(g1);
            g2 = adv_x2<16>(g2);
        }
    }
}

struct walk_out_t {
    ap_uint<48> rsrp;     // exact sum of |y|^2 over OAI's visits (gs per RE)
    ap_uint<32> mcount;   // OAI's meas_count
    ap_int<40> sr, si;    // gap sums
    ap_uint<48> sr2, si2;
    ap_uint<32> n;
    ap_uint<16> w_re, w_rb, fs, reads;
    ap_uint<9> n_ls;
};

// --------------------------------------------------------------------------------------------------------- meas_walk
// One flat loop, one ring read per tick, in OAI's order: RB (density skip), CDM group, k', l'. Before a visit the gap
// REs k_prev + 1 .. k - 1 of the VISIT's symbol are read (k_prev = the previous visit's k, any symbol; starts "none").
static void meas_walk(const u8_job_t &j, const ap_uint<32> grid[U8_GRID], const ap_uint<16> seq[4][U8_SEQW],
                      ap_uint<32> ls[U8_MAXP][U8_NRB], walk_out_t &o) {
#pragma HLS INLINE off
    const ap_uint<2> step = j.dens <= 1 ? 2 : 1;
    ap_uint<10> rb = j.start;
    if (j.dens <= 1 && rb[0] != j.dens[0]) rb++;
    const ap_uint<10> rb_end = ap_uint<10>(j.start) + j.nrb;
    // beta (AMP 512, OAI's get_csi_beta_amplitude) and the two levels: +floor(beta / 2), -ceil(beta / 2)
    const ap_uint<11> beta = j.pcoss == 0 ? 362 : j.pcoss == 1 ? 512 : j.pcoss == 2 ? 724 : 1024;
    const ap_int<12> pos = beta >> 1, neg = -ap_int<12>((beta + 1) >> 1);
    ap_uint<3> kpn[4];
#pragma HLS ARRAY_PARTITION variable = kpn complete
    for (int i = 0; i < 4; i++) {
#pragma HLS UNROLL
        kpn[i] = ap_uint<7>(j.rho_x2 * j.kbar[i]) / 24;
    }
    // LS sums: one running sum per CDM-group member s (static index: no port multiplexer inside the 1-cycle
    // recurrence; csynth of the per-port form gave 8.2 ns). The visits of one CDM group are consecutive in OAI's order,
    // so a port's sum is complete at the end of its group; it is written to the LS RAM there. The sum is cleared after a
    // group unless the next group has the same CDM index j (row 1: three entries, all j = 0) - same additions per port
    // in the same order as OAI.
    ap_int<16> acc_r[4], acc_i[4];
#pragma HLS ARRAY_PARTITION variable = acc_r complete
#pragma HLS ARRAY_PARTITION variable = acc_i complete
    bool clr_after[4];
#pragma HLS ARRAY_PARTITION variable = clr_after complete
    for (int i = 0; i < 4; i++) {
#pragma HLS UNROLL
        acc_r[i] = 0; acc_i[i] = 0;
        clr_after[i] = (i >= j.size - 1) || (i < 3 && j.jj[i < 3 ? i + 1 : 3] != j.jj[i]);
    }
    bool clr = true;
    ap_uint<48> rsrp = 0, sr2 = 0, si2 = 0;
    ap_int<40> sr = 0, si = 0;
    ap_uint<32> mc = 0, n = 0;
    ap_uint<16> w_re = 0, w_rb = 0, fs = 0, reads = 0;
    ap_uint<9> rbi = 0;
    ap_uint<2> ji = 0, lp = 0;
    ap_uint<1> kp = 0;
    ap_uint<13> gk = 4096 + 1;   // k_prev + 1; "none" (OAI: k_prev = ofdm_symbol_size)
    bool done = rb >= rb_end;
WALK:
    while (!done) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 6000
#pragma HLS DEPENDENCE variable = ls inter false
        const ap_uint<13> kv = ap_uint<13>(rb) * 12 + j.kbar[ji] + kp;
        const ap_uint<2> soff = j.loff[ji] + lp;
        const ap_uint<4> lv = j.l0 + soff;
        const bool gap = gk < kv;
        const ap_uint<13> ka = gap ? gk : kv;
        const ap_uint<32> y = grid[ap_uint<16>(lv) * U8_NRE + ka];
        const ap_int<16> yr = y(15, 0), yi = y(31, 16);
        reads++;
        if (gap) {
            sr += yr; si += yi;
            sr2 += ap_uint<32>(yr * yr); si2 += ap_uint<32>(yi * yi);
            n++;
            gk++;
        } else {
            // RSRP: OAI adds |y|^2 once per s (gs times) and counts each
            const ap_uint<32> p2 = ap_uint<32>(yr * yr) + ap_uint<32>(yi * yi);
            rsrp += ap_uint<48>(p2) * j.gs;
            mc += j.gs;
            if (yr == -32768 && yi == -32768) fs++;
            // the sequence value r(m') of this RE (same for every port of the CDM group)
            const ap_uint<12> m = ((ap_uint<14>(rb) * j.alpha_x2) >> 1) + kp + kpn[ji];
            const ap_uint<16> sw = seq[soff][m >> 3];
            const ap_uint<4> bo = ap_uint<4>(m(2, 0)) << 1;
            const ap_uint<1> b0 = sw[bo], b1 = sw[bo + 1];
            const bool grp_end = (lp == j.lprime) && (kp == j.kprime);
            const bool rb_last = grp_end && (ji == j.size - 1);
            ap_uint<3> nwre = 0, nwrb = 0;   // wraps of this tick (one counter add per tick, not one per port: II 1)
            for (int s = 0; s < 4; s++) {
#pragma HLS UNROLL
                if (s < j.gs) {
                    const ap_uint<3> port = ap_uint<3>(s) + j.jj[ji] * j.gs;
                    const bool wf_neg = kp == 1 && (s & 1);
                    const bool wt_neg = s >= 2 && lp[0];
                    const bool f = wf_neg ^ wt_neg;
                    const ap_int<12> tr = (b0 ^ f) ? neg : pos, ti = (b1 ^ f) ? neg : pos;
#ifndef __SYNTHESIS__
                    if (u8_tap_tx) u8_tap_tx(port, lv, kv, (short)tr, (short)ti);
#endif
                    // c16MulConjShift(tx, rx, 9): (tx.r rx.r + tx.i rx.i) >> 9, (tx.r rx.i - tx.i rx.r) >> 9, cast int16
                    const ap_int<29> pr = ap_int<29>(tr * yr) + ap_int<29>(ti * yi);
                    const ap_int<29> pi = ap_int<29>(tr * yi) - ap_int<29>(ti * yr);
                    const ap_int<20> qr = pr >> 9, qi = pi >> 9;
                    const ap_int<16> lr = qr(15, 0), li = qi(15, 0);
                    if (qr != lr || qi != li) nwre++;
                    const ap_int<16> br = clr ? ap_int<16>(0) : acc_r[s], bi = clr ? ap_int<16>(0) : acc_i[s];
                    const ap_int<17> sr17 = ap_int<17>(br) + lr, si17 = ap_int<17>(bi) + li;
                    const ap_int<16> nr = sr17(15, 0), ni = si17(15, 0);
                    if (sr17 != nr || si17 != ni) nwrb++;
                    acc_r[s] = nr; acc_i[s] = ni;
                }
            }
            // end of the CDM group: its ports' sums to the LS RAM (one store per port bank per tick)
            if (grp_end && j.ls_en) {
                const ap_uint<3> pb = j.jj[ji] * j.gs;
                for (int p = 0; p < U8_MAXP; p++) {
#pragma HLS UNROLL
                    const ap_uint<3> sp = ap_uint<3>(p) - pb;
                    if (ap_uint<3>(p) >= pb && sp < j.gs) ls[p][rbi] = (ap_uint<16>(acc_i[sp(1, 0)]), ap_uint<16>(acc_r[sp(1, 0)]));
                }
            }
            w_re += nwre; w_rb += nwrb;
            clr = grp_end && clr_after[ji];
            if (rb_last) rbi++;
            gk = kv + 1;
            // advance l', k', CDM group, RB
            if (lp != j.lprime) lp++;
            else {
                lp = 0;
                if (kp != j.kprime) kp++;
                else {
                    kp = 0;
                    if (ji != j.size - 1) ji++;
                    else {
                        ji = 0;
                        rb += step;
                        done = rb >= rb_end;
                    }
                }
            }
        }
    }
    o.rsrp = rsrp; o.mcount = mc; o.sr = sr; o.si = si; o.sr2 = sr2; o.si2 = si2; o.n = n;
    o.w_re = w_re; o.w_rb = w_rb; o.fs = fs; o.reads = reads; o.n_ls = j.ls_en ? rbi : ap_uint<9>(0);
}

struct im_out_t {
    ap_int<40> sr, si;
    ap_uint<48> sr2, si2;
    ap_uint<32> count;
};

// ----------------------------------------------------------------------------------------------------------- meas_im
// OAI's CSI-IM pattern: unique symbols of l[0..3], RBs start .. min(start + nrb, bwp_size) - 1, subcarriers k[0..3] of
// each RB, the DC subcarrier (N_RB_DL 12 / 2) skipped; exact sums (OAI keeps int32 ones: the finisher wraps them).
static void meas_im(const u8_job_t &j, const ap_uint<32> grid[U8_GRID], im_out_t &o) {
#pragma HLS INLINE off
    const ap_uint<11> e0 = ap_uint<11>(j.im_start) + j.im_nrb;
    const ap_uint<11> end = e0 > j.im_bwp ? ap_uint<11>(j.im_bwp) : e0;
    const ap_uint<13> nit = end > j.im_start ? ap_uint<13>((end - j.im_start) * 4) : ap_uint<13>(0);
    ap_int<40> sr = 0, si = 0;
    ap_uint<48> sr2 = 0, si2 = 0;
    ap_uint<32> cnt = 0;
IM_SYM:
    for (int q = 0; q < 4; q++) {
        bool dup = false;
        for (int p = 0; p < 4; p++) {
#pragma HLS UNROLL
            if (p < q && j.im_l[p] == j.im_l[q]) dup = true;
        }
        if (dup) continue;
        ap_uint<10> rb = j.im_start;
        ap_uint<2> sc = 0;
    IM_RE:
        for (ap_uint<13> t = 0; t < nit; t++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 1092
            const ap_uint<13> k = ap_uint<13>(rb) * 12 + j.im_k[sc];
            const ap_uint<32> y = grid[ap_uint<16>(j.im_l[q]) * U8_NRE + k];
            const ap_int<16> yr = y(15, 0), yi = y(31, 16);
            if (k != j.dc) {
                sr += yr; si += yi;
                sr2 += ap_uint<32>(yr * yr); si2 += ap_uint<32>(yi * yi);
                cnt++;
            }
            if (sc == 3) rb++;
            sc++;
        }
    }
    o.sr = sr; o.si = si; o.sr2 = sr2; o.si2 = si2; o.count = cnt;
}

static u8_rec_t w64(ap_uint<64> d, bool last) {
#pragma HLS INLINE
    u8_rec_t r;
    r.data = d; r.keep = -1; r.strb = -1; r.last = last;
    return r;
}

void ue_meas(u8_jobw_t jobw, const ap_uint<32> grid[U8_GRID], hls::stream<u8_rec_t> &rec) {
#pragma HLS INTERFACE mode = ap_ctrl_hs port = return
#pragma HLS INTERFACE mode = ap_none port = jobw
#pragma HLS INTERFACE mode = ap_memory port = grid storage_type = ram_1p latency = 3   // without storage_type the latency was ignored (= 1)
#pragma HLS INTERFACE mode = axis port = rec
    const u8_job_t j = u8_job_unpack(jobw);
    if (j.kind == 2) {
        im_out_t o;
        meas_im(j, grid, o);
        ap_uint<64> h = 0;
        h(7, 0) = U8_TAG_IM; h(9, 8) = 2; h(19, 10) = j.frame; h(24, 20) = j.slot;
        rec.write(w64(h, false));
        rec.write(w64(ap_int<64>(o.sr), false));
        rec.write(w64(ap_int<64>(o.si), false));
        rec.write(w64(ap_uint<64>(o.sr2), false));
        rec.write(w64(ap_uint<64>(o.si2), false));
        rec.write(w64(ap_uint<64>(o.count), true));
        return;
    }
    // NZP CSI-RS. The job compiler rejects what the core cannot do; the core re-checks the fields it depends on.
    const bool rej = j.kind != 1 || j.ports == 0 || j.ports > U8_MAXP || j.size == 0 || j.size > 4 ||
                     !(j.gs == 1 || j.gs == 2 || j.gs == 4) || j.nrb == 0 || ap_uint<10>(j.start) + j.nrb > U8_NRB ||
                     j.alpha_x2 == 0;
    static ap_uint<16> seq[4][U8_SEQW];
#pragma HLS ARRAY_PARTITION variable = seq dim = 1 complete
    static ap_uint<32> ls[U8_MAXP][U8_NRB];
#pragma HLS ARRAY_PARTITION variable = ls dim = 1 complete
    walk_out_t o;
    o.rsrp = 0; o.mcount = 0; o.sr = 0; o.si = 0; o.sr2 = 0; o.si2 = 0; o.n = 0;
    o.w_re = 0; o.w_rb = 0; o.fs = 0; o.reads = 0; o.n_ls = 0;
    if (!rej) {
        meas_gen(j, seq);
        meas_walk(j, grid, seq, ls, o);
    }
    ap_uint<64> h = 0;
    h(7, 0) = U8_TAG_CSI; h(9, 8) = 1; h(19, 10) = j.frame; h(24, 20) = j.slot; h(26, 25) = j.res; h(28, 27) = j.ctype;
    h(32, 29) = j.ports; h(41, 33) = o.n_ls; h[42] = j.ls_en; h[43] = rej;
    const bool nols = o.n_ls == 0;
    rec.write(w64(h, false));
    rec.write(w64(ap_uint<64>(o.rsrp), false));
    rec.write(w64((ap_uint<32>(o.n), ap_uint<32>(o.mcount)), false));
    rec.write(w64(ap_int<64>(o.sr), false));
    rec.write(w64(ap_int<64>(o.si), false));
    rec.write(w64(ap_uint<64>(o.sr2), false));
    rec.write(w64(ap_uint<64>(o.si2), false));
    rec.write(w64((o.reads, o.fs, o.w_rb, o.w_re), nols));
    if (nols) return;
    // the LS block: per kept RB, ceil(ports / 2) words
    const ap_uint<3> wpr = (j.ports + 1) >> 1;
    const ap_uint<12> nwd = ap_uint<12>(o.n_ls) * wpr;
    ap_uint<9> rbi = 0;
    ap_uint<3> q = 0;
IND:
    for (ap_uint<12> t = 0; t < nwd; t++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 1092
        const ap_uint<4> p0 = ap_uint<4>(q) << 1, p1 = p0 + 1;
        const ap_uint<32> lo = ls[p0(2, 0)][rbi];
        const ap_uint<32> hi = p1 < j.ports ? ls[p1(2, 0)][rbi] : ap_uint<32>(0);
        rec.write(w64((hi, lo), t == nwd - 1));
        if (q == wpr - 1) { q = 0; rbi++; } else q++;
    }
}
