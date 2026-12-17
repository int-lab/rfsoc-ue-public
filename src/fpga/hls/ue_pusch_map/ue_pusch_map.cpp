// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pusch_map.cpp: PUSCH mapper: scrambling, modulation, DMRS, resource-element mapping.
// In plain words. One PUSCH_MAP job in, the resource elements of the PUSCH out, two per clock. Job and grid formats: ue_pusch_map.h.
// Steps: read and check the job, check its time, ask ul_fbuf for the coded bits (the request also carries the first symbol),
// prepare the PDU (scaled QAM levels, DMRS levels, precoder, the start of the DMRS Gold sequence of every symbol), then one
// pipelined loop that writes one GRID word per clock. Every job ends with an END marker on `out`.
// cfg_amp [15] = 1 is the UE mode; dmrs_amp has one amplitude per number of CDM groups ([15:0] one group, [31:16] two groups).
#include "ue_pusch_map.h"
#include "../common/pdsch_tables.h"

typedef ap_uint<31> gs_t;     // Gold state, bit k = x(n + k)
typedef ap_int<16> s16;

// s'[k] = parity(s & rows[k]) (GF(2) row matrix, pdsch_tables.h)
static gs_t mat31(const unsigned int rows[31], gs_t s)
{
#pragma HLS INLINE
    gs_t r = 0;
    for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
        r[k] = (s & gs_t(rows[k])).xor_reduce();
    }
    return r;
}
// c(n .. n+63) of the Gold sequence from the two states
static ap_uint<64> gold64(gs_t x1, gs_t x2)
{
#pragma HLS INLINE
    ap_uint<64> o = 0;
    for (int j = 0; j < 64; j++) {
#pragma HLS UNROLL
        o[j] = (x1 & gs_t(G1O[j])).xor_reduce() ^ (x2 & gs_t(G2O[j])).xor_reduce();
    }
    return o;
}
static gs_t adv1_2(gs_t s)
{
#pragma HLS INLINE
    for (int i = 0; i < 2; i++) {
#pragma HLS UNROLL
        ap_uint<1> nb = s[3] ^ s[0];
        s = (nb, ap_uint<30>(s >> 1));
    }
    return s;
}
static gs_t adv2_2(gs_t s)
{
#pragma HLS INLINE
    for (int i = 0; i < 2; i++) {
#pragma HLS UNROLL
        ap_uint<1> nb = s[3] ^ s[2] ^ s[1] ^ s[0];
        s = (nb, ap_uint<30>(s >> 1));
    }
    return s;
}

struct cplx { s16 r, i; };
struct rot_t { bool sw, nr, ni; };   // OAI nr_prec2x2_classify: swap, then negate real / imaginary lane

static rot_t classify(ap_uint<32> w)
{
#pragma HLS INLINE
    const s16 wr = w(15, 0), wi = w(31, 16);
    rot_t c;
    if (wi == 0) { c.sw = false; c.nr = wr < 0; c.ni = wr < 0; }
    else { c.sw = true; c.nr = wi >= 0; c.ni = wi < 0; }
    return c;
}
static cplx rot(cplx v, rot_t c)
{
#pragma HLS INLINE
    const s16 a = c.sw ? v.i : v.r, b = c.sw ? v.r : v.i;
    cplx y;
    y.r = c.nr ? s16(-a) : a;          // sign_epi16: 16-bit wrap (-(-32768) = -32768)
    y.i = c.ni ? s16(-b) : b;
    return y;
}
static s16 sat16(ap_int<17> x)
{
#pragma HLS INLINE
    return x > 32767 ? s16(32767) : (x < -32768 ? s16(-32768) : s16(x));
}
static s16 mulhrs(s16 x, s16 c)
{
#pragma HLS INLINE
    const ap_int<32> p = x * c;
    return s16((p + 16384) >> 15);
}
// OAI cmac0_prec (generic kernel, one layer): bits [30:15] of the 32-bit madd sums
static cplx cmul(cplx x, s16 wr, s16 wi, s16 wci)
{
#pragma HLS INLINE
    const ap_int<33> re = ap_int<32>(x.r * wr) + ap_int<32>(x.i * wci);
    const ap_int<33> im = ap_int<32>(x.r * wi) + ap_int<32>(x.i * wr);
    cplx y;
    y.r = s16(re(30, 15));
    y.i = s16(im(30, 15));
    return y;
}
static ap_uint<32> re32(cplx v)
{
#pragma HLS INLINE
    return (ap_uint<16>(v.i), ap_uint<16>(v.r));
}

static bool pdsch_job(job_t h, hls::stream<job_t> &in, hls::stream<job_t> &out, hls::stream<fw_t> &freq,
                      hls::stream<fw_t> &fin, ap_uint<32> now, ap_uint<1> run, ap_uint<17> lead, ap_uint<16> cfg_amp, ap_uint<32> dmrs_amp,
                      const ap_uint<32> pm_w[4 * PS_PM_N], ap_uint<32> pm_info, ap_uint<32> &c_pdsch,
                      ap_uint<32> &c_grid, ap_uint<32> &c_rej, ap_uint<32> &c_late, ap_uint<32> &c_miss)
{
#pragma HLS INLINE off
    // ---------------------------------------------------------------- read the job (up to TLAST)
    ap_uint<64> wv[3];
#pragma HLS ARRAY_PARTITION variable=wv complete
    ap_uint<8> cnt = 0;
    bool last = h.last;
RD:
    while (!last) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 3
        job_t w = in.read();
        last = w.last;
        if (cnt < 3) wv[cnt] = w.data;
        if (cnt < 255) cnt++;
    }
    // ---------------------------------------------------------------- fields
    const ap_uint<5> slot = h.data(20, 16);
    const ap_uint<10> frame = h.data(30, 21);
    const ap_uint<64> w1 = wv[0], w2 = wv[1], w3 = wv[2];
    const ap_uint<16> rnti = w1(15, 0), dsid = w1(31, 16), nid = w1(47, 32), pdui = w1(63, 48);
    const ap_uint<9> bwp0 = w2(8, 0), bwpn = w2(17, 9), rb0 = w2(26, 18), nrb = w2(35, 27);
    const ap_uint<4> S = w2(39, 36), L = w2(43, 40);
    const ap_uint<14> pos = w2(57, 44);
    const ap_uint<2> cdm = w2(59, 58);
    const ap_uint<4> ports = w2(63, 60);
    const ap_uint<24> G = w3(23, 0);
    const ap_uint<16> foff = w3(39, 24);
    const ap_uint<1> scid = w3[40], refp = w3[41];
    const ap_uint<3> qmc = w3(44, 42);
    const ap_uint<2> nl1 = w3(46, 45), nlog = w3(48, 47);
    const ap_uint<4> pm = w3(52, 49);
    const ap_uint<5> flags = w3(57, 53);
    const ap_uint<2> Nl = nl1 + 1;
    const ap_uint<4> Qm = qmc * 2;
    // ---------------------------------------------------------------- validity (du_pdsch.h list)
    ap_uint<4> ndm = 0, np = 0;
    bool adj = false;
    for (int k = 0; k < 14; k++) {
#pragma HLS UNROLL
        ndm += pos[k];
        if (k < 13 && pos[k] && pos[k + 1]) adj = true;
    }
    for (int k = 0; k < 4; k++) {
#pragma HLS UNROLL
        np += ports[k];
    }
    if (ports == 0) np = 1;
    const ap_uint<5> SL = ap_uint<5>(S) + L;
    const ap_uint<15> amask = ((ap_uint<15>(1) << L) - 1) << S;
    const ap_uint<3> pmi = pm - 1;
    const ap_uint<2> pm_layers = pm_info >> (4 * pmi), pm_ports = pm_info >> (4 * pmi + 2);
    const ap_uint<32> pw00 = pm_w[4 * pmi], pw01 = pm_w[4 * pmi + 1], pw10 = pm_w[4 * pmi + 2], pw11 = pm_w[4 * pmi + 3];
    bool w_ok = true;
    {
        const ap_uint<32> ws[4] = {pw00, pw01, pw10, pw11};
        for (int k = 0; k < 4; k++) {
#pragma HLS UNROLL
            if ((ws[k](15, 0) == 0) == (ws[k](31, 16) == 0)) w_ok = false;
        }
    }
    // G check in narrow widths (critical path of the first synthesis: a 32-bit multiply chain). The RE count wraps
    // only for jobs already rejected by another rule (DMRS outside the allocation, cdm 3); 18 x 6 bits fit 24 bits.
    const ap_uint<9> re_sym = ap_uint<9>(L) * 12 - ap_uint<9>(ap_uint<3>(cdm) * ndm) * 6;
    const ap_uint<18> re_tot = re_sym * nrb;
    const ap_uint<6> nq = ap_uint<6>(Nl) * Qm;
    const ap_uint<24> gexp = re_tot * nq;
    const ap_uint<16> nw = (G + 63) >> 6;
    bool ok = cnt == 3 && flags == 0 && qmc >= 1 && qmc <= 4 && nl1 <= 1 && nlog >= 1 && nlog <= 2 && nlog >= Nl &&
              L != 0 && SL <= 14 && (ap_uint<15>(pos) & ~amask) == 0 && !adj && (cdm == 1 || cdm == 2) && nrb != 0 &&
              bwpn != 0 && ap_uint<10>(bwp0) + bwpn <= PS_NRB && ap_uint<10>(rb0) + nrb <= bwpn && np == Nl;
    if (pm != 0)
        ok = ok && pm <= PS_PM_N && nlog == 2 && pm_layers == Nl && pm_ports == 2 && (Nl == 1 || w_ok);
    ok = ok && G != 0 && gexp == G && ap_uint<17>(foff) + nw <= PS_BANK_WORDS;
    if (!ok) {
        c_rej++;
        return false;
    }
    // ---------------------------------------------------------------- late check
    const ap_uint<11> W = ap_uint<11>(nrb) * 6;
    const ap_uint<2> NA = nlog;
    const ap_uint<17> total = ap_uint<17>(L) * NA * (W + 1);
    {
        const ap_uint<10> fr = now(30, 21);
        const ap_uint<5> sl = now(20, 16);
        const ap_uint<16> ix = now(15, 0);
        const ap_uint<15> ns = ap_uint<15>(fr) * 20 + sl;
        ap_uint<17> ip = ap_uint<17>(ix) + lead;
        ap_uint<15> npn = ns;
        if (ip >= PS_SLOT) { ip -= PS_SLOT; npn = (ns == PS_FRAME_SLOTS - 1) ? ap_uint<15>(0) : ap_uint<15>(ns + 1); }
        const ap_uint<15> js = ap_uint<15>(frame) * 20 + slot;
        const ap_uint<15> d = (js >= npn) ? ap_uint<15>(js - npn) : ap_uint<15>(js + PS_FRAME_SLOTS - npn);
        const bool in_time = (d >= 2 && d < PS_FRAME_SLOTS / 2) ||
                             (d == 1 && ap_uint<18>(ip) + total + PS_OVH <= PS_SLOT - PS_G);
        if (run && !in_time) {
            c_late++;
            return false;
        }
    }
    // ---------------------------------------------------------------- f request + status
    {
        fw_t q = 0;
#ifdef UPM_V11
        q(15, 0) = foff; q(31, 16) = nw; q(46, 32) = ap_uint<15>(frame) * 20 + slot; q(63, 48) = pdui;
#else
        // the PDU's start symbol S for ul_fbuf's give-up ([47] valid, [51:48] S); the pdu index keeps its low 12 bits in [63:52], ul_fbuf never reads it
        q(15, 0) = foff; q(31, 16) = nw; q(46, 32) = ap_uint<15>(frame) * 20 + slot; q[47] = 1; q(51, 48) = S;
        q(63, 52) = pdui(11, 0);
#endif
        freq.write(q);
    }
    // that state needs both handshakes in one cycle, but the status only comes after the request -> deadlock in RTL
    // (C-sim, sequential, cannot show it). Poll with read_nb in its own loop region, after the write's state.
    fw_t st = 0;
ST_POLL:
    while (!fin.read_nb(st)) {
#pragma HLS PIPELINE off
    }
    if (!st[0]) {
        c_miss++;
        return false;
    }
    // ---------------------------------------------------------------- per-PDU setup
    const ap_uint<15> amp = cfg_amp(14, 0);
    const bool ue = cfg_amp[15];
    ap_uint<15> ad = amp;                                   // amp_dmrs = min(floor(amp * sqrt(cdm)), 32767)
    if (ue) {
        ad = cdm == 2 ? ap_uint<15>(dmrs_amp(30, 16)) : ap_uint<15>(dmrs_amp(14, 0));
                                                            // per CDM case: [15:0] at CDM 1 (512), [31:16] at CDM 2 (723)
    } else if (cdm == 2) {                                         // floor(amp sqrt 2) = (amp K) >> 40, K = round(sqrt2 2^40):
        const ap_uint<56> p2 = ap_uint<56>(amp) * ap_uint<41>(1554944255988ULL);  // exact for every amp (tables script)
        const ap_uint<16> k = p2(55, 40);
        ad = k > 32767 ? ap_uint<15>(32767) : ap_uint<15>(k);
    }
    const ap_int<32> dpp = ap_int<32>(16384) * ap_int<17>(ad), dpn = -dpp;
    const s16 Dp_r = s16((dpp + 16384) >> 15), Dn_r = s16((dpn + 16384) >> 15);
    const s16 Dp_t = s16(dpp >> 15), Dn_t = s16(dpn >> 15);
    s16 Sr[16], St[16];
#pragma HLS ARRAY_PARTITION variable=Sr complete
#pragma HLS ARRAY_PARTITION variable=St complete
SCL:
    for (int v = 0; v < 16; v++) {
#pragma HLS PIPELINE II = 1
        const ap_int<32> p = ap_int<16>(PAM[qmc - 1][v]) * ap_int<17>(amp);
        Sr[v] = s16((p + 16384) >> 15);
        St[v] = s16(p >> 15);
    }
    // DMRS: port per layer, position (even RE for CDM group 0), odd-port w_f negation
    ap_uint<4> pl[2] = {0, 0};
    {
        ap_uint<2> j = 0;
        const ap_uint<4> pr = ports == 0 ? ap_uint<4>(1) : ports;
        for (int b = 0; b < 4; b++) {
#pragma HLS UNROLL
            if (pr[b]) { if (j < 2) pl[j] = b; j++; }
        }
    }
    const bool dme0 = pl[0] < 2, dme1 = pl[1] < 2;            // DMRS on the even RE of the word
    const bool pn0 = pl[0][0], pn1 = pl[1][0];
    // DMRS Gold start: c(2 (idx + m)), idx = 6 R; 1600 + 12 R steps
    const ap_uint<9> R = rb0 + (refp == 0 ? bwp0 : ap_uint<9>(0));
    // x1 start from a ROM, x2 start = CHI[R >> 5] (BLO[R & 31] c_init)
    const gs_t X1S = X1R[R];
#pragma HLS ARRAY_PARTITION variable=BLO complete dim=2
#pragma HLS ARRAY_PARTITION variable=CHI complete dim=2
    gs_t blo[31], chi[31];
#pragma HLS ARRAY_PARTITION variable=blo complete
#pragma HLS ARRAY_PARTITION variable=chi complete
    for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
        blo[k] = BLO[R(4, 0)][k];
        chi[k] = CHI[R(8, 5)][k];
    }
    gs_t x2tab[14];
#pragma HLS ARRAY_PARTITION variable=x2tab complete
DMS:
    for (int s = 0; s < 14; s++) {
#pragma HLS PIPELINE II = 1
        const ap_uint<9> a14 = ap_uint<9>(slot) * 14 + s + 1;
        const ap_uint<17> n2 = ap_uint<17>(nid) * 2 + 1;
        const ap_uint<26> prod = a14 * n2;
        const ap_uint<17> lo = ap_uint<17>(nid) * 2 + scid;
        const ap_uint<31> ci = (prod(13, 0), lo);
        gs_t v = 0, x = 0;
        for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
            v[k] = (ci & blo[k]).xor_reduce();
        }
        for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
            x[k] = (v & chi[k]).xor_reduce();
        }
        x2tab[s] = x;
    }
    // precoder: mode 0 identity, 1 = 2x2 fast path (2 layers), 2 = generic rank 1
    const ap_uint<2> mode = pm == 0 ? 0 : (Nl == 2 ? 1 : 2);
    const s16 C = s16(pw00(31, 16)) == 0 ? s16(s16(pw00(15, 0)) < 0 ? s16(-s16(pw00(15, 0))) : s16(pw00(15, 0)))
                                          : s16(s16(pw00(31, 16)) < 0 ? s16(-s16(pw00(31, 16))) : s16(pw00(31, 16)));
    const rot_t r00 = classify(pw00), r01 = classify(pw01), r10 = classify(pw10), r11 = classify(pw11);
    const s16 w0r = pw00(15, 0), w0i = pw00(31, 16), w0c = s16(-w0i);
    const s16 w1r = pw01(15, 0), w1i = pw01(31, 16), w1c = s16(-w1i);
    // data scrambling Gold: c_init = n_RNTI 2^15 + n_ID (q = 0), 31 bits
    const ap_uint<32> csum = (ap_uint<32>(rnti) << 15) + dsid;
    gs_t s1 = X1_1600, s2 = mat31(X2J, ap_uint<31>(csum(30, 0)));
    // f: first two words (bit window {nxt, cur} at bit bp)
    fw_t cur, nxt = 0;
    ap_uint<16> rd = 1;
    cur = fin.read() ^ gold64(s1, s2);
    s1 = mat31(G1N, s1); s2 = mat31(G2N, s2);
    if (nw > 1) {
        nxt = fin.read() ^ gold64(s1, s2);
        s1 = mat31(G1N, s1); s2 = mat31(G2N, s2);
        rd = 2;
    }
    const ap_uint<6> c1 = ap_uint<6>(Nl) * Qm, c2 = c1 * 2;
    const ap_uint<11> NSW = W & ~ap_uint<11>(3);
    const bool cdm1 = cdm == 1, two = Nl == 2;
    const ap_uint<12> k0 = ap_uint<12>(ap_uint<10>(bwp0) + rb0) * 12, nre = ap_uint<12>(nrb) * 12;

    // ---------------------------------------------------------------- emission: one word per tick
    static ap_uint<64> b1[PS_WMAX];                          // antenna 1's words of the current symbol
#pragma HLS BIND_STORAGE variable=b1 type=ram_s2p impl=uram
    ap_uint<4> l = S;
    ap_uint<1> a = 0;
    ap_uint<11> m = 0;
    bool hdr = true;
    ap_uint<6> bp = 0;
    gs_t d1 = X1S, d2 = 0;
MAP:
    for (ap_uint<17> t = 0; t < total; t++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT max = 45892
#pragma HLS DEPENDENCE variable=b1 type=inter direction=RAW distance=7 dependent=true
        job_t o;
        o.keep = -1; o.strb = -1; o.last = 0;
        const bool dm = pos[l];
        if (hdr) {
            ap_uint<64> hd = 0;
            hd(7, 0) = PS_JOB_GRID; hd[8] = a; hd(15, 12) = l; hd(30, 16) = h.data(30, 16);
            hd(43, 32) = k0; hd(55, 44) = nre;
            o.data = hd;
            if (a == 0) { d1 = X1S; d2 = x2tab[l]; }
        } else if (a == 0) {
            // ---- f bits of this word: kc data REs per layer
            const ap_uint<6> c = dm ? (cdm1 ? c1 : ap_uint<6>(0)) : c2;
            const ap_uint<128> win = (nxt, cur);
            const ap_uint<32> ch = win >> bp;
            const ap_uint<7> nb = ap_uint<7>(bp) + c;
            if (nb[6]) {
                cur = nxt;
                if (rd < nw) {
                    nxt = fin.read() ^ gold64(s1, s2);
                    s1 = mat31(G1N, s1); s2 = mat31(G2N, s2);
                    rd++;
                } else {
                    nxt = 0;
                }
            }
            bp = nb(5, 0);
            // ---- QAM: per symbol slot u the I / Q level indices (one fixed pattern per Qm, then one mux)
            ap_uint<4> qi[4], qq[4];
            for (int u = 0; u < 4; u++) {
#pragma HLS UNROLL
                ap_uint<4> i1 = 0, q1 = 0, i2 = 0, q2 = 0, i3 = 0, q3 = 0, i4 = 0, q4 = 0;
                for (int k = 0; k < 4; k++) {
#pragma HLS UNROLL
                    if (k < 1) { i1[k] = ch[2 * u + 2 * k]; q1[k] = ch[2 * u + 2 * k + 1]; }
                    if (k < 2) { i2[k] = ch[4 * u + 2 * k]; q2[k] = ch[4 * u + 2 * k + 1]; }
                    if (k < 3) { i3[k] = ch[6 * u + 2 * k]; q3[k] = ch[6 * u + 2 * k + 1]; }
                    i4[k] = ch[8 * u + 2 * k]; q4[k] = ch[8 * u + 2 * k + 1];
                }
                qi[u] = qmc == 1 ? i1 : qmc == 2 ? i2 : qmc == 3 ? i3 : i4;
                qq[u] = qmc == 1 ? q1 : qmc == 2 ? q2 : qmc == 3 ? q3 : q4;
            }
            const bool rnd = !ue && !(dm && m >= NSW);
            cplx dat[4];
            for (int u = 0; u < 4; u++) {
#pragma HLS UNROLL
                dat[u].r = rnd ? Sr[qi[u]] : St[qi[u]];
                dat[u].i = rnd ? Sr[qq[u]] : St[qq[u]];
            }
            // ---- DMRS QPSK of this word (same sequence for every port), w_f on odd ports at odd m
            const ap_uint<1> g0 = d1[0] ^ d2[0], g1 = d1[1] ^ d2[1];
            d1 = adv1_2(d1); d2 = adv2_2(d2);
            const s16 Dp = rnd ? Dp_r : Dp_t, Dn = rnd ? Dn_r : Dn_t;
            cplx dmv[2];
            {
                const bool ng0 = pn0 && m[0], ng1 = pn1 && m[0];
                dmv[0].r = (g0 ^ ng0) ? Dn : Dp; dmv[0].i = (g1 ^ ng0) ? Dn : Dp;
                dmv[1].r = (g0 ^ ng1) ? Dn : Dp; dmv[1].i = (g1 ^ ng1) ? Dn : Dp;
            }
            // ---- layer values x[j][r] (RE r of the word)
            const cplx z = {0, 0};
            cplx x[2][2];
            for (int r = 0; r < 2; r++) {
#pragma HLS UNROLL
                for (int j = 0; j < 2; j++) {
#pragma HLS UNROLL
                    const bool dme = j == 0 ? dme0 : dme1;
                    cplx v;
                    if (j == 1 && !two) v = z;
                    else if (!dm) v = two ? dat[2 * r + j] : dat[r];
                    else if ((r == 0) == dme) v = dmv[j];
                    else v = cdm1 ? dat[j] : z;
                    x[j][r] = v;
                }
            }
            // ---- precoding in place
            cplx y0[2], y1[2];
            for (int r = 0; r < 2; r++) {
#pragma HLS UNROLL
                const cplx a0 = {mulhrs(x[0][r].r, C), mulhrs(x[0][r].i, C)};
                const cplx a1 = {mulhrs(x[1][r].r, C), mulhrs(x[1][r].i, C)};
                const cplx p00 = rot(a0, r00), p10 = rot(a1, r10), p01 = rot(a0, r01), p11 = rot(a1, r11);
                const cplx f0 = {sat16(ap_int<17>(p00.r) + p10.r), sat16(ap_int<17>(p00.i) + p10.i)};
                const cplx f1 = {sat16(ap_int<17>(p01.r) + p11.r), sat16(ap_int<17>(p01.i) + p11.i)};
                const cplx g0c = cmul(x[0][r], w0r, w0i, w0c), g1c = cmul(x[0][r], w1r, w1i, w1c);
                y0[r] = mode == 0 ? x[0][r] : mode == 1 ? f0 : g0c;
                y1[r] = mode == 0 ? x[1][r] : mode == 1 ? f1 : g1c;
            }
            o.data = (re32(y0[1]), re32(y0[0]));
            if (NA == 2) b1[m] = (re32(y1[1]), re32(y1[0]));
            o.last = m == W - 1;
        } else {
            o.data = b1[m];
            o.last = m == W - 1;
        }
        // ---- counters (symbol, antenna, word)
        if (hdr) {
            hdr = false;
        } else if (m == W - 1) {
            m = 0; hdr = true;
            if (a == NA - 1) { a = 0; l++; } else a = 1;
        } else {
            m++;
        }
        out.write(o);
    }
    c_grid += ap_uint<32>(L) * NA;
    c_pdsch++;
    return true;
}

void ue_pusch_map(hls::stream<job_t> &in, hls::stream<job_t> &out, hls::stream<fw_t> &freq, hls::stream<fw_t> &fin,
              ap_uint<32> now, ap_uint<1> run, ap_uint<17> lead, ap_uint<16> cfg_amp, ap_uint<32> dmrs_amp, const ap_uint<32> pm_w[4 * PS_PM_N],
              ap_uint<32> pm_info, ap_uint<32> &pdschs, ap_uint<32> &grids, ap_uint<32> &passed, ap_uint<32> &rejected,
              ap_uint<32> &late, ap_uint<32> &fbuf_miss)
{
#pragma HLS INTERFACE mode=axis port=in
#pragma HLS INTERFACE mode=axis port=out
#pragma HLS INTERFACE mode=axis port=freq
#pragma HLS INTERFACE mode=axis port=fin
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=s_axilite port=run bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lead bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cfg_amp bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=dmrs_amp bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pm_w bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pm_info bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pdschs bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=grids bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=passed bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rejected bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=late bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fbuf_miss bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=return bundle=ctrl
    static ap_uint<32> c_pdsch = 0, c_grid = 0, c_pass = 0, c_rej = 0, c_late = 0, c_miss = 0;
    job_t h = in.read();
    if (h.data(7, 0) != PS_JOB_PDSCH) {
        out.write(h);
        bool last = h.last;
PASS:
        while (!last) {
#pragma HLS PIPELINE II = 1
            job_t w = in.read();
            last = w.last;
            out.write(w);
        }
        c_pass++;
    } else {
        const bool sent = pdsch_job(h, in, out, freq, fin, now, run, lead, cfg_amp, dmrs_amp, pm_w, pm_info, c_pdsch, c_grid, c_rej, c_late, c_miss);
        // part 2: END marker after every PUSCH_MAP job, so the composer never waits for GRID jobs of a PDU that was rejected,
        // late or missed its f (an empty GRID header: type 1, slot / frame copied, n 0, END [56], no data [57])
        job_t m;
        m.data = 0; m.data(7, 0) = PS_JOB_GRID; m.data(30, 16) = h.data(30, 16); m.data[56] = 1; m.data[57] = !sent;
        m.keep = -1; m.strb = -1; m.last = 1;
        out.write(m);
    }
    pdschs = c_pdsch; grids = c_grid; passed = c_pass; rejected = c_rej; late = c_late; fbuf_miss = c_miss;
}
