// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdsch_eq.cpp: PDSCH equaliser: channel level, matched filter, LLRs.
// ue_pdsch_eq: channel level, matched filter and LLRs of the PDSCH, 1 RX antenna, 1 layer. OAI reference: nr_rx_pdsch
// (NR_UE_TRANSPORT/nr_dlsch_demodulation.c:865-892, 918, 1040), nr_channel_level -> signal_energy_nodc
// (PHY/TOOLS/signal_energy.c:50, AVX2 path), nr_channel_compensation
// (nr_phy_common/src/nr_channel_compensation.c:13), the LLR kernels (nr_phy_common/src/nr_compute_llr.c:3082-3345).
//
// In plain words.
//   1. The first PDSCH symbol with data is stored (its data REs and their channel estimates). Over its estimates the
//      block computes OAI's channel level: the float32 mean of |h|^2 over nb_re REs, summed exactly as OAI's AVX2 code
//      does (8 lanes for the first nb_re & ~7 REs, one block of 4, then up to 3 single REs), rounded with roundf.
//      log2_maxh = (log2_approx(level) >> 1) + 1. This is the UE's rule: no clamp, the level symbol is the first
//      symbol with data, and the length is nb_re itself (the gNB pads it to 16).
//   2. Every data RE: the estimate of the DMRS symbol OAI uses for its symbol (the symbol itself, else the previous
//      DMRS symbol, else the next); comp = conj(h') x rx >> log2_maxh (saturated), h' = h after OAI's cpe product;
//      ch_mag a / b / c = (|h|^2 >> log2_maxh, saturated) x the QAM constants (mulhrs); Qm LLRs.
//   3. The LLRs go out 16 per 256-bit beat in the decoder's stream format: header, body, trailer (du_descr reads it
// unchanged). Sequential block (ap_ctrl_hs), one start per job; loops at II = 1.
#include "../common/ue_u5.h"
#include "../common/rne24.h"

#ifndef __SYNTHESIS__
std::vector<u5_probe_re> u5_probes_re;
#endif

namespace ueq {
typedef ap_int<16> s16;
static inline s16 sat16(ap_int<34> x) {
#pragma HLS INLINE
    return x > 32767 ? s16(32767) : x < -32768 ? s16(-32768) : s16(x);
}
static inline ap_int<32> sra32(ap_int<32> x, ap_uint<6> sh) {
#pragma HLS INLINE
    ap_uint<5> s = sh > 31 ? ap_uint<5>(31) : ap_uint<5>(sh);
    return x >> s;
}
// ch' = (ch * (32767, 0)) >> 15 with madd / srai / packs: x > 0 -> x - 1, -32768 -> -32767
static inline s16 cpe_fix(s16 x) {
#pragma HLS INLINE
    return x > 0 ? s16(x - 1) : (x == -32768 ? s16(-32767) : x);
}
static inline s16 mulhrs(s16 a, ap_uint<15> k) {
#pragma HLS INLINE
    ap_int<32> p = ap_int<32>(a) * ap_int<32>(k);
    return s16((p + 16384) >> 15);
}
// LLR subtraction: SIMD body subs_epi16(m, protected_abs(y)); scalar tail saturating_sub (clamped to +-32767)
static inline s16 llr_sub(s16 m, s16 y, bool tail) {
#pragma HLS INLINE
    ap_int<18> ay = y < 0 ? ap_int<18>(-ap_int<18>(y)) : ap_int<18>(y);
    if (tail) {
        ap_int<18> t = ap_int<18>(m) - ay;
        return t > 32767 ? s16(32767) : t < -32767 ? s16(-32767) : s16(t);
    }
    ap_int<18> pa = y == -32768 ? ap_int<18>(32767) : ay;
    return sat16(ap_int<34>(m) - ap_int<34>(pa));
}
static inline ap_uint<6> log2_approx(ap_uint<32> x) {
#pragma HLS INLINE
    ap_uint<5> msb = 0;
    for (int b = 0; b < 32; b++)
        if (x[b]) msb = b;
    ap_uint<32> th = ap_uint<32>(3037000499u) >> (31 - msb);
    if (x == 0) return 0;
    return x > th ? ap_uint<6>(msb + 1) : ap_uint<6>(msb);
}
// roundf (half away from zero) of a float as an integer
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
        ap_uint<5> sh = 150 - e;
        ap_uint<24> ip = m >> sh;
        ap_uint<1> half = (m >> (sh - 1)) & 1;
        r = ap_uint<41>(ip) + half;
    }
    return b[31] ? ap_int<42>(-ap_int<42>(r)) : ap_int<42>(r);
}
// madd_epi16(x, x) of one RE: wraps at 2^31 as the SIMD lane
static inline ap_int<32> madd2(ap_uint<32> re) {
#pragma HLS INLINE
    ap_int<16> i = re(15, 0), q = re(31, 16);
    ap_int<32> ii = i * i, qq = q * q;
    ap_uint<32> s = ap_uint<32>(ii) + ap_uint<32>(qq);
    return ap_int<32>(s);
}
// the DMRS symbol OAI uses for symbol s (get_valid_dmrs_idx_for_channel_est) as a rank among the job's DMRS symbols
static inline ap_uint<3> dmrs_rank(ap_uint<14> dm, ap_uint<4> s) {
#pragma HLS INLINE
    ap_int<5> use = -1;
    for (int l = 0; l < 14; l++) if (dm[l] && l <= s) use = l;          // the symbol itself or the previous one
    if (use < 0) for (int l = 13; l >= 0; l--) if (dm[l] && l > s) use = l;   // else the next
    ap_uint<3> r = 0;
    for (int l = 0; l < 14; l++) if (dm[l] && l < use) r++;
    return r;
}
struct pack_t {
    ap_uint<384> buf;      // LLRs not yet sent (up to 15 + 8)
    ap_uint<5> fill;
    ap_uint<24> beats;
};
}  // namespace ueq

void ue_pdsch_eq(ue_jobw_t jobw, hls::stream<u5_p2_t> &p2, const ap_uint<32> chbuf[U5_CHB],
                 hls::stream<u5_llr_t> &llr, ap_uint<32> &lvl, ap_uint<32> &n_re, ap_uint<32> &n_beats,
                 ap_uint<1> &g_err) {
#pragma HLS INTERFACE mode=ap_ctrl_hs port=return
#pragma HLS INTERFACE mode=ap_none port=jobw
#pragma HLS INTERFACE mode=axis port=p2
#pragma HLS INTERFACE mode=ap_memory port=chbuf storage_type=ram_1p latency=2   // chbuf_mem = u9_urampk, latency 2; "latency=2" alone was ignored (= 1)
#pragma HLS INTERFACE mode=axis port=llr
#pragma HLS INTERFACE mode=ap_vld port=lvl
#pragma HLS INTERFACE mode=ap_vld port=n_re
#pragma HLS INTERFACE mode=ap_vld port=n_beats
#pragma HLS INTERFACE mode=ap_vld port=g_err
    using namespace ueq;
    const ue_job_t job = ue_job_unpack(jobw);
    static ap_uint<45> FS[U5_NRE];          // the first symbol's beats {tail [44], k [43:32], RE [31:0]}
    static ap_uint<32> FH[U5_NRE];          // ... and their estimates
#pragma HLS BIND_STORAGE variable=FS type=ram_2p impl=bram latency=2   // output registers on
#pragma HLS BIND_STORAGE variable=FH type=ram_2p impl=bram latency=2
    const ap_uint<4> qm = job.qm;
    const ap_uint<5> sym_end = ap_uint<5>(job.start_sym) + job.n_sym;

    // ---- header (llr_t of d9.h)
    {
        u5_llr_t h;
        h.keep = -1; h.strb = -1; h.last = 0; h.id = 0; h.user = 1; h.data = 0;
        h.data(15, 0) = U5_H_TAG; h.data(25, 16) = job.frame; h.data(30, 26) = job.slot; h.data(63, 32) = job.handle;
        h.data(79, 64) = job.rnti; h.data(83, 80) = qm; h.data(86, 84) = 1; h.data(91, 87) = job.ctx(4, 0);
        h.data(115, 92) = job.G; h.data(119, 116) = 0; h.data(123, 120) = job.rej; h.data(127, 124) = 0;   // part 2: front reject code
        h.data(143, 128) = job.data_scr_id;
        h.data(149, 144) = job.ctx;          // UE: the 6-bit HARQ context (32 = broadcast)
        llr.write(h);
    }
    if (job.rej != 0) {   // part 2: a rejected job: the trailer with the code, no body (the control core sends the NACK record)
        u5_llr_t t;
        t.keep = -1; t.strb = -1; t.last = 1; t.id = 0; t.user = 2; t.data = 0;
        t.data(15, 0) = U5_T_TAG; t.data[18] = 1; t.data(123, 120) = job.rej;
        llr.write(t);
        lvl = 0; n_re = 0; n_beats = 0; g_err = 0;
        return;
    }

    // ---- the list of symbols that send beats (as ue_pdsch_rd): PDSCH symbols that are not DMRS-only
    ap_uint<14> smask = 0;
    for (int s = 0; s < U5_NSYM; s++)
        if (s >= job.start_sym && s < sym_end && !(job.dmrs_mask[s] && job.cdm == 2)) smask[s] = 1;

    ap_uint<12> L0 = 0;
    ap_uint<6> sh = 0, l2o = 0;
    ap_uint<32> avg = 0;
    ap_uint<24> tot_re = 0;
    bool first = true;
    pack_t pk; pk.buf = 0; pk.fill = 0; pk.beats = 0;
    const ap_uint<15> ka = qm == 4 ? 20724 : qm == 6 ? 20225 : 20106;   // QAM16_n1 / QAM64_n1 / QAM256_n1
    const ap_uint<15> kb = qm == 6 ? 10112 : 10053;                      // QAM64_n2 / QAM256_n2
    const ap_uint<15> kc = 5026;                                         // QAM256_n3
    const ap_uint<4> npr = qm == 2 ? 1 : qm == 4 ? 2 : qm == 6 ? 3 : 4;  // c16 pairs per RE

SYM:
    for (int s = 0; s < U5_NSYM; s++) {
        if (!smask[s]) continue;
        const ap_uint<14> cb = ap_uint<14>(dmrs_rank(job.dmrs_mask, s)) * U5_NRE;
        ap_uint<12> ns = 0;
        if (first) {
            // ---- (1a) store the first symbol with data
            bool mk = false;
        STORE:
            while (!mk) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=637 max=3277
                const u5_p2_t b = p2.read();
                if (b.user[17]) { mk = true; L0 = b.data(11, 0); }
                else {
                    const ap_uint<12> k = b.user(11, 0);
                    FS[ns] = (ap_uint<1>(b.user[16]), k, b.data);
                    FH[ns] = chbuf[ap_uint<14>(cb + k)];
                    ns++;
                }
            }
            // ---- (1b) the level: signal_energy_nodc over the nb_re extracted estimates
            const ap_uint<12> Ll = ns;
            ap_int<44> acc[8];
#pragma HLS BIND_STORAGE variable=acc type=ram_2p impl=lutram
#pragma HLS DEPENDENCE variable=acc type=inter direction=RAW dependent=true distance=8
            float f4[4], ft[3];
#pragma HLS ARRAY_PARTITION variable=f4 complete
#pragma HLS ARRAY_PARTITION variable=ft complete
            ap_int<44> lf[8];
#pragma HLS ARRAY_PARTITION variable=lf complete
            for (int q = 0; q < 8; q++) lf[q] = 0;
            for (int q = 0; q < 4; q++) f4[q] = 0.0f;
            for (int q = 0; q < 3; q++) ft[q] = 0.0f;
            const ap_uint<12> n8 = Ll & 0xFF8, n4 = Ll & 0xFFC;
        LVL:
            for (ap_uint<12> r = 0; r < Ll; r++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=636 max=3276
                const ap_int<32> e = r < ns ? madd2(FH[r]) : ap_int<32>(0);
                if (r < n8) {
                    const ap_uint<3> ln = r(2, 0);
                    const ap_int<44> old = acc[ln];
                    const ap_int<44> v = rne24((r < 8 ? ap_int<44>(0) : old) + ap_int<44>(e));
                    acc[ln] = v; lf[ln] = v;
                } else if (r < n4) f4[r(1, 0)] = (float)e.to_int();
                else ft[r(1, 0)] = (float)e.to_int();
            }
            // the end of signal_energy_nodc: lane reduction (b[k] = a[k + 4] + a[k]), the block of 4, ((b0 + b2) +
            // (b1 + b3)), the scalar tail, / length, roundf. One float adder runs a list of 14 steps on a small
            // register file (not time-critical: once per job).
            float R[23];                 // 0..7 lanes, 8..11 block of 4, 12..14 tail, 15..18 b, 19..21 sums, 22 result
            static const ap_uint<5> SA[14] = {4, 5, 6, 7, 15, 16, 17, 18, 15, 16, 19, 21, 21, 21};
            static const ap_uint<5> SB[14] = {0, 1, 2, 3, 8, 9, 10, 11, 17, 18, 20, 12, 13, 14};
            static const ap_uint<5> SD[14] = {15, 16, 17, 18, 15, 16, 17, 18, 19, 20, 21, 21, 21, 21};
        CONV:
            for (int q = 0; q < 15; q++) {
#pragma HLS PIPELINE II=1
                R[q] = q < 8 ? (float)lf[q].to_int64() : q < 12 ? f4[q - 8] : ft[q - 12];
            }
            const bool blk = (Ll & 0xFFC) != (Ll & 0xFF8);
            const ap_uint<2> nt = Ll(1, 0);
        RED:
            for (int st = 0; st < 14; st++) {
#pragma HLS PIPELINE off
                const bool en = st < 4 || (st < 8 && blk) || (st >= 8 && st < 11) || (st == 11 && nt > 0) ||
                                (st == 12 && nt > 1) || (st == 13 && nt > 2);
                const float x = R[SA[st]], y = R[SB[st]];
                if (en) R[SD[st]] = x + y;
            }
            const float q = R[21] / (float)(Ll == 0 ? 1u : Ll.to_uint());
            avg = Ll == 0 ? ap_uint<32>(0) : ap_uint<32>(roundf_i(q));
            const ap_int<32> avgi = ap_int<32>(avg);
            const ap_uint<32> avgs = avgi > 0 ? ap_uint<32>(avgi) : ap_uint<32>(0);
            ap_uint<6> l2 = (log2_approx(avgs) >> 1) + 1;
            l2o = l2;
            sh = l2o;
        }
        // ---- (2) the symbol's REs: from the store (first symbol) or from the stream
        bool mk = false;
        ap_uint<12> i = 0;
        const bool fs = first;
        const ap_uint<12> nfs = ns;
    RE:
        while (!mk) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=637 max=3277
            ap_uint<32> xw = 0, hw = 0;
            bool tail = false, dv = false;
            if (fs) {
                if (i == nfs) mk = true;
                else {
                    const ap_uint<45> w = FS[i];
                    xw = w(31, 0); tail = w[44]; hw = FH[i]; dv = true;
                }
            } else {
                const u5_p2_t b = p2.read();
                if (b.user[17]) mk = true;
                else {
                    xw = b.data; tail = b.user[16]; hw = chbuf[ap_uint<14>(cb + b.user(11, 0))]; dv = true;
                }
            }
            if (dv) {
                const s16 xr = xw(15, 0), xi = xw(31, 16), hr = hw(15, 0), hi = hw(31, 16);
                const s16 gr = cpe_fix(hr), gi = cpe_fix(hi);
                const ap_int<32> pre = ap_int<32>(gr * xr) + ap_int<32>(gi * xi);     // conj(ch') * rx
                const ap_int<32> pim = ap_int<32>(gr * xi) - ap_int<32>(gi * xr);
                const s16 cr = sat16(sra32(pre, sh)), ci = sat16(sra32(pim, sh));
                const ap_int<32> mg = ap_int<32>(ap_int<33>(hr * hr) + ap_int<33>(hi * hi));
                const s16 m = sat16(sra32(mg, sh));
                const s16 ma = mulhrs(m, ka), mb = mulhrs(m, kb), mc = mulhrs(m, kc);
                const s16 x1r = llr_sub(ma, cr, tail), x1i = llr_sub(ma, ci, tail);
                const s16 x2r = llr_sub(mb, x1r, tail), x2i = llr_sub(mb, x1i, tail);
                const s16 x3r = llr_sub(mc, x2r, tail), x3i = llr_sub(mc, x2i, tail);
                ap_uint<128> P = 0;
                if (qm == 2) { P(15, 0) = ap_uint<16>(s16(cr >> 4)); P(31, 16) = ap_uint<16>(s16(ci >> 4)); }
                else {
                    P(15, 0) = ap_uint<16>(cr); P(31, 16) = ap_uint<16>(ci);
                    P(47, 32) = ap_uint<16>(x1r); P(63, 48) = ap_uint<16>(x1i);   // the pairs above Qm / 2 stay 0 (the packer ORs)
                    if (qm >= 6) { P(79, 64) = ap_uint<16>(x2r); P(95, 80) = ap_uint<16>(x2i); }
                    if (qm == 8) { P(111, 96) = ap_uint<16>(x3r); P(127, 112) = ap_uint<16>(x3i); }
                }
#ifndef __SYNTHESIS__
                u5_probes_re.push_back({s, (int)i, (short)cr, (short)ci, (short)ma, (short)mb, (short)mc, (short)hr, (short)hi});
#endif
                // pack: 2 npr LLRs behind the pk.fill held ones; a full beat of 16 leaves
                ap_uint<384> nb = pk.buf | (ap_uint<384>(P) << (ap_uint<9>(pk.fill) * 16));
                ap_uint<6> nf = ap_uint<6>(pk.fill) + (npr << 1);
                if (nf >= 16) {
                    u5_llr_t o;
                    o.keep = -1; o.strb = -1; o.last = 0; o.id = 0; o.user = 0; o.data = nb(255, 0);
                    llr.write(o);
                    nb >>= 256; nf -= 16; pk.beats++;
                }
                pk.buf = nb; pk.fill = nf;
                i++; tot_re++;
            }
        }
        first = false;
    }
    // ---- the last, zero-padded beat
    if (pk.fill != 0) {
        u5_llr_t o;
        o.keep = -1; o.strb = -1; o.last = 0; o.id = 0; o.user = 0; o.data = pk.buf(255, 0);
        llr.write(o);
        pk.beats++;
    }
    const ap_uint<28> gb = ap_uint<28>(tot_re) * qm;
    const bool ge = gb != job.G;
    // ---- trailer (llr_t of d9.h)
    {
        u5_llr_t t;
        t.keep = -1; t.strb = -1; t.last = 1; t.id = 0; t.user = 2; t.data = 0;
        t.data(15, 0) = U5_T_TAG; t.data[16] = 0; t.data[17] = 0; t.data[18] = 1; t.data[19] = ge;
        t.data(83, 80) = sh(3, 0); t.data(87, 84) = 0; t.data(111, 88) = pk.beats; t.data(117, 112) = sh;
        t.data(123, 120) = 0; t.data(127, 124) = 0;
        t.data(159, 128) = avg;   // part 2: the channel level (OAI's avg of the first data symbol) for the TB record
        llr.write(t);
    }
    lvl = (ap_uint<32>(sh) << 26) | (avg & 0x3FFFFFF);
    n_re = tot_re; n_beats = pk.beats; g_err = ge;
}
