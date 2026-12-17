// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_chest.cpp: PDSCH channel estimation from the DMRS.
// In plain words. For every DMRS symbol of the job, in order:
//   1. pilots: the Gold sequence of (slot, symbol, scrambling id, nscid), two bits per pilot, conjugated QPSK of
//      amplitude 23170 (1 CDM group) or 16401 / -16402 (2 CDM groups: OAI's dmrs_scaling 11598 >> 14), frequency OCC of
//      the port; the first pilot of the allocation is pilot 6 rb_offset of the sequence;
//   2. LS: per pilot (pilot x rx) >> 15 cut to int16; per pilot PAIR (first + second) >> 1 cut to int16. This is the
//      UE's rule, not the gNB's 32-bit sum. The pair value stands for 4 REs
//   3. delay: the LS vector (4 REs per pair, zeros above 12 rb_size) goes out to the IDFT core and comes back; the
//      first strictly largest |x|^2 >> 1 is the peak; mean = sum / N; a position above N / 2 is negative; valid =
//      mean > 0 and peak / mean > 15; est_delay = valid ? position: 0
//   4. interpolation: every second LS RE (one per pilot) is rotated by the delay table of the delay clamped to +-20,
//      overlap-added with OAI's 16-tap filters (first / second and third / middle / last pilot; the window moves by 4
//      REs after every even middle pilot), rotated back, and written to ue_chbuf at rank * 3276 + k (k from 0 = OAI's
//      compacted store). The noise sum |LS - estimate|^2 gives nvar = sum / (12 rb_size), added up over the symbols.
//      Sequential block (ap_ctrl_hs), one start per job; loops at II = 1.
#include "../common/ue_u5.h"
#include "../common/du_chest_rom.h"

#ifndef __SYNTHESIS__
void (*ue_chest_idft_hook)(hls::stream<u5_iq_t> &idft_in, hls::stream<u5_iq_t> &idft_out, bool n2048) = 0;
#endif

namespace uch {
typedef ap_int<16> s16;
struct c16 {
    s16 r, i;
};
static inline s16 sat16(ap_int<20> v) {
#pragma HLS INLINE
    return v > 32767 ? s16(32767) : v < -32768 ? s16(-32768) : s16(v);
}
// OAI delay table entry T[m], m = k d mod 4096 (quarter-wave ROM of du_chest; exact on all 41 x 4096 entries)
static inline void dtab(ap_uint<12> m, ap_int<11> &tr, ap_int<11> &ti) {
#pragma HLS INLINE
    const ap_uint<20> e = DTAB[m(9, 0)];
    const ap_int<11> r0 = ap_int<10>(e(9, 0)), i0 = ap_int<10>(e(19, 10));
    switch ((int)m(11, 10)) {
    case 0: tr = r0; ti = i0; break;
    case 1: tr = -i0; ti = r0; break;
    case 2: tr = -r0; ti = -i0; break;
    default: tr = i0; ti = -r0; break;
    }
}
// c16mulShift(a, t, 8)
static inline c16 rot8(c16 a, ap_int<11> tr, ap_int<11> ti) {
#pragma HLS INLINE
    const ap_int<28> pr = ap_int<28>(a.r * tr) - ap_int<28>(a.i * ti);
    const ap_int<28> pi = ap_int<28>(a.r * ti) + ap_int<28>(a.i * tr);
    c16 y; y.r = s16(pr >> 8); y.i = s16(pi >> 8);
    return y;
}
// 2 * mulhrs(x, tap) with OAI's saturating doubling; tap 2048 / 4096 / 8192 = sh 4 / 3 / 2; sh 0 = tap 0
static inline s16 tapv(s16 x, ap_uint<3> sh) {
#pragma HLS INLINE
    if (sh == 0) return 0;
    const ap_int<17> h = (ap_int<17>(x) + (ap_int<17>(1) << (sh - 1))) >> sh;
    return sat16(ap_int<20>(h) * 2);
}
static inline ap_uint<31> lfsr1(ap_uint<31> g) {
#pragma HLS INLINE
    return (g >> 1) | (ap_uint<31>(g[3] ^ g[0]) << 30);
}
static inline ap_uint<31> lfsr2(ap_uint<31> g) {
#pragma HLS INLINE
    return (g >> 1) | (ap_uint<31>(g[3] ^ g[2] ^ g[1] ^ g[0]) << 30);
}
}  // namespace uch

void ue_chest(ue_jobw_t jobw, hls::stream<u5_p1_t> &p1, hls::stream<u5_iq_t> &idft_in,
              hls::stream<u5_iq_t> &idft_out, ap_uint<32> chbuf[U5_CHB], hls::stream<u5_rec_t> &rec,
              ap_uint<1> &fft2048_o) {
#pragma HLS INTERFACE mode=ap_ctrl_hs port=return
#pragma HLS INTERFACE mode=ap_none port=jobw
#pragma HLS INTERFACE mode=axis port=p1
#pragma HLS INTERFACE mode=axis port=idft_in
#pragma HLS INTERFACE mode=axis port=idft_out
#pragma HLS INTERFACE mode=ap_memory port=chbuf
#pragma HLS INTERFACE mode=axis port=rec
#pragma HLS INTERFACE mode=ap_none port=fft2048_o
    using namespace uch;
    const ue_job_t job = ue_job_unpack(jobw);
    static ap_uint<32> LS[U5_NPAIR + 5];     // the symbol's LS pairs {i [31:16], r [15:0]}
#pragma HLS BIND_STORAGE variable=LS type=ram_2p impl=bram latency=2   // output register on

    const bool m2k = job.fft2048;
    fft2048_o = job.fft2048;
    if (job.rej != 0) {   // part 2: a rejected job: no estimate, only the job record (0 DMRS symbols) for the measurement record
        u5_rec_t r2;
        r2.keep = -1; r2.strb = -1; r2.last = 1; r2.data = 0;
        r2.data(3, 0) = 2;
        r2.data(103, 72) = job.handle; r2.data(113, 104) = job.frame; r2.data(118, 114) = job.slot;
        rec.write(r2);
        return;
    }
    const ap_uint<13> nfft = m2k ? 2048 : 4096;
    const ap_uint<13> nre = ap_uint<13>(job.rb_size) * 12;
    const ap_uint<12> npil = ap_uint<12>(job.rb_size) * 6;
    const ap_uint<10> rb_off = ap_uint<10>(job.rb_start) + (job.refpoint ? ap_uint<10>(0) : ap_uint<10>(job.bwp_start));
    const ap_uint<13> nskip = ap_uint<13>(rb_off) * 6;                     // pilots before the allocation
    const ap_uint<5> sym_end = ap_uint<5>(job.start_sym) + job.n_sym;
    const s16 Pp = job.cdm == 2 ? 16401 : 23170, Pn = job.cdm == 2 ? -16402 : -23170;
    const ap_uint<1> occ = job.port[0];

    ap_uint<3> rank = 0, nest = 0;
    ap_uint<1> rovf = 0;
    ap_uint<32> nvar_acc = 0, nvar_last = 0;

SYM:
    for (int s = 0; s < U5_NSYM; s++) {
        if (!(job.dmrs_mask[s] && s >= job.start_sym && s < sym_end)) continue;
        // ---- (1) Gold: c_init, 1600 steps ahead (linear map GOLD_M), then to the allocation's first pilot
        // c_init = ((14 slot + l + 1)(2 n_ID + 1) 2^17 + 2 n_ID + n_SCID) mod 2^31: only 14 bits of the product count
        const ap_uint<9> ns = ap_uint<9>(job.slot) * 14 + s + 1;
        const ap_uint<14> pl = ap_uint<14>(ap_uint<26>(ns) * ((ap_uint<26>(job.dmrs_scr_id) << 1) + 1));
        const ap_uint<31> cinit = ap_uint<31>((ap_uint<31>(pl) << 17) + (ap_uint<31>(job.dmrs_scr_id) << 1) + job.nscid);
        ap_uint<31> g1 = GOLD_X1, g2 = 0;
        for (int b = 0; b < 31; b++) {
#pragma HLS UNROLL
            if (cinit[b]) g2 ^= GOLD_M[b];
        }
    SKIP:
        for (ap_uint<13> i = 0; i < nskip; i++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=0 max=1632
            g1 = lfsr1(lfsr1(g1)); g2 = lfsr2(lfsr2(g2));
        }
        // ---- (2) LS
        s16 lr = 0, li = 0;
        ap_int<33> gr = 0, gi = 0;
    LSL:
        for (ap_uint<12> i = 0; i < npil; i++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=636 max=1638
            const u5_p1_t b = p1.read();
            const s16 xr = b.data(15, 0), xi = b.data(31, 16);
            const ap_uint<1> b0 = g1[0] ^ g2[0], b1 = g1[1] ^ g2[1];
            g1 = lfsr1(lfsr1(g1)); g2 = lfsr2(lfsr2(g2));
            const bool wneg = occ && i[0];
            const s16 pr = ((b0 == 0) ^ wneg) ? Pp : Pn, pi = ((b1 == 1) ^ wneg) ? Pp : Pn;
            const ap_int<32> m0 = pr * xr, m1 = pi * xi, m2 = pr * xi, m3 = pi * xr;
            const s16 cr = s16((ap_int<33>(m0) - m1) >> 15), ci = s16((ap_int<33>(m2) + m3) >> 15);   // c16mulShift(.., 15)
            if (i[0] == 0) { lr = cr; li = ci; }
            else {                                                                                   // c16addShift(l, r, 1)
                ap_uint<32> w;
                w(15, 0) = ap_uint<16>(s16((ap_int<17>(lr) + cr) >> 1));
                w(31, 16) = ap_uint<16>(s16((ap_int<17>(li) + ci) >> 1));
                LS[i >> 1] = w;
            }
        }
        // ---- (3a) feed the IDFT: SCAN reads what du_idft4096 makes of FEED's samples - a dependency outside this function
        // that HLS cannot see. SCAN's trip count is now the number of samples FEED wrote, through a volatile that HLS cannot
        // fold to nfft: SCAN can start only after FEED returned. Same value, same arithmetic (bit-exact).
        volatile int nfed_v = 0;
    FEED:
        for (ap_uint<13> t = 0; t < nfft; t++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=2048 max=4096
            u5_iq_t o;
            const ap_uint<32> w = LS[t < nre ? ap_uint<10>(t >> 2) : ap_uint<10>(0)];
            o.data = t < nre ? w : ap_uint<32>(0);
            o.keep = -1; o.strb = -1; o.last = (t == nfft - 1);
            idft_in.write(o);
            nfed_v = int(t) + 1;
        }
        const ap_uint<13> nscan = ap_uint<13>(nfed_v);
#ifndef __SYNTHESIS__
        if (ue_chest_idft_hook) ue_chest_idft_hook(idft_in, idft_out, m2k);
#endif
        // ---- (3b) peak and mean of the IDFT output
        ap_uint<31> mx = 0; ap_uint<12> mpos = 0; ap_uint<43> sum = 0;
    SCAN:
        for (ap_uint<13> t = 0; t < nscan; t++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=2048 max=4096
            const u5_iq_t v = idft_out.read();
            const s16 r = v.data(15, 0), q = v.data(31, 16);
            const ap_uint<32> e = ap_uint<32>(ap_int<32>(r * r)) + ap_uint<32>(ap_int<32>(q * q));
            const ap_uint<31> tmp = e >> 1;
            sum += tmp;
            if (tmp > mx) { mx = tmp; mpos = t; }
        }
        const ap_uint<31> mean = m2k ? ap_uint<31>(sum >> 11) : ap_uint<31>(sum >> 12);
        const ap_int<13> pos = m2k ? (mpos > 1024 ? ap_int<13>(ap_int<14>(mpos) - 2048) : ap_int<13>(ap_uint<13>(mpos)))
                                   : (mpos > 2048 ? ap_int<13>(ap_int<14>(mpos) - 4096) : ap_int<13>(ap_uint<13>(mpos)));
        const bool valid = mean > 0 && ap_uint<36>(mx) >= (ap_uint<36>(mean) << 4);   // max / mean > 15
        const ap_int<13> est = valid ? pos : ap_int<13>(0);
        const ap_int<13> dcl = est > 20 ? ap_int<13>(20) : est < -20 ? ap_int<13>(-20) : est;
        const ap_uint<12> idl = m2k ? ap_uint<12>(dcl << 1) : ap_uint<12>(dcl);       // ROM step per RE (4096 units)

        // ---- (4) interpolation, de-rotation, noise, ue_chbuf
        // Step t = 0 .. nre + 8. Pilot pc = t / 2 enters at even t < nre and is added into the 16-RE window (4 groups
        // of 4 REs; OAI's filters have one tap value per group). After every even middle pilot OAI moves the window by
        // 4 REs: the window's first group is then final. It goes to a 4-RE queue and leaves one RE per step, so RE o
        // leaves at step o + 9. After the last pilot the two groups left in the window leave the same way (t = nre and
        // nre + 4).
        s16 Wr[4][4], Wi[4][4];          // window accumulators, group 0 = the window's first 4 REs
        s16 Qr[4], Qi[4];                // the final group being sent
#pragma HLS ARRAY_PARTITION variable=Wr complete dim=0
#pragma HLS ARRAY_PARTITION variable=Wi complete dim=0
#pragma HLS ARRAY_PARTITION variable=Qr complete
#pragma HLS ARRAY_PARTITION variable=Qi complete
        for (int g = 0; g < 4; g++) {
#pragma HLS UNROLL
            Qr[g] = 0; Qi[g] = 0;
            for (int i = 0; i < 4; i++) { Wr[g][i] = 0; Wi[g][i] = 0; }
        }
        ap_uint<12> mr = 0, md = 0;      // ROM indices: rotation (k d, k = 2 pc), de-rotation (-k d)
        ap_uint<45> noise = 0;
        ap_uint<32> lsd[4];              // the last 4 LS pairs (for the noise term of the REs leaving)
#pragma HLS ARRAY_PARTITION variable=lsd complete
        const ap_uint<14> cb = ap_uint<14>(rank) * U5_NRE;
    INTERP:
        for (ap_uint<13> t = 0; t < nre + 9; t++) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=1281 max=3285
            const bool pin = t < nre && t[0] == 0;
            const ap_uint<12> pc = t >> 1;
            const ap_uint<32> lw = LS[t < nre ? ap_uint<10>(t >> 2) : ap_uint<10>(0)];
            if (t < nre && t(1, 0) == 0) lsd[(t >> 2)(1, 0)] = lw;
            // -- RE out: RE o = t - 9 is entry (t - 9) mod 4 of the queue (the queue is loaded at t = 0 mod 4)
            if (t >= 9) {
                const ap_uint<13> o = t - 9;
                const ap_uint<2> qi = ap_uint<2>(ap_uint<2>(t(1, 0)) - 1);
                c16 y; y.r = Qr[qi]; y.i = Qi[qi];
                ap_int<11> tr, ti;
                dtab(md, tr, ti);
                md = md - idl;
                const c16 z = rot8(y, tr, ti);
                const ap_uint<32> l = lsd[(o >> 2)(1, 0)];
                const s16 l_r = l(15, 0), l_i = l(31, 16);
                const s16 dr = s16(l_r - z.r), di = s16(l_i - z.i);       // c16sub wraps
                noise += ap_uint<32>(ap_int<32>(dr * dr)) + ap_uint<32>(ap_int<32>(di * di));
                ap_uint<32> w; w(15, 0) = ap_uint<16>(z.r); w(31, 16) = ap_uint<16>(z.i);
                chbuf[ap_uint<14>(cb + o)] = w;
            }
            bool adv = (t == nre) || (t == nre + 4);
            if (pin) {
                c16 a; a.r = s16(lw(15, 0)); a.i = s16(lw(31, 16));
                ap_int<11> tr, ti;
                dtab(mr, tr, ti);
                mr = mr + (idl << 1);
                const c16 ch = rot8(a, tr, ti);
                // taps per group of 4 REs: sh 4 = 2048, 3 = 4096, 2 = 8192, 0 = none
                ap_uint<3> gs[4];
                const bool mid = !(pc == 0 || pc == 1 || pc == 2 || pc == npil - 1);
                if (pc == 0) { gs[0] = 3; gs[1] = 3; gs[2] = 0; gs[3] = 0; }
                else if (pc == 1 || pc == 2) { gs[0] = 3; gs[1] = 4; gs[2] = 4; gs[3] = 0; }
                else if (pc == npil - 1) { gs[0] = 3; gs[1] = 2; gs[2] = 0; gs[3] = 0; }
                else { gs[0] = 4; gs[1] = 4; gs[2] = 4; gs[3] = 4; }
                const s16 tr2 = tapv(ch.r, 2), tr3 = tapv(ch.r, 3), tr4 = tapv(ch.r, 4);
                const s16 ti2 = tapv(ch.i, 2), ti3 = tapv(ch.i, 3), ti4 = tapv(ch.i, 4);
                for (int g = 0; g < 4; g++) {
#pragma HLS UNROLL
                    const s16 vr = gs[g] == 2 ? tr2 : gs[g] == 3 ? tr3 : gs[g] == 4 ? tr4 : s16(0);
                    const s16 vi = gs[g] == 2 ? ti2 : gs[g] == 3 ? ti3 : gs[g] == 4 ? ti4 : s16(0);
                    for (int i = 0; i < 4; i++) {
#pragma HLS UNROLL
                        Wr[g][i] = sat16(ap_int<20>(Wr[g][i]) + vr);
                        Wi[g][i] = sat16(ap_int<20>(Wi[g][i]) + vi);
                    }
                }
                if (mid && pc[0] == 0) adv = true;
            }
            if (adv) {                   // the first group is final: to the queue; the window moves by 4 REs
                for (int i = 0; i < 4; i++) {
#pragma HLS UNROLL
                    Qr[i] = Wr[0][i]; Qi[i] = Wi[0][i];
                    for (int g = 0; g < 3; g++) { Wr[g][i] = Wr[g + 1][i]; Wi[g][i] = Wi[g + 1][i]; }
                    Wr[3][i] = 0; Wi[3][i] = 0;
                }
            }
        }
        // nvar of this call: (uint32)(noise / (12 rb_size)); OAI adds it to *nvar
        ap_uint<45> dq = 0; ap_uint<14> drem = 0;
    NDIV:
        for (int b = 44; b >= 0; b--) {      // restoring division, one bit per clock
#pragma HLS PIPELINE II=1
            const ap_uint<14> x = (drem(12, 0), noise[b]);
            if (x >= nre) { drem = x - nre; dq[b] = 1; } else drem = x;
        }
        const ap_uint<32> nv = ap_uint<32>(dq);
        nvar_last = nv;
        nvar_acc += nv;
        u5_rec_t r1;
        r1.keep = -1; r1.strb = -1; r1.last = 0; r1.data = 0;
        r1.data(3, 0) = 1; r1.data(7, 4) = s; r1.data(9, 8) = rank(1, 0); r1.data[10] = valid;
        r1.data(23, 11) = ap_uint<13>(est); r1.data(36, 24) = ap_uint<13>(pos); r1.data(67, 37) = mx;
        r1.data(98, 68) = mean;
        rec.write(r1);
        nest++;
        if (rank == U5_RANKS - 1) { rank = 0; rovf = 1; } else rank++;
    }
    u5_rec_t r2;
    r2.keep = -1; r2.strb = -1; r2.last = 1; r2.data = 0;
    r2.data(3, 0) = 2; r2.data(6, 4) = nest; r2.data[7] = 0; r2.data(39, 8) = nvar_acc; r2.data(71, 40) = nvar_last;
    r2.data(103, 72) = job.handle; r2.data(113, 104) = job.frame; r2.data(118, 114) = job.slot;   // part 2: the job's id (measurement record)
    rec.write(r2);
}
