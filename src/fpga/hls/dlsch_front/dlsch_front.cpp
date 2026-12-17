// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// dlsch_front.cpp: PUSCH encoder front: TB CRC, code-block segmentation, input of the LDPC encoder.
// A TB cut short by an early TLAST is finished with zero words; the next job is not read as TB data. DF_HOLD_O_DU
// restores the behaviour of the O-DU. dlsch_front (from the author's O-DU): one PDSCH_CW job (from its own TB DMA) -> per code block an SD-FEC
// control word (CTRL), the code block's K bits (DIN, 128-bit beats, bit n at beat n/128 bit n%128, the rest of the
// last beat zero) and a parameter beat for dlsch_back (PAR). Free-running (ap_ctrl_none), one tick per call, II 1,
// 122.88 MHz.
//  * Parameters (once per TB, ~250 ticks): C, K', Zc, K, F, Ncb (LBRM), k0 and k0', E/Qm per block, mb; a serial
//    restoring divider (one quotient bit per tick) does the divisions. Rejects are counted and the job drained.
//  * Push: TB words (8 bytes per tick) -> CRC24A/CRC16 on the fly (64 bits per tick) -> byte queue (each byte stored
//    bit-reversed, so queue bit order = TB bit order); after the TB, its CRC bytes. A partial last word is CRC'd with
//    zero padding and corrected by x^(-8m) (dlsch_tables.h).
//  * Pop: per code block D = (K' - L)/8 data bytes, 16 per DIN beat, CRC24B on the fly (128 bits per tick); the last
//    partial chunk is corrected the same way; then the CB CRC (C > 1) and zero beats up to ceil(K/128) beats.
// Job: word 0 {type 5 [7:0], slot [20:16], frame [30:21]}; word 1 {TBSize bytes [19:0], BG [20] (0 = BG1), rv [22:21],
// Qm [26:23], Nl-1 [28:27], pdu index [47:32], f offset [63:48]}; word 2 {G [23:0], Tbslbrm [47:24], last codeword of
// its slot [48]}; TB words. With DF_HOLD_O_DU a job is held at its header until its slot is <= 7 slots ahead of the frame
// clock (8 f-buffer banks). Per job one descriptor for the slot f buffer (dlsch_fbuf): {nw = ceil(G/64)
// [15:0], f offset [31:16], slot tag = frame*20 + slot [46:32], last [47], valid [48]} (valid 0 for a rejected TB).
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
#include "dlsch_tables.h"

typedef ap_axiu<64, 0, 0, 0> b64_t;
typedef ap_axiu<128, 0, 0, 0> b128_t;

template <int L> static inline ap_uint<L> crc_step(ap_uint<L> c, ap_uint<L> poly, bool b) {
#pragma HLS INLINE
    bool fb = c[L - 1] ^ b;
    return ap_uint<L>(c << 1) ^ (fb ? poly : ap_uint<L>(0));
}
template <int L> static inline ap_uint<L> mat(const ap_uint<L> cols[L], ap_uint<L> v) {
#pragma HLS INLINE
    ap_uint<L> r = 0;
    for (int i = 0; i < L; i++) {
#pragma HLS UNROLL
        if (v[i]) r ^= cols[i];
    }
    return r;
}
template <int L, int W> static inline ap_uint<L> crc_par(ap_uint<L> c, ap_uint<W> d, const ap_uint<L> S[L], const ap_uint<W> D[L]) {
#pragma HLS INLINE
    ap_uint<L> r;
    for (int i = 0; i < L; i++) {
#pragma HLS UNROLL
        r[i] = (c & S[i]).xor_reduce() ^ (d & D[i]).xor_reduce();
    }
    return r;
}
static inline ap_uint<8> rev8(ap_uint<8> x) {
#pragma HLS INLINE
    ap_uint<8> r;
    for (int i = 0; i < 8; i++) {
#pragma HLS UNROLL
        r[i] = x[7 - i];
    }
    return r;
}

void dlsch_front(hls::stream<b64_t> &job, hls::stream<ap_uint<40> > &ctrl, hls::stream<b128_t> &din,
                 hls::stream<b128_t> &par, hls::stream<ap_uint<64> > &desc, ap_uint<32> now, ap_uint<1> lbrm_bytes, ap_uint<32> &jobs, ap_uint<32> &cbs,
                 ap_uint<32> &rej_c, ap_uint<32> &rej_qm_g, ap_uint<32> &rej_seg, ap_uint<32> &rej_ncb,
                 ap_uint<32> &fmt_err, ap_uint<32> &busy, ap_uint<32> &t_start, ap_uint<32> &state)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=job
#pragma HLS INTERFACE mode=axis port=ctrl
#pragma HLS INTERFACE mode=axis port=din
#pragma HLS INTERFACE mode=axis port=par
#pragma HLS INTERFACE mode=axis port=desc
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=s_axilite port=lbrm_bytes bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=jobs bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cbs bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rej_c bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rej_qm_g bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rej_seg bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rej_ncb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fmt_err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=busy bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=t_start bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp
#pragma HLS ARRAY_PARTITION variable = INV24A dim = 2 complete
#pragma HLS ARRAY_PARTITION variable = INV16 dim = 2 complete
#pragma HLS ARRAY_PARTITION variable = INV24B dim = 2 complete

    static ap_uint<32> tick = 0, c_t0 = 0;   // free-running tick counter (same clock/reset as dlsch_back's)
    static ap_uint<32> c_jobs = 0, c_cbs = 0, c_rc = 0, c_rq = 0, c_rs = 0, c_rn = 0, c_fmt = 0, c_busy = 0;
    // ---- job / parameter state
    enum { H0, H1, H2, P0, P1, P2, P3, PZ, P4, P5, P6, P7, P8, P9, P10, RUN, DRAIN, DIV, HW };
    static ap_uint<5> st = H0, ret = H0;
    static ap_uint<20> tbs = 0; static bool bg2 = false; static ap_uint<2> rv = 0, nl1 = 0; static ap_uint<4> Qm = 2;
    static ap_uint<24> G = 0, tbl = 0;
    static ap_uint<15> d_tag = 0; static ap_uint<16> d_off = 0; static bool d_last = false;
    static ap_uint<21> A = 0, B = 0; static ap_uint<5> Lt = 24;
    static ap_uint<8> C = 1, L = 0; static ap_uint<14> Kp = 0; static ap_uint<5> Kb = 22; static ap_uint<6> zi = 0;
    static ap_uint<9> Zc = 2; static ap_uint<6> zfld = 0; static ap_uint<14> K = 0, F = 0; static ap_uint<15> N = 0, Ncb = 0;
    static ap_uint<15> k0 = 0; static ap_uint<20> Gp = 0, qE = 0; static ap_uint<8> gam = 0; static ap_uint<6> mb = 4;
    static ap_uint<16> Lw = 0, k0p = 0;
    // ---- serial divider
    static ap_uint<28> dn = 0, dq = 0; static ap_uint<17> dd = 1; static ap_uint<18> dr = 0; static ap_uint<5> di = 0;
    // ---- push side
    static ap_uint<2> ps = 0; static ap_uint<17> nw = 0; static ap_uint<4> mz = 0;
    static ap_uint<24> crcA = 0; static ap_uint<16> crc16 = 0;
    // ---- byte queue (48 bytes)
    static ap_uint<384> q = 0; static ap_uint<6> qcnt = 0;
    // ---- pop side
    static ap_uint<3> os = 0; static ap_uint<8> r = 0; static ap_uint<11> drem = 0, D = 0;
    static ap_uint<7> beats = 0, nbeats = 0; static ap_uint<24> crcB = 0; static ap_uint<128> hold = 0; static ap_uint<5> hn = 0;
    static ap_uint<256> tail = 0; static ap_uint<8> cbid = 0;

    const ap_uint<24> P24A = 0x864CFB, P24B = 0x800063; const ap_uint<16> P16 = 0x1021;

    ap_uint<5> pop = 0;                 // bytes popped this tick (0, 1..16)
    bool d_emit = false, d_valid = false;   // this tick's f-buffer descriptor
    // one read of the job stream per tick, for whichever state wants a word (one read site: II 1)
#ifndef DF_HOLD_O_DU
    static bool padz = false;
    bool want = (st == H0 && ps == 0 && os == 0) || st == H1 || st == H2 || st == DRAIN || (ps == 1 && qcnt <= 40 && !padz);
#else
    bool want = (st == H0 && ps == 0 && os == 0) || st == H1 || st == H2 || st == DRAIN || (ps == 1 && qcnt <= 40);
#endif
    b64_t jw; bool jv = false;
    if (want) jv = job.read_nb(jw);
    ap_uint<64> pushv = 0; ap_uint<4> pushn = 0;

    // ================================================================ parameters (st)
    if (st == H0) {
        b64_t w = jw;
        if (ps == 0 && os == 0 && jv) {
            c_t0 = now;                  // the frame clock
            d_tag = ap_uint<15>(w.data(30, 21)) * 20 + w.data(20, 16);
            if (w.data(7, 0) != 5 || w.last) { c_fmt++; st = w.last ? ap_uint<5>(H0) : ap_uint<5>(DRAIN); }
#ifdef DF_HOLD_O_DU
            else st = HW;
#else
            else st = H1;                    // The O-DU hold protected the f-buffer bank
                                             // "slot mod 8" of dlsch_fbuf; ul_fbuf takes banks in ring order when free and
                                             // drains (counts busy) when none is, so the hold protects nothing here, while it
                                             // parks a TB in the UL lane for up to 3 slots (jobs <= early_max 10 ahead)
#endif
        }
    } else if (st == H1) {
        b64_t w = jw;
        if (jv) {
            d_off = w.data(63, 48);
            tbs = w.data(19, 0); bg2 = w.data[20]; rv = w.data(22, 21); Qm = w.data(26, 23); nl1 = w.data(28, 27);
            st = w.last ? ap_uint<5>(H0) : ap_uint<5>(H2); if (w.last) c_fmt++;
        }
    } else if (st == H2) {
        b64_t w = jw;
        if (jv) {
            G = w.data(23, 0); tbl = w.data(47, 24); d_last = w.data[48];
            if (w.last) { c_fmt++; st = H0; } else st = P0;
        }
    } else if (st == P0) {
        A = ap_uint<21>(tbs) << 3; Lt = A > 3824 ? 24 : 16; B = A + (A > 3824 ? 24 : 16);
        ap_uint<14> kcb = bg2 ? 3840 : 8448;
        bool qok = (Qm == 2 || Qm == 4 || Qm == 6 || Qm == 8) && tbs != 0;
        if (!qok) { c_rq++; st = DRAIN; d_emit = true; d_valid = false; }
        else if (B <= kcb) { C = 1; L = 0; st = P2; }
        else { L = 24; dn = B + kcb - 25; dd = kcb - 24; ret = P1; di = 27; dq = 0; dr = 0; st = DIV; }
    } else if (st == P1) {
        C = dq; st = P2;
    } else if (st == P2) {
        if (C == 0 || C > 36 * (ap_uint<8>(nl1) + 1)) { c_rc++; st = DRAIN; d_emit = true; d_valid = false; }
        else { dn = B; dd = C; ret = P3; di = 27; dq = 0; dr = 0; st = DIV; }
    } else if (st == P3) {
        if (dr != 0 || dq(2, 0) != 0) { c_rs++; st = DRAIN; d_emit = true; d_valid = false; }
        else {
            Kp = dq + L; D = (dq) >> 3;
            Kb = !bg2 ? 22 : B > 640 ? 10 : B > 560 ? 9 : B > 192 ? 8 : 6;
            zi = 0; st = PZ;
        }
    } else if (st == PZ) {
        ap_uint<14> kz = Kb * ZC_TAB[zi];
        if (kz >= Kp) { Zc = ZC_TAB[zi]; zfld = ZC_FLD[zi]; st = P4; }
        else if (zi == 50) { c_rs++; st = DRAIN; d_emit = true; d_valid = false; }
        else zi++;
    } else if (st == P4) {
        K = (bg2 ? 10 : 22) * Zc; F = K - Kp; N = (bg2 ? 50 : 66) * Zc; nbeats = (K + 127) >> 7;
        ap_uint<27> tb = lbrm_bytes ? ap_uint<27>(ap_uint<27>(tbl) << 3) : ap_uint<27>(tbl);
        if (tb == 0) { Ncb = N; st = P6; }
        else { dn = tb * 3; dd = ap_uint<17>(C) << 1; ret = P5; di = 27; dq = 0; dr = 0; st = DIV; }
    } else if (st == P5) {
        Ncb = dq < N ? ap_uint<15>(dq) : N; st = P6;
    } else if (st == P6) {
        static const ap_uint<6> I1[4] = {0, 17, 33, 56}, I2[4] = {0, 13, 25, 43};
        dn = (bg2 ? I2[rv] : I1[rv]) * Ncb; dd = N; ret = P7; di = 27; dq = 0; dr = 0; st = DIV;
    } else if (st == P7) {
        k0 = dq * Zc;
        dn = G; dd = (ap_uint<17>(nl1) + 1) * Qm; ret = P8; di = 27; dq = 0; dr = 0; st = DIV;
    } else if (st == P8) {
        if (dr != 0) { c_rq++; st = DRAIN; d_emit = true; d_valid = false; }
        else { Gp = dq; dn = dq; dd = C; ret = P9; di = 27; dq = 0; dr = 0; st = DIV; }
    } else if (st == P9) {
        qE = dq; gam = dr;
        if (dq == 0) { c_rq++; st = DRAIN; d_emit = true; d_valid = false; }
        else { dn = Ncb + 3 * Zc - 1; dd = Zc; ret = P10; di = 27; dq = 0; dr = 0; st = DIV; }
    } else if (st == P10) {
        ap_uint<8> kbh = bg2 ? 10 : 22, nrow = bg2 ? 42 : 46;
        ap_uint<8> mc = dq;
        ap_uint<8> m = mc > kbh ? ap_uint<8>(mc - kbh) : ap_uint<8>(0);
        mb = m < 4 ? ap_uint<8>(4) : m > nrow ? nrow : m;
        ap_uint<15> foff = K - F - 2 * Zc;
        if (Ncb < K - 2 * Zc) { c_rn++; st = DRAIN; d_emit = true; d_valid = false; }
        else {
            ap_uint<15> over = k0 > foff ? ap_uint<15>(k0 - foff) : ap_uint<15>(0);
            ap_uint<15> kp = k0 - (over < F ? over : ap_uint<15>(F));
            Lw = Ncb - F;
            k0p = kp >= Lw ? ap_uint<16>(kp - Lw) : ap_uint<16>(kp);
            // start push and pop
            nw = (ap_uint<17>(tbs) + 7) >> 3; mz = (8 - (tbs & 7)) & 7; crcA = 0; crc16 = 0; ps = 1;
            r = 0; os = 1; c_jobs++; st = RUN; d_emit = true; d_valid = true;
        }
    } else if (st == RUN) {
        if (ps == 0 && os == 0) st = H0;
    } else if (st == HW) {               // TB hold gate: a TB more than 7 slots ahead would meet its f-buffer bank busy
        ap_uint<15> cur = ap_uint<15>(now(30, 21)) * 20 + now(20, 16);
        ap_int<17> dd = ap_int<17>(d_tag) - ap_int<17>(cur);
        ap_uint<16> d = dd < 0 ? ap_uint<16>(dd + 20480) : ap_uint<16>(dd);
        if (d <= 7 || d >= 10240) st = H1;   // within 7 slots, or in the past (the deadline rules of the next core decide then)
    } else if (st == DRAIN) {
        if (jv && jw.last) st = H0;
    } else if (st == DIV) {               // restoring division, bit di
        ap_uint<18> t = (dr << 1) | ap_uint<18>(dn[di]);
        if (t >= dd) { t -= dd; dq[di] = 1; }
        dr = t;
        if (di == 0) st = ret; else di--;
    }

    // ================================================================ push
    if (ps == 1) {
        b64_t w = jw;
#ifndef DF_HOLD_O_DU
        if (qcnt <= 40 && (jv || padz) && st == RUN) {
            bool lastw = nw == 1;
            ap_uint<64> d = padz ? ap_uint<64>(0) : ap_uint<64>(w.data);
            if (!padz && w.last && !lastw) padz = true;          // the rest of this TB is zeros (counted below as before)
            if (lastw) padz = false;
#else
        if (qcnt <= 40 && jv && st == RUN) {
            bool lastw = nw == 1;
            ap_uint<64> d = w.data;
#endif
            if (lastw && mz != 0) d = d & ~(ap_uint<64>(-1) << (ap_uint<7>(8 - mz) << 3));
            ap_uint<24> ca = crc_par<24, 64>(crcA, d, PM24A_S, PM24A_D); ap_uint<16> c6 = crc_par<16, 64>(crc16, d, PM16_S, PM16_D);
            crcA = ca; crc16 = c6;
            for (int b = 0; b < 8; b++) {
#pragma HLS UNROLL
                pushv(8 * b + 7, 8 * b) = rev8(d(8 * b + 7, 8 * b));
            }
            pushn = lastw && mz != 0 ? ap_uint<4>(8 - mz) : ap_uint<4>(8);
#ifndef DF_HOLD_O_DU
            if (jv && lastw != bool(w.last)) c_fmt++;
#else
            if (lastw != bool(w.last)) c_fmt++;
#endif
            nw--;
            if (lastw) ps = 2;
        }
    } else if (ps == 2) {
        if (mz != 0) { crcA = mat<24>(INV24A[mz], crcA); crc16 = mat<16>(INV16[mz], crc16); }
        ps = 3;
    } else if (ps == 3) {
        if (qcnt <= 40) {
            ap_uint<24> c = Lt == 24 ? crcA : ap_uint<24>(ap_uint<24>(crc16) << 8);
            ap_uint<24> cr;
            for (int i = 0; i < 24; i++) {
#pragma HLS UNROLL
                cr[i] = c[23 - i];
            }
            pushv = cr; pushn = Lt == 24 ? 3 : 2; ps = 0;
        }
    }

    // ================================================================ pop -> CTRL, DIN, PAR
    ap_uint<128> head = q(127, 0);
    if (os == 1) {
        if (!ctrl.full() && !par.full()) {
            ap_uint<20> eq = (ap_uint<20>(nl1) + 1) * (r + gam >= C ? ap_uint<20>(qE + 1) : qE);   // r <= C-gam-1 -> floor
            ap_uint<40> cw = (ap_uint<40>(mb) << 32) | (ap_uint<40>(cbid) << 24) | (ap_uint<40>(bg2 ? 1 : 0) << 6) | zfld;
            ctrl.write(cw);
            b128_t p; p.keep = -1; p.strb = -1; p.last = 1;
            p.data = 0;
            p.data(15, 0) = Lw; p.data(31, 16) = k0p; p.data(47, 32) = 2 * Zc; p.data(63, 48) = K - F; p.data(79, 64) = K;
            p.data(95, 80) = 2 * Zc + Ncb; p.data(114, 96) = eq(18, 0); p.data(118, 115) = Qm; p.data[119] = (r == C - 1);
            p.data(127, 120) = cbid;
            par.write(p);
            cbid++; c_cbs++;
            drem = D; beats = 0; crcB = 0; os = 2;
        }
    } else if (os == 2) {
        if (drem >= 16) {
            if (qcnt >= 16 && !din.full()) {
                crcB = crc_par<24, 128>(crcB, head, PM24B_S, PM24B_D);
                b128_t o; o.data = head; o.keep = -1; o.strb = -1; o.last = (beats == nbeats - 1); din.write(o);
                pop = 16; drem -= 16; beats++;
            }
        } else if (drem > 0) {
            if (qcnt >= drem) {
                ap_uint<128> m = ~(ap_uint<128>(-1) << (ap_uint<8>(drem) << 3));
                ap_uint<128> h = head & m;
                crcB = crc_par<24, 128>(crcB, h, PM24B_S, PM24B_D); hold = h; hn = drem; pop = drem; drem = 0; os = 3;
            }
        } else { hold = 0; hn = 0; os = 3; }
    } else if (os == 3) {
        ap_uint<24> c = hn != 0 ? mat<24>(INV24B[16 - hn], crcB) : crcB;
        ap_uint<24> cr;
        for (int i = 0; i < 24; i++) {
#pragma HLS UNROLL
            cr[i] = c[23 - i];
        }
        ap_uint<256> t = hold;
        if (C > 1) t |= ap_uint<256>(cr) << (ap_uint<9>(hn) << 3);
        tail = t;
        if (beats == nbeats) { r++; os = (r == C) ? 0 : 1; }
        else os = 4;
    } else if (os == 4) {
        if (!din.full()) {
            b128_t o; o.data = tail(127, 0); o.keep = -1; o.strb = -1; o.last = (beats == nbeats - 1); din.write(o);
            tail >>= 128; beats++;
            if (beats == nbeats) { ap_uint<8> rn = r + 1; r = rn; os = (rn == C) ? 0 : 1; }
        }
    }

    // ================================================================ byte queue update (pop low bytes, push at the top)
    {
        ap_uint<384> qq = q >> (ap_uint<9>(pop) << 3);
        ap_uint<6> qc = qcnt - pop;
        if (pushn != 0) {
            ap_uint<64> pm = pushn == 8 ? ap_uint<64>(-1) : ap_uint<64>(~(ap_uint<64>(-1) << (ap_uint<7>(pushn) << 3)));
            qq |= ap_uint<384>(pushv & pm) << (ap_uint<9>(qc) << 3);
            qc += pushn;
        }
        q = qq; qcnt = qc;
    }
    if (d_emit) {                        // one write site on desc
        ap_uint<64> d = 0;
        d(15, 0) = d_valid ? ap_uint<16>((ap_uint<25>(G) + 63) >> 6) : ap_uint<16>(0); d(31, 16) = d_off; d(46, 32) = d_tag;
        d[47] = d_last; d[48] = d_valid;
        desc.write(d);
    }
    if (st != H0) c_busy++;
    tick++; t_start = c_t0;
    jobs = c_jobs; cbs = c_cbs; rej_c = c_rc; rej_qm_g = c_rq; rej_seg = c_rs; rej_ncb = c_rn; fmt_err = c_fmt; busy = c_busy;
    state = (ap_uint<32>(st)) | (ap_uint<32>(ps) << 8) | (ap_uint<32>(os) << 12) | (ap_uint<32>(qcnt) << 16);
}
