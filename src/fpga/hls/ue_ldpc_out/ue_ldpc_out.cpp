// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ldpc_out.cpp: PDSCH decoder: output side of the SD-FEC, CB / TB CRC, payload.
// In plain words. The SD-FEC decoders return code blocks; this block checks them, cuts out the payload and gives one result per TB.
//   * Code blocks in dispatch order (cbd from du_ldpc_feed with its engine, id and skip flag). For a decoded block the engine's
//     STATUS and its ceil(Kb Zc / 128) data words are read at the same time; a skipped block reads nothing and fails.
//   * The data bytes are bit-reversed (the SD-FEC is LSB-first, OAI MSB-first). The CRC of the block's first K' bits (CB CRC24B if
//     C > 1, else the TB's CRC24A / CRC16) is computed over 128 bits per clock, with the bits behind K' set to 0.
//   * Success = CRC good and no earlier block of the TB failed. A failure tells du_ldpc_feed to skip the rest (abort_seq).
//   * Payload: the first bytes of every block (C > 1: K'/8 - 3, C = 1: A/8) go through a byte shifter into 16-byte words for
//     du_pl_wr. For C > 1 the TB's CRC24A runs over these words.
//   * All-zero TB: OAI's UE reports a TB of zero bytes as not decoded, so the result carries "all zero".
//   * The result waits until du_pl_wr has confirmed that the payload is in the DDR4: its echo carries the TB's number ([48:41] of
//     the command). Other echoes are counted (n_tok_mis); tok_wmax = the longest wait in clocks.
//   * Result for ue_pdsch_dec_ctl: CRC flag, failed blocks, first failure, sum / maximum of the iterations, engine's verdict
//     against the CRC, id mismatch, time.
// Free-running (ap_ctrl_none), II 1, 245.76 MHz.
#include "../common/d9.h"
#include "../common/d9_rot.h"
#include "../common/d9_tables.h"

template <int L>
static inline ap_uint<L> crc128(ap_uint<L> c, ap_uint<128> w, const unsigned int CS[L], const unsigned int CD[L][4]) {
#pragma HLS INLINE
    ap_uint<L> r;
    for (int i = 0; i < L; i++) {
#pragma HLS UNROLL
        ap_uint<128> d;
        d.range(31, 0) = CD[i][0]; d.range(63, 32) = CD[i][1]; d.range(95, 64) = CD[i][2]; d.range(127, 96) = CD[i][3];
        r[i] = (c & ap_uint<L>(CS[i])).xor_reduce() ^ (w & d).xor_reduce();
    }
    return r;
}

template <int L>
static inline ap_uint<L> crc64(ap_uint<L> c, ap_uint<64> w, const unsigned int CS[L], const unsigned int CD[L][2]) {
#pragma HLS INLINE
    ap_uint<L> r;
    for (int i = 0; i < L; i++) {
#pragma HLS UNROLL
        ap_uint<64> d;
        d.range(31, 0) = CD[i][0]; d.range(63, 32) = CD[i][1];
        r[i] = (c & ap_uint<L>(CS[i])).xor_reduce() ^ (w & d).xor_reduce();
    }
    return r;
}

void ue_ldpc_out(hls::stream<cbd_t> &cbd_in, hls::stream<ocmd_t> &ocmd, hls::stream<fec40_t> status[NDEC],
                 hls::stream<w128_t> dout[NDEC], hls::stream<dcm_t> &pl_cmd, hls::stream<w128_t> &pl_data,
                 hls::stream<dcm_t> &pl_done,   // du_pl_wr's echo of each command after its write responses
                 hls::stream<tbres_t> &tbres, ap_uint<1> pl_afull, ap_uint<1> tbres_afull, ap_uint<32> now_clk,
                 ap_uint<32> pl_base, ap_uint<8> &abort_seq, ap_uint<1> &abort_valid, ap_uint<32> clr_seq,
                 ap_uint<32> &n_cb, ap_uint<32> &n_tb, ap_uint<32> &n_crc_fail, ap_uint<32> &n_id_mis,
                 ap_uint<32> &n_pass_ne, ap_uint<1> pl_nohold, ap_uint<32> &n_tok_mis, ap_uint<32> &tok_wmax)   // + 3 registers (last: old offsets kept)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=cbd_in
#pragma HLS INTERFACE mode=axis port=ocmd
#pragma HLS INTERFACE mode=axis port=status
#pragma HLS INTERFACE mode=axis port=dout
#pragma HLS INTERFACE mode=axis port=pl_cmd
#pragma HLS INTERFACE mode=axis port=pl_data
#pragma HLS INTERFACE mode=axis port=pl_done
#pragma HLS INTERFACE mode=axis port=tbres
#pragma HLS INTERFACE mode=ap_none port=pl_afull
#pragma HLS INTERFACE mode=ap_none port=tbres_afull
#pragma HLS INTERFACE mode=ap_none port=now_clk
#pragma HLS INTERFACE mode=ap_none port=abort_seq
#pragma HLS INTERFACE mode=ap_none port=abort_valid
#pragma HLS INTERFACE mode=s_axilite port=pl_base bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_cb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_tb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_crc_fail bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_id_mis bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_pass_ne bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pl_nohold bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_tok_mis bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tok_wmax bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp
    enum { S_CB, S_PREP, S_OCMD, S_RUN, S_DONE, S_FLUSH, S_RES };
    static ap_uint<3> st = S_CB;
    static cbd_t c;
    // TB state
    static ap_uint<8> seq = 0;
    static ap_uint<6> C = 1;
    static ap_uint<11> seg = 0;
    static ap_uint<6> n_fail = 0, ffail = 63, itmax = 0, p1c0 = 0, p0c1 = 0;
    static ap_uint<12> itsum = 0;
    static bool idm = false;
    static ap_uint<24> crcA = 0;
    static bool pl_nz = false;
    // CB state
    static ap_uint<2> eng = 0;
    static bool got_st = false;
    static fec40_t stw = 0;
    static ap_uint<8> nbt = 0, bi = 0, lbi = 0;   // DOUT beats, beats read, the beat holding bit K'-1
    static ap_uint<16> kbz_r = 0;                 // K_b x Z of the CB, registered at the cbd read (S_CB)
    static ap_uint<128> lmask = 0;                // valid bits of that beat (serial order, OAI byte layout)
    static ap_uint<11> bleft = 0;                 // payload bytes of this CB still to take
    static ap_uint<24> cB = 0, cA = 0;
    static ap_uint<16> c16 = 0;
    static ap_uint<128> cw = 0;   // the beat whose CB CRC halves are pending
    static ap_uint<2> ch = 0;
    // beat register between the DOUT stage and the gearbox
    static ap_uint<128> pb = 0;
    static ap_uint<5> pbn = 0;
    static bool pbv = false;
    // gearbox
    static ap_uint<8> gb[32];   // gearbox bytes (an array: every byte is its own mux, no 256-bit select chain)
#pragma HLS ARRAY_PARTITION variable = gb complete
    static ap_uint<6> gn = 0;
    // abort
    static ap_uint<8> ab_seq = 0;
    static bool ab_v = false;
    static ap_uint<32> c_cb = 0, c_tb = 0, c_cf = 0, c_idm = 0, c_pne = 0, last_clr = 0;
    // the payload write's completion
    static dcm_t pl_m = 0;          // this TB's payload command word (the echo to wait for)
    static bool pl_got = false;     // its echo has come (cleared when the next command is written)
    static ap_uint<16> wcnt = 0, wmax = 0;
    static ap_uint<32> c_tmis = 0;
    if (clr_seq != last_clr) { last_clr = clr_seq; c_cb = 0; c_tb = 0; c_cf = 0; c_idm = 0; c_pne = 0; c_tmis = 0; wmax = 0; }
    const bool pl_got0 = pl_got;    // start-of-tick copy: S_RES decides on it (the echo is taken one clock earlier)
    {   // echoes, one per clock, always read (du_pl_wr must never wait on them)
        dcm_t t;
        if (pl_done.read_nb(t)) {
            if (t == pl_m) pl_got = true;
            else c_tmis++;   // not this TB's command (an echo after pl_nohold, or a lost order): dropped
        }
    }

    // ---- gearbox: emit a 16-byte word when 16 bytes are in (or the TB's last partial word), insert the beat register
    // at gn & 15 (= gn after the emission)
    const bool pbv0 = pbv;   // the beat register as at the start of the tick (the DOUT stage below waits on this)
    const ap_uint<6> gn0 = gn;   // the gearbox count as at the start of the tick (the flush test below uses it)
    const bool flush = st == S_FLUSH && !pbv;
    const bool emit = (gn[4] || (flush && gn != 0)) && !pl_afull;
    const bool ins = pbv && (!gn[4] || emit);
    {
        ap_uint<128> lo = 0;
        for (int b = 0; b < 16; b++) {
#pragma HLS UNROLL
            lo.range(8 * b + 7, 8 * b) = gb[b];
        }
        if (emit) {
            w128_t o;
            o.data = lo;
            o.keep = -1; o.strb = -1;
            o.last = flush && gn <= 16;
            pl_data.write(o);
            if (C > 1) crcA = crc128<24>(crcA, lo, D9_CSA, D9_CDA);
            if (lo != 0) pl_nz = true;
        }
        const ap_uint<4> p = gn.range(3, 0);
        ap_uint<8> pbb[16];
#pragma HLS ARRAY_PARTITION variable = pbb complete
        for (int b = 0; b < 16; b++) {
#pragma HLS UNROLL
            pbb[b] = pb.range(8 * b + 7, 8 * b);
        }
        ap_uint<8> nby[32];
#pragma HLS ARRAY_PARTITION variable = nby complete
        ap_uint<8> pbr[16];
        d9_rotl<16, 4, 16, ap_uint<8> >(pbb, pbr, ap_uint<4>(16 - p));   // pbr[b] = pb byte (b - p) mod 16
        for (int b = 0; b < 32; b++) {
#pragma HLS UNROLL
            const ap_uint<8> kept = emit ? (b < 16 ? gb[b + 16] : ap_uint<8>(0)) : gb[b];
            const ap_uint<5> sb = ap_uint<5>(b) - p;
            nby[b] = (ins && ap_uint<5>(b) >= p && sb < pbn) ? pbr[b & 15] : kept;
        }
        for (int b = 0; b < 32; b++) {
#pragma HLS UNROLL
            gb[b] = nby[b];
        }
        ap_uint<6> ng = emit ? ap_uint<6>(gn > 16 ? ap_uint<6>(gn - 16) : ap_uint<6>(0)) : gn;
        if (ins) ng += pbn;
        gn = ng;
        if (ins) pbv = false;
    }

    if (st == S_CB) {
        if (cbd_in.read_nb(c)) {
            eng = CB_ENG(c);
            kbz_r = (CB_BG2(c) ? 10 : 22) * ap_uint<16>(CB_Z(c));   // out of the S_PREP clock
            st = S_PREP;
        }
    } else if (st == S_PREP) {   // per-CB constants (one tick)
        got_st = false; bi = 0; cB = 0; cA = 0; c16 = 0;
        nbt = (kbz_r + 127) >> 7;   // kbz_r from S_CB
        const ap_uint<14> Kp = CB_KP(c);
        lbi = (Kp - 1) >> 7;
        const ap_uint<7> nv = Kp & 127;   // bits of the last beat (0 = all 128)
        for (int t = 0; t < 128; t++) {
#pragma HLS UNROLL
            lmask[8 * (t / 8) + 7 - (t % 8)] = nv == 0 || ap_uint<7>(t) < nv;
        }
        st = CB_R(c) == 0 ? ap_uint<3>(S_OCMD) : ap_uint<3>(S_RUN);
        bleft = seg;
    } else if (st == S_OCMD) {
        ocmd_t o;
        if (!pl_afull && ocmd.read_nb(o)) {
            seq = o.range(7, 0); C = o.range(13, 8); seg = o.range(63, 53);
            n_fail = 0; ffail = 63; itmax = 0; itsum = 0; p1c0 = 0; p0c1 = 0; idm = false; crcA = 0;
            pl_nz = false;
            for (int b = 0; b < 32; b++) {
#pragma HLS UNROLL
                gb[b] = 0;
            }
            gn = 0;
            if (ap_uint<8>(o.range(7, 0)) != ap_uint<8>(CB_SEQ(c))) idm = true;
            bleft = o.range(63, 53);
            const ap_uint<21> bytes = ap_uint<21>(ap_uint<6>(o.range(13, 8))) * ap_uint<11>(o.range(63, 53));
            dcm_t m = 0;
            m.range(24, 0) = pl_base + (ap_uint<21>(o.range(52, 32)) >> 4);
            m.range(40, 25) = (bytes + 15) >> 4;
            m.range(48, 41) = o.range(7, 0);   // the TB's sequence (du_pl_wr ignores [63:41]): a unique echo
            pl_cmd.write(m);
            pl_m = m; pl_got = false; wcnt = 0;   // wait for this command's echo (after any echo taken above)
            st = S_RUN;
        }
    } else if (st == S_RUN) {
        const bool skip = CB_SKIP(c);
        const ap_uint<2> ch0 = ch;
        if (ch0 != 0) {
            const ap_uint<64> h = ch0 == 2 ? ap_uint<64>(cw.range(63, 0)) : ap_uint<64>(cw.range(127, 64));
            cB = crc64<24>(cB, h, D9_HSB, D9_HDB);
            cA = crc64<24>(cA, h, D9_HSA, D9_HDA);
            c16 = crc64<16>(c16, h, D9_HS16, D9_HD16);
            ch = ch0 - 1;
        }
        if (!skip && !got_st) {
            fec40_t w;
            bool g = false;
            for (int e = 0; e < NDEC; e++) {
#pragma HLS UNROLL
                if (e == eng) g = status[e].read_nb(w);
            }
            if (g) { stw = w; got_st = true; }
        }
        if (bi < nbt && !pbv0 && ch0 == 0) {
            w128_t x;
            bool g = skip;                     // a skipped CB: zero beats (its payload bytes are zeros)
            x.data = 0;
            if (!skip) {
                for (int e = 0; e < NDEC; e++) {
#pragma HLS UNROLL
                    if (e == eng) g = dout[e].read_nb(x);
                }
            }
            if (g) {
                ap_uint<128> w;
                for (int b = 0; b < 16; b++) {
#pragma HLS UNROLL
                    for (int k = 0; k < 8; k++) {
#pragma HLS UNROLL
                        w[8 * b + 7 - k] = x.data[8 * b + k];
                    }
                }
                if (bi <= lbi) {   // the CB CRCs take this beat in two 64-bit halves (next two ticks)
                    cw = bi == lbi ? ap_uint<128>(w & lmask) : w;
                    ch = 2;
                }
                const ap_uint<5> nb = bleft >= 16 ? ap_uint<5>(16) : ap_uint<5>(bleft);
                bleft -= nb;
                pb = w; pbn = nb; pbv = nb != 0;
                bi++;
            }
        }
        if ((skip || got_st) && bi == nbt && ch == 0) st = S_DONE;
    } else if (st == S_DONE) {
        const bool skip = CB_SKIP(c);
        const ap_uint<2> ct = CB_CRCT(c);
        const bool crc_zero = ct == 0 ? cB == 0 : ct == 1 ? cA == 0 : c16 == 0;
        const bool crc_ok = !skip && crc_zero;
        const bool ok = crc_ok && ffail == 63;
        const ap_uint<6> it = skip ? ap_uint<6>(0) : ap_uint<6>(stw.range(23, 18));
        const bool pass = !skip && stw[15];
        if (!skip) {
            if (ap_uint<8>(stw.range(31, 24)) != ap_uint<8>(CB_ID(c))) { idm = true; c_idm++; }
            itsum += it;
            if (it > itmax) itmax = it;
            if (pass && !crc_ok) { p1c0++; c_pne++; }
            if (!pass && crc_ok) { p0c1++; c_pne++; }
        }
        if (!crc_ok) c_cf++;
        if (!ok) {
            n_fail++;
            if (ffail == 63) { ffail = CB_R(c); ab_seq = seq; ab_v = true; }
        }
        c_cb++;
        st = CB_LAST(c) ? ap_uint<3>(S_FLUSH) : ap_uint<3>(S_CB);
    } else if (st == S_FLUSH) {
        if (!pbv0 && (gn0 == 0 || (emit && gn0 <= 16))) st = S_RES;
    } else if (st == S_RES) {
        const bool wr_done = pl_got0 || pl_nohold == 1;   // the payload is in DDR (or the board fallback)
        if (!wr_done && wcnt != 0xFFFF) wcnt++;
        if (wr_done && !tbres_afull) {
            if (wcnt > wmax) wmax = wcnt;
            const bool tb_ok = ffail == 63 && (C > 1 ? crcA == 0 : true);
            tbres_t r = 0;
            r.range(7, 0) = seq;
            r[8] = tb_ok;
            r.range(14, 9) = n_fail;
            r.range(20, 15) = ffail;
            r.range(32, 21) = itsum;
            r.range(38, 33) = itmax;
            r.range(44, 39) = p1c0;
            r.range(50, 45) = p0c1;
            r[51] = idm;
            r.range(83, 52) = now_clk;
            r[84] = !pl_nz;
            tbres.write(r);
            c_tb++;
            ab_v = false;   // no later CB may match its (8-bit, wrapping) sequence
            st = S_CB;
        }
    }
    abort_seq = ab_seq; abort_valid = ab_v;
    n_cb = c_cb; n_tb = c_tb; n_crc_fail = c_cf; n_id_mis = c_idm; n_pass_ne = c_pne;
    n_tok_mis = c_tmis; tok_wmax = wmax;
}
