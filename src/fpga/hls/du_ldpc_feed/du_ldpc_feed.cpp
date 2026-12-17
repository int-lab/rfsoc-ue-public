// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_ldpc_feed.cpp: PDSCH decoder: input side of the hardened LDPC decoder (SD-FEC) and write-back of soft bits.
// du_ldpc_feed (from the author's O-DU): the drained d -> DDR write-back and the SD-FEC input. Free-running tick function
// (ap_ctrl_none, II 1), d8_clk.
//  * Per CB (cbd from du_harq_comb, then its drained d words in codeword order):
//    (a) DDR write-back of d [0, extent') = the first ceil(extent'/16) words, into the context's write bank at OAI's
//        stride (wr_cmd + wr_data, du_sbuf_wr);
//    (b) the decoder input: z = 0 on [0, 2Zc), d[0, K' - 2Zc) on [2Zc, K'), the filler 0x7F7F on [K', K),
//        d[K - 2Zc, ...) on [K, (Kb + mb) Zc); l = sat8(z) (packs_epi16); DIN byte = llr_map[l] (16 LUTRAM copies,
//        written through lut_w: [7:0] index, [15:8] value, [31:16] sequence; a write happens when the sequence changes);
//        punctured bytes 0; 16 bytes per DIN beat, TLAST on the last; one CTRL word before:
//        mb | id (CB counter mod 256) | max_it | tnc | top | hard_op 1 | sc_idx | bg (1 = BG2) | z_set | z_j.
//  * Engines in round-robin order (du_ldpc_out drains them in the same order); the cbd goes on to du_ldpc_out with
//    its engine, id and skip flag. abort_tb: a CB of the TB du_ldpc_out reported failed (abort_seq) is not decoded;
//    its write-back still happens.
#include "../common/d9.h"
#include "../common/d9_rot.h"
#include "../common/d9_tables.h"

void du_ldpc_feed(hls::stream<cbd_t> &cbd_in, hls::stream<w256_t> &drain_in, hls::stream<dcm_t> &wr_cmd,
                  hls::stream<w256_t> &wr_data, hls::stream<fec40_t> ctrl[NDEC], hls::stream<w128_t> din[NDEC],
                  hls::stream<cbd_t> &cbd_out, ap_uint<1> wr_afull, ap_uint<NDEC> din_afull, ap_uint<1> cbo_afull,
                  ap_uint<8> abort_seq, ap_uint<1> abort_valid, ap_uint<32> dec_cfg, ap_uint<32> lut_w,
                  ap_uint<32> clr_seq, ap_uint<32> &n_cb, ap_uint<32> &n_skip, ap_uint<32> &n_din, ap_uint<32> &err)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=cbd_in
#pragma HLS INTERFACE mode=axis port=drain_in
#pragma HLS INTERFACE mode=axis port=wr_cmd
#pragma HLS INTERFACE mode=axis port=wr_data
#pragma HLS INTERFACE mode=axis port=ctrl
#pragma HLS INTERFACE mode=axis port=din
#pragma HLS INTERFACE mode=axis port=cbd_out
#pragma HLS INTERFACE mode=ap_none port=wr_afull
#pragma HLS INTERFACE mode=ap_none port=din_afull
#pragma HLS INTERFACE mode=ap_none port=cbo_afull
#pragma HLS INTERFACE mode=ap_none port=abort_seq
#pragma HLS INTERFACE mode=ap_none port=abort_valid
#pragma HLS INTERFACE mode=s_axilite port=dec_cfg bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lut_w bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_cb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_skip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_din bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=err bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp
    static ap_uint<8> lut[16][256] = D9_LUT16_INIT;
#pragma HLS ARRAY_PARTITION variable = lut dim = 1 complete
#pragma HLS BIND_STORAGE variable = lut type = ram_1wnr impl = lutram
    static ap_uint<16> lut_seq = 0;
    enum { S_IDLE, S_PAR, S_PAR2, S_HDR, S_RUN };
    static ap_uint<3> st = S_IDLE;
    static cbd_t c;
    static ap_uint<2> eng = 0;
    static ap_uint<8> cid = 0;
    static bool skip = false;
    static ap_uint<11> nd = 0, nw = 0, di = 0;   // drain words, DDR words, drain words consumed
    static ap_uint<12> nb = 0, bi = 0;           // DIN beats, beats sent
    static ap_uint<11> q = 0;
    static ap_uint<4> s = 0;
    static ap_uint<16> Kp = 0, K = 0, nz = 0;
    static ap_uint<256> prev = 0;
    static ap_uint<32> c_cb = 0, c_skip = 0, c_din = 0, c_err = 0, last_clr = 0;
    if (clr_seq != last_clr) { last_clr = clr_seq; c_cb = 0; c_skip = 0; c_din = 0; c_err = 0; }

    // decoder settings: dec_cfg 0 (reset) = the defaults (see d9.h)
    const bool ovr = dec_cfg[31];
    const ap_uint<4> sc_idx = ovr ? ap_uint<4>(dec_cfg.range(3, 0)) : ap_uint<4>(DEF_SC);
    const ap_uint<6> max_it = ovr ? ap_uint<6>(dec_cfg.range(9, 4)) : ap_uint<6>(DEF_MAXIT);
    const ap_uint<1> tnc = ovr ? ap_uint<1>(dec_cfg[10]) : ap_uint<1>(1);
    const ap_uint<1> top = ovr ? ap_uint<1>(dec_cfg[11]) : ap_uint<1>(1);
    const ap_uint<1> abort_tb = ovr ? ap_uint<1>(dec_cfg[12]) : ap_uint<1>(1);
    const ap_uint<2> ndec = (ovr && dec_cfg.range(14, 13) != 0) ? ap_uint<2>(dec_cfg.range(14, 13)) : ap_uint<2>(NDEC);
    // LUT load (all copies)
    if (lut_w.range(31, 16) != lut_seq) {
        lut_seq = lut_w.range(31, 16);
        for (int k = 0; k < 16; k++) {
#pragma HLS UNROLL
            lut[k][lut_w.range(7, 0)] = lut_w.range(15, 8);
        }
    }

    if (st == S_IDLE) {
        if (cbd_in.read_nb(c)) st = S_PAR;
    } else if (st == S_PAR) {   // per-CB constants, tick 1: the products
        const ap_uint<9> Zc = CB_Z(c);
        const ap_uint<5> Kb = CB_BG2(c) ? 10 : 22;
        nz = (ap_uint<16>(Kb) + CB_MB(c)) * Zc;
        K = ap_uint<16>(Kb) * Zc;
        Kp = CB_KP(c);
        q = (2 * Zc) >> 4; s = (2 * Zc) & 15;
        skip = abort_tb && abort_valid && abort_seq == CB_SEQ(c);
        st = S_PAR2;
    } else if (st == S_PAR2) {  // tick 2: the counts
        const ap_uint<11> n1 = (CB_EXN(c) + 15) >> 4, n2 = (ap_uint<16>(nz - 2 * ap_uint<16>(CB_Z(c))) + 15) >> 4;
        nd = n1 > n2 ? n1 : n2;
        nw = n1;
        nb = (nz + 15) >> 4;
        st = S_HDR;
    } else if (st == S_HDR) {
        // CTRL word, the cbd for du_ldpc_out, the DDR command
        const bool dfree = !din_afull[eng];
        if (!cbo_afull && !wr_afull && (skip || dfree)) {
            CB_ENG(c) = eng; CB_SKIP(c) = skip; CB_ID(c) = cid;
            cbd_out.write(c);
            if (nw != 0) {
                dcm_t m = 0;
                m.range(24, 0) = CB_WRA(c);
                m.range(40, 25) = nw;
                wr_cmd.write(m);
            }
            if (!skip) {
                fec40_t w = 0;
                w.range(37, 32) = CB_MB(c);
                w.range(31, 24) = cid;
                w.range(23, 18) = max_it;
                w[17] = tnc;
                w[16] = top;
                w[14] = 1;
                w.range(12, 9) = sc_idx;
                w.range(8, 6) = CB_BG2(c) ? 1 : 0;
                w.range(5, 0) = CB_ZF(c);
                for (int e = 0; e < NDEC; e++) {
#pragma HLS UNROLL
                    if (e == eng) ctrl[e].write(w);
                }
            } else c_skip++;
            cid++;
            di = 0; bi = 0; prev = 0;
            st = S_RUN;
        }
    } else if (st == S_RUN && (skip || bi == nb) && di == nd) {   // the CB is complete (start-of-tick state)
        c_cb++;
        eng = (eng + 1 == ndec) ? ap_uint<2>(0) : ap_uint<2>(eng + 1);
        st = S_IDLE;
    } else if (st == S_RUN) {
        // one tick: possibly one drain word (DDR + DIN) and one DIN beat
        const bool need_d = !skip && bi >= q && ap_uint<12>(bi - q) < nd && di == ap_uint<11>(bi - q);
        const bool dpending = skip ? di < nd : (need_d || (bi >= nb && di < nd));
        const bool beat_ok = skip || bi >= nb || !din_afull[eng];
        bool got = false;
        w256_t x;
        x.data = 0;
        if (dpending && !wr_afull && beat_ok) {
            got = drain_in.read_nb(x);
            if (got) {
                if (di < nw) {
                    w256_t o; o.data = x.data; o.keep = -1; o.strb = -1; o.last = di == nw - 1;
                    wr_data.write(o);
                }
                di++;
            }
        }
        if (!skip && bi < nb && !din_afull[eng] && (got || !need_d)) {
            // beat bi: z lanes 16 bi + t
            const ap_uint<256> cur = (bi >= q && got) ? x.data : ap_uint<256>(0);
            // the beat's lane boundaries (one subtraction + clamp each, then 5-bit lane compares)
            const ap_uint<16> b0 = ap_uint<16>(bi) * 16;
            auto lb = [&](ap_uint<16> x) -> ap_uint<5> {
#pragma HLS INLINE
                return x <= b0 ? ap_uint<5>(0) : ap_uint<16>(x - b0) >= 16 ? ap_uint<5>(16) : ap_uint<5>(x - b0);
            };
            const ap_uint<5> l_p = lb(2 * ap_uint<16>(CB_Z(c))), l_f0 = lb(Kp), l_f1 = lb(K), l_n = lb(nz);
            w128_t o;
            // z lanes: (prev, cur) shifted by s = 2Zc mod 16 (prev is 0 on beat q)
            ap_int<16> pc[32], zs[16];
            for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
                pc[t] = bi == q ? ap_int<16>(0) : ap_int<16>(prev.range(16 * t + 15, 16 * t));
                pc[t + 16] = cur.range(16 * t + 15, 16 * t);
            }
            d9_rotl<32, 5, 16, ap_int<16> >(pc, zs, ap_uint<5>(16 - ap_uint<5>(s)));   // zs[t] = (prev, cur)[t + 16 - s]
            for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
                ap_int<16> zv = bi < q ? ap_int<16>(0) : zs[t];
                const bool filler = ap_uint<5>(t) >= l_f0 && ap_uint<5>(t) < l_f1;
                const bool pad = ap_uint<5>(t) >= l_n, punct = ap_uint<5>(t) < l_p;
                if (filler) zv = 0x7F7F;                  // filler
                const ap_int<8> l = zv > 127 ? ap_int<8>(127) : zv < -128 ? ap_int<8>(-128) : ap_int<8>(zv);
                ap_uint<8> b = lut[t][ap_uint<8>(l)];
                if (punct || pad) b = 0;                  // punctured, padding
                o.data.range(8 * t + 7, 8 * t) = b;
            }
            o.keep = -1; o.strb = -1;
            o.last = bi == nb - 1;
            for (int e = 0; e < NDEC; e++) {
#pragma HLS UNROLL
                if (e == eng) din[e].write(o);
            }
            c_din++;
            if (bi >= q) prev = cur;
            bi++;
        }
    }
    n_cb = c_cb; n_skip = c_skip; n_din = c_din; err = c_err;
}
