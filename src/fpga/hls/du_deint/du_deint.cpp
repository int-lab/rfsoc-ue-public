// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_deint.cpp: PDSCH decoder: code-block split and de-interleaving of the LLRs.
// du_deint (from the author's O-DU): code-block split and de-interleaving into the e-buffers. Free-running tick function
// (ap_ctrl_none, II 1), d8_clk.
//  * Per TB (dcmd from du_pusch_dec_ctl, in header order = body order): C code blocks of E1 (r < first_rE2) or E2 LLRs,
//    taken in f order from the descrambled body (16 LLRs per beat; a discard command drains the job's beats).
//  * De-interleaving e[j R + i] = f[i Qm + j], R = E/Qm (38.212 5.4.2.2 inverse, OAI's nr_deinterleaving_ldpc): each
//    step takes m columns (Qm 2 / 4 / 6 / 8: m = 8 / 4 / 2 / 2, i.e. 16 / 16 / 12 / 16 LLRs; fewer on a CB's last
//    step) from a two-beat window at a registered lane offset (stage 1, registered), and places row j's m values into
//    its staging word (stage 2). m divides 16, so a step never crosses a word and lane t always takes value t mod m:
//    no rotators. All rows complete a word at the same step; the step pipeline then pauses while the Qm staging words
//    are written, one per tick (>= 6.9 LLRs per tick on average for Qm 6, 8 for Qm 2 / 4 / 8: above the equaliser's rate).
//  * Area layout: each row starts at a word boundary (row j at word j * ceil(R/16) of the bank), so the e-buffer is one
//    256-bit-wide BRAM (2 banks x EB_W words, 40 BRAM36) with plain word writes. The reader restores the k order:
//    it reads the rows' words in order and packs them, gapless, through a 32-lane buffer (16-bit lanes kept as an
//    array: no wide select chains into 16-LLR beats; TLAST on the CB's last beat, lanes >= E zero.
#include "../common/d9.h"
#include "../common/d9_rot.h"

void du_deint(hls::stream<dcmd_t> &dcmd, hls::stream<w256_t> &body_in, hls::stream<w256_t> &e_out,
              ap_uint<1> e_afull, ap_uint<32> clr_seq, ap_uint<32> &n_cb, ap_uint<32> &n_disc, ap_uint<32> &err)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=dcmd
#pragma HLS INTERFACE mode=axis port=body_in
#pragma HLS INTERFACE mode=axis port=e_out
#pragma HLS INTERFACE mode=ap_none port=e_afull
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_cb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_disc bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=err bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp
    static ap_uint<256> eb[2 * EB_W];
#pragma HLS BIND_STORAGE variable = eb type = ram_s2p impl = bram
#pragma HLS DEPENDENCE variable = eb inter false
    enum { S_IDLE, S_DISC, S_INIT, S_CB, S_END, S_INIT2 };
    static ap_uint<3> st = S_IDLE;
    static ap_uint<4> Qm = 2, m = 8;
    static ap_uint<6> C = 1, r = 0, fr2 = 0;
    static ap_uint<16> E1 = 0, E2 = 0, E = 0;
    static ap_uint<15> nbl = 0;          // body beats still to load
    static ap_uint<15> R = 0, col = 0;   // row length E/Qm, columns done
    static ap_uint<11> RW = 0;           // words per row
    static ap_uint<4> mp = 8;            // columns of the next step (m, or the rest on the last step)
    static ap_uint<15> left_r = 0;       // R - col
    static ap_uint<6> need_r = 0, needm = 0;   // mp * Qm, m * Qm (registered)
    // two-beat window
    static ap_uint<256> b0 = 0, b1 = 0, b2 = 0;   // input window (+ one beat of read-ahead in b2)
    static bool v0 = false, v1 = false, v2 = false;   // (filled in order)
    static ap_uint<4> off = 0;           // lane offset of the next LLR in b0
    // rows
    static ap_int<16> sd[8][16];         // staging words
#pragma HLS ARRAY_PARTITION variable = sd complete dim = 0
    static ap_uint<12> wbase = 0;        // word address of row 0's next word (row j: + j RW)
    static bool sv = false;              // the staging words hold values (all rows alike)
    static ap_uint<4> wrn = 0, wrj = 0;  // write phase: rows to write, next row
    static ap_uint<12> wra = 0;          // its address
    // the column step's stage-1 register
    static ap_int<16> xv_d[8][8];
    static ap_uint<4> xpos = 0, xmp = 0, xq = 0, xm = 8;
    static bool xcomp = false;
    static bool xv = false;
#pragma HLS ARRAY_PARTITION variable = xv_d complete dim = 0
    // banks
    static ap_uint<1> wb = 0, rb = 0;
    static ap_uint<2> full_d[2] = {0, 0};
    static ap_uint<16> bE[2] = {0, 0};
    static ap_uint<15> bR[2] = {0, 0};
    static ap_uint<11> bRW[2] = {0, 0};
    static ap_uint<4> bQ[2] = {2, 2};
    // reader: row, word in the row, row base, packer
    static ap_uint<4> rj = 0;
    static ap_uint<11> rw = 0;
    static ap_uint<12> rbase = 0;
    static ap_uint<15> rleft = 0;        // values of the current row not yet appended
    static bool rdone = false;           // every word of the CB appended
    static ap_uint<12> rout = 0, rnw = 0;  // beats sent, beats of the CB
    static ap_uint<12> rnw1 = 0;           // rnw - 1 (registered)
    bool f_rel = false, f_set = false;     // bank-state requests: the reader releases bank rb, S_END fills bank wb
    ap_uint<1> f_rb = 0, f_wb = 0;
    static ap_int<16> acc[32];
#pragma HLS ARRAY_PARTITION variable = acc complete
    static ap_uint<6> an = 0;
    static bool rbusy = false;
    static ap_uint<32> c_cb = 0, c_disc = 0, c_err = 0, last_clr = 0;
    if (clr_seq != last_clr) { last_clr = clr_seq; c_cb = 0; c_disc = 0; c_err = 0; }

    const bool xv0 = xv;
    const ap_uint<2> fd0[2] = {full_d[0], full_d[1]};   // bank states at the start of the tick
    const bool wph0 = wrj != wrn;   // a write phase runs this tick
    const bool sv0 = sv;
    // the input window as at the start of the tick: S_CB consumes from it, the loader's beat is merged at the end
    const ap_uint<256> b0s = b0, b1s = b1, b2s = b2;
    const bool v0s = v0, v1s = v1, v2s = v2;
    bool w_cons = false, w_clr = false, w_got = false;   // S_CB consumed b0 / S_END cleared the window / a beat came
    ap_uint<256> w_beat = 0;

    // ================================================================ reader: rows in order -> packed k-order beats
    {
        const ap_uint<1> b = rb;
        if (!rbusy && fd0[b] == 3) {
            rbusy = true; rj = 0; rw = 0; rbase = 0; rleft = bR[b]; rdone = false; rout = 0; an = 0;
            rnw = (bE[b] + 15) >> 4;
            rnw1 = ((bE[b] + 15) >> 4) - 1;
        } else if (rbusy) {
            // emit a beat when 16 values are in (or the CB's rest when every word is appended)
            const bool emit = (an[5] || an[4] || (rdone && an != 0)) && !e_afull;
            f_rel = emit && rout == rnw1; f_rb = b;
            if (emit) {
                w256_t o;
                for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
                    o.data.range(16 * t + 15, 16 * t) = (rdone && ap_uint<6>(t) >= an) ? ap_int<16>(0) : acc[t];
                }
                o.keep = -1; o.strb = -1;
                o.last = rout == rnw1;
                e_out.write(o);
            }
            // append the next row word (when it fits after this tick's emission)
            // (an <= 32; bit tests instead of subtract / compare: an - 16 is 16 for an = 32, an mod 16 for 16..31)
            const ap_uint<6> an_e = an[5] ? ap_uint<6>(16) : an[4] ? ap_uint<6>(an(3, 0)) : ap_uint<6>(0);
            const ap_uint<6> an1 = emit ? an_e : an;
            const bool app = !rdone && (emit ? !an[5] : !(an[5] || an[4]));   // an1 < 16
            const ap_uint<256> w = eb[ap_uint<13>(b) * EB_W + rbase + rw];   // (read every tick: no branch)
            const ap_uint<5> nvr = rleft >= 16 ? ap_uint<5>(16) : ap_uint<5>(rleft);
            const ap_uint<5> nv = app ? nvr : ap_uint<5>(0);
            ap_int<16> na[32], wl[16], wr_[16];
#pragma HLS ARRAY_PARTITION variable = na complete
            for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
                wl[t] = w.range(16 * t + 15, 16 * t);
            }
            d9_rotl<16, 4, 16, ap_int<16> >(wl, wr_, ap_uint<4>(16 - an1(3, 0)));   // wr_[t] = w[(t - an1) mod 16]
            for (int t = 0; t < 32; t++) {
#pragma HLS UNROLL
                const ap_int<16> kept = emit ? (t < 16 ? acc[t + 16] : ap_int<16>(0)) : acc[t];
                const ap_uint<5> src = ap_uint<5>(t) - an1(4, 0);
                const bool ins = app && ap_uint<6>(t) >= an1 && src < nv;
                na[t] = ins ? wr_[t & 15] : kept;
            }
            for (int t = 0; t < 32; t++) {
#pragma HLS UNROLL
                acc[t] = na[t];
            }
            an = an1 + nv;
            if (app) {
                if (rleft <= 16) {   // the row's last word
                    if (rj == bQ[b] - 1) rdone = true;
                    else { rj++; rw = 0; rbase += bRW[b]; rleft = bR[b]; }
                } else { rw++; rleft -= 16; }
            }
            if (emit) {
                if (rout == rnw1) { rbusy = false; rb = ~rb; }
                rout++;
            }
        }
    }
    // (bank states: merged at the end of the tick with the reader's release and S_END's fill)

    // ================================================================ write phase (one staging word per tick)
    if (wph0) {
        ap_uint<256> wd = 0;
        for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
            wd.range(16 * t + 15, 16 * t) = sd[wrj & 7][t];
        }
        eb[ap_uint<13>(wb) * EB_W + wra] = wd;
        wra += RW;
        wrj++;
    }

    // ================================================================ window load (keeps b0, b1 full)
    // the state at the start of the tick: the loader's S_DISC -> S_IDLE step shows in the control section next tick
    const ap_uint<3> st0 = st;
    const bool want = (st0 == S_DISC) || ((st0 == S_CB || st0 == S_INIT || st0 == S_INIT2 || st0 == S_END) && !v2s);   // a slot is free
    const ap_uint<15> nbl0 = nbl;
    bool got = false;
    if (want && nbl0 != 0) {
        w256_t bw;
        got = body_in.read_nb(bw);
        if (got) {
            nbl = nbl0 - 1;
            if (st0 == S_DISC) {
                c_disc++;
                if (nbl0 == 1) st = S_IDLE;
            } else { w_got = true; w_beat = bw.data; }
        }
    }

    // ================================================================ stage 2 of the column step: placement
    // (lane t of row j takes value t mod m when the step's word position covers it; a word completes when the step
    // ends at lane 16; pending is free: checked by stage 1 with the start-of-tick flags, and a row completes at most
    // one word per 16/m >= 2 steps)
    if (xv) {
        for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
            for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
                // lane t takes value t mod m: constant indices per m; rows >= 2 never see m 8, rows >= 4 only m 2
                const ap_int<16> v = (j < 2 && xm == 8) ? xv_d[j][t & 7] : (j < 4 && xm == 4) ? xv_d[j][t & 3] : xv_d[j][t & 1];
                const ap_uint<4> im = xm == 8 ? ap_uint<4>(t & 7) : xm == 4 ? ap_uint<4>(t & 3) : ap_uint<4>(t & 1);
                const ap_uint<4> wp = xm == 8 ? ap_uint<4>(t & 8) : xm == 4 ? ap_uint<4>(t & 12) : ap_uint<4>(t & 14);
                if (wp == xpos && im < xmp) sd[j][t] = v;
            }
        }
        if (xcomp) {   // the words are complete: write phase
            wrn = xq; wrj = 0; wra = wbase; wbase++; sv = false;
        } else sv = true;
        xv = false;
    }

    // ================================================================ TB / CB control and stage 1 of the column step
    f_set = st0 == S_END && !xv0 && !wph0 && !sv0; f_wb = wb;   // the CB's bank goes to the reader
    w_clr = f_set && r == C - 1;                                   // the TB's end clears the input window
    if (st0 == S_IDLE) {
        dcmd_t c;
        if (dcmd.read_nb(c)) {
            nbl = c.range(63, 49);
            if (c[0]) st = nbl != 0 ? ap_uint<3>(S_DISC) : ap_uint<3>(S_IDLE);
            else {
                Qm = c.range(4, 1); C = c.range(10, 5); E1 = c.range(26, 11); E2 = c.range(42, 27); fr2 = c.range(48, 43);
                m = c.range(4, 1) == 2 ? 8 : c.range(4, 1) == 4 ? 4 : 2;
                r = 0; off = 0;   // (the window is empty here: cleared at the last TB's end; S_DISC does not fill it)
                E = 0 < fr2 ? E1 : E2;
                st = S_INIT;
            }
        }
    } else if (st0 == S_INIT) {
        // R = E/Qm, RW = ceil(R/16); the row word addresses j*RW are set by additions; the CB starts when its bank is
        // free (and the previous CB's last pending words are written)
        const ap_uint<16> e = E;
        const ap_uint<15> Rn = Qm == 2 ? ap_uint<15>(e >> 1) : Qm == 4 ? ap_uint<15>(e >> 2) : Qm == 8 ? ap_uint<15>(e >> 3)
                             : ap_uint<15>((ap_uint<32>(e >> 1) * 43691) >> 17);
        R = Rn;   // (registered; the CB starts in S_INIT2)
        st = S_INIT2;
    } else if (st0 == S_INIT2) {
        if (fd0[wb] == 0 && !wph0) {
            const ap_uint<11> rwn = (R + 15) >> 4;
            RW = rwn;
            wbase = 0; sv = false; wrn = 0; wrj = 0;
            col = 0; left_r = R;
            const bool sh_ = R < m;
            mp = sh_ ? ap_uint<4>(R) : m;
            need_r = sh_ ? ap_uint<6>(ap_uint<4>(R) * Qm) : ap_uint<6>(m * Qm);
            needm = m * Qm;
            st = S_CB;
        }
    } else if (st0 == S_CB) {
        const ap_uint<6> need = need_r;   // mp * Qm (registered)
        const bool have = v0s && (ap_uint<6>(off) + need <= 16 || v1s);
        const ap_uint<4> pos = col & 15;
        // pause during a write phase, and while the latched step completes words (its write phase starts next tick)
        const bool x_comp = xv0 && xcomp;
        if (have && !wph0 && !x_comp) {
            ap_int<16> bb[32], w[16];
            for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
                bb[t] = b0s.range(16 * t + 15, 16 * t); bb[t + 16] = b1s.range(16 * t + 15, 16 * t);
            }
            d9_rotl<32, 4, 16, ap_int<16> >(bb, w, off);   // w[t] = (b0, b1)[off + t]
            // row j's value i: only the Qm that use slot (j, i) feed it (Qm 2: j < 2, i < 8; 4: j < 4, i < 4; 6: j < 6,
            // i < 2; 8: i < 2)
            for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
                for (int i = 0; i < 8; i++) {
#pragma HLS UNROLL
                    ap_int<16> v = 0;
                    if (i < 2) v = (Qm == 8 || (Qm == 6 && j < 6)) ? w[(j + (Qm == 8 ? 8 : 6) * i) & 15] : v;
                    if (j < 4 && i < 4 && Qm == 4) v = w[(j + 4 * i) & 15];
                    if (j < 2 && Qm == 2) v = w[(j + 2 * i) & 15];
                    xv_d[j][i] = v;
                }
            }
            xpos = pos; xmp = mp; xq = Qm; xm = m; xv = true;
            xcomp = ap_uint<5>(pos) + m == 16 && mp == m;   // the step completes the words (registered with it)
            const ap_uint<5> no = ap_uint<5>(off) + need;
            if (no >= 16) { w_cons = true; off = no - 16; }
            else off = no;
            col = col + mp;
            const ap_uint<15> left = left_r - mp;   // R - col after this step
            left_r = left;
            const bool sh_ = left < m;
            mp = sh_ ? ap_uint<4>(left) : m;
            need_r = sh_ ? ap_uint<6>(ap_uint<4>(left) * Qm) : needm;
            if (left == 0) st = S_END;
        }
    } else if (st0 == S_END && !xv0) {
        // the rows' partial last words: a write phase; then the bank goes to the reader
        if (!wph0 && sv0) { wrn = Qm; wrj = 0; wra = wbase; wbase++; sv = false; }
        if (f_set) {   // (flat, computed before the chain: S_END, no write phase, no staged values)
            bE[wb] = E; bR[wb] = R; bRW[wb] = RW; bQ[wb] = Qm;
            wb = ~wb;
            c_cb++;
            if (r == C - 1) {
                st = S_IDLE;
                if (got ? nbl0 != 1 : nbl0 != 0) { c_err++; st = S_DISC; }   // (flat: start-of-tick count, this tick's beat)
            } else {
                const ap_uint<6> rn = r + 1;
                r = rn;
                E = rn < fr2 ? E1 : E2;
                st = S_INIT;
            }
        }
    }
    // the input window: S_CB's consume, then the loader's beat into the first free slot; a TB end clears it
    {
        const bool c0 = w_cons ? v1s : v0s, c1 = w_cons ? v2s : v1s, c2 = w_cons ? false : v2s;
        const ap_uint<256> d0 = w_cons ? b1s : b0s, d1 = w_cons ? b2s : b1s;
        const bool put0 = w_got && !c0, put1 = w_got && c0 && !c1, put2 = w_got && c1;
        b0 = put0 ? w_beat : d0;
        b1 = put1 ? w_beat : d1;
        if (put2) b2 = w_beat;
        v0 = !w_clr && (c0 || put0);
        v1 = !w_clr && (c1 || put1);
        v2 = !w_clr && (c2 || put2);
    }
    // bank states: one flat merge per bank (release, fill, and the two-tick settle 1 -> 2 -> 3)
    for (int b = 0; b < 2; b++) {
#pragma HLS UNROLL
        const bool rel = f_rel && f_rb == b, set = f_set && f_wb == b;
        full_d[b] = rel ? ap_uint<2>(0) : set ? ap_uint<2>(1) : (fd0[b] == 1 || fd0[b] == 2) ? ap_uint<2>(fd0[b] + 1) : fd0[b];
    }
    n_cb = c_cb; n_disc = c_disc; err = c_err;
}
